use std::collections::BTreeMap;
use std::future::Future;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Poll, Wake, Waker};

use super::io::AskedOfChip;
use super::*;
use crate::fault::PeripheralFault;
use crate::lines::Lines;
use crate::peripheral::task::{Async, Cx, Registers, Wait};
use crate::peripheral::{
    AddressMap, BusError, MemoryMapped, MemoryRequest, Peripheral, PeripheralId, Peripherals,
    Rights, Signal, WaitFor, WaitRequest,
};
use crate::sim::net::{Drive, DriverId, Electrical, Nets, Square};
use crate::sim::{ClockChange, Effect, Sim, Watch, WatchRequest, first, join};
use crate::units::Frequency;

/// The component that the drivers of these tests belong to.
const BENCH: crate::finding::ComponentId = crate::finding::ComponentId(0);

/// A peripheral that records the cycles it is polled at.
#[derive(Default)]
struct Probe {
    polls: Vec<u64>,
    /// The cycle to wait for, while it is still to come.
    wake: Option<u64>,
    /// The net to wait for a change of.
    watch: Option<NetId>,
    /// Requests interrupt `line` after this cycle.
    raised: Option<u64>,
    line: u32,
    acknowledged: Vec<u32>,
    /// The sleep modes it heard of, `None` for a wakeup.
    slept: Vec<Option<u32>>,
    signals: Vec<Signal>,
    waker: Option<Waker>,
    /// The sources it says request its line.
    sources: u32,
    /// The lines and cycles the chip asked for its sources for.
    asked: Mutex<Vec<(u32, u64)>>,
    /// Is not polled for a change of what the peripherals share.
    ignores_shared: bool,
    /// Gives the peripheral with the register at this address signal 1 when it
    /// is polled at `wake`, or when it is told `tells_on`.
    tells: Option<u32>,
    tells_on: Option<u32>,
    /// The values written to it.
    written: Vec<u32>,
}

const SHARE: u32 = 1;
const SHARE_UNPOLLED: u32 = 0x100;
const CLOCK: u32 = 2;
const DEFER: u32 = 3;
const HALT: u32 = 4;
const TELL: u32 = 5;
const TELL_WRONG: u32 = 6;

impl MemoryMapped for Probe {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    /// Writing [`SHARE`] or [`SHARE_UNPOLLED`] changes what the peripherals
    /// share, writing [`CLOCK`] the clock, writing [`DEFER`] is answered later,
    /// and writing [`HALT`] halts the core. Writing [`TELL`] or [`TELL_WRONG`]
    /// gives the peripheral at 0x20 signal 1 or 0.
    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.written.push(value);
        match value {
            SHARE => *cx.shared_mut::<u32>() += 1,
            SHARE_UNPOLLED => *cx.shared_mut_unpolled::<u32>() += 1,
            CLOCK => cx.frequency_set(cx.cycle, 2_000_000),
            DEFER => cx.defer()?,
            HALT => cx.core_halt(2),
            TELL => cx.peripheral_signal(0x20, Signal { number: 1, data: [0; 2] }),
            TELL_WRONG => cx.peripheral_signal(0x20, Signal { number: 0, data: [0; 2] }),
            _ => {}
        }
        Ok(())
    }
}

impl Peripheral for Probe {
    /// Leaves its waits anew at each poll, as wait 0 for the cycle and
    /// wait 1 for the net.
    fn poll(&mut self, cx: &mut BusCx) {
        let first = self.polls.last() != Some(&cx.cycle);
        self.polls.push(cx.cycle);
        if let Some(addr) = self.tells
            && self.wake == Some(cx.cycle)
            && first
        {
            cx.peripheral_signal(addr, SIGNAL);
        }
        let waker = || self.waker.clone().unwrap();
        if let Some(wake) = self.wake {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(wake)));
            if wake > cx.cycle {
                cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(wake), waker()));
            }
        }
        if let Some(net) = self.watch {
            cx.wait(WaitRequest::Cancel(1, WaitFor::Net(net)));
            cx.wait(WaitRequest::Wait(1, WaitFor::Net(net), waker()));
        }
    }

    fn polled_when_shared_changes(&self) -> bool {
        !self.ignores_shared
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.raised.is_some_and(|raised| cycle > raised)) << self.line
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        self.asked.lock().unwrap().push((line, cycle));
        self.sources
    }

    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) {
        self.acknowledged.push(vector);
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.slept.push(mode);
        match mode {
            Some(0) => Err(PeripheralFault::Unmodelled { what: "mode 0" }),
            _ => Ok(()),
        }
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.signals.push(signal);
        if let Some(addr) = self.tells
            && self.tells_on == Some(signal.number)
        {
            cx.peripheral_signal(addr, Signal { number: 2, data: [0; 2] });
        }
        match signal.number {
            0 => Err(PeripheralFault::Unmodelled { what: "signal 0" }),
            _ => Ok(()),
        }
    }
}

/// A peripheral that requests interrupt line `.0` from cycle 1 on, with
/// one source.
#[derive(Clone)]
struct Line(u32);

impl MemoryMapped for Line {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Line {
    fn poll(&mut self, _: &mut BusCx) {}

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= 1) << self.0
    }
}

impl Registers for Line {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= 1) << self.0
    }
}

/// Registers that request interrupt line `line` from cycle 1 on, with
/// `sources`.
#[derive(Clone)]
struct Sources {
    line: u32,
    sources: u32,
}

impl MemoryMapped for Sources {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Sources {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= 1) << self.line
    }

    fn interrupt_sources(&self, line: u32, _: u64) -> u32 {
        assert_eq!(line, self.line);
        self.sources
    }
}

/// A peripheral whose register reads which sources request interrupt line
/// `.0`, or `u32::MAX` if it is not told. It says it reads them.
#[derive(Clone)]
struct Reader(u32);

impl MemoryMapped for Reader {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(cx.interrupt_sources(self.0).unwrap_or(u32::MAX))
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Reader {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reads_interrupt_sources(&self) -> bool {
        true
    }
}

impl Registers for Reader {
    fn reads_interrupt_sources(&self) -> bool {
        true
    }
}

/// A [`Reader`] that does not say it reads the sources.
#[derive(Clone)]
struct Untold(Reader);

impl MemoryMapped for Untold {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.0.read(addr, size, cx)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Untold {
    fn poll(&mut self, _: &mut BusCx) {}
}

impl Registers for Untold {}

/// A peripheral whose registers have no model.
struct Unmodelled;

impl MemoryMapped for Unmodelled {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "this register" })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "this register" })
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// 16 bytes of memory at [`RAM`], which bus masters reach as the core
/// does.
#[derive(Default)]
struct Ram {
    bytes: [u8; 16],
    /// Has 0x23 read as 0x1234 for bus masters, though a peripheral has the
    /// address: a flash that has opened again.
    open: bool,
    /// Refuses the accesses of bus masters that are not Secure.
    secure: bool,
}

const RAM: u32 = 0x100;

impl Ram {
    fn span(addr: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let start = addr.checked_sub(RAM)? as usize;
        let end = start + size.bytes() as usize;
        (end <= 16).then_some(start..end)
    }
}

impl Memory for Ram {
    fn load(&mut self, _: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        Ok(())
    }

    fn power_off(&mut self) {
        self.bytes.fill(0);
    }

    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let bytes = &self.bytes[Self::span(addr, size)?];
        Some(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        let span = Self::span(addr, size)?;
        for (index, byte) in self.bytes[span].iter_mut().enumerate() {
            *byte = (value >> (8 * index)) as u8;
        }
        Some(Ok(()))
    }

    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        if self.open && addr == 0x23 {
            return Some(Ok(0x1234));
        }
        self.debug_read(addr, size).map(Ok)
    }

    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.debug_write(addr, size, value)
    }

    fn master_refused(&self, _: IoAccess, rights: Rights) -> bool {
        self.secure && !rights.secure
    }
}

/// [`Ram`] that does not say what a bus master's access does.
#[derive(Default)]
struct Unsaid(Ram);

impl Memory for Unsaid {
    fn load(&mut self, segments: &[Segment], io: &mut Io) -> Result<(), LoadError> {
        self.0.load(segments, io)
    }

    fn power_off(&mut self) {
        self.0.power_off();
    }

    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        self.0.debug_read(addr, size)
    }

    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.0.debug_write(addr, size, value)
    }
}

/// The waits for nets that a chip left, kept as the simulation does.
#[derive(Default)]
struct NetWaits(Vec<NetWait>);

struct NetWait {
    /// Which wait of which peripheral.
    wait: (PeripheralId, u64),
    on: Watch,
    /// How often that had happened when the wait came.
    seen: u64,
    waker: Waker,
}

impl NetWaits {
    fn count(on: Watch, nets: &Nets) -> u64 {
        match on {
            Watch::Changes(net) => nets.changes(net),
            Watch::Wave(net) => nets.wave_changes(net),
        }
    }

    /// Wake the waits for the nets that have changed.
    fn tell(&mut self, nets: &Nets) {
        for wait in self.0.extract_if(.., |wait| Self::count(wait.on, nets) != wait.seen) {
            wait.waker.wake();
        }
    }

    /// Do what the chip asks.
    fn arrange(&mut self, asks: &mut Vec<WatchRequest>, nets: &Nets) {
        for ask in asks.drain(..) {
            match ask {
                WatchRequest::Wait(peripheral, number, on, waker) => {
                    let seen = Self::count(on, nets);
                    self.0.push(NetWait { wait: (peripheral, number), on, seen, waker });
                }
                WatchRequest::Cancel(peripheral, number, on) => {
                    self.0.retain(|left| (left.wait, left.on) != ((peripheral, number), on));
                }
                WatchRequest::CancelAll(of) => {
                    self.0.retain(|left| of.is_some_and(|of| of != left.wait.0));
                }
                WatchRequest::Start(_) | WatchRequest::Stop(_) => {
                    unreachable!("peripherals only wait")
                }
            }
        }
    }

    /// What each wait is for.
    fn left(&self) -> Vec<Watch> {
        self.0.iter().map(|wait| wait.on).collect()
    }
}

/// Two probes, at addresses 0x10 and 0x20, which share 0x50, with a net to
/// watch, and [`Ram`].
struct Bench {
    io: Io,
    mem: Box<dyn Memory>,
    nets: Nets,
    clock: Clock,
    shared: u32,
    net: NetId,
    driver: DriverId,
    ids: [PeripheralId; 2],
    waits: NetWaits,
    /// The cycle from which the chip runs, `None` while it is held in
    /// reset.
    running_since: Option<u64>,
}

impl<R> Performed<R> {
    /// What peripherals rarely ask for, or nothing.
    fn asked(self) -> AskedOfChip {
        self.asked.map_or_else(AskedOfChip::default, |asked| *asked)
    }
}

impl Bench {
    /// The probes as given, each polled once at cycle 0.
    fn new(first: Probe, second: Probe) -> Bench {
        Self::with(|_| (first, second))
    }

    /// Probes that may watch the bench's net.
    fn with(probes: impl FnOnce(NetId) -> (Probe, Probe)) -> Bench {
        Self::of(probes)
    }

    /// Any two peripherals, which may use the bench's net.
    fn of<A: Peripheral, B: Peripheral>(peripherals: impl FnOnce(NetId) -> (A, B)) -> Bench {
        let mut nets = Nets::new();
        let net = nets.add("NET");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        let (first, second) = peripherals(net);
        let mut peripherals = Peripherals::new();
        let ids = [peripherals.push("FIRST", first), peripherals.push("SECOND", second)];
        let mut map = AddressMap::new();
        map.claim(0x10, 0x13, ids[0]);
        map.claim(0x20, 0x23, ids[1]);
        map.claim_shared(0x50, &ids);
        map.claim_part("PART", 0x60, 0x63, ids[1]);
        let io = Io::new(peripherals, map);
        let clock = Clock::new(1_000_000);
        let mem = Box::new(Ram::default());
        let waits = NetWaits::default();
        let running_since = Some(0);
        let shared = 0;
        let mut bench =
            Bench { io, mem, nets, clock, shared, net, driver, ids, waits, running_since };
        bench.at(0, |_, _| ((), Also::Nothing));
        bench
    }

    /// Do something to the peripherals at `cycle`, as the chip does.
    fn at<R>(&mut self, cycle: u64, act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also)) -> R {
        self.performing(cycle, act).result
    }

    /// Do something to the peripherals at `cycle`, and say all that it
    /// came to.
    fn performing<R>(
        &mut self,
        cycle: u64,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> Performed<R> {
        self.waits.tell(&self.nets);
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects)
            .with_shared(&mut self.shared)
            .with_running_since(self.running_since);
        let mut rights = Rights::ALL;
        let performed = self.io.perform(&mut cx, &mut *self.mem, |io, cx| {
            let done = act(io, cx);
            rights = cx.rights();
            done
        });
        assert_eq!(cx.rights(), rights, "the accesses that others make change nobody's rights");
        self.waits.arrange(&mut self.io.asks, &self.nets);
        performed
    }

    /// How many findings a read of `addr` at `cycle` reports.
    fn findings_of_a_read(&mut self, cycle: u64, addr: u32) -> usize {
        let mut effects = Vec::new();
        let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects)
            .with_shared(&mut self.shared)
            .with_running_since(self.running_since);
        let read = IoAccess::Read(addr, Size::Word);
        let read = |io: &mut Io, cx: &mut BusCx| io.access(read, cx);
        let _ = self.io.perform(&mut cx, &mut *self.mem, read);
        self.waits.arrange(&mut self.io.asks, &self.nets);
        effects.iter().filter(|effect| matches!(effect, Effect::Finding(_))).count()
    }

    /// Poll at `cycle`, as the chip does when the simulation polls it.
    fn poll(&mut self, cycle: u64) {
        self.at(cycle, |_, _| ((), Also::Nothing));
    }

    /// Poll at `time`, at or before the edge `cycle` and after the last.
    fn poll_at(&mut self, cycle: u64, time: Time) {
        self.at(cycle, |_, cx| {
            cx.set_polled(time);
            ((), Also::Nothing)
        });
    }

    fn write(&mut self, cycle: u64, addr: u32, value: u32) {
        let access = IoAccess::Write(addr, Size::Word, value);
        assert_eq!(self.at(cycle, |io, cx| io.access(access, cx)), Ok(Some(0)));
    }

    /// The cycles each probe was polled at.
    fn polls(&self) -> [&[u64]; 2] {
        self.ids.map(|id| &self.io.peripherals.typed::<Probe>(id).polls[..])
    }
}

#[test]
fn every_peripheral_is_polled_once_at_the_start() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    assert_eq!(bench.polls(), [[0], [0]]);
    bench.poll(1);
    assert_eq!(bench.polls(), [[0], [0]], "and not again without a reason");
}

#[test]
fn a_peripheral_is_polled_at_the_cycle_it_asked_for() {
    let mut bench = Bench::new(Probe { wake: Some(10), ..Probe::default() }, Probe::default());
    assert_eq!(bench.io.wake(), Some(10));
    bench.poll(9);
    assert_eq!(bench.polls(), [[0], [0]]);
    bench.poll(10);
    assert_eq!(bench.polls(), [&[0, 10][..], &[0]]);
    assert_eq!(bench.io.wake(), None, "it asked for nothing more");
}

/// A poll for another reason leaves what the others asked for in place.
#[test]
fn a_peripheral_that_is_not_polled_keeps_the_cycle_it_asked_for() {
    let mut bench = Bench::new(Probe { wake: Some(10), ..Probe::default() }, Probe::default());
    bench.write(5, 0x20, 0);
    assert_eq!(bench.polls(), [&[0][..], &[0, 5]]);
    assert_eq!(bench.io.wake(), Some(10));
}

#[test]
fn a_peripheral_is_polled_when_a_net_it_watches_changes() {
    let mut bench =
        Bench::with(|net| (Probe::default(), Probe { watch: Some(net), ..Probe::default() }));
    assert_eq!(bench.waits.left(), [Watch::Changes(bench.net)]);
    bench.poll(3);
    assert_eq!(bench.polls(), [[0], [0]], "the net has not changed");

    bench.nets.drive(bench.driver, Drive::High, Time::from_us(4));
    bench.poll(4);
    assert_eq!(bench.polls(), [&[0][..], &[0, 4]]);
    bench.poll(5);
    assert_eq!(bench.polls(), [&[0][..], &[0, 4]], "one poll for one change");
    assert_eq!(bench.waits.left(), [Watch::Changes(bench.net)], "the last one asked for");
}

#[test]
fn an_access_polls_the_peripheral_it_goes_to_and_no_other() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.write(7, 0x10, 0);
    assert_eq!(bench.polls(), [&[0, 7][..], &[0]]);
    let read = IoAccess::Read(0x20, Size::Word);
    assert_eq!(bench.at(8, |io, cx| io.access(read, cx)), Ok(Some(0)));
    assert_eq!(bench.polls(), [&[0, 7][..], &[0, 8]]);
}

/// A core passes the whole register that a store has the low part of, as a
/// `sh` of a value that was sign-extended.
#[test]
fn a_narrow_write_has_only_the_bits_of_its_size() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    for (cycle, size) in [(1, Size::Byte), (2, Size::Half), (3, Size::Word)] {
        let write = IoAccess::Write(0x10, size, 0xFFFF_8180);
        assert_eq!(bench.at(cycle, |io, cx| io.access(write, cx)), Ok(Some(0)));
    }
    let probe = bench.io.peripherals.typed::<Probe>(bench.ids[0]);
    assert_eq!(probe.written, [0x80, 0x8180, 0xFFFF_8180]);
}

/// A peripheral that leaves each write unanswered, and answers it with
/// a fault at a poll of a later cycle.
#[derive(Default)]
struct Refuser {
    /// The cycle of the write that waits for its answer.
    pending: Option<u64>,
}

impl MemoryMapped for Refuser {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.defer()?;
        self.pending = Some(cx.cycle);
        Ok(())
    }
}

impl Peripheral for Refuser {
    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.write(0x20, Size::Word, 0, cx)
    }

    fn poll(&mut self, cx: &mut BusCx) {
        if self.pending.is_some_and(|cycle| cx.cycle > cycle) {
            self.pending = None;
            cx.answer(Err(PeripheralFault::Unmodelled { what: "this write" }));
        }
    }
}

/// A fault that answers a deferred access names the peripheral that
/// answered.
#[test]
fn a_deferred_answer_that_faults_names_its_peripheral() {
    let mut bench = Bench::of(|_| (Probe::default(), Refuser::default()));
    let write = IoAccess::Write(0x20, Size::Word, 0);
    assert!(bench.performing(5, |io, cx| io.access(write, cx)).deferred);
    let id = bench.ids[1];
    let answer = bench.performing(6, |_, _| ((), Also::One(id))).asked().answers[0].take();
    let fault = PeripheralFault::Unmodelled { what: "this write" };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(answer, Some(Err(fault)));
}

const SIGNAL: Signal = Signal { number: 1, data: [0; 2] };

/// As a register access can be, such as for an instruction that halts the core
/// until the flash is erased.
#[test]
fn a_signal_can_be_answered_later() {
    let mut bench = Bench::of(|_| (Probe::default(), Refuser::default()));
    let id = bench.ids[1];
    assert!(bench.performing(5, |io, cx| io.signal(id, SIGNAL, cx)).deferred);
    assert!(bench.io.stalls(id));
    let answer = bench.performing(6, |_, _| ((), Also::One(id))).asked().answers[0].take();
    assert!(answer.is_some());
    assert!(!bench.io.stalls(id));
}

/// The answer would be for either.
#[test]
fn a_signal_is_not_answered_later_while_an_access_is() {
    let mut bench = Bench::with_master_and(Refuser::default(), |cx| async move {
        note(&cx, cx.bus_write(0x20, Size::Word, 0).await.map(|()| 0));
    });
    bench.master_start(5);
    let id = bench.ids[1];
    let what = "a signal that is answered later while an access waits for its answer";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(bench.performing(6, |io, cx| io.signal(id, SIGNAL, cx)).result, Err(fault));
}

/// A peripheral that closes the memory at [`RAM`] at every poll.
struct Closer;

impl MemoryMapped for Closer {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Closer {
    fn poll(&mut self, cx: &mut BusCx) {
        cx.memory(MemoryRequest::Close(RAM));
    }
}

/// [`Ram`] does not say how a peripheral programs it.
#[test]
fn programming_a_memory_that_no_peripheral_programs_stops_the_run() {
    let mut bench = Bench::of(|_| (Probe::default(), Closer));
    let id = bench.ids[1];
    let performed = bench.performing(5, |_, _| ((), Also::One(id)));
    let what = "a peripheral's programming of this memory";
    assert_eq!(performed.asked().fault, Some(ComponentFault::Unmodelled { what }));
}

/// A fault of a register access names the peripheral the register is
/// in, as a fault from a poll does.
#[test]
fn a_register_access_that_faults_names_its_peripheral() {
    let mut bench = Bench::of(|_| (Probe::default(), Unmodelled));
    let read = IoAccess::Read(0x20, Size::Word);
    let fault = PeripheralFault::Unmodelled { what: "this register" };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(bench.at(8, |io, cx| io.access(read, cx)), Err(fault));
}

#[test]
fn an_access_to_an_address_nobody_has_polls_nobody() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let read = IoAccess::Read(0x30, Size::Word);
    assert_eq!(bench.at(8, |io, cx| io.access(read, cx)), Ok(None));
    assert_eq!(bench.polls(), [[0], [0]]);
}

#[test]
fn a_write_that_changes_what_the_peripherals_share_polls_them() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.write(7, 0x10, SHARE);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
}

/// Only the one that was written to is polled, for that write.
#[test]
fn a_write_that_changes_what_they_share_unpolled_polls_no_other() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.write(7, 0x10, SHARE_UNPOLLED);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.polls(), [&[0, 7][..], &[0]]);
}

#[test]
fn a_poll_that_changes_what_the_peripherals_share_polls_them() {
    let mut bench = Bench::with_function(|cx, _| async move {
        cx.until(4).await;
        cx.access(|_, bus| *bus.shared_mut::<u32>() += 1);
        std::future::pending::<()>().await;
    });
    bench.poll(4);
    assert_eq!(bench.shared, 1);
    let probe = bench.io.peripherals.typed::<Probe>(bench.ids[1]);
    assert_eq!(probe.polls, [0, 4]);
}

/// Only the one that was written to is polled, for that write.
#[test]
fn a_write_that_changes_what_they_share_does_not_poll_one_that_ignores_it() {
    let ignorant = || Probe { ignores_shared: true, ..Probe::default() };
    let mut bench = Bench::new(ignorant(), ignorant());
    bench.write(7, 0x10, SHARE);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.polls(), [&[0, 7][..], &[0]]);
}

#[test]
fn a_poll_that_changes_what_they_share_does_not_poll_one_that_ignores_it() {
    let mut bench = Bench::of(|_| {
        let sharer = Async::new(Notes::default(), |cx| async move {
            cx.until(4).await;
            cx.access(|_, bus| *bus.shared_mut::<u32>() += 1);
        });
        (sharer, Probe { ignores_shared: true, ..Probe::default() })
    });
    bench.poll(4);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.probe().polls, [0]);
}

/// The function of an async peripheral runs only for its own waits, so a poll
/// would do nothing.
#[test]
fn an_async_peripheral_is_not_polled_for_a_change_of_what_they_share() {
    let bench = Bench::with_function(|_, _| std::future::pending());
    let polled = |id| bench.io.peripherals.get(id).polled_when_shared_changes();
    assert_eq!(bench.ids.map(polled), [false, true]);
}

/// One that ignores what they share may still depend on the clock.
#[test]
fn a_write_that_changes_the_clock_polls_one_that_ignores_what_they_share() {
    let ignorant = Probe { ignores_shared: true, ..Probe::default() };
    let mut bench = Bench::new(Probe::default(), ignorant);
    let access = IoAccess::Write(0x10, Size::Word, CLOCK);
    bench.performing(7, |io, cx| io.access(access, cx));
    assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
}

#[test]
fn a_write_that_changes_the_clock_polls_them_all() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let access = IoAccess::Write(0x10, Size::Word, CLOCK);
    let frequency = bench.performing(7, |io, cx| io.access(access, cx)).asked().frequency;
    assert_eq!(
        frequency,
        Some(ClockChange { from_edge: 7, rate: 2_000_000.into(), phase: None, at: None })
    );
    assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
}

#[test]
fn entering_an_interrupt_handler_tells_and_polls_them_all() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.at(7, |io, cx| io.acknowledge(3, cx));
    assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
    for id in bench.ids {
        assert_eq!(bench.io.peripherals.typed::<Probe>(id).acknowledged, [3]);
    }
}

/// The vector reaches a peripheral numbered from its first line, and only one
/// whose lines hold it.
#[test]
fn a_peripheral_hears_of_a_handler_by_its_own_number_of_the_vector() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.io.peripherals.lines_place(bench.ids[1], 64);
    bench.at(7, |io, cx| io.acknowledge(67, cx));
    bench.at(8, |io, cx| io.acknowledge(3, cx));
    let acknowledged =
        |bench: &Bench, id| bench.io.peripherals.typed::<Probe>(id).acknowledged.clone();
    assert_eq!(acknowledged(&bench, bench.ids[0]), [3]);
    assert_eq!(acknowledged(&bench, bench.ids[1]), [3]);
}

#[test]
fn going_to_sleep_and_waking_tells_and_polls_them_all() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    assert_eq!(bench.at(7, |io, cx| io.sleep(Some(2), cx)), Ok(()));
    assert_eq!(bench.at(9, |io, cx| io.sleep(None, cx)), Ok(()));
    assert_eq!(bench.polls(), [[0, 7, 9], [0, 7, 9]]);
    for id in bench.ids {
        assert_eq!(bench.io.peripherals.typed::<Probe>(id).slept, [Some(2), None]);
    }
}

#[test]
fn a_peripheral_that_cannot_sleep_faults_by_its_name() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let name = bench.io.peripherals.name(bench.ids[0]).to_owned();
    let fault = ComponentFault::Peripheral {
        peripheral: name,
        fault: PeripheralFault::Unmodelled { what: "mode 0" },
    };
    assert_eq!(bench.at(7, |io, cx| io.sleep(Some(0), cx)), Err(fault));
}

#[test]
fn a_signal_tells_and_polls_only_its_peripheral() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let (id, signal) = (bench.ids[1], Signal { number: 1, data: [2, 3] });
    assert_eq!(bench.at(7, |io, cx| io.signal(id, signal, cx)), Ok(()));
    assert_eq!(bench.polls(), [&[0][..], &[0, 7]]);
    let signals = bench.ids.map(|id| bench.io.peripherals.typed::<Probe>(id).signals.clone());
    assert_eq!(signals, [vec![], vec![signal]]);
}

#[test]
fn a_peripheral_that_does_not_expect_a_signal_faults_by_its_name() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let id = bench.ids[1];
    let fault = ComponentFault::Peripheral {
        peripheral: bench.io.peripherals.name(id).to_owned(),
        fault: PeripheralFault::Unmodelled { what: "signal 0" },
    };
    let signal = Signal { number: 0, data: [0; 2] };
    assert_eq!(bench.at(7, |io, cx| io.signal(id, signal, cx)), Err(fault));
}

/// The peripheral hears of it as the access ends, and is polled then.
#[test]
fn a_register_write_can_signal_another_peripheral() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.write(7, 0x10, TELL);
    let signals = bench.ids.map(|id| bench.io.peripherals.typed::<Probe>(id).signals.clone());
    assert_eq!(signals, [vec![], vec![Signal { number: 1, data: [0; 2] }]]);
    assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
}

#[test]
fn a_signal_from_another_peripheral_faults_by_the_name_of_the_one_that_refuses_it() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let write = IoAccess::Write(0x10, Size::Word, TELL_WRONG);
    let performed = bench.performing(7, |io, cx| io.access(write, cx));
    assert_eq!(performed.result, Ok(Some(0)));
    let fault = PeripheralFault::Unmodelled { what: "signal 0" };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(performed.asked().fault, Some(fault));
}

/// Whichever of the two the chip polls first.
#[test]
fn a_poll_can_signal_another_peripheral() {
    let teller = |tells| Probe { wake: Some(5), tells: Some(tells), ..Probe::default() };
    let mut bench = Bench::new(teller(0x20), Probe::default());
    bench.poll(5);
    assert_eq!(bench.polls(), [[0, 5], [0, 5]]);
    assert_eq!(bench.io.peripherals.typed::<Probe>(bench.ids[1]).signals, [SIGNAL]);

    let mut bench = Bench::new(Probe::default(), teller(0x10));
    bench.poll(5);
    assert_eq!(bench.polls(), [[0, 5], [0, 5]]);
    assert_eq!(bench.io.peripherals.typed::<Probe>(bench.ids[0]).signals, [SIGNAL]);
}

/// The answer comes at the same cycle.
#[test]
fn a_peripheral_that_is_signalled_can_signal_another() {
    let first = Probe { wake: Some(5), tells: Some(0x20), ..Probe::default() };
    let second = Probe { tells: Some(0x10), tells_on: Some(1), ..Probe::default() };
    let mut bench = Bench::new(first, second);
    bench.poll(5);
    let answer = Signal { number: 2, data: [0; 2] };
    assert_eq!(bench.io.peripherals.typed::<Probe>(bench.ids[0]).signals, [answer]);
    assert_eq!(bench.polls(), [&[0, 5, 5][..], &[0, 5]]);
}

#[test]
#[should_panic = "peripherals keep signalling at cycle 5"]
fn peripherals_that_signal_each_other_for_ever_are_a_bug() {
    let first = Probe { wake: Some(5), tells: Some(0x20), tells_on: Some(2), ..Probe::default() };
    let second = Echo;
    Bench::of(|_| (first, second)).poll(5);
}

/// A peripheral that answers any signal with signal 2 to 0x10.
struct Echo;

impl MemoryMapped for Echo {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Echo {
    fn poll(&mut self, _: &mut BusCx) {}

    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.peripheral_signal(0x10, Signal { number: 2, data: [0; 2] });
        Ok(())
    }
}

#[test]
fn a_signal_from_a_poll_that_is_refused_faults_by_the_name_of_the_one_that_refuses_it() {
    let first = Probe { wake: Some(5), tells: Some(0x20), ..Probe::default() };
    let mut bench = Bench::of(|_| (first, Unmodelled));
    let fault = bench.performing(5, |_, _| ((), Also::Nothing)).asked().fault;
    let refused = PeripheralFault::Unmodelled { what: "a signal from the core" };
    let refused = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault: refused };
    assert_eq!(fault, Some(refused));
}

/// A flag raised at one edge requests its interrupt from the next, and
/// goes on doing so while other peripherals are polled and its own is
/// not: the chip remembers what the peripheral said last.
#[test]
fn a_peripheral_that_is_not_polled_keeps_its_interrupt_requests() {
    let raises = Probe { wake: Some(5), raised: Some(5), ..Probe::default() };
    let mut bench = Bench::new(raises, Probe::default());
    bench.poll(5);
    assert_eq!((bench.io.interrupts(5).low(), bench.io.interrupts(6).low()), (0, 1));
    bench.write(9, 0x20, 0);
    assert_eq!(bench.polls(), [&[0, 5][..], &[0, 9]]);
    assert_eq!((bench.io.interrupts(9).low(), bench.io.interrupts(10).low()), (1, 1));
}

/// A peripheral that reads them sees which sources of another request a
/// line, as the other says at the cycle the chip last asked its requests
/// for: here the cycle after its poll at 5, for a read at 6 and at 9.
#[test]
fn a_peripheral_that_reads_them_sees_which_sources_request_a_line() {
    let raises =
        Probe { wake: Some(5), raised: Some(5), line: 3, sources: 0b101, ..Probe::default() };
    let mut bench = Bench::of(|_| (raises, Reader(3)));
    bench.poll(5);
    let read = |bench: &mut Bench, cycle| {
        bench.at(cycle, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx))
    };
    assert_eq!(read(&mut bench, 5), Ok(Some(0)), "not yet requested");
    assert_eq!(read(&mut bench, 6), Ok(Some(0b101)));
    assert_eq!(read(&mut bench, 9), Ok(Some(0b101)));
    let probe = bench.io.peripherals.typed::<Probe>(bench.ids[0]);
    assert_eq!(*probe.asked.lock().unwrap(), [(3, 6), (3, 6)]);
}

/// A line with one source shows it as bit 0, on any line up to 63.
#[test]
fn a_line_with_one_source_shows_it_as_bit_0() {
    for line in [0, 42, 63] {
        let mut bench = Bench::of(|_| (Line(line), Reader(line)));
        let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
        assert_eq!(read, Ok(Some(1)), "line {line}");
    }
}

/// A peripheral's sources start at the bit placed for them on their line, and
/// not at that of another line, as each peripheral of a line that several share
/// has its own bits, such as the STM32G071's RTC at bit 1 of SYSCFG_ITLINE2
/// (RM0444 rev 6 section 8.1.5).
#[test]
fn a_peripherals_sources_start_at_the_bit_placed_for_them() {
    let several = Sources { line: 3, sources: 0b101 };
    let mut bench = Bench::of(|_| (Async::new(several, |_| async {}), Reader(3)));
    bench.io.peripherals.sources_place(bench.ids[0], 3, 2);
    bench.io.peripherals.sources_place(bench.ids[0], 4, 7);
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(0b10100)));
}

/// Only a peripheral that says it reads them is told the sources.
#[test]
fn only_a_peripheral_that_reads_them_is_told_the_sources() {
    let mut bench = Bench::of(|_| (Line(3), Untold(Reader(3))));
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(u32::MAX)));
}

/// An async peripheral reads the sources if its registers say so.
#[test]
fn an_async_peripheral_reads_the_sources_if_its_registers_say_so() {
    let mut bench = Bench::of(|_| (Line(3), Async::new(Reader(3), |_| async {})));
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(1)));

    let mut bench = Bench::of(|_| (Line(3), Async::new(Untold(Reader(3)), |_| async {})));
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(u32::MAX)));
}

/// An async peripheral's sources are those its registers say: bit 0 for a
/// line with one source, unless they say more.
#[test]
fn an_async_peripheral_has_the_sources_its_registers_say() {
    let mut bench = Bench::of(|_| (Async::new(Line(3), |_| async {}), Reader(3)));
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(1)));

    let several = Sources { line: 3, sources: 0b110 };
    let mut bench = Bench::of(|_| (Async::new(several, |_| async {}), Reader(3)));
    let read = bench.at(1, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(0b110)));
}

/// Peripherals that share a line each request it: the line is requested
/// while either does, as on chips where several share one vector, such as
/// the STM32G071's USART3, USART4 and LPUART1 (RM0444 rev 6 table 61).
#[test]
fn peripherals_that_share_a_line_each_request_it() {
    let probe = |raised| Probe { wake: Some(5), raised, line: 3, ..Probe::default() };
    for (first, second) in [(Some(5), None), (None, Some(5)), (Some(5), Some(5))] {
        let mut bench = Bench::new(probe(first), probe(second));
        bench.poll(5);
        assert_eq!((bench.io.interrupts(5).low(), bench.io.interrupts(6).low()), (0, 1 << 3));
    }
}

/// Requests reach the core on lines past 31, for chips with more than 32
/// vectors, such as the ATmega32U4 with 43.
#[test]
fn interrupt_requests_reach_past_line_31() {
    let raises = Probe { wake: Some(5), raised: Some(5), line: 42, ..Probe::default() };
    let mut bench = Bench::new(raises, Probe::default());
    bench.poll(5);
    assert_eq!((bench.io.interrupts(5).low(), bench.io.interrupts(6).low()), (0, 1 << 42));
}

/// A peripheral whose lines start at 64 requests the chip's lines from there,
/// as an STM32F303xE's SPI4 requests IRQ84 (RM0316 rev 10 table 82).
#[test]
fn interrupt_requests_reach_past_line_63_from_where_the_lines_start() {
    let raises = Probe { wake: Some(5), raised: Some(5), line: 20, ..Probe::default() };
    let mut bench = Bench::new(raises, Probe::default());
    bench.io.peripherals.lines_place(bench.ids[0], 64);
    bench.poll(5);
    assert_eq!((*bench.io.interrupts(5), *bench.io.interrupts(6)), (Lines::NONE, Lines::line(84)));
}

/// The sources of a peripheral whose lines start elsewhere are on the chip's
/// line, and the peripheral is asked for them by its own number of the line.
#[test]
fn the_sources_of_a_placed_line_are_on_the_chips_line() {
    let raises =
        Probe { wake: Some(5), raised: Some(5), line: 20, sources: 0b101, ..Probe::default() };
    let mut bench = Bench::of(|_| (raises, Reader(84)));
    bench.io.peripherals.lines_place(bench.ids[0], 64);
    bench.poll(5);
    let read = bench.at(6, |io, cx| io.access(IoAccess::Read(0x20, Size::Word), cx));
    assert_eq!(read, Ok(Some(0b101)));
    let probe = bench.io.peripherals.typed::<Probe>(bench.ids[0]);
    assert_eq!(*probe.asked.lock().unwrap(), [(20, 6)]);
}

/// The chip wakes the core for a request that starts at the cycle
/// after a poll.
#[test]
fn a_request_from_the_next_cycle_on_is_a_reason_to_look_again() {
    let raises = Probe { wake: Some(5), raised: Some(5), ..Probe::default() };
    let mut bench = Bench::new(raises, Probe::default());
    assert_eq!(bench.io.wake(), Some(5));
    bench.poll(5);
    assert_eq!(bench.io.wake(), Some(6));
    bench.poll(6);
    assert_eq!(bench.io.wake(), None);
}

/// A peripheral's requests may change only when it is polled. One
/// that changes them at a later cycle without asking to be polled then
/// is caught, in builds that check.
#[test]
#[cfg(debug_assertions)]
#[should_panic(expected = "interrupt requests changed without it being polled")]
fn a_request_that_changes_without_a_poll_is_caught() {
    let mut bench = Bench::new(Probe { raised: Some(5), ..Probe::default() }, Probe::default());
    bench.write(7, 0x20, 0);
}

// ---- async peripherals in a chip ----

/// Registers that do nothing, with room for what their function notes.
#[derive(Clone, Default)]
struct Notes {
    /// How often the function was polled, where it counts.
    polls: u32,
    done: Vec<(&'static str, u64)>,
    /// The answers to bus accesses, and the cycle each came at.
    answers: Vec<(Result<u32, BusError>, u64)>,
}

impl MemoryMapped for Notes {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    /// Writing [`SHARE`] changes what the peripherals share.
    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value == SHARE {
            *cx.shared_mut::<u32>() += 1;
        }
        Ok(())
    }
}

impl Registers for Notes {
    /// The handler of vector 3 clears a flag of theirs.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        vector == 3
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

impl Bench {
    /// An async peripheral at 0x10 with the given function, and a probe.
    fn with_function<F>(function: impl Fn(Cx<Notes>, NetId) -> F + Send + 'static) -> Bench
    where
        F: Future<Output = ()> + Send + 'static,
    {
        Bench::of(|net| {
            (Async::new(Notes::default(), move |cx| function(cx, net)), Probe::default())
        })
    }

    fn notes<T>(&self, read: impl FnOnce(&Notes) -> T) -> T {
        self.io.peripherals.typed::<Async<Notes>>(self.ids[0]).regs(read)
    }

    /// Change the bench's net at `cycle`, and poll as the chip does
    /// when the simulation tells it.
    fn change(&mut self, cycle: u64, drive: Drive) {
        self.nets.drive(self.driver, drive, self.clock.time_of_edge(cycle));
        self.poll(cycle);
    }

    /// Change it at `time`, as [`Bench::poll_at`] polls.
    fn change_at(&mut self, cycle: u64, time: Time, drive: Drive) {
        self.nets.drive(self.driver, drive, time);
        self.poll_at(cycle, time);
    }
}

/// Counts how often it is woken, in place of the chip's waker in the
/// simulation.
#[derive(Default)]
struct Count(AtomicUsize);

impl Wake for Count {
    fn wake(self: Arc<Self>) {
        self.0.fetch_add(1, Ordering::SeqCst);
    }
}

/// A wait, and when it was over.
async fn named<'a>(
    name: &'static str,
    wait: Wait<'a, Notes>,
    cx: &'a Cx<Notes>,
) -> (&'static str, u64) {
    wait.await;
    (name, cx.now())
}

/// `FuturesUnordered` polls only those of its futures whose own waker
/// was woken. So each wait has to wake the waker it was polled with,
/// and the chip has to poll the peripheral for it.
#[test]
fn a_future_that_polls_only_what_was_woken_runs_to_its_end_in_a_peripheral() {
    use futures_util::StreamExt;
    use futures_util::stream::FuturesUnordered;

    let mut bench = Bench::with_function(|cx, net| async move {
        let cx = &cx;
        let mut waits = FuturesUnordered::new();
        waits.push(named("cycle 30", cx.until(30), cx));
        waits.push(named("net", cx.changed(net), cx));
        waits.push(named("write", cx.written(), cx));
        waits.push(named("cycle 10", cx.until(10), cx));
        while let Some(done) = waits.next().await {
            cx.regs(|notes| notes.done.push(done));
        }
    });
    let outside = Arc::new(Count::default());
    bench.io.wake_through(&Waker::from(outside.clone()));
    assert_eq!(bench.io.wake(), Some(10));
    assert_eq!(bench.waits.left(), [Watch::Changes(bench.net)]);
    bench.poll(10);
    bench.change(15, Drive::High);
    bench.write(20, 0x10, 0);
    assert_eq!(bench.io.wake(), Some(30));
    bench.poll(30);
    let done = [("cycle 10", 10), ("net", 15), ("write", 20), ("cycle 30", 30)];
    assert_eq!(bench.notes(|notes| notes.done.clone()), done);
    assert_eq!(bench.io.wake(), None);
    // Every other wake came while the chip was at work, so only for the net
    // was the simulation asked to poll the chip.
    assert_eq!(outside.0.load(Ordering::SeqCst), 1);
}

/// A function is polled when its waker was woken, and at the start.
/// A read wakes nobody, and neither does polling every peripheral
/// because another changed what they share.
#[test]
fn a_peripherals_function_runs_only_when_it_was_woken() {
    let mut bench = Bench::with_function(|cx, _| async move {
        let count = std::future::poll_fn(|_| {
            cx.regs(|notes| notes.polls += 1);
            Poll::<()>::Pending
        });
        count.await;
    });
    assert_eq!(bench.notes(|notes| notes.polls), 1);
    let read = IoAccess::Read(0x10, Size::Word);
    assert_eq!(bench.at(5, |io, cx| io.access(read, cx)), Ok(Some(0)));
    bench.write(6, 0x20, SHARE);
    let probe = bench.io.peripherals.typed::<Probe>(bench.ids[1]);
    assert_eq!(probe.polls, [0, 6], "the probe is polled with all the others");
    assert_eq!(bench.notes(|notes| notes.polls), 1);
}

/// Entering a handler that clears a flag of the peripheral's runs its
/// function, as a write does. Entering another's does not.
#[test]
fn a_handler_entry_that_changes_a_register_runs_the_peripherals_function() {
    let mut bench = Bench::with_function(|cx, _| async move {
        loop {
            cx.written().await;
            cx.regs(|notes| notes.done.push(("woken", cx.now())));
        }
    });
    bench.at(7, |io, cx| io.acknowledge(4, cx));
    assert_eq!(bench.notes(|notes| notes.done.clone()), []);
    bench.at(8, |io, cx| io.acknowledge(3, cx));
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("woken", 8)]);
}

/// A wait that loses takes what it left with the chip: its timer, or
/// its place among the waits for a net. A timer left behind would wake
/// the chip for nothing.
#[test]
fn a_wait_that_is_dropped_leaves_nothing_with_the_chip() {
    let mut bench = Bench::with_function(|cx, net| async move {
        first([cx.changed(net), cx.until(100)]).await;
        first([cx.written(), cx.changed(net)]).await;
        cx.regs(|notes| notes.done.push(("both", cx.now())));
    });
    assert_eq!(bench.io.wake(), Some(100));
    bench.change(5, Drive::High);
    assert_eq!(bench.io.wake(), None, "the net won: the timer is gone");
    bench.write(8, 0x10, 0);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("both", 8)]);
    assert!(bench.io.timers.is_empty());
    assert_eq!(bench.waits.left(), []);
}

/// Neither does a wait for the clock to change, or for the chip to run.
#[test]
fn a_wait_for_the_clock_or_for_running_that_is_dropped_leaves_nothing_with_the_chip() {
    let mut bench = Bench::with_function(|cx, net| async move {
        first([cx.clock_changed(), cx.changed(net)]).await;
        first([cx.running(), cx.changed(net)]).await;
        cx.regs(|notes| notes.done.push(("both", cx.now())));
    });
    bench.running_since = None;
    assert_eq!(bench.io.clock_waits.len(), 1);
    bench.change(5, Drive::High);
    assert!(bench.io.clock_waits.is_empty(), "the net won: the wait for the clock is gone");
    assert_eq!(bench.io.running_waits.len(), 1);
    bench.change(8, Drive::Low);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("both", 8)]);
    assert!(bench.io.running_waits.is_empty(), "the net won: the wait for running is gone");
}

/// A function that keeps its waits for a write, a change of the net and one of
/// the clock, and notes which of them was over.
async fn keep_waiting(cx: Cx<Notes>, net: NetId) {
    let mut waits = [cx.written(), cx.changed(net), cx.clock_changed()];
    loop {
        waits.iter_mut().for_each(Wait::renew);
        let (over, ()) = first(&mut waits).await;
        let over = ["written", "net", "clock"][over];
        cx.regs(|notes| notes.done.push((over, cx.now())));
    }
}

#[test]
fn a_wait_that_is_renewed_waits_for_the_next_time() {
    let mut bench = Bench::with_function(keep_waiting);
    bench.write(3, 0x10, 0);
    bench.change(4, Drive::High);
    bench.poll(5);
    bench.change(6, Drive::Low);
    bench.write(7, 0x10, 0);
    for (cycle, hz) in [(8, 2_000_000), (9, 1_000_000)] {
        bench.clock.frequency_set(cycle, hz);
        bench.poll(cycle);
    }
    let done = [("written", 3), ("net", 4), ("net", 6), ("written", 7), ("clock", 8), ("clock", 9)];
    assert_eq!(bench.notes(|notes| notes.done.clone()), done);
}

/// The edges of a clock are not changes of the wave, so a wait that is renewed
/// among them goes on until the clock stops.
#[test]
fn a_wait_for_the_wave_that_is_renewed_waits_for_the_next_wave() {
    let mut bench = Bench::with_function(|cx, net| async move {
        let mut waits = [cx.written(), cx.wave_changed(net)];
        loop {
            waits.iter_mut().for_each(Wait::renew);
            let (over, ()) = first(&mut waits).await;
            cx.regs(|notes| notes.done.push((["written", "wave"][over], cx.now())));
        }
    });
    let clock = Square::new(Frequency::from_mhz(10), bench.clock.time_of_edge(3));
    bench.change(3, Drive::Clock(clock));
    let edges = bench.nets.changes(bench.net);
    // The same clock again, some edges later.
    bench.change(5, Drive::Clock(clock));
    assert!(bench.nets.changes(bench.net) > edges);
    bench.write(6, 0x10, 0);
    bench.change(7, Drive::Clock(clock));
    bench.change(8, Drive::Low);
    let done = [("wave", 3), ("written", 6), ("wave", 8)];
    assert_eq!(bench.notes(|notes| notes.done.clone()), done);
}

/// What came at the same time as what ended the wait is not waited for again.
#[test]
fn renewing_counts_from_the_call_for_every_wait_that_is_over() {
    let mut bench = Bench::with_function(keep_waiting);
    bench.nets.drive(bench.driver, Drive::High, bench.clock.time_of_edge(3));
    bench.write(3, 0x10, 0);
    bench.poll(4);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("written", 3)]);
    bench.change(5, Drive::Low);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("written", 3), ("net", 5)]);
}

/// The chip has each wait once, and the one it had before while the wait is not
/// over.
#[test]
fn renewing_a_wait_that_is_not_over_leaves_it_with_the_chip() {
    let mut bench = Bench::with_function(keep_waiting);
    let left = |bench: &Bench| -> Vec<_> {
        let nets = bench.waits.0.iter().map(|left| left.wait);
        let clocks = bench.io.clock_waits.iter().map(|waiting| waiting.wait);
        nets.chain(clocks).collect()
    };
    let before = left(&bench);
    assert_eq!(before.len(), 2, "one for the net and one for the clock");
    bench.write(3, 0x10, 0);
    assert_eq!(left(&bench), before);
    bench.change(4, Drive::High);
    let after = left(&bench);
    assert_eq!(after.len(), 2);
    assert_ne!(after[0], before[0], "the net's was over");
    assert_eq!(after[1], before[1]);
}

/// There is no next time for a cycle.
#[test]
fn renewing_a_wait_for_a_cycle_does_not_change_it() {
    let mut bench = Bench::with_function(|cx, _| async move {
        let mut wait = cx.until(5);
        wait.renew();
        (&mut wait).await;
        wait.renew();
        (&mut wait).await;
        cx.regs(|notes| notes.done.push(("over", cx.now())));
    });
    assert_eq!(bench.io.wake(), Some(5));
    bench.poll(5);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("over", 5)]);
}

/// A future of somebody else's keeps the waker and wakes it when it
/// likes, while the chip is not at work. The wake goes on to the
/// chip's waker in the simulation, and the chip polls the peripheral
/// when the simulation polls the chip.
#[test]
fn a_wake_from_outside_the_chips_work_goes_on_to_the_simulation() {
    let kept: Arc<Mutex<Option<Waker>>> = Arc::default();
    let open = Arc::new(AtomicBool::new(false));
    let mut bench = Bench::with_function({
        let (kept, open) = (kept.clone(), open.clone());
        move |cx, _| {
            let (kept, open) = (kept.clone(), open.clone());
            async move {
                std::future::poll_fn(|context| {
                    *kept.lock().unwrap() = Some(context.waker().clone());
                    if open.load(Ordering::SeqCst) { Poll::Ready(()) } else { Poll::Pending }
                })
                .await;
                cx.regs(|notes| notes.done.push(("open", cx.now())));
            }
        }
    });
    let outside = Arc::new(Count::default());
    bench.io.wake_through(&Waker::from(outside.clone()));
    bench.poll(3);
    assert_eq!(bench.notes(|notes| notes.done.len()), 0);

    open.store(true, Ordering::SeqCst);
    let waker = kept.lock().unwrap().take().expect("the function was polled");
    std::thread::spawn(move || waker.wake()).join().unwrap();
    assert_eq!(outside.0.load(Ordering::SeqCst), 1);
    bench.poll(7);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("open", 7)]);
}

/// A function that waits for the clock is woken by the first poll after
/// the clock's frequency changes, and sees the new frequency.
#[test]
fn a_change_of_the_clock_wakes_the_functions_that_wait_for_it() {
    let function = |cx: Cx<Notes>, _| async move {
        cx.clock_changed().await;
        cx.regs(|notes| notes.done.push(("changed", cx.now())));
        let hz = cx.nets(|_, clock| clock.hz());
        assert_eq!(hz, 2_000_000);
    };
    let mut bench = Bench::with_function(function);
    bench.poll(3);
    bench.poll(4);
    assert_eq!(bench.notes(|notes| notes.done.len()), 0);
    bench.clock.frequency_set(5, 2_000_000);
    bench.poll(5);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("changed", 5)]);
}

/// A function that waits for the clock hears of a second change from the
/// same edge as the first, which it has seen.
#[test]
fn a_second_change_of_the_clock_from_the_same_edge_wakes_the_functions_too() {
    let function = |cx: Cx<Notes>, _| async move {
        loop {
            cx.clock_changed().await;
            cx.regs(|notes| notes.done.push(("changed", cx.now())));
        }
    };
    let mut bench = Bench::with_function(function);
    for hz in [2_000_000, 4_000_000] {
        bench.clock.frequency_set(5, hz);
        bench.poll(5);
    }
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("changed", 5), ("changed", 5)]);
}

/// A function can change the clock as it is polled, as a clock controller
/// does that switches once an oscillator is ready, and the chip hears of it
/// as of a write that changes the clock.
#[test]
fn a_function_changes_the_clock_from_the_cycle_it_is_polled_at() {
    let function = |cx: Cx<Notes>, _| async move {
        cx.until(6).await;
        cx.access(|_, bus| bus.frequency_set(bus.cycle, 2_000_000));
        std::future::pending::<()>().await;
    };
    let mut bench = Bench::with_function(function);
    let frequency = bench.performing(5, |_, _| ((), Also::Nothing)).asked().frequency;
    assert_eq!(frequency, None);
    let frequency = bench.performing(6, |_, _| ((), Also::Nothing)).asked().frequency;
    assert_eq!(
        frequency,
        Some(ClockChange { from_edge: 6, rate: 2_000_000.into(), phase: None, at: None })
    );
}

/// A function can switch the clock to an oscillator with a phase of its
/// own, and the chip hears of the phase.
#[test]
fn a_function_switches_the_clock_to_an_oscillator_with_its_phase() {
    let function = |cx: Cx<Notes>, _| async move {
        cx.until(6).await;
        cx.access(|_, bus| bus.clock_switch(bus.cycle + 1, 128_000, Time::from_us(2)));
        std::future::pending::<()>().await;
    };
    let mut bench = Bench::with_function(function);
    let frequency = bench.performing(6, |_, _| ((), Also::Nothing)).asked().frequency;
    let phase = Some(Time::from_us(2));
    assert_eq!(
        frequency,
        Some(ClockChange { from_edge: 7, rate: 128_000.into(), phase, at: None })
    );
}

/// A function can switch the clock as a synchronised switch does, from an
/// edge no sooner than a time it gives, and the chip hears of the time.
#[test]
fn a_function_synchronises_a_switch_of_the_clock() {
    let (phase, at) = (Time::from_us(2), Time::from_us(30));
    let function = move |cx: Cx<Notes>, _| async move {
        cx.until(6).await;
        cx.access(|_, bus| bus.clock_synchronise(bus.cycle + 2, 128_000, phase, at));
        std::future::pending::<()>().await;
    };
    let mut bench = Bench::with_function(function);
    let frequency = bench.performing(6, |_, _| ((), Also::Nothing)).asked().frequency;
    let (phase, at, rate) = (Some(phase), Some(at), 128_000.into());
    assert_eq!(frequency, Some(ClockChange { from_edge: 8, rate, phase, at }));
}

/// The edges before the cycle a peripheral is polled at have gone by, and
/// their times cannot change.
#[test]
#[should_panic(expected = "a peripheral changes the clock from an edge gone by")]
fn a_function_cannot_change_the_clock_from_an_edge_gone_by() {
    let function = |cx: Cx<Notes>, _| async move {
        cx.until(6).await;
        cx.access(|_, bus| bus.frequency_set(bus.cycle - 1, 2_000_000));
        std::future::pending::<()>().await;
    };
    let mut bench = Bench::with_function(function);
    bench.performing(6, |_, _| ((), Also::Nothing));
}

/// A function that meets something its model does not cover stops the
/// machine with a fault, named by its peripheral.
#[test]
fn a_function_that_faults_stops_the_machine_by_its_name() {
    let function = |cx: Cx<Notes>, _| async move {
        cx.until(5).await;
        cx.fault(PeripheralFault::Unmodelled { what: "a second controller" });
    };
    let mut bench = Bench::with_function(function);
    let mut effects = Vec::new();
    let mut cx =
        BusCx::new(5, &bench.nets, &bench.clock, &mut effects).with_shared(&mut bench.shared);
    let performed = bench.io.perform(&mut cx, &mut *bench.mem, |_, _| ((), Also::Nothing));
    let fault = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled { what: "a second controller" },
    };
    assert_eq!(performed.asked().fault, Some(fault));
}

/// A peripheral that has not been taught to reset faults, named.
#[test]
fn a_peripheral_that_cannot_reset_faults_by_its_name() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let fault = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled { what: "its reset" },
    };
    assert_eq!(bench.at(5, |io, cx| io.reset(Reset::External, cx)), Err(fault));
}

/// The waits of what a reset ends are forgotten: the function that
/// starts again leaves its own.
#[test]
fn a_reset_forgets_every_wait_and_starts_the_functions_again() {
    let function = |cx: Cx<Notes>, net| async move {
        cx.regs(|notes| notes.done.push(("start", cx.now())));
        first([cx.until(cx.now() + 100), cx.changed(net)]).await;
        cx.regs(|notes| notes.done.push(("woken", cx.now())));
    };
    let mut bench = Bench::of(|net| {
        let idle = Async::new(Notes::default(), |_| std::future::pending());
        (Async::new(Notes::default(), move |cx| function(cx, net)), idle)
    });
    assert_eq!(bench.io.wake(), Some(100));
    assert_eq!(bench.at(10, |io, cx| io.reset(Reset::External, cx)), Ok(()));
    assert_eq!(bench.io.wake(), Some(110));
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("start", 10)]);
    assert_eq!(bench.waits.left().len(), 1, "the net's first wait is gone");
}

/// Notes each change of the net.
async fn changes_note(cx: Cx<Notes>, net: NetId) {
    loop {
        cx.changed(net).await;
        cx.regs(|notes| notes.done.push(("changed", cx.now())));
    }
}

/// A change between two edges has the function run at the next, once, with
/// all that has changed by then.
#[test]
fn a_function_runs_at_the_edge_after_a_change_between_two() {
    let mut bench = Bench::with_function(changes_note);
    let done = |bench: &Bench| bench.notes(|notes| notes.done.clone());
    // A cycle is a microsecond.
    bench.change_at(5, Time::from_ns(4_300), Drive::High);
    assert_eq!(done(&bench), []);
    assert_eq!(bench.io.wake(), Some(5));
    bench.change_at(5, Time::from_ns(4_600), Drive::Low);
    assert_eq!(done(&bench), []);
    assert_eq!(bench.io.wake(), Some(5));
    bench.poll_at(5, Time::from_us(5));
    assert_eq!(done(&bench), [("changed", 5)]);
    assert_eq!(bench.io.wake(), None);

    // A change at an edge has nothing to wait for.
    bench.change_at(7, Time::from_us(7), Drive::High);
    assert_eq!(done(&bench)[1..], [("changed", 7)]);
}

/// A function made to run between edges sees each change as it comes.
#[test]
fn a_function_between_edges_runs_at_each_change() {
    let mut bench = Bench::of(|net| {
        let peripheral = Async::new(Notes::default(), move |cx| changes_note(cx, net));
        (peripheral.between_edges(), Probe::default())
    });
    bench.change_at(5, Time::from_ns(4_300), Drive::High);
    bench.change_at(5, Time::from_ns(4_600), Drive::Low);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("changed", 5), ("changed", 5)]);
}

/// A function that runs between edges can wait for the edge, which another
/// change before it does not end.
#[test]
fn a_function_between_edges_can_wait_for_the_edge() {
    let function = |cx: Cx<Notes>, net| async move {
        loop {
            cx.changed(net).await;
            cx.regs(|notes| notes.done.push((if cx.early() { "early" } else { "late" }, cx.now())));
            cx.edge().await;
            assert!(!cx.early());
            cx.regs(|notes| notes.done.push(("edge", cx.now())));
        }
    };
    let mut bench = Bench::of(|net| {
        let peripheral = Async::new(Notes::default(), move |cx| function(cx, net));
        (peripheral.between_edges(), Probe::default())
    });
    let done = |bench: &Bench| bench.notes(|notes| notes.done.clone());
    // A cycle is a microsecond.
    bench.change_at(5, Time::from_ns(4_300), Drive::High);
    bench.change_at(5, Time::from_ns(4_600), Drive::Low);
    assert_eq!(done(&bench), [("early", 5)]);
    assert_eq!(bench.io.wake(), Some(5));
    bench.poll_at(5, Time::from_us(5));
    assert_eq!(done(&bench), [("early", 5), ("edge", 5)]);

    // A change at an edge has nothing to wait for.
    bench.change_at(7, Time::from_us(7), Drive::High);
    assert_eq!(done(&bench)[2..], [("late", 7), ("edge", 7)]);
}

/// A wait for an edge that is first looked at after a later one is over.
#[test]
fn a_wait_for_an_edge_gone_by_is_over() {
    let function = |cx: Cx<Notes>, net| async move {
        cx.changed(net).await;
        let edge = cx.edge();
        cx.until(cx.now() + 2).await;
        edge.await;
        cx.regs(|notes| notes.done.push(("edge", cx.now())));
    };
    let mut bench = Bench::of(|net| {
        let peripheral = Async::new(Notes::default(), move |cx| function(cx, net));
        (peripheral.between_edges(), Probe::default())
    });
    // A cycle is a microsecond.
    bench.change_at(5, Time::from_ns(4_300), Drive::High);
    bench.poll_at(7, Time::from_us(7));
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("edge", 7)]);
}

/// A function that waits for the chip to run is woken once a poll
/// finds it out of reset, and goes on at once if it runs.
#[test]
fn a_function_waiting_for_the_chip_to_run_is_woken_when_it_does() {
    let function = |cx: Cx<Notes>| async move {
        cx.running().await;
        cx.regs(|notes| notes.done.push(("running", cx.now())));
        cx.until(cx.now() + 1).await;
        cx.running().await;
        cx.regs(|notes| notes.done.push(("still", cx.now())));
    };
    let mut bench = Bench::of(|_| {
        let idle = Async::new(Notes::default(), |_| std::future::pending());
        (Async::new(Notes::default(), function), idle)
    });
    bench.running_since = None;
    assert_eq!(bench.at(3, |io, cx| io.reset(Reset::External, cx)), Ok(()));
    bench.poll(5);
    assert_eq!(bench.notes(|notes| notes.done.clone()), []);
    bench.running_since = Some(8);
    bench.poll(8);
    bench.poll(9);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("running", 8), ("still", 9)]);
}

// ---- resets of one peripheral ----

/// A clock controller that puts the peripheral at 0x10 in reset, or lets it
/// out, as it is written 1 or 0. Written 2, it lets it out for use 5 cycles
/// later.
struct Resets;

impl MemoryMapped for Resets {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        cx.peripheral_reset(0x10, value & 1 != 0);
        if value == 2 {
            cx.peripheral_settle(0x10, cx.cycle + 5, "an early access");
        }
        Ok(())
    }
}

impl Peripheral for Resets {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// A function that notes when it starts, and when its wait for 100 cycles or
/// a change of the net is over, beside [`Resets`].
fn resettable() -> Bench {
    let function = |cx: Cx<Notes>, net| async move {
        cx.regs(|notes| notes.done.push(("start", cx.now())));
        first([cx.until(cx.now() + 100), cx.changed(net)]).await;
        cx.regs(|notes| notes.done.push(("woken", cx.now())));
    };
    Bench::of(|net| (Async::new(Notes::default(), move |cx| function(cx, net)), Resets))
}

/// The peripheral's registers are as they were built and its function starts
/// again, without the waits of before.
#[test]
fn a_reset_of_one_peripheral_starts_its_function_again() {
    let mut bench = resettable();
    bench.write(10, 0x20, 1);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("start", 10)]);
    assert_eq!(bench.io.wake(), Some(110));
    assert_eq!(bench.waits.left().len(), 1);
    bench.write(20, 0x20, 1);
    assert_eq!(bench.notes(|notes| notes.done.len()), 1, "it is in reset already");
    bench.write(30, 0x20, 0);
    assert_eq!(bench.notes(|notes| notes.done.len()), 1);
}

#[test]
fn an_access_to_a_peripheral_in_reset_faults_until_it_is_let_out() {
    let mut bench = resettable();
    let read = IoAccess::Read(0x10, Size::Word);
    bench.write(10, 0x20, 1);
    let fault = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled { what: "an access to it while it is held in reset" },
    };
    assert_eq!(bench.at(11, |io, cx| io.access(read, cx)), Err(fault));
    bench.write(12, 0x20, 0);
    assert_eq!(bench.at(13, |io, cx| io.access(read, cx)), Ok(Some(0)));
}

/// A register that answers while the peripheral is held in reset.
#[derive(Clone)]
struct Reachable;

impl MemoryMapped for Reachable {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(7)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    fn is_reached_in_reset(&self) -> bool {
        true
    }
}

impl Registers for Reachable {
    fn reset_alone(&mut self, _: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[test]
fn a_peripheral_can_take_accesses_while_it_is_held_in_reset() {
    let mut bench = Bench::of(|_| (Async::new(Reachable, |_| async {}), Resets));
    bench.write(10, 0x20, 1);
    let read = IoAccess::Read(0x10, Size::Word);
    assert_eq!(bench.at(11, |io, cx| io.access(read, cx)), Ok(Some(7)));
}

/// The first early access is a finding, and only that. Those to others are not.
#[test]
fn an_early_access_to_a_settling_peripheral_is_a_finding() {
    for (cycles, found) in [([11, 12], 1), ([14, 15], 1), ([15, 16], 0)] {
        let mut bench = resettable();
        bench.write(10, 0x20, 2);
        assert_eq!(bench.findings_of_a_read(11, 0x20), 0);
        let early = cycles.map(|cycle| bench.findings_of_a_read(cycle, 0x10));
        assert_eq!(early.iter().sum::<usize>(), found, "{cycles:?}");
    }
}

/// A reset of the chip lets go of every peripheral.
#[test]
fn a_reset_of_the_chip_lets_a_peripheral_out_of_its_own() {
    let mut bench = resettable();
    bench.write(10, 0x20, 1);
    assert_eq!(bench.at(11, |io, cx| io.reset(Reset::External, cx)), Ok(()));
    let read = IoAccess::Read(0x10, Size::Word);
    assert_eq!(bench.at(12, |io, cx| io.access(read, cx)), Ok(Some(0)));
}

#[test]
fn a_peripheral_that_cannot_reset_alone_faults_by_its_name() {
    let mut bench = Bench::of(|_| (Probe::default(), Resets));
    let write = IoAccess::Write(0x20, Size::Word, 1);
    let fault = bench.performing(5, |io, cx| io.access(write, cx)).asked().fault;
    let expected = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled { what: "a reset of it alone" },
    };
    assert_eq!(fault, Some(expected));
}

#[test]
fn a_bus_master_cannot_reset_a_peripheral() {
    let mut bench = Bench::of(|_| {
        let master = Async::new(Notes::default(), |cx| async move {
            cx.written().await;
            note(&cx, cx.bus_write(0x20, Size::Word, 1).await.map(|()| 0));
        });
        (master, Resets)
    });
    let what = "a bus master's write that resets a peripheral";
    assert_eq!(bench.master_start(5), Some(ComponentFault::Unmodelled { what }));
    assert_eq!(bench.answers(), []);
}

/// A reset controller that does to the peripheral at the address in the
/// bits above the low four of a write what those bits say: 0 lets it out of
/// reset, 1 holds it there and 2 has it settle for 5 cycles.
struct ResetsAt;

impl MemoryMapped for ResetsAt {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let addr = value & !0xF;
        match value & 0xF {
            2 => cx.peripheral_settle(addr, cx.cycle + 5, "an early access"),
            what => cx.peripheral_reset(addr, what == 1),
        }
        Ok(())
    }
}

impl Peripheral for ResetsAt {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Bench {
    /// `first` at 0x10, [`ResetsAt`] at 0x20 and an async peripheral that
    /// does nothing at 0x30, for it to reset.
    fn beside_resets(first: impl Peripheral) -> Bench {
        let mut nets = Nets::new();
        let net = nets.add("NET");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        let mut peripherals = Peripherals::new();
        let ids = [peripherals.push("FIRST", first), peripherals.push("SECOND", ResetsAt)];
        let idle = Async::new(Notes::default(), |_| std::future::pending());
        let third = peripherals.push("THIRD", idle);
        let mut map = AddressMap::new();
        map.claim(0x10, 0x13, ids[0]);
        map.claim(0x20, 0x23, ids[1]);
        map.claim(0x30, 0x33, third);
        let io = Io::new(peripherals, map);
        let clock = Clock::new(1_000_000);
        let mem = Box::new(Ram::default());
        let (waits, running_since, shared) = (NetWaits::default(), Some(0), 0);
        let mut bench =
            Bench { io, mem, nets, clock, shared, net, driver, ids, waits, running_since };
        bench.at(0, |_, _| ((), Also::Nothing));
        bench
    }
}

/// A reset of one peripheral forgets its own waits, not those of the others:
/// one waiting for the clock to change and for the chip to run hears of both.
#[test]
fn a_reset_of_one_peripheral_leaves_the_waits_of_the_others() {
    let function = |cx: Cx<Notes>| async move {
        let clock = async {
            cx.clock_changed().await;
            cx.regs(|notes| notes.done.push(("clock", cx.now())));
        };
        let running = async {
            cx.running().await;
            cx.regs(|notes| notes.done.push(("running", cx.now())));
        };
        join(clock, running).await;
    };
    let mut bench = Bench::beside_resets(Async::new(Notes::default(), function));
    bench.running_since = None;
    assert_eq!(bench.at(3, |io, cx| io.reset(Reset::External, cx)), Ok(()));
    bench.write(5, 0x20, 0x31);
    bench.clock.frequency_set(7, 2_000_000);
    bench.poll(7);
    bench.running_since = Some(8);
    bench.poll(8);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("clock", 7), ("running", 8)]);
}

/// An answer to a bus master's access that it is yet to take stays for it
/// through a reset of another peripheral. It takes it as the chip polls
/// every peripheral after the reset.
#[test]
fn a_reset_of_one_peripheral_leaves_the_answers_of_the_others() {
    let mut bench = Bench::beside_resets(Late::default());
    assert_eq!(bench.mem.debug_write(RAM, Size::Byte, 0x5A), Some(Ok(())));
    bench.write(2, 0x10, 0);
    bench.write(3, 0x20, 0x31);
    let late = bench.io.peripherals.typed::<Late>(bench.ids[0]);
    assert_eq!((late.polls, late.answer), (4, Some(Ok(0x5A))));
}

/// One peripheral that is let out of reset to settle leaves another settling
/// as it was.
#[test]
fn an_early_access_is_a_finding_while_another_peripheral_settles_too() {
    let mut bench = Bench::beside_resets(Probe::default());
    bench.write(10, 0x20, 0x12);
    bench.write(11, 0x20, 0x32);
    assert_eq!(bench.findings_of_a_read(12, 0x10), 1);
    assert_eq!(bench.findings_of_a_read(12, 0x30), 1);
}

/// A peripheral that asks for what `request` says whenever it is called, but
/// not when it is polled.
struct Outside {
    request: Box<dyn Fn() -> WaitRequest + Send + Sync>,
}

impl Outside {
    fn new(request: impl Fn() -> WaitRequest + Send + Sync + 'static) -> Outside {
        Outside { request: Box::new(request) }
    }

    fn ask<R>(&self, cx: &mut BusCx, result: R) -> Result<R, PeripheralFault> {
        cx.wait((self.request)());
        Ok(result)
    }
}

impl MemoryMapped for Outside {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.ask(cx, 0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ask(cx, ())
    }
}

impl Peripheral for Outside {
    fn poll(&mut self, _: &mut BusCx) {}

    fn interrupts(&self, _: u64) -> u64 {
        1
    }

    fn acknowledge(&mut self, _: u32, cx: &mut BusCx) {
        self.ask(cx, ()).unwrap();
    }

    fn sleep(&mut self, _: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ask(cx, ())
    }

    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ask(cx, ())
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.ask(cx, true).unwrap()
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ask(cx, ())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ask(cx, ())
    }
}

/// The first peripheral is polled before the second after most of these. The
/// shared write tells it to let the second out of reset, where it is not.
#[test]
fn a_wait_that_a_peripheral_leaves_outside_its_poll_is_its_own() {
    type Act = fn(&mut Io, &mut BusCx, PeripheralId) -> Also;
    let acts: [(&str, Act); 8] = [
        ("read", |io, cx, _| io.access(IoAccess::Read(0x20, Size::Word), cx).1),
        ("shared write", |io, cx, _| io.access(IoAccess::Write(0x50, Size::Word, 0x20), cx).1),
        ("acknowledge", |io, cx, _| io.acknowledge(0, cx).1),
        ("sleep", |io, cx, _| io.sleep(None, cx).1),
        ("signal", |io, cx, id| {
            _ = io.signal(id, SIGNAL, cx);
            Also::All
        }),
        ("reset request", |io, cx, _| io.reset_requested(cx).1),
        ("reset", |io, cx, _| io.reset(Reset::External, cx).1),
        ("reset alone", |_, cx, _| {
            cx.peripheral_reset(0x20, true);
            Also::Nothing
        }),
    ];
    for (name, act) in acts {
        let mut bench = Bench::of(|net| {
            let wait = move || WaitRequest::Wait(3, WaitFor::Net(net), Waker::noop().clone());
            (ResetsAt, Outside::new(wait))
        });
        let second = bench.ids[1];
        bench.at(5, |io, cx| ((), act(io, cx, second)));
        let left: Vec<_> = bench.waits.0.iter().map(|wait| wait.wait).collect();
        assert_eq!(left, [(second, 3)], "{name}");
    }
}

/// Both number their waits from 1.
#[test]
fn a_wait_cancelled_outside_a_poll_leaves_that_of_another_peripheral() {
    let mut bench = Bench::of(|_| {
        let waits = |cx: Cx<Notes>| async move {
            cx.until(10).await;
            cx.regs(|notes| notes.done.push(("cycle", cx.now())));
        };
        let cancel = || WaitRequest::Cancel(1, WaitFor::Cycle(10));
        (Async::new(Notes::default(), waits), Outside::new(cancel))
    });
    assert_eq!(bench.at(5, |io, cx| io.sleep(None, cx)), Ok(()));
    bench.poll(10);
    assert_eq!(bench.notes(|notes| notes.done.clone()), [("cycle", 10)]);
}

// ---- bus masters ----

impl Bench {
    /// A bus master at 0x10 that does what `function` says once it is
    /// written to, and a probe at 0x20.
    fn with_master<F>(function: impl Fn(Cx<Notes>) -> F + Clone + Send + 'static) -> Bench
    where
        F: Future<Output = ()> + Send + 'static,
    {
        Bench::with_function(move |cx, _| {
            let function = function.clone();
            async move {
                cx.written().await;
                function(cx).await;
            }
        })
    }

    fn answers(&self) -> Vec<(Result<u32, BusError>, u64)> {
        self.notes(|notes| notes.answers.clone())
    }

    fn probe(&self) -> &Probe {
        self.io.peripherals.typed::<Probe>(self.ids[1])
    }
}

/// Note what an access by the master came to, and when.
fn note(cx: &Cx<Notes>, answer: Result<u32, BusError>) {
    let cycle = cx.now();
    cx.regs(|notes| notes.answers.push((answer, cycle)));
}

/// A bus master's access is made at the cycle it is asked for, and
/// its answer comes at that cycle: a read after a write reads what
/// the write wrote.
#[test]
fn a_bus_master_reads_and_writes_memory_at_the_cycle_it_asks() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_write(RAM + 4, Size::Half, 0x1234).await.map(|()| 0));
        note(&cx, cx.bus_read(RAM + 4, Size::Word).await);
        cx.clocks(3).await;
        note(&cx, cx.bus_read(RAM + 5, Size::Byte).await);
    });
    bench.write(5, 0x10, 0);
    assert_eq!(bench.mem.debug_read(RAM + 4, Size::Half), Some(0x1234));
    assert_eq!(bench.answers(), [(Ok(0), 5), (Ok(0x1234), 5)]);
    assert_eq!(bench.io.wake(), Some(8));
    bench.poll(8);
    assert_eq!(bench.answers()[2..], [(Ok(0x12), 8)]);
}

/// An access to a register goes to its peripheral at the cycle, and
/// polls it, as an access by the core does.
#[test]
fn a_bus_masters_access_goes_to_the_peripheral_at_the_address_and_polls_it() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_write(0x20, Size::Word, 0).await.map(|()| 0));
    });
    bench.write(5, 0x10, 0);
    assert_eq!(bench.answers(), [(Ok(0), 5)]);
    assert_eq!(bench.probe().polls, [0, 5]);
}

impl Bench {
    /// Write to the bus master at `cycle` to start it, and say what
    /// fault that stopped the run with.
    fn master_start(&mut self, cycle: u64) -> Option<ComponentFault> {
        let access = IoAccess::Write(0x10, Size::Word, 0);
        let performed = self.performing(cycle, |io, cx| io.access(access, cx));
        assert_eq!(performed.result, Ok(Some(0)));
        performed.asked().fault
    }
}

/// An address that neither memory nor a peripheral has is a bus error,
/// which hardware answers a bus master with. The memory says what an
/// access there is, as for the core.
#[test]
fn a_bus_masters_access_to_an_address_nobody_has_is_a_bus_error() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_read(0x40, Size::Word).await);
    });
    assert_eq!(bench.master_start(5), None);
    assert_eq!(bench.answers(), [(Err(BusError { addr: 0x40 }), 5)]);
}

/// A register without a model is not passed off to the bus master as
/// a bus error: the run stops, naming the peripheral the register is
/// in.
#[test]
fn a_fault_other_than_a_bus_error_stops_the_run_and_is_not_answered() {
    let mut bench = Bench::of(|_| {
        let master = Async::new(Notes::default(), |cx| async move {
            cx.written().await;
            note(&cx, cx.bus_read(0x20, Size::Word).await);
        });
        (master, Unmodelled)
    });
    let fault = PeripheralFault::Unmodelled { what: "this register" };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(bench.master_start(5), Some(fault));
    assert_eq!(bench.answers(), []);
}

/// One that models several alike faults with the name of the one at the
/// address.
#[test]
fn a_fault_of_a_part_of_a_peripheral_has_the_parts_name() {
    let mut bench = Bench::of(|_| (Probe::default(), Unmodelled));
    for (addr, name) in [(0x20, "SECOND"), (0x60, "PART"), (0x63, "PART")] {
        for access in [IoAccess::Read(addr, Size::Byte), IoAccess::Write(addr, Size::Byte, 0)] {
            let fault = PeripheralFault::Unmodelled { what: "this register" };
            let fault = ComponentFault::Peripheral { peripheral: name.into(), fault };
            assert_eq!(bench.at(5, |io, cx| io.access(access, cx)), Err(fault));
        }
    }
}

/// A core's memory that does not say what a bus master's access to it
/// does is not silently read or written.
#[test]
fn a_memory_that_does_not_say_what_a_bus_masters_access_does_faults() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_read(RAM, Size::Word).await);
    });
    bench.mem = Box::new(Unsaid::default());
    assert_eq!(bench.master_start(5), Some(ComponentFault::Unmodelled { what: MASTER }));
    assert_eq!(bench.answers(), []);
}

/// Where a memory has nothing, a bus master's access goes to the
/// peripherals, whether or not the memory says what one does.
#[test]
fn a_memory_that_does_not_say_what_a_bus_masters_access_does_faults_only_where_it_has_memory() {
    let mut mem = Unsaid::default();
    let fault = ComponentFault::Unmodelled { what: MASTER };
    assert_eq!(mem.master_read(RAM, Size::Word), Some(Err(fault.clone())));
    assert_eq!(mem.master_write(RAM, Size::Word, 1), Some(Err(fault)));
    assert_eq!(mem.master_read(0x10, Size::Word), None);
    assert_eq!(mem.master_write(0x10, Size::Word, 1), None);
    assert_eq!(mem.debug_read(RAM, Size::Word), Some(0), "and the write did nothing");
}

/// Registers that answer a read three cycles later, with its address, and
/// remember the cycle that each access came at, and its rights. Writing
/// [`HALT`] halts the core, and is not deferred.
#[derive(Clone, Default)]
struct Slow {
    accesses: Vec<(u32, u64)>,
    rights: Vec<Rights>,
}

impl MemoryMapped for Slow {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.accesses.push((addr, cx.cycle));
        self.rights.push(cx.rights());
        Ok(0)
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.accesses.push((addr, cx.cycle));
        self.rights.push(cx.rights());
        if value == HALT {
            cx.core_halt(2);
        }
        Ok(())
    }
}

impl Registers for Slow {}

impl Bench {
    /// A bus master at 0x10 that does what `function` says once it is written
    /// to, and `other` at 0x20.
    fn with_master_and<F>(
        other: impl Peripheral,
        function: impl Fn(Cx<Notes>) -> F + Clone + Send + 'static,
    ) -> Bench
    where
        F: Future<Output = ()> + Send + 'static,
    {
        Bench::of(|_| {
            let master = Async::new(Notes::default(), move |cx: Cx<Notes>| {
                let function = function.clone();
                async move {
                    cx.written().await;
                    function(cx).await;
                }
            });
            (master, other)
        })
    }

    /// One with [`Slow`] at 0x20.
    fn with_slow<F>(function: impl Fn(Cx<Notes>) -> F + Clone + Send + 'static) -> Bench
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let slow = Async::new(Slow::default(), |cx: Cx<Slow>| async move {
            loop {
                let access = cx.deferred().await;
                let addr = access.addr;
                cx.clocks(3).await;
                cx.answer(access, Ok(addr));
            }
        });
        Bench::with_master_and(slow, function)
    }

    /// One where 0x20 answers an access with what a read of 0x23 gives.
    fn with_slow_memory() -> Bench {
        let slow = Async::new(Slow::default(), |cx: Cx<Slow>| async move {
            let access = cx.deferred().await;
            let read = cx.bus_read(0x23, Size::Word).await;
            cx.answer(access, Ok(read.unwrap()));
        });
        Bench::with_master_and(slow, |_| async {})
    }

    /// One whose master reads 0x20.
    fn with_slow_read() -> Bench {
        Bench::with_slow(|cx| async move { note(&cx, cx.bus_read(0x20, Size::Word).await) })
    }

    /// The accesses that [`Slow`] had.
    fn slow(&self) -> Vec<(u32, u64)> {
        self.io.peripherals.typed::<Async<Slow>>(self.ids[1]).regs(|slow| slow.accesses.clone())
    }

    /// Have the core make `access` at `cycle`. Whether it waits.
    fn core_waits(&mut self, cycle: u64, access: IoAccess) -> bool {
        let performed = self.performing(cycle, |io, cx| io.access(access, cx));
        assert_eq!(performed.result, Ok(Some(0)));
        let deferred = performed.deferred;
        assert_eq!(performed.asked().fault, None);
        deferred
    }

    /// Poll at `cycle`. What the core waits for reads, if it is answered.
    fn core_answer(&mut self, cycle: u64) -> Option<Result<u32, ComponentFault>> {
        self.performing(cycle, |_, _| ((), Also::Nothing)).asked().answers[0].take()
    }
}

/// The rights of an access that is neither Secure nor privileged, and of those
/// that are one of them.
const NONE: Rights = Rights { secure: false, privileged: false };
const SECURE: Rights = Rights { secure: true, privileged: false };
const PRIVILEGED: Rights = Rights { secure: false, privileged: true };

impl Bench {
    /// The rights of the accesses that [`Slow`] had.
    fn slow_rights(&self) -> Vec<Rights> {
        self.io.peripherals.typed::<Async<Slow>>(self.ids[1]).regs(|slow| slow.rights.clone())
    }
}

/// A bus master's access has the rights that it is given, or all.
#[test]
fn a_peripheral_sees_the_rights_of_a_bus_masters_access() {
    let mut bench = Bench::with_slow(|cx| async move {
        for rights in [NONE, SECURE, PRIVILEGED] {
            note(&cx, cx.bus_write_as(rights, 0x20, Size::Word, 0).await.map(|()| 0));
        }
        note(&cx, cx.bus_write(0x20, Size::Word, 0).await.map(|()| 0));
        note(&cx, cx.bus_read_as(PRIVILEGED, 0x20, Size::Word).await);
        note(&cx, cx.bus_read(0x20, Size::Word).await);
    });
    bench.master_start(5);
    bench.poll(8);
    let all = Rights::ALL;
    assert_eq!(bench.slow_rights(), [NONE, SECURE, PRIVILEGED, all, PRIVILEGED, all]);
}

/// The function that answers an access has its rights.
#[test]
fn a_deferred_access_has_its_rights() {
    let slow = Async::new(Slow::default(), |cx: Cx<Slow>| async move {
        loop {
            let access = cx.deferred().await;
            cx.clocks(3).await;
            let bits = u32::from(access.rights.secure) | u32::from(access.rights.privileged) << 1;
            cx.answer(access, Ok(bits));
        }
    });
    let mut bench = Bench::with_master_and(slow, |cx| async move {
        for rights in [NONE, SECURE, PRIVILEGED, Rights::ALL] {
            note(&cx, cx.bus_read_as(rights, 0x20, Size::Word).await);
        }
    });
    bench.master_start(5);
    for cycle in [8, 11, 14, 17] {
        bench.poll(cycle);
    }
    assert_eq!(bench.answers(), [(Ok(0), 8), (Ok(1), 11), (Ok(2), 14), (Ok(3), 17)]);
}

/// The accesses that wait for a peripheral that has one to answer keep their
/// rights, those of the core and of a bus master, and change nobody else's.
#[test]
fn an_access_that_waits_keeps_its_rights() {
    let mut bench = Bench::with_slow(|cx| async move {
        note(&cx, cx.bus_read_as(SECURE, 0x20, Size::Word).await);
    });
    let performed = bench.performing(4, |io, cx| {
        let by = cx.rights_set(NONE);
        let made = io.access(READ_21, cx);
        assert_eq!(cx.rights_set(by), NONE);
        made
    });
    assert!(performed.deferred);
    bench.master_start(5);
    assert!(bench.core_answer(7).is_some());
    assert_eq!(bench.slow_rights(), [NONE, SECURE]);

    let mut bench = Bench::with_slow_read();
    bench.master_start(5);
    let performed = bench.performing(6, |io, cx| {
        cx.rights_set(PRIVILEGED);
        io.access(READ_21, cx)
    });
    assert!(performed.deferred);
    bench.at(8, |_, cx| {
        assert_eq!(cx.rights(), Rights::ALL);
        ((), Also::Nothing)
    });
    assert_eq!(bench.slow_rights(), [Rights::ALL, PRIVILEGED]);
}

/// What the memory refuses goes to the peripheral at the address, or is a bus
/// error where there is none.
#[test]
fn a_bus_masters_access_that_the_memory_refuses_goes_to_the_peripherals() {
    for (rights, answer) in [(SECURE, Ok(0x5A)), (PRIVILEGED, Err(BusError { addr: RAM }))] {
        let mut bench = Bench::with_master(move |cx| async move {
            note(&cx, cx.bus_write_as(rights, RAM, Size::Byte, 0x5A).await.map(|()| 0x5A));
            note(&cx, cx.bus_read_as(rights, RAM, Size::Byte).await);
        });
        bench.mem = Box::new(Ram { secure: true, ..Ram::default() });
        assert_eq!(bench.master_start(5), None);
        assert_eq!(bench.answers(), [(answer, 5), (answer, 5)]);
    }
}

/// Refuses every access with a bus error, but answers for the RAM.
#[derive(Clone)]
struct Refusing;

impl MemoryMapped for Refusing {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Refused { addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Refused { addr })
    }
}

impl Registers for Refusing {}

#[test]
fn a_bus_master_gets_a_bus_error_where_a_peripheral_refuses_its_access() {
    let refusing = Async::new(Refusing, |_| async {});
    let mut bench = Bench::with_master_and(refusing, |cx| async move {
        note(&cx, cx.bus_read(0x20, Size::Word).await);
        note(&cx, cx.bus_write(0x24, Size::Word, 1).await.map(|()| 0));
    });
    assert_eq!(bench.master_start(5), None);
    assert_eq!(
        bench.answers(),
        [(Err(BusError { addr: 0x20 }), 5), (Err(BusError { addr: 0x24 }), 5)]
    );
}

/// Without that, it would be asked for the answer to its own access.
#[test]
fn a_memory_refuses_nothing_of_the_peripheral_that_has_its_address() {
    for owner in [0, 1] {
        let mut bench = Bench::with_master(|cx| async move {
            note(&cx, cx.bus_write_as(NONE, RAM, Size::Byte, 0x5A).await.map(|()| 0));
            note(&cx, cx.bus_read_as(NONE, RAM, Size::Byte).await);
        });
        bench.mem = Box::new(Ram { secure: true, ..Ram::default() });
        bench.io.map.claim(RAM, RAM + 0xF, bench.ids[owner]);
        bench.master_start(5);
        let went_to_ram = bench.answers() == [(Ok(0), 5), (Ok(0x5A), 5)];
        assert_eq!(went_to_ram, owner == 0);
    }
}

const READ_21: IoAccess = IoAccess::Read(0x21, Size::Word);

#[test]
fn a_peripheral_can_answer_a_bus_masters_access_later() {
    let mut bench = Bench::with_slow_read();
    assert_eq!(bench.master_start(5), None);
    bench.poll(7);
    assert_eq!(bench.answers(), []);
    assert_eq!(bench.core_answer(8), None, "the core waits for nothing");
    assert_eq!(bench.answers(), [(Ok(0x20), 8)]);
}

/// A peripheral that stalls the bus stalls it for whoever comes next, too.
#[test]
fn an_access_of_the_core_waits_for_the_bus_masters_before_it() {
    let mut bench = Bench::with_slow_read();
    bench.master_start(5);
    assert!(bench.core_waits(6, READ_21));
    assert_eq!(bench.core_answer(8), None);
    assert_eq!(bench.answers(), [(Ok(0x20), 8)]);
    assert_eq!(bench.core_answer(11), Some(Ok(0x21)));
    assert_eq!(bench.slow(), [(0x20, 5), (0x21, 8)]);
}

#[test]
fn an_access_of_a_bus_master_waits_for_the_cores_before_it() {
    let mut bench = Bench::with_slow_read();
    assert!(bench.core_waits(5, READ_21));
    assert_eq!(bench.master_start(6), None);
    assert_eq!(bench.core_answer(8), Some(Ok(0x21)));
    assert_eq!(bench.core_answer(11), None);
    assert_eq!(bench.answers(), [(Ok(0x20), 11)]);
    assert_eq!(bench.slow(), [(0x21, 5), (0x20, 8)]);
}

/// A flash that opens reads the word that the core waits for.
#[test]
fn a_peripheral_that_stalls_the_bus_can_read_its_memory_for_the_answer() {
    let mut bench = Bench::with_slow_memory();
    bench.mem = Box::new(Ram { open: true, ..Ram::default() });
    let answer = bench.performing(5, |io, cx| io.access(READ_21, cx)).asked().answers[0].take();
    assert_eq!(answer, Some(Ok(0x1234)));
}

/// It would wait for itself.
#[test]
fn a_peripheral_that_stalls_the_bus_does_not_wait_for_its_own_registers() {
    let mut bench = Bench::with_slow_memory();
    let what = "an access of its own to it that waits for its answer to another";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(bench.performing(5, |io, cx| io.access(READ_21, cx)).asked().fault, Some(fault));
}

/// The access of the core's that was queued does then what it would have done
/// at once.
#[test]
fn a_queued_access_of_the_core_that_is_not_deferred_is_answered_as_it_is_made() {
    let mut bench = Bench::with_slow_read();
    bench.master_start(5);
    assert!(bench.core_waits(6, IoAccess::Write(0x21, Size::Word, HALT)));
    let performed = bench.performing(8, |_, _| ((), Also::Nothing));
    let [halt, _] = performed.halts;
    let [answer, _] = performed.asked().answers;
    assert_eq!((answer, halt), (Some(Ok(0)), 2));
    assert_eq!(bench.slow(), [(0x20, 5), (0x21, 8)]);
}

#[test]
fn accesses_of_bus_masters_to_a_peripheral_that_stalls_the_bus_are_made_in_order() {
    let mut bench = Bench::with_slow(|cx| async move {
        let read = async |addr| {
            let answer = cx.bus_read(addr, Size::Word).await;
            note(&cx, answer);
        };
        join(read(0x20), join(read(0x22), read(0x21))).await;
    });
    bench.master_start(5);
    for cycle in [8, 11, 14] {
        bench.poll(cycle);
    }
    assert_eq!(bench.answers(), [(Ok(0x20), 8), (Ok(0x22), 11), (Ok(0x21), 14)]);
    assert_eq!(bench.slow(), [(0x20, 5), (0x22, 8), (0x21, 11)]);
}

/// The core is reset alone while its access is queued.
#[test]
fn a_queued_access_that_the_core_abandons_is_not_made() {
    let mut bench = Bench::with_slow_read();
    bench.master_start(5);
    assert!(bench.core_waits(6, READ_21));
    bench.at(7, |io, _| (io.answer_drop(0), Also::Nothing));
    assert_eq!(bench.core_answer(8), None);
    assert_eq!(bench.core_answer(11), None);
    assert_eq!(bench.slow(), [(0x20, 5)]);
    assert_eq!(bench.answers(), [(Ok(0x20), 8)]);
}

/// The answer to an access whose wait is gone goes to nobody, and does not hold
/// up the next.
#[test]
fn a_deferred_access_whose_wait_is_gone_is_answered_to_nobody() {
    let mut bench = Bench::with_slow(|cx| async move {
        let read = async { cx.bus_read(0x20, Size::Word).await.map(drop) };
        let cycle = async {
            cx.clocks(1).await;
            Ok(())
        };
        type Either<'a> = Pin<Box<dyn Future<Output = Result<(), BusError>> + Send + 'a>>;
        let either: [Either; 2] = [Box::pin(read), Box::pin(cycle)];
        first(either).await.1.unwrap();
        note(&cx, cx.bus_read(0x21, Size::Word).await);
    });
    bench.master_start(5);
    for cycle in [6, 8, 11] {
        bench.poll(cycle);
    }
    assert_eq!(bench.answers(), [(Ok(0x21), 11)]);
    assert!(bench.io.answers.is_empty());
}

#[test]
fn a_reset_forgets_the_accesses_that_wait_for_an_answer() {
    let mut bench = Bench::with_slow_read();
    bench.master_start(5);
    assert!(bench.core_waits(6, READ_21));
    bench.at(7, |io, cx| io.reset(Reset::External, cx)).unwrap();
    assert_eq!(bench.core_answer(8), None);
    assert!(!bench.io.stalls(bench.ids[1]));
}

/// A bus master would wait for ever.
#[test]
fn a_reset_of_a_peripheral_that_a_bus_master_waits_for_is_not_modelled() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_write(0x20, Size::Word, DEFER).await.map(|()| 0));
    });
    bench.master_start(5);
    let hold = |_: &mut Io, cx: &mut BusCx| (cx.peripheral_reset(0x20, true), Also::Nothing);
    let what = "a reset of it while a bus master waits for its answer";
    let fault = PeripheralFault::Unmodelled { what };
    let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
    assert_eq!(bench.performing(6, hold).asked().fault, Some(fault));
}

#[test]
fn a_bus_masters_write_that_changes_what_the_peripherals_share_polls_them() {
    let mut bench = Bench::with_master(|cx| async move {
        // To its own register: the probe is polled only because what
        // the peripherals share changed.
        note(&cx, cx.bus_write(0x10, Size::Word, SHARE).await.map(|()| 0));
    });
    bench.write(5, 0x10, 0);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.probe().polls, [0, 5]);
    assert_eq!(bench.answers(), [(Ok(0), 5)]);
}

#[test]
fn a_bus_masters_write_that_changes_what_they_share_does_not_poll_one_that_ignores_it() {
    let ignorant = Probe { ignores_shared: true, ..Probe::default() };
    let mut bench = Bench::of(|_| {
        let master = Async::new(Notes::default(), |cx| async move {
            cx.written().await;
            note(&cx, cx.bus_write(0x10, Size::Word, SHARE).await.map(|()| 0));
        });
        (master, ignorant)
    });
    bench.write(5, 0x10, 0);
    assert_eq!(bench.shared, 1);
    assert_eq!(bench.probe().polls, [0]);
}

/// The model has no way for a bus master's write to change the clock,
/// so the run stops.
#[test]
fn a_bus_masters_write_that_changes_the_clock_is_not_modelled() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_write(0x20, Size::Word, CLOCK).await.map(|()| 0));
    });
    let access = IoAccess::Write(0x10, Size::Word, 0);
    let AskedOfChip { frequency, fault, .. } =
        bench.performing(5, |io, cx| io.access(access, cx)).asked();
    assert_eq!(frequency, None);
    let what = "a bus master's write that changes the clock";
    assert_eq!(fault, Some(ComponentFault::Unmodelled { what }));
    assert_eq!(bench.answers(), []);
}

/// Only an instruction of the core's can halt the core after it.
#[test]
fn a_bus_masters_access_that_halts_the_core_is_not_modelled() {
    let mut bench = Bench::with_master(|cx| async move {
        note(&cx, cx.bus_write(0x20, Size::Word, HALT).await.map(|()| 0));
    });
    let access = IoAccess::Write(0x10, Size::Word, 0);
    let performed = bench.performing(5, |io, cx| io.access(access, cx));
    assert_eq!(performed.halts[0], 0);
    let fault = performed.asked().fault;
    let what = "a bus master's access that halts the core";
    assert_eq!(fault, Some(ComponentFault::Unmodelled { what }));
    assert_eq!(bench.answers(), []);
}

/// Accesses are made in the order they were asked for, and once asked
/// for, an access is made, whatever becomes of its wait.
#[test]
fn an_access_that_is_asked_for_is_made_even_if_its_wait_is_gone() {
    let mut bench = Bench::with_master(|cx| async move {
        let write = |value| cx.bus_write(RAM, Size::Byte, value);
        let (_, written) = first([Box::pin(write(1)), Box::pin(write(2))]).await;
        written.unwrap();
        note(&cx, cx.bus_read(RAM, Size::Byte).await);
    });
    bench.write(5, 0x10, 0);
    assert_eq!(bench.answers(), [(Ok(2), 5)]);
    assert!(bench.io.answers.is_empty(), "the answer to the lost wait is forgotten");
}

/// Asks for a read of [`RAM`] at its second poll, and takes the answer
/// only at its fourth.
#[derive(Default)]
struct Late {
    polls: u32,
    waker: Option<Waker>,
    answer: Option<Result<u32, BusError>>,
}

impl MemoryMapped for Late {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Late {
    fn poll(&mut self, cx: &mut BusCx) {
        self.polls += 1;
        match self.polls {
            2 => {
                let waker = self.waker.clone().unwrap();
                cx.wait(WaitRequest::Access(
                    7,
                    IoAccess::Read(RAM, Size::Byte),
                    Rights::ALL,
                    waker,
                ));
            }
            4 => self.answer = cx.bus_answer(7),
            _ => {}
        }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }
}

/// A wait that is not over yet when its answer comes, as one that its
/// peripheral does not poll then, finds it at a later poll.
#[test]
fn an_answer_waits_for_the_wait_that_asked_for_it() {
    let mut bench = Bench::of(|_| (Late::default(), Probe::default()));
    assert_eq!(bench.mem.debug_write(RAM, Size::Byte, 0x5A), Some(Ok(())));
    bench.write(2, 0x10, 0);
    let late = bench.io.peripherals.typed::<Late>(bench.ids[0]);
    assert_eq!((late.polls, late.answer), (3, None), "woken at cycle 2 for its answer");
    bench.write(4, 0x10, 0);
    let late = bench.io.peripherals.typed::<Late>(bench.ids[0]);
    assert_eq!((late.polls, late.answer), (4, Some(Ok(0x5A))));
}

/// A model that asks for access after access at one cycle is caught:
/// a real bus master spends cycles on each.
#[test]
#[should_panic(expected = "bus masters ask for more than 1000 accesses at cycle 5")]
fn a_bus_master_that_never_lets_a_cycle_pass_is_caught() {
    let mut bench = Bench::with_master(|cx| async move {
        loop {
            let _ = cx.bus_read(RAM, Size::Word).await;
        }
    });
    bench.write(5, 0x10, 0);
}

/// A peripheral that finds several things it does not model while it
/// is polled stops the run with the first.
#[test]
fn a_peripheral_stops_the_run_with_the_first_fault_found_while_polled() {
    let mut bench = Bench::with_function(|cx, _| async move {
        cx.until(5).await;
        cx.fault(PeripheralFault::Unmodelled { what: "the first" });
        cx.fault(PeripheralFault::Unmodelled { what: "the second" });
    });
    assert_eq!(bench.performing(4, |_, _| ((), Also::Nothing)).asked().fault, None);
    let fault = bench.performing(5, |_, _| ((), Also::Nothing)).asked().fault;
    let first = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled { what: "the first" },
    };
    assert_eq!(fault, Some(first));
}

/// A peripheral polled on its own has no bus: one that asks for an
/// access there is told so, rather than left waiting for ever.
#[test]
#[should_panic(expected = "a peripheral polled by hand has no bus to make an access on")]
fn a_peripheral_polled_by_hand_has_no_bus() {
    let mut master = Async::new(Notes::default(), |cx| async move {
        let _ = cx.bus_read(RAM, Size::Word).await;
    });
    let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
    let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
    crate::peripheral::Waits::default().poll(&mut master, &mut cx);
}

/// A peripheral whose reads can be told ahead: the address, plus the
/// cycle, plus what the peripherals share.
struct Peeked;

impl MemoryMapped for Peeked {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the chip peeks")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the chip peeks")
    }

    fn peek(&self, addr: u32, _: Size, cx: &PeekCx) -> Option<u32> {
        Some(addr + cx.cycle as u32 + cx.shared::<u32>())
    }
}

impl Peripheral for Peeked {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// A chip asks the peripheral at the address what a read will read, at
/// the cycle given, with what the peripherals share. Where there is
/// none, nobody can tell.
#[test]
fn a_peek_asks_the_peripheral_at_the_address() {
    let mut peripherals = Peripherals::new();
    let id = peripherals.push("PEEKED", Peeked);
    let mut map = AddressMap::new();
    map.claim(0x10, 0x13, id);
    let chip =
        Chip::new(Io::new(peripherals, map), 1_000_000).with_shared(SharedState::new(100_u32));
    assert_eq!(chip.peek(0x10, Size::Word, 7), Some(0x10 + 7 + 100));
    assert_eq!(chip.peek(0x20, Size::Word, 7), None);
}

#[test]
fn a_pad_a_chip_does_not_have_names_those_it_has() {
    let error = NoSuchPad {
        chip: "ATmega328P".into(),
        pad: "PB9".into(),
        pads: vec!["PB0".into(), "PB1".into()],
    };
    let message = "the ATmega328P has no pad PB9. Its pads are PB0, PB1";
    assert_eq!(error.to_string(), message);
    let build = BuildError::from(error.clone());
    assert_eq!(build.to_string(), message);
    let source = std::error::Error::source(&build).unwrap();
    assert_eq!(source.downcast_ref(), Some(&error));
}

#[test]
fn a_chip_configured_so_it_cannot_run_says_why() {
    let error = BuildError::Config { chip: "ATtiny85".into(), why: "no clock on CLKI".into() };
    assert_eq!(error.to_string(), "cannot build the ATtiny85: no clock on CLKI");
}

/// A core that says only what every core must. A reset counts in the first
/// byte of its memory.
struct Bare;

impl Core for Bare {
    type Memory = Ram;
    type Config = ();

    fn build(_: &mut Builder, (): (), _: Wiring) -> Result<Machine<Self>, BuildError> {
        unreachable!("these tests only ask the core")
    }

    fn now(&self) -> u64 {
        0
    }

    fn reset(&mut self, mem: &mut Ram) {
        mem.bytes[0] += 1;
    }

    fn advance(&mut self, _: &Lines, _: &mut Ram, _: &Chip) -> Result<Step, ComponentFault> {
        unreachable!("these tests only ask the core")
    }

    fn resume(
        &mut self,
        _: Result<u32, ComponentFault>,
        _: &mut Ram,
        _: &Chip,
    ) -> Result<Step, ComponentFault> {
        unreachable!("these tests only ask the core")
    }

    fn has_work(&mut self, _: &Lines) -> bool {
        false
    }

    fn skip_until(&mut self, _: u64) {}
}

#[test]
fn a_core_has_nothing_of_its_own_to_do_unless_it_says() {
    assert_eq!(Bare.next_event(), None);
}

#[test]
#[should_panic(expected = "a core count a clock that it cannot")]
fn a_core_counts_no_clock_but_its_own_unless_it_says() {
    let clock = Clock::new(1_000_000);
    Bare.count_set(DomainCount::new(clock.clone(), clock));
}

#[test]
fn a_core_keeps_nothing_through_an_outage_unless_it_says() {
    let mut ram = Ram::default();
    Bare.power_on(&mut ram);
    assert_eq!(ram.bytes[0], 1, "as at a reset");
}

#[test]
fn a_core_stops_no_clock_in_sleep_unless_it_says() {
    assert!((0..4).all(|mode| !Bare::stops_clock(mode)));
}

#[test]
fn a_memory_shows_no_other_memory_unless_it_says() {
    assert!(!Ram::default().remapped_take());
}

#[test]
#[should_panic(expected = "the core cannot start from 0x100: it starts from its reset vector")]
fn a_core_starts_only_from_its_reset_vector_unless_it_says() {
    Bare.start_from(0x100);
}

#[test]
#[should_panic(expected = "a peripheral sent an event to a core that takes none")]
fn a_core_takes_no_event_unless_it_says() {
    Bare.event_receive();
}

#[test]
#[should_panic(expected = "a peripheral gave signal 1 to a core that takes none")]
fn a_core_takes_no_signal_unless_it_says() {
    Bare.signal(SIGNAL);
}

/// A peripheral that wakes itself whenever it is polled.
#[derive(Default)]
struct Restless(Option<Waker>);

impl MemoryMapped for Restless {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Restless {
    fn poll(&mut self, _: &mut BusCx) {
        self.0.as_ref().expect("the chip gave a waker").wake_by_ref();
    }

    fn waker_set(&mut self, waker: Waker) {
        self.0 = Some(waker);
    }
}

/// A model that wakes itself without end at one cycle is caught: on
/// hardware, a cycle passes.
#[test]
#[should_panic(expected = "a peripheral keeps waking itself at cycle 0")]
fn a_peripheral_that_keeps_waking_itself_is_caught() {
    Bench::of(|_| (Restless::default(), Probe::default()));
}

/// Some bits of a register.
struct Part {
    mask: u32,
    value: u32,
}

impl MemoryMapped for Part {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.value)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.value = value & self.mask;
        Ok(())
    }
}

impl Peripheral for Part {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[test]
fn an_access_to_a_shared_register_goes_to_each_that_has_bits_of_it() {
    let part = |mask| Part { mask, value: 0 };
    let mut bench = Bench::of(|_| (part(0x0F), part(0xF0)));
    bench.write(1, 0x50, 0x125);
    let mut read = |addr| {
        let read = IoAccess::Read(addr, Size::Word);
        bench.at(2, |io, cx| io.access(read, cx))
    };
    assert_eq!([0x10, 0x20, 0x50].map(&mut read), [0x05, 0x20, 0x25].map(|value| Ok(Some(value))));
}

#[test]
fn an_access_to_a_shared_register_polls_the_peripherals_that_have_it() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    bench.write(5, 0x50, 0);
    assert_eq!(bench.polls(), [[0, 5], [0, 5]]);
}

#[test]
fn a_shared_register_whose_answer_would_come_later_faults() {
    let mut bench = Bench::new(Probe::default(), Probe::default());
    let write = IoAccess::Write(0x50, Size::Word, DEFER);
    let fault = ComponentFault::Peripheral {
        peripheral: "FIRST".into(),
        fault: PeripheralFault::Unmodelled {
            what: "a later answer to an access to a register that it shares",
        },
    };
    assert_eq!(bench.at(5, |io, cx| io.access(write, cx)), Err(fault));
}

/// A core that writes to the peripheral at 0 as its first instruction, and then
/// counts a cycle with each.
struct Runner(u64);

impl Core for Runner {
    type Memory = Ram;
    type Config = ();

    fn build(_: &mut Builder, (): (), _: Wiring) -> Result<Machine<Self>, BuildError> {
        unreachable!("these tests put the parts together")
    }

    fn now(&self) -> u64 {
        self.0
    }

    fn reset(&mut self, _: &mut Ram) {}

    fn advance(&mut self, _: &Lines, _: &mut Ram, _: &Chip) -> Result<Step, ComponentFault> {
        self.0 += 1;
        let write = Request::Access(IoAccess::Write(0, Size::Byte, 0));
        Ok(if self.0 == 1 { Step::Waiting(1, write) } else { Step::Running })
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        _: &mut Ram,
        _: &Chip,
    ) -> Result<Step, ComponentFault> {
        answer?;
        self.0 += 1;
        Ok(Step::Running)
    }

    fn has_work(&mut self, _: &Lines) -> bool {
        false
    }

    fn skip_until(&mut self, cycle: u64) {
        self.0 = self.0.max(cycle);
    }
}

/// Puts the next edge of the clock off for a day when it is written to.
#[derive(Clone)]
struct Stops;

impl MemoryMapped for Stops {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.clock_switch(cx.cycle + 1, 1_000_000, Time::from_ms(24 * 3600 * 1000));
        Ok(())
    }
}

impl Registers for Stops {}

/// The cores wait for an edge that a change of the clock put off, rather than
/// run ahead to it: what happens until then may bring it forward. Nothing past
/// the end of a run happens before the next one.
#[test]
fn a_core_waits_for_an_edge_that_was_put_off() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let start = sim.net_add("START");
    let mut peripherals = Peripherals::new();
    let stops = Async::new(Stops, move |cx: Cx<Stops>| async move {
        cx.changed(start).await;
        cx.access(|_, bus| bus.clock_switch(2, 1_000_000, bus.moment() + Time::from_us(7)));
        std::future::pending::<()>().await;
    });
    let id = peripherals.push("STOPS", stops.between_edges());
    let mut map = AddressMap::new();
    map.claim(0, 0, id);
    let chip = Chip::new(Io::new(peripherals, map), 1_000_000);
    let memory = Ram { bytes: [0; 16], open: false, secure: false };
    let machine = Machine::new("RUNNER", Runner(0), memory, chip, BTreeMap::new());
    let chip = sim.component_build("U1", None).on(rails).cpu_add(machine);
    let button =
        sim.component_build("S1", None).on(rails).driver_add(start, Electrical::PLACEHOLDER);
    for ms in 1..=3 {
        sim.advance_to(Time::from_ms(ms)).unwrap();
        assert_eq!((sim.now(), sim.get(chip).cycles()), (Time::from_ms(ms), 2));
    }
    sim.drive(button, Drive::High);
    sim.advance_to(Time::from_ms(3) + Time::from_us(5)).unwrap();
    assert_eq!(sim.get(chip).cycles(), 2);
    sim.advance_to(Time::from_ms(3) + Time::from_us(17)).unwrap();
    assert_eq!(sim.get(chip).cycles(), 2 + 10);
}
