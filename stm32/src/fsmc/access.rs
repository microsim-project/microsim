//! The accesses of the FSMC to a memory, as its pins have them: figures 121 to
//! 135 of RM0456 rev 7, 139 and 140 for a NAND flash, and for the synchronous
//! ones figures 57 to 60 of DS13086 rev 10.

use std::pin::Pin;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};

use super::nand::Cycle;
use super::{BY, Clock, Drivers, FIFO, Phases, Regs, Waiting};
use crate::Shared;

/// How data is read: table 128 of DS13086 rev 10 has 15 ns for tsu(Data_NOE),
/// and 0 for th(Data_NOE).
const SETUP: Time = Time::from_ns(15);

/// The set-up times of data that differ by chip.
#[derive(Clone, Copy, Debug)]
pub(super) struct Setups {
    /// tsu(D-NOE) for a NAND flash.
    nand: Time,
    /// tsu(DV-CLKH).
    clock: Time,
}

/// DS13086 rev 10 tables 140 and 136 to 139.
pub(super) const U585: Setups = Setups { nand: Time::from_ns(10), clock: Time::from_ns(3) };
/// DS13633 rev 3.
pub(super) const U595: Setups = Setups { nand: Time::from_ns(13), clock: Time::from_ns(4) };

/// The same tables: tsu(NWAIT-CLKH) for a read and for a write.
const WAIT_SETUP: [Time; 2] = [Time::from_ns(1), Time::from_ns(3)];

/// The cycles of FMC_CLK after the data of a synchronous read: ES0499 rev 12
/// section 2.5.1.
const DUMMIES: u64 = 2;

/// The FSMC ends an access that long after NWAIT, or looks at it that long
/// before the end.
const WAIT: u64 = 4;

const MISSED: &str =
    "a read of a busy NAND flash with a short MEMSET and ATTHOLD (ES0499 rev 12 section 2.5.2)";

/// The modes of section 27.6.4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Mode {
    One,
    Two,
    A,
    B,
    C,
    D,
    Multiplexed,
}

impl Mode {
    /// Whether NL, which is NADV, is low in the address setup phase.
    fn has_valid(self) -> bool {
        !matches!(self, Mode::One | Mode::A)
    }

    /// Whether NOE falls with NE.
    fn reads_at_once(self) -> bool {
        matches!(self, Mode::One | Mode::Two | Mode::B)
    }
}

/// How an asynchronous access goes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Asynchronous {
    pub mode: Mode,
    pub phases: Phases,
    /// The level of NWAIT that has the FSMC wait, if it looks at it.
    pub wait: Option<bool>,
}

/// How a synchronous access goes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Burst {
    /// The period of FMC_CLK, in cycles of HCLK.
    pub period: u64,
    /// The rising edge of FMC_CLK that the first data come with, if the one
    /// that has the address is 0.
    pub first: u64,
    /// The level of NWAIT that has the FSMC wait, if it looks at it.
    pub wait: Option<bool>,
    /// NWAIT speaks of the next edge.
    pub is_early: bool,
    pub is_multiplexed: bool,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum Manner {
    Asynchronous(Asynchronous),
    Synchronous(Burst),
    Nand(Cycle),
}

/// An access of the bus.
#[derive(Clone, Debug)]
pub(super) struct Access {
    pub addr: u32,
    pub bytes: usize,
    /// What it writes, if it is a write.
    pub value: Option<u32>,
    pub by_core: bool,
    /// The bank, from 0. That of the NAND flash is [`super::NAND`].
    pub bank: usize,
    /// The bytes that the memory has at an address.
    pub width: usize,
    pub manner: Manner,
    /// NE stays high for that long after the access.
    pub turn: u64,
    /// The cycles after which NE has to rise, if they are counted.
    pub count: Option<u64>,
    /// The memory takes NBL.
    pub has_lanes: bool,
    /// A write that arrives while this one is made corrupts it.
    pub is_suspect: bool,
}

impl Access {
    pub fn is_synchronous(&self) -> bool {
        matches!(self.manner, Manner::Synchronous(_))
    }

    /// The address in the memory. Table 214: one of 16 bits gets HADDR\[25:1\].
    fn place(&self, address: u32) -> u32 {
        (address & (super::BANK_SIZE - 1)) / self.width as u32
    }

    /// The part of the access at `address`: the bytes of it on D0 to D7 and on
    /// D8 to D15, as indices of its own.
    fn lanes(&self, address: u32) -> [Option<usize>; 2] {
        std::array::from_fn(|lane| {
            let index = (address as usize + lane).checked_sub(self.addr as usize)?;
            (lane < self.width && index < self.bytes).then_some(index)
        })
    }
}

/// Make the accesses, watch INT, and run FMC_CLK if CCLKEN has it run by
/// itself.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let all: [Pin<Box<dyn Future<Output = ()> + Send + '_>>; 3] =
        [Box::pin(clock(&cx)), Box::pin(interrupt(&cx)), Box::pin(accesses(&cx))];
    first(all).await;
}

/// How long FMC_CLK is low in a period.
fn low(period: u64) -> u64 {
    period - period / 2
}

/// Run FMC_CLK while CCLKEN is set.
async fn clock(cx: &Cx<Regs>) {
    let clk = cx.regs(|regs| regs.drivers.clk);
    cx.drive(clk, Drive::Low);
    loop {
        let falls = cx.now();
        let clock = cx.regs(|regs| {
            regs.clock = regs.period().map(|period| Clock { falls, period });
            regs.clock
        });
        let Some(Clock { period, .. }) = clock else {
            cx.written().await;
            continue;
        };
        cx.until(falls + low(period)).await;
        // Without its clock in RCC, the controller stands still.
        if cx.access(|regs, bus| regs.gate.is_on(bus)) {
            cx.drive(clk, Drive::High);
        }
        cx.until(falls + period).await;
        cx.drive(clk, Drive::Low);
    }
}

/// Set the flags of FMC_SR as INT changes.
async fn interrupt(cx: &Cx<Regs>) {
    let int = cx.regs(|regs| regs.int);
    loop {
        let changed = cx.changed(int);
        let level = cx.level(int);
        cx.access(|regs, bus| {
            if !regs.gate.is_on(bus) {
                return;
            }
            let finding = Finding::unclear_input(level, int, bus.moment(), "FMC_INT");
            if let Some(finding) = finding.filter(|_| regs.nand.has_enabled()) {
                bus.report(finding);
            }
            regs.nand.level_note(level.bit() == Some(true));
        });
        first([changed, cx.written()]).await;
    }
}

/// Make the accesses, one after the other.
async fn accesses(cx: &Cx<Regs>) {
    let mut bus = Bus::new(cx);
    loop {
        let Some(access) = cx.regs(|regs| regs.next()) else {
            cx.written().await;
            continue;
        };
        cx.regs(|regs| regs.is_busy = true);
        bus.make(&access).await;
        cx.regs(|regs| regs.is_busy = false);
        if access.value.is_some() {
            written(cx).await;
        }
        cx.access(Regs::note);
    }
}

/// The first write of the FIFO is through: answer the one that waited for it.
async fn written(cx: &Cx<Regs>) {
    let answers = cx.regs(|regs| {
        regs.fifo.pop_front();
        let answers = match regs.waiting.take() {
            Some(Waiting::Write(access)) => {
                regs.fifo.push_back(access);
                true
            }
            Some(Waiting::Written) if regs.fifo.is_empty() => true,
            other => {
                regs.waiting = other;
                false
            }
        };
        debug_assert!(regs.fifo.len() <= FIFO);
        answers
    });
    if answers {
        let access = cx.deferred().await;
        cx.answer(access, Ok(0));
    }
}

fn level(is_high: bool) -> Drive {
    if is_high { Drive::High } else { Drive::Low }
}

/// The pins.
struct Bus<'a> {
    cx: &'a Cx<Regs>,
    drivers: Drivers,
    /// The bank of the last access, when its NE rose, and how long it has to
    /// stay high.
    last: Option<(usize, u64, u64)>,
    /// When the NE that is low fell.
    selected_at: u64,
    /// The address on A0 to A25.
    place: u32,
}

impl<'a> Bus<'a> {
    /// The pins as they are between accesses.
    fn new(cx: &'a Cx<Regs>) -> Self {
        let drivers = cx.regs(|regs| regs.drivers);
        let bus = Bus { cx, drivers, last: None, selected_at: 0, place: 0 };
        let Drivers { address, data, ne, nbl, noe, nwe, nl, clk: _ } = drivers;
        address.iter().for_each(|&driver| cx.drive(driver, Drive::Low));
        data.iter().for_each(|&driver| cx.drive(driver, Drive::HighZ));
        ne.into_iter().chain(nbl).chain([noe, nwe, nl]).for_each(|driver| bus.set(driver, true));
        bus
    }

    fn set(&self, driver: DriverId, is_high: bool) {
        self.cx.drive(driver, level(is_high));
    }

    async fn pass(&self, cycles: u64) {
        if cycles > 0 {
            self.cx.until(self.cx.now() + cycles).await;
        }
    }

    /// Make `access`, in as many parts as the width of the memory asks for.
    async fn make(&mut self, access: &Access) {
        match access.manner {
            Manner::Asynchronous(manner) => self.make_asynchronous(access, manner).await,
            Manner::Synchronous(burst) => self.make_synchronous(access, burst).await,
            Manner::Nand(cycle) => self.make_nand(access, cycle).await,
        }
    }

    /// Whether NE has been low for as long as FMC_PCSCNTR has it.
    fn is_counted_out(&self, access: &Access) -> bool {
        access.count.is_some_and(|count| self.cx.now() - self.selected_at >= count)
    }

    /// Have NE and NBL rise after an access, or after a part of it.
    fn deselect(&mut self, access: &Access) {
        self.set(self.drivers.ne[access.bank], true);
        self.drivers.nbl.iter().for_each(|&driver| self.set(driver, true));
        self.last = Some((access.bank, self.cx.now(), access.turn));
    }

    async fn make_asynchronous(&mut self, access: &Access, manner: Asynchronous) {
        let start = access.addr & !(access.width as u32 - 1);
        let end = access.addr + access.bytes as u32;
        let (mut read, mut is_selected) = (0, false);
        for address in (start..end).step_by(access.width) {
            if !is_selected {
                self.turn(access).await;
            }
            read |= self.part(access, manner, address, is_selected).await;
            let is_last = address + access.width as u32 >= end;
            if is_last && access.value.is_none() {
                self.answer(access, read).await;
            }
            self.pass(manner.phases.data_hold).await;
            self.data_release();
            is_selected = !is_last && !manner.phases.splits && !self.is_counted_out(access);
            if !is_selected {
                self.deselect(access);
            }
        }
    }

    /// Wait until NE of `access` may fall, but for NBLSET.
    async fn turn(&self, access: &Access) {
        let free = match self.last {
            Some((bank, at, turn)) if bank == access.bank => at + turn,
            _ => 0,
        };
        // The access came, or the one of another bank ended, in this cycle.
        self.cx.until(free.max(self.cx.now() + 1)).await;
    }

    /// Make the part of `access` at `address` until NOE or NWE rises, and
    /// return the bytes that it read. NE is low already if `is_selected`.
    async fn part(
        &mut self,
        access: &Access,
        manner: Asynchronous,
        address: u32,
        is_selected: bool,
    ) -> u32 {
        let Asynchronous { mode, phases, .. } = manner;
        let pins = self.drivers;
        let lanes = access.lanes(address);
        let is_write = access.value.is_some();
        let is_multiplexed = mode == Mode::Multiplexed;
        let place = access.place(address);
        self.address_set(place, is_multiplexed);
        if access.has_lanes {
            for (lane, &driver) in pins.nbl.iter().enumerate() {
                // "All memory bytes are read (NBL[1:0] are driven low during
                // read transaction)".
                let is_used = if is_write { lanes[lane].is_some() } else { lane < access.width };
                self.set(driver, !is_used);
            }
        }
        if !is_selected {
            self.pass(phases.lanes).await;
            self.set(pins.ne[access.bank], false);
            self.selected_at = self.cx.now();
        }
        if is_multiplexed {
            self.data_address_set(place);
        }
        if is_write && mode == Mode::B {
            self.set(pins.nwe, false);
        }
        if !is_write && mode.reads_at_once() {
            self.set(pins.noe, false);
        }
        if phases.address > 0 {
            self.set(pins.nl, !mode.has_valid());
            self.pass(phases.address).await;
            self.set(pins.nl, true);
        }
        if is_write && is_multiplexed {
            self.set(pins.nwe, false);
        }
        self.pass(phases.address_hold).await;
        if let Some(value) = access.value {
            self.set(pins.nwe, false);
            self.data_drive(value, lanes, access.width);
        } else {
            self.data_release();
            self.set(pins.noe, false);
        }
        self.data_pass(manner).await;
        if is_write {
            self.set(pins.nwe, true);
            return 0;
        }
        let value = self.data_read(lanes, SETUP);
        self.set(pins.noe, true);
        value
    }

    /// Make an access to the NAND flash: figure 139, for each part of it.
    async fn make_nand(&mut self, access: &Access, cycle: Cycle) {
        let pins = self.drivers;
        let end = access.addr + access.bytes as u32;
        let strobe = if access.value.is_some() { pins.nwe } else { pins.noe };
        // NCE is on both (table 28 of DS13086).
        let nce = [pins.ne[0], pins.ne[1]];
        let mut read = 0;
        for address in (access.addr & !(access.width as u32 - 1)..end).step_by(access.width) {
            self.turn(access).await;
            let lanes = access.lanes(address);
            let before = self.place;
            // ALE and CLE are bits 17 and 16 of the address, whatever the width
            // is (table 216).
            self.address_set(address & (super::BANK_SIZE - 1), false);
            nce.iter().for_each(|&driver| self.set(driver, false));
            let falls = before & !self.place;
            let clear = (0..2).filter(|latch| falls >> (16 + latch) & 1 != 0);
            let clear = clear.map(|latch| cycle.clear[latch]).max().unwrap_or(0);
            let strobes = cycle.set + if access.value.is_some() { 0 } else { clear };
            if let Some(value) = access.value {
                let sooner = cycle.high_z.min(strobes);
                self.pass(sooner).await;
                if sooner == cycle.high_z {
                    self.data_drive(value, lanes, access.width);
                }
                self.pass(strobes - sooner).await;
                self.set(strobe, false);
                let later = cycle.high_z - sooner;
                self.pass(later).await;
                if later > 0 {
                    self.data_drive(value, lanes, access.width);
                }
                self.pass(cycle.wait - later).await;
            } else {
                self.pass(strobes).await;
                self.set(strobe, false);
                self.pass(cycle.wait).await;
            }
            // "The duration of command assertion is extended if the wait signal
            // (NWAIT) is active (low)".
            if cycle.waits {
                self.ready_wait(false).await;
            }
            let data = access
                .value
                .unwrap_or_else(|| self.data_read(lanes, self.cx.regs(|regs| regs.setups).nand));
            read |= data;
            self.set(strobe, true);
            if cycle.is_data {
                let bytes = lanes.map(|lane| lane.map(|index| data.to_le_bytes()[index]));
                let bytes: Vec<u8> = bytes.into_iter().flatten().collect();
                self.cx.regs(|regs| regs.nand.ecc_add(&bytes));
            }
            if address + access.width as u32 >= end && access.value.is_none() {
                self.answer(access, read).await;
            }
            self.pass(cycle.hold).await;
            // "While waiting, the controller holds the NCE signal active
            // (low)."
            if cycle.waits {
                self.ready_wait(access.value.is_some()).await;
            }
            self.data_release();
            nce.iter().for_each(|&driver| self.set(driver, true));
            self.last = Some((access.bank, self.cx.now(), access.turn));
        }
    }

    /// Wait until NWAIT is high. A read that is pending then can be wrong, if
    /// it is `after_write`.
    async fn ready_wait(&self, after_write: bool) {
        let nwait = self.cx.regs(|regs| regs.nwait);
        let mut has_waited = false;
        loop {
            let changed = self.cx.changed(nwait);
            if self.sample(nwait, Time::ZERO, "FMC_NWAIT") != Some(false) {
                break;
            }
            has_waited = true;
            changed.await;
            self.cx.edge().await;
        }
        let is_missed = self.cx.regs(|regs| {
            let is_pending = matches!(&regs.waiting,
                Some(Waiting::Read(access)) if access.bank == super::NAND);
            is_pending && regs.nand.is_too_short()
        });
        if has_waited && after_write && is_missed {
            let time = self.cx.access(|_, bus| bus.moment());
            self.cx.report(Finding::erratum(time, MISSED));
        }
    }

    async fn make_synchronous(&mut self, access: &Access, burst: Burst) {
        let mut address = access.addr & !(access.width as u32 - 1);
        let end = access.addr + access.bytes as u32;
        let mut read = 0;
        while address < end {
            self.turn(access).await;
            address = self.burst(access, burst, address, &mut read).await;
        }
    }

    /// Wait for FMC_CLK to fall, if it runs by itself, and return whether it
    /// does.
    async fn clock_fall(&self) -> bool {
        let Some(Clock { falls, period }) = self.cx.regs(|regs| regs.clock) else { return false };
        let passed = (self.cx.now() - falls).next_multiple_of(period);
        self.cx.until(falls + passed).await;
        true
    }

    /// Put out the address and the control signals with which a burst begins.
    fn burst_begin(&mut self, access: &Access, burst: Burst, address: u32) {
        let pins = self.drivers;
        self.selected_at = self.cx.now();
        self.address_set(access.place(address), burst.is_multiplexed);
        if burst.is_multiplexed {
            self.data_address_set(access.place(address));
        }
        // "for NOR access, they are held high, and, for PSRAM (CRAM) access,
        // they are held low"
        if access.has_lanes && access.value.is_none() {
            pins.nbl.iter().take(access.width).for_each(|&driver| self.set(driver, false));
        }
        for driver in [pins.ne[access.bank], pins.nl] {
            self.set(driver, false);
        }
        self.set(pins.nwe, access.value.is_none());
    }

    /// Make the part of `access` from `address` on that one burst can have, and
    /// return where the next one starts. The bytes of a read go to `read`, and
    /// to the bus with the last.
    async fn burst(&mut self, access: &Access, burst: Burst, address: u32, read: &mut u32) -> u32 {
        let is_running = self.clock_fall().await;
        let (pins, cx) = (self.drivers, self.cx);
        let (began, end) = (cx.now(), access.addr + access.bytes as u32);
        let is_write = access.value.is_some();
        self.burst_begin(access, burst, address);
        let mut next = address;
        // The edge that had the last data.
        let mut last = None;
        let mut is_ready = true;
        for edge in 0.. {
            cx.until(began + edge * burst.period + low(burst.period)).await;
            let was_ready = is_ready;
            if edge + 1 >= burst.first
                && let Some(active) = burst.wait
            {
                is_ready = self.wait_read(WAIT_SETUP[usize::from(is_write)]) != Some(active);
            }
            let has_data = if burst.is_early { was_ready } else { is_ready };
            if last.is_none() && edge >= burst.first && has_data {
                if !is_write {
                    *read |=
                        self.data_read(access.lanes(next), self.cx.regs(|regs| regs.setups).clock);
                }
                next += access.width as u32;
                if next >= end || self.is_counted_out(access) {
                    last = Some(edge);
                }
                if next >= end && !is_write {
                    self.answer(access, *read).await;
                }
            }
            if !is_running {
                self.set(pins.clk, true);
            }
            cx.until(began + (edge + 1) * burst.period).await;
            if !is_running {
                self.set(pins.clk, false);
            }
            if edge == 0 {
                self.set(pins.nl, true);
            }
            if edge == 1 {
                self.data_release();
                self.set(pins.noe, is_write);
            }
            let dummies = if is_write { 0 } else { DUMMIES };
            if last.is_some_and(|last| edge == last + dummies) {
                break;
            }
            // The data of the next edge, if that takes any.
            let is_next = edge + 1 == burst.first || edge >= burst.first && is_ready;
            if let Some(value) = access.value
                && last.is_none()
                && (edge == 0 || is_next)
            {
                let lanes = access.lanes(next);
                if access.has_lanes {
                    for (driver, lane) in pins.nbl.into_iter().zip(lanes) {
                        self.set(driver, lane.is_none());
                    }
                }
                if is_next {
                    self.data_drive(value, lanes, access.width);
                }
            }
        }
        for driver in [pins.noe, pins.nwe] {
            self.set(driver, true);
        }
        self.data_release();
        self.deselect(access);
        next
    }

    /// Sample NWAIT as FMC_CLK rises.
    fn wait_read(&self, setup: Time) -> Option<bool> {
        let nwait = self.cx.regs(|regs| regs.nwait);
        self.sample(nwait, setup, "FMC_NWAIT")
    }

    /// Drive D0 to D15 with the address in the memory.
    fn data_address_set(&self, place: u32) {
        for (bit, &driver) in self.drivers.data.iter().enumerate() {
            self.set(driver, place >> bit & 1 != 0);
        }
    }

    /// Drive A0 to A25 with `place`, the address in the memory.
    fn address_set(&mut self, place: u32, is_multiplexed: bool) {
        self.place = place;
        for (bit, &driver) in self.drivers.address.iter().enumerate() {
            let drive = if is_multiplexed && bit < 16 {
                Drive::Unknown
            } else {
                level(place >> bit & 1 != 0)
            };
            self.cx.drive(driver, drive);
        }
    }

    fn data_release(&self) {
        self.drivers.data.iter().for_each(|&driver| self.cx.drive(driver, Drive::HighZ));
    }

    /// Drive the bytes `lanes` of `value`. The width leaves D8 to D15 alone, or
    /// does not.
    fn data_drive(&self, value: u32, lanes: [Option<usize>; 2], width: usize) {
        for (bit, &driver) in self.drivers.data.iter().enumerate().take(8 * width) {
            let drive = lanes[bit / 8]
                .map_or(Drive::Unknown, |index| level(value >> (8 * index + bit % 8) & 1 != 0));
            self.cx.drive(driver, drive);
        }
    }

    /// Pass the data phase, which NWAIT may extend: "WAIT can be detected 4
    /// HCLK cycles before the end of the memory transaction", and that ends 4
    /// cycles after it, of which the last are the data hold phase (figure 135).
    async fn data_pass(&self, manner: Asynchronous) {
        let Phases { data, data_hold, .. } = manner.phases;
        let Some(active) = manner.wait else { return self.pass(data).await };
        self.pass(data + data_hold - WAIT).await;
        let nwait = self.cx.regs(|regs| regs.nwait);
        loop {
            let changed = self.cx.changed(nwait);
            let level = self.cx.level(nwait);
            let time = self.cx.access(|_, bus| bus.moment());
            if let Some(finding) = Finding::unclear_input(level, nwait, time, "FMC_NWAIT") {
                self.cx.report(finding);
            }
            if level.bit() != Some(active) {
                break;
            }
            changed.await;
            // It is looked at with the next edge.
            self.cx.edge().await;
        }
        self.pass(WAIT - data_hold).await;
    }

    /// Read the bytes `lanes`, each at its place in the access. They have to be
    /// there for `setup`.
    fn data_read(&self, lanes: [Option<usize>; 2], setup: Time) -> u32 {
        let inputs = self.cx.regs(|regs| regs.data_in);
        let mut value = 0;
        for (bit, net) in inputs.into_iter().enumerate() {
            let Some(index) = lanes[bit / 8] else { continue };
            let is_high = self.sample(net, setup, BY) == Some(true);
            value |= u32::from(is_high) << (8 * index + bit % 8);
        }
        value
    }

    /// Sample an input, and report a level that is unclear or that came less
    /// than `setup` before.
    fn sample(&self, net: NetId, setup: Time, by: &'static str) -> Option<bool> {
        let now = self.cx.access(|_, bus| bus.moment());
        let level = self.cx.level(net);
        let finding = self.cx.nets(|nets, _| {
            let change = nets.changes_in(net, ..=now).next_back();
            let is_late = change.is_some_and(|change| change.time + setup > now);
            Finding::unclear_input(level, net, now, by)
                .or_else(|| is_late.then(|| Finding::setup_time(net, now, by)))
        });
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
        level.bit()
    }

    /// Give the bus what `access` has read. DCACHE1 has what the core reads.
    async fn answer(&self, access: &Access, value: u32) {
        let answer = self.cx.access(|regs, bus| {
            regs.waiting = None;
            if access.by_core {
                let dcache = &mut bus.shared_mut::<Shared>().u5.dcache;
                dcache.read(access.addr, access.bytes, value)?;
            }
            Ok(value)
        });
        let deferred = self.cx.deferred().await;
        self.cx.answer(deferred, answer);
    }
}
