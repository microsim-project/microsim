//! A microcontroller as a device in a [`Sim`]: a CPU core, its memory, and
//! the peripherals around it, whatever the core.
//!
//! A CPU crate implements [`Core`] for its core and [`Memory`] for the
//! memory the core reaches directly. [`Machine`] does the rest, the same
//! for every chip:
//!
//! - It owns the chip's clock. Peripherals count its cycles. What they wait
//!   for, and what the core sleeps until, become times for the simulation.
//! - An access to a peripheral happens in the simulation as it is at that
//!   cycle. The core waits for it while everything due by then happens, and
//!   everything the access sets off at that instant happens before the core
//!   next reaches outside itself.
//! - A core that is asleep, or going round a loop that changes nothing, is
//!   blocked: time can skip ahead to whatever wakes it.
//! - A reset of the chip resets the core and every peripheral, at the cycle the
//!   core has reached. Memory keeps what it holds.
//! - A peripheral can be a bus master, such as a DMA: it reaches memory and the
//!   other peripherals through [`WaitRequest::Access`]. The core runs ahead of
//!   the peripherals by up to a whole instruction, and an exception entry,
//!   PUSH, POP or STM takes many cycles. So a bus master's access to memory can
//!   see the core's writes from later in the instruction that is under way, and
//!   the core's reads late in an instruction miss a bus master's writes from
//!   earlier in it.

use std::any::Any;
use std::collections::BTreeMap;
use std::fmt;
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::task::{Wake, Waker};

use microsim_loader::{LoadError, Segment};

use crate::fault::{ComponentFault, Fault, PeripheralFault};
use crate::finding::{Finding, FindingKind};
use crate::peripheral::{
    AddressMap, BusCx, BusError, PeekCx, PeripheralId, Peripherals, Reset, ResetRequest, Size,
    WaitFor, WaitRequest,
};
use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::{Activity, Builder, Clock, Cpu, Device, DeviceCx, Id, Sim, Stop, Time};

/// One access by the core, or a debugger, to a peripheral's registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IoAccess {
    Read(u32, Size),
    Write(u32, Size, u32),
    /// Set or clear one bit of a byte, for cores with instructions that do.
    WriteBit(u32, u8, bool),
}

impl IoAccess {
    pub fn addr(self) -> u32 {
        let (IoAccess::Read(addr, _) | IoAccess::Write(addr, ..) | IoAccess::WriteBit(addr, ..)) =
            self;
        addr
    }
}

/// Which peripherals to poll besides those that asked for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Also {
    Nothing,
    /// The peripheral whose registers were accessed.
    One(PeripheralId),
    /// Something any of them may depend on has changed.
    All,
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    map: AddressMap,
    /// The earliest cycle a wait is for.
    wake: Option<u64>,
    /// The nets that waits are for.
    watched: Vec<Watched>,
    /// The waits for a change of the clock, each with the waker it left.
    clock_waits: Vec<(WaitKey, Waker)>,
    /// The waits for the chip to leave reset, each with the waker it left.
    running_waits: Vec<(WaitKey, Waker)>,
    /// The clock's change count at the last poll.
    clock_seen: usize,
    /// A fault a peripheral stopped the machine with from a poll.
    fault: Option<ComponentFault>,
    /// A peripheral's answer to a deferred access, from its poll, with
    /// its fault named.
    answer: Option<Result<u32, ComponentFault>>,
    /// Every peripheral has been polled once.
    started: bool,
    /// For each peripheral, its interrupt requests as of its last poll.
    requests: Vec<Requests>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on. A flag raised at one edge requests its
    /// interrupt from the next.
    // TODO: check on Cortex-M0+ hardware how many cycles pass between a
    // peripheral raising its flag and the NVIC seeing the request. The
    // model makes it one, as on the AVR.
    lines: (u64, u64, u64),
    /// The peripherals to poll, a bit for each. Kept between polls to
    /// avoid allocating.
    due: Vec<u64>,
    /// The waits for a cycle.
    timers: Vec<Timer>,
    /// What the peripherals' wakers share with the chip.
    wakes_through: Arc<Wakes>,
    /// The peripherals whose waker was woken for the poll in progress, a
    /// bit for each.
    woken: Vec<u64>,
    /// A peripheral that was polled said something new about its interrupt
    /// requests, so `lines` has to be worked out again.
    requests_changed: bool,
    /// A wait for a cycle came or went, so `wake` has to be worked out
    /// again.
    timers_changed: bool,
    /// The bus accesses that peripherals asked for in the poll in
    /// progress, in the order they asked, each with the waker to wake with
    /// its answer: none once its wait is gone. See [`WaitRequest::Access`].
    accesses: Vec<(WaitKey, IoAccess, Option<Waker>)>,
    /// The answers to those made, until the wait that asked takes its
    /// answer or is gone.
    answers: Vec<(WaitKey, Result<u32, BusError>)>,
}

/// A net that waits are for.
struct Watched {
    net: NetId,
    /// The net's change count at the last poll of the chip.
    seen: u64,
    /// The waits for its next change, each with the waker it left.
    waits: Vec<(WaitKey, Waker)>,
}

/// Which wait of which peripheral.
type WaitKey = (PeripheralId, u64);

/// A wait for a cycle, with the waker it left.
struct Timer {
    cycle: u64,
    wait: WaitKey,
    waker: Waker,
}

/// What the wakers of a chip's peripherals share with the chip.
struct Wakes {
    /// The peripherals that were woken and not polled since, a bit for
    /// each. A chip's peripherals are a fixed set, so bits do, and they
    /// come out in the order of the peripherals.
    woken: Box<[AtomicU64]>,
    /// The chip is at work on its peripherals, and looks at `woken` before
    /// it is done.
    busy: AtomicBool,
    /// The chip's own waker in the simulation. A wake from outside the
    /// chip's work goes on to it, so that the simulation polls the chip.
    device: OnceLock<Waker>,
}

/// A peripheral's waker: waking it has the chip poll the peripheral.
struct PeripheralWaker {
    peripheral: PeripheralId,
    wakes: Arc<Wakes>,
}

impl Wake for PeripheralWaker {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        let index = self.peripheral.index();
        self.wakes.woken[index / 64].fetch_or(1 << (index % 64), Ordering::AcqRel);
        if !self.wakes.busy.load(Ordering::Acquire)
            && let Some(device) = self.wakes.device.get()
        {
            device.wake_by_ref();
        }
    }
}

/// What a peripheral said of its interrupt requests when it was last
/// polled.
#[derive(Clone, Copy, Default)]
struct Requests {
    /// The cycle of that poll.
    polled: u64,
    /// The requests at that cycle, one bit per line.
    now: u64,
    /// The requests from the cycle after, until it is polled again.
    next: u64,
}

impl Requests {
    fn at(self, cycle: u64) -> u64 {
        if cycle <= self.polled { self.now } else { self.next }
    }
}

/// Mark the peripheral `id` in `set`, a bit for each peripheral.
fn mark(set: &mut [u64], id: PeripheralId) {
    set[id.index() / 64] |= 1 << (id.index() % 64);
}

impl Io {
    /// Peripherals at the addresses `map` gives them. Each gets its waker.
    pub fn new(mut peripherals: Peripherals, map: AddressMap) -> Io {
        let words = peripherals.len().div_ceil(64);
        let wakes_through = Arc::new(Wakes {
            woken: (0..words).map(|_| AtomicU64::new(0)).collect(),
            busy: AtomicBool::new(false),
            device: OnceLock::new(),
        });
        for peripheral in peripherals.ids() {
            let waker = PeripheralWaker { peripheral, wakes: wakes_through.clone() };
            peripherals.get_mut(peripheral).set_waker(Waker::from(Arc::new(waker)));
        }
        Io {
            wake: None,
            watched: Vec::new(),
            started: false,
            requests: vec![Requests::default(); peripherals.len()],
            peripherals,
            map,
            lines: (0, 0, 0),
            due: vec![0; words],
            timers: Vec::new(),
            clock_waits: Vec::new(),
            running_waits: Vec::new(),
            clock_seen: 0,
            fault: None,
            answer: None,
            wakes_through,
            woken: vec![0; words],
            requests_changed: true,
            timers_changed: true,
            accesses: Vec::new(),
            answers: Vec::new(),
        }
    }

    /// The chip's own waker in the simulation, for wakes that come while
    /// the chip is not at work.
    fn wake_through(&self, device: &Waker) {
        if self.wakes_through.device.get().is_none() {
            let _ = self.wakes_through.device.set(device.clone());
        }
    }

    /// Poll the peripherals that are due at `cx.cycle`, and those `also`
    /// names. The contract is with [`Peripheral::poll`]. `watch` collects
    /// nets the simulation has to start telling the chip about. `mem` is
    /// what the peripherals' bus accesses reach besides them.
    ///
    /// A peripheral is due when its waker was woken: by a wait of its own
    /// whose cycle or net this is, or by anything else that holds the
    /// waker. A peripheral that is woken while the chip polls is
    /// polled before the chip is done. So is one whose bus access the chip
    /// made, and one that such an access went to.
    ///
    /// Nothing here asks every peripheral anything, unless all of them are
    /// polled: a chip has dozens, and most of them have nothing to do at
    /// any one time.
    ///
    /// [`Peripheral::poll`]: crate::peripheral::Peripheral::poll
    fn poll(&mut self, cx: &mut BusCx, also: Also, watch: &mut Vec<NetId>, mem: &mut dyn Memory) {
        let all = also == Also::All || !std::mem::replace(&mut self.started, true);
        let mut due = std::mem::take(&mut self.due);
        due.fill(0);
        if let Also::One(id) = also {
            mark(&mut due, id);
        }
        self.wake_waits(cx);
        if all {
            for id in self.peripherals.ids() {
                mark(&mut due, id);
            }
        }

        // Until nobody is woken any more, in the order of the peripherals.
        // A future may wake itself to be polled again, but not for ever.
        let mut woken = std::mem::take(&mut self.woken);
        // Rounds of polls since the last bus accesses were made, and the
        // accesses made at this cycle.
        let (mut rounds, mut accesses) = (0, 0);
        loop {
            let mut any = 0;
            for (word, bits) in self.wakes_through.woken.iter().enumerate() {
                woken[word] = bits.swap(0, Ordering::AcqRel);
                due[word] |= woken[word];
                any |= due[word];
            }
            if any == 0 {
                // Nobody else is due: the bus accesses asked for are made.
                if self.accesses.is_empty() {
                    break;
                }
                accesses += self.accesses.len();
                assert!(
                    accesses <= MAX_ACCESSES,
                    "bus masters ask for more than {MAX_ACCESSES} accesses at cycle {}",
                    cx.cycle
                );
                self.make_accesses(cx, mem, &mut due);
                rounds = 0;
                continue;
            }
            assert!(rounds < 1000, "a peripheral keeps waking itself at cycle {}", cx.cycle);
            rounds += 1;
            for word in 0..due.len() {
                let mut bits = std::mem::take(&mut due[word]);
                while bits != 0 {
                    let bit = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    cx.set_woken(woken[word] >> bit & 1 != 0);
                    self.poll_one(PeripheralId::from_index(64 * word + bit), cx, watch);
                    // A poll that changed what the peripherals share makes
                    // them all due, as an access that did does.
                    if cx.take_shared_changed() {
                        self.peripherals.ids().for_each(|id| mark(&mut due, id));
                    }
                }
            }
        }
        self.due = due;
        self.woken = woken;

        self.update_lines(cx);
    }

    /// Wake the waits whose cycle has come, and those for a clock, a reset
    /// or a net that has changed since the last poll.
    fn wake_waits(&mut self, cx: &BusCx) {
        // The waits whose cycle has come.
        if self.wake.is_some_and(|wake| wake <= cx.cycle) {
            let mut index = 0;
            while index < self.timers.len() {
                if self.timers[index].cycle <= cx.cycle {
                    self.timers_changed = true;
                    self.timers.swap_remove(index).waker.wake();
                } else {
                    index += 1;
                }
            }
        }
        // The waits for the clock, if it has changed since the last poll.
        if std::mem::replace(&mut self.clock_seen, cx.clock.changes()) != cx.clock.changes() {
            for (_, waker) in self.clock_waits.drain(..) {
                waker.wake();
            }
        }
        // The waits for the chip to leave reset, if it runs.
        if cx.running_since().is_some() {
            for (_, waker) in self.running_waits.drain(..) {
                waker.wake();
            }
        }
        // The waits for a net which has changed since the last poll.
        for watched in &mut self.watched {
            let count = cx.nets.changes(watched.net);
            if std::mem::replace(&mut watched.seen, count) != count {
                for (_, waker) in watched.waits.drain(..) {
                    waker.wake();
                }
            }
        }
    }

    /// Work out the interrupt lines at this cycle and the next, and the
    /// earliest wake.
    fn update_lines(&mut self, cx: &BusCx) {
        // Going through every peripheral for the lines and for the earliest
        // wake was a third of the toggle benchmark's polls, so both are
        // only worked out again when a peripheral said something new.
        //
        // Without that, every peripheral still requests what it did from
        // the cycle after its poll, which is what the lines were to be
        // from the cycle after the last poll.
        let (_, now, next) = self.lines;
        if std::mem::take(&mut self.requests_changed) || now != next {
            let requests = self.requests.iter();
            let lines =
                |cycle| requests.clone().fold(0, |lines, requests| lines | requests.at(cycle));
            self.lines = (cx.cycle, lines(cx.cycle), lines(cx.cycle + 1));
        } else {
            self.lines = (cx.cycle, next, next);
        }
        // A peripheral's requests change only when it is polled, so asking
        // all of them must give the same.
        debug_assert_eq!(
            (self.lines.1, self.lines.2),
            (self.ask(cx.cycle), self.ask(cx.cycle + 1)),
            "a peripheral's interrupt requests changed without it being polled, at cycle {}",
            cx.cycle
        );
        if std::mem::take(&mut self.timers_changed) {
            self.wake = self.timers.iter().map(|timer| timer.cycle).min();
        }
    }

    /// Poll one peripheral, and take in what it says and asks for.
    fn poll_one(&mut self, id: PeripheralId, cx: &mut BusCx, watch: &mut Vec<NetId>) {
        let index = id.index();
        // The peripheral's answers, for its poll. Those it does not take
        // stay for a later one.
        let answered = self.answers.iter().any(|&((asker, _), _)| asker == id);
        if answered {
            let (its, others) = std::mem::take(&mut self.answers)
                .into_iter()
                .partition(|&((asker, _), _)| asker == id);
            self.answers = others;
            cx.set_bus_answers(its.into_iter().map(|((_, wait), answer)| (wait, answer)).collect());
        }
        let peripheral = self.peripherals.get_mut(id);
        peripheral.poll(cx);
        if answered {
            let left = cx.set_bus_answers(Vec::new());
            self.answers.extend(left.into_iter().map(|(wait, answer)| ((id, wait), answer)));
        }
        if let Some(fault) = cx.take_fault() {
            let fault = self.named(id, fault);
            self.fault.get_or_insert(fault);
        }
        if let Some(answer) = cx.take_answer() {
            self.answer = Some(answer.map_err(|fault| self.named(id, fault)));
        }
        let peripheral = self.peripherals.get_mut(id);
        let (now, next) = (peripheral.interrupts(cx.cycle), peripheral.interrupts(cx.cycle + 1));
        // Nothing new is the same request as at its last poll, now and from
        // the next cycle on.
        let before = self.requests[index];
        self.requests_changed |= [now, next, before.now] != [before.next; 3];
        self.requests[index] = Requests { polled: cx.cycle, now, next };
        for request in cx.take_waits() {
            match request {
                WaitRequest::Wait(wait, on, waker) => {
                    let key = (id, wait);
                    match on {
                        WaitFor::Cycle(cycle) => {
                            self.timers_changed = true;
                            self.timers.push(Timer { cycle, wait: key, waker });
                        }
                        WaitFor::Net(net) => self.watched(net, cx, watch).waits.push((key, waker)),
                        WaitFor::Clock => self.clock_waits.push((key, waker)),
                        WaitFor::Running => self.running_waits.push((key, waker)),
                    }
                }
                WaitRequest::Cancel(wait, on) => {
                    let key = (id, wait);
                    match on {
                        WaitFor::Cycle(_) => {
                            self.timers_changed = true;
                            self.timers.retain(|timer| timer.wait != key);
                        }
                        WaitFor::Net(net) => {
                            self.watched(net, cx, watch).waits.retain(|&(left, _)| left != key);
                        }
                        WaitFor::Clock => self.clock_waits.retain(|&(left, _)| left != key),
                        WaitFor::Running => self.running_waits.retain(|&(left, _)| left != key),
                    }
                }
                WaitRequest::Access(wait, access, waker) => {
                    self.accesses.push(((id, wait), access, Some(waker)));
                }
                WaitRequest::CancelAccess(wait) => {
                    let key = (id, wait);
                    self.answers.retain(|&(asked, _)| asked != key);
                    for (asked, _, waker) in &mut self.accesses {
                        if *asked == key {
                            *waker = None;
                        }
                    }
                }
            }
        }
    }

    /// Make the bus accesses that peripherals asked for, in the order they
    /// asked, and wake each with its answer. A peripheral that an access
    /// goes to becomes `due`, and so do all of them if it changed what
    /// they share.
    ///
    /// An address that neither memory nor a peripheral has is a bus
    /// error, which the bus master is answered with. Any other fault
    /// stops the run, and the bus master is not answered: a register
    /// without a model, a memory that does not say what a bus master's
    /// access does, and what the model has no way for a bus master's
    /// access to do. That is to be answered later, as a peripheral that
    /// stalls the bus answers the core, to halt the core, or to change the
    /// clock.
    ///
    /// Bus masters do not contend for the bus: every access is made at
    /// the cycle it is asked for, beside the core's, however many there
    /// are. On the RP2040 the bus fabric's arbiters give each master its
    /// turn (RP2040-datasheet build 4c5ccacb2c2f section 2.1.1).
    fn make_accesses(&mut self, cx: &mut BusCx, mem: &mut dyn Memory, due: &mut [u64]) {
        for (asker, access, waker) in std::mem::take(&mut self.accesses) {
            let in_memory = match access {
                IoAccess::Read(addr, size) => mem.master_read(addr, size),
                IoAccess::Write(addr, size, value) => {
                    mem.master_write(addr, size, value).map(|written| written.map(|()| 0))
                }
                IoAccess::WriteBit(..) => None,
            };
            let answer = in_memory.unwrap_or_else(|| {
                let outside = cx.set_outside(true);
                let (answer, also) = self.access(access, cx);
                cx.set_outside(outside);
                if let Also::One(id) = also {
                    mark(due, id);
                }
                if cx.take_shared_changed() {
                    self.peripherals.ids().for_each(|id| mark(due, id));
                }
                if cx.take_halt() > 0 {
                    return Err(ComponentFault::Unmodelled {
                        what: "a bus master's access that halts the core",
                    });
                }
                if cx.take_frequency().is_some() {
                    return Err(ComponentFault::Unmodelled {
                        what: "a bus master's write that changes the clock",
                    });
                }
                match answer? {
                    Some(value) => Ok(value),
                    None => mem.unclaimed(access),
                }
            });
            let answer = match answer {
                Ok(value) => Ok(value),
                Err(
                    ComponentFault::BadDataAddress { addr }
                    | ComponentFault::Peripheral {
                        fault: PeripheralFault::BadDataAddress { addr },
                        ..
                    },
                ) => Err(BusError { addr }),
                Err(fault) => {
                    self.fault.get_or_insert(fault);
                    continue;
                }
            };
            // Nobody waits for the answer once the wait is gone.
            if let Some(waker) = waker {
                self.answers.push((asker, answer));
                waker.wake();
            }
        }
    }

    /// What the chip keeps for a net that a wait is for. The first time, the
    /// simulation is asked to tell the chip of its changes.
    fn watched(&mut self, net: NetId, cx: &BusCx, watch: &mut Vec<NetId>) -> &mut Watched {
        let found = self.watched.iter().position(|watched| watched.net == net);
        let index = found.unwrap_or_else(|| {
            let seen = cx.nets.changes(net);
            self.watched.push(Watched { net, seen, waits: Vec::new() });
            watch.push(net);
            self.watched.len() - 1
        });
        &mut self.watched[index]
    }

    /// The interrupt requests at `cycle`, asking every peripheral.
    fn ask(&self, cycle: u64) -> u64 {
        let ids = self.peripherals.ids();
        ids.fold(0, |lines, id| lines | self.peripherals.get(id).interrupts(cycle))
    }

    /// Do something to the peripherals at `cx.cycle`, then poll those it
    /// concerns: `act` says which besides those that are due. All of them
    /// are polled if it changed the clock or what they share. Returns what
    /// `act` did, the change of the clock it asked for, the cycles to halt
    /// the core for, whether it deferred its answer, an answer to an
    /// access deferred before, what a peripheral asked of the chip's
    /// reset, and the fault a peripheral stopped the run with.
    fn perform<R>(
        &mut self,
        cx: &mut BusCx,
        watch: &mut Vec<NetId>,
        mem: &mut dyn Memory,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> Performed<R> {
        // A wake from here on is seen before this returns, so the
        // simulation need not be told of it.
        self.wakes_through.busy.store(true, Ordering::Release);
        let (result, also) = act(self, cx);
        let frequency = cx.take_frequency();
        let halt = cx.take_halt();
        let deferred = cx.take_deferred();
        let changed = cx.take_shared_changed() || frequency.is_some();
        self.poll(cx, if changed { Also::All } else { also }, watch, mem);
        self.wakes_through.busy.store(false, Ordering::Release);
        // A wake from another thread may have come since the chip last
        // looked: pass it on.
        if self.wakes_through.woken.iter().any(|bits| bits.load(Ordering::Acquire) != 0)
            && let Some(device) = self.wakes_through.device.get()
        {
            device.wake_by_ref();
        }
        assert!(cx.take_frequency().is_none(), "only a register write changes the clock");
        assert_eq!(cx.take_halt(), 0, "only a register access halts the core");
        assert!(!cx.take_deferred(), "only a register access is deferred");
        assert!(cx.take_answer().is_none(), "only a poll answers a deferred access");
        let answer = self.answer.take();
        let (reset, fault) = (cx.take_reset(), self.fault.take());
        Performed { result, frequency, halt, deferred, answer, reset, fault }
    }

    /// The interrupt requests visible at `cycle`, one bit per line.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let (polled, now, next) = self.lines;
        if cycle <= polled { now } else { next }
    }

    /// The next cycle at which a peripheral has something to do, or an
    /// interrupt request changes.
    fn wake(&self) -> Option<u64> {
        let (polled, now, next) = self.lines;
        match (self.wake, (now != next).then_some(polled + 1)) {
            (Some(wake), Some(lines)) => Some(wake.min(lines)),
            (wake, lines) => wake.or(lines),
        }
    }

    /// Access a peripheral's register. The value is `None` if no
    /// peripheral has the address.
    fn access(
        &mut self,
        access: IoAccess,
        cx: &mut BusCx,
    ) -> (Result<Option<u32>, ComponentFault>, Also) {
        let Some(id) = self.map.find(access.addr()) else { return (Ok(None), Also::Nothing) };
        let peripheral = self.peripherals.get_mut(id);
        let result = match access {
            IoAccess::Read(addr, size) => peripheral.read(addr, size, cx).map(Some),
            IoAccess::Write(addr, size, value) => {
                peripheral.write(addr, size, value, cx).map(|()| Some(0))
            }
            IoAccess::WriteBit(addr, bit, value) => {
                peripheral.write_bit(addr, bit, value, cx).map(|()| Some(0))
            }
        };
        (result.map_err(|fault| self.named(id, fault)), Also::One(id))
    }

    /// Offer every peripheral the core's request for a reset, until one
    /// takes it. Whether one did.
    fn reset_requested(&mut self, cx: &mut BusCx) -> (bool, Also) {
        let taken =
            self.peripherals.ids().any(|id| self.peripherals.get_mut(id).reset_requested(cx));
        (taken, Also::All)
    }

    /// Tell every peripheral that the core has entered the handler for
    /// `vector`, for those that clear their flag then.
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> ((), Also) {
        for id in self.peripherals.ids() {
            self.peripherals.get_mut(id).acknowledge(vector, cx);
        }
        ((), Also::All)
    }

    /// Tell every peripheral that the core has gone to sleep in `mode`, or
    /// woken with `None`. A peripheral that cannot faults, by its name.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> (Result<(), ComponentFault>, Also) {
        for id in self.peripherals.ids() {
            if let Err(fault) = self.peripherals.get_mut(id).sleep(mode, cx) {
                return (Err(self.named(id, fault)), Also::All);
            }
        }
        (Ok(()), Also::All)
    }

    /// `fault`, raised by the peripheral `id`, with its name.
    fn named(&self, id: PeripheralId, fault: PeripheralFault) -> ComponentFault {
        ComponentFault::Peripheral { peripheral: self.peripherals.name(id).to_owned(), fault }
    }

    /// Reset every peripheral, after forgetting their waits, which belong
    /// to what the reset ends. A peripheral that cannot reset faults, by
    /// its name.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> (Result<(), ComponentFault>, Also) {
        self.timers.clear();
        self.answers.clear();
        for watched in &mut self.watched {
            watched.waits.clear();
        }
        self.clock_waits.clear();
        self.running_waits.clear();
        self.timers_changed = true;
        self.requests_changed = true;
        for id in self.peripherals.ids() {
            if let Err(fault) = self.peripherals.get_mut(id).reset(cause, cx) {
                return (Err(self.named(id, fault)), Also::All);
            }
        }
        (Ok(()), Also::All)
    }
}

/// What the peripherals of a chip share, see [`BusCx::shared`], and what a
/// reset makes it again.
pub struct SharedState {
    value: Box<dyn Any + Send>,
    initial: Box<dyn Fn() -> Box<dyn Any + Send> + Send>,
}

impl SharedState {
    /// `state`, which a reset puts back as it is now.
    pub fn new<S: Any + Send + Clone>(state: S) -> SharedState {
        let value = Box::new(state.clone());
        SharedState { value, initial: Box::new(move || Box::new(state.clone())) }
    }

    fn reset(&mut self) {
        self.value = (self.initial)();
    }
}

impl Default for SharedState {
    /// Nothing.
    fn default() -> Self {
        SharedState::new(())
    }
}

/// What doing something to the peripherals came to. See [`Io::perform`].
struct Performed<R> {
    result: R,
    frequency: Option<(u64, u64)>,
    halt: u64,
    deferred: bool,
    answer: Option<Result<u32, ComponentFault>>,
    reset: Option<ResetRequest>,
    /// A fault a peripheral stopped the machine with from a poll, or that
    /// a bus master's access met.
    fault: Option<ComponentFault>,
}

/// Everything on the chip except the core and its memory.
pub struct Chip {
    pub io: Io,
    /// The core clock, which is also what the peripherals count.
    clock: Clock,
    /// The clock's frequency at power-on, which a reset returns to.
    hz: u64,
    /// What the peripherals share.
    shared: SharedState,
    /// Cycles for which the instruction being executed asked to halt the
    /// core after it. See [`BusCx::halt_core`].
    halt: u64,
    /// A peripheral has yet to answer an access. See [`BusCx::defer`].
    deferred: bool,
    /// The answer to the deferred access, and the cycle it came at.
    answer: Option<(u64, Result<u32, ComponentFault>)>,
    /// The access being made is not the core's.
    outside: bool,
    /// Kept between uses to avoid allocating.
    watch: Vec<NetId>,
    /// A peripheral holds the chip in reset: the core does not run.
    held: bool,
    /// The cause and cycle of the last reset since power-on, if any.
    last_reset: Option<(Reset, u64)>,
    /// The cycle from which the chip runs, unless it is held in reset.
    running_since: Option<u64>,
    /// The chip was reset since the machine last looked, so its core has
    /// to be reset too.
    core_reset: bool,
    /// Where the core starts, if a peripheral let the chip out of reset
    /// with an address of its own. See [`BusCx::release_reset_from`].
    start_from: Option<u32>,
    /// A fault found while the peripherals were at work rather than in an
    /// access by the core: one that a peripheral stopped the machine with
    /// from a poll, that a bus master's access met, or of a peripheral that
    /// could not reset when another asked for a reset. The machine stops
    /// with it.
    fault: Option<ComponentFault>,
}

impl Chip {
    /// Peripherals, counting a clock that starts at `hz`, and sharing
    /// nothing.
    pub fn new(io: Io, hz: u64) -> Chip {
        let shared = SharedState::default();
        Chip {
            io,
            clock: Clock::new(hz),
            hz,
            shared,
            halt: 0,
            deferred: false,
            answer: None,
            outside: false,
            watch: Vec::new(),
            held: false,
            last_reset: None,
            running_since: Some(0),
            core_reset: false,
            start_from: None,
            fault: None,
        }
    }

    /// Have the peripherals share `state`, reached through
    /// [`BusCx::shared`].
    pub fn with_shared(mut self, state: SharedState) -> Chip {
        self.shared = state;
        self
    }

    /// What the peripherals share, to look at from outside. Panics if it
    /// is not a `T`.
    pub fn shared<T: Any>(&self) -> &T {
        let value = self.shared.value.downcast_ref();
        value.expect("the chip's peripherals share a value of this type")
    }

    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Start the clock at `time`, before anything has counted it.
    fn start_at(&mut self, time: Time) {
        assert_eq!(self.clock.changes(), 0, "the clock has not been changed yet");
        self.clock = Clock::starting(self.clock.hz(), time);
    }

    /// Do something to the peripherals at `cycle`, then poll those it
    /// concerns. What they ask for goes into `cx`, as when the chip is
    /// polled. Their bus accesses reach `mem` too.
    fn perform<R>(
        &mut self,
        cx: &mut DeviceCx,
        mem: &mut dyn Memory,
        cycle: u64,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> R {
        let mut watch = std::mem::take(&mut self.watch);
        self.io.wake_through(cx.waker());
        let mut bus = BusCx::new(cycle, cx.nets, &self.clock, cx.effects)
            .with_shared(&mut *self.shared.value)
            .with_last_reset(self.last_reset)
            .with_running_since(self.running_since);
        if self.outside {
            bus = bus.from_outside();
        }
        let Performed { result, frequency, halt, deferred, mut answer, mut reset, fault } =
            self.io.perform(&mut bus, &mut watch, mem, act);
        if let Some(fault) = fault {
            self.fault.get_or_insert(fault);
        }
        // What the peripherals asked for is in cycles, so it still holds,
        // and becomes times below.
        if let Some((from_edge, hz)) = frequency {
            self.clock.set_frequency(from_edge, hz);
            // The peripherals were polled with the clock as it was. Poll
            // those that wait for it to change, so that one that counts
            // another clock sees at which cycles that clock's edges now fall.
            let mut bus = BusCx::new(cycle, cx.nets, &self.clock, cx.effects)
                .with_shared(&mut *self.shared.value)
                .with_last_reset(self.last_reset)
                .with_running_since(self.running_since);
            if self.outside {
                bus = bus.from_outside();
            }
            let again = self.io.perform(&mut bus, &mut watch, mem, |_, _| ((), Also::Nothing));
            answer = answer.or(again.answer);
            reset = reset.or(again.reset);
            if let Some(fault) = again.fault {
                self.fault.get_or_insert(fault);
            }
        }
        self.halt += halt;
        self.deferred |= deferred;
        if let Some(answer) = answer {
            assert!(self.deferred, "a peripheral answered, and no access waits for it");
            self.deferred = false;
            self.answer = Some((cycle, answer));
        }
        for net in watch.drain(..) {
            cx.watch(net);
        }
        self.watch = watch;
        if let Some(cycle) = self.io.wake() {
            cx.wake_at(self.clock.time_of_edge(cycle));
        }
        match reset {
            Some(ResetRequest::Hold(cause)) if !self.held => {
                self.held = true;
                if let Err(fault) = self.reset(cx, mem, cycle, cause) {
                    self.fault.get_or_insert(fault);
                }
            }
            Some(ResetRequest::Release) if self.held => self.release(cx, mem, cycle, None),
            Some(ResetRequest::ReleaseFrom(address)) if self.held => {
                self.release(cx, mem, cycle, Some(address));
            }
            _ => {}
        }
        result
    }

    /// Let the chip out of reset at `cycle`, its core starting from
    /// `start_from` if given, and poll the peripherals that wait for that.
    fn release(
        &mut self,
        cx: &mut DeviceCx,
        mem: &mut dyn Memory,
        cycle: u64,
        start_from: Option<u32>,
    ) {
        self.held = false;
        self.running_since = Some(cycle);
        self.start_from = start_from;
        self.perform(cx, mem, cycle, |_, _| ((), Also::Nothing));
    }

    /// What a read at `cycle` will read, if the peripheral there can
    /// tell already and the read does nothing else. See
    /// [`MemoryMapped::peek`](crate::peripheral::MemoryMapped::peek).
    ///
    /// A core that gets an answer goes on without the read. That is for
    /// code and data behind a peripheral, where a wait for the chip for
    /// every instruction costs too much.
    pub fn peek(&self, addr: u32, size: Size, cycle: u64) -> Option<u32> {
        let id = self.io.map.find(addr)?;
        self.io.peripherals.get(id).peek(addr, size, &PeekCx::new(cycle, &*self.shared.value))
    }

    /// Whether a peripheral holds the chip in reset.
    pub fn held_in_reset(&self) -> bool {
        self.held
    }

    /// The cycle from which the chip runs, or `None` while it is held in
    /// reset. See [`BusCx::running_since`].
    pub fn running_since(&self) -> Option<u64> {
        self.running_since
    }

    /// Reset the peripherals at `cycle`, after `cause`. The clock and what
    /// the peripherals share go back to what they were at power-on.
    fn reset(
        &mut self,
        cx: &mut DeviceCx,
        mem: &mut dyn Memory,
        cycle: u64,
        cause: Reset,
    ) -> Result<(), ComponentFault> {
        self.halt = 0;
        self.deferred = false;
        self.answer = None;
        self.core_reset = true;
        self.start_from = None;
        self.last_reset = Some((cause, cycle));
        self.running_since = (!self.held).then_some(cycle);
        if self.clock.hz() != self.hz {
            self.clock.set_frequency(cycle, self.hz);
        }
        self.shared.reset();
        self.perform(cx, mem, cycle, |io, bus| io.reset(cause, bus))
    }

    /// Poll the peripherals that are due at `cx.time`.
    fn poll(&mut self, cx: &mut DeviceCx, mem: &mut dyn Memory) {
        let cycle = self.clock.edge_at_or_after(cx.time);
        self.perform(cx, mem, cycle, |_, _| ((), Also::Nothing));
    }
}

/// An instruction that waits for a peripheral to answer its access.
#[derive(Clone, Copy)]
struct Parked {
    /// The cycle of the access.
    asked: u64,
    /// The cycle the wait has reached, as the simulation let time pass.
    reached: u64,
}

/// What the next step of a core did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Running,
    /// The instruction waits for the chip to do something at this cycle.
    /// [`Core::resume`] carries on with the answer.
    Waiting(u64, Request),
    /// The core is asleep, or going round a loop of this many cycles that
    /// changes nothing. It may only skip time in multiples of it: 1 when
    /// asleep.
    Idle(u64),
}

/// What a core that waits asks of the rest of the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// An access to a peripheral. The answer is what a read reads.
    Access(IoAccess),
    /// The core has entered the handler for this vector: the peripherals
    /// are told, for those that clear their flag then. The answer is 0.
    Acknowledge(u32),
    /// The core found something that is probably a mistake, such as a
    /// reserved opcode, at the cycle: a finding of this kind, by this. The
    /// answer is 0.
    Report(FindingKind, &'static str),
    /// The core goes to sleep in a mode that the chip numbers, in which
    /// clocks may stop, or wakes from it with `None`: the peripherals are
    /// told, with [`Peripheral::sleep`]. The answer is 0.
    ///
    /// [`Peripheral::sleep`]: crate::peripheral::Peripheral::sleep
    Sleep(Option<u32>),
    /// The core asks the chip for a reset, between two instructions, as
    /// the firmware told it to: this says how, such as "a system reset
    /// request (AIRCR.SYSRESETREQ)". It is a fault if no peripheral takes
    /// the request. The core does not resume: it carries on after the
    /// reset, or with its next instruction if the reset is still to come.
    Reset(&'static str),
}

/// A CPU core, as a [`Machine`] needs it.
pub trait Core: Sized + Send + 'static {
    /// The memory the core reaches without going through the peripherals.
    type Memory: Memory;
    /// What it takes to build the chip.
    type Config;

    /// Build the chip, adding its nets to the simulation. What it adds
    /// belongs to the chip's component.
    fn build(sim: &mut Builder, config: Self::Config) -> Result<Machine<Self>, BuildError>;

    /// Cycles since power-on. Reset must keep counting: the simulation
    /// around the chip cannot go back in time.
    fn now(&self) -> u64;

    /// Reset the core, with `mem` as it is. Each core says what it keeps.
    fn reset(&mut self, mem: &mut Self::Memory);

    /// Start from `address`, not the reset vector, as the chip comes out of
    /// reset: a peripheral asked for it with
    /// [`BusCx::release_reset_from`]. Only a core whose chips have such a
    /// peripheral takes it.
    fn start_from(&mut self, address: u32) {
        panic!("the core cannot start from {address:#x}: it starts from its reset vector");
    }

    /// Do the next thing: take an interrupt, or execute one instruction.
    /// `lines` are the interrupt requests at the current cycle. `chip` is
    /// there to look at, not to access: an access is a [`Step::Waiting`].
    /// Only a read that [`Chip::peek`] answers needs none.
    fn advance(
        &mut self,
        lines: u64,
        mem: &mut Self::Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault>;

    /// Carry on with the instruction that [`Core::advance`], or this,
    /// left waiting, with what the request came to.
    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Self::Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault>;

    /// Whether an idle core has something to do with these interrupt
    /// requests.
    fn has_work(&mut self, lines: u64) -> bool;

    /// The next cycle at which the core itself has something to do, such
    /// as a timer of its own, while it is idle.
    fn next_event(&self) -> Option<u64> {
        None
    }

    /// Let time pass to `cycle`: while idle, or in the middle of an
    /// instruction that waits for a peripheral to answer its access.
    fn skip_until(&mut self, cycle: u64);
}

/// The memory a core reaches directly.
pub trait Memory: Send + 'static {
    /// Put firmware into memory, and into a peripheral that keeps memory
    /// of its own, such as an EEPROM.
    fn load(&mut self, segments: &[Segment], io: &mut Io) -> Result<(), LoadError>;

    /// Read without side effects, for a debugger. `None` if no memory is
    /// there: then the access goes to the peripherals.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32>;

    /// Write, for a debugger. `None` if no memory is there.
    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>>;

    /// Read for a bus master other than the core, such as a DMA. `None` if
    /// no memory is there: then the access goes to the peripherals.
    ///
    /// A memory that does not say what a bus master's access does faults.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        self.debug_read(addr, size).map(|_| Err(ComponentFault::Unmodelled { what: MASTER }))
    }

    /// Write for a bus master other than the core. `None` if no memory is
    /// there. See [`Memory::master_read`].
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        _value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.debug_read(addr, size).map(|_| Err(ComponentFault::Unmodelled { what: MASTER }))
    }

    /// An access to an address that neither memory nor a peripheral has,
    /// by the core or by a bus master.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, ComponentFault> {
        Err(ComponentFault::BadDataAddress { addr: access.addr() })
    }
}

/// The most bus accesses that bus masters may ask for at one cycle. A real
/// one spends cycles on each, so more is a mistake in a model.
const MAX_ACCESSES: usize = 1000;

/// What a memory that does not say what a bus master's access does faults
/// with.
const MASTER: &str = "a bus master's access to memory";

/// How long a chip stays in reset after power-on, from the values its
/// datasheet gives.
///
/// Hardware always waits. A chip is not built with a choice its datasheet
/// gives no value for, and says which.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StartUp {
    /// Run the first instruction at power-on. For tests that count cycles
    /// from power-on, and for comparisons with simulators that start at
    /// once.
    Skip,
    /// The datasheet's typical value.
    #[default]
    Typical,
    /// The datasheet's maximum: the longest a chip may wait.
    Maximum,
    /// A value measured on hardware, of what the datasheet gives a typical
    /// and a maximum for.
    Exactly(Time),
}

/// Why a chip cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BuildError {
    /// The board puts a pin the chip does not have on one of its nets.
    NoSuchPin(NoSuchPin),
    /// The chip would not run as it is configured, such as with fuses that
    /// select a clock the board does not give.
    Config { chip: String, why: String },
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            BuildError::NoSuchPin(error) => error.fmt(f),
            BuildError::Config { chip, why } => write!(f, "cannot build the {chip}: {why}"),
        }
    }
}

impl std::error::Error for BuildError {}

impl From<NoSuchPin> for BuildError {
    fn from(error: NoSuchPin) -> Self {
        BuildError::NoSuchPin(error)
    }
}

/// A pin that a chip does not have, asked for by name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NoSuchPin {
    /// The chip's name, such as `"ATmega328P"`.
    pub chip: String,
    /// The name asked for.
    pub pin: String,
    /// The pins the chip has.
    pub pins: Vec<String>,
}

impl fmt::Display for NoSuchPin {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let NoSuchPin { chip, pin, pins } = self;
        write!(f, "the {chip} has no pin {pin}. Its pins are {}", pins.join(", "))
    }
}

impl std::error::Error for NoSuchPin {}

/// A microcontroller: a device in a [`Sim`].
pub struct Machine<C: Core> {
    /// The chip's name, such as `"ATmega328P"`.
    name: String,
    pub cpu: C,
    pub mem: C::Memory,
    pub chip: Chip,
    /// While blocked: the core is in a loop of this many cycles that
    /// changes nothing, so it may only skip time in multiples of it.
    idle_period: u64,
    /// What the instruction being executed waits for, and its cycle.
    waiting: Option<(u64, Request)>,
    /// The instruction in progress waits for a peripheral to answer its
    /// access. See [`BusCx::defer`].
    parked: Option<Parked>,
    pins: BTreeMap<String, NetId>,
}

impl<C: Core> Machine<C> {
    /// Put the parts together. `name` is the chip's, such as
    /// `"ATmega328P"`, and `pins` names the nets of its pins.
    pub fn new(
        name: impl Into<String>,
        cpu: C,
        mem: C::Memory,
        chip: Chip,
        pins: BTreeMap<String, NetId>,
    ) -> Self {
        Machine {
            name: name.into(),
            cpu,
            mem,
            chip,
            idle_period: 1,
            waiting: None,
            parked: None,
            pins,
        }
    }

    /// Build a chip and add it to a simulation. It starts at the
    /// simulation's time: its clock's edge 0 is then.
    ///
    /// The chip is a component of the simulation, named by `reference`,
    /// such as "U1", with the chip's name as its value: its findings name
    /// it.
    pub fn add_to(
        sim: &mut Sim,
        reference: &str,
        config: impl Into<C::Config>,
    ) -> Result<Id<Self>, BuildError> {
        let component = sim.add_component(reference, None);
        let mut b = sim.build(component);
        let mut machine = C::build(&mut b, config.into())?;
        machine.chip.start_at(b.now());
        let name = machine.name.clone();
        let id = b.add_cpu(machine);
        sim.set_value(component, name);
        Ok(id)
    }

    /// The chip's name, such as `"ATmega328P"`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Load a firmware image and reset the core, as at power-on. The
    /// peripherals stay as they are: load into a chip that has not run, or
    /// reset it with [`Machine::reset_in`] after.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        self.mem.load(segments, &mut self.chip.io)?;
        self.reset_core();
        Ok(())
    }

    /// Reset the core alone. The peripherals stay as they are.
    pub fn reset_core(&mut self) {
        self.cpu.reset(&mut self.mem);
    }

    /// Reset the chip `id` in `sim` after `cause`, at the cycle its core
    /// has reached, between runs: the core and every peripheral. Memory
    /// keeps what it holds. Faults if a peripheral cannot reset.
    pub fn reset_in(sim: &mut Sim, id: Id<Self>, cause: Reset) -> Result<(), Fault> {
        let machine = sim.get(id);
        let cycle = machine.cycles();
        let time = machine.chip.clock.time_of_edge(cycle);
        sim.settle(time)?;
        sim.round_of(id, time, |machine, cx| {
            // The core starts again, and may have been blocked: polling it
            // lets it run.
            cx.wake_at(time);
            machine.reset(cx, cycle, cause)
        })
        .map_err(|fault| sim.of_device(id.device(), fault))?;
        // Pins the reset changed may be ones a peripheral watches.
        sim.settle(time)
    }

    fn reset(&mut self, cx: &mut DeviceCx, cycle: u64, cause: Reset) -> Result<(), ComponentFault> {
        let reset = self.chip.reset(cx, &mut self.mem, cycle, cause);
        self.follow_chip_reset();
        reset
    }

    /// Reset the core if the chip was reset since the machine last looked.
    /// An instruction that waited for the chip is abandoned. Whether it was.
    fn follow_chip_reset(&mut self) -> bool {
        if !std::mem::take(&mut self.chip.core_reset) {
            return false;
        }
        self.waiting = None;
        // The core's clock catches up with the wait that the reset ends.
        if let Some(parked) = self.parked.take() {
            self.cpu.skip_until(parked.reached);
        }
        self.idle_period = 1;
        self.cpu.reset(&mut self.mem);
        true
    }

    /// The net of a pin, by name, such as `"PB5"`.
    pub fn pin(&self, name: &str) -> Result<NetId, NoSuchPin> {
        self.pins.get(name).copied().ok_or_else(|| NoSuchPin {
            chip: self.name.clone(),
            pin: name.to_owned(),
            pins: self.pins.keys().cloned().collect(),
        })
    }

    /// The chip's pins and their nets, by name.
    pub fn pins(&self) -> impl Iterator<Item = (&str, NetId)> {
        self.pins.iter().map(|(name, &net)| (&name[..], net))
    }

    /// Core clock cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.parked.map_or(self.cpu.now(), |parked| parked.reached)
    }

    /// The next cycle at which something wakes the chip: a peripheral, or
    /// the core itself.
    fn wake_time(&self) -> Option<Time> {
        let cycle = [self.chip.io.wake(), self.cpu.next_event()].into_iter().flatten().min()?;
        Some(self.chip.clock.time_of_edge(cycle))
    }

    /// Do the next thing. Everything due at the current cycle has happened.
    /// A chip held in reset does nothing until it is let go.
    fn advance(&mut self) -> Result<Activity, ComponentFault> {
        if let Some(fault) = self.chip.fault.take() {
            return Err(fault);
        }
        self.follow_chip_reset();
        if self.chip.held {
            return Ok(Activity::Blocked { wake: self.wake_time() });
        }
        if let Some(address) = self.chip.start_from.take() {
            self.cpu.start_from(address);
        }
        if self.parked.is_some() {
            return self.carry_on_parked();
        }
        let lines = self.chip.io.interrupts(self.cpu.now());
        let step = self.cpu.advance(lines, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    /// The instruction in progress waits for a peripheral's answer to its
    /// access: carry on with the answer if it has come. Until then the
    /// core is blocked, and a poll of the chip may bring the answer.
    fn carry_on_parked(&mut self) -> Result<Activity, ComponentFault> {
        let Some((cycle, answer)) = self.chip.answer.take() else {
            // Only a peripheral ends the wait. The core's own events,
            // such as its timer's, wait with the instruction.
            let wake = self.chip.io.wake().map(|cycle| self.chip.clock.time_of_edge(cycle));
            return Ok(Activity::Blocked { wake });
        };
        // The access took that much longer, and so does the instruction.
        // The core carries on where the simulation has let the wait get
        // to, if that is later than the answer.
        let Parked { asked, reached } = self.parked.take().expect("the instruction waits");
        self.cpu.skip_until(self.cpu.now() + (cycle.max(reached) - asked));
        let step = self.cpu.resume(answer, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    /// What the core's step comes to for the simulation.
    fn activity(&mut self, step: Step) -> Activity {
        if let Step::Waiting(cycle, request) = step {
            self.waiting = Some((cycle, request));
            return Activity::Waiting(self.chip.clock.time_of_edge(cycle));
        }
        // The instruction is over: a halt it asked for starts now.
        let halt = std::mem::take(&mut self.chip.halt);
        if halt > 0 {
            self.cpu.skip_until(self.cpu.now() + halt);
        }
        match step {
            Step::Idle(period) => self.blocked(period),
            _ => Activity::Running,
        }
    }

    /// The core is idle. It is blocked unless an interrupt ends that now.
    fn blocked(&mut self, period: u64) -> Activity {
        if self.cpu.has_work(self.chip.io.interrupts(self.cpu.now())) {
            return Activity::Running;
        }
        self.idle_period = period;
        Activity::Blocked { wake: self.wake_time() }
    }

    /// Perform an access to the peripherals at `cycle`, in a round of the
    /// simulation's. An address no peripheral has is up to the memory.
    fn access(
        &mut self,
        cx: &mut DeviceCx,
        cycle: u64,
        access: IoAccess,
    ) -> Result<u32, ComponentFault> {
        match self.chip.perform(cx, &mut self.mem, cycle, |io, bus| io.access(access, bus))? {
            Some(value) => Ok(value),
            None => self.mem.unclaimed(access),
        }
    }
}

impl<C: Core> Device for Machine<C> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx, &mut self.mem);
        self.follow_chip_reset();
        // Polling a blocked core unblocks it, so what is due now needs no
        // wake: the core sees it when it runs.
        if let Some(time) = self.wake_time().filter(|&time| time > cx.time) {
            cx.wake_at(time);
        }
    }
}

impl<C: Core> Cpu for Machine<C> {
    fn local_time(&self) -> Time {
        self.chip.clock.time_of_edge(self.cycles())
    }

    fn step(&mut self) -> Result<Activity, ComponentFault> {
        self.advance()
    }

    fn execute(&mut self, limit: Time) -> Result<Activity, ComponentFault> {
        // Until the core waits for the chip, nothing outside it can change,
        // so neither can the limit, in cycles.
        let limit = self.chip.clock.edge_at_or_after(limit);
        loop {
            let activity = self.advance()?;
            if activity != Activity::Running || self.cpu.now() >= limit {
                return Ok(activity);
            }
        }
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        let (cycle, request) = self.waiting.take().expect("the core waits for the chip");
        if let Request::Reset(what) = request {
            let mem = &mut self.mem;
            if !self.chip.perform(cx, mem, cycle, Io::reset_requested) {
                return Err(ComponentFault::Unmodelled { what });
            }
            self.follow_chip_reset();
            return self.advance();
        }
        let answer = match request {
            Request::Access(access) => self.access(cx, cycle, access),
            Request::Acknowledge(vector) => {
                self.chip.perform(cx, &mut self.mem, cycle, |io, bus| io.acknowledge(vector, bus));
                Ok(0)
            }
            Request::Sleep(mode) => self
                .chip
                .perform(cx, &mut self.mem, cycle, |io, bus| io.sleep(mode, bus))
                .map(|()| 0),
            Request::Report(kind, by) => {
                let time = self.chip.clock.time_of_edge(cycle);
                cx.report(Finding { kind, net: None, time, by, component: () });
                Ok(0)
            }
            Request::Reset(_) => unreachable!("a reset request is served above"),
        };
        // A reset that the access set off ends the instruction.
        if self.follow_chip_reset() {
            return self.advance();
        }
        // The peripheral answers later: the instruction waits for that.
        if answer.is_ok() && (self.chip.deferred || self.chip.answer.is_some()) {
            self.parked = Some(Parked { asked: cycle, reached: cycle });
            return self.carry_on_parked();
        }
        self.chip.deferred = false;
        let step = self.cpu.resume(answer, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    fn idle_until(&mut self, until: Time) {
        let target = self.chip.clock.edge_at_or_after(until);
        // The core's own clock stays where its instruction began, until
        // the answer says how long the instruction took.
        if let Some(parked) = &mut self.parked {
            parked.reached = parked.reached.max(target);
            return;
        }
        let now = self.cpu.now();
        if target > now {
            self.cpu.skip_until(now + (target - now).div_ceil(self.idle_period) * self.idle_period);
        }
    }
}

/// A simulation with a single chip in it and nothing connected to its pins
/// except what a test attaches. For anything more, build a [`Sim`].
///
/// The chip's fields and methods are available on this directly.
pub struct Standalone<C: Core> {
    pub sim: Sim,
    pub id: Id<Machine<C>>,
}

impl<C: Core> Standalone<C> {
    /// Put a chip built from `config` into a simulation of its own, as the
    /// component U1.
    pub fn new(config: impl Into<C::Config>) -> Result<Self, BuildError> {
        let mut sim = Sim::new();
        let id = Machine::add_to(&mut sim, "U1", config)?;
        Ok(Standalone { sim, id })
    }

    pub fn nets(&self) -> &Nets {
        self.sim.nets()
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        self.sim.nets_mut()
    }

    /// The time the core has reached.
    pub fn now(&self) -> Time {
        self.time_of_cycle(self.cycles())
    }

    /// The time at which the given core cycle starts. For a cycle in the
    /// future this assumes that the clock frequency stays as it is.
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.chip.clock().time_of_edge(cycle)
    }

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.sim.drive(driver, drive);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.sim.schedule_drive(driver, drive, time);
    }

    /// Reset the chip after `cause`: see [`Machine::reset_in`].
    pub fn reset(&mut self, cause: Reset) -> Result<(), Fault> {
        Machine::reset_in(&mut self.sim, self.id, cause)
    }

    /// Do the next thing: take an interrupt, or execute one instruction. A
    /// core with nothing to do skips to the next event, if there is one.
    /// So does an instruction that waits for a peripheral to answer its
    /// access: it is left where it waits, and a later step carries on
    /// with it.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.sim.step(self.id.device())
    }

    /// Run until nothing more can happen or `max_cycles` more cycles have
    /// passed. The last instruction may run a few cycles past the limit.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        self.run_until(self.time_of_cycle(self.cycles().saturating_add(max_cycles)))
    }

    /// Run until nothing more can happen or the given time is reached.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_until(deadline)
    }

    /// Run until the given time, even if the chip has nothing to do on the
    /// way: then it sleeps until that time.
    pub fn run_to(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_to(deadline)
    }

    /// Read from the bus at the core's current cycle, as a debugger's
    /// access port does while the core runs.
    pub fn read(&mut self, addr: u32, size: Size) -> Result<u32, Fault> {
        self.debug_access(IoAccess::Read(addr, size))
    }

    /// Write to the bus at the core's current cycle, as a debugger's access
    /// port does while the core runs. A peripheral sees the write at that
    /// cycle's edge.
    pub fn write(&mut self, addr: u32, size: Size, value: u32) -> Result<(), Fault> {
        self.debug_access(IoAccess::Write(addr, size, value)).map(|_| ())
    }

    fn debug_access(&mut self, access: IoAccess) -> Result<u32, Fault> {
        let machine = self.sim.get_mut(self.id);
        match access {
            IoAccess::Read(addr, size) => {
                if let Some(value) = machine.mem.debug_read(addr, size) {
                    return Ok(value);
                }
            }
            IoAccess::Write(addr, size, value) => {
                if let Some(result) = machine.mem.debug_write(addr, size, value) {
                    let id = self.id.device();
                    return result.map(|()| 0).map_err(|fault| self.sim.of_device(id, fault));
                }
            }
            IoAccess::WriteBit(..) => {}
        }
        let cycle = machine.cycles();
        let time = machine.chip.clock.time_of_edge(cycle);
        self.sim.settle(time)?;
        let value = self.sim.round_of(self.id, time, |machine, cx| {
            // The core may have something to do now: polling it lets it
            // look.
            cx.wake_at(time);
            // Only the core can wait for an answer.
            machine.chip.outside = true;
            let value = machine.access(cx, cycle, access);
            machine.chip.outside = false;
            value
        });
        let value = value.map_err(|fault| self.sim.of_device(self.id.device(), fault))?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time)?;
        Ok(value)
    }
}

impl<C: Core> Deref for Standalone<C> {
    type Target = Machine<C>;

    fn deref(&self) -> &Machine<C> {
        self.sim.get(self.id)
    }
}

impl<C: Core> DerefMut for Standalone<C> {
    fn deref_mut(&mut self) -> &mut Machine<C> {
        self.sim.get_mut(self.id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::future::Future;
    use std::sync::Mutex;
    use std::sync::atomic::AtomicUsize;
    use std::task::Poll;

    use crate::peripheral::task::{Async, Cx, Registers, Wait};
    use crate::peripheral::{MemoryMapped, Peripheral};
    use crate::sim::first;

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
        waker: Option<Waker>,
    }

    const SHARE: u32 = 1;
    const CLOCK: u32 = 2;
    const DEFER: u32 = 3;
    const HALT: u32 = 4;

    impl MemoryMapped for Probe {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(0)
        }

        /// Writing [`SHARE`] changes what the peripherals share, writing
        /// [`CLOCK`] the clock, writing [`DEFER`] is answered later, and
        /// writing [`HALT`] halts the core.
        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            cx: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            match value {
                SHARE => *cx.shared_mut::<u32>() += 1,
                CLOCK => cx.set_frequency(cx.cycle, 2_000_000),
                DEFER => cx.defer()?,
                HALT => cx.halt_core(2),
                _ => {}
            }
            Ok(())
        }
    }

    impl Peripheral for Probe {
        /// Leaves its waits anew at each poll, as wait 0 for the cycle and
        /// wait 1 for the net.
        fn poll(&mut self, cx: &mut BusCx) {
            self.polls.push(cx.cycle);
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

        fn set_waker(&mut self, waker: Waker) {
            self.waker = Some(waker);
        }

        fn interrupts(&self, cycle: u64) -> u64 {
            u64::from(self.raised.is_some_and(|raised| cycle > raised)) << self.line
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
    }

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

    /// 16 bytes of memory at [`RAM`], which bus masters reach if
    /// `masters`.
    struct Ram {
        bytes: [u8; 16],
        masters: bool,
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
            if !self.masters {
                return Some(Err(ComponentFault::Unmodelled { what: MASTER }));
            }
            self.debug_read(addr, size).map(Ok)
        }

        fn master_write(
            &mut self,
            addr: u32,
            size: Size,
            value: u32,
        ) -> Option<Result<(), ComponentFault>> {
            if !self.masters {
                return Some(Err(ComponentFault::Unmodelled { what: MASTER }));
            }
            self.debug_write(addr, size, value)
        }
    }

    /// Two probes, at addresses 0x10 and 0x20, with a net to watch, and
    /// [`Ram`].
    struct Bench {
        io: Io,
        mem: Ram,
        nets: Nets,
        clock: Clock,
        shared: u32,
        net: NetId,
        driver: DriverId,
        ids: [PeripheralId; 2],
        /// The nets the simulation was asked to tell the chip about.
        watched: Vec<NetId>,
        /// The cycle from which the chip runs, `None` while it is held in
        /// reset.
        running_since: Option<u64>,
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
            let driver = nets.add_driver(net, BENCH);
            let (first, second) = peripherals(net);
            let mut peripherals = Peripherals::new();
            let ids = [peripherals.push("FIRST", first), peripherals.push("SECOND", second)];
            let mut map = AddressMap::new();
            map.claim(0x10, 0x13, ids[0]);
            map.claim(0x20, 0x23, ids[1]);
            let io = Io::new(peripherals, map);
            let clock = Clock::new(1_000_000);
            let mem = Ram { bytes: [0; 16], masters: true };
            let watched = Vec::new();
            let running_since = Some(0);
            let shared = 0;
            let mut bench =
                Bench { io, mem, nets, clock, shared, net, driver, ids, watched, running_since };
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
            let mut effects = Vec::new();
            let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects)
                .with_shared(&mut self.shared)
                .with_running_since(self.running_since);
            self.io.perform(&mut cx, &mut self.watched, &mut self.mem, act)
        }

        /// Poll at `cycle`, as the chip does when the simulation polls it.
        fn poll(&mut self, cycle: u64) {
            self.at(cycle, |_, _| ((), Also::Nothing));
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
        assert_eq!(bench.watched, [bench.net], "the simulation is asked to tell the chip");
        bench.poll(3);
        assert_eq!(bench.polls(), [[0], [0]], "the net has not changed");

        bench.nets.drive(bench.driver, Drive::High, Time::from_us(4));
        bench.poll(4);
        assert_eq!(bench.polls(), [&[0][..], &[0, 4]]);
        bench.poll(5);
        assert_eq!(bench.polls(), [&[0][..], &[0, 4]], "one poll for one change");
        assert_eq!(bench.watched, [bench.net], "asking again asks the simulation once");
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

        fn write(
            &mut self,
            _: u32,
            _: Size,
            _: u32,
            cx: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            cx.defer()?;
            self.pending = Some(cx.cycle);
            Ok(())
        }
    }

    impl Peripheral for Refuser {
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
        let answer = bench.performing(6, |_, _| ((), Also::One(id))).answer;
        let fault = PeripheralFault::Unmodelled { what: "this write" };
        let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
        assert_eq!(answer, Some(Err(fault)));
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
    fn a_write_that_changes_what_the_peripherals_share_polls_them_all() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        bench.write(7, 0x10, SHARE);
        assert_eq!(bench.shared, 1);
        assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
    }

    #[test]
    fn a_poll_that_changes_what_the_peripherals_share_polls_them_all() {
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

    #[test]
    fn a_write_that_changes_the_clock_polls_them_all() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        let access = IoAccess::Write(0x10, Size::Word, CLOCK);
        let Performed { frequency, .. } = bench.performing(7, |io, cx| io.access(access, cx));
        assert_eq!(frequency, Some((7, 2_000_000)));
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

    /// A flag raised at one edge requests its interrupt from the next, and
    /// goes on doing so while other peripherals are polled and its own is
    /// not: the chip remembers what the peripheral said last.
    #[test]
    fn a_peripheral_that_is_not_polled_keeps_its_interrupt_requests() {
        let raises = Probe { wake: Some(5), raised: Some(5), ..Probe::default() };
        let mut bench = Bench::new(raises, Probe::default());
        bench.poll(5);
        assert_eq!((bench.io.interrupts(5), bench.io.interrupts(6)), (0, 1));
        bench.write(9, 0x20, 0);
        assert_eq!(bench.polls(), [&[0, 5][..], &[0, 9]]);
        assert_eq!((bench.io.interrupts(9), bench.io.interrupts(10)), (1, 1));
    }

    /// Requests reach the core on lines past 31, for chips with more than 32
    /// vectors, such as the ATmega32U4 with 43.
    #[test]
    fn interrupt_requests_reach_past_line_31() {
        let raises = Probe { wake: Some(5), raised: Some(5), line: 42, ..Probe::default() };
        let mut bench = Bench::new(raises, Probe::default());
        bench.poll(5);
        assert_eq!((bench.io.interrupts(5), bench.io.interrupts(6)), (0, 1 << 42));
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
        assert_eq!((bench.io.wake(), &bench.watched[..]), (Some(10), &[bench.net][..]));
        bench.poll(10);
        bench.change(15, Drive::High);
        bench.write(20, 0x10, 0);
        assert_eq!(bench.io.wake(), Some(30));
        bench.poll(30);
        let done = [("cycle 10", 10), ("net", 15), ("write", 20), ("cycle 30", 30)];
        assert_eq!(bench.notes(|notes| notes.done.clone()), done);
        assert_eq!(bench.io.wake(), None);
        // Every wake came while the chip was at work, so the simulation
        // was never asked to poll the chip.
        assert_eq!(outside.0.load(Ordering::SeqCst), 0);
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
        assert!(bench.io.watched.iter().all(|watched| watched.waits.is_empty()));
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
        bench.clock.set_frequency(5, 2_000_000);
        bench.poll(5);
        assert_eq!(bench.notes(|notes| notes.done.clone()), [("changed", 5)]);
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
        let performed = bench
            .io
            .perform(&mut cx, &mut bench.watched, &mut bench.mem, |_, _| ((), Also::Nothing));
        let fault = ComponentFault::Peripheral {
            peripheral: "FIRST".into(),
            fault: PeripheralFault::Unmodelled { what: "a second controller" },
        };
        assert_eq!(performed.fault, Some(fault));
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
        let watching = bench.io.watched.iter().map(|watched| watched.waits.len()).sum::<usize>();
        assert_eq!(watching, 1, "the net's first wait is gone");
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
        assert_eq!(bench.mem.bytes[4..6], [0x34, 0x12]);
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
        fn start_master(&mut self, cycle: u64) -> Option<ComponentFault> {
            let access = IoAccess::Write(0x10, Size::Word, 0);
            let Performed { result, fault, .. } =
                self.performing(cycle, |io, cx| io.access(access, cx));
            assert_eq!(result, Ok(Some(0)));
            fault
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
        assert_eq!(bench.start_master(5), None);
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
        assert_eq!(bench.start_master(5), Some(fault));
        assert_eq!(bench.answers(), []);
    }

    /// A core's memory that does not say what a bus master's access to it
    /// does is not silently read or written.
    #[test]
    fn a_memory_that_does_not_say_what_a_bus_masters_access_does_faults() {
        let mut bench = Bench::with_master(|cx| async move {
            note(&cx, cx.bus_read(RAM, Size::Word).await);
        });
        bench.mem.masters = false;
        assert_eq!(bench.start_master(5), Some(ComponentFault::Unmodelled { what: MASTER }));
        assert_eq!(bench.answers(), []);
    }

    /// Only the core can wait for a peripheral to answer later.
    #[test]
    fn a_peripheral_cannot_defer_a_bus_masters_access() {
        let mut bench = Bench::with_master(|cx| async move {
            note(&cx, cx.bus_write(0x20, Size::Word, DEFER).await.map(|()| 0));
        });
        let what = "an access from outside the core that is answered later";
        let fault = PeripheralFault::Unmodelled { what };
        let fault = ComponentFault::Peripheral { peripheral: "SECOND".into(), fault };
        assert_eq!(bench.start_master(5), Some(fault));
        assert_eq!(bench.answers(), []);
    }

    #[test]
    fn a_bus_masters_write_that_changes_what_the_peripherals_share_polls_them_all() {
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

    /// The model has no way for a bus master's write to change the clock,
    /// so the run stops.
    #[test]
    fn a_bus_masters_write_that_changes_the_clock_is_not_modelled() {
        let mut bench = Bench::with_master(|cx| async move {
            note(&cx, cx.bus_write(0x20, Size::Word, CLOCK).await.map(|()| 0));
        });
        let access = IoAccess::Write(0x10, Size::Word, 0);
        let Performed { frequency, fault, .. } =
            bench.performing(5, |io, cx| io.access(access, cx));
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
        let Performed { halt, fault, .. } = bench.performing(5, |io, cx| io.access(access, cx));
        assert_eq!(halt, 0);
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
                    cx.wait(WaitRequest::Access(7, IoAccess::Read(RAM, Size::Byte), waker));
                }
                4 => self.answer = cx.bus_answer(7),
                _ => {}
            }
        }

        fn set_waker(&mut self, waker: Waker) {
            self.waker = Some(waker);
        }
    }

    /// A wait that is not over yet when its answer comes, as one that its
    /// peripheral does not poll then, finds it at a later poll.
    #[test]
    fn an_answer_waits_for_the_wait_that_asked_for_it() {
        let mut bench = Bench::of(|_| (Late::default(), Probe::default()));
        bench.mem.bytes[0] = 0x5A;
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
        assert_eq!(bench.performing(4, |_, _| ((), Also::Nothing)).fault, None);
        let fault = bench.performing(5, |_, _| ((), Also::Nothing)).fault;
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
}
