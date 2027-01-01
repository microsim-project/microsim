//! The peripherals of a chip, and when each is polled: at the cycles they
//! wait for, when a net they wait on changes, and after an access to their
//! registers. A peripheral whose clock domain is stopped is not polled: what
//! woke it waits until the domain runs again, when every peripheral is
//! polled. One in an oscillator is polled at the oscillator's edges that it
//! waits for, between the chip's edges.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::task::{Wake, Waker};

use super::domain::Oscillate;
use super::{CORES, DomainId, Memory};
use crate::fault::{ComponentFault, PeripheralFault};
use crate::finding::Finding;
use crate::lines::Lines;
use crate::peripheral::{
    Accessor, AddressMap, BusCx, BusError, CoreReset, CoreSetting, MemoryRequest, Peripheral,
    PeripheralId, PeripheralReset, Peripherals, Reset, ResetRequest, Rights, Signal, Size, WaitFor,
    WaitRequest,
};
use crate::sim::{ClockChange, Time, Watch, WatchRequest};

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
pub(super) enum Also {
    Nothing,
    /// The peripheral whose registers were accessed, or that got a signal.
    One(PeripheralId),
    /// Something any of them may depend on has changed.
    All,
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    pub(super) map: AddressMap,
    /// The clock domain of each peripheral.
    domains: Vec<DomainId>,
    /// The earliest edge of the chip's clock that a wait is for, in a
    /// domain of the chip's clock.
    wake: Option<u64>,
    /// The earliest time that a wait is for, in an oscillator.
    oscillator_wake: Option<Time>,
    /// The earliest of the chip's edges after the next at which a
    /// peripheral in an oscillator requests something new.
    later: Option<u64>,
    /// The domains that are to start, each with the chip's edge it starts
    /// at, when every peripheral in it is polled.
    starts: Vec<(DomainId, u64)>,
    /// The oscillators that are to start, each with the time of its first
    /// edge, when every peripheral in it is polled.
    oscillator_starts: Vec<(DomainId, Time)>,
    /// What the chip is to ask the simulation about the waits for nets.
    pub(super) asks: Vec<WatchRequest>,
    /// Whether a wait has been for a net since the last reset of the chip.
    waits_for_nets: bool,
    /// The waits for a change of a domain's clock.
    pub(super) clock_waits: Vec<ClockWait>,
    /// The waits for the chip to leave reset, each with the waker it left.
    pub(super) running_waits: Vec<(WaitKey, Waker)>,
    /// The change count of all clocks at the last poll.
    clock_seen: usize,
    /// A fault a peripheral stopped the machine with from a poll.
    fault: Option<ComponentFault>,
    /// The change of the clock a peripheral asked for as it was polled.
    frequency: Option<ClockChange>,
    /// The peripherals' answers to a deferred access of each core, from a
    /// poll, with their fault named.
    answers_to_cores: [Option<Result<u32, ComponentFault>>; CORES],
    /// The accesses that peripherals deferred and have yet to answer, one at
    /// most for each peripheral, with who asked.
    pending: Vec<(PeripheralId, Asker)>,
    /// The accesses to peripherals that have one to answer first, in the order
    /// they came.
    queued: Vec<(PeripheralId, Asker, IoAccess, Rights)>,
    /// The cycles to halt each core for that its queued accesses asked for.
    halts: [u64; CORES],
    /// The cores that lost a reservation to an access of a bus master's.
    events: [bool; CORES],
    /// The peripherals not polled since power-on or their last reset, a bit
    /// for each. The next poll reaches them whatever their clock does, so that
    /// they drive their outputs.
    fresh: Vec<u64>,
    /// For each peripheral, its interrupt requests as of its last poll.
    requests: Vec<Requests>,
    /// For each peripheral, whether it reads which sources request each
    /// interrupt line.
    reads_sources: Vec<bool>,
    /// The peripherals to poll after a change of what they share, a bit for
    /// each.
    polled_for_shared: Vec<u64>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on. A flag raised at one edge requests its
    /// interrupt from the next.
    // TODO: check on Cortex-M0+ hardware how many cycles pass between a
    // peripheral raising its flag and the NVIC seeing the request. The
    // model makes it one, as on the AVR.
    lines: (u64, Lines, Lines),
    /// The peripherals to poll, a bit for each. Kept between polls to
    /// avoid allocating.
    due: Vec<u64>,
    /// The waits for a cycle.
    pub(super) timers: Vec<Timer>,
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
    /// Where a peripheral leaves what it waits for. Kept between polls to avoid
    /// allocating.
    waits: Vec<WaitRequest>,
    /// What peripherals asked of the memories they program in the poll in
    /// progress, in order.
    memory_requests: Vec<MemoryRequest>,
    /// For each core, whether a memory has changed since an idle one last
    /// looked, so that the next fetch of its loop may not be as the one before.
    pub(super) memory_changed: [bool; CORES],
    /// The bus accesses that peripherals asked for in the poll in
    /// progress, in the order they asked, and those that were queued until
    /// now. See [`WaitRequest::Access`].
    accesses: Vec<(Asker, IoAccess, Rights)>,
    /// The peripherals held in reset while the chip runs. See
    /// [`BusCx::peripheral_reset`].
    held: Vec<PeripheralId>,
    /// The peripherals to leave alone until a cycle, with what reports an
    /// access before it. See [`BusCx::peripheral_settle`].
    settling: Vec<(PeripheralId, u64, &'static str)>,
    /// The answers to those made, until the wait that asked takes its
    /// answer or is gone.
    pub(super) answers: Vec<(WaitKey, Result<u32, BusError>)>,
}

/// A wait for a change of its domain's clock, with the waker it left.
pub(super) struct ClockWait {
    pub(super) wait: WaitKey,
    domain: DomainId,
    /// The change count of that clock when the wait came.
    seen: usize,
    waker: Waker,
}

/// Which wait of which peripheral.
type WaitKey = (PeripheralId, u64);

/// Who made an access, and is to have its answer.
enum Asker {
    /// The core of this number.
    Core(usize),
    /// A bus master's wait, with the waker to wake with the answer: none once
    /// the wait is gone.
    Master(WaitKey, Option<Waker>),
    /// The core, which has abandoned the access.
    Nobody,
}

impl Asker {
    /// Forget the wait if it is one that `gone` says is gone.
    fn forget(&mut self, gone: impl Fn(WaitKey) -> bool) {
        if let Asker::Master(key, waker) = self
            && gone(*key)
        {
            *waker = None;
        }
    }
}

/// A wait for a cycle of a domain, with the waker it left.
pub(super) struct Timer {
    cycle: u64,
    domain: DomainId,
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
///
/// A peripheral whose domain stopped at the edge it was polled at has no
/// next cycle: its requests from then are those of the poll.
#[derive(Clone, Copy, Default)]
struct Requests {
    /// The last of the chip's edges at the cycle of that poll: that of the
    /// poll, or for a peripheral in an oscillator, the last before its next
    /// edge.
    polled: u64,
    /// The cycle of the poll in the peripheral's domain.
    own: u64,
    /// The requests at that cycle, one bit per line.
    now: u64,
    /// The requests from the cycle after, until it is polled again.
    next: u64,
}

impl Requests {
    fn at(self, cycle: u64) -> u64 {
        if cycle <= self.polled { self.now } else { self.next }
    }

    /// The cycle of the peripheral's domain that the requests at the
    /// chip's edge `cycle` were asked for.
    fn asked(self, cycle: u64) -> u64 {
        if cycle <= self.polled { self.own } else { self.own + 1 }
    }
}

/// Mark the peripheral `id` in `set`, a bit for each peripheral.
fn mark(set: &mut [u64], id: PeripheralId) {
    set[id.index() / 64] |= 1 << (id.index() % 64);
}

/// Whether the peripheral `id` is marked in `set`.
fn is_marked(set: &[u64], id: PeripheralId) -> bool {
    set[id.index() / 64] >> (id.index() % 64) & 1 != 0
}

/// Mark every peripheral of `others` in `set`, a bit for each peripheral.
fn mark_all(set: &mut [u64], others: &[u64]) {
    for (word, others) in set.iter_mut().zip(others) {
        *word |= others;
    }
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
            peripherals.get_mut(peripheral).waker_set(Waker::from(Arc::new(waker)));
        }
        let (mut polled_for_shared, mut fresh) = (vec![0; words], vec![0; words]);
        peripherals.ids().for_each(|id| mark(&mut fresh, id));
        for id in peripherals.ids() {
            if peripherals.get(id).polled_when_shared_changes() {
                mark(&mut polled_for_shared, id);
            }
        }
        Io {
            domains: vec![DomainId::CHIP; peripherals.len()],
            wake: None,
            oscillator_wake: None,
            later: None,
            starts: Vec::new(),
            oscillator_starts: Vec::new(),
            asks: Vec::new(),
            waits_for_nets: false,
            fresh,
            requests: vec![Requests::default(); peripherals.len()],
            reads_sources: peripherals
                .ids()
                .map(|id| peripherals.get(id).reads_interrupt_sources())
                .collect(),
            polled_for_shared,
            peripherals,
            map,
            lines: (0, Lines::NONE, Lines::NONE),
            due: vec![0; words],
            timers: Vec::new(),
            clock_waits: Vec::new(),
            running_waits: Vec::new(),
            clock_seen: 0,
            fault: None,
            frequency: None,
            answers_to_cores: [const { None }; CORES],
            pending: Vec::new(),
            queued: Vec::new(),
            halts: [0; CORES],
            events: [false; CORES],
            wakes_through,
            woken: vec![0; words],
            requests_changed: true,
            timers_changed: true,
            waits: Vec::new(),
            memory_requests: Vec::new(),
            memory_changed: [false; CORES],
            accesses: Vec::new(),
            held: Vec::new(),
            settling: Vec::new(),
            answers: Vec::new(),
        }
    }

    /// Put a peripheral in a clock domain. See [`super::Chip::domain_add`].
    pub(super) fn place(&mut self, id: PeripheralId, domain: DomainId) {
        self.domains[id.index()] = domain;
        self.timers_changed = true;
    }

    /// The clock domain of a peripheral.
    pub fn domain(&self, id: PeripheralId) -> DomainId {
        self.domains[id.index()]
    }

    /// Some domains started or stopped at the chip's edge `cycle`. A
    /// peripheral polled at that edge in one that stopped requests from then
    /// on what it requested at it. Those in one that starts are polled at its
    /// first edge, the chip's next. Every wait for a cycle is to be worked
    /// out again.
    pub(super) fn domains_changed(&mut self, changed: &[(DomainId, bool)], cycle: u64) {
        self.timers_changed = true;
        for &(domain, runs) in changed {
            self.starts.retain(|&(starting, _)| starting != domain);
            if runs {
                self.starts.push((domain, cycle + 1));
            }
        }
        for (index, requests) in self.requests.iter_mut().enumerate() {
            let stopped = changed.contains(&(self.domains[index], false));
            if stopped && requests.polled >= cycle && requests.next != requests.now {
                requests.next = requests.now;
                self.requests_changed = true;
            }
        }
    }

    /// The oscillator `domain` was started, with its first edge at
    /// `first`, when every peripheral in it is polled.
    pub(super) fn oscillator_started(&mut self, domain: DomainId, first: Time) {
        self.timers_changed = true;
        self.oscillator_starts.retain(|&(starting, _)| starting != domain);
        self.oscillator_starts.push((domain, first));
    }

    /// The oscillator `domain` was started on the chip's edges from `start`
    /// on, when every peripheral in it is polled.
    pub(super) fn oscillator_follows(&mut self, domain: DomainId, start: u64) {
        self.timers_changed = true;
        self.starts.push((domain, start));
    }

    /// The oscillator `domain` stopped after its edge `last`. A peripheral
    /// in it polled at that edge requests from then on what it requested
    /// at it.
    pub(super) fn oscillator_stopped(&mut self, domain: DomainId, last: u64) {
        self.timers_changed = true;
        self.oscillator_starts.retain(|&(starting, _)| starting != domain);
        self.starts.retain(|&(starting, _)| starting != domain);
        for (index, requests) in self.requests.iter_mut().enumerate() {
            let stopped = self.domains[index] == domain && requests.own >= last;
            if stopped && requests.next != requests.now {
                requests.next = requests.now;
                self.requests_changed = true;
            }
        }
    }

    /// The chip's own waker in the simulation, for wakes that come while
    /// the chip is not at work.
    pub(super) fn wake_through(&self, device: &Waker) {
        if self.wakes_through.device.get().is_none() {
            let _ = self.wakes_through.device.set(device.clone());
        }
    }

    /// Poll the peripherals that are due at `cx.cycle`, those `also` names,
    /// and after a change of what they share, those that ask for it. The
    /// contract is with [`Peripheral::poll`]. `mem` is what the
    /// peripherals' bus accesses reach besides them.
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
    fn poll(&mut self, cx: &mut BusCx, also: Also, mem: &mut dyn Memory) {
        let mut due = std::mem::take(&mut self.due);
        due.copy_from_slice(&self.fresh);
        if let Also::One(id) = also {
            mark(&mut due, id);
        }
        self.wake_waits(cx);
        if also == Also::All {
            for id in self.peripherals.ids() {
                mark(&mut due, id);
            }
        }
        // What was done before this poll may have changed what they share.
        if cx.shared_changed_take() {
            mark_all(&mut due, &self.polled_for_shared);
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
                // Nobody else is due: what was asked of the memories is done,
                // and then the bus accesses asked for are made.
                if !self.memory_requests.is_empty() {
                    self.memory_request(mem);
                }
                if self.accesses.is_empty() {
                    break;
                }
                accesses += self.accesses.len();
                assert!(
                    accesses <= MAX_ACCESSES,
                    "bus masters ask for more than {MAX_ACCESSES} accesses at cycle {}",
                    cx.cycle
                );
                self.accesses_make(cx, mem, &mut due);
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
                    let id = PeripheralId::from_index(64 * word + bit);
                    // Without a clock edge, nothing happens but what needs
                    // none, and a reset. The domain's start polls it.
                    if !cx.ticks(self.domains[id.index()])
                        && !is_marked(&self.fresh, id)
                        && !self.peripherals.get(id).runs_between_edges()
                    {
                        continue;
                    }
                    cx.set_woken(woken[word] >> bit & 1 != 0);
                    self.poll_one(id, cx);
                    // Those that it signals are polled in the next round.
                    self.signals_give(cx, |id| mark(&mut due, id));
                    // A poll can change what the peripherals share, as an
                    // access can.
                    if cx.shared_changed_take() {
                        mark_all(&mut due, &self.polled_for_shared);
                    }
                }
            }
        }
        self.due = due;
        self.woken = woken;
        self.fresh.fill(0);

        self.lines_update(cx);
    }

    /// Wake the waits whose cycle has come, and those for a clock or a reset
    /// that has changed since the last poll. The simulation wakes those for a
    /// net.
    fn wake_waits(&mut self, cx: &BusCx) {
        // The waits whose cycle has come, each in its domain. A wait in an
        // oscillator can come before the chip's edge being processed.
        if self.wake.is_some_and(|wake| wake <= cx.cycle)
            || self.oscillator_wake.is_some_and(|wake| wake <= cx.moment())
        {
            let mut index = 0;
            while index < self.timers.len() {
                let Timer { cycle, domain, .. } = self.timers[index];
                if cycle <= cx.cycle_in(domain) {
                    self.timers_changed = true;
                    self.timers.swap_remove(index).waker.wake();
                } else {
                    index += 1;
                }
            }
        }
        // The peripherals of the oscillators that start.
        let mut index = 0;
        while index < self.oscillator_starts.len() {
            let (domain, first) = self.oscillator_starts[index];
            if first > cx.moment() {
                index += 1;
                continue;
            }
            self.oscillator_starts.swap_remove(index);
            self.timers_changed = true;
            for (peripheral, &its) in self.domains.iter().enumerate() {
                if its == domain {
                    let word = &self.wakes_through.woken[peripheral / 64];
                    word.fetch_or(1 << (peripheral % 64), Ordering::AcqRel);
                }
            }
        }
        // The peripherals of the domains that start.
        let mut index = 0;
        while index < self.starts.len() {
            let (domain, start) = self.starts[index];
            if start > cx.cycle {
                index += 1;
                continue;
            }
            self.starts.swap_remove(index);
            for (peripheral, &its) in self.domains.iter().enumerate() {
                if its == domain {
                    let word = &self.wakes_through.woken[peripheral / 64];
                    word.fetch_or(1 << (peripheral % 64), Ordering::AcqRel);
                }
            }
        }
        // The waits for a clock which has changed. None has, if nothing has
        // since the last poll.
        let changes = cx.clock_changes();
        if std::mem::replace(&mut self.clock_seen, changes) != changes {
            let changed = |wait: &mut ClockWait| cx.changes_of(wait.domain) != wait.seen;
            for wait in self.clock_waits.extract_if(.., changed) {
                wait.waker.wake();
            }
        }
        // The waits for the chip to leave reset, if it runs.
        if !self.running_waits.is_empty() && cx.running_since().is_some() {
            for (_, waker) in self.running_waits.drain(..) {
                waker.wake();
            }
        }
    }

    /// Work out the interrupt lines at this cycle and the next, and the
    /// earliest wake.
    fn lines_update(&mut self, cx: &BusCx) {
        // Going through every peripheral for the lines and for the earliest
        // wake was a third of the toggle benchmark's polls, so both are
        // only worked out again when a peripheral said something new.
        //
        // Without that, every peripheral still requests what it did from
        // the cycle after its poll, which is what the lines were to be
        // from the cycle after the last poll.
        //
        // A peripheral in an oscillator may hold its requests past the next
        // cycle: `later` says until when, and the lines are worked out again
        // then.
        let (_, now, next) = self.lines;
        let later = self.later.is_some_and(|later| later <= cx.cycle + 1);
        if std::mem::take(&mut self.requests_changed) || now != next || later {
            let requests = self.requests.iter();
            let lines = |cycle| {
                let placed = requests.clone().zip(self.peripherals.ids());
                placed.fold(Lines::NONE, |lines, (requests, id)| {
                    lines | Lines::from_word(requests.at(cycle), self.peripherals.first_line(id))
                })
            };
            self.lines = (cx.cycle, lines(cx.cycle), lines(cx.cycle + 1));
            if cx.has_oscillators() {
                let held = requests.filter(|requests| requests.polled > cx.cycle);
                self.later = held
                    .filter(|requests| requests.now != requests.next)
                    .map(|requests| requests.polled + 1)
                    .min();
            }
        } else {
            self.lines = (cx.cycle, next, next);
        }
        // A peripheral's requests change only when it is polled, so asking
        // all of them must give the same.
        debug_assert_eq!(
            (self.lines.1, self.lines.2),
            (self.ask(cx, cx.cycle), self.ask(cx, cx.cycle + 1)),
            "a peripheral's interrupt requests changed without it being polled, at cycle {}",
            cx.cycle
        );
        if std::mem::take(&mut self.timers_changed) {
            let at = |timer: &Timer| cx.chip_cycle_of(timer.domain, timer.cycle);
            if cx.has_oscillators() {
                let own = |timer: &&Timer| cx.is_oscillator(timer.domain);
                self.wake = self.timers.iter().filter(|timer| !own(timer)).filter_map(at).min();
                let time = |timer: &Timer| cx.time_of(timer.domain, timer.cycle);
                let timers = self.timers.iter().filter(own).filter_map(time);
                let starts = self.oscillator_starts.iter().map(|&(_, first)| first);
                self.oscillator_wake = timers.chain(starts).min();
            } else {
                self.wake = self.timers.iter().filter_map(at).min();
            }
        }
    }

    /// Poll one peripheral, and take in what it says and asks for.
    fn poll_one(&mut self, id: PeripheralId, cx: &mut BusCx) {
        let index = id.index();
        let domain = self.domains[index];
        // One that was just reset starts at its clock's last edge, if this is
        // not one.
        if cx.ticks(domain) || is_marked(&self.fresh, id) {
            cx.enter(domain);
        } else {
            cx.enter_stopped(domain);
        }
        self.poll_in_domain(id, cx);
        cx.enter(DomainId::CHIP);
    }

    /// Poll one peripheral, with `cx` seen from its domain.
    fn poll_in_domain(&mut self, id: PeripheralId, cx: &mut BusCx) {
        let domain = cx.domain();
        // The peripheral's answers, for its poll. Those it does not take
        // stay for a later one.
        let answered = self.answers.iter().any(|&((asker, _), _)| asker == id);
        if answered {
            let (its, others) = std::mem::take(&mut self.answers)
                .into_iter()
                .partition(|&((asker, _), _)| asker == id);
            self.answers = others;
            cx.bus_answers_set(its.into_iter().map(|((_, wait), answer)| (wait, answer)).collect());
        }
        let peripheral = self.peripherals.get_mut(id);
        peripheral.poll(cx);
        if let Some(change) = cx.frequency_take() {
            assert_eq!(domain, DomainId::CHIP, "only a peripheral on the chip's clock changes it");
            let gone_by = change.from_edge < cx.cycle;
            assert!(!gone_by, "a peripheral changes the clock from an edge gone by");
            self.frequency = Some(change);
        }
        if answered {
            let left = cx.bus_answers_set(Vec::new());
            self.answers.extend(left.into_iter().map(|(wait, answer)| ((id, wait), answer)));
        }
        if let Some(fault) = cx.fault_take() {
            let fault = self.named(id, fault);
            self.fault.get_or_insert(fault);
        }
        if let Some(answer) = cx.answer_take() {
            let answer = answer.map_err(|fault| self.named(id, fault));
            self.answer_pending(id, answer);
        }
        // Without a clock, it goes on requesting what it did.
        if !cx.is_stopped() {
            self.requests_note(id, cx);
        }
        self.waits_take(id, cx);
    }

    /// Note what the peripheral `id`, which was just polled, requests.
    fn requests_note(&mut self, id: PeripheralId, cx: &BusCx) {
        let (index, domain) = (id.index(), cx.domain());
        let peripheral = self.peripherals.get(id);
        let (now, next) = (peripheral.interrupts(cx.cycle), peripheral.interrupts(cx.cycle + 1));
        // Nothing new is the same request as at its last poll, now and from
        // the next cycle on.
        // A domain that is stopped has no next cycle.
        let next = if cx.running(domain) { next } else { now };
        let before = self.requests[index];
        self.requests_changed |= [now, next, before.now] != [before.next; 3];
        let polled = cx.last_chip_edge_of_cycle();
        self.requests[index] = Requests { polled, own: cx.cycle, now, next };
    }

    /// Have the peripheral `id` do something other than a poll, with `cx` seen
    /// from its domain, and take in what it waits and asks for.
    fn enter<R>(
        &mut self,
        id: PeripheralId,
        cx: &mut BusCx,
        act: impl FnOnce(&mut dyn Peripheral, &mut BusCx) -> R,
    ) -> R {
        cx.enter(self.domains[id.index()]);
        let result = act(self.peripherals.get_mut(id), cx);
        if !cx.waits_mut().is_empty() {
            self.waits_take_entered(id, cx);
        }
        cx.enter(DomainId::CHIP);
        result
    }

    /// As [`Io::waits_take`], apart from the poll, as it is rare.
    ///
    /// That and what it calls are inlined into the poll, which the compiler did
    /// not do of its own accord once they had this second caller. Toggling a
    /// pin took 4% more host instructions then (`just bench rp2040/toggle`).
    #[cold]
    fn waits_take_entered(&mut self, id: PeripheralId, cx: &mut BusCx) {
        self.waits_take(id, cx);
    }

    /// Take in what the peripheral `id`, which was just polled or entered,
    /// waits and asks for. Each has numbers of its own for its waits, so this
    /// comes before any other peripheral does something.
    #[inline(always)]
    fn waits_take(&mut self, id: PeripheralId, cx: &mut BusCx) {
        // Most peripherals wait for nothing new.
        if cx.waits_mut().is_empty() {
            return;
        }
        let mut waits = cx.waits_take();
        for request in waits.drain(..) {
            match request {
                WaitRequest::Wait(wait, on, waker) => {
                    self.wait_for((id, wait), on, waker, cx);
                }
                WaitRequest::Cancel(wait, on) => self.wait_cancel((id, wait), on),
                WaitRequest::Access(wait, access, rights, waker) => {
                    self.accesses.push((Asker::Master((id, wait), Some(waker)), access, rights));
                }
                WaitRequest::Memory(request) => self.memory_requests.push(request),
                WaitRequest::CancelAccess(wait) => {
                    let key = (id, wait);
                    self.answers.retain(|&(asked, _)| asked != key);
                    self.askers_forget(|asked| asked == key);
                }
            }
        }
        *cx.waits_mut() = waits;
    }

    /// Keep the wait `key` for `on`, with the waker it left. A cycle is one of
    /// the domain that `cx` is seen from.
    #[inline(always)]
    fn wait_for(&mut self, key: WaitKey, on: WaitFor, waker: Waker, cx: &BusCx) {
        match on {
            WaitFor::Cycle(cycle) => {
                self.timers_changed = true;
                self.timers.push(Timer { cycle, domain: cx.domain(), wait: key, waker });
            }
            WaitFor::Net(net) => self.net_wait(key, Watch::Changes(net), waker),
            WaitFor::Wave(net) => self.net_wait(key, Watch::Wave(net), waker),
            WaitFor::Clock => {
                let (domain, seen) = (cx.domain(), cx.clock.changes());
                self.clock_waits.push(ClockWait { wait: key, domain, seen, waker });
            }
            WaitFor::Running => self.running_waits.push((key, waker)),
        }
    }

    /// Forget the wait `key`, which was for `on`.
    #[inline(always)]
    fn wait_cancel(&mut self, key: WaitKey, on: WaitFor) {
        let on = match on {
            WaitFor::Cycle(_) => {
                self.timers_changed = true;
                self.timers.retain(|timer| timer.wait != key);
                return;
            }
            WaitFor::Clock => return self.clock_waits.retain(|left| left.wait != key),
            WaitFor::Running => return self.running_waits.retain(|&(left, _)| left != key),
            WaitFor::Net(net) => Watch::Changes(net),
            WaitFor::Wave(net) => Watch::Wave(net),
        };
        self.asks.push(WatchRequest::Cancel(key.0, key.1, on));
    }

    /// Do what peripherals asked of the memories they program.
    fn memory_request(&mut self, mem: &mut dyn Memory) {
        if !self.memory_requests.is_empty() {
            self.memory_changed = [true; CORES];
        }
        for request in self.memory_requests.drain(..) {
            if let Err(fault) = mem.request(request) {
                self.fault.get_or_insert(fault);
            }
        }
    }

    /// Make the bus accesses that peripherals asked for, in the order they
    /// asked, and wake each with its answer. A peripheral that an access
    /// goes to becomes `due`, and so do those that are polled after a change
    /// of what they share, if it changed that.
    ///
    /// An address that neither memory nor a peripheral has is a bus
    /// error, which the bus master is answered with, and so is an access that a
    /// peripheral refuses with one. Any other fault
    /// stops the run, and the bus master is not answered: a register
    /// without a model, a memory that does not say what a bus master's
    /// access does, and what the model has no way for a bus master's
    /// access to do. That is to halt the core, or to change the clock.
    ///
    /// An access that its peripheral defers is answered once the peripheral
    /// does. Until then the peripheral stalls the bus: other accesses to it, by
    /// the core or by bus masters, are queued, and made in turn once it has
    /// answered. Those of the core come through here then.
    ///
    /// Bus masters do not contend for the bus: every access is made at
    /// the cycle it is asked for, beside the core's, however many there
    /// are. On the RP2040 the bus fabric's arbiters give each master its
    /// turn (RP2040-datasheet build 4c5ccacb2c2f section 2.1.1).
    fn accesses_make(&mut self, cx: &mut BusCx, mem: &mut dyn Memory, due: &mut [u64]) {
        for (asker, access, rights) in std::mem::take(&mut self.accesses) {
            if let Asker::Core(core) = asker {
                let others = cx.rights_set(rights);
                self.make_queued(core, access, cx, due);
                cx.rights_set(others);
                continue;
            }
            // No partition refuses the peripheral that answers for the address.
            let own = || {
                matches!(asker, Asker::Master((master, _), _)
                    if self.map.find(access.addr()) == Some(master))
            };
            let in_memory = match access {
                _ if mem.master_refused(access, rights) && !own() => None,
                IoAccess::Read(addr, size) => mem.master_read(addr, size),
                IoAccess::Write(addr, size, value) => {
                    let written = mem.master_write(addr, size, value);
                    for (event, lost) in self.events.iter_mut().zip(mem.reservations_lost_take()) {
                        *event |= lost;
                    }
                    written.map(|written| written.map(|()| 0))
                }
                IoAccess::WriteBit(..) => None,
            };
            // A peripheral that programs a memory finds out here which of its
            // pages are blank, as the others' reads of those go to it.
            let in_memory = in_memory.or_else(|| {
                let IoAccess::Read(addr, _) = access else { return None };
                (own() && mem.is_blank(addr))
                    .then_some(Err(ComponentFault::BadDataAddress { addr }))
            });
            // Memory answers beside a peripheral that stalls the bus, as when
            // the peripheral reads its memory for the answer.
            if in_memory.is_none()
                && let Some(id) = self.stalled_by(access)
            {
                if matches!(asker, Asker::Master((master, _), _) if master == id) {
                    let what = "an access of its own to it that waits for its answer to another";
                    let fault = self.named(id, PeripheralFault::Unmodelled { what });
                    self.fault.get_or_insert(fault);
                } else {
                    self.queued.push((id, asker, access, rights));
                }
                continue;
            }
            let answer = in_memory.unwrap_or_else(|| {
                let by = (cx.accessor_set(Accessor::Master), cx.rights_set(rights));
                let (answer, also) = self.access_make(access, cx);
                cx.accessor_set(by.0);
                cx.rights_set(by.1);
                if let Also::One(id) = also {
                    mark(due, id);
                }
                self.signals_give(cx, |id| mark(due, id));
                if cx.shared_changed_take() {
                    mark_all(due, &self.polled_for_shared);
                }
                if cx.halt_take() > 0 {
                    return Err(ComponentFault::Unmodelled {
                        what: "a bus master's access that halts the core",
                    });
                }
                if cx.frequency_take().is_some() {
                    return Err(ComponentFault::Unmodelled {
                        what: "a bus master's write that changes the clock",
                    });
                }
                if !cx.peripheral_resets_take().is_empty() {
                    return Err(ComponentFault::Unmodelled {
                        what: "a bus master's write that resets a peripheral",
                    });
                }
                match answer? {
                    Some(value) => Ok(value),
                    None => mem.unclaimed(access),
                }
            });
            // A fault is the answer, whether or not it was to come later.
            if cx.deferred_take() && answer.is_ok() {
                let id = self.map.find(access.addr()).expect("a peripheral deferred the access");
                self.pending.push((id, asker));
            } else {
                self.answer(asker, answer);
            }
        }
    }

    /// Give the answer to an access to who asked.
    fn answer(&mut self, asker: Asker, answer: Result<u32, ComponentFault>) {
        let (wait, waker) = match asker {
            Asker::Core(core) => {
                self.answers_to_cores[core] = Some(answer);
                return;
            }
            Asker::Nobody => return,
            Asker::Master(wait, waker) => (wait, waker),
        };
        let answer = match answer {
            Ok(value) => Ok(value),
            Err(
                ComponentFault::BadDataAddress { addr }
                | ComponentFault::Peripheral {
                    fault:
                        PeripheralFault::BadDataAddress { addr } | PeripheralFault::Refused { addr },
                    ..
                },
            ) => Err(BusError { addr }),
            Err(fault) => {
                self.fault.get_or_insert(fault);
                return;
            }
        };
        // Nobody waits for the answer once the wait is gone.
        if let Some(waker) = waker {
            self.answers.push((wait, answer));
            waker.wake();
        }
    }

    /// The peripheral `id` answers the access that it deferred. Those that were
    /// queued behind it are to be made.
    fn answer_pending(&mut self, id: PeripheralId, answer: Result<u32, ComponentFault>) {
        let index = self.pending.iter().position(|&(asked, _)| asked == id);
        let index = index.expect("a peripheral answered, and no access waits for it");
        let (_, asker) = self.pending.remove(index);
        self.answer(asker, answer);
        self.release_queued(id);
    }

    /// Have the accesses made that are queued for the peripheral `id`.
    fn release_queued(&mut self, id: PeripheralId) {
        let queued = self.queued.extract_if(.., |(to, ..)| *to == id);
        self.accesses.extend(queued.map(|(_, asker, access, rights)| (asker, access, rights)));
    }

    /// The peripheral `access` goes to, if it stalls the bus.
    fn stalled_by(&self, access: IoAccess) -> Option<PeripheralId> {
        if self.pending.is_empty() {
            return None;
        }
        let id = self.map.find(access.addr())?;
        self.stalls(id).then_some(id)
    }

    /// Whether the peripheral `id` stalls the bus: it has an access to answer.
    pub(super) fn stalls(&self, id: PeripheralId) -> bool {
        self.pending.iter().any(|&(asked, _)| asked == id)
    }

    /// Make an access of `core`'s that was queued, and give the core its
    /// answer, unless that comes later still. What it asks of the chip is done
    /// as for one that was not queued.
    fn make_queued(&mut self, core: usize, access: IoAccess, cx: &mut BusCx, due: &mut [u64]) {
        let by = (cx.accessor_set(Accessor::Core), cx.core_set(core));
        let (answer, also) = self.access(access, cx);
        cx.accessor_set(by.0);
        cx.core_set(by.1);
        if let Also::One(id) = also {
            mark(due, id);
        }
        if cx.shared_changed_take() {
            mark_all(due, &self.polled_for_shared);
        }
        self.halts[core] += cx.halt_take();
        let deferred = cx.deferred_take();
        self.frequency = cx.frequency_take().or(self.frequency.take());
        if self.reset_and_signal(cx) {
            for id in self.peripherals.ids() {
                mark(due, id);
            }
        }
        if !deferred || answer.is_err() {
            let value = |value: Option<u32>| value.expect("a peripheral has the address");
            self.answers_to_cores[core] = Some(answer.map(value));
        }
    }

    /// Reset the peripherals and give the signals that an access asked for.
    /// Returns whether there were any.
    fn reset_and_signal(&mut self, cx: &mut BusCx) -> bool {
        let resets = cx.peripheral_resets_take();
        for &reset in &resets {
            self.reset_one(reset, cx);
        }
        let signalled = self.signals_give(cx, |_| ());
        !resets.is_empty() || signalled
    }

    /// Give the signals that peripherals asked for, and those that the
    /// signalled ask for in turn, in order. `each` is called with the
    /// peripheral that gets one. Returns whether there were any.
    fn signals_give(&mut self, cx: &mut BusCx, mut each: impl FnMut(PeripheralId)) -> bool {
        let mut given = 0;
        loop {
            let signals = cx.signals_take();
            if signals.is_empty() {
                return given > 0;
            }
            given += signals.len();
            assert!(given < MAX_SIGNALS, "peripherals keep signalling at cycle {}", cx.cycle);
            for (addr, signal) in signals {
                let id = self.map.find(addr);
                let id = id.expect("a peripheral that gets a signal has registers");
                if let (Err(fault), _) = self.signal(id, signal, cx) {
                    self.fault.get_or_insert(fault);
                }
                each(id);
            }
        }
    }

    /// Forget the waits for an access that `gone` says are gone. The accesses
    /// are made all the same.
    fn askers_forget(&mut self, gone: impl Fn(WaitKey) -> bool) {
        self.accesses.iter_mut().for_each(|(asker, ..)| asker.forget(&gone));
        self.queued.iter_mut().for_each(|(_, asker, ..)| asker.forget(&gone));
        self.pending.iter_mut().for_each(|(_, asker)| asker.forget(&gone));
    }

    /// Forget the waits of the peripheral `of` for nets, or without one, those
    /// of all.
    fn net_waits_forget(&mut self, of: Option<PeripheralId>) {
        // The simulation looks through every net for them. Most chips are reset
        // once, before anything waits.
        if self.waits_for_nets {
            self.asks.push(WatchRequest::CancelAll(of));
        }
    }

    /// Leave the waker of the wait `key` with the simulation, for what `on`
    /// says.
    fn net_wait(&mut self, key: WaitKey, on: Watch, waker: Waker) {
        self.waits_for_nets = true;
        self.asks.push(WatchRequest::Wait(key.0, key.1, on, waker));
    }

    /// The interrupt requests at the chip's edge `cycle`, asking every
    /// peripheral for its domain's cycle then. One in a domain that is to
    /// start holds what it requested until it is polled at the start.
    fn ask(&self, cx: &BusCx, cycle: u64) -> Lines {
        let ids = self.peripherals.ids();
        ids.fold(Lines::NONE, |lines, id| {
            let domain = self.domains[id.index()];
            let starting = self.starts.iter().any(|&(starting, _)| starting == domain)
                || self.oscillator_starts.iter().any(|&(starting, _)| starting == domain);
            let requested = if starting {
                self.requests[id.index()].at(cycle)
            } else {
                self.peripherals.get(id).interrupts(cx.cycle_in_at(domain, cycle))
            };
            lines | Lines::from_word(requested, self.peripherals.first_line(id))
        })
    }

    /// Do something to the peripherals at `cx.cycle`, then poll those it
    /// concerns: `act` says which besides those that are due. All of them
    /// are polled if it changed the clock or reset a peripheral. Returns what
    /// `act` did, and what it, or a peripheral as it was polled, asked for.
    pub(super) fn perform<R>(
        &mut self,
        cx: &mut BusCx,
        mem: &mut dyn Memory,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> Performed<R> {
        // A wake from here on is seen before this returns, so the
        // simulation need not be told of it.
        self.wakes_through.busy.store(true, Ordering::Release);
        std::mem::swap(cx.waits_mut(), &mut self.waits);
        let (result, also) = act(self, cx);
        let frequency = cx.frequency_take();
        let mut halts = [0; CORES];
        halts[cx.core()] = cx.halt_take();
        let deferred = cx.deferred_take();
        let changed = self.reset_and_signal(cx) || frequency.is_some();
        self.poll(cx, if changed { Also::All } else { also }, mem);
        std::mem::swap(cx.waits_mut(), &mut self.waits);
        self.wakes_through.busy.store(false, Ordering::Release);
        // A wake from another thread may have come since the chip last
        // looked: pass it on.
        if self.wakes_through.woken.iter().any(|bits| bits.load(Ordering::Acquire) != 0)
            && let Some(device) = self.wakes_through.device.get()
        {
            device.wake_by_ref();
        }
        // A peripheral polled after `act` asked for the later change.
        let frequency = self.frequency.take().or(frequency);
        assert_eq!(cx.halt_take(), 0, "only a register access or a signal halts the core");
        assert!(!cx.deferred_take(), "only a register access is deferred");
        for (halt, queued) in halts.iter_mut().zip(std::mem::take(&mut self.halts)) {
            *halt += queued;
        }
        let sent = cx.event_take();
        let events = std::mem::take(&mut self.events).map(|own| own || sent);
        let asked = cx.has_asked()
            || frequency.is_some()
            || self.fault.is_some()
            || self.answers_to_cores.iter().any(Option::is_some);
        let asked = asked.then(|| {
            let resets = cx.peripheral_resets_take();
            assert!(resets.is_empty(), "only a register access resets a peripheral");
            assert!(cx.answer_take().is_none(), "only a poll answers a deferred access");
            Box::new(AskedOfChip {
                frequency,
                gates: cx.gates_take(),
                oscillators: cx.oscillators_take(),
                answers: std::mem::take(&mut self.answers_to_cores),
                reset: cx.reset_take(),
                core_resets: cx.core_resets_take(),
                core_settings: cx.core_settings_take(),
                core_signals: cx.core_signals_take(),
                fault: self.fault.take(),
            })
        });
        Performed { result, halts, events, deferred, asked }
    }

    /// The interrupt requests visible at `cycle`.
    pub fn interrupts(&self, cycle: u64) -> &Lines {
        let (polled, now, next) = &self.lines;
        if cycle <= *polled { now } else { next }
    }

    /// The next of the chip's edges at which a peripheral in a domain of
    /// the chip's clock has something to do, or an interrupt request
    /// changes.
    pub(super) fn wake(&self) -> Option<u64> {
        let (polled, now, next) = self.lines;
        // Asked for after every access. One iterator over all of these took 70
        // host instructions more.
        let mut wake = self.wake;
        let mut also = |cycle| wake = Some(wake.map_or(cycle, |wake: u64| wake.min(cycle)));
        if now != next {
            also(polled + 1);
        }
        if let Some(later) = self.later {
            also(later);
        }
        for &(_, start) in &self.starts {
            also(start);
        }
        wake
    }

    /// The next time at which a peripheral in an oscillator has something
    /// to do.
    pub(super) fn oscillator_wake(&self) -> Option<Time> {
        self.oscillator_wake
    }

    /// Access a peripheral's register, for the core or a debugger. The value
    /// is `None` if no peripheral has the address.
    ///
    /// An access of the core's to a peripheral that stalls the bus is deferred
    /// too, and made once the peripheral has answered the one before.
    pub(super) fn access(
        &mut self,
        access: IoAccess,
        cx: &mut BusCx,
    ) -> (Result<Option<u32>, ComponentFault>, Also) {
        if cx.outside() {
            return self.access_make(access, cx);
        }
        if let Some(id) = self.stalled_by(access) {
            self.queued.push((id, Asker::Core(cx.core()), access, cx.rights()));
            cx.defer().expect("the core can wait");
            return (Ok(Some(0)), Also::Nothing);
        }
        let (answer, also) = self.access_make(access, cx);
        if let (true, true, Also::One(id)) = (cx.deferred(), answer.is_ok(), also) {
            self.pending.push((id, Asker::Core(cx.core())));
        }
        (answer, also)
    }

    /// Make an access to a peripheral's register at once.
    fn access_make(
        &mut self,
        access: IoAccess,
        cx: &mut BusCx,
    ) -> (Result<Option<u32>, ComponentFault>, Also) {
        let Some(id) = self.map.find(access.addr()) else { return (Ok(None), Also::Nothing) };
        if self.map.others(access.addr()).is_empty() {
            return (self.access_part(id, access, cx), Also::One(id));
        }
        (self.access_shared(id, access, cx), Also::All)
    }

    /// Make an access to a register that several peripherals have bits of, of
    /// which `first` is the first: to each in turn.
    fn access_shared(
        &mut self,
        first: PeripheralId,
        access: IoAccess,
        cx: &mut BusCx,
    ) -> Result<Option<u32>, ComponentFault> {
        let others = self.map.others(access.addr()).to_vec();
        let mut value = 0;
        for id in std::iter::once(first).chain(others) {
            value |= self.access_part(id, access, cx)?.expect("it has the register");
            if cx.deferred_take() {
                let what = "a later answer to an access to a register that it shares";
                return Err(self.named(id, PeripheralFault::Unmodelled { what }));
            }
        }
        Ok(Some(value))
    }

    /// Make an access to the register that the peripheral `id` has at its
    /// address.
    fn access_part(
        &mut self,
        id: PeripheralId,
        access: IoAccess,
        cx: &mut BusCx,
    ) -> Result<Option<u32>, ComponentFault> {
        if self.held.contains(&id) && !self.peripherals.get(id).is_reached_in_reset() {
            let what = "an access to it while it is held in reset";
            return Err(self.named_at(access.addr(), id, PeripheralFault::Unmodelled { what }));
        }
        if !self.settling.is_empty() {
            self.check_settled(id, cx);
        }
        let sources = self.reads_sources[id.index()].then(|| self.sources(id, cx.cycle));
        cx.interrupt_sources_set(sources);
        let result = self.enter(id, cx, |peripheral, cx| match access {
            IoAccess::Read(addr, size) => peripheral.read(addr, size, cx).map(Some),
            IoAccess::Write(addr, size, value) => {
                // A core passes the whole register that it stores a part of.
                peripheral.write(addr, size, size.truncate(value), cx).map(|()| Some(0))
            }
            IoAccess::WriteBit(addr, bit, value) => {
                peripheral.bit_write(addr, bit, value, cx).map(|()| Some(0))
            }
        });
        cx.interrupt_sources_set(None);
        result.map_err(|fault| self.named_at(access.addr(), id, fault))
    }

    /// Which sources of each peripheral but `reader` request each line at
    /// `cycle`, as the chip has its requests from its last poll.
    fn sources(&self, reader: PeripheralId, cycle: u64) -> Box<[u32; Lines::COUNT as usize]> {
        let mut sources = Box::new([0; Lines::COUNT as usize]);
        for id in self.peripherals.ids().filter(|&id| id != reader) {
            let (requests, first) = (self.requests[id.index()], self.peripherals.first_line(id));
            let (mut lines, asked) = (requests.at(cycle), requests.asked(cycle));
            while lines != 0 {
                let own = lines.trailing_zeros();
                let requested = self.peripherals.get(id).interrupt_sources(own, asked);
                let line = first + own;
                sources[line as usize] |= requested << self.peripherals.sources_at(id, line);
                lines &= lines - 1;
            }
        }
        sources
    }

    /// Drop the answer to the deferred access, which `core` has abandoned.
    /// If the access is still queued, it is not made.
    pub(super) fn answer_drop(&mut self, core: usize) {
        let its = |asker: &Asker| matches!(asker, Asker::Core(asked) if *asked == core);
        self.queued.retain(|(_, asker, ..)| !its(asker));
        for (_, asker) in &mut self.pending {
            if its(asker) {
                *asker = Asker::Nobody;
            }
        }
    }

    /// Offer every peripheral the core's request for a reset, until one
    /// takes it. Whether one did.
    pub(super) fn reset_requested(&mut self, cx: &mut BusCx) -> (bool, Also) {
        let mut ids = self.peripherals.ids();
        let taken = ids.any(|id| self.enter(id, cx, Peripheral::reset_requested));
        (taken, Also::All)
    }

    /// Tell every peripheral that the core has entered the handler for
    /// `vector`, for those that clear their flag then.
    pub(super) fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> ((), Also) {
        for id in self.peripherals.ids() {
            // Only a peripheral with the vector among its lines can have
            // requested it.
            let own = vector.checked_sub(self.peripherals.first_line(id)).filter(|&own| own < 64);
            let Some(own) = own else { continue };
            self.enter(id, cx, |peripheral, cx| peripheral.acknowledge(own, cx));
        }
        ((), Also::All)
    }

    /// Tell every peripheral that the core has gone to sleep in `mode`, or
    /// woken with `None`. A peripheral that cannot faults, by its name.
    pub(super) fn sleep(
        &mut self,
        mode: Option<u32>,
        cx: &mut BusCx,
    ) -> (Result<(), ComponentFault>, Also) {
        for id in self.peripherals.ids() {
            let slept = self.enter(id, cx, |peripheral, cx| peripheral.sleep(mode, cx));
            if let Err(fault) = slept {
                return (Err(self.named(id, fault)), Also::All);
            }
        }
        (Ok(()), Also::All)
    }

    /// Give the peripheral `id` a `signal`. One that does not expect
    /// it faults, by its name.
    pub(super) fn signal(
        &mut self,
        id: PeripheralId,
        signal: Signal,
        cx: &mut BusCx,
    ) -> (Result<(), ComponentFault>, Also) {
        let mut result = self.enter(id, cx, |peripheral, cx| peripheral.signal(signal, cx));
        // The instruction that gave the signal waits, as for an access.
        if cx.deferred() && result.is_ok() {
            if self.stalls(id) {
                let what = "a signal that is answered later while an access waits for its answer";
                result = Err(PeripheralFault::Unmodelled { what });
            } else {
                self.pending.push((id, Asker::Core(cx.core())));
            }
        }
        (result.map_err(|fault| self.named(id, fault)), Also::One(id))
    }

    /// `fault`, raised by the peripheral `id`, with its name.
    fn named(&self, id: PeripheralId, fault: PeripheralFault) -> ComponentFault {
        ComponentFault::Peripheral { peripheral: self.peripherals.name(id).to_owned(), fault }
    }

    /// `fault`, of an access at `addr` to the peripheral `id`, with the name of
    /// the peripheral or of the part of it that is there.
    fn named_at(&self, addr: u32, id: PeripheralId, fault: PeripheralFault) -> ComponentFault {
        match self.map.part(addr) {
            Some(part) => ComponentFault::Peripheral { peripheral: part.to_owned(), fault },
            None => self.named(id, fault),
        }
    }

    /// Report an access to the peripheral `id` if it has yet to settle, once.
    fn check_settled(&mut self, id: PeripheralId, cx: &mut BusCx) {
        self.settling.retain(|&(settling, cycle, by)| {
            if settling == id && cx.cycle < cycle {
                cx.report(Finding::erratum(cx.time(), by));
            }
            settling != id && cx.cycle < cycle
        });
    }

    /// Put a peripheral in reset, after forgetting its waits, let it out, or
    /// note until when to leave it alone. One in reset stays as the reset left
    /// it, as nothing reaches its registers.
    fn reset_one(&mut self, reset: PeripheralReset, cx: &mut BusCx) {
        let find = |addr| self.map.find(addr).expect("a peripheral to reset has registers");
        let id = match reset {
            PeripheralReset::Hold(addr) => find(addr),
            PeripheralReset::Release(addr) => {
                let id = find(addr);
                self.held.retain(|&held| held != id);
                return;
            }
            PeripheralReset::Settle { addr, cycle, by } => {
                let id = find(addr);
                self.settling.retain(|&(settling, ..)| settling != id);
                self.settling.push((id, cycle, by));
                return;
            }
        };
        if self.held.contains(&id) {
            return;
        }
        self.held.push(id);
        mark(&mut self.fresh, id);
        self.timers.retain(|timer| timer.wait.0 != id);
        self.answers.retain(|&((asker, _), _)| asker != id);
        self.askers_forget(|(asker, _)| asker == id);
        // Those queued for it meet a peripheral in reset.
        self.release_queued(id);
        if let Some(index) = self.pending.iter().position(|&(asked, _)| asked == id)
            && let (_, Asker::Master(_, Some(_))) = self.pending.remove(index)
        {
            let what = "a reset of it while a bus master waits for its answer";
            let fault = self.named(id, PeripheralFault::Unmodelled { what });
            self.fault.get_or_insert(fault);
        }
        self.net_waits_forget(Some(id));
        self.clock_waits.retain(|waiting| waiting.wait.0 != id);
        self.running_waits.retain(|&((waiting, _), _)| waiting != id);
        self.timers_changed = true;
        let reset = self.enter(id, cx, Peripheral::reset_alone);
        if let Err(fault) = reset {
            let fault = self.named(id, fault);
            self.fault.get_or_insert(fault);
        }
    }

    /// Reset every peripheral, after forgetting their waits, which belong
    /// to what the reset ends. A peripheral that cannot reset faults, by
    /// its name.
    pub(super) fn reset(
        &mut self,
        cause: Reset,
        cx: &mut BusCx,
    ) -> (Result<(), ComponentFault>, Also) {
        self.held.clear();
        self.settling.clear();
        self.timers.clear();
        self.answers.clear();
        self.pending.clear();
        self.queued.clear();
        self.halts = [0; CORES];
        self.net_waits_forget(None);
        self.waits_for_nets = false;
        self.clock_waits.clear();
        self.running_waits.clear();
        self.timers_changed = true;
        self.requests_changed = true;
        for id in self.peripherals.ids() {
            mark(&mut self.fresh, id);
            let reset = self.enter(id, cx, |peripheral, cx| peripheral.reset(cause, cx));
            if let Err(fault) = reset {
                return (Err(self.named(id, fault)), Also::All);
            }
        }
        (Ok(()), Also::All)
    }
}

/// What doing something to the peripherals came to. See [`Io::perform`].
pub(super) struct Performed<R> {
    pub(super) result: R,
    /// The cycles to halt each core for.
    pub(super) halts: [u64; CORES],
    /// Whether each core gets an event: a peripheral sent one, or a bus master
    /// ended its reservation.
    pub(super) events: [bool; CORES],
    /// Whether `act` deferred its answer.
    pub(super) deferred: bool,
    /// What is rarely asked for, if any of it was.
    pub(super) asked: Option<Box<AskedOfChip>>,
}

/// What peripherals rarely ask of the chip, for it to do once they are polled.
/// It is apart from [`Performed`], which each access to a register returns.
#[derive(Default)]
pub(super) struct AskedOfChip {
    /// The change of the chip's own clock.
    pub(super) frequency: Option<ClockChange>,
    /// The domains to open or close, in order.
    pub(super) gates: Vec<(DomainId, bool)>,
    /// The oscillators to start or stop, in order.
    pub(super) oscillators: Vec<(DomainId, Oscillate)>,
    /// The answer to a deferred access of each core.
    pub(super) answers: [Option<Result<u32, ComponentFault>>; CORES],
    pub(super) reset: Option<ResetRequest>,
    /// The cores to hold in reset or let out, with whether to hold.
    pub(super) core_resets: Vec<(usize, CoreReset)>,
    /// What to change about cores, in order.
    pub(super) core_settings: Vec<(usize, CoreSetting)>,
    /// What to tell cores, in order.
    pub(super) core_signals: Vec<(usize, Signal)>,
    /// A fault a peripheral stopped the machine with from a poll, or that
    /// a bus master's access met.
    pub(super) fault: Option<ComponentFault>,
}

impl AskedOfChip {
    /// Whether it changes any clock.
    pub(super) fn changes_clocks(&self) -> bool {
        self.frequency.is_some() || !self.gates.is_empty() || !self.oscillators.is_empty()
    }
}

/// The most bus accesses that bus masters may ask for at one cycle. A real
/// one spends cycles on each, so more is a mistake in a model.
const MAX_ACCESSES: usize = 1000;

/// The most signals that peripherals may give for one poll or access. More is
/// a circle of peripherals that answer each other.
const MAX_SIGNALS: usize = 1000;
