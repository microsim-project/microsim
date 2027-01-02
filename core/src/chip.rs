//! A microcontroller as a device in a [`Sim`](crate::sim::Sim): a CPU
//! core, its memory, and the peripherals around it, whatever the core.
//!
//! A CPU crate implements [`Core`] for its core and [`Memory`] for the
//! memory the core reaches directly, or takes that of [`layout`], which also
//! places the peripherals. [`Machine`] does the rest, the same for every chip:
//!
//! - It owns the chip's clock. Peripherals count its cycles, or those of a
//!   clock domain gated from it (see [`domain`]). What they wait for, and what
//!   the core sleeps until, become times for the simulation.
//! - An access to a peripheral happens in the simulation as it is at that
//!   cycle. The core waits for it while everything due by then happens, and
//!   everything the access sets off at that instant happens before the core
//!   next reaches outside itself.
//! - A core that is asleep, or going round a loop that changes nothing, is
//!   blocked: time can skip ahead to whatever wakes it.
//! - A chip may have two cores, see [`Machine::with_second_core`]. The one that
//!   is furthest behind goes next, so that each sees what the other has done up
//!   to its own cycle. They wait for each other at the memories and the
//!   peripherals only on a chip that has a [`crossbar`].
//! - A reset of the chip resets the core and every peripheral, at the cycle the
//!   core has reached. Memory keeps what it holds.
//! - A chip whose supply is off does nothing and drives nothing. When the
//!   supply returns, the chip starts as at power-on. Its cycles go on counting.
//! - A peripheral can be a bus master, such as a DMA: it reaches memory and the
//!   other peripherals through
//!   [`WaitRequest::Access`](crate::peripheral::WaitRequest::Access). The core
//!   runs ahead of the peripherals by up to a whole instruction, and an
//!   exception entry, PUSH, POP or STM takes many cycles. So a bus master's
//!   access to memory can see the core's writes from later in the instruction
//!   that is under way, and the core's reads late in an instruction miss a bus
//!   master's writes from earlier in it.

use std::any::Any;
use std::fmt;

use microsim_loader::{LoadError, Segment};

use crate::fault::ComponentFault;
use crate::finding::{Finding, FindingKind};
use crate::lines::Lines;
use crate::peripheral::{
    BusCx, CoreReset, CoreSetting, MemoryRequest, PeekCx, PeripheralId, Reset, ResetRequest,
    Rights, Signal, Size,
};
use crate::sim::air::AirChange;
use crate::sim::net::{NetId, Nets};
use crate::sim::{Builder, Clock, ClockChange, DeviceCx, Effect, Rate, Time};
use crate::units::Frequency;

pub mod crossbar;
mod die;
pub mod domain;
mod io;
pub mod layout;
mod machine;
pub mod oscillator;
mod outage;
mod power;
mod speed;
mod standalone;
pub mod wait_states;

use crossbar::Crossbar;
pub use die::Die;
use domain::Oscillate;
pub use domain::{DomainCount, DomainId, Domains, OscillatorSource};
use io::{Also, Performed};
pub use io::{Io, IoAccess};
pub use machine::{Machine, MachineBuilder, SecondCore, Wiring};
use outage::{Drives, PowerSwitch, Supplying, drives_keep};
pub use power::{Power, Supplied, Supply, SupplyPin, backed_up_watch, power, supplies_watch};
use speed::SpeedCheck;
pub use speed::SpeedGrade;
pub use standalone::Standalone;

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

/// The most cores that a chip can have.
pub(crate) const CORES: usize = 2;

/// What the chip has for one of its cores, until the core takes it.
#[derive(Default)]
struct ForCore {
    /// Cycles for which the instruction being executed asked to halt the
    /// core after it. See [`BusCx::core_halt`].
    halt: u64,
    /// A peripheral sent the core an event, which it has yet to see. See
    /// [`BusCx::event_send`].
    event: bool,
    /// A peripheral has yet to answer an access. See [`BusCx::defer`].
    deferred: bool,
    /// The answer to the deferred access, and the cycle it came at.
    answer: Option<(u64, Result<u32, ComponentFault>)>,
    /// A peripheral had the core held in reset, or let out, at this cycle. See
    /// [`BusCx::core_reset`].
    reset: Option<(u64, CoreReset)>,
    /// What peripherals told the core that it has yet to hear. See
    /// [`BusCx::core_signal`].
    signals: Vec<Signal>,
}

/// A clock that a chip gets from its board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardClock {
    /// Its frequency in hertz.
    pub hz: u64,
    /// The time of one of its edges, for a clock that runs before the chip
    /// does: the chip's edge 0 is then at the first at or after its start.
    /// Without one, as for a crystal, the clock starts with the chip.
    pub phase: Option<Time>,
}

/// Works out a chip's clock, or that of an oscillator on it, from what is on
/// its board, and tells the peripherals that need to know. See
/// [`Chip::clocked_by_board`] and [`Chip::oscillator_add_board`].
type FindClock = Box<dyn Fn(&mut StartCx) -> Result<BoardClock, ComponentFault> + Send>;

/// What finds a chip's clock on its board as the chip starts has to do it with.
pub struct StartCx<'a> {
    /// The chip's peripherals, to tell those that need to know the frequency.
    pub io: &'a mut Io,
    pub nets: &'a Nets,
    /// When the chip starts.
    pub time: Time,
    findings: Vec<Finding<()>>,
    /// The nets to look at again when what they carry changes.
    look_again: Vec<NetId>,
    /// The pin the chip waits for a clock on, and what a finding calls it, or
    /// `None` if it waits only for an instant.
    awaited: Option<(NetId, Option<&'static str>)>,
}

impl StartCx<'_> {
    /// Report something probably wrong with the board, once the chip starts.
    pub fn report(&mut self, finding: Finding<()>) {
        self.findings.push(finding);
    }

    /// Look for the clocks again whenever what `net` carries changes, if the
    /// chip cannot start now.
    pub fn look_again(&mut self, net: NetId) {
        self.look_again.push(net);
    }

    /// Have the chip wait for a clock on `net`, the pin called `by`, which
    /// carries none now, if it cannot start for that reason: it does nothing
    /// until the clock comes, as on hardware.
    ///
    /// One that does not come in the instant the chip gets its power is a
    /// [`FindingKind::NoClock`].
    pub fn wait_for_clock(&mut self, net: NetId, by: &'static str) {
        self.look_again(net);
        self.awaited = Some((net, Some(by)));
    }

    /// Have the chip wait for a clock on `net`, which carries none now, only
    /// for the instant in which it gets its power, if it cannot start for that
    /// reason: an oscillator that gets its power with the chip starts in that.
    /// Then the fault stands.
    ///
    /// This is for a clock that only a part of the chip runs from, without
    /// which the rest would run on hardware.
    pub fn wait_an_instant_for_clock(&mut self, net: NetId) {
        self.look_again(net);
        self.awaited.get_or_insert((net, None));
    }
}

/// A chip's wait for its clock before it starts.
#[derive(Clone, Copy)]
struct Awaited {
    net: NetId,
    /// What a finding calls the pin. Without one, the chip waits only for an
    /// instant.
    by: Option<&'static str>,
    /// When the chip began to wait.
    since: Time,
    /// The instant in which the wait began is over, and if there is a finding
    /// for that, it has been reported.
    over: bool,
}

impl Awaited {
    /// When the clock is missing: once the instant is over in which the wait
    /// began, as an oscillator that gets its power with the chip starts in
    /// that.
    fn deadline(&self) -> Option<Time> {
        (!self.over).then(|| self.since + Time::from_ps(1))
    }
}

/// Everything on the chip except the core and its memory.
pub struct Chip {
    pub io: Io,
    /// The core clock, which the peripherals count, and the domains gated
    /// from it.
    domains: Domains,
    /// The clock's rate at power-on, which a reset returns to.
    rate: Rate,
    /// What finds the frequencies that come from the board, each with its
    /// domain, whenever the chip starts.
    find_clocks: Vec<(DomainId, FindClock)>,
    /// `find_clocks` have found their clocks since the chip got its supply.
    clocks_found: bool,
    /// The chip has started before, so its clock has counted cycles.
    has_run: bool,
    /// What follows the chip's supply, once the chip is built.
    power: Option<PowerSwitch>,
    /// The supply has returned, and the chip has yet to start: what it drove as
    /// it lost the supply.
    returned: Option<Drives>,
    /// The edge at which the chip got its supply.
    powered: u64,
    /// While the chip has not started because it waits for its clock.
    awaited: Option<Awaited>,
    /// What the peripherals share.
    shared: SharedState,
    /// What checks the clock against the supplies that limit it.
    speeds: Vec<SpeedCheck>,
    /// What the chip has for each core.
    for_cores: [ForCore; CORES],
    /// What a peripheral has each core's accesses carry. See
    /// [`BusCx::core_rights_set`].
    core_rights: [Option<Rights>; CORES],
    /// The domain that each core counts besides its own clock. See
    /// [`Chip::core_count`].
    counted: [Option<DomainId>; CORES],
    /// A clock has changed since the machine last told the cores.
    clocks_changed: bool,
    /// The interrupt lines that a peripheral hides from each core. See
    /// [`BusCx::core_lines_hide`].
    hidden: [Lines; CORES],
    /// The core that executes or makes the access under way, or whose sleep the
    /// peripherals hear of.
    core: usize,
    /// The core that executes has the memory to itself until this cycle. See
    /// [`Chip::alone_until`].
    alone_until: u64,
    /// Where the bus masters wait for each other, if they do.
    crossbar: Option<Box<Crossbar>>,
    /// The access being made is not the core's.
    outside: bool,
    /// A peripheral holds the chip in reset: the core does not run.
    held: bool,
    /// The core sleeps in a mode in which nothing runs from the chip's clock.
    /// See [`Core::stops_clock`].
    clock_stopped: bool,
    /// The cause and cycle of the last reset since power-on, if any.
    last_reset: Option<(Reset, u64)>,
    /// The cycle from which the chip runs, unless it is held in reset.
    running_since: Option<u64>,
    /// The chip was reset since the machine last looked, so its core has
    /// to be reset too.
    core_reset: bool,
    /// The chip has started with its supply back since the machine last looked,
    /// so its core has to be as at power-on.
    core_powered: bool,
    /// An edge that a change of the clock put off, until it comes, and the time
    /// that it had. The cores wait for it, rather than run ahead to it, as
    /// another change may bring it forward.
    put_off: Option<(u64, Time)>,
    /// When the chip was last polled.
    looked: Option<Time>,
    /// The time of a poll, until the poll takes it.
    polled: Option<Time>,
    /// Where the core starts, if a peripheral let the chip out of reset
    /// with an address of its own. See [`BusCx::reset_release_from`].
    start_from: Option<u32>,
    /// A fault found while the peripherals were at work rather than in an
    /// access by the core: one that a peripheral stopped the machine with
    /// from a poll, that a bus master's access met, or of a peripheral that
    /// could not reset when another asked for a reset. The machine stops
    /// with it.
    fault: Option<ComponentFault>,
}

impl Chip {
    /// Peripherals, counting a clock that starts at `rate`, and sharing
    /// nothing.
    pub fn new(io: Io, rate: impl Into<Rate>) -> Chip {
        let rate = rate.into();
        let shared = SharedState::default();
        Chip {
            io,
            domains: Domains::new(Clock::new(rate)),
            rate,
            find_clocks: Vec::new(),
            clocks_found: true,
            has_run: false,
            power: None,
            returned: None,
            powered: 0,
            awaited: None,
            shared,
            speeds: Vec::new(),
            for_cores: Default::default(),
            core_rights: [None; CORES],
            counted: [None; CORES],
            clocks_changed: true,
            hidden: [Lines::NONE; CORES],
            core: 0,
            alone_until: u64::MAX,
            crossbar: None,
            outside: false,
            held: false,
            clock_stopped: false,
            last_reset: None,
            running_since: Some(0),
            core_reset: false,
            core_powered: false,
            put_off: None,
            looked: None,
            polled: None,
            start_from: None,
            fault: None,
        }
    }

    /// Peripherals whose clock comes from the board, such as from a crystal on
    /// the chip's pins, and which share nothing.
    ///
    /// `find` gives the clock. It is called as the chip starts, before anything
    /// on the chip has seen a cycle, so the board may be completed after the
    /// chip is on it. Until then the chip has no clock to ask for. The chip
    /// does not start while `find` faults: each run stops with the fault,
    /// unless `find` had the chip [wait](StartCx::wait_for_clock).
    pub fn clocked_by_board(
        io: Io,
        find: impl Fn(&mut StartCx) -> Result<BoardClock, ComponentFault> + Send + 'static,
    ) -> Chip {
        // Edge 0 is at the same time whatever the frequency, and nothing
        // counts another edge before the frequency is found.
        let unknown = 1_u64;
        let find: FindClock = Box::new(find);
        Chip {
            find_clocks: vec![(DomainId::CHIP, find)],
            clocks_found: false,
            ..Chip::new(io, unknown)
        }
    }

    /// Whether the chip has started: it has its supply and its clocks.
    pub fn started(&self) -> bool {
        self.clocks_found && !self.is_off()
    }

    /// Whether the chip's supply is off, so that it does nothing.
    pub fn is_off(&self) -> bool {
        self.power.as_ref().is_some_and(PowerSwitch::is_off)
    }

    /// Find the clocks that come from the board, unless the chip has started.
    /// If one is not there, the machine stops with the reason.
    fn start(&mut self, cx: &mut DeviceCx) {
        if self.clocks_found {
            return;
        }
        let time = cx.time;
        let mut start = StartCx {
            io: &mut self.io,
            nets: cx.nets,
            time,
            findings: Vec::new(),
            look_again: Vec::new(),
            awaited: None,
        };
        let find = |(domain, find): &(DomainId, FindClock)| Ok((*domain, find(&mut start)?));
        let found: Result<Vec<_>, ComponentFault> = self.find_clocks.iter().map(find).collect();
        let StartCx { findings, look_again, awaited, .. } = start;
        match found {
            Ok(found) => {
                for finding in findings {
                    cx.report(finding);
                }
                // A chip that waited has its edge 0 where its clock comes. One
                // that has run goes on counting.
                let waited = self.awaited.take().is_some();
                if waited && !self.has_run {
                    self.domains.start_at(time);
                }
                let from_edge =
                    if self.has_run { self.domains.chip().edge_at_or_after(time) } else { 0 };
                for (domain, clock) in found {
                    if domain == DomainId::CHIP {
                        let BoardClock { hz, phase } = clock;
                        self.rate = hz.into();
                        let rate = self.rate;
                        let change = ClockChange { from_edge, rate, phase, at: None };
                        self.domains.chip_change(time, change);
                    } else if self.has_run {
                        self.domains.oscillator_restart(domain, clock, time);
                    } else {
                        self.domains.oscillator_set(domain, clock);
                    }
                }
                self.clocks_found = true;
                self.clocks_changed = true;
                self.fault = None;
            }
            Err(fault) => {
                look_again.into_iter().for_each(|net| cx.wave_watch(net));
                self.fault = Some(fault);
                self.clock_await(awaited, cx);
            }
        }
    }

    /// Wait for the clock on the pin of `awaited`, if the chip cannot start for
    /// want of it, and report it once if it does not come.
    fn clock_await(&mut self, awaited: Option<(NetId, Option<&'static str>)>, cx: &mut DeviceCx) {
        let since = |waits: Awaited| (waits.since, waits.over);
        let (since, over) = self.awaited.map_or((cx.time, false), since);
        self.awaited = awaited.map(|(net, by)| Awaited { net, by, since, over });
        let Some(awaited) = &mut self.awaited else { return };
        match awaited.deadline() {
            Some(deadline) if deadline <= cx.time => {
                awaited.over = true;
                if let Some(by) = awaited.by {
                    cx.report(Finding::no_clock(awaited.net, cx.time, by));
                }
            }
            Some(deadline) => cx.wake_at(deadline),
            None => {}
        }
    }

    /// Whether the chip stands still because its supply is off or it waits for
    /// its clock, and if so, when to poll it at the latest.
    fn stands_still(&self) -> Option<Option<Time>> {
        if let Some(power) = self.power.as_ref().filter(|power| power.is_off()) {
            return Some(power.deadline(self.looked));
        }
        let waits = self.awaited.as_ref().filter(|awaited| awaited.by.is_some() || !awaited.over);
        waits.map(Awaited::deadline)
    }

    /// Let time pass to `time` while the chip stands still. The edge that the
    /// chip has reached, if it has run before.
    fn stand_until(&mut self, time: Time) -> Option<u64> {
        if self.has_run {
            return Some(self.domains.chip().edge_at_or_after(time));
        }
        self.domains.start_at(time);
        None
    }

    /// The fault that keeps the chip from starting, if one does. Only once
    /// the chip has been polled.
    fn check_started(&self) -> Result<(), ComponentFault> {
        if self.is_off() {
            let what = "a chip whose supply is off, which does nothing";
            return Err(ComponentFault::Undefined { what });
        }
        if self.started() {
            return Ok(());
        }
        Err(self.fault.clone().expect("a chip that does not start has a fault"))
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

    /// The chip's clock.
    ///
    /// # Panics
    ///
    /// If the chip has not started, and takes its clock from the board. See
    /// [`Chip::clocked_by_board`].
    #[track_caller]
    pub fn clock(&self) -> &Clock {
        assert!(
            self.clocks_found
                || self.has_run
                || self.find_clocks.iter().all(|&(domain, _)| domain != DomainId::CHIP),
            "the chip finds its clock on the board as it starts, and has not started yet"
        );
        self.domains.chip()
    }

    /// The clock domains: the chip's clock, those gated from it, and the
    /// oscillators.
    ///
    /// # Panics
    ///
    /// If the chip has not started, and takes any of its clocks from the
    /// board.
    #[track_caller]
    pub fn domains(&self) -> &Domains {
        assert!(
            self.clocks_found || self.has_run,
            "the chip finds a clock on the board as it starts, and has not started yet"
        );
        &self.domains
    }

    /// Add a clock domain under `parent`, its gate open or closed at
    /// power-on and after a reset. A peripheral asks for it to open or
    /// close with [`BusCx::gate`].
    pub fn domain_add(&mut self, parent: DomainId, open: bool) -> DomainId {
        assert_eq!(self.domains.chip().changes(), 0, "domains are added before the clock runs");
        self.domains.add(parent, open)
    }

    /// Add an oscillator of `hz` as a clock domain, such as a crystal that a
    /// peripheral times its bits from. Its edge 0 is on the chip's, and it
    /// runs from then on if `running`, as at power-on and after a reset.
    /// Otherwise it waits for a peripheral to start it, with
    /// [`BusCx::oscillator_start`], and a peripheral may stop it again.
    ///
    /// A peripheral in it counts its edges, and is polled at those it waits
    /// for, between the chip's edges: what it drives then changes at that
    /// time. The chip sees its interrupt requests at its own next edge. An
    /// access to its registers comes at an edge of the chip, which it sees
    /// at its own last edge: a synchroniser's delay is the model's to add.
    pub fn oscillator_add(&mut self, hz: u64, running: bool) -> DomainId {
        assert_eq!(self.domains.chip().changes(), 0, "domains are added before the clock runs");
        self.domains.oscillator_add(hz, running)
    }

    /// Add an oscillator domain that follows the chip's clock from the chip's
    /// start, as at power-on and after a reset, such as a peripheral's clock
    /// that is the core's until the firmware selects another. A peripheral
    /// switches it with [`BusCx::oscillator_switch`], and may stop it. It is
    /// otherwise as [`Chip::oscillator_add`] has it.
    pub fn oscillator_add_following(&mut self) -> DomainId {
        assert_eq!(self.domains.chip().changes(), 0, "domains are added before the clock runs");
        self.domains.add_following()
    }

    /// Add an oscillator that runs from the chip's start, as
    /// [`Chip::oscillator_add`] does, at a frequency that comes from the board,
    /// such as from a crystal on the oscillator's own pins, or as a clock on
    /// one of them.
    ///
    /// `find` gives the clock. As in [`Chip::clocked_by_board`], it is called
    /// as the chip starts, and the chip does not start while it faults. The
    /// chip's own clock is known before that.
    pub fn oscillator_add_board(
        &mut self,
        find: impl Fn(&mut StartCx) -> Result<BoardClock, ComponentFault> + Send + 'static,
    ) -> DomainId {
        // Edge 0 is on the chip's whatever the frequency.
        let unknown = 1;
        let domain = self.oscillator_add(unknown, true);
        self.find_clocks.push((domain, Box::new(find)));
        self.clocks_found = false;
        domain
    }

    /// Put a peripheral in a clock domain: it counts that domain's cycles,
    /// and is frozen while the domain is stopped. A peripheral that changes
    /// the chip's clock, halts the core or has to see the nets while the
    /// clocks are stopped stays on the chip's clock.
    pub fn place(&mut self, peripheral: PeripheralId, domain: DomainId) {
        assert!(domain.index() < self.domains.len(), "the chip has the domain");
        self.io.place(peripheral, domain);
    }

    /// Have the core numbered `core` count the edges of `domain` besides its
    /// own clock, such as for a timer in the core with a reference clock of its
    /// own. Only a core that takes [`Core::count_set`] can.
    pub fn core_count(&mut self, core: usize, domain: DomainId) {
        assert!(domain.index() < self.domains.len(), "the chip has the domain");
        self.counted[core] = Some(domain);
    }

    /// What the core numbered `core` counts besides its own clock.
    fn count_of(&self, core: usize) -> Option<DomainCount> {
        let domain = self.domains.clock(self.counted[core]?);
        Some(DomainCount::new(self.domains.chip().clone(), domain.clone()))
    }

    /// Start the clock at `time`, before anything has counted it.
    fn start_at(&mut self, time: Time) {
        self.clocks_changed = true;
        self.domains.start_at(time);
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
        self.io.wake_through(cx.waker());
        let polled = self.polled.take();
        let Performed { result, mut halts, mut events, deferred, mut asked } =
            self.perform_once(cx, mem, cycle, polled, act);

        // What the peripherals asked for is in cycles, so it still holds,
        // and becomes times below.
        let mut changes = 0;
        while let Some(clocks) = asked.as_deref_mut().filter(|asked| asked.changes_clocks()) {
            changes += 1;
            assert!(changes <= 100, "peripherals keep changing the clocks at cycle {cycle}");
            if let Some(change) = clocks.frequency.take() {
                self.clock_change(change, cycle, polled);
            }
            self.gates_set(&std::mem::take(&mut clocks.gates), cycle);
            self.oscillate(&std::mem::take(&mut clocks.oscillators));

            // The peripherals were polled with the clocks as they were.
            // Poll those that wait for a clock to change, so that one that
            // counts another clock sees at which cycles that clock's edges
            // now fall. Those in a domain that starts are polled at its
            // first edge.
            let nothing = |_: &mut Io, _: &mut BusCx| ((), Also::Nothing);
            let again = self.perform_once(cx, mem, cycle, polled, nothing);
            for (halt, more) in halts.iter_mut().zip(again.halts) {
                *halt += more;
            }
            for (event, more) in events.iter_mut().zip(again.events) {
                *event |= more;
            }
            if let Some(again) = again.asked {
                clocks.frequency = again.frequency;
                clocks.gates = again.gates;
                clocks.oscillators = again.oscillators;
                for (answer, later) in clocks.answers.iter_mut().zip(again.answers) {
                    *answer = answer.take().or(later);
                }
                clocks.reset = clocks.reset.or(again.reset);
                clocks.core_resets.extend(again.core_resets);
                clocks.core_settings.extend(again.core_settings);
                clocks.core_signals.extend(again.core_signals);
            }
        }

        self.for_cores[self.core].deferred |= deferred;
        for ((core, halt), event) in self.for_cores.iter_mut().zip(halts).zip(events) {
            core.halt += halt;
            core.event |= event;
        }
        let mut reset = None;
        if let Some(asked) = asked {
            for (core, answer) in self.for_cores.iter_mut().zip(asked.answers) {
                if let Some(answer) = answer {
                    assert!(core.deferred, "a peripheral answered, and no access waits for it");
                    core.deferred = false;
                    core.answer = Some((cycle, answer));
                }
            }
            for (core, reset) in asked.core_resets {
                self.for_cores[core].reset = Some((cycle, reset));
            }
            for (core, setting) in asked.core_settings {
                match setting {
                    CoreSetting::Rights(rights) => self.core_rights[core] = rights,
                    CoreSetting::Hidden(lines) => self.hidden[core] = lines,
                }
                // Have an idle core look at its lines again.
                self.io.memory_changed[core] = true;
            }
            for (core, signal) in asked.core_signals {
                self.for_cores[core].signals.push(signal);
            }
            reset = asked.reset;
        }

        if let Some(time) = self.wake_time(None) {
            cx.wake_at(time);
        }

        if let Some(request) = reset {
            self.hold_or_release(cx, mem, cycle, request);
        }

        // Nothing runs while the chip is held in reset, as by a supervisor
        // until its supply is up, nor in a sleep mode that stops the clock.
        let hz = if self.held || self.clock_stopped { 0 } else { self.clock().nominal_hz() };
        for speed in &mut self.speeds {
            speed.clock_set(Frequency::from_hz(hz), cx);
        }
        result
    }

    /// Do something to the peripherals at `cycle`, and poll those it
    /// concerns once, with the clocks as they are.
    ///
    /// Returns what that came to, with the changes to the clocks still to be
    /// made. `polled` is the time of a poll, which can be between
    /// the chip's edges. A fault is kept for the machine to stop with.
    fn perform_once<R>(
        &mut self,
        cx: &mut DeviceCx,
        mem: &mut dyn Memory,
        cycle: u64,
        polled: Option<Time>,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> Performed<R> {
        let mut bus = BusCx::new(cycle, cx.nets, self.domains.chip(), cx.effects);
        bus.states_set(cx.states, cx.component);
        bus.core_set(self.core);
        bus.chip_set(
            &self.domains,
            &mut *self.shared.value,
            self.last_reset,
            self.running_since,
            self.powered,
            self.outside,
        );
        bus.crossbar_set(self.crossbar.as_deref_mut());
        if let Some(time) = polled {
            bus.set_polled(time);
            if time < self.domains.chip().time_of_edge(cycle) {
                bus.moment_set(time);
            }
        }

        let mut performed = self.io.perform(&mut bus, mem, act);
        if !self.io.asks.is_empty() {
            cx.watch.append(&mut self.io.asks);
        }
        if let Some(asked) = &mut performed.asked
            && let Some(fault) = asked.fault.take()
        {
            self.fault.get_or_insert(fault);
        }
        performed
    }

    /// Hold the chip in reset or let it out at `cycle`, as a peripheral
    /// asked, unless it is so already.
    fn hold_or_release(
        &mut self,
        cx: &mut DeviceCx,
        mem: &mut dyn Memory,
        cycle: u64,
        request: ResetRequest,
    ) {
        match request {
            ResetRequest::Hold(cause) if !self.held || self.leaves_standby(cause) => {
                self.held = true;
                if let Err(fault) = self.reset(cx, mem, cycle, cause) {
                    self.fault.get_or_insert(fault);
                }
            }
            ResetRequest::HoldAgain(cause) => {
                self.held = true;
                if let Err(fault) = self.reset(cx, mem, cycle, cause) {
                    self.fault.get_or_insert(fault);
                }
            }
            ResetRequest::Release if self.held => self.release(cx, mem, cycle, None),
            ResetRequest::ReleaseFrom(address) if self.held => {
                self.release(cx, mem, cycle, Some(address));
            }
            _ => {}
        }
    }

    /// Whether a reset after `cause` ends a [`Reset::Standby`] or
    /// [`Reset::Shutdown`] that holds the chip.
    fn leaves_standby(&self, cause: Reset) -> bool {
        let off = |cause| matches!(cause, Reset::Standby | Reset::Shutdown);
        !off(cause) && self.last_reset.is_some_and(|(last, _)| off(last))
    }

    /// The next time at which a peripheral has something to do, an
    /// interrupt request changes, or the core's event at the chip's edge
    /// `core` comes.
    pub(super) fn wake_time(&self, core: Option<u64>) -> Option<Time> {
        let cycle = match (self.io.wake(), core) {
            (Some(io), Some(core)) => Some(io.min(core)),
            (io, core) => io.or(core),
        };
        let edge = cycle.map(|cycle| self.clock().time_of_edge(cycle));
        match self.io.oscillator_wake() {
            Some(time) => Some(edge.map_or(time, |edge| edge.min(time))),
            None => edge,
        }
    }

    /// Change the chip's clock as `change` says, at `cycle`, or at the time
    /// `polled` of a poll before that edge, which the change may bring forward.
    fn clock_change(&mut self, change: ClockChange, cycle: u64, polled: Option<Time>) {
        self.clocks_changed = true;
        let (edge, from) = (self.clock().time_of_edge(cycle), change.from_edge);
        let had = self.clock().time_of_edge(from);
        self.domains.chip_change(polled.map_or(edge, |time| time.min(edge)), change);
        if self.clock().time_of_edge(from) > had {
            let (edge, time) = self.put_off.unwrap_or((from, had));
            self.put_off = Some((edge.max(from), time.min(had)));
        }
    }

    /// Open and close `gates` in order, from the edge after `cycle`.
    fn gates_set(&mut self, gates: &[(DomainId, bool)], cycle: u64) {
        self.clocks_changed |= !gates.is_empty();
        for &(domain, open) in gates {
            let changed = self.domains.set(domain, open, cycle);
            self.io.domains_changed(&changed, cycle);
        }
    }

    /// Start and stop oscillators as `oscillators` says, in order.
    fn oscillate(&mut self, oscillators: &[(DomainId, Oscillate)]) {
        self.clocks_changed |= !oscillators.is_empty();
        for &(domain, oscillate) in oscillators {
            if !self.domains.oscillate(domain, oscillate) {
                continue;
            }
            match oscillate {
                Oscillate::Start { first, .. } | Oscillate::Phased { first, .. } => {
                    self.io.oscillator_started(domain, first);
                }
                Oscillate::Follow(_) => {
                    self.io.oscillator_follows(domain, self.domains.start(domain));
                }
                Oscillate::Stop(_) => {
                    let last = self.domains.clock(domain).stopped();
                    self.io.oscillator_stopped(domain, last.expect("the oscillator stopped"));
                }
            }
        }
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
        self.domains.note_running(cycle);
        self.start_from = start_from;
        mem.remapped_take();
        self.perform(cx, mem, cycle, |_, _| ((), Also::Nothing));
        // The core has its reset vector from when the reset began. It reads it
        // again if the chip now boots from another memory.
        self.core_reset |= mem.remapped_take();
    }

    /// The number of the core that executes, from 0.
    pub fn core_number(&self) -> usize {
        self.core
    }

    /// The cycle until which the core that executes has the memory to itself,
    /// on a chip with a second core: until then, the other core does nothing.
    /// An instruction that reaches memory later than that, in one of several
    /// accesses, lets the other core go first with a [`Step::Paused`].
    ///
    /// On a chip with one core this is the last cycle there is.
    pub fn alone_until(&self) -> u64 {
        self.alone_until
    }

    /// Where the chip's bus masters wait for each other, for a core to note
    /// what it does there: none if they do not. See [`crossbar`].
    pub fn crossbar(&self) -> Option<&Crossbar> {
        self.crossbar.as_deref()
    }

    /// The rights of an access that the core that executes makes, which has
    /// `own` as it says: those, unless a peripheral replaces them with
    /// [`BusCx::core_rights_set`].
    pub fn rights(&self, own: impl FnOnce() -> Rights) -> Rights {
        self.core_rights[self.core].unwrap_or_else(own)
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
        if self.io.stalls(id) {
            return None;
        }
        let own = self.domains.cycle_at(self.io.domain(id), cycle);
        self.io.peripherals.get(id).peek(addr, size, &PeekCx::new(own, &*self.shared.value))
    }

    /// Whether a peripheral holds the chip in reset.
    pub fn held_in_reset(&self) -> bool {
        self.held
    }

    /// The chip's last reset, its cause and its cycle. See
    /// [`BusCx::last_reset`].
    pub fn last_reset(&self) -> Option<(Reset, u64)> {
        self.last_reset
    }

    /// The cycle from which the chip runs, or `None` while it is held in
    /// reset. See [`BusCx::running_since`].
    pub fn running_since(&self) -> Option<u64> {
        self.running_since
    }

    /// The core numbered `core` starts again alone, and abandons its
    /// instruction. If that waits for a peripheral, the answer goes to nobody.
    fn instruction_abandon(&mut self, core: usize) {
        if std::mem::take(&mut self.for_cores[core]).deferred {
            self.io.answer_drop(core);
        }
        self.clock_stopped = false;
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
        // The peripherals forget the accesses that they have to answer too.
        self.for_cores = Default::default();
        self.core_reset = true;
        if let Some(crossbar) = &mut self.crossbar {
            crossbar.reset();
        }
        self.clock_stopped = false;
        self.start_from = None;
        self.clocks_changed = true;
        self.last_reset = Some((cause, cycle));
        self.running_since = (!self.held).then_some(cycle);
        let rate = self.rate;
        // A change that a peripheral asked for from the next edge does not
        // come.
        if self.clock().rate() != rate || self.clock().changes_after(cycle) {
            let now = self.clock().time_of_edge(cycle);
            self.domains
                .chip_change(now, ClockChange { from_edge: cycle, rate, phase: None, at: None });
        }
        let changed = self.domains.reset(cycle);
        self.io.domains_changed(&changed, cycle);
        let oscillators = self.domains.oscillators_to_reset(cycle);
        self.oscillate(&oscillators);
        self.domains.reset_note(cause, cycle, self.held);
        self.shared.reset();
        self.perform(cx, mem, cycle, |io, bus| io.reset(cause, bus))
    }

    /// Follow the chip's supply. Returns whether the chip has it.
    fn supply_follow(&mut self, cx: &mut DeviceCx) -> bool {
        self.looked = Some(cx.time);
        let Some(power) = &mut self.power else { return true };
        match power.follow(cx) {
            Supplying::On => return true,
            Supplying::Lost => {
                if cx.states.air().sending(cx.component).is_some() {
                    let (from, time) = (cx.component, cx.time);
                    cx.effects.push(Effect::Air { from, change: AirChange::End, time });
                }
                // What the chip was about to do does not happen. The core
                // abandons its instruction.
                (self.awaited, self.fault) = (None, None);
                // It may not have started since the supply went off before.
                if let Some(drove) = self.returned.take() {
                    power.set_drove(drove);
                }
                self.for_cores = Default::default();
                self.core_reset = true;
                for speed in &mut self.speeds {
                    speed.clock_set(Frequency::from_hz(0), cx);
                }
            }
            Supplying::Off => {}
            Supplying::Returned(drove) => {
                if !self.has_run {
                    self.domains.start_at(cx.time);
                }
                self.returned = Some(drove);
                self.clocks_found = self.find_clocks.is_empty();
                return true;
            }
        }
        if let Err(fault) = power.backups_check(cx.nets, cx.time) {
            self.fault = Some(fault);
        }
        if let Some(time) = power.deadline(self.looked) {
            cx.wake_at(time);
        }
        false
    }

    /// Start the chip as at power-on, now that its supply is back. `drove` is
    /// what it drove as it lost it.
    fn power_on(&mut self, cx: &mut DeviceCx, mem: &mut dyn Memory, drove: Drives) {
        self.has_run = true;
        let cycle = self.domains.chip().edge_at_or_after(cx.time);
        self.powered = cycle;
        self.put_off = None;
        self.held = false;
        self.core_powered = true;
        mem.power_off();
        let from = cx.effects.len();
        if let Err(fault) = self.reset(cx, mem, cycle, Reset::PowerOn) {
            self.fault.get_or_insert(fault);
        }
        let mut effects = cx.effects.split_off(from);
        let built = self.power.as_ref().expect("the chip's supply returned").built();
        drives_keep(drove, &mut effects, built, self.clock().time_of_edge(cycle));
        cx.effects.append(&mut effects);
    }

    /// Poll the peripherals that are due at `cx.time`: those on the chip's
    /// clock at its edge at or after it, and those in an oscillator at it.
    ///
    /// The first poll starts the chip, and so does the one at which its supply
    /// returns. One that cannot start is not polled.
    fn poll(&mut self, cx: &mut DeviceCx, mem: &mut dyn Memory) {
        if !self.supply_follow(cx) {
            return;
        }
        self.start(cx);
        if !self.started() {
            return;
        }
        if let Some(drove) = self.returned.take() {
            self.power_on(cx, mem, drove);
            return;
        }
        self.has_run = true;
        // The nets are as the last round left them, for the clock as it was.
        for speed in &mut self.speeds {
            speed.check(cx);
        }
        let cycle = self.clock().edge_at_or_after(cx.time);
        self.polled = Some(cx.time);
        self.perform(cx, mem, cycle, |_, _| ((), Also::Nothing));
        if let Some((edge, _)) = self.put_off {
            let comes = self.clock().time_of_edge(edge);
            match comes > cx.time {
                true => cx.wake_at(comes),
                false => self.put_off = None,
            }
        }
    }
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
    /// The instruction lets the other core of the chip go first, up to this
    /// cycle, before its next access to memory. [`Core::resume`] carries on
    /// with it, whatever the answer. See [`Chip::alone_until`].
    Paused(u64),
}

/// What a core that waits asks of the rest of the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// An access to a peripheral. The answer is what a read reads.
    ///
    /// It has all [`Rights`]: see [`Request::AccessAs`].
    Access(IoAccess),
    /// As [`Request::Access`], of a core that tells the chip who makes it.
    AccessAs(IoAccess, Rights),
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
    /// The core tells one peripheral something other than by an access to
    /// its registers, with [`Peripheral::signal`]. The answer is 0.
    ///
    /// [`Peripheral::signal`]: crate::peripheral::Peripheral::signal
    Signal(PeripheralId, Signal),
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

    /// The supply pins of the chip's package, if its description has them.
    /// With none, the rails power the chip as a whole.
    fn supplies(_: &Self::Config) -> Vec<SupplyPin> {
        Vec::new()
    }

    /// Whether nothing on the chip runs from its clock while the core sleeps in
    /// `mode`, as [`Request::Sleep`] numbers it. A supply too low for the
    /// clock is no finding then.
    fn stops_clock(_mode: u32) -> bool {
        false
    }

    /// Build the chip, adding its nets to the simulation, with its pins on
    /// the board's nets that `wiring` names. What it adds belongs to the
    /// chip's component.
    fn build(
        sim: &mut Builder,
        config: Self::Config,
        wiring: Wiring,
    ) -> Result<Machine<Self>, BuildError>;

    /// Cycles since power-on. Reset must keep counting: the simulation
    /// around the chip cannot go back in time.
    fn now(&self) -> u64;

    /// Reset the core, with `mem` as it is. Each core says what it keeps.
    fn reset(&mut self, mem: &mut Self::Memory);

    /// Reset the core as [`Core::reset`] does, with its vector table at
    /// `table`: a peripheral asked for it with [`BusCx::core_release_with`].
    /// Only a core whose chips have such a peripheral takes it. A fault if no
    /// memory answers there.
    fn reset_with(&mut self, table: u32, _: &mut Self::Memory) -> Result<(), ComponentFault> {
        panic!("the core cannot start with a vector table at {table:#x}");
    }

    /// Put the core as it is built, with `mem` as it is, but for the cycles
    /// that it has counted: its supply was off. As [`Core::reset`], for a core
    /// that keeps nothing through that.
    fn power_on(&mut self, mem: &mut Self::Memory) {
        self.reset(mem);
    }

    /// Start from `address`, not the reset vector, as the chip comes out of
    /// reset: a peripheral asked for it with
    /// [`BusCx::reset_release_from`]. Only a core whose chips have such a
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
        lines: &Lines,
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

    /// A peripheral sent the core an event, with [`BusCx::event_send`]. Only a
    /// core that waits for events takes it.
    fn event_receive(&mut self) {
        panic!("a peripheral sent an event to a core that takes none");
    }

    /// A peripheral told the core something, with [`BusCx::core_signal`]. Only
    /// a core that takes signals takes it.
    fn signal(&mut self, signal: Signal) {
        panic!("a peripheral gave signal {} to a core that takes none", signal.number);
    }

    /// The edges that the core counts besides its own clock are `count`: as it
    /// starts, and whenever a clock of the chip has changed since. The edges up
    /// to the cycle that the core has reached stay as they were. Only a core
    /// that counts such a clock takes it: see [`Chip::core_count`].
    fn count_set(&mut self, _count: DomainCount) {
        panic!("a chip has a core count a clock that it cannot");
    }

    /// Whether the core has sent an event to the chip's other core since this
    /// was last asked, as an Arm core does with SEV. The other gets it as
    /// [`Core::event_receive`].
    fn event_sent_take(&mut self) -> bool {
        false
    }

    /// The address of the next instruction of a core that wakes, once it has
    /// taken what woke it, for [`BusCx::wakes_at`]. `None` if the core does not
    /// tell.
    fn wakes_at(&self) -> Option<u32> {
        None
    }

    /// Whether an idle core has something to do with these interrupt
    /// requests.
    fn has_work(&mut self, lines: &Lines) -> bool;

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

    /// Whether the byte at `addr` is in a blank page, of a memory that keeps
    /// count of them. See [`Layout::pages`](layout::Layout::pages).
    fn is_blank(&self, _addr: u32) -> bool {
        false
    }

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

    /// The cores whose reservation with a global exclusive monitor the writes
    /// of bus masters have ended since this was last asked. The chip sends each
    /// of them an event.
    fn reservations_lost_take(&mut self) -> [bool; 2] {
        [false; 2]
    }

    /// Whether the memory refuses an access of a bus master's that has these
    /// rights: see [`MemoryRequest::Partition`]. It goes to the peripherals
    /// then.
    fn master_refused(&self, _: IoAccess, _: Rights) -> bool {
        false
    }

    /// The chip's supply was off: volatile memory holds what it did as the chip
    /// was built. Flash, EEPROM and the like keep what they hold.
    fn power_off(&mut self);

    /// Do what a peripheral that programs this memory asks: see
    /// [`BusCx::memory`].
    ///
    /// A memory that no peripheral can program faults.
    fn request(&mut self, _: MemoryRequest) -> Result<(), ComponentFault> {
        Err(ComponentFault::Unmodelled { what: "a peripheral's programming of this memory" })
    }

    /// Whether a [`MemoryRequest::Show`] has had an address range show another
    /// memory since this was last asked.
    fn remapped_take(&mut self) -> bool {
        false
    }

    /// An access to an address that neither memory nor a peripheral has,
    /// by the core or by a bus master.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, ComponentFault> {
        Err(ComponentFault::BadDataAddress { addr: access.addr() })
    }
}

/// What a memory that does not say what a bus master's access does faults
/// with.
const MASTER: &str = "a bus master's access to memory";

/// Why a chip cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BuildError {
    /// The board puts a pad the chip does not have on one of its nets.
    NoSuchPad(NoSuchPad),
    /// The chip would not run as it is configured, such as with fuses that
    /// select a clock the board does not give.
    Config { chip: String, why: String },
    /// The chip was given no rails to power it. `reference` names it on
    /// the board, such as "U1".
    NoRails { reference: String },
    /// The chip's supply pins are not wired so that it has power.
    Power { reference: String, why: String },
    /// The chip's memory does not take the firmware it was to be built
    /// with.
    Load(LoadError),
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            BuildError::NoSuchPad(error) => error.fmt(f),
            BuildError::Config { chip, why } => write!(f, "cannot build the {chip}: {why}"),
            BuildError::NoRails { reference } => {
                write!(f, "cannot build {reference}: it has no rails")
            }
            BuildError::Power { reference, why } => write!(f, "cannot build {reference}: {why}"),
            BuildError::Load(error) => write!(f, "cannot load the firmware: {error}"),
        }
    }
}

impl std::error::Error for BuildError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            BuildError::NoSuchPad(error) => Some(error),
            BuildError::Load(error) => Some(error),
            _ => None,
        }
    }
}

impl From<LoadError> for BuildError {
    fn from(error: LoadError) -> Self {
        BuildError::Load(error)
    }
}

impl From<NoSuchPad> for BuildError {
    fn from(error: NoSuchPad) -> Self {
        BuildError::NoSuchPad(error)
    }
}

/// A pad that a chip does not have, asked for by name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NoSuchPad {
    /// The part's name, such as `"ATmega328P-PU"`.
    pub chip: String,
    /// The name asked for.
    pub pad: String,
    /// The pads the chip has.
    pub pads: Vec<String>,
}

impl fmt::Display for NoSuchPad {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let NoSuchPad { chip, pad, pads } = self;
        write!(f, "the {chip} has no pad {pad}. Its pads are {}", pads.join(", "))
    }
}

impl std::error::Error for NoSuchPad {}

#[cfg(test)]
mod tests;
