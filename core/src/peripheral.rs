//! What a chip is made of besides its CPU core: peripherals with registers
//! on the bus, counting the cycles of their clock.
//!
//! A peripheral is written in one of two ways. Most are a set of registers
//! plus an `async` function for what happens over time: see [`task`]. One
//! whose behaviour is simple arithmetic on the cycle count, such as a
//! counter, implements [`Peripheral`] directly.
//!
//! Nothing here knows about any particular chip.

use std::any::Any;
use std::task::Waker;

use crate::chip::crossbar::Crossbar;
use crate::chip::domain::Oscillate;
use crate::chip::{DomainId, Domains, IoAccess, OscillatorSource};
use crate::fault::PeripheralFault;
use crate::finding::{ComponentId, Finding};
use crate::lines::Lines;
use crate::map::HashMap;
use crate::sim::air::{Air, AirChange};
use crate::sim::net::{Drive, DriverId, InputId, NetId, Nets};
use crate::sim::{Clock, ClockChange, Effect, Measured, Rate, States, Time};
use crate::units::Voltage;

mod rights;
pub mod task;

pub use rights::{Allowed, Block, Partition, Rights};

/// What a register write asks of the reset of the peripheral with the register
/// at an address.
#[derive(Clone, Copy, Debug)]
pub(crate) enum PeripheralReset {
    /// See [`BusCx::peripheral_reset`].
    Hold(u32),
    /// See [`BusCx::peripheral_reset`].
    Release(u32),
    /// See [`BusCx::peripheral_settle`].
    Settle { addr: u32, cycle: u64, by: &'static str },
}

/// What a peripheral gets to work with, on a register access or when it is
/// polled: a read-only view of the world, and a place for what it wants.
///
/// A peripheral counts the cycles of its clock domain, which is the chip's
/// clock unless the chip put it in another: see [`crate::chip::domain`].
/// `cycle` and `clock` are its domain's. While the domain is stopped,
/// `cycle` is its last edge, which may be long before [`BusCx::time`]. Only a
/// poll of a peripheral that [`Peripheral::runs_between_edges`] sees the edge
/// after that one, whose time nobody knows yet.
pub struct BusCx<'a> {
    /// The cycle being processed of the peripheral's clock: its last edge
    /// at or before the chip's edge being processed, or for an oscillator
    /// at or before the time being processed.
    pub cycle: u64,
    pub nets: &'a Nets,
    /// The clock of the peripheral's domain.
    pub clock: &'a Clock,
    pub effects: &'a mut Vec<Effect>,
    /// The chip's own clock.
    chip_clock: &'a Clock,
    /// The chip's edge being processed: at or after `at`.
    chip_cycle: u64,
    /// The time being processed, if it falls between the chip's edges, as
    /// when the chip is polled at an edge of an oscillator.
    at: Option<Time>,
    /// When the chip was polled, for a poll, which may be before its edge.
    polled: Option<Time>,
    /// The domain entered is an oscillator: the time is `at`, not the
    /// chip's edge.
    own_time: bool,
    /// The domain entered is stopped, and `cycle` is the edge it starts again
    /// with. See [`BusCx::enter_stopped`].
    stopped: bool,
    /// The chip's clock domains, if it has others than its own.
    domains: Option<&'a Domains>,
    /// The domain of the peripheral being polled or accessed.
    domain: DomainId,
    /// What peripherals rarely ask for, once one has.
    asked: Option<Box<Asked>>,
    /// What the chip's peripherals share. See [`BusCx::shared`].
    shared: Option<&'a mut (dyn Any + Send)>,
    /// A register access borrowed what is shared to change it.
    shared_changed: bool,
    /// See [`BusCx::woken`].
    woken: Option<bool>,
    /// See [`BusCx::wake`].
    wake: bool,
    waits: Vec<WaitRequest>,
    halt: u64,
    /// Whether a peripheral sent the core an event.
    event: bool,
    /// The core whose access is under way.
    core: usize,
    wakes_at: Option<u32>,
    deferred: bool,
    /// Who makes the access under way.
    accessor: Accessor,
    /// See [`BusCx::rights`].
    rights: Rights,
    /// See [`BusCx::last_reset`].
    last_reset: Option<(Reset, u64)>,
    /// See [`BusCx::running_since`].
    running_since: Option<u64>,
    /// The chip's edge at which it got its supply.
    powered: u64,
    /// The answers to the bus accesses of the peripheral being polled,
    /// by the number of the wait that asked. See [`BusCx::bus_answer`].
    bus_answers: Vec<(u64, Result<u32, BusError>)>,
    /// See [`BusCx::interrupt_sources`].
    sources: Option<Box<[u32; Lines::COUNT as usize]>>,
    /// See [`BusCx::measure`].
    states: Option<States<'a>>,
    /// See [`BusCx::component`].
    component: Option<ComponentId>,
    /// See [`BusCx::crossbar`].
    crossbar: Option<&'a mut Crossbar>,
}

/// What peripherals rarely ask of the chip.
///
/// A [`BusCx`] is made for each access to a register. With all of this in it,
/// setting it up, looking through it and dropping it was an eighth of what an
/// access costs.
#[derive(Default)]
struct Asked {
    /// The gates to open or close.
    gates: Vec<(DomainId, bool)>,
    /// What to do with oscillators, in order.
    oscillators: Vec<(DomainId, Oscillate)>,
    frequency: Option<ClockChange>,
    /// The cores to hold in reset or let out, by number, with whether to hold.
    core_resets: Vec<(usize, CoreReset)>,
    /// What to change about cores, by number, in order.
    core_settings: Vec<(usize, CoreSetting)>,
    /// What to tell cores, by number, in order.
    core_signals: Vec<(usize, Signal)>,
    answer: Option<Result<u32, PeripheralFault>>,
    reset: Option<ResetRequest>,
    /// See [`BusCx::peripheral_reset`].
    peripheral_resets: Vec<PeripheralReset>,
    /// See [`BusCx::peripheral_signal`].
    signals: Vec<(u32, Signal)>,
    /// See [`BusCx::fault`].
    fault: Option<PeripheralFault>,
}

/// What happens to the reset of one core alone. That of a chip with one core
/// only restarts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CoreReset {
    /// Reset it, to start again at once.
    Restart,
    Hold,
    Release,
    /// Let it out, to start as the vector table at this address says.
    ReleaseWith(u32),
}

/// What the chip around one of its cores makes of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CoreSetting {
    /// See [`BusCx::core_rights_set`].
    Rights(Option<Rights>),
    /// See [`BusCx::core_lines_hide`].
    Hidden(Lines),
}

/// Who makes an access.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Accessor {
    Core,
    /// A bus master, such as a DMA.
    Master,
    /// Something outside the chip, which cannot wait for an answer.
    Debugger,
}

/// What a peripheral asks of the chip's reset, as a reset pin does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetRequest {
    /// Reset the chip now, after the cause, and hold it in reset.
    Hold(Reset),
    /// Reset the chip now, after the cause, and hold it in reset, also if a
    /// reset holds it already.
    HoldAgain(Reset),
    /// Let the chip out of reset: its core starts from its reset vector.
    Release,
    /// Let the chip out of reset, its core starting from this address, as
    /// a boot pin can select.
    ReleaseFrom(u32),
}

/// What a peripheral that programs a memory, such as a flash controller, asks
/// of that memory. See [`BusCx::memory`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MemoryRequest {
    /// Close the memory at this address: until it opens, the core's reads and
    /// fetches from it go to the peripheral at their address, which may
    /// answer them later.
    Close(u32),
    /// Open the memory at this address again.
    Open(u32),
    /// Have the memory hold `data` from the address `addr`.
    Program { addr: u32, data: Vec<u8> },
    /// Erase `len` bytes of the memory from the address `addr`. What erased
    /// memory reads as is the memory's to say: 0xFF for flash.
    ///
    /// A memory that tells erasing from programming can refuse to program
    /// what is not erased, as a flash memory whose datasheet asks for that
    /// does.
    Erase { addr: u32, len: u32 },
    /// Hide the pages with the `len` bytes of the memory from the address
    /// `addr`, or show them again, of a memory that keeps count of its blank
    /// pages: see [`Layout::pages`].
    ///
    /// A hidden page keeps what it holds, and its reads are as those of a blank
    /// one, until it is shown, erased or programmed. This is for data that the
    /// bus does not give as the memory has it, such as encrypted data without
    /// its key. Of a blank page nothing changes.
    ///
    /// [`Layout::pages`]: crate::chip::layout::Layout::pages
    Hide { addr: u32, len: u32, hidden: bool },
    /// The supply of the memory at this address goes off, and it loses what it
    /// holds. What it holds then is what it held at power-on.
    PowerOff(u32),
    /// The supply of `len` bytes of a memory goes off, from the address `addr`,
    /// for a memory whose sections have supplies of their own. They lose what
    /// they hold, as with [`MemoryRequest::PowerOff`].
    PowerOffPart { addr: u32, len: u32 },
    /// Have the guard of the memory at this address be `guard`, in place of
    /// the one it has. `None` lets every access through. Any peripheral may
    /// ask it, of any memory.
    Guard { addr: u32, guard: Option<Guard> },
    /// Have the memory at this address take accesses block by block, by their
    /// [`Rights`]. `None` lets every access through. Any peripheral may ask it,
    /// of any memory.
    ///
    /// A read or a write that is refused, by the core or a bus master, goes to
    /// the peripheral that has the address, whose answer is what the hardware
    /// does with it. An address that no peripheral has is a bus error. A fetch
    /// of the core's that is refused is a fault.
    ///
    /// The reads and writes of a test are let through, and what the peripheral
    /// that programs the memory asks for by a [`MemoryRequest`]. So are the
    /// accesses that the peripheral that has the address makes as a bus master.
    Partition { addr: u32, partition: Option<Partition> },
    /// Have the core's fetches from the memory at this address fault with
    /// `what`, for a memory that must not run code for now. `None` lets the
    /// core fetch again. Any peripheral may ask it, of any memory. Reads and
    /// writes of data are left alone.
    ForbidCode { addr: u32, what: Option<&'static str> },
    /// Have the core's accesses to the memory at this address do only what
    /// `areas` allow, in place of those asked for before. Any peripheral may
    /// ask it, of any memory.
    Restrict { addr: u32, areas: Vec<Area> },
    /// Have the address range that starts at `at`, and shows a memory besides
    /// that memory's own range, show the memory from `addr` to its end from now
    /// on.
    Show { at: u32, addr: u32 },
    /// Have the memory at this address answer the core as `control` says, the
    /// value of the register that sets its wait states. What the value means is
    /// the memory's to say. Any peripheral may ask it, of any memory that has
    /// wait states.
    WaitStates { addr: u32, control: u32 },
}

impl MemoryRequest {
    /// Get the address of this memory request
    #[inline]
    pub fn address(&self) -> u32 {
        *match self {
            MemoryRequest::Close(addr)
            | MemoryRequest::Open(addr)
            | MemoryRequest::Program { addr, .. }
            | MemoryRequest::Erase { addr, .. }
            | MemoryRequest::Hide { addr, .. }
            | MemoryRequest::Guard { addr, .. }
            | MemoryRequest::Partition { addr, .. }
            | MemoryRequest::ForbidCode { addr, .. }
            | MemoryRequest::Restrict { addr, .. }
            | MemoryRequest::Show { addr, .. }
            | MemoryRequest::WaitStates { addr, .. }
            | MemoryRequest::PowerOffPart { addr, .. }
            | MemoryRequest::PowerOff(addr) => addr,
        }
    }
}

/// Who may reach a memory, by where the code runs that asks, and which of it
/// takes no writes: see [`MemoryRequest::Guard`].
///
/// It covers the data that the core and the bus masters read and write, also
/// while the memory is closed. It leaves alone the core's fetches, the reads
/// and writes of a test, and what the peripheral that programs the memory asks
/// for by a [`MemoryRequest`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Guard {
    /// The first and the last address of an area that only code in it reaches.
    pub private: Option<(u32, u32)>,
    /// Only code in the memory reaches any of it.
    pub own_code: bool,
    /// Areas, by their first and last addresses, that nothing writes to.
    pub read_only: Vec<(u32, u32)>,
    /// What an access that the guard stops faults with.
    pub what: &'static str,
}

/// What the core may do at some addresses: see [`MemoryRequest::Restrict`].
///
/// The addresses are those that the core uses. An address range that shows a
/// memory besides that memory's own range has areas of its own, for a bus that
/// has rules of its own. An access that an area does not allow is a fault. Bus
/// masters, and the reads and writes of a test, are let through.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Area {
    /// The first address.
    pub first: u32,
    /// The last address.
    pub last: u32,
    /// The core may read data.
    pub read: bool,
    /// The core may write data.
    pub write: bool,
    /// The core may fetch instructions.
    pub execute: bool,
    /// What an access that is not allowed faults with.
    pub what: &'static str,
}

/// What a wait of a peripheral asks its chip to arrange. The number tells
/// the waits of one peripheral apart.
pub enum WaitRequest {
    /// Wake the waker when what the wait is for comes.
    Wait(u64, WaitFor, Waker),
    /// The wait is gone before what it was for came.
    Cancel(u64, WaitFor),
    /// Make an access on the chip's bus, as a bus master such as a DMA
    /// does, and wake the waker with the answer: see [`BusCx::bus_answer`].
    ///
    /// The chip makes the access at the cycle of the poll that asks, once
    /// every peripheral due then has been polled. It goes to memory, or
    /// else to the peripheral at the address, which is then polled, as
    /// after an access by the core. An access that is asked for is made,
    /// even if its wait is gone before it is.
    ///
    /// The answer is a value, or a [`BusError`]. An access that faults in
    /// any other way stops the run, and is not answered.
    Access(u64, IoAccess, Rights, Waker),
    /// The wait for an access is gone: its answer is not wanted.
    CancelAccess(u64),
    /// Nothing to wait for: ask something of a memory. See
    /// [`BusCx::memory`].
    Memory(MemoryRequest),
}

/// What a peripheral's wait is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaitFor {
    /// A cycle.
    Cycle(u64),
    /// The next change of a net.
    Net(NetId),
    /// The next change of what a net carries, which an edge of a clock is not.
    Wave(NetId),
    /// The next change of the clock's frequency.
    Clock,
    /// The chip leaving reset.
    Running,
}

/// An access by a bus master to an address that neither memory nor a
/// peripheral has, or that is refused with [`PeripheralFault::Refused`], as
/// hardware answers it: a DMA, for one, sets an error flag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BusError {
    pub addr: u32,
}

impl<'a> BusCx<'a> {
    pub fn new(cycle: u64, nets: &'a Nets, clock: &'a Clock, effects: &'a mut Vec<Effect>) -> Self {
        BusCx {
            cycle,
            nets,
            clock,
            effects,
            chip_clock: clock,
            chip_cycle: cycle,
            at: None,
            polled: None,
            own_time: false,
            stopped: false,
            domains: None,
            domain: DomainId::CHIP,
            asked: None,
            shared: None,
            shared_changed: false,
            woken: None,
            wake: false,
            waits: Vec::new(),
            halt: 0,
            event: false,
            core: 0,
            wakes_at: None,
            deferred: false,
            accessor: Accessor::Core,
            rights: Rights::ALL,
            last_reset: None,
            running_since: Some(0),
            powered: 0,
            bus_answers: Vec::new(),
            sources: None,
            states: None,
            component: None,
            crossbar: None,
        }
    }

    /// What peripherals rarely ask for, to ask for some of it.
    fn asked(&mut self) -> &mut Asked {
        self.asked.get_or_insert_default()
    }

    /// Whether a peripheral has asked for any of what they rarely ask for,
    /// taken since or not.
    pub(crate) fn has_asked(&self) -> bool {
        self.asked.is_some()
    }

    /// Take `part` of what peripherals rarely ask for, which leaves its
    /// default.
    fn asked_take<T: Default>(&mut self, part: impl FnOnce(&mut Asked) -> &mut T) -> T {
        self.asked.as_deref_mut().map_or_else(T::default, |asked| std::mem::take(part(asked)))
    }

    /// The value at `time` of what the chip is given to measure, or `None` if
    /// nobody has set any.
    ///
    /// A test may still change what comes after the time being processed, so
    /// `time` is not to be later.
    pub fn measure<T: Clone + Send + 'static>(
        &self,
        measured: &Measured<T>,
        time: Time,
    ) -> Option<T> {
        measured.at(time, self.states)
    }

    /// For the chip: with the states of its simulation, for
    /// [`BusCx::measure`] and [`BusCx::air`], and its component.
    pub(crate) fn states_set(&mut self, states: States<'a>, component: ComponentId) {
        self.states = Some(states);
        self.component = Some(component);
    }

    /// For the chip: with its crossbar, if it has one.
    pub(crate) fn crossbar_set(&mut self, crossbar: Option<&'a mut Crossbar>) {
        self.crossbar = crossbar;
    }

    /// The chip's edge being processed, or the first after the time being
    /// processed: the cycle that the cores count, and not that of the
    /// peripheral's own clock.
    pub fn chip_cycle(&self) -> u64 {
        self.chip_cycle
    }

    /// Where the chip's bus masters wait for each other, if they do: see
    /// [`crossbar`](crate::chip::crossbar).
    pub fn crossbar(&mut self) -> Option<&mut Crossbar> {
        self.crossbar.as_deref_mut()
    }

    /// The component of the board that the chip is.
    ///
    /// # Panics
    ///
    /// If the peripheral is not in a chip in a simulation.
    pub fn component(&self) -> ComponentId {
        self.component.expect("only a chip in a simulation is a component")
    }

    fn states(&self) -> States<'a> {
        self.states.expect("only a chip in a simulation has air around it")
    }

    /// The air that the radios of the simulation share.
    ///
    /// # Panics
    ///
    /// If the peripheral is not in a chip in a simulation.
    pub fn air(&self) -> &'a Air {
        self.states().air()
    }

    /// Have what the chip's radio sends change at the time being processed.
    pub fn air_change(&mut self, change: AirChange) {
        let (from, time) = (self.component(), self.time());
        self.effects.push(Effect::Air { from, change, time });
    }

    /// Which sources of the other peripherals request the interrupt `line`
    /// at this cycle, each at the bit that [`Peripherals::sources_place`]
    /// gives it.
    ///
    /// Only in an access to a peripheral that reads them, as
    /// [`Peripheral::reads_interrupt_sources`] says, and `None` otherwise.
    pub fn interrupt_sources(&self, line: u32) -> Option<u32> {
        self.sources.as_ref().map(|sources| sources[line as usize])
    }

    /// Set what [`BusCx::interrupt_sources`] gives, for one access.
    pub(crate) fn interrupt_sources_set(
        &mut self,
        sources: Option<Box<[u32; Lines::COUNT as usize]>>,
    ) {
        self.sources = sources;
    }

    /// An access from outside the core, such as a debugger's.
    ///
    /// Nothing waits for its answer, so it cannot be deferred.
    pub fn from_outside(mut self) -> Self {
        self.accessor = Accessor::Debugger;
        self
    }

    /// For the chip: with its clock domains, of which `clock` is the chip's
    /// own, what its peripherals share, its last reset, the cycle from which
    /// it runs, that at which it got its supply and whether the access is from
    /// outside.
    ///
    /// It sets them in place: a chain of `with_` calls moves the context at
    /// each step, which cost the STM32C031's toggle benchmark 1% more
    /// instructions.
    pub(crate) fn chip_set(
        &mut self,
        domains: &'a Domains,
        shared: &'a mut (dyn Any + Send),
        last_reset: Option<(Reset, u64)>,
        running_since: Option<u64>,
        powered: u64,
        outside: bool,
    ) {
        assert!(std::ptr::eq(domains.chip(), self.clock), "the clock is the chip's");
        self.domains = Some(domains);
        self.shared = Some(shared);
        self.last_reset = last_reset;
        self.running_since = running_since;
        self.powered = powered;
        self.accessor = if outside { Accessor::Debugger } else { Accessor::Core };
    }

    /// For the chip: process the time `at`, between the chip's edge before
    /// `cycle` and that edge. A peripheral on the chip's clock sees it as
    /// that edge, and one in an oscillator as its own last edge.
    pub(crate) fn moment_set(&mut self, at: Time) {
        assert_eq!(self.domain, DomainId::CHIP, "the moment is set before a domain is entered");
        self.at = Some(at);
    }

    /// For the chip: it is polled at `time`, after its edge before `cycle` and
    /// at that edge or before it.
    pub(crate) fn set_polled(&mut self, time: Time) {
        self.polled = Some(time);
    }

    /// Whether the edge of its clock that the peripheral sees, `cycle`, is yet
    /// to come, as when a net it waits for changes between two edges, or while
    /// its clock is stopped. A peripheral in an oscillator sees its last edge,
    /// which has come.
    pub(crate) fn early(&self) -> bool {
        let edge = || self.chip_clock.time_of_edge(self.chip_cycle);
        self.stopped || !self.own_time && self.polled.is_some_and(|time| time < edge())
    }

    /// The time being processed, also for a peripheral on the chip's clock
    /// polled between its edges: the chip's edge, or a time before it at which
    /// a net changes or an oscillator has an edge. Without a clock, this is
    /// what [`BusCx::time`] is with one.
    pub fn moment(&self) -> Time {
        self.at.unwrap_or_else(|| self.chip_clock.time_of_edge(self.chip_cycle))
    }

    /// For the chip: see everything from the domain `id`, for a peripheral
    /// in it.
    pub(crate) fn enter(&mut self, id: DomainId) {
        // Most peripherals are on the chip's clock, which `cycle` and
        // `clock` are from the start.
        if id == self.domain {
            return;
        }
        self.domain = id;
        match self.domains {
            Some(domains) if domains.is_oscillator(id) => self.oscillator_enter(domains, id),
            Some(domains) => {
                self.own_time = false;
                self.stopped = false;
                self.cycle = domains.cycle_at(id, self.chip_cycle);
                self.clock = domains.clock(id);
            }
            None => assert_eq!(id, DomainId::CHIP, "a chip without domains has only its own"),
        }
    }

    /// For the chip: [`BusCx::enter`] the domain `id`, which is stopped, to
    /// poll a peripheral that [`Peripheral::runs_between_edges`]. It sees the
    /// next edge as between any two, though only the domain's start will say
    /// when that comes.
    pub(crate) fn enter_stopped(&mut self, id: DomainId) {
        self.enter(id);
        self.stopped = true;
        self.cycle += 1;
    }

    /// Whether the peripheral is polled while its clock is stopped.
    pub(crate) fn is_stopped(&self) -> bool {
        self.stopped
    }

    /// [`BusCx::enter`] for an oscillator, kept out of line for the chip's
    /// domains, as [`Domains::cycle_at`] is.
    #[cold]
    fn oscillator_enter(&mut self, domains: &'a Domains, id: DomainId) {
        self.own_time = true;
        self.clock = domains.clock(id);
        // At the chip's edge, one that has stopped is at its last edge. Between
        // two, it may be stopped only from the chip's next.
        //
        // Not working out the time for that took what a stopped oscillator
        // with four peripherals costs a loop on the RP2040 that toggles a pin
        // from 6.6% more instructions to 2.7%.
        self.cycle = match self.clock.stopped() {
            Some(last) if self.at.is_none() => last,
            _ => domains.cycle_at_time(id, self.moment()),
        };
    }

    /// The time of the edge `cycle` of the oscillator `id`, while it runs.
    pub(crate) fn time_of(&self, id: DomainId, cycle: u64) -> Option<Time> {
        self.domains.and_then(|domains| domains.time_of(id, cycle))
    }

    /// Whether the domain `id` is an oscillator of its own.
    pub(crate) fn is_oscillator(&self, id: DomainId) -> bool {
        self.domains.is_some_and(|domains| domains.is_oscillator(id))
    }

    /// Whether the chip has an oscillator of its own.
    pub(crate) fn has_oscillators(&self) -> bool {
        self.domains.is_some_and(Domains::has_oscillators)
    }

    /// The last of the chip's edges at which the peripheral being polled
    /// is still at `cycle`, before its domain's next edge.
    pub(crate) fn last_chip_edge_of_cycle(&self) -> u64 {
        if self.own_time { self.last_chip_edge_of_own_cycle() } else { self.chip_cycle }
    }

    /// [`BusCx::last_chip_edge_of_cycle`] in an oscillator. One that has
    /// stopped has no next edge.
    #[cold]
    fn last_chip_edge_of_own_cycle(&self) -> u64 {
        if self.clock.stopped().is_some() {
            return self.chip_cycle;
        }
        self.chip_clock.edge_at_or_after(self.clock.time_of_edge(self.cycle + 1)) - 1
    }

    /// The chip's own clock, for a peripheral in another domain that times
    /// something from the chip's edges, such as a cycle the core gives up.
    pub fn chip_clock(&self) -> &Clock {
        self.chip_clock
    }

    /// The domain of the peripheral being polled or accessed.
    pub fn domain(&self) -> DomainId {
        self.domain
    }

    /// The edge with which the peripheral's clock last started after a stop, 0
    /// if it never stopped.
    ///
    /// Whatever changed since the edge before it came while the clock stood
    /// still, or right after it ran.
    pub fn clock_started(&self) -> u64 {
        self.domains.map_or(0, |domains| domains.started_with(self.domain))
    }

    /// Whether the domain `id` has edges now.
    pub fn running(&self, id: DomainId) -> bool {
        id == DomainId::CHIP || self.domains.is_none_or(|domains| domains.running(id))
    }

    /// The cycle of the domain `id` at the chip's edge being processed, or
    /// for an oscillator at the time being processed.
    ///
    /// For a peripheral that keeps time in a domain other than its own,
    /// such as a clock controller on the chip's clock that notes when the
    /// clock of a domain under it changes.
    pub fn cycle_of(&self, id: DomainId) -> u64 {
        self.cycle_in(id)
    }

    /// [`BusCx::cycle_of`].
    pub(crate) fn cycle_in(&self, id: DomainId) -> u64 {
        match self.domains {
            Some(domains) if domains.has_oscillators() && domains.is_oscillator(id) => {
                domains.cycle_at_time(id, self.moment())
            }
            _ => self.cycle_in_at(id, self.chip_cycle),
        }
    }

    /// The cycle of the domain `id` at the chip's edge `cycle`, which is
    /// not before the domain's latest start or stop.
    pub(crate) fn cycle_in_at(&self, id: DomainId, cycle: u64) -> u64 {
        self.domains.map_or(cycle, |domains| domains.cycle_at(id, cycle))
    }

    /// The chip's edge of the domain `id`'s edge `cycle`, while the domain
    /// runs.
    pub(crate) fn chip_cycle_of(&self, id: DomainId, cycle: u64) -> Option<u64> {
        self.domains.map_or(Some(cycle), |domains| domains.chip_cycle(id, cycle))
    }

    /// Whether the domain `id` has an edge at the chip's edge being
    /// processed.
    pub(crate) fn ticks(&self, id: DomainId) -> bool {
        id == DomainId::CHIP
            || self.domains.is_none_or(|domains| domains.ticks(id, self.chip_cycle))
    }

    /// How often the clock of any domain has changed or stopped.
    pub(crate) fn clock_changes(&self) -> usize {
        self.domains.map_or_else(|| self.clock.changes(), Domains::changes)
    }

    /// How often the clock of the domain `id` has changed or stopped.
    pub(crate) fn changes_of(&self, id: DomainId) -> usize {
        self.domains.map_or_else(|| self.clock.changes(), |domains| domains.clock(id).changes())
    }

    /// Open or close the gate of the domain `id`, from the chip's next edge,
    /// as a clock controller does when a register write sets an enable
    /// bit. The chip does it once the access or poll is over, and polls
    /// every peripheral if a domain starts.
    pub fn gate(&mut self, id: DomainId, open: bool) {
        self.asked().gates.push((id, open));
    }

    /// Start the oscillator `id`, unless it runs, with its first edge at
    /// `first`, as an oscillator is ready once it has started up. The
    /// chip does it once the access or poll is over. Its edges carry on
    /// from where it stopped, and a peripheral in it is polled at its first.
    /// It has the frequency it was added with, so it is not one added with
    /// [`Chip::oscillator_add_following`](crate::chip::Chip::oscillator_add_following).
    pub fn oscillator_start(&mut self, id: DomainId, first: Time) {
        self.asked().oscillators.push((id, Oscillate::Start { first, hz: None }));
    }

    /// Run the oscillator `id` from `source` instead, or start it from
    /// there if it is stopped, as a clock generator selects its source. The
    /// chip does it once the access or poll is over, after any change of
    /// the chip's own clock.
    ///
    /// Its last edge from the old source is the last at or before the time
    /// being processed. Its edges' numbers carry on from there, so a count
    /// of them under way does too, and a peripheral in it is polled at its
    /// first edge from the new one.
    pub fn oscillator_switch(&mut self, id: DomainId, source: OscillatorSource) {
        let start = match source {
            OscillatorSource::Chip => Oscillate::Follow(self.time()),
            OscillatorSource::Own { hz, first } => Oscillate::Start { first, hz: Some(hz) },
            OscillatorSource::Phased { hz, phase, lead } => {
                let after = self.time() + Time::from_ps(1);
                let grid = Clock::starting(hz, phase);
                let first = grid.time_of_edge(grid.edge_at_or_after(after));
                let first = lead.filter(|&lead| lead >= after && lead < first).unwrap_or(first);
                Oscillate::Phased { first, hz, phase }
            }
        };
        self.oscillator_stop(id);
        self.asked().oscillators.push((id, start));
    }

    /// Stop the oscillator `id` after its last edge at or before the time
    /// being processed, unless it is stopped. The chip does it once the
    /// access or poll is over. A peripheral in it holds its count and its
    /// waits for cycles until it starts again.
    pub fn oscillator_stop(&mut self, id: DomainId) {
        let at = self.time();
        self.asked().oscillators.push((id, Oscillate::Stop(at)));
    }

    /// What was asked of oscillators, in order.
    pub(crate) fn oscillators_take(&mut self) -> Vec<(DomainId, Oscillate)> {
        self.asked_take(|asked| &mut asked.oscillators)
    }

    /// The gates that were asked to open or close, in order.
    pub(crate) fn gates_take(&mut self) -> Vec<(DomainId, bool)> {
        self.asked_take(|asked| &mut asked.gates)
    }

    /// Lend the peripherals what they share.
    pub fn with_shared(mut self, shared: &'a mut (dyn Any + Send)) -> Self {
        self.shared = Some(shared);
        self
    }

    /// With the chip's last reset, its cause and cycle, if it had one
    /// since power-on.
    pub fn with_last_reset(mut self, last_reset: Option<(Reset, u64)>) -> Self {
        self.last_reset = last_reset;
        self
    }

    /// The chip's last reset, its cause and the cycle it began, if it had
    /// one since power-on. The cycle is the peripheral's domain's.
    ///
    /// A peripheral that a reset starts again, but that goes on through the
    /// reset on the chip, such as reset logic that drives a pulse on the
    /// reset pin, works out from it what is left to do.
    pub fn last_reset(&self) -> Option<(Reset, u64)> {
        match self.domains {
            Some(domains) if self.domain != DomainId::CHIP => domains.last_reset(self.domain),
            _ => self.last_reset,
        }
    }

    /// With the cycle from which the chip runs, or `None` while it is held
    /// in reset.
    pub fn with_running_since(mut self, running_since: Option<u64>) -> Self {
        self.running_since = running_since;
        self
    }

    /// The cycle from which the chip runs: the one at which it left its
    /// last reset, or power-on's. `None` while a peripheral holds it in
    /// reset.
    ///
    /// For a peripheral that counts from the end of the reset, as the
    /// chip's logic is held while the reset lasts. The cycle is the
    /// peripheral's domain's.
    pub fn running_since(&self) -> Option<u64> {
        match self.domains {
            Some(domains) if self.domain != DomainId::CHIP => domains.running_since(self.domain),
            _ => self.running_since,
        }
    }

    /// When the chip got its supply: its clock's edge 0, or the first edge once
    /// the supply returned after it was off.
    pub fn powered_at(&self) -> Time {
        self.chip_clock.time_of_edge(self.powered)
    }

    /// What the chip's peripherals share, such as a clock tree that one
    /// sets and others run on. The chip owns it, so that nothing is shared
    /// behind its back.
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared<T: Any>(&self) -> &T {
        self.shared
            .as_deref()
            .and_then(|shared| shared.downcast_ref())
            .expect("the chip shares state of this type with its peripherals")
    }

    /// What the chip's peripherals share, to change it. The chip then
    /// polls every peripheral that
    /// [`Peripheral::polled_when_shared_changes`] says to.
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared_mut<T: Any>(&mut self) -> &mut T {
        self.shared_changed = true;
        self.shared_mut_unpolled()
    }

    /// What the chip's peripherals share, to change something of it that no
    /// peripheral's [`poll`](Peripheral::poll) depends on, such as the output
    /// bit of a pin. The chip polls none for it, unlike after
    /// [`Self::shared_mut`], which is always right.
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared_mut_unpolled<T: Any>(&mut self) -> &mut T {
        self.shared
            .as_deref_mut()
            .and_then(|shared| shared.downcast_mut())
            .expect("the chip shares state of this type with its peripherals")
    }

    /// Whether what the peripherals share was borrowed to change it.
    #[doc(hidden)]
    pub fn shared_changed_take(&mut self) -> bool {
        std::mem::take(&mut self.shared_changed)
    }

    /// Change the frequency of the chip's clock, as a clock controller does
    /// when a register write switches it: edge `from_edge` keeps its time,
    /// and the cycles after it are at `rate`. A register write may ask for
    /// this, and so may a peripheral as it is polled, such as one that
    /// switches the clock once an oscillator is ready, from that cycle on.
    /// The last request wins.
    pub fn frequency_set(&mut self, from_edge: u64, rate: impl Into<Rate>) {
        self.asked().frequency =
            Some(ClockChange { from_edge, rate: rate.into(), phase: None, at: None });
    }

    /// Switch the chip's clock to a running oscillator of `rate` whose edges
    /// fall at `phase` and whole periods from it, as a glitch-free switch
    /// does: edge `from_edge` moves to the first of them at or after its
    /// time, and those after it follow. Asked for as [`Self::frequency_set`]
    /// is.
    pub fn clock_switch(&mut self, from_edge: u64, rate: impl Into<Rate>, phase: Time) {
        let (rate, phase) = (rate.into(), Some(phase));
        self.asked().frequency = Some(ClockChange { from_edge, rate, phase, at: None });
    }

    /// Switch the chip's clock to a running oscillator of `rate` whose edges
    /// fall at `phase` and whole periods from it, with edge `from_edge` at the
    /// first of them at or after `at`, as a synchronised switch holds the old
    /// clock until an edge of the new one. Asked for as
    /// [`Self::frequency_set`] is.
    pub fn clock_synchronise(
        &mut self,
        from_edge: u64,
        rate: impl Into<Rate>,
        phase: Time,
        at: Time,
    ) {
        let (rate, phase, at) = (rate.into(), Some(phase), Some(at));
        self.asked().frequency = Some(ClockChange { from_edge, rate, phase, at });
    }

    /// The change of the chip's clock that was asked for.
    #[doc(hidden)]
    pub fn frequency_take(&mut self) -> Option<ClockChange> {
        self.asked_take(|asked| &mut asked.frequency)
    }

    /// Put the peripheral with the register at `addr` in reset, or let it out,
    /// as a clock controller does when a register write sets or clears a reset
    /// bit.
    ///
    /// The chip does it once the access is over, with
    /// [`Peripheral::reset_alone`], and polls every peripheral. Until the
    /// peripheral is let out, an access to its registers is a fault, unless it
    /// [takes them](MemoryMapped::is_reached_in_reset).
    pub fn peripheral_reset(&mut self, addr: u32, on: bool) {
        let reset = if on { PeripheralReset::Hold(addr) } else { PeripheralReset::Release(addr) };
        self.asked().peripheral_resets.push(reset);
    }

    /// Report the first access to the peripheral with the register at `addr`
    /// before `cycle` as a [`FindingKind::Erratum`](crate::FindingKind::Erratum)
    /// by `by`: for one that is let out of reset, and that its documents say to
    /// leave alone until then.
    pub fn peripheral_settle(&mut self, addr: u32, cycle: u64, by: &'static str) {
        self.asked().peripheral_resets.push(PeripheralReset::Settle { addr, cycle, by });
    }

    /// What to do with the resets of single peripherals, in order.
    pub(crate) fn peripheral_resets_take(&mut self) -> Vec<PeripheralReset> {
        self.asked_take(|asked| &mut asked.peripheral_resets)
    }

    /// Tell the peripheral with the register at `addr` something, as a power
    /// reduction register does that is about to stop its clock.
    ///
    /// A peripheral may ask for it in an access, as it is polled, or as it is
    /// itself told something. The chip does it once that is over, at the same
    /// cycle, with [`Peripheral::signal`], and polls the peripheral after.
    ///
    /// After an access of the core's it polls every peripheral, and a gate that
    /// the access closes with [`BusCx::gate`] is still open. From a poll, the
    /// signalled peripheral may not defer an answer or halt the core.
    pub fn peripheral_signal(&mut self, addr: u32, signal: Signal) {
        self.asked().signals.push((addr, signal));
    }

    /// The signals to give, with a register of each one's peripheral, in order.
    pub(crate) fn signals_take(&mut self) -> Vec<(u32, Signal)> {
        self.asked_take(|asked| &mut asked.signals)
    }

    /// Halt the core for `cycles` after the instruction that made this
    /// access, or that gave this [`Signal`], as an AVR does after it reads
    /// its EEPROM. A peripheral that hears in [`Peripheral::sleep`] that the
    /// core wakes may ask for it too, for the time the chip takes to wake:
    /// then the core halts from there. Nothing else may.
    pub fn core_halt(&mut self, cycles: u64) {
        self.halt += cycles;
    }

    /// The cycles for which a register access asked to halt the core.
    #[doc(hidden)]
    pub fn halt_take(&mut self) -> u64 {
        std::mem::take(&mut self.halt)
    }

    /// Send the core an event at `cx.cycle`, as a chip's logic does through a
    /// Cortex-M's RXEV input. Events sent before the core looks are one.
    /// On a chip with two cores each gets the event.
    ///
    /// Only a core that takes events may be sent one: see
    /// [`Core::event_receive`].
    ///
    /// [`Core::event_receive`]: crate::chip::Core::event_receive
    pub fn event_send(&mut self) {
        self.event = true;
    }

    /// Whether a peripheral sent the core an event.
    #[doc(hidden)]
    pub fn event_take(&mut self) -> bool {
        std::mem::take(&mut self.event)
    }

    /// The core that makes the access under way: 0, or 1 for the second core of
    /// a chip that has two. A debugger's access is as core 0's.
    ///
    /// Only for an access, or a signal of the core's. The peripheral hears of
    /// the sleep of each core too, with this core.
    pub fn core(&self) -> usize {
        self.core
    }

    /// The address of the instruction at which the core that wakes goes on,
    /// once it has taken what woke it.
    ///
    /// Only for [`Peripheral::sleep`] with no mode, and `None` if the core does
    /// not tell.
    pub fn wakes_at(&self) -> Option<u32> {
        self.wakes_at
    }

    pub(crate) fn wakes_at_set(&mut self, address: Option<u32>) {
        self.wakes_at = address;
    }

    /// With `core` as the core that makes the access.
    pub fn with_core(mut self, core: usize) -> Self {
        self.core = core;
        self
    }

    /// Have `core` make the access. Returns which did before.
    pub(crate) fn core_set(&mut self, core: usize) -> usize {
        std::mem::replace(&mut self.core, core)
    }

    /// Hold `core` alone in reset, or let it out, as a chip's reset logic does
    /// for one of its two cores: once the access or poll is over, at
    /// `cx.cycle`. Memory and the peripherals stay as they are.
    ///
    /// A core that is held stays so through a reset of the chip, until this
    /// lets it out. A peripheral that lets it out then does so in
    /// [`Peripheral::reset`].
    pub fn core_reset(&mut self, core: usize, on: bool) {
        let reset = if on { CoreReset::Hold } else { CoreReset::Release };
        self.asked().core_resets.push((core, reset));
    }

    /// Reset `core` alone, which starts again at once, as a chip's reset logic
    /// does that resets its CPU and nothing else: at `cx.cycle`, once the
    /// access or poll is over. Memory and the peripherals stay as they are. The
    /// instruction that the core was in is abandoned. A core that is held in
    /// reset stays so. The chip may have a single core.
    pub fn core_restart(&mut self, core: usize) {
        self.asked().core_resets.push((core, CoreReset::Restart));
    }

    /// Let `core` out of reset, as [`BusCx::core_reset`] does, to start with
    /// its vector table at `table`: for a chip with a register for where its
    /// second core boots. The core has to take
    /// [`Core::reset_with`](crate::chip::Core::reset_with).
    pub fn core_release_with(&mut self, core: usize, table: u32) {
        self.asked().core_resets.push((core, CoreReset::ReleaseWith(table)));
    }

    /// The cores to hold in reset or let out, in order.
    pub(crate) fn core_resets_take(&mut self) -> Vec<(usize, CoreReset)> {
        self.asked_take(|asked| &mut asked.core_resets)
    }

    /// Have every access of `core` from now on carry `rights`, whatever the
    /// core says of it, as a chip does that sets the level of a core without
    /// the Security Extension. `None` has the core's own again.
    ///
    /// It holds through a reset of the chip. A peripheral whose register this
    /// follows sets it again in [`Peripheral::reset`].
    ///
    /// Only an ARM core's accesses have rights that this replaces.
    pub fn core_rights_set(&mut self, core: usize, rights: Option<Rights>) {
        self.asked().core_settings.push((core, CoreSetting::Rights(rights)));
    }

    /// Hide `lines` from `core`, in place of those hidden before, as a chip
    /// does that masks interrupts between a peripheral and a core. The lines
    /// are those that the core sees, and so after what
    /// [`SecondCore`](crate::chip::SecondCore) makes of them.
    ///
    /// Only for a chip with two cores. It holds through a reset of the chip, as
    /// with [`BusCx::core_rights_set`].
    pub fn core_lines_hide(&mut self, core: usize, lines: Lines) {
        self.asked().core_settings.push((core, CoreSetting::Hidden(lines)));
    }

    /// What to change about cores, in order.
    pub(crate) fn core_settings_take(&mut self) -> Vec<(usize, CoreSetting)> {
        self.asked_take(|asked| &mut asked.core_settings)
    }

    /// Tell `core` something other than by an interrupt, as a debug module does
    /// that has its core halt. The core hears of it before its next
    /// instruction, or at once if it is idle, and of several in order.
    ///
    /// A reset of the chip drops what the core has yet to hear. A peripheral
    /// whose signal is to outlast that gives it again in
    /// [`Peripheral::reset`], and the core hears of it as it starts.
    ///
    /// Only a core that takes signals may be given one: see
    /// [`Core::signal`](crate::chip::Core::signal).
    pub fn core_signal(&mut self, core: usize, signal: Signal) {
        self.asked().core_signals.push((core, signal));
    }

    /// What to tell cores, in order.
    pub(crate) fn core_signals_take(&mut self) -> Vec<(usize, Signal)> {
        self.asked_take(|asked| &mut asked.core_signals)
    }

    /// Leave this access unanswered for now, as a peripheral that stalls
    /// the bus does. What the access returns is ignored, unless it is a
    /// fault. The instruction that made it, or the bus master, waits until the
    /// peripheral gives the answer with [`BusCx::answer`], from a later poll.
    /// Until then the chip makes no other access of theirs to the peripheral,
    /// so it has one to answer at most.
    ///
    /// An access by a debugger cannot wait. For one this is a fault, so ask
    /// before the access changes anything: `cx.defer()?`.
    pub fn defer(&mut self) -> Result<(), PeripheralFault> {
        if self.accessor == Accessor::Debugger {
            return Err(PeripheralFault::Unmodelled {
                what: "an access from outside the core that is answered later",
            });
        }
        self.deferred = true;
        Ok(())
    }

    /// Whether the register access under way was deferred.
    pub fn deferred(&self) -> bool {
        self.deferred
    }

    /// Whether a register access was deferred, once.
    #[doc(hidden)]
    pub fn deferred_take(&mut self) -> bool {
        std::mem::take(&mut self.deferred)
    }

    /// Answer the access that was left with [`BusCx::defer`], at
    /// `cx.cycle`: what a read reads, or anything for a write. The
    /// instruction or the bus master that waits for it carries on from this
    /// cycle.
    pub fn answer(&mut self, answer: Result<u32, PeripheralFault>) {
        self.asked().answer = Some(answer);
    }

    /// The answer a peripheral gave to a deferred access.
    #[doc(hidden)]
    pub fn answer_take(&mut self) -> Option<Result<u32, PeripheralFault>> {
        self.asked_take(|asked| &mut asked.answer)
    }

    /// Reset the chip at this cycle after `cause`, and hold it in reset
    /// until [`BusCx::reset_release`]: its core does not run. The chip
    /// resets every peripheral, the one that asks included, unless it is
    /// held in reset already. One held for [`Reset::Standby`] or
    /// [`Reset::Shutdown`] is reset again by any other cause.
    pub fn hold_in_reset(&mut self, cause: Reset) {
        self.asked().reset = Some(ResetRequest::Hold(cause));
    }

    /// Reset the chip at this cycle after `cause`, and hold it in reset, as
    /// [`BusCx::hold_in_reset`] does, also if it is held in reset already:
    /// for a reset that outranks the one that holds the chip, such as a
    /// power-on reset that comes while a lesser one holds it. The chip
    /// resets every peripheral again, the one that asks included.
    pub fn hold_in_reset_again(&mut self, cause: Reset) {
        self.asked().reset = Some(ResetRequest::HoldAgain(cause));
    }

    /// Let the chip out of reset at this cycle: its core starts from its
    /// reset vector.
    pub fn reset_release(&mut self) {
        self.asked().reset = Some(ResetRequest::Release);
    }

    /// Let the chip out of reset at this cycle, its core starting from
    /// `address`, not from its reset vector: for a pin that selects where
    /// a chip boots, such as the ATmega32U4's HWB. The core has to take
    /// [`Core::start_from`](crate::chip::Core::start_from).
    pub fn reset_release_from(&mut self, address: u32) {
        self.asked().reset = Some(ResetRequest::ReleaseFrom(address));
    }

    /// What a peripheral asked of the chip's reset, the latest if several.
    #[doc(hidden)]
    pub fn reset_take(&mut self) -> Option<ResetRequest> {
        self.asked_take(|asked| &mut asked.reset)
    }

    /// Stop the machine with `fault`, from a poll: for something the
    /// peripheral meets that its model does not cover, such as another
    /// device on a bus it controls. A register access returns its fault
    /// instead. The first fault is kept.
    pub fn fault(&mut self, fault: PeripheralFault) {
        self.asked().fault.get_or_insert(fault);
    }

    /// The fault a peripheral stopped the machine with, if any.
    #[doc(hidden)]
    pub fn fault_take(&mut self) -> Option<PeripheralFault> {
        self.asked_take(|asked| &mut asked.fault)
    }

    /// The first edge of its clock at or after the time being processed, for
    /// a peripheral that takes in something at an edge of its own.
    ///
    /// That is `cycle` at that edge, and the one after it for a peripheral
    /// in an oscillator that is polled between two, as for a register access.
    /// While the clock is stopped, it is the edge that it starts again with.
    pub fn next_edge(&self) -> u64 {
        let between = self.own_time && self.clock.time_of_edge(self.cycle) != self.own_moment();
        let stopped = self.clock.stopped().is_some() && !self.stopped;
        if between || stopped { self.cycle + 1 } else { self.cycle }
    }

    /// The time being processed. For a peripheral whose domain is the
    /// chip's clock or gated from it, that is the chip's edge, the time of
    /// `cycle` while the domain runs. For one in an oscillator, it is the
    /// time of `cycle` when the chip is polled at that edge, and a time
    /// after it when the chip is polled for something else, such as a
    /// register access.
    pub fn time(&self) -> Time {
        if self.own_time {
            self.own_moment()
        } else {
            self.chip_clock.time_of_edge(self.chip_cycle)
        }
    }

    /// [`BusCx::moment`] in an oscillator, kept out of line.
    #[cold]
    fn own_moment(&self) -> Time {
        self.moment()
    }

    /// Report something probably wrong. See [`crate::finding`]. The
    /// simulation names the chip's component.
    pub fn report(&mut self, finding: Finding<()>) {
        self.effects.push(Effect::Finding(finding));
    }

    /// Change a driver at the time being processed, [`BusCx::time`].
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        let time = self.time();
        self.effects.push(Effect::Drive { driver, drive, time });
    }

    /// Change a driver at [`BusCx::moment`], even for a peripheral on the
    /// chip's clock polled between its edges: for a path that passes
    /// a level on with no clock, such as a port's alternate function output
    /// from a peripheral in an oscillator.
    pub fn pass_on(&mut self, driver: DriverId, drive: Drive) {
        let time = self.moment();
        self.effects.push(Effect::Drive { driver, drive, time });
    }

    /// Have a comparator that [`Nets::crossing_add_movable`] registered read
    /// `net` against `volts` above `against` from the time being processed on,
    /// as a peripheral does whose registers select a comparator's inputs. It
    /// reads so once the poll or the access is over. If that changes its
    /// reading, it counts as a change of `net`.
    pub fn crossing_aim(
        &mut self,
        crossing: InputId,
        net: NetId,
        against: NetId,
        volts: impl Into<Voltage>,
    ) {
        let volts = volts.into();
        let time = self.moment();
        self.effects.push(Effect::AimCrossing { crossing, net, against, volts, time });
    }

    /// Have an input that [`Nets::input_add_gated`] registered be enabled or
    /// disabled from the time being processed on, as a peripheral does whose
    /// register disables the input buffer of a pin. It reads so once the poll
    /// or the access is over. If that changes its reading, it counts as a
    /// change of its net.
    pub fn input_enable(&mut self, input: InputId, enabled: bool) {
        let time = self.moment();
        self.effects.push(Effect::EnableInput { input, enabled, time });
    }

    /// Have an input that [`Nets::input_add_switched`] registered read by the
    /// set of thresholds at `position` of its sets from the time being
    /// processed on, as a peripheral does whose register adjusts pads to their
    /// supply. It reads so once the poll or the access is over. If that changes
    /// its reading, it counts as a change of its net.
    pub fn input_switch(&mut self, input: InputId, position: usize) {
        let time = self.moment();
        self.effects.push(Effect::SwitchInput { input, position, time });
    }

    /// Whether the peripheral being polled is polled because its waker was
    /// woken. `None` when no chip polls it: a peripheral polled by hand,
    /// as in a test of it alone.
    pub fn woken(&self) -> Option<bool> {
        self.woken
    }

    /// For the chip: say whether the peripheral it polls next was woken.
    #[doc(hidden)]
    pub fn set_woken(&mut self, woken: bool) {
        self.woken = Some(woken);
    }

    /// Wake the `async` function of the peripheral whose register is being
    /// accessed, as a write does: for a read that sets off something the
    /// function carries out, such as a handshake on a pin in the next cycle.
    pub fn wake(&mut self) {
        self.wake = true;
    }

    /// Whether a register access asked to wake its peripheral's function.
    #[doc(hidden)]
    pub fn wake_take(&mut self) -> bool {
        std::mem::take(&mut self.wake)
    }

    /// Ask the chip to arrange something for a wait: to wake a waker at a
    /// cycle or when a net changes, or to forget that. This is the one way
    /// to wait. An `async` peripheral's waits use it, and a peripheral
    /// that is not `async` can, with the waker from
    /// [`Peripheral::waker_set`].
    pub fn wait(&mut self, request: WaitRequest) {
        self.waits.push(request);
    }

    /// What the waits of the peripheral that was just polled asked for.
    #[doc(hidden)]
    pub fn waits_take(&mut self) -> Vec<WaitRequest> {
        std::mem::take(&mut self.waits)
    }

    /// For the chip: where the waits of the peripheral that is polled go.
    pub(crate) fn waits_mut(&mut self) -> &mut Vec<WaitRequest> {
        &mut self.waits
    }

    /// Ask something of a memory that this peripheral programs, from a poll.
    /// The chip does it at this cycle, before the bus accesses asked for at
    /// it, and stops the run if its memory cannot.
    pub fn memory(&mut self, request: MemoryRequest) {
        self.wait(WaitRequest::Memory(request));
    }

    /// The answer to the bus access that the wait `wait` of the peripheral
    /// being polled asked for with [`WaitRequest::Access`], once the chip
    /// has made it: what a read reads, or 0 for a write. It is given once,
    /// at this poll or a later one.
    pub fn bus_answer(&mut self, wait: u64) -> Option<Result<u32, BusError>> {
        let found = self.bus_answers.iter().position(|&(asked, _)| asked == wait)?;
        Some(self.bus_answers.swap_remove(found).1)
    }

    /// For the chip: the answers to the bus accesses of the peripheral it
    /// polls next. Returns those of the last poll that it did not take.
    pub(crate) fn bus_answers_set(
        &mut self,
        answers: Vec<(u64, Result<u32, BusError>)>,
    ) -> Vec<(u64, Result<u32, BusError>)> {
        std::mem::replace(&mut self.bus_answers, answers)
    }

    /// Whether the access under way is not the core's, but a bus master's
    /// or a debugger's.
    pub fn outside(&self) -> bool {
        self.accessor != Accessor::Core
    }

    /// What the access under way says of who makes it.
    pub fn rights(&self) -> Rights {
        self.rights
    }

    /// Have the accesses that follow come with `rights`. Returns those that
    /// they came with. For the chip, and for a test of a peripheral alone.
    pub fn rights_set(&mut self, rights: Rights) -> Rights {
        std::mem::replace(&mut self.rights, rights)
    }

    /// Whether the access under way is that of a debugger or a test, which
    /// cannot wait for an answer: see [`BusCx::defer`].
    pub fn is_debugger(&self) -> bool {
        self.accessor == Accessor::Debugger
    }

    /// For the chip: who makes the access under way. Returns who did.
    pub(crate) fn accessor_set(&mut self, accessor: Accessor) -> Accessor {
        std::mem::replace(&mut self.accessor, accessor)
    }
}

/// The waits of a peripheral that is polled by hand, as in a test of it
/// alone. A chip keeps track of them itself.
#[derive(Default)]
pub struct Waits {
    /// The waits for a cycle: their number and the cycle.
    cycles: Vec<(u64, u64)>,
    /// The waits for a net: their number, the net, and its change count
    /// when the wait was left.
    nets: Vec<(u64, NetId, u64)>,
    /// The waits for what a net carries, likewise.
    waves: Vec<(u64, NetId, u64)>,
    /// The waits for a change of the clock: their number, and the clock's
    /// change count when the wait was left.
    clock: Vec<(u64, usize)>,
    /// The waits for the chip to leave reset: their number.
    running: Vec<u64>,
}

impl Waits {
    /// Poll the peripheral as a chip does: forget the waits that are over
    /// at `cx.cycle`, poll, and take in what the peripheral asks for.
    pub fn poll(&mut self, peripheral: &mut impl Peripheral, cx: &mut BusCx) {
        self.cycles.retain(|&(_, cycle)| cycle > cx.cycle);
        self.nets.retain(|&(_, net, seen)| cx.nets.changes(net) == seen);
        self.waves.retain(|&(_, net, seen)| cx.nets.wave_changes(net) == seen);
        self.clock.retain(|&(_, seen)| cx.clock.changes() == seen);
        if cx.running_since().is_some() {
            self.running.clear();
        }
        peripheral.poll(cx);
        for request in cx.waits_take() {
            match request {
                WaitRequest::Wait(wait, on, _) => match on {
                    WaitFor::Cycle(cycle) => self.cycles.push((wait, cycle)),
                    WaitFor::Net(net) => self.nets.push((wait, net, cx.nets.changes(net))),
                    WaitFor::Wave(net) => {
                        self.waves.push((wait, net, cx.nets.wave_changes(net)));
                    }
                    WaitFor::Clock => self.clock.push((wait, cx.clock.changes())),
                    WaitFor::Running => self.running.push(wait),
                },
                WaitRequest::Cancel(wait, on) => match on {
                    WaitFor::Cycle(_) => self.cycles.retain(|&(left, _)| left != wait),
                    WaitFor::Net(_) => self.nets.retain(|&(left, _, _)| left != wait),
                    WaitFor::Wave(_) => self.waves.retain(|&(left, _, _)| left != wait),
                    WaitFor::Clock => self.clock.retain(|&(left, _)| left != wait),
                    WaitFor::Running => self.running.retain(|&left| left != wait),
                },
                WaitRequest::Access(..) | WaitRequest::CancelAccess(_) => {
                    panic!("a peripheral polled by hand has no bus to make an access on")
                }
                WaitRequest::Memory(_) => {
                    panic!("a peripheral polled by hand has no memory to program")
                }
            }
        }
    }

    /// The earliest cycle the peripheral waits for.
    pub fn next_cycle(&self) -> Option<u64> {
        self.cycles.iter().map(|&(_, cycle)| cycle).min()
    }

    /// The nets the peripheral waits for a change of, in the order it
    /// left the waits.
    pub fn nets(&self) -> Vec<NetId> {
        self.nets.iter().map(|&(_, net, _)| net).collect()
    }

    /// The nets that the peripheral waits for a change of what they carry on,
    /// in the order it left the waits.
    pub fn waves(&self) -> Vec<NetId> {
        self.waves.iter().map(|&(_, net, _)| net).collect()
    }

    /// Whether the peripheral waits for a change of the clock's frequency.
    pub fn waits_for_clock(&self) -> bool {
        !self.clock.is_empty()
    }

    /// Whether the peripheral waits for the chip to leave reset.
    pub fn waits_for_running(&self) -> bool {
        !self.running.is_empty()
    }
}

/// The size of a bus access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    Byte,
    Half,
    Word,
}

impl Size {
    pub fn bytes(self) -> u32 {
        match self {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        }
    }

    /// `value` without the bits above an access of this size.
    pub(crate) fn truncate(self, value: u32) -> u32 {
        match self {
            Size::Byte => value & 0xFF,
            Size::Half => value & 0xFFFF,
            Size::Word => value,
        }
    }
}

/// Registers on the bus.
///
/// Accesses are aligned to their size. A chip whose bus only makes byte
/// accesses, such as an AVR, only ever passes [`Size::Byte`].
pub trait MemoryMapped {
    /// Read a register during `cx.cycle`. The value is zero-extended.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault>;

    /// Write `value`, which is zero-extended, to a register. The new value
    /// takes effect at the clock edge `cx.cycle`.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault>;

    /// Change a single bit of a byte, for chips that have instructions
    /// which do that. Registers with bits that react to being written need
    /// their own version of this.
    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let old = self.read(addr, Size::Byte, cx)?;
        self.write(addr, Size::Byte, if value { old | 1 << bit } else { old & !(1 << bit) }, cx)
    }

    /// What a read during `cx.cycle` will read, if that is certain now
    /// and the read does nothing else. `None` otherwise, which is always
    /// right: the chip then reads.
    ///
    /// The chip may ask before the cycle has come, and skip the read if
    /// it gets an answer. So the answer may only depend on what nothing
    /// but an access of the core's can change before then, and the read
    /// must leave no trace: no flag cleared, no count kept, no wait woken.
    /// This is for memory behind a peripheral that a core runs code
    /// from, such as a cache in front of an external flash, where a read
    /// through the chip for every instruction costs too much.
    fn peek(&self, addr: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        let _ = (addr, size, cx);
        None
    }

    /// Whether it takes accesses while it is held in reset alone, with
    /// [`BusCx::peripheral_reset`]. The chip makes them a fault if not. One
    /// that does has to do with them what the hardware does.
    fn is_reached_in_reset(&self) -> bool {
        false
    }
}

/// What a peripheral gets to answer [`MemoryMapped::peek`] with.
pub struct PeekCx<'a> {
    /// The cycle of the read.
    pub cycle: u64,
    shared: &'a (dyn Any + Send),
}

impl<'a> PeekCx<'a> {
    pub fn new(cycle: u64, shared: &'a (dyn Any + Send)) -> Self {
        PeekCx { cycle, shared }
    }

    /// What the chip's peripherals share. See [`BusCx::shared`].
    ///
    /// Panics if the chip shares nothing of type `T`.
    pub fn shared<T: Any>(&self) -> &T {
        self.shared.downcast_ref().expect("the chip shares state of this type with its peripherals")
    }
}

/// What reset a chip. A peripheral that records the cause, such as a reset
/// status register, sets its flags from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Reset {
    /// The supply came up.
    PowerOn,
    /// The reset pin was held low.
    External,
    /// The software asked for it, as a Cortex-M core does when firmware
    /// writes AIRCR.SYSRESETREQ.
    Software,
    /// A watchdog was not refreshed in time, or was refreshed too early.
    Watchdog,
    /// A window watchdog, which a chip has beside its other watchdog and
    /// which keeps a flag of its own, such as an STM32's or an STM8's
    /// WWDG, was not refreshed in time, was refreshed too early, or was
    /// told to reset the chip.
    WindowWatchdog,
    /// The supply fell below the level of a brown-out detector whose reset
    /// has a cause of its own, such as an AVR's. A chip that does not tell it
    /// from a power-on reset, such as an STM32, has a [`Reset::PowerOn`].
    BrownOut,
    /// Firmware had the chip load its option bytes anew, as an STM32 does
    /// after FLASH_CR's OBL_LAUNCH.
    OptionBytes,
    /// The software asked for a reset as deep as a brownout's, though the
    /// supply stays, as an MSP430FR2xx does when firmware sets PMMSWBOR.
    SoftwareBrownout,
    /// The software asked for a power-on reset, which is deeper than its
    /// plain software reset and shallower than a brownout's, as an
    /// MSP430FR2xx does when firmware sets PMMSWPOR.
    SoftwarePowerOn,
    /// Firmware had the chip go into a low-power mode, and its option bytes
    /// have that reset it instead, such as a CH32V003's STANDYRST.
    LowPower,
    /// The chip went into a low-power mode that switches its core's supply
    /// off, and leaves it as it leaves a reset, such as an STM32's Standby.
    ///
    /// The chip is held in reset for as long as the mode lasts. Unlike in a
    /// reset, another cause resets it again then.
    Standby,
    /// As [`Reset::Standby`], for a mode that the chip leaves as it leaves a
    /// power-on reset, but for what has a supply of its own, such as an STM32's
    /// Shutdown.
    Shutdown,
    /// A USB host reset the bus that the chip is a device on, and firmware had
    /// that reset the chip too, as an AVR does with RSTCPU set. The chip's USB
    /// controller may stay as it is, and attached.
    Usb,
}

/// Something the core or another peripheral tells one peripheral other than by
/// an access to its registers, or that a peripheral tells a core.
///
/// An instruction for one peripheral does this, such as an AVR's WDR, which
/// restarts the watchdog. See [`Request::Signal`]. So does a register write
/// that another peripheral has to answer for, such as one that stops its clock.
/// See [`BusCx::peripheral_signal`]. For a core, see [`BusCx::core_signal`].
///
/// [`Request::Signal`]: crate::chip::Request::Signal
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Signal {
    /// What is told. Each peripheral numbers its own, and so does each core.
    pub number: u32,
    /// What belongs to it, as the number says.
    // Two words are enough so far, and keep a request `Copy` and comparable.
    // If another signal needs more, rethink this and carry the data in a more
    // generic way.
    pub data: [u32; 2],
}

pub trait Peripheral: MemoryMapped + Any + Send {
    /// Do whatever is due at `cx.cycle`.
    ///
    /// The chip polls a peripheral when its waker was woken, which a wait
    /// left through [`BusCx::wait`] does at its cycle or when its net
    /// changes, and after an access to its own registers. It polls every
    /// peripheral once at the start, after an access that changed the chip's
    /// clock, and when the core enters an interrupt handler. After a change
    /// of what the peripherals share ([`BusCx::shared_mut`]), it polls those
    /// that [`Peripheral::polled_when_shared_changes`] says to. Being polled
    /// for no reason must be harmless.
    ///
    /// A peripheral is not polled because another one was accessed. What
    /// it has to hear of from another reaches it through a net, through
    /// what they share or with [`BusCx::peripheral_signal`].
    fn poll(&mut self, cx: &mut BusCx);

    /// Whether the chip polls the peripheral after a change of what the
    /// peripherals share.
    ///
    /// One whose poll does nothing with what they share says no, which
    /// spares the chip the poll. The chip asks once, when it is built. The
    /// default is yes, which is always right.
    fn polled_when_shared_changes(&self) -> bool {
        true
    }

    /// Whether the chip polls the peripheral also while its clock is stopped,
    /// for what it does with no clock, with `cx.cycle` at the edge that the
    /// clock starts again with. The default is no: the peripheral hears of
    /// everything but a reset at that edge.
    ///
    /// An interrupt that such a poll raises is requested once the clock runs.
    fn runs_between_edges(&self) -> bool {
        false
    }

    /// The interrupts requested at the clock edge `cycle`, one bit per
    /// line: bit n for the peripheral's first line and n after it, which is
    /// the chip's line n unless [`Peripherals::lines_place`] has it start
    /// elsewhere.
    ///
    /// The chip asks after it has polled the peripheral, for the cycle of
    /// the poll and the one after, and takes the second answer to hold
    /// until it polls the peripheral again. So the answer may depend on
    /// the peripheral's state, and on `cycle` only to tell the cycle of
    /// the poll from the next: a flag raised at one edge requests its
    /// interrupt from the next. A request that changes later needs a poll
    /// at that cycle, which a wait for the cycle brings.
    fn interrupts(&self, _cycle: u64) -> u64 {
        0
    }

    /// Which of the peripheral's sources request the interrupt `line` at
    /// the clock edge `cycle`, one bit each. `line` is numbered as
    /// [`Peripheral::interrupts`] numbers them.
    ///
    /// The bits are numbered from 0, and the chip moves them to where the
    /// register that shows the sources has them, such as an STM32's
    /// SYSCFG_ITLINEx: see [`Peripherals::sources_place`]. The chip asks only
    /// for a line that [`Peripheral::interrupts`] gave when it last polled
    /// the peripheral, and only for a cycle it asked that for. The default,
    /// bit 0, is for a line with one source.
    fn interrupt_sources(&self, _line: u32, _cycle: u64) -> u32 {
        1
    }

    /// Whether the peripheral reads which sources request each interrupt
    /// line, through [`BusCx::interrupt_sources`]. The chip asks once, when
    /// it is built.
    fn reads_interrupt_sources(&self) -> bool {
        false
    }

    /// The CPU has entered the handler for `vector`, numbered as
    /// [`Peripheral::interrupts`] numbers lines, at `cx.cycle`. A
    /// peripheral that clears a flag then catches up first, so that a flag
    /// raised while the CPU was on its way is cleared too.
    fn acknowledge(&mut self, _vector: u32, _cx: &mut BusCx) {}

    /// The core has gone to sleep in `mode`, which the chip numbers, or
    /// woken with `None`, at `cx.cycle`. See [`Request::Sleep`] and
    /// [`BusCx::wakes_at`].
    ///
    /// A peripheral whose model cannot do what the mode asks of it, such as
    /// stopping its clock, faults, and the chip names it.
    ///
    /// [`Request::Sleep`]: crate::chip::Request::Sleep
    fn sleep(&mut self, _mode: Option<u32>, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    /// The core, or another peripheral, tells the peripheral something, at
    /// `cx.cycle`, and the chip polls it after. See [`Signal`].
    ///
    /// A peripheral that does not expect the signal faults.
    fn signal(&mut self, _signal: Signal, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a signal from the core" })
    }

    /// The core asks the chip for a reset, at `cx.cycle`. Returns whether
    /// the peripheral takes the request, as the chip's reset logic does:
    /// then it sees to the reset, such as with [`BusCx::hold_in_reset`].
    ///
    /// A chip whose peripherals all refuse faults, so that a reset whose
    /// effect is not modelled stops the run.
    fn reset_requested(&mut self, _cx: &mut BusCx) -> bool {
        false
    }

    /// The chip hands over the peripheral's waker, once, before it first
    /// polls it. Waking it has the chip poll the peripheral. A peripheral
    /// that runs a future polls it with this.
    fn waker_set(&mut self, _waker: Waker) {}

    /// Return to the state the chip's reset gives, as after `cause`, at
    /// `cx.cycle`: registers, what goes on over time, and the pins it
    /// drives. Memory that a reset keeps, such as an EEPROM's, stays.
    ///
    /// The chip forgets the peripheral's waits first, and polls it after, also
    /// while its clock is stopped.
    /// A peripheral that has not been taught to reset faults.
    fn reset(&mut self, _cause: Reset, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "its reset" })
    }

    /// Return to the state after power-on while the rest of the chip runs on,
    /// at `cx.cycle`: see [`BusCx::peripheral_reset`].
    ///
    /// As for [`Peripheral::reset`], but nobody puts back what the chip's
    /// peripherals share, so the peripheral takes back what it did there. One
    /// that has not been taught to faults. The chip polls it after, also while
    /// its clock is stopped.
    fn reset_alone(&mut self, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a reset of it alone" })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PeripheralId(usize);

impl PeripheralId {
    pub fn index(self) -> usize {
        self.0
    }

    /// The id of the peripheral at `index`, as [`Peripherals::ids`] gives
    /// them.
    pub fn from_index(index: usize) -> PeripheralId {
        PeripheralId(index)
    }
}

/// The peripherals of a chip.
#[derive(Default)]
pub struct Peripherals {
    items: Vec<Box<dyn Peripheral>>,
    names: Vec<String>,
    by_name: HashMap<String, PeripheralId>,
    /// The bit of each peripheral's first source of a line, by peripheral and
    /// line, where it is not 0.
    placed: HashMap<(PeripheralId, u32), u32>,
    /// The chip's line that is each peripheral's first.
    first_lines: Vec<u32>,
}

impl Peripherals {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, name: impl Into<String>, peripheral: impl Peripheral) -> PeripheralId {
        let id = PeripheralId(self.items.len());
        let name = name.into();
        let previous = self.by_name.insert(name.clone(), id);
        assert!(previous.is_none(), "two peripherals with the same name");
        self.items.push(Box::new(peripheral));
        self.names.push(name);
        self.first_lines.push(0);
        id
    }

    /// Put what `wrap` makes of a peripheral in its place, under its name and
    /// its id.
    pub fn wrap<P: Peripheral>(
        &mut self,
        id: PeripheralId,
        wrap: impl FnOnce(Box<dyn Peripheral>) -> P,
    ) {
        let inner = self.items.remove(id.0);
        self.items.insert(id.0, Box::new(wrap(inner)));
    }

    /// Have the lines of peripheral `id` start at the chip's line `first`, so
    /// that bit n of [`Peripheral::interrupts`] is the chip's line `first + n`.
    /// They start at 0 unless this says otherwise.
    ///
    /// A peripheral requests at most 64 lines, so this is for one whose lines
    /// are at 64 or beyond, such as an STM32F303's SPI4 at IRQ84.
    pub fn lines_place(&mut self, id: PeripheralId, first: u32) {
        self.first_lines[id.0] = first;
    }

    /// The chip's line that is the first of peripheral `id`, as
    /// [`Peripherals::lines_place`] has it.
    pub fn first_line(&self, id: PeripheralId) -> u32 {
        self.first_lines[id.0]
    }

    /// Have the sources of peripheral `id` that request the chip's interrupt
    /// `line` start at bit `bit` of the line's, as the chip's register that
    /// shows the sources numbers them, such as an STM32's SYSCFG_ITLINEx.
    ///
    /// [`Peripheral::interrupt_sources`] numbers them from bit 0, as the
    /// peripheral knows nothing of the others on the line.
    pub fn sources_place(&mut self, id: PeripheralId, line: u32, bit: u32) {
        self.placed.insert((id, line), bit);
    }

    /// The bit of the first source of peripheral `id` on interrupt `line`, as
    /// [`Peripherals::sources_place`] has it, and 0 otherwise.
    pub fn sources_at(&self, id: PeripheralId, line: u32) -> u32 {
        self.placed.get(&(id, line)).copied().unwrap_or(0)
    }

    /// The name a peripheral was added with.
    pub fn name(&self, id: PeripheralId) -> &str {
        &self.names[id.0]
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub fn ids(&self) -> impl Iterator<Item = PeripheralId> + use<> {
        (0..self.items.len()).map(PeripheralId)
    }

    pub fn find(&self, name: &str) -> Option<PeripheralId> {
        self.by_name.get(name).copied()
    }

    pub fn get(&self, id: PeripheralId) -> &dyn Peripheral {
        &*self.items[id.0]
    }

    pub fn get_mut(&mut self, id: PeripheralId) -> &mut dyn Peripheral {
        &mut *self.items[id.0]
    }

    /// A peripheral as the type it was added as. Panics if it is another.
    pub fn typed<T: Peripheral>(&self, id: PeripheralId) -> &T {
        let peripheral: &dyn Any = self.get(id);
        peripheral.downcast_ref().expect("the peripheral has the type asked for")
    }

    pub fn typed_mut<T: Peripheral>(&mut self, id: PeripheralId) -> &mut T {
        let peripheral: &mut dyn Any = self.get_mut(id);
        peripheral.downcast_mut().expect("the peripheral has the type asked for")
    }
}

/// Which peripheral owns which addresses.
#[derive(Default)]
pub struct AddressMap {
    /// Sorted, not overlapping: first address, last address, owner.
    ranges: Vec<(u32, u32, PeripheralId)>,
    /// The addresses with several owners, each with those after its first.
    shared: Vec<(u32, Vec<PeripheralId>)>,
    /// The ranges that are a part of their owner with a name of its own.
    parts: Vec<(u32, u32, String)>,
}

impl AddressMap {
    pub fn new() -> Self {
        Self::default()
    }

    /// Give the addresses `first..=last` to a peripheral. Panics if any of
    /// them is taken.
    pub fn claim(&mut self, first: u32, last: u32, owner: PeripheralId) {
        assert!(first <= last);
        let at = self.ranges.partition_point(|&(start, _, _)| start < first);
        let clear_before = at == 0 || self.ranges[at - 1].1 < first;
        let clear_after = at == self.ranges.len() || last < self.ranges[at].0;
        assert!(clear_before && clear_after, "addresses {first:#x}..={last:#x} are already taken");
        self.ranges.insert(at, (first, last, owner));
    }

    /// Give the addresses `first..=last` to a peripheral as [`Self::claim`]
    /// does, as a part of it that is called `name`: one of several alike that
    /// it models together. A fault of an access there has that name.
    pub fn claim_part(
        &mut self,
        name: impl Into<String>,
        first: u32,
        last: u32,
        owner: PeripheralId,
    ) {
        self.claim(first, last, owner);
        self.parts.push((first, last, name.into()));
    }

    /// The name of the part at an address, if [`Self::claim_part`] gave it one.
    pub(crate) fn part(&self, addr: u32) -> Option<&str> {
        let part = self.parts.iter().find(|&&(first, last, _)| (first..=last).contains(&addr));
        part.map(|(.., name)| &name[..])
    }

    /// Give the address `addr` to several peripherals: a register of which each
    /// has some bits. Panics if it is taken, or without `owners`.
    ///
    /// Each of them gets every access to it, in the order of `owners`. A read
    /// gives what they answer, ORed, so each has to answer 0 in the bits that
    /// are not its own. None of them can answer later, as
    /// [`BusCx::defer`] has it.
    pub fn claim_shared(&mut self, addr: u32, owners: &[PeripheralId]) {
        let (&first, others) = owners.split_first().expect("a shared address has owners");
        self.claim(addr, addr, first);
        self.shared.push((addr, others.to_vec()));
    }

    /// The owners of an address after its first, where it has several.
    pub(crate) fn others(&self, addr: u32) -> &[PeripheralId] {
        let shared = self.shared.iter().find(|&&(shared, _)| shared == addr);
        shared.map_or(&[], |(_, others)| others)
    }

    /// The owner of an address, or the first of several.
    pub fn find(&self, addr: u32) -> Option<PeripheralId> {
        let after = self.ranges.partition_point(|&(start, _, _)| start <= addr);
        let &(_, last, owner) = self.ranges[..after].last()?;
        (addr <= last).then_some(owner)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::Rails;

    #[test]
    fn a_wrapped_peripheral_keeps_its_name_and_its_id() {
        struct Wrapped(Box<dyn Peripheral>);
        impl MemoryMapped for Wrapped {
            fn read(
                &mut self,
                addr: u32,
                size: Size,
                cx: &mut BusCx,
            ) -> Result<u32, PeripheralFault> {
                self.0.read(addr, size, cx)
            }

            fn write(
                &mut self,
                _: u32,
                _: Size,
                _: u32,
                _: &mut BusCx,
            ) -> Result<(), PeripheralFault> {
                Ok(())
            }
        }
        impl Peripheral for Wrapped {
            fn poll(&mut self, _: &mut BusCx) {}
        }
        let mut peripherals = Peripherals::new();
        let ids = ["A", "B", "C"].map(|name| peripherals.push(name, Byte(name.as_bytes()[0])));
        peripherals.wrap(ids[1], Wrapped);
        assert_eq!((peripherals.find("B"), peripherals.name(ids[1])), (Some(ids[1]), "B"));
        let (sim, clock, mut effects) = (crate::sim::Sim::new(), Clock::new(1), vec![]);
        let cx = &mut BusCx::new(1, sim.nets(), &clock, &mut effects);
        assert_eq!(
            ids.map(|id| peripherals.get_mut(id).read(0, Size::Byte, cx)),
            [65, 66, 67].map(Ok)
        );
        assert_eq!(peripherals.typed::<Byte>(ids[2]).0, 67);
        // A write to B goes to the wrapper, which ignores it.
        assert_eq!(peripherals.get_mut(ids[1]).write(0, Size::Byte, 0, cx), Ok(()));
        assert_eq!(peripherals.get_mut(ids[1]).read(0, Size::Byte, cx), Ok(66));
    }

    #[test]
    fn a_shared_address_belongs_to_all_its_owners() {
        let mut map = AddressMap::new();
        let (a, b, c) = (PeripheralId(0), PeripheralId(1), PeripheralId(2));
        map.claim(0x57, 0x57, a);
        map.claim_shared(0x58, &[a, b, c]);
        assert_eq!((map.find(0x58), map.others(0x58)), (Some(a), &[b, c][..]));
        assert_eq!((map.find(0x57), map.others(0x57)), (Some(a), &[][..]));
    }

    #[test]
    #[should_panic(expected = "0x58..=0x58 are already taken")]
    fn an_address_is_shared_only_if_it_is_free() {
        let mut map = AddressMap::new();
        map.claim(0x50, 0x5F, PeripheralId(0));
        map.claim_shared(0x58, &[PeripheralId(0), PeripheralId(1)]);
    }

    #[test]
    fn an_address_belongs_to_whoever_claimed_its_range() {
        let mut map = AddressMap::new();
        let (a, b, c) = (PeripheralId(0), PeripheralId(1), PeripheralId(2));
        map.claim(0x44, 0x48, a);
        map.claim(0x23, 0x25, b);
        map.claim(0x6E, 0x6E, a);
        map.claim(0x26, 0x28, c);
        for (addr, owner) in [
            (0x22, None),
            (0x23, Some(b)),
            (0x25, Some(b)),
            (0x26, Some(c)),
            (0x28, Some(c)),
            (0x29, None),
            (0x43, None),
            (0x44, Some(a)),
            (0x48, Some(a)),
            (0x49, None),
            (0x6E, Some(a)),
            (0x6F, None),
            (0xFFFF_FFFF, None),
        ] {
            assert_eq!(map.find(addr), owner, "{addr:#x}");
        }
    }

    #[test]
    #[should_panic(expected = "already taken")]
    fn overlapping_claims_are_refused() {
        let mut map = AddressMap::new();
        map.claim(0x10, 0x1F, PeripheralId(0));
        map.claim(0x1F, 0x20, PeripheralId(1));
    }

    #[test]
    #[should_panic(expected = "already taken")]
    fn a_claim_that_ends_where_another_starts_is_refused() {
        let mut map = AddressMap::new();
        map.claim(0x20, 0x2F, PeripheralId(0));
        map.claim(0x10, 0x20, PeripheralId(1));
    }

    /// A peripheral with one byte register, at every address, that does
    /// nothing else.
    struct Byte(u8);

    impl MemoryMapped for Byte {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(u32::from(self.0))
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.0 = value as u8;
            Ok(())
        }
    }

    impl Peripheral for Byte {
        fn poll(&mut self, _: &mut BusCx) {}
    }

    /// What a test's bus context is made from.
    fn bench() -> (Nets, Clock, Vec<Effect>) {
        (Nets::new(), Clock::new(1_000_000), Vec::new())
    }

    #[test]
    fn a_bit_write_changes_that_bit_alone() {
        let (nets, clock, mut effects) = bench();
        let cx = &mut BusCx::new(0, &nets, &clock, &mut effects);
        let mut byte = Byte(0b1010_0101);
        for (bit, value, after) in [
            (1, true, 0b1010_0111),
            (0, true, 0b1010_0111),
            (5, false, 0b1000_0111),
            (6, false, 0b1000_0111),
        ] {
            byte.bit_write(0, bit, value, cx).unwrap();
            assert_eq!(byte.0, after, "bit {bit} to {value}");
        }
    }

    /// A peripheral requests nothing and answers nothing ahead that it was
    /// not made to.
    #[test]
    fn a_peripheral_asks_for_nothing_by_default() {
        let (nets, clock, mut effects) = bench();
        let cx = &mut BusCx::new(0, &nets, &clock, &mut effects);
        let mut byte = Byte(0);
        assert_eq!(byte.interrupts(5), 0);
        assert!(!byte.reset_requested(cx));
        let unexpected = PeripheralFault::Unmodelled { what: "a signal from the core" };
        assert_eq!(byte.signal(Signal { number: 0, data: [0; 2] }, cx), Err(unexpected));
        let shared = ();
        assert_eq!(byte.peek(0, Size::Byte, &PeekCx::new(5, &shared)), None);
    }

    /// Polling one for a change of what the peripherals share is always
    /// right, so that is what a peripheral says unless it knows better.
    #[test]
    fn a_peripheral_is_polled_for_a_change_of_what_they_share_by_default() {
        assert!(Byte(0).polled_when_shared_changes());
    }

    #[test]
    fn peripherals_are_found_by_name() {
        let mut peripherals = Peripherals::new();
        assert!(peripherals.is_empty());
        peripherals.push("PORTA", Byte(0));
        let portb = peripherals.push("PORTB", Byte(0));
        assert!(!peripherals.is_empty());
        assert_eq!(peripherals.find("PORTB"), Some(portb));
        assert_eq!(peripherals.find("PORTC"), None);
    }

    #[test]
    fn a_bus_context_tells_the_time_of_its_cycle() {
        let (nets, clock, mut effects) = bench();
        let cx = BusCx::new(5, &nets, &clock, &mut effects);
        assert_eq!(cx.time(), Time::from_us(5));
    }

    #[test]
    fn a_bus_context_tells_the_last_reset_and_who_accesses() {
        let (nets, clock, mut effects) = bench();
        let cx = BusCx::new(5, &nets, &clock, &mut effects);
        assert_eq!(cx.last_reset(), None);
        assert!(!cx.outside());
        let cx = cx.with_last_reset(Some((Reset::Watchdog, 3))).from_outside();
        assert_eq!(cx.last_reset(), Some((Reset::Watchdog, 3)));
        assert!(cx.outside());
    }

    #[test]
    fn a_deferred_access_cannot_come_from_outside_the_core() {
        let (nets, clock, mut effects) = bench();
        let mut cx = BusCx::new(5, &nets, &clock, &mut effects);
        assert!(!cx.deferred());
        cx.defer().unwrap();
        assert!(cx.deferred());
        let mut outside = BusCx::new(5, &nets, &clock, &mut effects).from_outside();
        assert!(outside.defer().is_err());
        assert!(!outside.deferred());
    }

    #[test]
    fn a_reset_asked_for_on_the_bus_is_taken_once() {
        let (nets, clock, mut effects) = bench();
        let mut cx = BusCx::new(5, &nets, &clock, &mut effects);
        cx.hold_in_reset(Reset::External);
        assert_eq!(cx.reset_take(), Some(ResetRequest::Hold(Reset::External)));
        assert_eq!(cx.reset_take(), None);
        cx.reset_release();
        assert_eq!(cx.reset_take(), Some(ResetRequest::Release));
        cx.reset_release_from(0x7E00);
        assert_eq!(cx.reset_take(), Some(ResetRequest::ReleaseFrom(0x7E00)));
        cx.hold_in_reset_again(Reset::PowerOn);
        assert_eq!(cx.reset_take(), Some(ResetRequest::HoldAgain(Reset::PowerOn)));
    }

    #[test]
    fn a_finding_reported_on_the_bus_is_passed_on() {
        let (mut nets, clock, mut effects) = bench();
        let net = nets.add("RX");
        let finding = Finding::floating_input(net, Time::from_us(5), "a pin");
        BusCx::new(5, &nets, &clock, &mut effects).report(finding);
        assert_eq!(effects, [Effect::Finding(finding)]);
    }

    #[test]
    fn a_comparator_aimed_on_the_bus_is_aimed_at_the_time_being_processed() {
        let (mut nets, clock, mut effects) = bench();
        let (net, against) = (nets.add("AIN"), nets.add("VREF"));
        let crossing = nets.crossing_add_movable(net, against, 1.0, Time::ZERO);
        let volts = Voltage::from_mv(500);
        BusCx::new(5, &nets, &clock, &mut effects).crossing_aim(crossing, net, against, volts);
        let time = Time::from_us(5);
        assert_eq!(effects, [Effect::AimCrossing { crossing, net, against, volts, time }]);
    }

    #[test]
    fn an_input_disabled_on_the_bus_is_disabled_at_the_time_being_processed() {
        let (mut nets, clock, mut effects) = bench();
        let [vcc, gnd, net] = ["VCC", "GND", "PIN"].map(|name| nets.add(name));
        let input = nets.input_add_gated(net, Rails { vcc, gnd }, Vec::new(), Time::ZERO);
        BusCx::new(5, &nets, &clock, &mut effects).input_enable(input, false);
        let time = Time::from_us(5);
        assert_eq!(effects, [Effect::EnableInput { input, enabled: false, time }]);
    }

    #[test]
    fn an_input_switched_on_the_bus_is_switched_at_the_time_being_processed() {
        let (mut nets, clock, mut effects) = bench();
        let [vcc, gnd, net] = ["VCC", "GND", "PIN"].map(|name| nets.add(name));
        let sets = vec![Vec::new(), Vec::new()];
        let input = nets.input_add_switched(net, Rails { vcc, gnd }, sets, Time::ZERO);
        BusCx::new(5, &nets, &clock, &mut effects).input_switch(input, 1);
        let time = Time::from_us(5);
        assert_eq!(effects, [Effect::SwitchInput { input, position: 1, time }]);
    }
}
