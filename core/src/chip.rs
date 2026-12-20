//! A microcontroller as a device in a [`Sim`](crate::sim::Sim): a CPU
//! core, its memory, and the peripherals around it, whatever the core.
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
use crate::finding::FindingKind;
use crate::peripheral::{BusCx, PeekCx, Reset, ResetRequest, Size};
use crate::sim::net::NetId;
use crate::sim::{Builder, Clock, DeviceCx, Time};

mod io;
mod machine;
mod standalone;

use io::{Also, Performed};
pub use io::{Io, IoAccess};
pub use machine::{Machine, MachineBuilder, Wiring};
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
        let (mut frequency, mut changes) = (frequency, 0);
        while let Some(change) = frequency.take() {
            changes += 1;
            assert!(changes <= 100, "peripherals keep changing the clock at cycle {cycle}");
            self.clock.change(change);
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
            frequency = again.frequency;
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
    /// The chip was given no rails to power it. `reference` names it on
    /// the board, such as "U1".
    NoRails { reference: String },
    /// The chip's memory does not take the firmware it was to be built
    /// with.
    Load(LoadError),
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            BuildError::NoSuchPin(error) => error.fmt(f),
            BuildError::Config { chip, why } => write!(f, "cannot build the {chip}: {why}"),
            BuildError::NoRails { reference } => {
                write!(f, "cannot build {reference}: it has no rails")
            }
            BuildError::Load(error) => write!(f, "cannot load the firmware: {error}"),
        }
    }
}

impl std::error::Error for BuildError {}

impl From<LoadError> for BuildError {
    fn from(error: LoadError) -> Self {
        BuildError::Load(error)
    }
}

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

#[cfg(test)]
mod tests;
