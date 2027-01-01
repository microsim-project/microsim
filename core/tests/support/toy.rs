//! A CPU core for testing what a `Machine` does with any core: it follows a
//! list of steps, and notes when it took each.

use std::collections::BTreeMap;

use microsim_core::Lines;
use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, Memory, Request, SecondCore, SharedState, Step,
    SupplyPin, Wiring,
};
use microsim_core::fault::ComponentFault;
use microsim_core::peripheral::{AddressMap, Peripherals, Signal, Size};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Rate};
use microsim_loader::{LoadError, Segment};

/// One step of the core.
#[derive(Clone, Copy, Debug)]
pub enum Op {
    /// An instruction of this many cycles that keeps to the core.
    Run(u64),
    /// Read a word from a register, in an instruction of 1 cycle.
    Read(u32),
    /// Write 1 to a register, in an instruction of 1 cycle.
    Write(u32),
    /// Reach memory this many times, once in each cycle, and let the other core
    /// go first where it has something to do.
    Move(u64),
    /// Send the chip's other core an event, in an instruction of 1 cycle.
    SendEvent,
    /// Go round a loop of this many cycles that changes nothing, until an
    /// interrupt is requested.
    Spin(u64),
    /// Sleep for this many cycles, until a timer of the core's own.
    Sleep(u64),
    /// Tell the chip of a sleep mode, or of waking with `None`, in an
    /// instruction of 1 cycle.
    Mode(Option<u32>),
    /// Ask the chip for a reset, as firmware can. Only the first time: once
    /// the core starts again, it goes past this.
    RequestReset,
}

/// The sleep mode of [`Op::Mode`] that stops the chip's clock.
pub const CLOCK_STOPPED: u32 = 1;

/// What [`Op::RequestReset`] says the core was asked to do.
pub const RESET_REQUEST: &str = "a test's reset request";

/// A vector table that the core cannot start with.
pub const NO_TABLE: u32 = 0xFFFF_FF00;

/// What the core did, and at which cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Done {
    /// A read, and what it read.
    Read(u32),
    /// The end of a [`Op::Spin`], with the interrupt requests that ended it.
    Spun(u64),
    /// The end of a [`Op::Sleep`].
    Woke,
    /// The chip told the core to start from this address.
    Started(u32),
    /// A peripheral let the core out of reset with its vector table here.
    ResetWith(u32),
    /// An event that a peripheral, or the other core, sent.
    Event,
    /// A peripheral told the core the signal with this number.
    Signal(u32),
    /// Memory was reached.
    Moved,
}

/// What a chip with this core is built from.
pub struct Config {
    /// The rate of the chip's clock.
    pub rate: Rate,
    pub ops: Vec<Op>,
    /// The second core, if the chip has one.
    pub second: Option<Second>,
    pub peripherals: Build,
    /// What the peripherals share.
    pub shared: SharedState,
    /// The nets of the chip's pins, by name.
    pub pins: BTreeMap<String, NetId>,
    /// The supply pins of the chip's package.
    pub supplies: Vec<SupplyPin>,
    /// Sets up the chip once it is built, such as its clock domains.
    pub setup: Setup,
}

/// The second core of a chip.
pub struct Second {
    pub ops: Vec<Op>,
    pub is: SecondCore,
}

/// Returns the chip's peripherals and where they are on the bus.
pub type Build = Box<dyn FnOnce(&mut Builder) -> (Peripherals, AddressMap)>;

/// Sets up a chip once it is built.
pub type Setup = Box<dyn FnOnce(&mut Chip)>;

/// Leaves the chip as it is built.
pub fn as_built() -> Setup {
    Box::new(|_| {})
}

/// The core.
pub struct Toy {
    ops: Vec<Op>,
    /// The next op.
    next: usize,
    cycle: u64,
    /// The cycle that a [`Op::Sleep`] sleeps until.
    until: Option<u64>,
    /// The core has asked for a reset: a reset does not forget it.
    requested: bool,
    /// How many times a [`Op::Move`] has reached memory.
    moved: u64,
    /// The core has sent an event.
    sent: bool,
    /// What the core did, with the cycle at which it was over.
    pub done: Vec<(u64, Done)>,
}

impl Core for Toy {
    type Memory = NoMemory;
    type Config = Config;

    fn supplies(config: &Config) -> Vec<SupplyPin> {
        config.supplies.clone()
    }

    fn stops_clock(mode: u32) -> bool {
        mode == CLOCK_STOPPED
    }

    fn build(sim: &mut Builder, config: Config, _: Wiring) -> Result<Machine<Self>, BuildError> {
        let (peripherals, map) = (config.peripherals)(sim);
        let mut chip = Chip::new(Io::new(peripherals, map), config.rate).with_shared(config.shared);
        (config.setup)(&mut chip);
        let core = |ops| Toy {
            ops,
            next: 0,
            cycle: 0,
            until: None,
            requested: false,
            moved: 0,
            sent: false,
            done: Vec::new(),
        };
        let machine = Machine::new("toy", core(config.ops), NoMemory, chip, config.pins);
        Ok(match config.second {
            Some(Second { ops, is }) => machine.with_second_core(core(ops), is),
            None => machine,
        })
    }

    fn now(&self) -> u64 {
        self.cycle
    }

    fn reset(&mut self, _: &mut NoMemory) {
        self.next = 0;
        self.until = None;
        self.moved = 0;
    }

    /// There is no memory at [`NO_TABLE`].
    fn reset_with(&mut self, table: u32, mem: &mut NoMemory) -> Result<(), ComponentFault> {
        if table == NO_TABLE {
            return Err(ComponentFault::BadDataAddress { addr: table });
        }
        self.reset(mem);
        self.done.push((self.cycle, Done::ResetWith(table)));
        Ok(())
    }

    /// Take the next step. Once the list is done, the core sleeps for good.
    fn advance(
        &mut self,
        lines: &Lines,
        _: &mut NoMemory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        let Some(&op) = self.ops.get(self.next) else { return Ok(Step::Idle(1)) };
        match op {
            Op::Run(cycles) => {
                self.cycle += cycles;
                self.next += 1;
                Ok(Step::Running)
            }
            Op::Read(addr) => {
                Ok(Step::Waiting(self.cycle, Request::Access(IoAccess::Read(addr, Size::Word))))
            }
            Op::Write(addr) => {
                let write = IoAccess::Write(addr, Size::Word, 1);
                Ok(Step::Waiting(self.cycle + 1, Request::Access(write)))
            }
            Op::Move(times) => Ok(self.move_on(times, chip.alone_until())),
            Op::SendEvent => {
                self.sent = true;
                self.cycle += 1;
                self.next += 1;
                Ok(Step::Running)
            }
            Op::Mode(mode) => Ok(Step::Waiting(self.cycle, Request::Sleep(mode))),
            Op::RequestReset if self.requested => {
                self.next += 1;
                Ok(Step::Running)
            }
            Op::RequestReset => {
                self.requested = true;
                Ok(Step::Waiting(self.cycle, Request::Reset(RESET_REQUEST)))
            }
            Op::Spin(_) if !lines.is_empty() => {
                self.done.push((self.cycle, Done::Spun(lines.low())));
                self.next += 1;
                Ok(Step::Running)
            }
            Op::Spin(period) => {
                self.cycle += period;
                Ok(Step::Idle(period))
            }
            Op::Sleep(cycles) => {
                let until = *self.until.get_or_insert(self.cycle + cycles);
                if self.cycle < until {
                    return Ok(Step::Idle(1));
                }
                self.until = None;
                self.done.push((self.cycle, Done::Woke));
                self.next += 1;
                Ok(Step::Running)
            }
        }
    }

    /// Finish an access: the instruction takes one cycle.
    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        _: &mut NoMemory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        let value = answer?;
        if let Op::Move(times) = self.ops[self.next] {
            self.done.push((self.cycle + self.moved, Done::Moved));
            self.moved += 1;
            return Ok(self.move_on(times, chip.alone_until()));
        }
        if let Op::Read(_) = self.ops[self.next] {
            self.done.push((self.cycle, Done::Read(value)));
        }
        self.next += 1;
        self.cycle += 1;
        Ok(Step::Running)
    }

    fn event_receive(&mut self) {
        self.done.push((self.cycle, Done::Event));
    }

    fn signal(&mut self, signal: Signal) {
        self.done.push((self.cycle, Done::Signal(signal.number)));
    }

    fn event_sent_take(&mut self) -> bool {
        std::mem::take(&mut self.sent)
    }

    fn start_from(&mut self, address: u32) {
        self.done.push((self.cycle, Done::Started(address)));
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        matches!(self.ops.get(self.next), Some(Op::Spin(_))) && !lines.is_empty()
    }

    fn next_event(&self) -> Option<u64> {
        self.until
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cycle = self.cycle.max(cycle);
    }
}

impl Toy {
    /// Carry on with a [`Op::Move`], alone until the cycle `alone`.
    fn move_on(&mut self, times: u64, alone: u64) -> Step {
        while self.moved < times {
            let cycle = self.cycle + self.moved;
            if cycle > alone {
                return Step::Paused(cycle);
            }
            self.done.push((cycle, Done::Moved));
            self.moved += 1;
        }
        self.cycle += times;
        self.moved = 0;
        self.next += 1;
        Step::Running
    }
}

/// No memory: every access goes to the peripherals.
pub struct NoMemory;

impl Memory for NoMemory {
    /// Takes no firmware: there is nowhere to put it.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        match segments.iter().find(|segment| !segment.data.is_empty()) {
            Some(segment) => {
                Err(LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() })
            }
            None => Ok(()),
        }
    }

    fn power_off(&mut self) {}

    fn debug_read(&self, _: u32, _: Size) -> Option<u32> {
        None
    }

    fn debug_write(&mut self, _: u32, _: Size, _: u32) -> Option<Result<(), ComponentFault>> {
        None
    }
}
