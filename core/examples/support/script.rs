//! A CPU core that stands in for firmware in the examples: it makes a list of
//! register accesses, one after the other.
//!
//! A real core executes instructions from memory. This one has no memory: it
//! only shows a chip's peripherals being used, as firmware would.

use std::collections::BTreeMap;

use microsim_core::Lines;
use microsim_core::chip::{
    BuildError, Chip, Core, Io, IoAccess, Machine, Memory, Request, Step, Wiring,
};
use microsim_core::fault::ComponentFault;
use microsim_core::peripheral::{AddressMap, Peripherals, Size};
use microsim_core::sim::Builder;
use microsim_core::sim::net::NetId;
use microsim_loader::{LoadError, Segment};

/// One thing the script does.
#[derive(Clone, Copy, Debug)]
pub enum Op {
    /// Write a word to a register.
    Write(u32, u32),
    /// Read a word from a register, which the core keeps in
    /// [`Script::reads`].
    Read(u32),
    /// Do nothing for this many cycles.
    Wait(u64),
}

/// What a chip with a script core is built from.
pub struct Config {
    /// The chip's clock, in hertz.
    pub hz: u64,
    pub ops: Vec<Op>,
    pub peripherals: Build,
}

/// Adds the chip's pins to the simulation, and returns its peripherals, where
/// they are on the bus, and the pins by name.
pub type Build = Box<dyn FnOnce(&mut Builder) -> (Peripherals, AddressMap, Pins)>;

/// A chip's pins, by name.
pub type Pins = BTreeMap<String, NetId>;

/// The core.
pub struct Script {
    ops: Vec<Op>,
    /// The next op.
    next: usize,
    /// Cycles since power-on.
    cycle: u64,
    /// The cycle a [`Op::Wait`] waits for.
    until: Option<u64>,
    /// What each [`Op::Read`] read, with the cycle it read at.
    pub reads: Vec<(u64, u32)>,
}

impl Core for Script {
    type Memory = NoMemory;
    type Config = Config;

    fn build(sim: &mut Builder, config: Config, _: Wiring) -> Result<Machine<Self>, BuildError> {
        let (peripherals, map, pins) = (config.peripherals)(sim);
        let chip = Chip::new(Io::new(peripherals, map), config.hz);
        let core = Script { ops: config.ops, next: 0, cycle: 0, until: None, reads: Vec::new() };
        Ok(Machine::new("script", core, NoMemory, chip, pins))
    }

    fn now(&self) -> u64 {
        self.cycle
    }

    fn reset(&mut self, _: &mut NoMemory) {
        self.next = 0;
        self.until = None;
    }

    /// Ask for the next access, or wait. Once the script is done, the core
    /// sleeps for good.
    fn advance(&mut self, _: &Lines, _: &mut NoMemory, _: &Chip) -> Result<Step, ComponentFault> {
        if self.until.is_some_and(|until| self.cycle < until) {
            return Ok(Step::Idle(1));
        }
        self.until = None;
        let access = match self.ops.get(self.next) {
            Some(&Op::Write(addr, value)) => IoAccess::Write(addr, Size::Word, value),
            Some(&Op::Read(addr)) => IoAccess::Read(addr, Size::Word),
            Some(&Op::Wait(cycles)) => {
                self.until = Some(self.cycle + cycles);
                self.next += 1;
                return Ok(Step::Idle(1));
            }
            None => return Ok(Step::Idle(1)),
        };
        Ok(Step::Waiting(self.cycle, Request::Access(access)))
    }

    /// Finish an access, which takes one cycle.
    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        _: &mut NoMemory,
        _: &Chip,
    ) -> Result<Step, ComponentFault> {
        let value = answer?;
        if let Op::Read(_) = self.ops[self.next] {
            self.reads.push((self.cycle, value));
        }
        self.next += 1;
        self.cycle += 1;
        Ok(Step::Running)
    }

    fn has_work(&mut self, _: &Lines) -> bool {
        false
    }

    fn next_event(&self) -> Option<u64> {
        self.until
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cycle = self.cycle.max(cycle);
    }
}

/// No memory: every access goes to the peripherals.
pub struct NoMemory;

impl Memory for NoMemory {
    fn load(&mut self, _: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        Ok(())
    }

    fn power_off(&mut self) {}

    fn debug_read(&self, _: u32, _: Size) -> Option<u32> {
        None
    }

    fn debug_write(&mut self, _: u32, _: Size, _: u32) -> Option<Result<(), ComponentFault>> {
        None
    }
}
