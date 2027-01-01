//! ID 0: CLOCK, POWER and APPROTECT, which share one block of registers, with
//! one interrupt and one INTEN.
//!
//! 4413_417 v1.11 section 6.1.2 excepts them from the rule that only one of the
//! peripherals with the same ID can be used at a time.
//!
//! No document has the register at 0xE00. The workaround of nrfx's driver of
//! the SPIM for erratum 198 reads it, writes a bit for each slave of the RAM
//! that a buffer is in, and writes back what it read. It reads as 0, as on an
//! nRF52840-QIAA-D, and writes do nothing. What it reads after a write of
//! another value was not seen, and is a fault.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::NetId;

use crate::clock::{self, Clock};
use crate::interface::{Io, Model, Refused};
use crate::power::Power;

/// What the workaround for erratum 198 writes to.
const ERRATUM_198: u32 = 0xE00;

#[derive(Clone)]
pub(crate) struct ClockPower {
    clock: Clock,
    power: Power,
    /// The workaround for erratum 198 is in place.
    has_workaround: bool,
}

impl ClockPower {
    pub fn new(clock: Clock, power: Power) -> ClockPower {
        ClockPower { clock, power, has_workaround: false }
    }

    /// Have the power-fail comparator look at the supply.
    fn supply_compare(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.power.supply_compare(self.clock.is_hfxo_started(), io)
    }
}

/// Whether a reset by `cause` is one of the supply.
fn is_supply(cause: Reset) -> bool {
    !matches!(cause, Reset::External | Reset::Watchdog | Reset::Software | Reset::Standby)
}

impl Model for ClockPower {
    const HEARS_SLEEP: bool = true;

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match self.power.task(task) {
            Err(Refused::NoModel) => self.clock.task(task, io),
            done => done,
        }
    }

    fn detected(&mut self, io: &mut Io) {
        self.power.detected(io.bus);
    }

    fn compared(&mut self, io: &mut Io) {
        self.power.compared(io.bus);
    }

    fn sleep(&mut self, is_asleep: bool, io: &mut Io) -> Result<(), Refused> {
        self.power.sleep(is_asleep, io);
        self.supply_compare(io)
    }

    fn nets(&self, _: &BusCx) -> Vec<NetId> {
        self.power.nets()
    }

    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.power.vbus_detect(io)?;
        self.supply_compare(io)
    }

    fn next(&self, _: &Io) -> Option<u64> {
        self.clock.next().into_iter().chain(self.power.next()).min()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.power.step(io);
        self.clock.catch_up(io);
        Ok(())
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        if offset == ERRATUM_198 {
            return match self.has_workaround {
                false => Ok(0),
                true => Err(Refused::Undefined("a read of what erratum 198's workaround wrote")),
            };
        }
        match self.power.read(offset) {
            Err(Refused::NoModel) => self.clock.read(offset, io),
            read => read,
        }
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        if offset == ERRATUM_198 {
            self.has_workaround = value != 0;
            return Ok(());
        }
        match self.power.write(offset, value, io.bus) {
            Err(Refused::NoModel) => self.clock.write(offset, value),
            written => written.and_then(|()| self.supply_compare(io)),
        }
    }

    fn retained(cause: Reset) -> &'static [u32] {
        if is_supply(cause) { &[] } else { &clock::RETAINED }
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        self.has_workaround = false;
        self.clock.reset(&initial.clock, is_supply(cause), bus);
        self.power.reset(&initial.power, cause, bus);
    }
}
