//! ID 0: CLOCK, POWER and APPROTECT, which share one block of registers, with
//! one interrupt and one INTEN.
//!
//! 4413_417 v1.11 section 6.1.2 excepts them from the rule that only one of the
//! peripherals with the same ID can be used at a time.

use microsim_core::chip::oscillator::Pins;
use microsim_core::peripheral::{BusCx, Reset};

use crate::clock::{self, Clock};
use crate::interface::{Io, Model, Refused};
use crate::power::{self, Power};

#[derive(Clone)]
pub(crate) struct ClockPower {
    clock: Clock,
    power: Power,
}

impl ClockPower {
    /// With XC1 and XC2 on `hfxo`, and XL1 and XL2 on `lfxo`.
    pub fn new(hfxo: Pins, lfxo: Pins) -> ClockPower {
        ClockPower { clock: Clock::new(hfxo, lfxo), power: Power::new() }
    }
}

/// Whether a reset by `cause` is one of the supply.
fn is_supply(cause: Reset) -> bool {
    !matches!(cause, Reset::External | Reset::Watchdog | Reset::Software)
}

impl Model for ClockPower {
    fn silent() -> Vec<u32> {
        power::SILENT.to_vec()
    }

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match self.power.task(task) {
            Err(Refused::NoModel) => self.clock.task(task, io),
            done => done,
        }
    }

    fn next(&self, _: &Io) -> Option<u64> {
        self.clock.next()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.clock.catch_up(io);
        Ok(())
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        match self.power.read(offset) {
            Err(Refused::NoModel) => self.clock.read(offset, io),
            read => read,
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        match self.power.write(offset, value) {
            Err(Refused::NoModel) => self.clock.write(offset, value),
            written => written,
        }
    }

    fn retained(cause: Reset) -> &'static [u32] {
        if is_supply(cause) { &[] } else { &clock::RETAINED }
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        self.clock.reset(&initial.clock, is_supply(cause), bus);
        self.power.reset(cause);
    }
}
