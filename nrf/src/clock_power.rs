//! ID 0: CLOCK, POWER and APPROTECT, which share one block of registers, with
//! one interrupt and one INTEN.
//!
//! 4413_417 v1.11 section 6.1.2 excepts them from the rule that only one of the
//! peripherals with the same ID can be used at a time.

use microsim_core::chip::oscillator::Pins;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::first;

use crate::clock::{self, Clock};
use crate::interface::{Block, Io, Model, Refused};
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

impl Model for ClockPower {
    fn silent() -> Vec<u32> {
        [&clock::SILENT[..], &power::SILENT].concat()
    }

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match self.power.task(task) {
            Err(Refused::NoModel) => self.clock.task(task, io),
            done => done,
        }
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        match self.power.read(offset) {
            Err(Refused::NoModel) => self.clock.read(offset, io),
            read => read,
        }
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match self.power.write(offset, value) {
            Err(Refused::NoModel) => self.clock.write(offset, value, io),
            written => written,
        }
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let supply = !matches!(cause, Reset::External | Reset::Watchdog | Reset::Software);
        self.clock.reset(&initial.clock, supply);
        self.power.reset(cause);
    }
}

/// Generate the events of the oscillators as they start.
pub(crate) async fn run(cx: Cx<Block<ClockPower>>) {
    loop {
        cx.access(|block, bus| {
            block.drive(bus, |model, io| {
                model.clock.catch_up(io);
                Ok(())
            });
        });
        match cx.regs(|block| block.model.clock.next()) {
            Some(cycle) => drop(first([cx.until(cycle), cx.written()]).await),
            None => cx.written().await,
        }
    }
}
