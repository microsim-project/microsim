//! The sigma-delta modulators (GPIO_SD). TRM 1.4 section 5.9.
//!
//! They have no model but for the clock of their registers, which esp-hal turns
//! off as it starts. Any other register is a fault.

use microsim_core::peripheral::BusCx;

use crate::block::{Model, Refused};

/// GPIOSD_SIGMADELTA_CG_REG (register 5.24), and its GPIOSD_CLK_EN.
const SIGMADELTA_CG: u32 = 0x20;
const CLK_EN: u32 = 1 << 31;

#[derive(Clone)]
pub(crate) struct SigmaDelta {
    clock_gate: u32,
}

impl SigmaDelta {
    pub fn new() -> SigmaDelta {
        SigmaDelta { clock_gate: 0 }
    }
}

impl Model for SigmaDelta {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset == SIGMADELTA_CG { Ok(self.clock_gate) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset != SIGMADELTA_CG {
            return Err(Refused::NoModel);
        }
        self.clock_gate = value & CLK_EN;
        Ok(())
    }
}
