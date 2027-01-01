//! APB_CTRL, which the manual also calls SYSCON: the power and the clocks of
//! the memories, and the random number generator, whose register is among its
//! own. TRM 1.4 section 16.3.1.1.
//!
//! The clock gates of the memories and what Light-sleep does to them keep what
//! is written and do nothing, as an access takes the same time with any.
//!
//! # Not modelled
//!
//! A fault: memory in the retention state, and every other register. The
//! manual does not have most of them.

use microsim_core::peripheral::{BusCx, Reset};

use crate::block::{Model, READ_ONLY, Refused};
use crate::random::Random;
use crate::registers::Registers;

/// The manual does not have it. Espressif's SVD has a divider in it, as
/// SYSTEM_SYSCLK_CONF_REG has.
const SYSCLK_CONF: u32 = 0x00;
/// The power of the radio's memories. The manual does not have it either.
const FRONT_END_MEM_PD: u32 = 0x9C;
/// SYSCON_CLKGATE_FORCE_ON_REG (register 16.21).
const CLKGATE_FORCE_ON: u32 = 0xA4;
/// SYSCON_MEM_POWER_DOWN_REG (register 16.22).
const MEM_POWER_DOWN: u32 = 0xA8;
/// SYSCON_MEM_POWER_UP_REG (register 16.23).
const MEM_POWER_UP: u32 = 0xAC;
/// RNG_DATA_REG (register 24.1).
const RND_DATA: u32 = 0xB0;

#[derive(Clone)]
pub(crate) struct ApbCtrl {
    registers: Registers,
    random: Random,
}

impl ApbCtrl {
    pub fn new(registers: Registers, random: Random) -> ApbCtrl {
        ApbCtrl { registers, random }
    }
}

impl Model for ApbCtrl {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            RND_DATA => Ok(self.random.next()),
            SYSCLK_CONF | FRONT_END_MEM_PD | CLKGATE_FORCE_ON | MEM_POWER_DOWN | MEM_POWER_UP => {
                self.registers.get(offset)
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            RND_DATA => Err(READ_ONLY),
            // esp-hal clears the divider, which is 1 after a reset, and the
            // CPU runs on at the frequency of SYSTEM_SYSCLK_CONF_REG.
            SYSCLK_CONF if value <= 1 => self.registers.set(offset, value),
            SYSCLK_CONF => Err(Refused::Unmodelled("a divider in APB_CTRL's SYSCLK_CONF")),
            MEM_POWER_DOWN if value & 0x3F != 0 => {
                Err(Refused::Unmodelled("memory in the retention state"))
            }
            FRONT_END_MEM_PD | CLKGATE_FORCE_ON | MEM_POWER_DOWN | MEM_POWER_UP => {
                self.registers.set(offset, value & 0x3F)
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// The random numbers go on.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.registers.clone_from(&initial.registers);
    }
}
