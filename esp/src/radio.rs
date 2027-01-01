//! The power of parts of the radio, in the registers BBPD_CTRL of BB,
//! NRXPD_CTRL of NRX, GEN_CTRL of FE and TX_INTERP_CTRL of FE2.
//!
//! The manual has none of them, and the radio itself has no model. ESP-IDF's
//! `rtc_sleep_pu` and esp-hal clear the bits that force these parts on at every
//! start, so that they lose their power in sleep. The bits keep what is
//! written and do nothing. Any other bit or register is a fault.

use microsim_core::peripheral::BusCx;

use crate::block::{Model, Refused};

#[derive(Clone)]
pub(crate) struct Radio {
    /// The offset of the register.
    offset: u32,
    /// Its bits that force a part on or off.
    bits: u32,
    value: u32,
}

impl Radio {
    /// The part of the radio called `name`, if it has such a register. The bits
    /// are those of ESP-IDF v5.5.2's `bb_reg.h`, `nrx_reg.h` and `fe_reg.h`.
    pub fn new(name: &str) -> Option<Radio> {
        let (offset, bits) = match name {
            "BB" => (0x54, 0xF),
            "NRX" => (0xD4, 0xFF),
            "FE" => (0x90, 3 << 4),
            "FE2" => (0xF0, 3 << 9),
            _ => return None,
        };
        Some(Radio { offset, bits, value: 0 })
    }
}

impl Model for Radio {
    /// esp-hal writes single bytes of two of the registers.
    // TODO: measure on hardware whether the chip takes that, and what the
    // registers hold after a reset.
    const TAKES_NARROW_WRITES: bool = true;

    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset == self.offset { Ok(self.value) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset != self.offset {
            return Err(Refused::NoModel);
        }
        if value & !self.bits != 0 {
            return Err(Refused::Unmodelled("the radio"));
        }
        self.value = value;
        Ok(())
    }
}
