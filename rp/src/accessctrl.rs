//! The RP2350's ACCESSCTRL, which filters accesses on the bus: RP2350
//! datasheet section 10.6.
//!
//! It is as after reset, and stays so. Only CFGRESET has a model, with which
//! the boot ROM makes sure of that. A write "with the upper 16 bits not equal
//! to 0xacce" returns a bus fault.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const CFGRESET: u32 = 0x08;
/// "All ACCESSCTRL registers, except GPIO_NSMASK0 and GPIO_NSMASK1, require"
/// the password.
const GPIO_NSMASK0: u32 = 0x0C;
const GPIO_NSMASK1: u32 = 0x10;

const PASSWORD: u32 = 0xACCE;

/// The register the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "CFGRESET", offset: CFGRESET, reset: Some(0) }];

pub(crate) struct Accessctrl;

impl Block for Accessctrl {
    fn password_check(&mut self, offset: u32, data: u32) -> Result<bool, Refused> {
        match matches!(offset, GPIO_NSMASK0 | GPIO_NSMASK1) || data >> 16 == PASSWORD {
            true => Ok(true),
            false => Err(Refused::BusError),
        }
    }

    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        // It clears itself (type SC in table 947).
        if offset == CFGRESET { Ok(0) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset == CFGRESET { Ok(()) } else { Err(Refused::NoModel) }
    }

    /// RESETS has no reset for it.
    fn reset(&mut self) {}
}
