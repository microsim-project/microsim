//! The end of the flash, which has the protected flash region.
//!
//! NXP's area of it is "Reserved for NXP internal use only" (UM11126 rev 2.8
//! section 10.2), but the power library of NXP's SDK reads the chip's trims
//! there. Bit 0 of a trim says that it is valid, and the library takes those of
//! an average chip in place of one that is not. The chip here has none of the
//! trims that `POWER_SetVoltageForFreq` reads. All else is a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::SECURE;

/// The words of the trims, from `fsl_power.c` of the SDK: those of the DC-DC
/// converter and the frequencies of two ring oscillators.
const TRIMS: [u32; 8] = [
    0x9_FCD8, 0x9_FCDC, 0x9_FCE0, 0x9_FCE4, 0x9_FCE8, 0x9_FCEC, // DC-DC converter
    0x9_FD30, 0x9_FD40, // ring oscillators
];

const FAULT: PeripheralFault =
    PeripheralFault::Unmodelled { what: "the end of the flash, with the protected flash region," };

pub(crate) struct Pfr;

impl MemoryMapped for Pfr {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match size {
            Size::Word if TRIMS.contains(&(addr & !SECURE)) => Ok(0),
            _ => Err(FAULT),
        }
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(FAULT)
    }
}

impl Peripheral for Pfr {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
