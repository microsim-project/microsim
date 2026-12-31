//! The reset controller: what reset the chip, and the software reset.
//! DS40002204A chapter 12.
//!
//! How long a reset lasts is in [`crate::reset`]. UPDI's reset is not modelled.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};

use super::description::ModelledRegister;

const RSTFR: u32 = 0;
/// SWRR, whose bit SWRE CCP protects.
pub const SWRR: u16 = 1;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RSTFR", offset: RSTFR, reset: None },
    ModelledRegister { name: "SWRR", offset: SWRR as u32, reset: Some(0) },
];

/// The flags of RSTFR. Section 12.5.1.
const FLAGS: u8 = 0x3F;
const SWRF: u8 = 1 << 4;
const WDRF: u8 = 1 << 3;
const EXTRF: u8 = 1 << 2;
const BORF: u8 = 1 << 1;
const PORF: u8 = 1 << 0;

/// SWRE. Section 12.5.2.
const SWRE: u8 = 1 << 0;

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    flags: u8,
    /// The chip has run since its power-on reset. Section 12.5.1: "No other
    /// flags can be set before a full system boot is run after the POR."
    booted: bool,
}

/// The reset controller at `base`, as after power-on.
pub fn new(base: u16) -> Async<Regs> {
    Async::new(Regs { base: base.into(), flags: PORF, booted: false }, |cx| async move {
        cx.running().await;
        cx.regs(|regs| regs.booted = true);
    })
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        // SWRR reads as 0.
        Ok(if addr == self.base + RSTFR { self.flags.into() } else { 0 })
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        if addr == self.base + RSTFR {
            self.flags &= !(value & FLAGS);
        } else if value & SWRE != 0 {
            cx.hold_in_reset(Reset::Software);
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// The flags that are set stay until firmware clears them or the chip
    /// powers on.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let flag = match cause {
            Reset::PowerOn => return self.clone_from(initial),
            Reset::External => EXTRF,
            Reset::Software => SWRF,
            Reset::Watchdog => WDRF,
            Reset::BrownOut => BORF,
            _ => {
                return cx.fault(PeripheralFault::Unmodelled {
                    what: "a reset by a cause that a tinyAVR does not have",
                });
            }
        };
        if self.booted {
            self.flags |= flag;
        }
    }
}
