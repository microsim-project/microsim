//! The reset status register, RST_SR. RM0016 rev 14, section 8.4.
//!
//! Each internal reset source but POR and BOR has a flag in RST_SR, which
//! the reset sets and firmware clears by writing 1 (section 8.3). The flags
//! are kept through the resets after power-on, as they "are used to
//! identify the last reset source". A reset on NRST has no flag, and leaves
//! them as they are.
//!
//! Three internal resets are modelled. For the illegal opcode reset (section
//! 8.3.5), the core asks the chip for a reset, RST takes the request, and the
//! reset sets ILLOPF. The independent watchdog's reset, a watchdog reset,
//! sets IWDGF (see [`crate::iwdg`]). The window watchdog's reset, which is
//! also the software reset (section 8.3.3), sets WWDGF (see
//! [`crate::wwdg`]). See [`crate::reset`] for how long the chip stays in
//! reset. The SWIM and EMC resets are not modelled, and their flags stay
//! clear.
//!
//! Not settled: the datasheets give RST_SR's reset value as 0xXX, which
//! "Depends on the previous reset source" (DS6120 rev 15 table 8 note 1).
//! The model takes it that a power-on reset, which has no flag, clears them
//! all, and that the reserved bits 7:5 read as 0.
//!
//! The register only holds flags: nothing happens over time.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::description::ModelledRegister;

/// The registers the model implements. RM0016 rev 14, table 13. SR's value
/// after reset depends on the reset.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "SR", offset: 0, reset: None }];

/// ILLOPF, the illegal opcode reset's flag. Section 8.4.1.
pub const ILLOPF: u8 = 1 << 2;

/// IWDGF, the independent watchdog's flag. Section 8.4.1.
pub const IWDGF: u8 = 1 << 1;

/// WWDGF, the window watchdog's flag. Section 8.4.1.
pub const WWDGF: u8 = 1 << 0;

/// EMCF, SWIMF, ILLOPF, IWDGF and WWDGF: the flags, which are rc_w1.
/// Section 8.4.1.
const FLAGS: u8 = 0b1_1111;

/// The reset status register.
#[derive(Clone, Debug)]
pub struct Rst {
    base: u32,
    sr: u8,
    /// The flag of the internal reset that RST asked the chip for, which the
    /// reset sets.
    pending: u8,
}

impl Rst {
    /// The register at `base`, as after power-on.
    pub fn new(base: u32) -> Rst {
        Rst { base, sr: 0, pending: 0 }
    }

    /// Check an access, which has to be a byte of RST_SR.
    fn check(&self, addr: u32, size: Size) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to RST_SR wider than a byte",
            });
        }
        if addr != self.base {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        Ok(())
    }
}

impl MemoryMapped for Rst {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(addr, size)?;
        Ok(self.sr.into())
    }

    /// Writing 1 to a flag clears it. The reserved bits are read-only.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(addr, size)?;
        self.sr &= !(value as u8 & FLAGS);
        Ok(())
    }
}

impl Peripheral for Rst {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Power-on clears the flags, NRST keeps them, the watchdogs set IWDGF
    /// and WWDGF, and an internal reset that RST asked for sets its flag.
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        match cause {
            Reset::PowerOn => self.sr = 0,
            Reset::External => {}
            Reset::Software if self.pending != 0 => self.sr |= std::mem::take(&mut self.pending),
            Reset::Software => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a software reset that RST did not ask for",
                });
            }
            Reset::Watchdog => self.sr |= IWDGF,
            Reset::WindowWatchdog => self.sr |= WWDGF,
            Reset::OptionBytes => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset to load the option bytes, which an STM8 does not have",
                });
            }
            Reset::Standby | Reset::Shutdown => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a Standby or Shutdown mode, which an STM8 does not have",
                });
            }
            Reset::BrownOut => {
                return Err(PeripheralFault::Unmodelled { what: "a reset by a low supply" });
            }
            Reset::SoftwareBrownout | Reset::SoftwarePowerOn => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a software brownout or power-on reset, which an STM8 cannot have",
                });
            }
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reset by a cause that an STM8 does not have",
                });
            }
        }
        Ok(())
    }

    /// The core asks for a reset only when it meets an illegal opcode.
    /// RM0016 rev 14 section 8.3.5.
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.pending = ILLOPF;
        cx.hold_in_reset(Reset::Software);
        true
    }
}

#[cfg(test)]
mod tests;
