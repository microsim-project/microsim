//! The bit-band aliases of the Cortex-M4 (100166 0001-04 section 3.7, PM0214
//! rev 10 section 2.2.5).
//!
//! Each word of the 32 MB from 0x2200_0000 stands for a bit of the first 1 MB
//! of the SRAM region, and each word of those from 0x4200_0000 for one of the
//! first 1 MB of the Peripheral region. A load gives the bit, and a store is a
//! read and a write that nothing gets between.
//!
//! "The bit band transfer size matches the transfer size of the instruction
//! making the bit band access", as PM0214 says. 100166 0001-04 section 3.7.1
//! has "the read byte", which would fault at a peripheral that takes only
//! words, where ST's own firmware uses the alias.

use super::{Cpu, PC, Thumb2, Trap};
use crate::thumb2::memory::Access;

/// Whether `addr` is in a bit-band alias.
pub(in crate::v7m) fn alias(addr: u32) -> bool {
    matches!(addr, 0x2200_0000..=0x23FF_FFFF | 0x4200_0000..=0x43FF_FFFF)
}

impl Cpu {
    /// `access` as the system bus gets it: a load or store of a bit if it
    /// goes to a bit-band alias.
    #[inline]
    pub(super) fn bit_banded(&self, access: Access) -> Result<Access, Trap> {
        let (first, last) = access.range();
        if !alias(first) && !alias(last) {
            return Ok(access);
        }
        self.to_bit(access)
    }

    #[cold]
    fn to_bit(&self, access: Access) -> Result<Access, Trap> {
        let (reg, addr, size, set, then) = match access {
            Access::Load { reg, addr, size, then, .. } if reg != PC => {
                (Some(reg), addr, size, false, then)
            }
            Access::Store { addr, size, value, then, .. } => {
                (None, addr, size, value & 1 != 0, then)
            }
            _ => {
                return Err(self.unsupported(
                    "an access to a bit-band alias other than a load or store of one register",
                ));
            }
        };
        // No document says what the words' other bytes and halfwords do.
        if !addr.is_multiple_of(4) {
            return Err(self.unsupported("an access to a bit-band alias that is not at a word"));
        }
        let offset = addr & 0x01FF_FFFF;
        let byte = offset >> 5;
        let within = byte & (size.bytes() - 1);
        let bit = 8 * within + (offset >> 2 & 7);
        let addr = (addr & 0xF000_0000) + byte - within;
        Ok(Access::Bit { reg, addr, size, bit, set, read: None, then })
    }
}
