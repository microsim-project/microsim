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
//!
//! The manuals speak of single accesses at a word alone. The rest is what an
//! STM32F411RET6 does:
//!
//! - A word of the alias reads as 1 or 0 in its lowest byte, and its other
//!   bytes read as 0. A store to any of its bytes or halfwords writes the bit
//!   from the lowest bit of the data.
//! - An unaligned word goes out in its aligned parts, and each part reads or
//!   writes the bit of the word that the access starts in. The parts of the
//!   next word read as that word's would.
//! - LDRD, STM and their kin move a bit for each of their words.
//!
//! Not modelled: an unaligned store whose parts differ in the bit they write,
//! an unaligned halfword, a load of the PC and the loads and stores of the
//! floating-point registers.

use super::{Cpu, PC, Thumb2, Trap};
use crate::Size;
use crate::thumb2::memory::{Access, Regs, Then};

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
        let bits = |load, regs, alias, then| {
            Ok(Access::Bits { load, regs, alias, cycle: 1, read: None, then })
        };
        let (first, last) = access.range();
        let within = alias(first) && alias(last);
        match access {
            Access::Load { reg, addr, size, then, .. } if reg != PC => {
                self.halfword_check(addr, size)?;
                // The bit is in the lowest byte of a word.
                let lane = match addr & 3 {
                    0 => Some(0),
                    within if within + size.bytes() > 4 => Some(8 * (4 - within)),
                    _ => None,
                };
                Ok(bit(Some(reg), addr, size, lane, false, then))
            }
            Access::Store { addr, size, value, then, .. } => {
                self.halfword_check(addr, size)?;
                // The lowest bits of the parts.
                let parts = match (size, addr & 3) {
                    (Size::Word, 1 | 3) => 1 | 1 << 8 | 1 << 24,
                    (Size::Word, 2) => 1 | 1 << 16,
                    _ => 1,
                };
                if value & parts != 0 && value & parts != parts {
                    return Err(self.unsupported(
                        "an unaligned store to a bit-band alias whose parts write different bits",
                    ));
                }
                Ok(bit(None, addr, size, None, value & 1 != 0, then))
            }
            Access::Double { load, regs, addr, then, .. } if within => {
                bits(load, Regs::Pair(regs), addr, then)
            }
            Access::Multiple { load, list, addr, then, .. }
                if within && !(load && list >> PC != 0) =>
            {
                bits(load, Regs::List(list), addr, then)
            }
            _ => Err(self.unsupported(
                "an access to a bit-band alias by an instruction other than the loads and stores \
                 of core registers",
            )),
        }
    }

    fn halfword_check(&self, addr: u32, size: Size) -> Result<(), Trap> {
        if size == Size::Half && !addr.is_multiple_of(2) {
            return Err(self.unsupported("an unaligned halfword in a bit-band alias"));
        }
        Ok(())
    }
}

/// The access to the bit that the word at or before `alias` stands for.
fn bit(
    reg: Option<usize>,
    alias: u32,
    size: Size,
    lane: Option<u32>,
    set: bool,
    then: Then,
) -> Access {
    let offset = alias & 0x01FF_FFFF;
    let byte = offset >> 5;
    let within = byte & (size.bytes() - 1);
    let bit = 8 * within + (offset >> 2 & 7);
    let addr = (alias & 0xF000_0000) + byte - within;
    Access::Bit { reg, addr, size, bit, lane, set, read: None, then }
}
