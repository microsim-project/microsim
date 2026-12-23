//! The FRAM controller, FRCTL, with its registers FRCTL0, GCCTL0 and GCCTL1.
//! SLAU445I chapter 6.
//!
//! FRCTL0 reads 96h in its upper byte. Writing A5h there enables writes to
//! the controller's registers. A word with any other value in the upper byte
//! causes a PUC, which sets SYSRSTIV's flag 1Ah, SLASE59F table 6-9. A byte
//! with another value in the upper byte disables the writes again without a
//! PUC. "A write access to a register other than FRCTL while write access is
//! not enabled causes a PUC", section 6.10: here a write to GCCTL0 or GCCTL1,
//! which sets the same flag. A write to FRCTL0's lower byte alone while the
//! writes are disabled is not covered by that, and is undefined. A PUC
//! disables the writes, as after power-on.
//!
//! NWAITS is what the core waits on each access to FRAM: see
//! [`crate::fr2xx::chip`]. It, and GCCTL0's UBDRSTEN, UBDIE and CBDIE, are
//! `-[0]`, reset only by a BOR, figures 6-3 and 6-4.
//!
//! The FRAM has no bit errors in the model, so the ECC's flags, CBDIFG and
//! UBDIFG, are never set, and neither is ACCTEIFG, as the core faults on an
//! access that is too fast for NWAITS. GCCTL1 reads as 0, and a write to it
//! has no effect, as its flags are "write 0 only". Setting UBDRSTEN and UBDIE
//! together, which "are not allowed to be set simultaneously", and writing 1
//! to the bits that "Must be written as 0" are undefined.
//!
//! Not modelled, and a fault: FRPWR = 0, which turns the FRAM off until an
//! access turns it on again after a time that the documents do not give,
//! section 6.8. FRLPMPWR reads as 1, "For ... FR2433 ... devices", table 6-3.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::sys::{Depth, Shared, depth, flag, source};
use super::{read_lane, write_lane};

/// The bits of FRCTL0. SLAU445I table 6-2.
pub mod frctl0 {
    /// The password a write has in the upper byte.
    pub const FRCTLPW: u16 = 0xA500;
    /// What a read gives in the upper byte.
    pub const READ: u16 = 0x9600;
    pub const NWAITS: u16 = 0x0070;
    /// Bit 3, which "Must be written as 0".
    pub const ZERO: u16 = 0x0008;
}

/// The bits of GCCTL0. SLAU445I table 6-3.
pub mod gcctl0 {
    pub const UBDRSTEN: u16 = 0x0080;
    pub const UBDIE: u16 = 0x0040;
    pub const CBDIE: u16 = 0x0020;
    /// Bit 3, which "Must be written as 0".
    pub const ZERO: u16 = 0x0008;
    pub const FRPWR: u16 = 0x0004;
    pub const FRLPMPWR: u16 = 0x0002;
}

/// The offsets of the registers.
const FRCTL0: u32 = 0x00;
const GCCTL0: u32 = 0x04;
const GCCTL1: u32 = 0x06;

/// The FRAM controller.
#[derive(Clone, Debug, Default)]
pub struct Frctl {
    base: u32,
    /// The password has enabled writes to the registers.
    open: bool,
    /// NWAITS, as the controller last set it, for a reset short of a BOR to
    /// keep.
    nwaits: u8,
    /// GCCTL0's UBDRSTEN, UBDIE and CBDIE.
    ecc: u16,
    /// A write broke the password, which has yet to set its flag.
    violated: bool,
}

impl Frctl {
    pub fn new(base: u32) -> Frctl {
        Frctl { base, ..Frctl::default() }
    }

    /// Cause a PUC for a write that the password does not allow.
    fn violate(&mut self, cx: &mut BusCx) {
        self.violated = true;
        cx.hold_in_reset(Reset::Software);
    }

    /// A write to FRCTL0: the password in a byte of its own, or the whole
    /// register with it, or the lower byte once the password enables it.
    fn write_frctl0(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let new = write_lane(self.frctl0(), offset, size, value);
        let password = new & 0xFF00 == frctl0::FRCTLPW;
        match size {
            Size::Byte if offset & 1 == 1 => {
                self.open = password;
                return Ok(());
            }
            Size::Byte if !self.open => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte written to FRCTL0's lower byte while its password has not \
                           enabled writes",
                });
            }
            Size::Byte => {}
            _ if !password => {
                self.violate(cx);
                return Ok(());
            }
            _ => self.open = true,
        }
        if new & frctl0::ZERO != 0 {
            return Err(PeripheralFault::Undefined {
                what: "bit 3 of FRCTL0 set, which SLAU445I table 6-2 says must be written as 0",
            });
        }
        let nwaits = ((new & frctl0::NWAITS) >> 4) as u8;
        if nwaits != self.nwaits {
            self.nwaits = nwaits;
            cx.shared_mut::<Shared>().nwaits = nwaits;
        }
        Ok(())
    }

    fn frctl0(&self) -> u16 {
        frctl0::READ | u16::from(self.nwaits) << 4
    }

    fn write_gcctl0(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let new = write_lane(self.gcctl0(), offset, size, value);
        if new & gcctl0::FRPWR == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "FRPWR = 0, which turns the FRAM off until an access turns it on after a \
                       time that SLAU445I does not give",
            });
        }
        if new & (gcctl0::UBDRSTEN | gcctl0::UBDIE) == gcctl0::UBDRSTEN | gcctl0::UBDIE {
            return Err(PeripheralFault::Undefined {
                what: "UBDRSTEN and UBDIE set together, which SLAU445I table 6-3 does not allow",
            });
        }
        if new & gcctl0::ZERO != 0 {
            return Err(PeripheralFault::Undefined {
                what: "bit 3 of GCCTL0 set, which SLAU445I table 6-3 says must be written as 0",
            });
        }
        self.ecc = new & (gcctl0::UBDRSTEN | gcctl0::UBDIE | gcctl0::CBDIE);
        cx.shared_mut::<Shared>().ecc = self.ecc;
        Ok(())
    }

    fn gcctl0(&self) -> u16 {
        self.ecc | gcctl0::FRPWR | gcctl0::FRLPMPWR
    }

    /// The fault for an access at `offset` to no register.
    fn nothing_at(offset: u32) -> PeripheralFault {
        PeripheralFault::NoModel { register: None, offset }
    }
}

impl MemoryMapped for Frctl {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let value = match offset & !1 {
            FRCTL0 => self.frctl0(),
            GCCTL0 => self.gcctl0(),
            GCCTL1 => 0,
            _ => return Err(Self::nothing_at(offset)),
        };
        Ok(read_lane(value, offset, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        let register = offset & !1;
        if ![FRCTL0, GCCTL0, GCCTL1].contains(&register) {
            return Err(Self::nothing_at(offset));
        }
        if register == FRCTL0 {
            return self.write_frctl0(offset, size, value, cx);
        }
        if !self.open {
            self.violate(cx);
            return Ok(());
        }
        match register {
            GCCTL0 => self.write_gcctl0(offset, size, value, cx),
            _ => Ok(()),
        }
    }
}

impl Peripheral for Frctl {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// A BOR resets NWAITS and the ECC's enables, and any reset disables
    /// writes. The password violation that caused the PUC sets its flag.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        if self.violated && cause == Reset::Software {
            shared.resets |= flag(source::FRCTLPW);
        }
        self.violated = false;
        self.open = false;
        if depth(cause)? >= Depth::Bor {
            self.nwaits = 0;
            self.ecc = 0;
        }
        shared.nwaits = self.nwaits;
        shared.ecc = self.ecc;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
