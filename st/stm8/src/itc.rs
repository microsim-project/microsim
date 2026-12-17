//! The interrupt controller's software priority registers, ITC_SPR1 to
//! ITC_SPR8. RM0016 rev 14, section 6.9.2.
//!
//! Each register holds the priorities of four IRQs, two bits each, with the
//! meaning of I1 and I0 in CC. The core reads them before each step, see
//! [`crate::chip`]. Priority level 0, 10, cannot be written: "If 10 is
//! written, the previous value is kept" (section 6.9.2, and section 6.5.2,
//! which gives an example).
//!
//! The registers only hold values: nothing happens over time.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::description::ModelledRegister;

/// The registers the model implements. RM0016 rev 14, table 12.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SPR1", offset: 0, reset: Some(0xFF) },
    ModelledRegister { name: "SPR2", offset: 1, reset: Some(0xFF) },
    ModelledRegister { name: "SPR3", offset: 2, reset: Some(0xFF) },
    ModelledRegister { name: "SPR4", offset: 3, reset: Some(0xFF) },
    ModelledRegister { name: "SPR5", offset: 4, reset: Some(0xFF) },
    ModelledRegister { name: "SPR6", offset: 5, reset: Some(0xFF) },
    ModelledRegister { name: "SPR7", offset: 6, reset: Some(0xFF) },
    ModelledRegister { name: "SPR8", offset: 7, reset: Some(0xFF) },
];

/// The bits of each register that hardware forces to 1, RM0016 rev 14,
/// section 6.9.2: "ITC_SPR1 bits 1:0 are forced to 1 by hardware (TLI)"
/// and "ITC_SPR8 bits 7:4 are forced to 1 by hardware".
///
/// Not settled. Table 10 note 1 says instead that TLI's bits "can be read
/// and written", though they mean nothing. And table 12 gives ITC_SPR8
/// only VECT28, where section 6.9.2 and table 10 give it VECT29 in bits
/// 3:2 too. The model follows section 6.9.2.
const FORCED: [u8; 8] = [0x03, 0, 0, 0, 0, 0, 0, 0xF0];

/// The interrupt controller's software priorities.
#[derive(Clone, Debug)]
pub struct Itc {
    base: u32,
    spr: [u8; 8],
}

impl Itc {
    /// The registers at `base`, as after reset: every IRQ at level 3.
    pub fn new(base: u32) -> Itc {
        Itc { base, spr: [0xFF; 8] }
    }

    /// ITC_SPR1 to ITC_SPR8, as the core takes them.
    pub fn priorities(&self) -> [u8; 8] {
        self.spr
    }

    /// The register at `addr`, 0 for ITC_SPR1.
    fn index(&self, addr: u32, size: Size) -> Result<usize, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to ITC_SPRx wider than a byte",
            });
        }
        Ok((addr - self.base) as usize)
    }
}

impl MemoryMapped for Itc {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.spr[self.index(addr, size)?].into())
    }

    /// Each priority takes its two bits, unless they are 10, level 0.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let index = self.index(addr, size)?;
        let mut spr = self.spr[index];
        for shift in (0..8).step_by(2) {
            let bits = (value >> shift) as u8 & 0b11;
            if bits != 0b10 {
                spr = spr & !(0b11 << shift) | bits << shift;
            }
        }
        self.spr[index] = spr | FORCED[index];
        Ok(())
    }
}

impl Peripheral for Itc {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.spr = [0xFF; 8];
        Ok(())
    }
}
