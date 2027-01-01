//! Configuration change protection, CCP, of the ATtiny441 and 841: doc8495H
//! section 4.8.1. The ATtiny828 and 1634 have it too (doc8371A section 4.8.1,
//! doc8303H section 4.8.1).
//!
//! A write of the signature 0xD8 opens the protected registers for the next
//! four CPU instruction cycles, during which the CPU ignores interrupts. The
//! models of those registers and the CPU hear of it through what the
//! peripherals share. Another value is not a signature that the chip
//! recognises, and does nothing.
//!
//! The ATtiny102 and 104 have a second signature, 0xE7, which opens the flash
//! to self-programming (doc42505D section 8.12.1). That is not modelled, and a
//! fault.
//!
//! The section does not say that a write of a protected register ends the four
//! cycles, so it does not.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Shared;

/// The register's name in the descriptions.
pub(crate) const CCP: &str = "CCP";
/// The signature of the protected I/O registers, table 4-1.
const SIGNATURE: u8 = 0xD8;
/// The signature of self-programming, doc42505D table 8-2.
const SPM_SIGNATURE: u8 = 0xE7;
/// The cycles after the signature in which a protected register can be
/// written.
const OPEN_CYCLES: u64 = 4;

/// Whether a protected register can be written at the clock edge being
/// processed, which ends the cycle of the write.
pub(crate) fn is_open(cx: &BusCx) -> bool {
    cx.shared::<Shared>().unprotected_until.is_some_and(|until| cx.cycle <= until)
}

/// CCP.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ccp {
    /// It has the signature of self-programming.
    pub has_spm: bool,
}

impl MemoryMapped for Ccp {
    /// "CCP0 will read as one as long as the protected feature is enabled,
    /// while CCP\[7:1\] will always read as zero."
    fn read(&mut self, _: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        // A write is made at the end of its cycle, and a read at the start.
        let until = cx.shared::<Shared>().unprotected_until;
        Ok(until.is_some_and(|until| cx.cycle < until).into())
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        if self.has_spm && value as u8 == SPM_SIGNATURE {
            return Err(PeripheralFault::Unmodelled { what: "self-programming (CCP 0xE7)" });
        }
        if value as u8 == SIGNATURE {
            cx.shared_mut::<Shared>().unprotected_until = Some(cx.cycle + OPEN_CYCLES);
        }
        Ok(())
    }
}

impl Peripheral for Ccp {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().unprotected_until = None;
        Ok(())
    }
}
