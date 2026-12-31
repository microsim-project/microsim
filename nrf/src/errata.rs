//! The registers at 0x4006_E000, which only the workarounds for errata of the
//! USBD name.
//!
//! 4413_679 v1.4 section 3.14, erratum 171, and section 3.22, erratum 187. The
//! first register unlocks the others: writing the key has it read as other than
//! 0, and writing the key again locks them. What it reads as then is not
//! documented. Here it is 1.
//!
//! The register of erratum 187 has the effect that the USBD can be enabled: see
//! [`crate::usbd`]. That of erratum 171, by which the USBD "might not power up"
//! while the core sleeps, has none, as the USBD always does here.
//!
//! Anything else than what the workarounds do is a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

use crate::Shared;

/// Where the registers are.
pub(crate) const FIRST: u32 = 0x4006_E000;
pub(crate) const LAST: u32 = 0x4006_EFFF;

const LOCK: u32 = 0x4006_EC00;
const KEY: u32 = 0x9375;
/// The register of erratum 171, and what its workaround writes.
const POWER_UP: u32 = 0x4006_EC14;
const POWER_UP_ON: u32 = 0xC0;
/// That of erratum 187.
const ENABLING: u32 = 0x4006_ED14;
const ENABLING_ON: u32 = 3;

/// The registers.
#[derive(Clone, Default)]
pub(crate) struct Errata {
    is_unlocked: bool,
}

/// An access that no workaround makes.
fn refused() -> PeripheralFault {
    let what = "an access to the registers at 0x4006E000 that the workarounds for errata 171 and \
                187 do not make";
    PeripheralFault::Undefined { what }
}

impl MemoryMapped for Errata {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match (addr, size) {
            (LOCK, Size::Word) => Ok(self.is_unlocked.into()),
            _ => Err(refused()),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match (addr, value) {
            _ if size != Size::Word => return Err(refused()),
            (LOCK, KEY) => self.is_unlocked = !self.is_unlocked,
            (POWER_UP, 0 | POWER_UP_ON) if self.is_unlocked => {}
            (ENABLING, 0 | ENABLING_ON) if self.is_unlocked => {
                bus.shared_mut::<Shared>().usb.can_enable = value == ENABLING_ON;
            }
            _ => return Err(refused()),
        }
        Ok(())
    }
}

impl Peripheral for Errata {
    fn poll(&mut self, _: &mut BusCx) {}

    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("it has no tasks")
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Errata::default();
        Ok(())
    }
}
