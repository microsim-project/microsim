//! PORTCR, the Port Control Register of the ATtiny48 and 88, and of others.
//!
//! Doc8008H section 10.4.2: PUDx disables the pull-ups of port x, "ORed with
//! the global Pull-up Disable bit (PUD) from the MCUCR register", and BBMx has
//! the port break before it makes.
//!
//! The ports do the rest (`gpio.rs`), which hear of each bit through a net that
//! is high while it is set.
//!
//! On the ATtiny40 ADC8D to ADC11D disable the digital inputs of ADC8 to ADC11,
//! as the bits of a DIDRn do (doc8263B section 15.13.6).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId};

use crate::didr::{self, Didr};

/// PORTCR.
#[derive(Clone, Debug)]
pub(crate) struct Portcr {
    value: u8,
    /// Each bit there is, as a mask, with the driver of its net.
    bits: Vec<(u8, DriverId)>,
    /// The bits that disable a digital input.
    didr: Didr,
}

impl Portcr {
    pub fn new(bits: Vec<(u8, DriverId)>, disables: didr::Bits) -> Self {
        Portcr { value: 0, bits, didr: Didr::new(disables) }
    }

    /// Set the register to `value`, and tell the ports of each bit that
    /// changes.
    fn set(&mut self, value: u8, cx: &mut BusCx) {
        let before = self.value;
        self.value = 0;
        for &(bit, driver) in &self.bits {
            self.value |= value & bit;
            if (before ^ value) & bit != 0 {
                cx.drive(driver, if value & bit != 0 { Drive::High } else { Drive::Low });
            }
        }
    }
}

impl MemoryMapped for Portcr {
    fn read(&mut self, _: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(self.value | self.didr.read()))
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.set(value as u8, cx);
        self.didr.write(value as u8, cx)
    }
}

impl Peripheral for Portcr {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Section 10.4.2: the initial value is 0.
    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.set(0, cx);
        self.didr.write(0, cx)
    }
}
