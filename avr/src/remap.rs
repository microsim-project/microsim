//! REMAP, the Remap Port Pins register of the ATtiny441 and 841.
//!
//! Doc8495H section 17.5.4: SPIMAP selects the pins of the SPI. Section
//! 18.12.7: U0MAP selects those of USART0's RXD0 and TXD0.
//!
//! The peripherals do the rest (`spi.rs` and `usart.rs`), which this tells of
//! each change. The datasheet does not say what moving the pins of an enabled
//! peripheral does: it is a fault.
//!
//! The ATtiny102 and 104 have a bit of that name in GTCCR, for the pins of
//! their timer (`gtccr.rs` and `timer16.rs`).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

#[cfg(test)]
mod tests;

/// The register's name in the descriptions.
pub(crate) const REMAP: &str = "REMAP";

/// What a peripheral hears as its pins move. The first number of
/// [`Signal::data`] says to which set. `power.rs` and `timer.rs` have the
/// signals before it.
const MOVED: u32 = 4;

/// What tells a peripheral that its pins move, to its other set if `other`.
pub(crate) fn moved_to(other: bool) -> Signal {
    Signal { number: MOVED, data: [other.into(), 0] }
}

/// Which set of pins `signal` moves a peripheral to, if it does.
pub(crate) fn moved(signal: Signal) -> Option<bool> {
    (signal.number == MOVED).then_some(signal.data[0] != 0)
}

/// REMAP.
#[derive(Clone, Debug)]
pub(crate) struct Remap {
    value: u8,
    /// Each bit there is, as a mask, with the address of a register of the
    /// peripheral whose pins it selects.
    bits: Vec<(u8, u16)>,
}

impl Remap {
    pub fn new(bits: Vec<(u8, u16)>) -> Self {
        Remap { value: 0, bits }
    }
}

impl MemoryMapped for Remap {
    fn read(&mut self, _: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(self.value))
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        let before = std::mem::take(&mut self.value);
        for &(bit, peripheral) in &self.bits {
            self.value |= value & bit;
            if (before ^ value) & bit != 0 {
                cx.peripheral_signal(peripheral.into(), moved_to(value & bit != 0));
            }
        }
        Ok(())
    }
}

impl Peripheral for Remap {
    fn poll(&mut self, _: &mut BusCx) {}

    /// "Initial Value 0". The peripherals go back to their first pins
    /// themselves.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.value = 0;
        Ok(())
    }
}
