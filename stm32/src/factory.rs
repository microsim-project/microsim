//! The words that production programs into a chip's information memory, such as
//! the calibration of its oscillators.
//!
//! They differ from chip to chip, so a test may choose them with
//! [`Config::factory_word`](crate::Config::factory_word). The defaults are the
//! family's: [`Family::factory`](crate::Family::factory).
//!
//! Firmware can read them, in any width. The rest of the information memory has
//! no model. Reading it is a fault, and so is a write.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Context;
use crate::rcc::lanes;

/// The factory words of a chip, by address.
struct Factory {
    words: Vec<(u32, u32)>,
}

/// Add the factory words `words`, by address, if there are any.
pub(crate) fn add(words: &[(u32, u32)], cx: &mut Context) {
    let addresses = words.iter().map(|&(address, _)| address);
    let (Some(first), Some(last)) = (addresses.clone().min(), addresses.max()) else { return };
    let factory = Factory { words: words.to_vec() };
    cx.builder.peripheral("factory configuration", first, last + 3, factory);
}

impl MemoryMapped for Factory {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match self.words.iter().find(|&&(address, _)| address == addr & !3) {
            Some(&(_, value)) => {
                let (mask, shift) = lanes(addr, size);
                Ok((value & mask) >> shift)
            }
            None => Err(PeripheralFault::Unmodelled {
                what: "reading a factory word that the model does not have",
            }),
        }
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "writing the factory configuration" })
    }
}

/// Nothing here changes over time.
impl Peripheral for Factory {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;

    /// Any width reads the bytes of a word. A word that is not there, and any
    /// write, is a fault.
    #[test]
    fn the_words_are_read_only_and_the_gaps_between_them_are_faults() {
        let mut factory = Factory { words: vec![(0x1FFF_0F00, 0x1234_5678), (0x1FFF_0F08, 9)] };
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
        assert_eq!(factory.read(0x1FFF_0F00, Size::Word, &mut cx), Ok(0x1234_5678));
        assert_eq!(factory.read(0x1FFF_0F02, Size::Half, &mut cx), Ok(0x1234));
        assert_eq!(factory.read(0x1FFF_0F01, Size::Byte, &mut cx), Ok(0x56));
        assert!(factory.read(0x1FFF_0F04, Size::Word, &mut cx).is_err());
        assert!(factory.write(0x1FFF_0F00, Size::Word, 0, &mut cx).is_err());
    }
}
