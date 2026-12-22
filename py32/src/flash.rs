//! The flash memory interface of the PY32F030: PY32F030 Reference Manual V1.6
//! chapter 4.
//!
//! Only FLASH_ACR is modelled (section 4.8.1). Its one bit, LATENCY, sets the
//! wait state of a flash read, which limits HCLK: 24 MHz without and 48 MHz
//! with. RCC refuses to raise HCLK beyond that, and FLASH to clear LATENCY
//! while HCLK is above 24 MHz.
//!
//! What the wait state costs in time is not modelled: instructions take the
//! cycles they take without.
// TODO: measure on hardware what the wait state costs, and model it. The
// manual gives "two system clock cycles" for each read, and no prefetch or
// cache.
//!
//! The other registers, for programming and erasing, are a fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_stm32::rcc::lanes;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;

const ACR: u32 = 0x00;
const LATENCY: u32 = 1;

/// The one register the model implements.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACR", offset: ACR, reset: Some(0) }];

pub struct Flash {
    base: u32,
    names: Names,
}

/// Add the flash memory interface.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let flash = Flash { base: description.base, names: Names::new(description) };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, flash);
}

impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        if offset & !3 != ACR {
            return Err(self.names.no_model(offset));
        }
        let (mask, shift) = lanes(offset, size);
        Ok((cx.shared::<Shared>().clocks.flash_latency() & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        if offset & !3 != ACR {
            return Err(self.names.no_model(offset));
        }
        let (mask, shift) = lanes(offset, size);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        let new = clocks.flash_latency() & !mask | value << shift & mask;
        if new & !LATENCY != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "setting a reserved bit of FLASH_ACR",
            });
        }
        clocks.set_flash_latency(new)
    }
}

/// Nothing here changes over time, and the chip resets the wait state with
/// the clock tree.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::py32f030::device;

    /// Section 4.8.1: LATENCY is bit 0, 0 after reset, and the only bit. It is
    /// needed above 24 MHz. Section 4.8.4: FLASH_SR, which has no model.
    #[test]
    fn latency_is_the_wait_state_that_48_mhz_needs() {
        let description = device().peripheral("FLASH").unwrap();
        let mut flash = Flash { base: description.base, names: Names::new(description) };
        let mut shared = Shared::new(8_000_000, device().family, crate::rcc::TEST_LSI);
        let (sim, clock, mut effects) = (Sim::new(), Clock::new(8_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects).with_shared(&mut shared);
        let acr = 0x4002_2000;
        assert_eq!(flash.read(acr, Size::Word, &mut cx), Ok(0));
        assert!(cx.shared_mut::<Shared>().clocks.set_hclk(48_000_000).is_err());
        assert_eq!(flash.write(acr, Size::Byte, 1, &mut cx), Ok(()));
        assert_eq!(flash.read(acr, Size::Word, &mut cx), Ok(1));
        assert_eq!(cx.shared_mut::<Shared>().clocks.set_hclk(48_000_000), Ok(()));
        assert!(flash.write(acr, Size::Word, 0, &mut cx).is_err(), "HCLK is 48 MHz");
        assert!(flash.write(acr, Size::Word, 3, &mut cx).is_err(), "a reserved bit");
        assert_eq!(flash.read(acr, Size::Word, &mut cx), Ok(1));
        let fault = PeripheralFault::NoModel { register: Some("SR".into()), offset: 0x10 };
        assert_eq!(flash.read(acr + 0x10, Size::Word, &mut cx), Err(fault));
    }
}
