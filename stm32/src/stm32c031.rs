//! The STM32C031, built from its description in `chips/c0`.

use std::sync::OnceLock;

use crate::{Description, Error, Family};

pub use crate::{Config, Mcu, Standalone, Stop};

/// The part that [`device`] is: the STM32C031 with 32 KiB of flash and
/// 12 KiB of RAM in an LQFP48, whose pins carry every pad.
pub const PART: &str = "STM32C031C6T";

/// A part of the STM32C031, such as `"STM32C031F6P"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::C0, &crate::c0::stm32c031()?, name)
}

/// The STM32C031 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use microsim_core::Fault;
    use microsim_core::peripheral::Reset;

    /// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1 but no PB10,
    /// and no package has PC0.
    #[test]
    fn a_part_has_only_the_pins_of_its_package() {
        let tssop20: &'static Description = Box::leak(Box::new(part("STM32C031F6P").unwrap()));
        let tssop20 = Standalone::new(tssop20).unwrap();
        assert!(tssop20.pin("PB7").is_ok());
        assert!(tssop20.pin("PB10").is_err());
        let lqfp48 = Standalone::new(device()).unwrap();
        assert!(lqfp48.pin("PB10").is_ok());
        assert!(lqfp48.pin("PC0").is_err());
    }

    /// DS13867 rev 4 table 2: 16 Kbytes of flash on the x4 parts, 32 on the
    /// x6, and 12 Kbytes of SRAM on both.
    #[test]
    fn a_part_has_the_flash_of_its_size() {
        let x4 = part("STM32C031K4T").unwrap();
        assert_eq!((x4.flash, x4.ram), ((0x0800_0000, 0x4000), (0x2000_0000, 0x3000)));
        assert_eq!(device().flash, (0x0800_0000, 0x8000));
    }

    #[test]
    fn a_part_the_chip_does_not_have_is_refused() {
        let error = part("STM32C031F8P").unwrap_err();
        assert_eq!(error.message, "STM32C031 has no part STM32C031F8P");
    }

    /// The peripherals written by hand have not been taught to reset yet,
    /// so a reset of the chip faults, naming the first.
    #[test]
    fn a_reset_faults_on_a_peripheral_that_cannot_reset() {
        let mut mcu = Standalone::new(device()).unwrap();
        let fault = Fault::UnmodelledIn { peripheral: "FLASH".into(), what: "its reset" };
        assert_eq!(mcu.reset(Reset::External), Err(fault));
    }
}
