//! The testbench manager: RP2040 datasheet section 2.22.
//!
//! Its one register, PLATFORM, says that the chip is the real one and not
//! an FPGA that stands in for it.
//!
//! The reset controller holds the testbench manager in reset at power-up,
//! and the boot ROM reads PLATFORM without deasserting that. So the
//! register reads while in reset, which other peripherals refuse.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const PLATFORM: u32 = 0x000;

/// ASIC: "Indicates the platform is an ASIC" (table 370).
const ASIC: u32 = 1 << 0;

/// The register the model implements.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "PLATFORM", offset: PLATFORM, reset: Some(ASIC) }];

#[derive(Default)]
pub(crate) struct Tbman;

impl Block for Tbman {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            PLATFORM => Ok(ASIC),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            // Read-only in table 370, which does not say what a write does.
            PLATFORM => Err(Refused::Unmodelled("a write to the read-only PLATFORM")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}

    fn reads_in_reset(&self) -> bool {
        true
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::in_u1;

    const PLATFORM: u32 = 0x4006_C000;

    /// PLATFORM says the chip is an ASIC, and reads so while the testbench
    /// manager is held in reset.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 370: PLATFORM, at offset
    /// 0x000, has ASIC, bit 0, at 1 and FPGA, bit 1, at 0. The boot ROM reads
    /// it while the reset controller still holds the testbench manager in
    /// reset, as it does from power-up (section 2.14.1).
    #[test]
    fn the_platform_is_an_asic_and_reads_so_while_held_in_reset() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(PLATFORM, Size::Word), Ok(1));
        crate::tests::release(&mut chip, "TBMAN");
        assert_eq!(chip.read(PLATFORM, Size::Word), Ok(1));
    }

    /// A write to PLATFORM is a fault.
    ///
    /// Table 370 has both fields as read-only.
    #[test]
    fn a_write_to_platform_is_not_modelled() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "TBMAN");
        assert_eq!(
            chip.write(PLATFORM, Size::Word, 2),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "TBMAN".into(),
                fault: PeripheralFault::Unmodelled { what: "a write to the read-only PLATFORM" }
            }))
        );
    }
}
