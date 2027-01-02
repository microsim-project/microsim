//! The system information block: RP2040 datasheet section 2.20, and RP2350
//! datasheet section 12.15.1.
//!
//! CHIP_ID says which chip, and which revision of it, the firmware runs on.
//! PACKAGE_SEL of the RP2350 says which package it has.
//! RESETS holds SYSINFO in reset from power-up, as it does the other
//! peripherals, and a read before it is released is a fault.
//!
//! PLATFORM and GITREF_RP2040 are faults when read. The datasheet gives no
//! value for GITREF_RP2040, and disagrees with itself on PLATFORM: section
//! 2.20.1 says it "will always read as 1 on the device", and table 359 that
//! both of its fields, ASIC and FPGA, reset to 0. Neither is what the RP2350
//! datasheet says of its own PLATFORM, which "Post-production" is "always
//! ASIC". The SDK reads the testbench manager's PLATFORM instead.
//!
//! Those of the RP2350 are faults too. Its datasheet also says that PLATFORM
//! "will always read as 1", where ASIC is bit 1 of table 1427, and gives no
//! value for GITREF_RP2350.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const CHIP_ID: u32 = 0x000;
const PLATFORM: u32 = 0x004;
const GITREF_RP2040: u32 = 0x040;

/// CHIP_ID of a B2 chip (table 358): REVISION, bits 31 to 28, is 2, PART,
/// bits 27 to 12, is 2, and MANUFACTURER, bits 11 to 0, is 0x927.
///
/// The datasheet has MANUFACTURER as 0x926. The Pico SDK 2.3.1 has 0x927, which
/// its `rp2040_chip_version` asserts.
// TODO: read it on hardware.
const B2: u32 = 0x2 << 28 | 0x0002 << 12 | 0x927;

/// The register the model implements. Reads of the others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "CHIP_ID", offset: CHIP_ID, reset: Some(B2) }];

pub(crate) struct Sysinfo {
    /// REVISION of CHIP_ID.
    chip_version: u32,
}

impl Sysinfo {
    /// The registers of a chip with `chip_version` in REVISION of CHIP_ID: "1
    /// for B0/B1, 2 for B2" (`rp2040_chip_version` of the Pico SDK 2.3.1).
    pub(crate) fn new(chip_version: u32) -> Sysinfo {
        Sysinfo { chip_version }
    }
}

impl Block for Sysinfo {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CHIP_ID => Ok(B2 & !(0xF << 28) | self.chip_version << 28),
            PLATFORM => {
                Err(Refused::Unmodelled("a read of PLATFORM, on which the datasheet disagrees"))
            }
            GITREF_RP2040 => Err(Refused::Unmodelled(
                "a read of GITREF_RP2040, whose value the datasheet does not give",
            )),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        // Each register is read-only (tables 358 to 360), and the datasheet
        // does not say what a write does.
        match offset {
            CHIP_ID => Err(Refused::Unmodelled("a write to the read-only CHIP_ID")),
            PLATFORM => Err(Refused::Unmodelled("a write to the read-only PLATFORM")),
            GITREF_RP2040 => Err(Refused::Unmodelled("a write to the read-only GITREF_RP2040")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}
}

/// The RP2350's.
pub(crate) struct Rp2350Sysinfo {
    /// The chip is of revision A3 or a later one.
    from_a3: bool,
    /// The part is an RP2350A, which is in a QFN-60 and has 30 GPIOs. The
    /// RP2350B, in a QFN-80, has 48 (table 1).
    is_qfn60: bool,
}

const PACKAGE_SEL: u32 = 0x004;
const RP2350_PLATFORM: u32 = 0x008;
const GITREF_RP2350: u32 = 0x014;

/// CHIP_ID from revision A3 on (table 1425): REVISION, bits 31 to 28, is 3,
/// PART, bits 27 to 12, is 4, MANUFACTURER, bits 11 to 1, is 0x493, and
/// STOP_BIT is 1.
const A3: u32 = 0x3 << 28 | 0x0004 << 12 | 0x493 << 1 | 1;
/// "Stepping A2 is identified by a CHIP_ID.REVISION value of 0x2" (appendix
/// C).
const A2: u32 = 0x2 << 28 | A3 & !(0xF << 28);

pub(crate) const RP2350_REGISTERS: &[Modelled] = &[
    Modelled { name: "CHIP_ID", offset: CHIP_ID, reset: Some(A3) },
    Modelled { name: "PACKAGE_SEL", offset: PACKAGE_SEL, reset: Some(0) },
];

impl Rp2350Sysinfo {
    /// The registers of a chip whose package has `gpios` pins of the user bank.
    pub(crate) fn new(from_a3: bool, gpios: usize) -> Rp2350Sysinfo {
        Rp2350Sysinfo { from_a3, is_qfn60: gpios == 30 }
    }
}

impl Block for Rp2350Sysinfo {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CHIP_ID => Ok(if self.from_a3 { A3 } else { A2 }),
            // "0 = QFN80, 1 = QFN60" (table 1426).
            PACKAGE_SEL => Ok(u32::from(self.is_qfn60)),
            RP2350_PLATFORM => {
                Err(Refused::Unmodelled("a read of PLATFORM, on which the datasheet disagrees"))
            }
            GITREF_RP2350 => Err(Refused::Unmodelled(
                "a read of GITREF_RP2350, whose value the datasheet does not give",
            )),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        // Each register is read-only (tables 1425 to 1428), and the datasheet
        // does not say what a write does.
        match offset {
            CHIP_ID | PACKAGE_SEL | RP2350_PLATFORM | GITREF_RP2350 => {
                Err(Refused::Unmodelled("a write to a read-only register"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::in_u1;

    const CHIP_ID: u32 = 0x4000_0000;
    const PLATFORM: u32 = 0x4000_0004;
    const GITREF_RP2040: u32 = 0x4000_0040;

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "SYSINFO".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// CHIP_ID names a B2 chip of Raspberry Pi's: revision 2 of part 2.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 358: REVISION, bits 31 to 28,
    /// reads 0x2, PART, bits 27 to 12, 0x0002 and MANUFACTURER, bits 11 to 0,
    /// 0x926. The Pico SDK 2.3.1 disagrees: `rp2040_chip_version` asserts that
    /// MANUFACTURER is 0x927, so that a debug build stops on another value.
    #[test]
    fn chip_id_names_revision_2_of_part_2() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        assert_eq!(chip.read(CHIP_ID, Size::Word), Ok(0x2000_2927));
    }

    /// CHIP_ID has the same revision on a B0 and a B1 chip.
    ///
    /// The Pico SDK 2.3.1, `rp2040_chip_version`: "the RP2040 chip revision
    /// number (1 for B0/B1, 2 for B2)".
    #[test]
    fn chip_id_names_revision_1_on_a_b0_and_a_b1() {
        for (revision, chip_id) in [("B0", 0x1000_2927), ("B1", 0x1000_2927), ("B2", 0x2000_2927)] {
            let config = crate::tests::config(&crate::tests::rom()).revision(revision).unwrap();
            let mut chip = microsim_arm::mcu::Standalone::new(config).unwrap();
            crate::tests::release(&mut chip, "SYSINFO");
            assert_eq!(chip.read(CHIP_ID, Size::Word), Ok(chip_id), "{revision}");
        }
    }

    /// A narrow read of CHIP_ID picks its bytes out of the register.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.1.4: registers "ignore the
    /// width of bus read/write accesses".
    #[test]
    fn a_narrow_read_of_chip_id_picks_its_bytes() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        assert_eq!(chip.read(CHIP_ID + 3, Size::Byte), Ok(0x20));
        assert_eq!(chip.read(CHIP_ID, Size::Half), Ok(0x2927));
    }

    /// CHIP_ID is a fault while RESETS holds SYSINFO in reset, as it does from
    /// power-up.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 203: SYSINFO, bit 19 of RESET,
    /// resets to 1. The datasheet does not say what a read of a peripheral held
    /// in reset gives.
    #[test]
    fn chip_id_is_not_read_while_held_in_reset() {
        let mut chip = crate::tests::chip();
        assert_eq!(
            chip.read(CHIP_ID, Size::Word),
            Err(unmodelled("a read while RESETS holds it in reset"))
        );
    }

    /// A read of PLATFORM is a fault, as the datasheet gives it two values.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.20.1 says it "will always
    /// read as 1 on the device", and table 359 has its fields ASIC, bit 1, and
    /// FPGA, bit 0, reset to 0. RP2350-datasheet build f6dffdf503a8 section
    /// 12.15.1, of the RP2350's own SYSINFO, says that "Post-production, the
    /// PLATFORM is always ASIC". No test on hardware settles it.
    #[test]
    fn a_read_of_platform_is_not_modelled() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        assert_eq!(
            chip.read(PLATFORM, Size::Word),
            Err(unmodelled("a read of PLATFORM, on which the datasheet disagrees"))
        );
    }

    /// A read of GITREF_RP2040 is a fault, as the datasheet does not give its
    /// value.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 360 has a reset of "-".
    #[test]
    fn a_read_of_gitref_is_not_modelled() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        assert_eq!(
            chip.read(GITREF_RP2040, Size::Word),
            Err(unmodelled("a read of GITREF_RP2040, whose value the datasheet does not give"))
        );
    }

    /// A write to any of the registers is a fault.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 358 to 360 have every field
    /// read-only.
    #[test]
    fn a_write_to_a_read_only_register_is_not_modelled() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        assert_eq!(
            chip.write(CHIP_ID, Size::Word, 0),
            Err(unmodelled("a write to the read-only CHIP_ID"))
        );
        assert_eq!(
            chip.write(PLATFORM, Size::Word, 0),
            Err(unmodelled("a write to the read-only PLATFORM"))
        );
        assert_eq!(
            chip.write(GITREF_RP2040, Size::Word, 0),
            Err(unmodelled("a write to the read-only GITREF_RP2040"))
        );
    }

    /// The registers between those of table 357 are faults.
    #[test]
    fn a_read_between_the_registers_has_no_model() {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "SYSINFO");
        let fault = chip.read(0x4000_0008, Size::Word);
        let fault = match fault {
            Err(Fault::Component {
                fault: ComponentFault::Peripheral { peripheral, fault },
                ..
            }) if peripheral == "SYSINFO" => fault,
            other => panic!("expected a fault in SYSINFO, got {other:?}"),
        };
        assert!(matches!(fault, PeripheralFault::NoModel { .. }));
    }
}
