//! What the RP2350's SYSINFO tells firmware about the chip.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_riscv::Size;
use microsim_rp::rp2350::{Config, Param, Standalone, device};

use crate::rp2350::{CLR, chip, config, rom, unmodelled};

const CHIP_ID: u32 = 0x4000_0000;
const PACKAGE_SEL: u32 = 0x4000_0004;
const PLATFORM: u32 = 0x4000_0008;
const GITREF_RP2350: u32 = 0x4000_0014;

/// RESET of RESETS, in which SYSINFO is bit 21 (table 567).
const RESETS: u32 = 0x4002_0000;
const SYSINFO: u32 = 1 << 21;

/// The chip with SYSINFO out of reset.
fn released(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.write(RESETS + CLR, Size::Word, SYSINFO).unwrap();
    mcu
}

/// Table 1425: REVISION, bits 31 to 28, is 3, PART, bits 27 to 12, 4,
/// MANUFACTURER, bits 11 to 1, 0x493 and STOP_BIT 1. "Stepping A2 is identified
/// by a CHIP_ID.REVISION value of 0x2", and both A3 and A4 by one of 0x3
/// (appendix C).
#[test]
fn chip_id_names_the_revision_of_the_chip() {
    for (revision, chip_id) in [("A2", 0x2000_4927), ("A3", 0x3000_4927), ("A4", 0x3000_4927)] {
        let mut mcu = released(config().revision(revision).unwrap());
        assert_eq!(mcu.read(CHIP_ID, Size::Word), Ok(chip_id), "{revision}");
    }
}

/// Table 1426: "0 = QFN80, 1 = QFN60". The RP2350A is the one in a QFN-60
/// (section 1.2).
#[test]
fn package_sel_names_the_package_of_the_part() {
    for (part, package) in [("RP2350A", 1), ("RP2350B", 0)] {
        let config = Config::new(device(), &rom()).part(part).params(Param::Typical);
        assert_eq!(released(config).read(PACKAGE_SEL, Size::Word), Ok(package), "{part}");
    }
}

/// Section 12.15.1.1 says of PLATFORM that it "will always read as 1", and its
/// description that it "is always ASIC", which is bit 1 of table 1427. Table
/// 1428 gives GITREF_RP2350 no value.
#[test]
fn the_registers_without_a_known_value_are_not_read() {
    let mut mcu = released(config());
    let platform = "a read of PLATFORM, on which the datasheet disagrees";
    assert_eq!(unmodelled(mcu.read(PLATFORM, Size::Word)), ("SYSINFO".into(), platform));
    let gitref = "a read of GITREF_RP2350, whose value the datasheet does not give";
    assert_eq!(unmodelled(mcu.read(GITREF_RP2350, Size::Word)), ("SYSINFO".into(), gitref));
}

/// Tables 1425 to 1428 have every field read-only.
#[test]
fn a_write_to_a_register_is_not_modelled() {
    let mut mcu = released(config());
    for register in [CHIP_ID, PACKAGE_SEL, PLATFORM, GITREF_RP2350] {
        let what = "a write to a read-only register";
        assert_eq!(unmodelled(mcu.write(register, Size::Word, 0)), ("SYSINFO".into(), what));
    }
}

/// RESETS holds SYSINFO in reset from power-up (table 567).
#[test]
fn chip_id_is_not_read_while_held_in_reset() {
    let what = "a read while RESETS holds it in reset";
    assert_eq!(unmodelled(chip().read(CHIP_ID, Size::Word)), ("SYSINFO".into(), what));
}
