//! Tests of SYSCFG on the STM32U545, on the whole chip: RM0456 rev 7 chapter
//! 15.

use microsim_core::Fault;

use super::*;
use crate::rcc::u5::tests::{chip, refusal_of};
use crate::stm32u545::Standalone;

const SYSCFG: u32 = 0x4600_0400;
/// Section 11.8.36: SYSCFGEN is bit 1.
const APB3ENR: u32 = 0x4602_0CA8;

/// The chip with SYSCFG clocked.
fn with_syscfg() -> Standalone {
    let mut mcu = chip();
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    mcu
}

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(SYSCFG + offset, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(SYSCFG + offset, Size::Word, value)
}

/// SYSCFG refusing something it does not model.
fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("SYSCFG", what)
}

/// The reset values of section 15.3.
#[test]
fn the_registers_start_at_their_reset_values() {
    let mut mcu = with_syscfg();
    for (offset, value) in [
        (SECCFGR, 0),
        (CFGR1, 0),
        (FPUIMR, 0x1F),
        (CNSLCKR, 0),
        (CSLCKR, 0),
        (CFGR2, 0),
        (CCCSR, 0xA),
        (CCVR, 0),
        (CCCR, 0x7878),
        (RSSCMDR, 0),
    ] {
        assert_eq!(read(&mut mcu, offset), value, "{offset:#X}");
    }
}

/// Section 15.2.2, table 131, and sections 15.3.1, 15.3.5 and 15.3.11: "When
/// the system is not secure (TZEN = 0), this register is RAZ/WI."
#[test]
fn the_registers_of_secure_code_read_0_and_ignore_writes() {
    let mut mcu = with_syscfg();
    for offset in [SECCFGR, CSLCKR, RSSCMDR] {
        write(&mut mcu, offset, 1).unwrap();
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#X}");
    }
}

/// Sections 15.3.2, 15.3.3, 15.3.8 and 15.3.10. RDY1 and RDY2 of SYSCFG_CCCSR
/// are read-only.
#[test]
fn the_registers_keep_what_is_written() {
    let mut mcu = with_syscfg();
    for (offset, value, reads) in [
        (CFGR1, 0x000F_0000, 0x000F_0000),
        (FPUIMR, 0x3F, 0x3F),
        (CCCSR, 0x302, 0x002),
        (CCCR, 0x1234, 0x1234),
    ] {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), reads, "{offset:#X}");
    }
}

/// Section 15.3.6: each lock bit "is set by software and cleared only by a
/// system reset".
#[test]
fn the_locks_of_cfgr2_are_set_only_until_a_reset() {
    let mut mcu = with_syscfg();
    write(&mut mcu, CFGR2, 0b0001).unwrap();
    write(&mut mcu, CFGR2, 0b1010).unwrap();
    write(&mut mcu, CFGR2, 0).unwrap();
    assert_eq!(read(&mut mcu, CFGR2), 0b1011);
    mcu.reset(Reset::External).unwrap();
    mcu.write(APB3ENR, Size::Word, 1 << 1).unwrap();
    assert_eq!(read(&mut mcu, CFGR2), 0);
}

#[test]
fn what_syscfg_does_not_model_is_refused() {
    let switches = "the supply of the analog switches (SYSCFG_CFGR1 BOOSTEN, ANASWVDD)";
    let cells = "an I/O compensation cell (SYSCFG_CCCSR EN1, EN2)";
    let core = "locking the MPU or VTOR (SYSCFG_CNSLCKR)";
    let mut mcu = with_syscfg();
    for (offset, value, what) in [
        (CFGR1, 1 << 8, switches),
        (CFGR1, 1 << 9, switches),
        // SRAMCACHED, for the larger chips' DCACHE2.
        (CFGR1, 1 << 28, "setting a reserved bit of SYSCFG_CFGR1"),
        (FPUIMR, 1 << 6, "setting a reserved bit of SYSCFG_FPUIMR"),
        (CNSLCKR, 1 << 0, core),
        (CNSLCKR, 1 << 1, core),
        (CNSLCKR, 1 << 2, "setting a reserved bit of SYSCFG_CNSLCKR"),
        (CFGR2, 1 << 2, "locking the PVD, which has no model (SYSCFG_CFGR2 PVDL)"),
        (CFGR2, 1 << 4, "setting a reserved bit of SYSCFG_CFGR2"),
        (MESR, 1, ERASE_STATUS),
        (CCCSR, 1 << 0, cells),
        (CCCSR, 1 << 2, cells),
        (CCCSR, 1 << 5, "setting a reserved bit of SYSCFG_CCCSR"),
        (CCCR, 1 << 16, "setting a reserved bit of SYSCFG_CCCR"),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what));
    }
    assert_eq!(mcu.read(SYSCFG + MESR, Size::Word), refusal(ERASE_STATUS));
    let narrow = "an access to SYSCFG narrower than a word";
    assert_eq!(mcu.read(SYSCFG + CFGR1, Size::Half), refusal(narrow));
}

#[test]
fn syscfg_needs_its_clock() {
    let mut mcu = chip();
    let off = "SYSCFG with its clock disabled in RCC_APB3ENR";
    assert_eq!(mcu.read(SYSCFG + CFGR1, Size::Word), refusal(off));
}
