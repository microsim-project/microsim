//! Tests of RAMCFG on the STM32U545, on the whole chip: RM0456 rev 7 chapter 6.

use microsim_core::Fault;
use microsim_core::sim::Time;

use super::*;
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::Standalone;

const RAMCFG: u32 = 0x4002_6000;
const RCC: u32 = 0x4602_0C00;
const RCC_ICSCR1: u32 = RCC + 0x08;
const RCC_AHB1ENR: u32 = RCC + 0x88;
const RCC_AHB3ENR: u32 = RCC + 0x94;
const PWR_VOSR: u32 = 0x4602_080C;
const FLASH_ACR: u32 = 0x4002_2000;

const M1: u32 = 0;
const M2: u32 = STRIDE;
const M4: u32 = 3 * STRIDE;
const M5: u32 = 4 * STRIDE;
/// WSC with one wait state.
const ONE: u32 = 1 << 16;

/// The chip with RAMCFG and PWR clocked, and one wait state of the flash.
fn with_ramcfg() -> Standalone {
    let mut mcu = chip();
    // Section 11.8.29: RAMCFGEN is bit 17.
    mcu.write(RCC_AHB1ENR, Size::Word, 0xD002_0100).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, 1 << 31 | 1 << 2).unwrap();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap();
    mcu
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(RAMCFG + offset, Size::Word, value)
}

fn refusal<T>(what: &'static str) -> Result<T, Fault> {
    refusal_of("RAMCFG", what)
}

/// Have the MSIS run in `range`: 1 is 24 MHz, 2 is 16 MHz and 4 is 4 MHz
/// (section 11.4.3).
fn msis_set(mcu: &mut Standalone, range: u32) {
    mcu.write(RCC_ICSCR1, Size::Word, range << 28 | 4 << 24 | 1 << 23).unwrap();
}

fn findings(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// Section 6.6: the reset values, and WSC in section 6.6.1.
#[test]
fn the_registers_start_at_0_and_keep_wsc() {
    let mut mcu = with_ramcfg();
    for register in REGISTERS {
        let address = RAMCFG + register.offset;
        assert_eq!(mcu.read(address, Size::Word), Ok(0), "{}", register.name);
    }
    for (memory, wsc) in [(M1, 1), (M2, 7), (M4, 2), (M5, 3)] {
        write(&mut mcu, memory + CR, wsc << 16).unwrap();
    }
    for (memory, wsc) in [(M1, 1), (M2, 7), (M4, 2), (M5, 3)] {
        assert_eq!(mcu.read(RAMCFG + memory + CR, Size::Word), Ok(wsc << 16));
    }
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, 0xD002_0100).unwrap();
    assert_eq!(mcu.read(RAMCFG + M2 + CR, Size::Word), Ok(0));
}

/// Table 47: in range 4, no wait state up to 16 MHz and one up to 25 MHz.
#[test]
fn the_srams_need_a_wait_state_above_16_mhz_in_range_4() {
    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    msis_set(&mut mcu, 2);
    assert_eq!(findings(&mcu), []);
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);

    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    write(&mut mcu, M1 + CR, ONE).unwrap();
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade], "SRAM2 needs one too");

    let mut mcu = with_ramcfg();
    write(&mut mcu, M1 + CR, ONE).unwrap();
    write(&mut mcu, M2 + CR, ONE).unwrap();
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), []);
    mcu.sim.allow(FindingKind::SpeedGrade);
    write(&mut mcu, M2 + CR, 0).unwrap();
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

/// Table 47: range 3 and above need no wait states.
#[test]
fn a_change_of_the_voltage_range_counts_too() {
    let mut mcu = with_ramcfg();
    mcu.sim.allow(FindingKind::SpeedGrade);
    mcu.write(PWR_VOSR, Size::Word, 1 << 16).unwrap();
    pass(&mut mcu, Time::from_us(100));
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), []);
    mcu.write(PWR_VOSR, Size::Word, 0).unwrap();
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

/// Sections 6.6.6, 6.6.9 and 6.6.10: the flags may be cleared, and the keys
/// written.
#[test]
fn clearing_flags_and_writing_keys_is_allowed() {
    let mut mcu = with_ramcfg();
    for (offset, value) in
        [(M2 + ICR, 0b11), (M2 + ECCKEYR, 0xAE), (M1 + ERKEYR, 0xCA), (M1 + ERKEYR, 0x53)]
    {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(mcu.read(RAMCFG + offset, Size::Word), Ok(0));
    }
}

/// Sections 11.8.21 and 6.6.1: RCC_AHB1RSTR's RAMCFGRST, bit 17, puts WSC back
/// to 0.
#[test]
fn a_reset_of_ramcfg_alone_takes_the_wait_states_away() {
    let mut mcu = with_ramcfg();
    write(&mut mcu, M1 + CR, ONE).unwrap();
    write(&mut mcu, M2 + CR, ONE).unwrap();
    assert_eq!(mcu.read(RAMCFG + M1 + CR, Size::Word), Ok(ONE));
    for reset in [1 << 17, 0] {
        mcu.write(RCC + 0x60, Size::Word, reset).unwrap();
    }
    assert_eq!(mcu.read(RAMCFG + M1 + CR, Size::Word), Ok(0));
    // Range 4 above 16 MHz needs them.
    mcu.sim.allow(FindingKind::SpeedGrade);
    msis_set(&mut mcu, 1);
    assert_eq!(findings(&mcu), [FindingKind::SpeedGrade]);
}

#[test]
fn what_ramcfg_does_not_model_is_refused() {
    let off = "RAMCFG with its clock disabled in RCC_AHB1ENR";
    assert_eq!(chip().read(RAMCFG, Size::Word), refusal(off));
    let mut mcu = with_ramcfg();
    let narrow = "an access to RAMCFG narrower than a word";
    assert_eq!(mcu.read(RAMCFG, Size::Byte), refusal(narrow));
    for (offset, value, what) in [
        (M1 + CR, SRAMER, "erasing an SRAM (RAMCFG_MxCR SRAMER)"),
        (M2 + CR, ECCE, "the ECC of an SRAM (RAMCFG_MxCR ECCE and ALE)"),
        (M2 + CR, ALE, "the ECC of an SRAM (RAMCFG_MxCR ECCE and ALE)"),
        (M1 + CR, 1 << 1, "setting a reserved bit of RAMCFG_MxCR"),
        (M2 + IER, 1, "the interrupts of the ECC (RAMCFG_MxIER)"),
        (M2 + WPR1, 1, "write protection of SRAM2 (RAMCFG_M2WPR1 and RAMCFG_M2WPR2)"),
        (M2 + WPR2, 1, "write protection of SRAM2 (RAMCFG_M2WPR1 and RAMCFG_M2WPR2)"),
        (M2 + ICR, 1 << 2, "setting a reserved bit of RAMCFG_MxICR"),
        (M1 + ERKEYR, 1 << 8, "setting a reserved bit of a key register of RAMCFG"),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what), "{offset:#x}");
    }
    // The chip has no SRAM3.
    assert!(write(&mut mcu, 2 * STRIDE, 0).is_err());
}
