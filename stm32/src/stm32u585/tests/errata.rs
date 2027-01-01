//! The errata of some revisions alone, outside Stop mode: ES0499 rev 12.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::*;
use crate::rcc::u5::tests::pass;
use crate::testing::crystal_place;

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const BDCR: u32 = RCC + 0xF0;
const PWR_DBPR: u32 = 0x4602_0828;
const SRAM2: u32 = 0x2003_0000;
/// RCC_BDCR's LSEON and BDRST, section 11.8.49.
const LSEON: u32 = 1;
const BDRST: u32 = 1 << 16;

fn set(mcu: &mut Standalone, addr: u32, bits: u32) {
    let old = mcu.read(addr, Size::Word).unwrap();
    mcu.write(addr, Size::Word, old | bits).unwrap();
}

/// A chip of `revision` with PWR clocked and DBP set.
fn unlocked(revision: &str) -> Standalone {
    let mut mcu = chip(revision);
    set(&mut mcu, RCC + 0x94, 1 << 2);
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    mcu
}

/// ES0499 rev 12 section 2.2.3: the LSE "may not start or may stop in low drive
/// mode (LSEDRV = 00)", and section 2.2.16: nor "in medium-low drive mode
/// (LSEDRV = 01)". Table 3: on revision X.
#[test]
fn the_lse_with_little_drive_is_a_finding_on_revision_x() {
    for (revision, drive, strikes) in [
        ("X", 0b00, true),
        ("X", 0b01, true),
        ("X", 0b10, false),
        ("X", 0b11, false),
        ("W", 0b00, false),
        ("U", 0b01, false),
    ] {
        let mut mcu = unlocked(revision);
        // The clock of GPIOC.
        set(&mut mcu, RCC + 0x8C, 1 << 2);
        crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
        mcu.sim.allow(FindingKind::Erratum);
        mcu.write(BDCR, Size::Word, drive << 3).unwrap();
        mcu.write(BDCR, Size::Word, drive << 3 | LSEON).unwrap();
        let found = mcu.sim.findings().iter().any(|finding| finding.by.contains("2.2.16"));
        assert_eq!(found, strikes, "{revision} {drive:b}");
    }
}

/// ES0499 rev 12 section 2.2.24: "The SRAM2, PKA SRAM, and the ICACHE memory
/// are erased when the Backup domain software reset (BDRST) bit is set in
/// RCC_BDCR." Table 3: on revision X.
#[test]
fn bdrst_erases_sram2_and_the_pkas_ram_on_revision_x() {
    const PKA: u32 = 0x420C_2000;
    for (revision, expected) in [("X", 0), ("W", 7), ("U", 7)] {
        for ecc in [0, 1] {
            let config = Config::new(device()).revision(revision).unwrap();
            let mut mcu = of(config.option("SRAM2_ECC", ecc).skip_start_up());
            set(&mut mcu, RCC + 0x94, 1 << 2);
            mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
            // PKAEN, and EN of PKA_CR, which INITOK follows.
            set(&mut mcu, RCC + 0x8C, 1 << 19);
            pass(&mut mcu, Time::from_ms(1));
            mcu.write(PKA, Size::Word, 1).unwrap();
            pass(&mut mcu, Time::from_ms(1));
            let words = [SRAM2, SRAM2 + 0x2000, SRAM2 + 0xFFFC, PKA + 0x400];
            let others = [0x2000_1000, 0x2004_0000];
            for addr in words.into_iter().chain(others) {
                mcu.write(addr, Size::Word, 7).unwrap();
            }
            mcu.write(BDCR, Size::Word, BDRST).unwrap();
            pass(&mut mcu, Time::from_ms(2));
            for addr in words {
                let read = mcu.read(addr, Size::Word);
                assert_eq!(read, Ok(expected), "{addr:#x} of revision {revision}");
            }
            for addr in others {
                assert_eq!(mcu.read(addr, Size::Word), Ok(7));
            }
        }
    }
}

/// ES0499 rev 12 section 2.3.1: LPTIM3_IN1 is "protected by LPTIM1SEC instead
/// of LPTIM3SEC". Table 3: on revision X. PC11 has it as AF2.
#[test]
fn lptim3s_inputs_go_by_lptim1sec_on_revision_x() {
    const GPIOC: u32 = 0x4202_0800;
    const TZSC2_SECCFGR1: u32 = 0x4602_3010;
    for (revision, [lptim1, lptim3]) in
        [("X", [Level::Low, Level::High]), ("W", [Level::High, Level::Low])]
    {
        for (bit, expected) in [(3, lptim1), (4, lptim3)] {
            let config = Config::new(device()).revision(revision).unwrap().option("TZEN", 1);
            let mut mcu = of(config.skip_start_up());
            // GPIOCEN and GTZC2EN.
            set(&mut mcu, RCC + 0x8C, 1 << 2);
            set(&mut mcu, RCC + 0x94, 1 << 12);
            // PC11 as AF2 with a pull-up, and not secure.
            mcu.write(GPIOC + 0x24, Size::Word, 2 << 12).unwrap();
            mcu.write(GPIOC + 0x0C, Size::Word, 1 << 22).unwrap();
            mcu.write(GPIOC, Size::Word, !(1 << 22)).unwrap();
            mcu.write(GPIOC + 0x30, Size::Word, 0).unwrap();
            mcu.write(TZSC2_SECCFGR1, Size::Word, 1 << bit).unwrap();
            pass(&mut mcu, Time::from_us(2));
            let input = mcu.nets().find("LPTIM3_IN1").unwrap();
            assert_eq!(mcu.nets().level(input), expected, "{revision} bit {bit}");
        }
    }
}
