//! Tests of what Puya's application note AN1065 V1.6 section 7 warns of, on
//! [`crate::testing`]'s bench.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32f030::{Config, Standalone, device, part};
use crate::testing::{Bench, RCC_APBENR1};

const RCC: u32 = 0x4002_1000;
const TIM3: u32 = 0x4000_0400;
/// TIM3's bit in RCC_APBENR1 and RCC_APBRSTR1: RM sections 8.6.11 and 8.6.15.
const TIM3EN: u32 = 1 << 1;

/// What the errata found so far say.
fn errata(mcu: &Standalone) -> Vec<&'static str> {
    let findings = mcu.sim.findings().iter();
    let errata = findings.filter(|finding| finding.kind == FindingKind::Erratum);
    errata.map(|finding| finding.by).collect()
}

/// AN1065: "The PLL can only multiply 24 MHz to 48 MHz". DS table 5-17 has it
/// take 16 MHz too, so it runs, with a finding.
#[test]
fn a_pll_input_other_than_24_mhz_is_a_finding() {
    for (fs, found) in [(2, 1), (4, 0)] {
        let mut b = Bench::new(RCC);
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(ICSCR, LSI_TRIM_RESET | FACTORY[fs].1).set(CR, HSION | PLLON);
        assert_eq!(errata(&b.mcu).len(), found, "HSI_FS {fs}");
        assert!(errata(&b.mcu).iter().all(|by| by.contains("24 MHz")));
    }
}

/// AN1065: "Division through RCC_CR->HSIDIV is not supported. (Only the E
/// version has this problem)", in translation. It does not say what the chip
/// does, so the model divides, with a finding.
#[test]
fn a_division_of_the_hsi_is_a_finding_on_the_e_parts() {
    for (name, found) in [("PY32F030K28T6", 0), ("PY32F030K28T6-E", 1), ("PY32F030E16U6-E", 1)] {
        let config = Config::new(Box::leak(Box::new(part(name).unwrap()))).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        mcu.sim.allow(FindingKind::Erratum);
        mcu.write(RCC + CR, Size::Word, HSION).unwrap();
        assert_eq!(errata(&mcu).len(), 0, "{name} without a division");
        let undivided = mcu.chip.clock().hz();
        mcu.write(RCC + CR, Size::Word, HSION | 1 << 11).unwrap();
        assert_eq!(errata(&mcu).len(), found, "{name}");
        assert!(errata(&mcu).iter().all(|by| by.contains("HSIDIV")));
        let hz = mcu.chip.clock().hz();
        assert!(hz.abs_diff(undivided / 2) <= 1, "{name}: {hz} Hz of {undivided} Hz");
    }
}

/// An HSI that is off is off at each of its frequencies, and one at 24 MHz is
/// what the PLL takes, nominally. DS table 5-15 has it 7.94 to 8.06 MHz at 25
/// °C with HSI_FS at 001.
#[test]
fn an_hsi_that_is_off_is_as_far_off_at_every_setting() {
    let config = Config::new(device()).param("fHSI", "8.04 MHz").unwrap();
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 8_040_000);
    let settings = FACTORY.map(|(_, word)| {
        mcu.write(RCC + ICSCR, Size::Word, LSI_TRIM_RESET | word).unwrap();
        mcu.chip.clock().hz()
    });
    assert_eq!(settings, [4_020_000, 8_040_000, 16_080_000, 22_230_600, 24_120_000]);
    mcu.write(RCC + CR, Size::Word, HSION | PLLON).unwrap();
    assert_eq!(errata(&mcu), <[&str; 0]>::default());
}

/// AN1065: with an APB prescaler of n above 1, "add (n + 2) NOPs after a
/// module's reset, before its registers can be read or written". A load right
/// after the write that ends the reset is one cycle after it.
#[test]
fn an_early_access_after_a_reset_with_an_apb_prescaler_is_a_finding() {
    for (ppre, wait) in [(0, 0), (0b100, 5), (0b101, 7), (0b110, 11), (0b111, 19)] {
        for cycles in [2, wait.max(3) - 1, wait.max(2)] {
            let mut b = Bench::new(TIM3).enable(RCC_APBENR1, TIM3EN);
            b.mcu.sim.allow(FindingKind::Erratum);
            b.or(RCC + CFGR, ppre << 12).at(100).or(RCC + APBRSTR1, TIM3EN);
            b.mcu.write(RCC + APBRSTR1, Size::Word, 0).unwrap();
            b.at(100 + cycles).read(0);
            let found = usize::from(cycles < wait);
            assert_eq!(errata(&b.mcu).len(), found, "PPRE {ppre:03b}, {cycles} cycles");
        }
    }
}

/// The NOPs of AN1065 in firmware, with the prescaler at 2.
#[test]
fn four_nops_after_a_reset_are_enough_with_the_prescaler_at_2() {
    let three = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021000 @ RCC
            ldr r5, =0x40000400 @ TIM3
            movs r1, #4
            lsls r1, #12
            str r1, [r0, #0x08] @ CFGR: PPRE by 2
            movs r1, #2
            movs r2, #0
            str r1, [r0, #0x3C] @ APBENR1: TIM3
            str r1, [r0, #0x2C] @ APBRSTR1: TIM3
            str r2, [r0, #0x2C]
            nop
            nop
            nop
            ldr r1, [r5]
            b .
        "
    );
    let four = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021000 @ RCC
            ldr r5, =0x40000400 @ TIM3
            movs r1, #4
            lsls r1, #12
            str r1, [r0, #0x08] @ CFGR: PPRE by 2
            movs r1, #2
            movs r2, #0
            str r1, [r0, #0x3C] @ APBENR1: TIM3
            str r1, [r0, #0x2C] @ APBRSTR1: TIM3
            str r2, [r0, #0x2C]
            nop
            nop
            nop
            nop
            ldr r1, [r5]
            b .
        "
    );
    for (program, found) in [(three, 1), (four, 0)] {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        mcu.sim.allow(FindingKind::Erratum);
        mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
        mcu.advance_to(Time::from_us(20)).unwrap();
        assert_eq!(errata(&mcu).len(), found);
    }
}
