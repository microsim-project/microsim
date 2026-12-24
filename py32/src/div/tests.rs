//! Tests of the divider against the PY32F040 Reference Manual V0.2 ("RM"), on
//! [`crate::testing`]'s bench.

use microsim_core::FindingKind;

use super::*;
use crate::py32f040::{Config, device};
use crate::testing::{Bench, RCC_AHBENR};

const DIV: u32 = 0x4002_3800;
const RCC_AHBRSTR: u32 = 0x4002_1028;
/// DIVEN in RCC_AHBENR, and DIVRST in RCC_AHBRSTR.
const DIVEN: u32 = 1 << 24;

fn bench() -> Bench {
    let mut b = Bench::with(Config::new(device()), DIV).enable(RCC_AHBENR, DIVEN);
    b.at(10);
    b
}

/// The quotient, the remainder and DIV_STAT of a division.
#[track_caller]
fn divided(sign: u32, dividend: u32, divisor: u32) -> [u32; 3] {
    let mut b = bench();
    b.set(reg::SIGN, sign).set(reg::DEND, dividend).set(reg::SOR, divisor).at(18);
    assert_eq!((b.read(reg::DEND), b.read(reg::SOR)), (dividend, divisor));
    [reg::QUOT, reg::REMD, reg::STAT].map(|offset| b.read(offset))
}

/// The first is the example of RM section 18.3.1.
#[test]
fn an_unsigned_division_gives_the_quotient_and_the_remainder() {
    assert_eq!(divided(0, 0x7250_A3FB, 0x257D), [0x30CA2, 0xEE1, DIV_END]);
    assert_eq!(divided(0, 0xFFFF_FFFE, 2), [0x7FFF_FFFF, 0, DIV_END]);
    assert_eq!(divided(0, 5, 0xFFFF_FFFE), [0, 5, DIV_END]);
}

/// RM section 18.4.5. The first dividend is that of Puya's example
/// Division_signed.
#[test]
fn a_signed_division_rounds_towards_zero() {
    let signed = |dividend: i32, divisor: i32| {
        let [quotient, remainder, status] =
            divided(SIGN, dividend.cast_unsigned(), divisor.cast_unsigned());
        assert_eq!(status, DIV_END);
        (quotient.cast_signed(), remainder.cast_signed())
    };
    assert_eq!(signed(-0x7250_A3FB, 0x257D), (-0x30CA2, -0xEE1));
    assert_eq!(signed(7, -2), (-3, 1));
    assert_eq!(signed(-7, -2), (3, -1));
}

/// RM section 18.2: "8 clock cycles to complete a division operation". Section
/// 18.3.1: until then "the CPU will read the last calculated value".
#[test]
fn a_division_takes_8_cycles_in_which_the_last_results_stay() {
    let mut b = bench();
    assert_eq!(b.read(reg::STAT), 0);
    b.set(reg::DEND, 100).set(reg::SOR, 7).at(17);
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD), b.read(reg::STAT)), (0, 0, 0));
    b.at(18);
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD), b.read(reg::STAT)), (14, 2, DIV_END));
    b.set(reg::SOR, 9).at(25);
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD), b.read(reg::STAT)), (14, 2, 0));
    b.at(26);
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD), b.read(reg::STAT)), (11, 1, DIV_END));
}

/// RM section 18.3.1: "the division operation ends immediately and the quotient
/// and remainder are set to zero at the same time", and DIV_ZERO is set.
#[test]
fn a_division_by_zero_ends_at_once_with_a_warning() {
    let mut b = bench();
    b.set(reg::DEND, 100).set(reg::SOR, 7).at(20).set(reg::SOR, 0);
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD)), (0, 0));
    assert_eq!(b.read(reg::STAT), DIV_END | DIV_ZERO);
    b.set(reg::SOR, 10).at(30);
    assert_eq!((b.read(reg::QUOT), b.read(reg::STAT)), (10, DIV_END));
}

/// RM section 18.2: "The data in the register cannot be changed while the
/// current division is not finished".
#[test]
fn a_write_during_a_division_is_lost_and_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Busy);
    b.set(reg::DEND, 100).set(reg::SOR, 7).at(12);
    b.set(reg::DEND, 5).set(reg::SOR, 5).set(reg::SIGN, 1).at(18);
    // The same finding in a row counts once.
    assert_eq!(b.mcu.sim.findings().len(), 1);
    assert_eq!((b.read(reg::DEND), b.read(reg::SOR), b.read(reg::SIGN)), (100, 7, 0));
    assert_eq!((b.read(reg::QUOT), b.read(reg::REMD)), (14, 2));
}

#[test]
fn what_the_manual_does_not_describe_is_refused() {
    let mut b = bench();
    b.set(reg::SIGN, 1).set(reg::DEND, 0x8000_0000);
    assert!(b.refused(reg::SOR, u32::MAX).contains("0x8000_0000 by -1"));
    for (offset, value, what) in [
        (reg::SIGN, 2, "reserved bit"),
        (reg::QUOT, 0, "a result"),
        (reg::REMD, 0, "a result"),
        (reg::STAT, 0, "read-only"),
    ] {
        assert!(bench().refused(offset, value).contains(what), "{offset:#x}");
    }
    let mut b = Bench::with(Config::new(device()), DIV);
    assert!(b.unreadable(reg::STAT).contains("clock disabled"));
}

/// RM section 8.5.10: DIVRST.
#[test]
fn a_reset_by_rcc_resets_the_divider() {
    let mut b = bench();
    b.set(reg::DEND, 100).set(reg::SOR, 7).at(30);
    b.mcu.write(RCC_AHBRSTR, Size::Word, DIVEN).unwrap();
    b.mcu.write(RCC_AHBRSTR, Size::Word, 0).unwrap();
    let all = [reg::DEND, reg::SOR, reg::QUOT, reg::REMD, reg::SIGN, reg::STAT];
    assert_eq!(all.map(|offset| b.read(offset)), [0, 1, 0, 0, 0, 0]);
}
