//! The clocks of the LPC55S69, against the user manual, UM11126 rev 2.8, and
//! the data sheet, LPC55S6x rev 2.5.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::units::Frequency;

use crate::bench::{ANACTRL, Bench, SYSCON, config};

const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const MAINCLKSELA: u32 = SYSCON + 0x280;
const MAINCLKSELB: u32 = SYSCON + 0x284;
const AHBCLKDIV: u32 = SYSCON + 0x380;
const FMCCR: u32 = SYSCON + 0x400;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const FRO192M_CTRL: u32 = ANACTRL + 0x10;
const FRO192M_STATUS: u32 = ANACTRL + 0x14;

const ENA_12MHZCLK: u32 = 1 << 14;
const ENA_96MHZCLK: u32 = 1 << 30;

/// A chip with ANACTRL clocked, and FLASHTIM for 96 MHz.
fn bench() -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(FMCCR, 8 << 12 | 0x1A);
    b
}

/// Tables 72 and 73: the main clock comes from the 12 MHz FRO after reset.
/// Table 140: FRO1MHZ_CLK_ENA. Table 279: ENA_96MHZCLK is 0 after reset.
#[test]
fn the_main_clock_runs_from_each_output_of_the_fros() {
    let mut b = bench();
    assert_eq!(b.hz(), 12_000_000);
    assert!(b.refusal(MAINCLKSELA, 3).contains("the 96 MHz FRO, which is off"));
    let mut b = bench();
    let ctrl = b.read(FRO192M_CTRL);
    assert_eq!(ctrl, 0x0080_D01A);
    b.write(FRO192M_CTRL, ctrl | ENA_96MHZCLK);
    b.write(MAINCLKSELA, 3);
    assert_eq!((b.read(MAINCLKSELA), b.hz()), (3, 96_000_000));
    b.write(MAINCLKSELA, 0);
    assert_eq!(b.hz(), 12_000_000);
    assert!(b.refusal(MAINCLKSELA, 2).contains("the 1 MHz FRO, which is off"));
    let mut b = bench();
    b.write(CLOCK_CTRL, 1 << 6);
    b.write(MAINCLKSELA, 2);
    assert_eq!(b.hz(), 1_000_000);
}

/// Tables 72 and 73 have no such sources. "the clock being switched to must be
/// running" (section 4.5.34).
#[test]
fn a_main_clock_without_a_source_is_a_fault() {
    for (addr, value, what) in [
        (MAINCLKSELA, 1, "the main crystal oscillator"),
        (MAINCLKSELA, 4, "a source of the main clock that it does not have"),
        (MAINCLKSELA, 8, "a reserved bit"),
        (MAINCLKSELB, 1, "a PLL that is powered down"),
        (MAINCLKSELB, 2, "a PLL that is powered down"),
        (MAINCLKSELB, 4, "a source of the main clock that it does not have"),
        (AHBCLKDIV, 1 << 29, "stopping the system clock"),
        (AHBCLKDIV, 1 << 30, "stopping the system clock"),
        (CLOCK_CTRL, 1 << 10, "a reserved bit"),
        // The clock that runs the system.
        (FRO192M_CTRL, 0x0080_D01A & !ENA_12MHZCLK, "the 12 MHz FRO, which is off"),
        (FRO192M_CTRL, 0x0080_501A, "stops the flash"),
        (FRO192M_CTRL, 0x0080_D01B, "a change of FRO192M_CTRL"),
        (FRO192M_CTRL, 0x0081_D01A, "a DAC_TRIM of FRO192M_CTRL"),
    ] {
        let fault = bench().refusal(addr, value);
        assert!(fault.contains(what), "{addr:#x} {value:#x}: {fault}");
    }
}

/// Table 102: "0: Divide by 1" to "255: Divide by 256".
#[test]
fn ahbclkdiv_divides_the_main_clock_by_one_more() {
    let mut b = bench();
    for (div, hz) in [(1, 6_000_000), (2, 4_000_000), (255, 46_875), (0, 12_000_000)] {
        b.write(AHBCLKDIV, div);
        assert_eq!((b.read(AHBCLKDIV), b.hz()), (div, hz));
    }
}

/// Table 280: CLK_VALID.
#[test]
fn fro192m_status_shows_whether_the_fro_gives_a_clock() {
    let mut b = bench();
    b.write(CLOCK_CTRL, 1 << 6);
    b.write(MAINCLKSELA, 2);
    let ctrl = b.read(FRO192M_CTRL);
    b.write(FRO192M_CTRL, ctrl & !ENA_12MHZCLK);
    assert_eq!(b.read(FRO192M_STATUS) & 1, 0);
    b.write(FRO192M_CTRL, ctrl & !ENA_12MHZCLK | ENA_96MHZCLK);
    assert_eq!(b.read(FRO192M_STATUS) & 1, 1);
}

/// Table 113: the fastest system clock for each FLASHTIM, reached here with the
/// 96 MHz FRO divided.
#[test]
fn a_clock_too_fast_for_flashtim_is_a_finding() {
    let run = |time: u32, div: u32| {
        let mut b = bench();
        b.0.sim.allow(FindingKind::SpeedGrade);
        b.write(FRO192M_CTRL, 0x0080_D01A | ENA_96MHZCLK);
        b.write(AHBCLKDIV, 255);
        b.write(FMCCR, time << 12 | 0x1A);
        b.write(MAINCLKSELA, 3);
        b.write(AHBCLKDIV, div);
        b.findings().len()
    };
    // 96 MHz over 9, 8, 5, 4, 3, 2 and 1.
    for (time, slow, fast) in [(0, 8, 7), (1, 4, 3), (2, 2, 1), (4, 1, 0), (7, 1, 0)] {
        assert_eq!((run(time, slow), run(time, fast)), (0, 1), "FLASHTIM {time}");
    }
    assert_eq!(run(8, 0), 0);
    // So is a shorter access time at the same clock.
    let mut b = bench();
    b.write(FRO192M_CTRL, 0x0080_D01A | ENA_96MHZCLK);
    b.write(MAINCLKSELA, 3);
    b.write(FMCCR, 11 << 12 | 0x1A);
    let fault = b.refusal(FMCCR, 7 << 12 | 0x1A);
    assert!(fault.contains("too fast for the flash's access time"), "{fault}");
}

/// Table 113: FLASHTIM of 0 is for up to 11 MHz, and is the reset value at 12
/// MHz. What the chip does itself is not the firmware's mistake.
#[test]
fn the_access_time_after_reset_is_not_reported() {
    let mut b = Bench::new();
    assert_eq!(b.read(FMCCR), 0x1A);
    b.write(AHBCLKDIV, 1);
    b.write(FMCCR, 0x3A);
    assert_eq!(b.findings(), []);
    assert!(b.refusal(AHBCLKDIV, 0).contains("too fast"));
}

/// Table 113: "Reserved setting, do not use", and reserved bits.
#[test]
fn a_reserved_setting_of_fmccr_is_a_fault() {
    for value in [0x1B, 0x1E, 0x9A, 12 << 12 | 0x1A, 1 << 17 | 0x1A] {
        Bench::new().refusal(FMCCR, value);
    }
}

/// Data sheet tables 29 to 31. The 12 MHz clock is "divided down" from the 96
/// MHz one (section 7.22.1).
#[test]
fn the_fros_run_at_the_frequencies_of_the_data_sheet() {
    let hz = Frequency::from_hz;
    let hz_of = |symbol, value| {
        let mut b = Bench::with(config().param(symbol, hz(value)).unwrap());
        let fro_12m = b.hz();
        b.write(CLOCK_CTRL, 1 << 6);
        b.write(MAINCLKSELA, 2);
        (fro_12m, b.hz())
    };
    assert_eq!(hz_of("fFRO_HF", 94_080_000), (11_760_000, 1_000_000));
    assert_eq!(hz_of("fFRO_HF", 97_920_000), (12_240_000, 1_000_000));
    assert_eq!(hz_of("fFRO_1M", 850_000), (12_000_000, 850_000));
    assert_eq!(hz_of("fFRO_1M", 1_150_000), (12_000_000, 1_150_000));
    assert!(config().param("fFRO_HF", hz(94_000_000)).is_err());
    assert!(config().param("fFRO_1M", hz(1_160_000)).is_err());
    let limits = |value| config().param("fFRO_32K", hz(value));
    assert!(limits(32_110).is_ok() && limits(33_420).is_ok());
    assert!(limits(32_109).is_err() && limits(33_421).is_err());
}

/// Section 4.5: a reset brings the registers back, and with them the clock.
#[test]
fn a_reset_goes_back_to_the_12_mhz_fro() {
    let mut b = bench();
    b.write(FRO192M_CTRL, 0x0080_D01A | ENA_96MHZCLK);
    b.write(MAINCLKSELA, 3);
    assert_eq!(b.hz(), 96_000_000);
    b.0.reset(Reset::Software).unwrap();
    assert_eq!((b.hz(), b.read(MAINCLKSELA), b.read(FMCCR)), (12_000_000, 0, 0x1A));
}
