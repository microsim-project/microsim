//! The crystal oscillators and the 32 kHz clocks of the LPC55S69, against the
//! user manual, UM11126 rev 2.8, and the data sheet, LPC55S6x rev 2.5.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;

use crate::bench::{ANACTRL, Bench, PMC, RTC, SYSCON};

const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const MAINCLKSELA: u32 = SYSCON + 0x280;
const MAINCLKSELB: u32 = SYSCON + 0x284;
const FMCCR: u32 = SYSCON + 0x400;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const XO32M_CTRL: u32 = ANACTRL + 0x20;
const XO32M_STATUS: u32 = ANACTRL + 0x24;
const STATUSCLK: u32 = PMC + 0x74;
const RTCOSC32K: u32 = PMC + 0x98;
const PDRUNCFG0: u32 = PMC + 0xB8;
const PDRUNCFGSET0: u32 = PMC + 0xC0;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;

const PDEN_FRO32K: u32 = 1 << 6;
const PDEN_XTAL32K: u32 = 1 << 7;
const PDEN_XTAL32M: u32 = 1 << 8;
const PDEN_LDOXO32M: u32 = 1 << 20;
const CLKIN_ENA: u32 = 1 << 5;
const ENABLE_SYSTEM_CLK_OUT: u32 = 1 << 24;

/// A chip with a crystal of `hz` between XTAL32M_P and XTAL32M_N, as section
/// 12.4.1.1 has it: "there is no need to add some capacitance on PCB".
fn on_crystal(hz: u64) -> Bench {
    let mut b = Bench::new();
    b.crystal_add("XTAL32M", hz, Some(Time::from_us(300)));
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(FMCCR, 2 << 12 | 0x1A);
    b
}

/// Table 311: PDEN_XTAL32M and PDEN_LDOXO32M. Table 283: XO_READY. Table 282:
/// ENABLE_SYSTEM_CLK_OUT. Table 140: CLKIN_ENA. Table 72: CLKIN.
#[test]
fn the_main_clock_runs_from_a_crystal_once_it_is_ready() {
    let mut b = on_crystal(16_000_000);
    b.write(PDRUNCFGCLR0, PDEN_LDOXO32M);
    b.write(PDRUNCFGCLR0, PDEN_XTAL32M);
    b.wait(Time::from_us(299)).unwrap();
    assert_eq!(b.read(XO32M_STATUS), 0);
    b.wait(Time::from_us(2)).unwrap();
    assert_eq!(b.read(XO32M_STATUS), 1);
    let ctrl = b.read(XO32M_CTRL);
    b.write(XO32M_CTRL, ctrl | ENABLE_SYSTEM_CLK_OUT);
    b.write(CLOCK_CTRL, CLKIN_ENA);
    b.write(MAINCLKSELA, 1);
    assert_eq!(b.hz(), 16_000_000);
    // It runs the system, so it has to go on running.
    for (addr, value) in
        [(PDRUNCFGSET0, PDEN_XTAL32M), (CLOCK_CTRL, 0), (XO32M_CTRL, ctrl), (PDRUNCFG0, 0xDE_FFC4)]
    {
        assert!(b.refusal(addr, value).contains("the main crystal oscillator"), "{addr:#x}");
    }
}

#[test]
fn a_main_clock_from_a_crystal_that_is_not_ready_or_not_enabled_is_a_fault() {
    let ready = |wait| {
        let mut b = on_crystal(16_000_000);
        b.write(PDRUNCFGCLR0, PDEN_LDOXO32M | PDEN_XTAL32M);
        b.wait(Time::from_us(wait)).unwrap();
        b
    };
    let select = |b: &mut Bench| b.refusal(MAINCLKSELA, 1);
    let mut b = ready(200);
    b.write(XO32M_CTRL, 0x0021_428A | ENABLE_SYSTEM_CLK_OUT);
    b.write(CLOCK_CTRL, CLKIN_ENA);
    assert!(select(&mut b).contains("does not run or not yet"));
    let mut b = ready(400);
    b.write(CLOCK_CTRL, CLKIN_ENA);
    assert!(select(&mut b).contains("ENABLE_SYSTEM_CLK_OUT"));
    let mut b = ready(400);
    b.write(XO32M_CTRL, 0x0021_428A | ENABLE_SYSTEM_CLK_OUT);
    assert!(select(&mut b).contains("CLKIN_ENA"));
    // The oscillator does not start without its regulator.
    let mut b = on_crystal(16_000_000);
    b.write(PDRUNCFGCLR0, PDEN_XTAL32M);
    b.wait(Time::from_us(1000)).unwrap();
    assert_eq!(b.read(XO32M_STATUS), 0);
}

/// Data sheet section 7.22.1: "an operating frequency of 16 MHz to 32 MHz".
#[test]
fn the_main_crystal_has_16_to_32_mhz() {
    for hz in [16_000_000, 32_000_000] {
        on_crystal(hz).write(PDRUNCFGCLR0, PDEN_LDOXO32M | PDEN_XTAL32M);
    }
    for hz in [15_999_999, 32_000_001] {
        let fault = on_crystal(hz).refusal(PDRUNCFGCLR0, PDEN_LDOXO32M | PDEN_XTAL32M);
        assert!(fault.contains("PMC") && fault.contains("16 to 32 MHz"), "{fault}");
    }
    let fault = Bench::new().refusal(PDRUNCFGCLR0, PDEN_LDOXO32M | PDEN_XTAL32M);
    assert!(fault.contains("without a crystal between XTAL32M_P and XTAL32M_N"), "{fault}");
}

/// Table 282: the bypass and the slave mode have no model. The rest tunes the
/// oscillator.
#[test]
fn xo32m_ctrl_keeps_the_tuning_of_the_crystal_and_refuses_the_bypass() {
    let mut b = on_crystal(16_000_000);
    b.write(XO32M_CTRL, 0x0080_7F6C);
    assert_eq!(b.read(XO32M_CTRL), 0x0080_7F6C);
    for bit in [0, 4, 22, 25] {
        let fault = on_crystal(16_000_000).refusal(XO32M_CTRL, 0x0021_428A | 1 << bit);
        assert!(fault.contains("a reserved bit of XO32M_CTRL"), "{fault}");
    }
}

/// Table 311: PDEN_FRO32K. Table 309: SEL is the FRO after reset. Table 73: the
/// main clock can come from the 32 kHz clock.
#[test]
fn the_main_clock_runs_from_the_32_khz_fro() {
    let mut b = Bench::new();
    b.rtc_oscillator_off();
    b.write(PDRUNCFGCLR0, PDEN_FRO32K);
    b.write(MAINCLKSELB, 3);
    assert_eq!(b.hz(), 32_768);
    assert!(b.refusal(PDRUNCFGSET0, PDEN_FRO32K).contains("the 32 kHz FRO, which is off"));
}

/// Table 311: the FRO "will be automatically enabled when: the RTC_OSP_PD bit
/// in RTC control register = 0 and the SEL bit in RTCOSC32K register = 0", as
/// after reset.
#[test]
fn the_rtc_has_the_32_khz_fro_run() {
    let mut b = Bench::new();
    b.write(MAINCLKSELB, 3);
    assert_eq!(b.hz(), 32_768);
    b.write(SYSCON + 0x220, 1 << 23);
    b.write(RTC, 0);
    assert!(b.refusal(RTC, 1 << 8).contains("the 32 kHz FRO, which is off"));
}

/// Table 311: PDEN_XTAL32K. Table 307: XTAL32KOK, and XTAL32KOSCFAILURE, "Write
/// '1' to clear". Table 309: SEL.
#[test]
fn the_32_khz_clock_comes_from_a_crystal_once_it_runs() {
    let mut b = Bench::new();
    b.crystal_add("XTAL32K", 32_768, Some(Time::from_us(2_000)));
    assert_eq!(b.read(STATUSCLK), 6);
    b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
    let dividers = b.read(RTCOSC32K);
    b.write(RTCOSC32K, dividers | 1);
    b.wait(Time::from_us(1_990)).unwrap();
    assert_eq!(b.read(STATUSCLK), 6);
    b.wait(Time::from_us(20)).unwrap();
    assert_eq!(b.read(STATUSCLK), 7);
    b.write(STATUSCLK, 4);
    assert_eq!(b.read(STATUSCLK), 3);
    b.write(MAINCLKSELB, 3);
    assert_eq!(b.hz(), 32_768);
    // The FRO of 32 kHz is off.
    b.rtc_oscillator_off();
    assert!(b.refusal(RTCOSC32K, dividers).contains("the 32 kHz FRO, which is off"));
}

/// Table 307: XTAL32KOK is "Not OK when read as '0'".
/// `CLOCK_EnableUsbhs0PhyPllClock` of NXP's SDK powers the oscillator up on any
/// board.
#[test]
fn the_32_khz_oscillator_does_not_run_without_a_crystal() {
    let mut b = Bench::new();
    b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
    b.wait(Time::from_ms(2000)).unwrap();
    assert_eq!(b.read(STATUSCLK) & 1, 0);
    b.write(RTCOSC32K, 0x03FF_0009);
    assert!(b.refusal(MAINCLKSELB, 3).contains("the 32 kHz crystal oscillator"));
}

#[test]
fn a_32_khz_crystal_of_another_frequency_is_a_fault() {
    let mut b = Bench::new();
    b.crystal_add("XTAL32K", 100_000, None);
    assert!(b.refusal(PDRUNCFGCLR0, PDEN_XTAL32K).contains("other than 32.768 kHz"));
}

/// Tables 311 to 313: PDRUNCFG0 is reset by every reset. Tables 307 and 309:
/// STATUSCLK and RTCOSC32K are "Reset by: PoR, Brown Out Detectors reset".
#[test]
fn a_software_reset_powers_the_oscillators_down_and_keeps_the_selection() {
    let mut b = Bench::new();
    b.crystal_add("XTAL32K", 32_768, None);
    b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
    b.write(RTCOSC32K, 0x03FF_0009);
    b.write(STATUSCLK, 4);
    b.0.reset(Reset::Software).unwrap();
    assert_eq!((b.read(PDRUNCFG0), b.read(RTCOSC32K)), (0xDE_FFC4, 0x03FF_0009));
    assert_eq!(b.read(STATUSCLK), 2);
    assert!(b.refusal(MAINCLKSELB, 3).contains("the 32 kHz crystal oscillator"));
    b.0.reset(Reset::PowerOn).unwrap();
    assert_eq!((b.read(RTCOSC32K), b.read(STATUSCLK)), (0x03FF_0008, 6));
}

/// Table 311: reserved bits, and table 309: the dividers of the RTC's clocks.
#[test]
fn a_change_of_what_has_no_model_in_the_pmc_is_a_fault() {
    for (addr, value) in [
        (PDRUNCFG0, 0xDE_FFC0),
        (PDRUNCFG0, 0xFE_FFC4),
        (RTCOSC32K, 0x03FF_000A),
        (RTCOSC32K, 0x43FF_0008),
    ] {
        assert!(Bench::new().refusal(addr, value).contains("PMC: a change of"), "{value:#x}");
    }
    // The set and clear registers reach the bits that "are implemented".
    let mut b = Bench::new();
    b.write(PDRUNCFGCLR0, 0x0002_0004);
    b.write(PDRUNCFGSET0, 0xFF00_0000);
    assert_eq!(b.read(PDRUNCFG0), 0xDE_FFC4);
}
