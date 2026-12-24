//! RCC on the STM32G0, as the STM32G071 has it: RM0444 rev 6 section 5.

use super::*;
use crate::stm32g071;

/// RCC_BDCR's offset, which is RCC_CSR1's on the C0.
const BDCR: u32 = CSR1;
/// RCC_BDCR's LSEDRV, which has two bits on the G0.
const LSEDRV: u32 = 0b11 << 3;

/// RCC of the STM32G071, with an LSE crystal.
fn g0() -> Bench {
    let mut b = bench_of(stm32g071::device());
    add_crystal(&mut b.sim, b.shared.lse_pins.as_ref(), 32_768, Time::from_ms(1));
    b
}

/// RM0444 rev 6 section 5.4.1: RCC_CR resets to 0x0000_0500, HSI16 on and
/// ready and HSIDIV 1, so the chip starts at 16 MHz. Sections 5.4.3, 5.4.21
/// and 5.4.23: CFGR, CCIPR and BDCR reset to 0. Section 5.4.24: a power-on
/// reset sets PWRRSTF and PINRSTF.
#[test]
fn rcc_starts_from_hsi16_undivided() {
    let mut b = g0();
    assert_eq!(b.read(CR, Size::Word), Ok(0x0000_0500));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0));
    assert_eq!(b.read(CCIPR, Size::Word), Ok(0));
    assert_eq!(b.read(BDCR, Size::Word), Ok(0));
    assert_eq!(b.read(CSR2, Size::Word), Ok(PWRRSTF | PINRSTF));
    assert_eq!(b.shared.clocks.hclk(), 16_000_000);
}

/// RM0444 rev 6 section 5.4.1: HSIDIV divides HSI16 by 1 to 128 into
/// HSISYS, the system clock after reset.
#[test]
fn hsidiv_divides_hsi16() {
    let mut b = g0();
    b.write(CR, Size::Word, 0x0000_0900).unwrap(); // HSIDIV = 2
    assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(8_000_000), 8_000_000));
    assert_eq!(b.read(CR, Size::Word), Ok(0x0000_0D00), "HSION and HSIRDY stay set");
    b.write(CR, Size::Word, 0x0000_3900).unwrap(); // HSIDIV = 128
    assert_eq!(b.switched, Some(125_000));
}

/// RM0444 rev 6 section 5.4.23: RCC_BDCR "is write-protected upon reset.
/// The DBP bit of the Power control register 1 (PWR_CR1) must be set to
/// allow their modification."
#[test]
fn bdcr_ignores_writes_until_dbp_allows_them() {
    let mut b = g0();
    assert_eq!(b.write(BDCR, Size::Word, RTCSEL_LSI), Ok(()));
    assert_eq!(b.read(BDCR, Size::Word), Ok(0));
    b.shared.dbp = true;
    b.write(BDCR, Size::Word, RTCSEL_LSI).unwrap();
    assert_eq!(b.read(BDCR, Size::Word), Ok(RTCSEL_LSI));
}

/// RM0444 rev 6 section 5.4.23: RTCSEL "cannot be changed anymore unless
/// the RTC domain is reset". The manual does not say what a write that would
/// change it does. A revision B STM32G071 on a NUCLEO-G071RB ignored the
/// change and took the rest of the write: 0x8100 written over 0x8200 read
/// back 0x8200.
#[test]
fn rtcsel_ignores_a_change_until_the_rtc_domain_is_reset() {
    let mut b = g0();
    b.shared.dbp = true;
    b.write(BDCR, Size::Word, RTCSEL_LSI | RTCEN).unwrap();
    b.write(BDCR, Size::Word, RTCSEL_LSE | RTCEN).unwrap();
    assert_eq!(b.read(BDCR, Size::Word), Ok(RTCSEL_LSI | RTCEN));
    b.write(BDCR, Size::Word, 0).unwrap();
    assert_eq!(b.read(BDCR, Size::Word), Ok(RTCSEL_LSI));
    b.write(BDCR, Size::Word, RTCRST).unwrap();
    b.write(BDCR, Size::Word, 0).unwrap();
    b.write(BDCR, Size::Word, RTCSEL_LSE).unwrap();
    assert_eq!(b.read(BDCR, Size::Word), Ok(RTCSEL_LSE));
}

/// RM0444 rev 6 section 5.4.23: LSEDRV has two bits, from low to high
/// drive. Section 5.2.5: it may be lowered while LSEON is set, but not
/// raised.
#[test]
fn lsedrv_has_four_drives_and_may_only_fall_while_the_lse_runs() {
    let mut b = g0();
    b.shared.dbp = true;
    b.write(BDCR, Size::Word, LSEDRV).unwrap();
    assert_eq!(b.read(BDCR, Size::Word), Ok(LSEDRV));
    b.write(BDCR, Size::Word, LSEON | 0b10 << 3).unwrap();
    let refusal =
        refused("raising RCC_BDCR's LSEDRV while LSEON is set, which section 5.2.5 rules out");
    assert_eq!(b.write(BDCR, Size::Word, LSEON | LSEDRV), refusal);
    b.write(BDCR, Size::Word, LSEON | 0b01 << 3).unwrap();
    assert_eq!(b.read(BDCR, Size::Word).map(|bdcr| bdcr & (LSEON | LSEDRV)), Ok(LSEON | 0b01 << 3));
}

/// RM0444 rev 6 section 5.4.21: CECSEL 1 is the LSE. CEC has no model, so its
/// selection is kept for when it has.
#[test]
fn kernel_clock_selections_for_unmodelled_peripherals_are_kept_on_the_g0() {
    let mut b = g0();
    b.write(CCIPR, Size::Word, 1 << 6).unwrap();
    assert_eq!(b.read(CCIPR, Size::Word), Ok(1 << 6));
}

/// RM0444 rev 6 sections 5.4.1, 5.4.3 and 5.4.21, and table 1 for what the
/// G071 lacks.
#[test]
fn what_the_g0_model_does_not_do_is_refused() {
    let mut b = g0();
    let reserved = refused("setting a reserved bit in an RCC register");
    // HSI48ON: the G071 has no HSI48.
    assert_eq!(b.write(CR, Size::Word, 0x0040_0500), reserved);
    // MCO2SEL and MCOPRE[3]: the G071 has no MCO2.
    assert_eq!(b.write(CFGR, Size::Word, 1 << 16), reserved);
    assert_eq!(b.write(CFGR, Size::Word, 1 << 31), reserved);
    // USART2 on HSI16 or the LSE, and I2C1 on HSI16.
    let refusal = refused("a USART2 kernel clock other than PCLK or SYSCLK (RCC_CCIPR USART2SEL)");
    for selection in [0b10, 0b11] {
        assert_eq!(b.write(CCIPR, Size::Word, selection << 2), refusal);
    }
    let refusal = refused("an I2C1 kernel clock other than PCLK or SYSCLK (RCC_CCIPR I2C1SEL)");
    assert_eq!(b.write(CCIPR, Size::Word, 0b10 << 12), refusal);
    // LPUART1 on SYSCLK, HSI16 or the LSE.
    let refusal = refused("an LPUART1 kernel clock other than PCLK (RCC_CCIPR LPUART1SEL)");
    for selection in 1..=3 {
        assert_eq!(b.write(CCIPR, Size::Word, selection << 10), refusal);
    }
    // LPTIM1 and LPTIM2 on the LSI, HSI16 or the LSE.
    let refusal = refused("an LPTIM1 kernel clock other than PCLK (RCC_CCIPR LPTIM1SEL)");
    for selection in 1..=3 {
        assert_eq!(b.write(CCIPR, Size::Word, selection << 18), refusal);
    }
    let refusal = refused("an LPTIM2 kernel clock other than PCLK (RCC_CCIPR LPTIM2SEL)");
    for selection in 1..=3 {
        assert_eq!(b.write(CCIPR, Size::Word, selection << 20), refusal);
    }
    let refusal = refused("a reserved kernel clock selection in RCC_CCIPR");
    assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 12), refusal, "I2C1SEL 11");
    assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 30), refusal, "ADCSEL 11");
    // RNGSEL: the G071 has no RNG.
    assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 26), reserved);
    let refusal = refused("a reserved SW value in RCC_CFGR");
    assert_eq!(b.write(CFGR, Size::Word, 0b101), refusal);
    b.shared.dbp = true;
    let refusal = refused("the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)");
    assert_eq!(b.write(BDCR, Size::Word, LSEBYP), refusal);
    assert_eq!(b.read(CFGR, Size::Word), Ok(0));
    assert_eq!(b.read(CCIPR, Size::Word), Ok(0));
}

/// RCC_PLLCFGR with HSI16 as the input, M = `m`, N = `n`, R = `r` and the
/// outputs of `enables`, with P and Q at 2.
fn pllcfgr(m: u32, n: u32, r: u32, enables: u32) -> u32 {
    pll::PLLSRC_HSI16 | (m - 1) << 4 | n << 8 | 1 << 17 | 1 << 25 | (r - 1) << 29 | enables
}

/// 64 MHz from HSI16: M = 1, N = 8, R = 2, a VCO of 128 MHz.
const PLL_64_MHZ: u32 = 0b10 | 8 << 8 | 1 << 29 | pll::PLLREN;

/// HCLK cycles at 16 MHz in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

/// RM0444 rev 6 section 5.4.4: RCC_PLLCFGR resets to 0x0000_1000.
#[test]
fn pllcfgr_resets_to_n_16() {
    let mut b = g0();
    assert_eq!(b.read(PLLCFGR, Size::Word), Ok(0x0000_1000));
}

/// PLLRDY rises tLOCK after PLLON.
///
/// RM0444 rev 6 section 5.4.1: PLLON and PLLRDY are RCC_CR's bits 24 and
/// 25. DS12232 rev 5 table 43: tLOCK is 15 µs typical, which the model
/// takes. A revision B STM32G071 on a NUCLEO-G071RB locks in 12 to 25 µs,
/// longer with a faster VCO or a slower input (ENG-1147, 2026-12-22).
#[test]
fn pllrdy_rises_once_the_pll_locks() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(15) - 1;
    assert_eq!(b.read(CR, Size::Word).map(|cr| cr & (PLLON | PLLRDY)), Ok(PLLON));
    b.cycle += 1;
    assert_eq!(b.read(CR, Size::Word).map(|cr| cr & (PLLON | PLLRDY)), Ok(PLLON | PLLRDY));
}

/// PLLRDY falls 187.5 ns after PLLON is cleared, as on a revision B
/// STM32G071 on a NUCLEO-G071RB, where it reads set 125 ns after the store
/// and clear at 187.5 ns (ENG-1147, 2026-12-22). No document says how long.
#[test]
fn pllrdy_falls_shortly_after_pllon_is_cleared() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(15);
    b.write(CR, Size::Word, 0x0000_0500).unwrap();
    b.cycle += 2;
    assert_eq!(b.read(CR, Size::Word).map(|cr| cr & (PLLON | PLLRDY)), Ok(PLLRDY), "125 ns");
    b.cycle += 1;
    assert_eq!(b.read(CR, Size::Word).map(|cr| cr & (PLLON | PLLRDY)), Ok(0), "187.5 ns");
}

/// RM0444 rev 6 section 5.2.4: to change the PLL, clear PLLON and "wait until
/// PLLRDY is cleared". A revision B STM32G071 on a NUCLEO-G071RB ignores a
/// change of RCC_PLLCFGR made 125 ns after the store that clears PLLON, and
/// takes one at 187.5 ns (ENG-1147, 2026-12-22).
#[test]
fn the_pll_configuration_waits_for_pllrdy_to_clear() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(15);
    b.write(CR, Size::Word, 0x0000_0500).unwrap();
    b.cycle += 2;
    let refusal = refused(
        "changing RCC_PLLCFGR's configuration before PLLRDY is clear, which the chip ignores",
    );
    assert_eq!(b.write(PLLCFGR, Size::Word, PLL_64_MHZ + (1 << 8)), refusal);
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ & !pll::PLLREN).unwrap();
    b.cycle += 1;
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ + (1 << 8)).unwrap();
}

/// A PLL that never locked has no PLLRDY to wait for.
#[test]
fn a_pll_stopped_before_it_locks_takes_a_new_configuration_at_once() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(1);
    b.write(CR, Size::Word, 0x0000_0500).unwrap();
    assert_eq!(b.read(CR, Size::Word).map(|cr| cr & PLLRDY), Ok(0));
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ + (1 << 8)).unwrap();
}

/// RM0444 rev 6 section 5.4.4: the configuration "can be written only when
/// the PLL is disabled". Section 5.2.4: the output enables "can be modified
/// at any time without stopping the PLL".
#[test]
fn the_pll_configuration_waits_for_pllon_to_clear() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    let refusal = refused("changing RCC_PLLCFGR's configuration while PLLON is set");
    assert_eq!(b.write(PLLCFGR, Size::Word, PLL_64_MHZ + (1 << 8)), refusal);
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    // P and Q are reserved 0 in PLL_64_MHZ, which is no matter while they
    // are off.
    let refusal = refused("the reserved PLLP value 00000 in RCC_PLLCFGR");
    assert_eq!(b.write(PLLCFGR, Size::Word, PLL_64_MHZ | pll::PLLPEN), refusal);
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ & !pll::PLLREN).unwrap();
    b.write(CR, Size::Word, 0x0000_0500).unwrap();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ + (1 << 8)).unwrap();
}

/// The PLL starts only within its limits in range 1.
///
/// DS12232 rev 5 table 43: the input after M 2.66 to 16 MHz, the VCO 96 to
/// 344 MHz, PLLPCLK 3.09 to 122 MHz, PLLQCLK 12 to 128 MHz and PLLRCLK 12
/// to 64 MHz. RM0444 rev 6 section 5.4.4: PLLN 8 to 86, PLLSRC 00 "No
/// clock", and PLLP 00000, PLLQ 000 and PLLR 000 reserved.
#[test]
fn the_pll_keeps_to_its_limits_in_range_1() {
    let starts = |pllcfgr: u32| {
        let mut b = g0();
        b.write(PLLCFGR, Size::Word, pllcfgr).unwrap();
        b.write(CR, Size::Word, 0x0100_0500)
    };
    let vco =
        refused("a PLL VCO frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let r =
        refused("a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let p =
        refused("a PLLPCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let q =
        refused("a PLLQCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let input = refused("a PLL input frequency after PLLM outside 2.66 to 16 MHz");
    let n = refused("a reserved PLLN value in RCC_PLLCFGR (8 to 86 exist)");
    assert_eq!(
        starts(PLL_64_MHZ & !pll::PLLSRC),
        refused("starting the PLL with no input clock (RCC_PLLCFGR PLLSRC 00)")
    );
    // 16 MHz / 6 is 2.67 MHz, / 7 2.29 MHz.
    assert_eq!(starts(pllcfgr(6, 36, 8, 0)), Ok(()));
    assert_eq!(starts(pllcfgr(7, 42, 8, 0)), input);
    assert_eq!(starts(pllcfgr(1, 7, 2, 0)), n);
    assert_eq!(starts(pllcfgr(1, 87, 2, 0)), n);
    // VCO 96 MHz and 344 MHz, then 88 MHz and 352 MHz.
    assert_eq!(starts(pllcfgr(2, 12, 2, 0)), Ok(()));
    assert_eq!(starts(pllcfgr(2, 43, 8, 0)), Ok(()));
    assert_eq!(starts(pllcfgr(2, 11, 2, 0)), vco);
    assert_eq!(starts(pllcfgr(2, 44, 8, 0)), vco);
    // PLLRCLK: 128 MHz / 2 is 64 MHz, 144 MHz / 2 72 MHz.
    assert_eq!(starts(pllcfgr(1, 8, 2, pll::PLLREN)), Ok(()));
    assert_eq!(starts(pllcfgr(1, 9, 2, pll::PLLREN)), r);
    // PLLPCLK: 96 MHz / 32 is 3 MHz, 256 MHz / 2 128 MHz.
    assert_eq!(starts(pllcfgr(2, 12, 2, pll::PLLPEN) | 31 << 17), p);
    assert_eq!(starts(pllcfgr(1, 16, 2, pll::PLLPEN)), p);
    assert_eq!(starts(pllcfgr(1, 15, 2, pll::PLLPEN)), Ok(()), "120 MHz");
    // PLLQCLK: 272 MHz / 2 is 136 MHz.
    assert_eq!(starts(pllcfgr(1, 17, 2, pll::PLLQEN)), q);
    assert_eq!(starts(pllcfgr(1, 16, 2, pll::PLLQEN)), Ok(()), "128 MHz");
    let reserved = refused("the reserved PLLR value 000 in RCC_PLLCFGR");
    assert_eq!(starts(pllcfgr(1, 8, 2, pll::PLLREN) & !pll::PLLR), reserved);
    // An output enabled while the PLL runs keeps to its limits too.
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, pllcfgr(1, 16, 2, 0)).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    assert_eq!(b.write(PLLCFGR, Size::Word, pllcfgr(1, 16, 2, pll::PLLREN)), r);
}

/// In range 2, the VCO runs up to 128 MHz, PLLQCLK up to 32 MHz and
/// PLLRCLK up to 16 MHz.
///
/// DS12232 rev 5 table 43 and RM0444 rev 6 table 36. Sources disagree, and
/// no hardware test settles it: table 36 gives PLLQCLK 32 MHz in range 2,
/// table 43 33 MHz. The model takes the lower.
#[test]
fn the_pll_keeps_to_its_limits_in_range_2() {
    let starts = |pllcfgr: u32| {
        let mut b = g0();
        b.shared.clocks.set_flash_latency(1).unwrap();
        b.shared.clocks.set_range(2).unwrap();
        b.write(PLLCFGR, Size::Word, pllcfgr).unwrap();
        b.write(CR, Size::Word, 0x0100_0500)
    };
    let vco =
        refused("a PLL VCO frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let r =
        refused("a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    let q =
        refused("a PLLQCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)");
    assert_eq!(starts(pllcfgr(1, 8, 8, pll::PLLREN)), Ok(()));
    assert_eq!(starts(pllcfgr(1, 9, 8, 0)), vco);
    assert_eq!(starts(pllcfgr(1, 8, 7, pll::PLLREN)), r);
    let with_q = |q: u32| pllcfgr(1, 8, 8, pll::PLLQEN) & !pll::PLLQ | (q - 1) << 25;
    assert_eq!(starts(with_q(4)), Ok(()), "32 MHz");
    assert_eq!(starts(with_q(3)), q, "42.7 MHz");
}

/// RM0444 rev 6 section 5.4.4: PLLSRC 10 selects HSI16 and 11 the HSE, and
/// 01 is reserved.
#[test]
fn pllsrc_selects_hsi16_or_the_hse() {
    let mut b = g0();
    let refusal = refused("the reserved PLLSRC value 01 in RCC_PLLCFGR");
    assert_eq!(b.write(PLLCFGR, Size::Word, 0x1001), refusal);
    assert_eq!(b.write(PLLCFGR, Size::Word, 0x1003), Ok(()));
    assert_eq!(b.write(PLLCFGR, Size::Word, 0x1002), Ok(()));
    let refusal = refused("setting a reserved bit in an RCC register");
    assert_eq!(b.write(PLLCFGR, Size::Word, 0x1000 | 1 << 7), refusal);
}

/// With the PLL locked, SW = 010 switches the system clock to PLLRCLK at
/// once, and SWS shows it. While it does, PLLON may not be cleared and
/// PLLREN not written.
///
/// RM0444 rev 6 section 5.4.3 for SW and SWS, section 5.4.1 for PLLON
/// ("cannot be reset if the PLL clock is used as the system clock") and
/// section 5.4.4 for PLLREN ("cannot be written when PLLRCLK output of the
/// PLL is selected for system clock").
#[test]
fn the_system_clock_switches_to_a_locked_pll() {
    let mut b = g0();
    b.shared.clocks.set_flash_latency(2).unwrap();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(15);
    b.write(CFGR, Size::Word, 0b010).unwrap();
    assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(64_000_000), 64_000_000));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b010_010));
    let refusal = refused("clearing PLLON while the PLL clocks SYSCLK");
    assert_eq!(b.write(CR, Size::Word, 0x0000_0500), refusal);
    let refusal = refused("writing PLLREN while PLLRCLK is the system clock");
    assert_eq!(b.write(PLLCFGR, Size::Word, PLL_64_MHZ & !pll::PLLREN), refusal);
    b.write(CFGR, Size::Word, 0).unwrap();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(16_000_000), Ok(0)));
    b.write(CR, Size::Word, 0x0000_0500).unwrap();
}

/// The switch to PLLRCLK keeps to the flash wait states, and needs PLLREN.
///
/// RM0444 rev 6 table 13: 64 MHz needs two wait states in range 1. Section
/// 5.4.4: PLLREN enables PLLRCLK.
#[test]
fn the_switch_to_the_pll_needs_the_wait_states_and_pllren() {
    let mut b = g0();
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ & !pll::PLLREN).unwrap();
    b.write(CR, Size::Word, 0x0100_0500).unwrap();
    b.cycle += us(15);
    let refusal = refused("PLLRCLK as the system clock with PLLREN clear");
    assert_eq!(b.write(CFGR, Size::Word, 0b010), refusal);
    b.write(PLLCFGR, Size::Word, PLL_64_MHZ).unwrap();
    b.shared.clocks.set_flash_latency(1).unwrap();
    assert_eq!(b.write(CFGR, Size::Word, 0b010), refused(TOO_FAST));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0));
}

/// The G071 with LSEON set at cycle 0, so that its LSE is ready at cycle
/// 16 000 and has an edge every 488.28 cycles from then. RCC samples LSEON at
/// the even ones, the second at cycle 16 976.6 and the fourth at 17 953.1.
fn lse_running() -> Bench {
    let mut b = g0();
    b.shared.dbp = true;
    b.cycle = 0;
    b.write(BDCR, Size::Word, LSEON).unwrap();
    b
}

impl Bench {
    fn lserdy_at(&mut self, cycle: u64) -> bool {
        self.cycle = cycle;
        self.read(BDCR, Size::Word).unwrap() & LSERDY != 0
    }

    fn lseon_at(&mut self, cycle: u64, on: bool) {
        self.cycle = cycle;
        self.write(BDCR, Size::Word, if on { LSEON } else { 0 }).unwrap();
    }
}

/// A clear of LSEON stops the LSE at the next sample, every second LSE
/// cycle from LSERDY's rise, and LSERDY drops 4 LSE cycles after it. So it
/// drops 5 to 6 LSE cycles after the clear.
///
/// RM0444 rev 6 section 5.4.23 gives 6: "After the LSEON bit is cleared,
/// LSERDY goes low after 6 external low-speed oscillator clock cycles." A
/// revision B STM32G071 on a NUCLEO-G071RB, swept across the phase of the
/// clear, drops LSERDY 2508 to 2922 cycles at 16 MHz after the clear, 4 LSE
/// cycles after the sample (ENG-1147, 2026-12-24).
#[test]
fn lserdy_drops_four_lse_cycles_after_the_sample_that_sees_lseon_clear() {
    let mut b = lse_running();
    b.lseon_at(16_100, false);
    // Sampled at 16 976.6: dropped at 18 929.7.
    assert!(b.lserdy_at(18_929));
    assert!(!b.lserdy_at(18_930));

    let mut b = lse_running();
    b.lseon_at(16_977, false);
    // Sampled at 17 953.1: dropped at 19 906.3.
    assert!(b.lserdy_at(19_906));
    assert!(!b.lserdy_at(19_907));
}

/// LSEON set again before the sample that would see it clear changes
/// nothing: the LSE runs on.
///
/// A revision B STM32G071 on a NUCLEO-G071RB keeps LSERDY set for 2 s after
/// a clear of up to 1.9 LSE cycles before the sample (ENG-1147, 2026-12-24).
#[test]
fn lseon_set_again_before_the_sample_keeps_the_lse_running() {
    let mut b = lse_running();
    b.lseon_at(16_100, false);
    b.lseon_at(16_976, true);
    assert!(b.lserdy_at(18_930));
    assert!(b.lserdy_at(1_000_000));
    b.poll();
    assert_eq!(b.read(BDCR, Size::Word).map(|bdcr| bdcr & LSEON), Ok(LSEON));
}

/// LSEON set again after the sample, while LSERDY is still set, starts the
/// LSE as LSERDY drops, with its whole start-up time.
///
/// A revision B STM32G071 on a NUCLEO-G071RB takes 2.0086 M to 2.0095 M
/// cycles at 16 MHz from the drop to LSERDY's rise, as from LSEON to the rise
/// of a start from off, 2.0090 M to 2.0095 M (ENG-1147, 2026-12-24).
#[test]
fn lseon_set_again_after_the_sample_starts_the_lse_as_lserdy_drops() {
    let mut b = lse_running();
    b.lseon_at(16_100, false);
    b.lseon_at(16_977, true);
    assert!(b.lserdy_at(18_929));
    assert!(!b.lserdy_at(18_930));
    // The crystal starts in 1 ms, 16 000 cycles.
    assert!(!b.lserdy_at(34_929));
    assert!(b.lserdy_at(34_930));
}
