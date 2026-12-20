//! RCC on the STM32G0, as the STM32G071 has it: RM0444 rev 6 section 5.

use super::*;
use crate::lse::Lse;
use crate::stm32g071;

/// RCC_BDCR's offset, which is RCC_CSR1's on the C0.
const BDCR: u32 = CSR1;
/// RCC_BDCR's LSEDRV, which has two bits on the G0.
const LSEDRV: u32 = 0b11 << 3;

/// RCC of the STM32G071, with an LSE crystal.
fn g0() -> Bench {
    let mut b = bench_of(stm32g071::device());
    b.rcc.lse = Some(Lse { start_up: Time::from_ms(1) }.oscillator());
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

/// RM0444 rev 6 section 5.4.21: LPTIM1SEL 10 is HSI16. LPTIM1 has no model,
/// so its selection is kept for when it has.
#[test]
fn kernel_clock_selections_for_unmodelled_peripherals_are_kept_on_the_g0() {
    let mut b = g0();
    b.write(CCIPR, Size::Word, 0b10 << 18).unwrap();
    assert_eq!(b.read(CCIPR, Size::Word), Ok(0b10 << 18));
}

/// RM0444 rev 6 sections 5.4.1, 5.4.3 and 5.4.21, and table 1 for what the
/// G071 lacks.
#[test]
fn what_the_g0_model_does_not_do_is_refused() {
    let mut b = g0();
    let reserved = refused("setting a reserved bit in an RCC register");
    assert_eq!(b.write(CR, Size::Word, 0x0100_0500), refused("the PLL (RCC_CR PLLON)"));
    // HSI48ON: the G071 has no HSI48.
    assert_eq!(b.write(CR, Size::Word, 0x0040_0500), reserved);
    // MCOSEL 0001, SYSCLK.
    assert_eq!(b.write(CFGR, Size::Word, 1 << 24), refused("the clock output MCO (RCC_CFGR)"));
    // MCO2SEL and MCOPRE[3]: the G071 has no MCO2.
    assert_eq!(b.write(CFGR, Size::Word, 1 << 16), reserved);
    assert_eq!(b.write(CFGR, Size::Word, 1 << 31), reserved);
    // USART2 on SYSCLK.
    let refusal = refused("a USART2 kernel clock other than PCLK (RCC_CCIPR USART2SEL)");
    assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 2), refusal);
    let refusal = refused("a TIM1 clock other than TIMPCLK (RCC_CCIPR TIM1SEL)");
    assert_eq!(b.write(CCIPR, Size::Word, 1 << 22), refusal);
    let refusal = refused("a reserved kernel clock selection in RCC_CCIPR");
    assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 12), refusal, "I2C1SEL 11");
    assert_eq!(b.write(CCIPR, Size::Word, 0b11 << 30), refusal, "ADCSEL 11");
    // RNGSEL: the G071 has no RNG.
    assert_eq!(b.write(CCIPR, Size::Word, 0b01 << 26), reserved);
    // Section 5.4.4: PLLCFGR is at offset 0x0C.
    assert_eq!(b.read(0x0C, Size::Word), no_model("PLLCFGR", 0x0C));
    b.shared.dbp = true;
    let refusal = refused("the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)");
    assert_eq!(b.write(BDCR, Size::Word, LSEBYP), refusal);
    assert_eq!(b.read(CFGR, Size::Word), Ok(0));
    assert_eq!(b.read(CCIPR, Size::Word), Ok(0));
}
