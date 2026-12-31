//! Tests of SDMMC1 over Stop mode.

use super::*;
use crate::rcc::u5::pll::QEN;
use crate::sdmmc::{CMDSENT, CPSMACT, CPSMEN, POWER_ON, reg as sdmmc};

/// RM0456 rev 7 table 6.
const SDMMC1: u32 = 0x420C_8000;

/// A bench with SDMMC1 clocked by PLL2, the output Q as ICLK (section 11.8.46).
fn sdmmc_bench() -> Bench {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    b.set(RCC + rcc::PLL2DIVR, 3 << 16 | 49).set(RCC + rcc::PLL2CFGR, FROM_MSIS | QEN);
    b.modify(RCC + rcc::CR, 0, PLL2ON).after(Time::from_us(60));
    b.modify(RCC + rcc::CCIPR1, 0, 0b01 << 26).modify(RCC + AHB2ENR1, 0, 1 << 27);
    b.set(SDMMC1 + sdmmc::CLKCR, 200);
    b
}

/// After Stop mode it has no clock from a PLL until that is on again, as
/// PLL2ON is "cleared by hardware when entering Stop, Standby, or Shutdown
/// mode" (section 11.8.1). It keeps its registers, and is off meanwhile (table
/// 100).
#[test]
fn sdmmc1_waits_for_its_pll_after_stop_mode() {
    let mut b = sdmmc_bench();
    b.stop(2).press();
    assert_eq!(b.read(SDMMC1 + sdmmc::CLKCR), 200);
    assert_eq!(b.mcu.write(SDMMC1 + sdmmc::ARGR, Size::Word, 1), refusal_of("SDMMC1", OFF));
    b.set(PWR + pwr::VOSR, VOS).after(Time::from_us(100));
    b.modify(RCC + rcc::CR, 0, PLL2ON).after(Time::from_us(60));
    b.set(SDMMC1 + sdmmc::ARGR, 1);
    assert_eq!(b.read(SDMMC1 + sdmmc::ARGR), 1);
}

/// A command stands still with that clock, and goes on with it.
#[test]
fn stop_mode_holds_a_command_up() {
    let mut b = sdmmc_bench();
    b.set(SDMMC1 + sdmmc::POWER, POWER_ON).set(SDMMC1 + sdmmc::CMDR, CPSMEN);
    b.after(Time::from_us(10)).stop(2).press();
    b.after(Time::from_ms(10));
    assert_eq!(b.read(SDMMC1 + sdmmc::STAR), CPSMACT);
    b.set(PWR + pwr::VOSR, VOS).after(Time::from_us(100));
    b.modify(RCC + rcc::CR, 0, PLL2ON).after(Time::from_ms(1));
    assert_eq!(b.read(SDMMC1 + sdmmc::STAR), CMDSENT);
}
