//! Tests of OCTOSPI1 over Stop mode.

use super::*;
use crate::octospi::{EN, reg as octospi};
use crate::rcc::u5::pll::QEN;

/// RM0456 rev 7 table 6.
const OCTOSPI1: u32 = 0x420D_1400;

/// After Stop mode it has no clock from a PLL until that is on again, as
/// PLL2ON is "cleared by hardware when entering Stop, Standby, or Shutdown
/// mode" (section 11.8.1). It keeps its registers, and is off meanwhile (table
/// 100).
#[test]
fn octospi1_waits_for_its_pll_after_stop_mode() {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    b.set(RCC + rcc::PLL2DIVR, 3 << 16 | 49).set(RCC + rcc::PLL2CFGR, FROM_MSIS | QEN);
    b.modify(RCC + rcc::CR, 0, PLL2ON).after(Time::from_us(60));
    b.modify(RCC + rcc::CCIPR2, 0, 0b11 << 20).modify(RCC + 0x90, 0, 1 << 4);
    b.set(OCTOSPI1 + octospi::DCR1, 20 << 16).set(OCTOSPI1 + octospi::DCR2, 1);
    b.set(OCTOSPI1 + octospi::CCR, 1).set(OCTOSPI1 + octospi::CR, EN);
    b.stop(2).press();
    assert_eq!(b.read(OCTOSPI1 + octospi::DCR1), 20 << 16);
    let what = "a write to a peripheral whose kernel clock is off since Stop mode";
    assert_eq!(b.mcu.write(OCTOSPI1 + octospi::IR, Size::Word, 6), refusal_of("OCTOSPI1", what));
    b.set(PWR + pwr::VOSR, VOS).after(Time::from_us(100));
    b.modify(RCC + rcc::CR, 0, PLL2ON).after(Time::from_us(60));
    b.set(OCTOSPI1 + octospi::IR, 6).after(Time::from_us(10));
    // TCF.
    assert_eq!(b.read(OCTOSPI1 + octospi::SR) & 2, 2);
}
