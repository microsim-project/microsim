//! HSION and HSIRDY, on the STM32G071 and the STM32C031.

use super::*;
use crate::stm32g071;

/// HCLK cycles at 16 MHz, the G071's after reset, in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

/// RCC of the STM32G071, with the LSI as the system clock, so that HSI16
/// may stop.
fn on_the_lsi() -> Bench {
    let mut b = bench_of(stm32g071::device());
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.cycle += us(80);
    b.write(CFGR, Size::Word, 0b011).unwrap();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b011_011));
    b
}

/// RM0444 rev 6 section 5.4.1: HSION is "Forced by hardware to keep the
/// HSI16 oscillator ON when it is used directly or indirectly as system
/// clock".
#[test]
fn hsion_stays_set_while_hsi16_is_the_system_clock() {
    let mut b = bench_of(stm32g071::device());
    b.write(CR, Size::Word, 0).unwrap();
    assert_eq!(b.read(CR, Size::Word), Ok(HSION | HSIRDY));
}

/// RM0444 rev 6 section 5.4.1: once the system clock is not HSI16, clearing
/// HSION stops it, and "Once the HSION bit is cleared, HSIRDY goes low after
/// 6 HSI16 clock cycles." DS12232 rev 5 table 41: tsu(HSI16) is 0.8 µs
/// typical.
#[test]
fn hsirdy_drops_six_cycles_after_hsion_clears_and_rises_after_start_up() {
    let mut b = on_the_lsi();
    b.write(CR, Size::Word, 0).unwrap();
    let off = b.cycle;
    // Six HSI16 cycles are six HCLK cycles at 16 MHz.
    b.cycle = off + 5;
    assert_eq!(b.read(CR, Size::Word), Ok(HSIRDY));
    let refusal = refused("setting RCC_CR's HSION again before HSIRDY drops");
    assert_eq!(b.write(CR, Size::Word, HSION), refusal);
    b.cycle = off + 6;
    assert_eq!(b.read(CR, Size::Word), Ok(0));
    b.write(CR, Size::Word, HSION).unwrap();
    let on = b.cycle;
    // 0.8 µs is 12.8 cycles.
    b.cycle = on + 12;
    assert_eq!(b.read(CR, Size::Word), Ok(HSION));
    b.cycle = on + 13;
    assert_eq!(b.read(CR, Size::Word), Ok(HSION | HSIRDY));
}

/// A switch back to HSISYS waits until HSI16 is ready. RM0444 rev 6 section
/// 5.2.7: "the switch occurs when the clock source becomes ready."
#[test]
fn the_switch_back_to_hsisys_waits_for_hsi16() {
    let mut b = on_the_lsi();
    b.write(CR, Size::Word, 0).unwrap();
    b.cycle += 6;
    b.write(CFGR, Size::Word, 0).unwrap();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b011_000), "SWS is still the LSI");
    b.write(CR, Size::Word, HSION).unwrap();
    b.cycle += 13;
    b.poll();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(16_000_000), Ok(0)));
}

/// The PLL from HSI16 needs HSION: it may not start with HSION clear, and
/// HSION may not be cleared while it runs. HSION stays set while the PLL
/// from HSI16 clocks SYSCLK (RM0444 rev 6 section 5.4.1).
// TODO: measure on hardware: what a PLL that is not the system clock does
// when its input stops.
#[test]
fn the_pll_from_hsi16_needs_hsion() {
    let mut b = on_the_lsi();
    b.write(PLLCFGR, Size::Word, pll::PLLSRC_HSI16 | 8 << 8 | 1 << 29 | pll::PLLREN).unwrap();
    let refusal = refused("the PLL running from HSI16 with HSION clear");
    assert_eq!(b.write(CR, Size::Word, PLLON), refusal);
    b.write(CR, Size::Word, HSION | PLLON).unwrap();
    assert_eq!(b.write(CR, Size::Word, PLLON), refusal);
    b.cycle += us(15);
    b.shared.clocks.set_flash_latency(2).unwrap();
    b.write(CFGR, Size::Word, 0b010).unwrap();
    assert_eq!(b.switched, Some(64_000_000));
    b.write(CR, Size::Word, PLLON).unwrap();
    assert_eq!(b.read(CR, Size::Word), Ok(HSION | HSIRDY | PLLON | PLLRDY));
}

/// RM0490 rev 6 section 6.4.1: "Upon clearing HSION, HSIRDY goes low after
/// six HSI48 clock cycles", 125 ns.
#[test]
fn the_c031s_hsi48_stops_once_it_is_not_the_system_clock() {
    let mut b = bench();
    b.write(CSR2, Size::Word, LSION).unwrap();
    // 80 µs at the C031's 12 MHz after reset.
    b.cycle += 960;
    b.write(CFGR, Size::Word, 0b011).unwrap();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b011_011));
    // HSIDIV 4 and HSIKERDIV 3, as after reset, with HSION clear.
    b.write(CR, Size::Word, 0x0000_1040).unwrap();
    // 125 ns is 1.5 cycles at 12 MHz.
    b.cycle += 1;
    assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1040 | HSIRDY));
    b.cycle += 1;
    assert_eq!(b.read(CR, Size::Word), Ok(0x0000_1040));
}
