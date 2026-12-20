//! The HSE in RCC, on the STM32G071 and the STM32C031.

use super::*;
use crate::hse::Hse;
use crate::stm32g071;

/// An 8 MHz crystal that starts in 1 ms.
const CRYSTAL: Hse = Hse { hz: 8_000_000, start_up: Time::from_ms(1) };

/// RCC of `device`, with `hse` on the board.
fn with(device: &'static Description, hse: Hse) -> Bench {
    let mut b = bench_of(device);
    b.shared.hse = Some(hse.oscillator());
    b.rcc.hse = Some(hse.oscillator());
    b
}

/// RCC of the STM32G071, with `hse` on the board.
fn g0(hse: Hse) -> Bench {
    with(stm32g071::device(), hse)
}

/// HCLK cycles at 16 MHz, the G071's after reset, in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

/// RCC_CR with HSI16 on and HSIDIV 1, as after reset, and `bits`.
fn cr(bits: u32) -> u32 {
    0x0000_0500 | bits
}

/// RCC_PLLCFGR for 64 MHz from the 8 MHz HSE: M = 1, N = 16, R = 2, a VCO
/// of 128 MHz.
const PLL_FROM_HSE: u32 = pll::PLLSRC_HSE | 16 << 8 | 1 << 29 | pll::PLLREN;

/// RM0444 rev 6 section 5.4.1, HSERDY: "Set by hardware to indicate that
/// the HSE oscillator is stable", and "Once the HSEON bit is cleared,
/// HSERDY goes low after 6 HSE clock cycles."
#[test]
fn hserdy_rises_once_the_crystal_starts_and_drops_six_cycles_after_hseon_clears() {
    let mut b = g0(CRYSTAL);
    b.write(CR, Size::Word, cr(HSEON)).unwrap();
    let on = b.cycle;
    b.cycle = on + us(1_000) - 1;
    assert_eq!(b.read(CR, Size::Word), Ok(cr(HSEON)));
    b.cycle = on + us(1_000);
    assert_eq!(b.read(CR, Size::Word), Ok(cr(HSEON | HSERDY)));
    b.write(CR, Size::Word, cr(0)).unwrap();
    let off = b.cycle;
    // Six cycles at 8 MHz are 750 ns, 12 HCLK cycles.
    b.cycle = off + 11;
    assert_eq!(b.read(CR, Size::Word), Ok(cr(HSERDY)));
    b.cycle = off + 12;
    assert_eq!(b.read(CR, Size::Word), Ok(cr(0)));
}

/// Setting HSEON while HSERDY is still set from the last run is refused:
/// RM0444 rev 6 section 5.4.1 does not say whether the start-up begins
/// again.
#[test]
fn hseon_may_not_be_set_again_before_hserdy_drops() {
    let mut b = g0(CRYSTAL);
    b.write(CR, Size::Word, cr(HSEON)).unwrap();
    b.cycle += us(1_000);
    b.write(CR, Size::Word, cr(0)).unwrap();
    b.cycle += 11;
    let refusal = refused("setting RCC_CR's HSEON again before HSERDY drops");
    assert_eq!(b.write(CR, Size::Word, cr(HSEON)), refusal);
    b.cycle += 1;
    assert_eq!(b.write(CR, Size::Word, cr(HSEON)), Ok(()));
}

/// RM0444 rev 6 section 5.4.3: SW = 001 selects the HSE, and SWS shows it
/// once the switch is done. Section 5.2.7: "the switch from one clock
/// source to another occurs only if the target clock source is ready".
#[test]
fn the_system_clock_switches_to_the_hse_once_it_is_ready() {
    let mut b = g0(CRYSTAL);
    b.write(CR, Size::Word, cr(HSEON)).unwrap();
    b.write(CFGR, Size::Word, 0b001).unwrap();
    assert_eq!(b.switched, None);
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b000_001), "SWS is still HSISYS");
    b.cycle += us(1_000) - 1;
    b.poll();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b000_001));
    b.cycle += 1;
    b.poll();
    assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(8_000_000), 8_000_000));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b001_001));
}

/// RM0444 rev 6 section 5.4.1, HSEON: "This bit cannot be reset if the HSE
/// oscillator is used directly or indirectly as the system clock". HSION is
/// forced on only "when it is used directly or indirectly as system clock",
/// so clearing it then would stop HSI16, which the model refuses.
#[test]
fn hseon_stays_set_while_the_hse_is_the_system_clock() {
    let mut b = g0(CRYSTAL);
    b.write(CR, Size::Word, cr(HSEON)).unwrap();
    b.cycle += us(1_000);
    b.write(CFGR, Size::Word, 0b001).unwrap();
    let refusal = refused("clearing HSEON while the HSE clocks SYSCLK or the PLL");
    assert_eq!(b.write(CR, Size::Word, cr(0)), refusal);
    let refusal = refused("stopping the HSI oscillator (RCC_CR HSION)");
    assert_eq!(b.write(CR, Size::Word, HSEON), refusal);
    b.write(CFGR, Size::Word, 0).unwrap();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(16_000_000), Ok(0)));
    assert_eq!(b.write(CR, Size::Word, cr(0)), Ok(()));
}

/// With the HSE as its input, the PLL locks tLOCK after the HSE is ready,
/// and HSEON stays set while it runs. The PLL may start only with HSEON
/// set.
///
/// RM0444 rev 6 section 5.4.4: PLLSRC 11 selects the HSE. DS12232 rev 5
/// table 43: tLOCK is 15 µs typical. Section 5.4.1 of RM0444: HSEON
/// "cannot be reset if the HSE oscillator is used directly or indirectly
/// as the system clock".
// TODO: measure on hardware: the lock time when PLLON is set before HSERDY
// rises, and what clearing HSEON does to a PLL that is not the system clock.
#[test]
fn the_pll_runs_from_the_hse() {
    let mut b = g0(CRYSTAL);
    b.write(PLLCFGR, Size::Word, PLL_FROM_HSE).unwrap();
    let refusal = refused("starting the PLL from the HSE while HSEON is clear");
    assert_eq!(b.write(CR, Size::Word, cr(PLLON)), refusal);
    b.write(CR, Size::Word, cr(HSEON | PLLON)).unwrap();
    let on = b.cycle;
    b.cycle = on + us(1_015) - 1;
    assert_eq!(b.read(CR, Size::Word), Ok(cr(PLLON | HSEON | HSERDY)));
    b.cycle = on + us(1_015);
    assert_eq!(b.read(CR, Size::Word), Ok(cr(PLLON | PLLRDY | HSEON | HSERDY)));
    let refusal = refused("clearing HSEON while the HSE clocks SYSCLK or the PLL");
    assert_eq!(b.write(CR, Size::Word, cr(PLLON)), refusal);
    b.shared.clocks.set_flash_latency(2).unwrap();
    b.write(CFGR, Size::Word, 0b010).unwrap();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(64_000_000), Ok(0b010_010)));
    assert_eq!(b.write(CR, Size::Word, cr(PLLON)), refusal);
}

/// RM0444 rev 6 table 36: the HSE runs at up to 48 MHz in range 1 and
/// 16 MHz in range 2.
#[test]
fn the_hse_runs_at_up_to_16_mhz_in_range_2() {
    let mut b = g0(Hse { hz: 16_000_001, ..CRYSTAL });
    // Table 13: HSI16 needs a wait state in range 2.
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.shared.clocks.set_range(2).unwrap();
    let refusal = refused("an HSE above 16 MHz in voltage range 2 (RM0444 rev 6 table 36)");
    assert_eq!(b.write(CR, Size::Word, cr(HSEON)), refusal);
    b.shared.clocks.set_range(1).unwrap();
    assert_eq!(b.write(CR, Size::Word, cr(HSEON)), Ok(()));
    let mut b = g0(Hse { hz: 16_000_000, ..CRYSTAL });
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.shared.clocks.set_range(2).unwrap();
    assert_eq!(b.write(CR, Size::Word, cr(HSEON)), Ok(()));
}

/// RM0444 rev 6 section 5.1.2: a system reset sets the registers to their
/// reset values, among them RCC_CR's HSEON, which stops the HSE.
#[test]
fn a_reset_stops_the_hse() {
    let mut b = g0(CRYSTAL);
    b.write(CR, Size::Word, cr(HSEON)).unwrap();
    b.cycle += us(1_000);
    assert_eq!(b.read(CR, Size::Word), Ok(cr(HSEON | HSERDY)));
    reset(&mut b, Reset::External);
    assert_eq!(b.read(CR, Size::Word), Ok(cr(0)));
}

/// The C031's HSE can be the system clock too.
///
/// RM0490 rev 6 section 6.4.1: HSEON and HSERDY, and section 6.4.3: SW =
/// 001 selects the HSE. Table 14: 48 MHz needs a wait state.
#[test]
fn the_c031s_system_clock_switches_to_the_hse() {
    let mut b = with(device(), Hse { hz: 48_000_000, ..CRYSTAL });
    b.write(CR, Size::Word, 0x0001_1540).unwrap();
    // 1 ms at the C031's 12 MHz after reset.
    b.cycle += 12_000;
    assert_eq!(b.read(CR, Size::Word), Ok(0x0003_1540));
    b.shared.clocks.set_flash_latency(1).unwrap();
    b.write(CFGR, Size::Word, 0b001).unwrap();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(48_000_000), Ok(0b001_001)));
}
