//! The LSI and the LSE as the system clock, on the STM32G071 and the
//! STM32C031.

use super::*;
use crate::lse::Lse;
use crate::stm32g071;

/// RCC_BDCR's offset, which is RCC_CSR1's on the C0.
const BDCR: u32 = CSR1;

/// RCC of the STM32G071, with an LSE crystal that starts in 1 ms, and DBP
/// set so that RCC_BDCR takes writes.
fn g0() -> Bench {
    let mut b = bench_of(stm32g071::device());
    b.rcc.lse = Some(Lse { start_up: Time::from_ms(1) }.oscillator());
    b.shared.dbp = true;
    b
}

/// HCLK cycles at 16 MHz, the G071's after reset, in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

/// RM0444 rev 6 section 5.4.3: SW = 011 selects the LSI, and the switch
/// happens once it is ready (section 5.2.7). DS12232 rev 5 table 42:
/// tSU(LSI) is 80 µs typical. RCC_CSR's LSION may not be cleared while it is
/// the system clock: "it is not possible to stop it" (section 5.2.7).
#[test]
fn the_system_clock_switches_to_the_lsi_once_it_is_ready() {
    let mut b = g0();
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.write(CFGR, Size::Word, 0b011).unwrap();
    b.cycle += us(80) - 1;
    b.poll();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b000_011), "SWS is still HSISYS");
    b.cycle += 1;
    b.poll();
    assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(32_000), 32_000));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b011_011));
    let refusal = refused("clearing LSION while the LSI clocks SYSCLK");
    assert_eq!(b.write(CSR2, Size::Word, 0), refusal);
    b.write(CFGR, Size::Word, 0).unwrap();
    assert_eq!(b.switched, Some(16_000_000));
    assert_eq!(b.write(CSR2, Size::Word, 0), Ok(()));
}

/// The LSI runs on while it is the system clock, though the RTC that
/// started it no longer asks for it.
///
/// RM0444 rev 6 section 5.2.7: "When a clock source is used directly or
/// through the PLL as a system clock, it is not possible to stop it."
#[test]
fn the_lsi_runs_on_while_it_is_the_system_clock() {
    let mut b = g0();
    b.write(BDCR, Size::Word, RTCSEL_LSI | RTCEN).unwrap();
    b.cycle += us(80);
    b.write(CFGR, Size::Word, 0b011).unwrap();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b011_011));
    b.write(BDCR, Size::Word, RTCSEL_LSI).unwrap();
    b.cycle += us(1_000);
    assert_eq!(b.read(CSR2, Size::Word).unwrap() & LSIRDY, LSIRDY);
    b.write(CFGR, Size::Word, 0).unwrap();
    // LSIRDY "goes low after 3 LSI oscillator clock cycles" (RM0444
    // section 5.4.24): 93.75 µs at 32 kHz.
    b.cycle += us(94);
    assert_eq!(b.read(CSR2, Size::Word).unwrap() & LSIRDY, 0);
}

/// RM0444 rev 6 section 5.4.3: SW = 100 selects the LSE, at 32.768 kHz,
/// once it is ready. RCC_BDCR's LSEON may not be cleared while it is the
/// system clock (section 5.2.7).
#[test]
fn the_system_clock_switches_to_the_lse_once_it_is_ready() {
    let mut b = g0();
    b.write(BDCR, Size::Word, LSEON).unwrap();
    b.write(CFGR, Size::Word, 0b100).unwrap();
    b.cycle += us(1_000) - 1;
    b.poll();
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b000_100), "SWS is still HSISYS");
    b.cycle += 1;
    b.poll();
    assert_eq!((b.switched, b.shared.clocks.hclk()), (Some(32_768), 32_768));
    assert_eq!(b.read(CFGR, Size::Word), Ok(0b100_100));
    let refusal = refused("clearing RCC_BDCR's LSEON while the LSE clocks SYSCLK");
    assert_eq!(b.write(BDCR, Size::Word, 0), refusal);
    b.write(CFGR, Size::Word, 0).unwrap();
    assert_eq!(b.write(BDCR, Size::Word, 0), Ok(()));
}

/// The C031's LSI can be the system clock too.
///
/// RM0490 rev 6 section 6.4.3: SW = 011 selects the LSI. DS13867 rev 4
/// table 42: tSU(LSI) is 80 µs typical.
#[test]
fn the_c031s_system_clock_switches_to_the_lsi() {
    let mut b = bench();
    b.write(CSR2, Size::Word, LSION).unwrap();
    // 80 µs at the C031's 12 MHz after reset.
    b.cycle += 960;
    b.write(CFGR, Size::Word, 0b011).unwrap();
    assert_eq!((b.switched, b.read(CFGR, Size::Word)), (Some(32_000), Ok(0b011_011)));
}
