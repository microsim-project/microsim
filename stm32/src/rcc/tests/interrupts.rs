//! The clock ready interrupts: RCC_CIER, RCC_CIFR and RCC_CICR, on the
//! STM32G071 and the STM32C031.

use super::*;
use crate::stm32g071;

/// RCC's interrupt line, RM0444 rev 6 table 61 and RM0490 rev 6 table 52:
/// position 4.
const IRQ: u64 = 1 << 4;

/// HCLK cycles at 16 MHz, the G071's after reset, in `us` microseconds.
fn us(us: u64) -> u64 {
    16 * us
}

fn g0() -> Bench {
    bench_of(stm32g071::device())
}

impl Bench {
    /// RCC's interrupt request at the current cycle.
    fn requests(&self) -> bool {
        self.rcc.interrupts(self.cycle) & IRQ != 0
    }
}

/// RM0444 rev 6 section 5.4.7: LSIRDYF is "Set by hardware when the LSI
/// clock becomes stable and LSIRDYIE is set", and "Cleared by software
/// setting the LSIRDYC bit" (section 5.4.8). DS12232 rev 5 table 42:
/// tSU(LSI) is 80 µs typical.
#[test]
fn a_flag_rises_when_its_clock_becomes_ready_and_cicr_clears_it() {
    let mut b = g0();
    b.write(CIER, Size::Word, LSIRDYF).unwrap();
    assert_eq!(b.read(CIER, Size::Word), Ok(LSIRDYF));
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.cycle += us(80) - 1;
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
    assert!(!b.requests());
    b.cycle += 1;
    assert_eq!(b.read(CIFR, Size::Word), Ok(LSIRDYF));
    assert!(b.requests());
    b.write(CICR, Size::Word, LSIRDYF).unwrap();
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
    assert!(!b.requests());
    b.cycle += us(100);
    assert_eq!(b.read(CIFR, Size::Word), Ok(0), "the LSI became ready once");
}

/// Clearing an enable keeps its flag and the request, until RCC_CICR clears
/// the flag.
///
/// RM0444 rev 6 section 5.4.6 leaves it open. A revision B STM32G071 on a
/// NUCLEO-G071RB keeps LSIRDYF, ITLINE4's RCC and NVIC's request after
/// LSIRDYIE is cleared (ENG-1147, 2026-12-24).
#[test]
fn clearing_an_enable_keeps_the_flag_and_the_request() {
    let mut b = g0();
    b.write(CIER, Size::Word, LSIRDYF).unwrap();
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.cycle += us(80);
    b.write(CIER, Size::Word, 0).unwrap();
    assert_eq!(b.read(CIFR, Size::Word), Ok(LSIRDYF));
    assert!(b.requests());
    b.write(CICR, Size::Word, LSIRDYF).unwrap();
    assert!(!b.requests());
}

/// A clock that became ready before its enable was set sets no flag: the
/// flag rises as the clock "becomes stable" while the enable is set (RM0444
/// rev 6 section 5.4.7). So HSI16, ready from reset, sets none.
#[test]
fn a_clock_that_was_ready_before_its_enable_sets_no_flag() {
    let mut b = g0();
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.cycle += us(81);
    b.write(CIER, Size::Word, LSIRDYF | HSIRDYF).unwrap();
    b.cycle += us(10);
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
}

/// As above, for each enable set by itself: the time it was set is its own.
#[test]
fn an_enable_set_alone_ignores_a_clock_that_was_ready_before() {
    let mut b = g0();
    b.cycle += us(10);
    b.write(CIER, Size::Word, HSIRDYF).unwrap();
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
}

/// RM0444 rev 6 section 5.4.7: HSIRDYF rises when HSI16 becomes stable "in
/// a response to setting the HSION". DS12232 rev 5 table 41: tsu(HSI16) is
/// 0.8 µs typical, 12.8 cycles at 16 MHz.
#[test]
fn hsirdyf_rises_once_hsi16_restarts() {
    let mut b = g0();
    b.write(CSR2, Size::Word, LSION).unwrap();
    b.cycle += us(80);
    b.write(CFGR, Size::Word, 0b011).unwrap();
    b.write(CR, Size::Word, 0).unwrap();
    b.cycle += 6;
    b.write(CIER, Size::Word, HSIRDYF).unwrap();
    b.write(CR, Size::Word, HSION).unwrap();
    b.cycle += 12;
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
    b.cycle += 1;
    assert_eq!(b.read(CIFR, Size::Word), Ok(HSIRDYF));
}

/// RM0444 rev 6 section 5.4.7: PLLRDYF is "Set by hardware when the PLL
/// locks and PLLRDYIE is set", and HSERDYF "when the HSE clock becomes
/// stable and HSERDYIE is set". DS12232 rev 5 table 43: tLOCK is 15 µs.
#[test]
fn the_pll_and_the_hse_raise_their_flags() {
    let mut b = g0();
    add_crystal(&mut b.sim, b.shared.hse_pins.as_ref(), 8_000_000, Time::from_ms(1));
    b.write(CIER, Size::Word, PLLRDYF | HSERDYF).unwrap();
    b.write(PLLCFGR, Size::Word, pll::PLLSRC_HSI16 | 8 << 8 | 1 << 29 | pll::PLLREN).unwrap();
    b.write(CR, Size::Word, HSION | PLLON | HSEON).unwrap();
    b.cycle += us(15);
    assert_eq!(b.read(CIFR, Size::Word), Ok(PLLRDYF));
    b.cycle += us(1_000);
    assert_eq!(b.read(CIFR, Size::Word), Ok(PLLRDYF | HSERDYF));
    b.write(CICR, Size::Word, PLLRDYF | HSERDYF).unwrap();
    assert_eq!(b.read(CIFR, Size::Word), Ok(0));
}

/// RM0444 rev 6 section 5.4.6: HSI48RDYIE is for chips with the HSI48,
/// which table 1 gives only the G0B1 and G0C1. RM0490 rev 6 section 6.4.5:
/// HSIUSB48RDYIE is "Only applicable to STM32C071xx", and the C0 has no
/// PLL.
#[test]
fn the_enables_of_missing_clocks_are_reserved() {
    let reserved = refused("setting a reserved bit in an RCC register");
    let mut b = g0();
    assert_eq!(b.write(CIER, Size::Word, 1 << 2), reserved);
    assert_eq!(b.write(CICR, Size::Word, 1 << 6), reserved);
    let mut b = bench();
    assert_eq!(b.write(CIER, Size::Word, 1 << 2), reserved);
    assert_eq!(b.write(CIER, Size::Word, PLLRDYF), reserved);
}

/// RM0490 rev 6 section 6.4: a reset puts RCC_CIER and RCC_CIFR back to 0.
#[test]
fn a_reset_clears_the_enables_and_the_flags() {
    let mut b = bench();
    b.write(CIER, Size::Word, LSIRDYF).unwrap();
    b.write(CSR2, Size::Word, LSION).unwrap();
    // 80 µs at the C031's 12 MHz after reset.
    b.cycle += 960;
    assert_eq!(b.read(CIFR, Size::Word), Ok(LSIRDYF));
    reset(&mut b, Reset::External);
    assert_eq!((b.read(CIER, Size::Word), b.read(CIFR, Size::Word)), (Ok(0), Ok(0)));
}
