//! What the LPTIM does without its clock, once RCC_APBENR1 has stopped it. RM
//! section 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual
//! peripherals and memories can be stopped at any time to reduce power
//! consumption".

use super::*;

/// The counter stands still without PCLK, and goes on where it was. That is a
/// finding.
#[test]
fn the_counter_stands_still_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    start(b.at(100), 20);
    assert_eq!(b.at(110).read(reg::CNT), 5);
    assert_eq!(b.clocks(RCC_APBENR1, 0, 110), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR1, LPTIMEN, 1110), Ok(()));
    for (cycle, count, isr) in [(1111, 6, 0), (1124, 19, 0), (1125, 20, ARRM)] {
        assert_eq!((b.at(cycle).read(reg::CNT), b.read(reg::ISR)), (count, isr), "at {cycle}");
    }
    assert!(!b.requests(IRQ) && b.at(1126).requests(IRQ));
    assert_eq!(b.stopped(), ["an LPTIM"]);
}

/// An LPTIM with ENABLE set and nothing to do may lose its clock, and counts
/// once it is back.
#[test]
fn an_idle_lptim_may_lose_its_clock() {
    let mut b = bench();
    start(b.at(100), 5);
    b.at(200).set(reg::ICR, ARRM);
    assert_eq!(b.clocks(RCC_APBENR1, 0, 200), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR1, LPTIMEN, 1200), Ok(()));
    b.at(1300).set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!(b.at(1307).read(reg::ISR), 0);
    assert_eq!(b.at(1308).read(reg::ISR), ARRM);
    assert_eq!(b.stopped(), [""; 0]);
}

/// The model does not cover the LSI and the LSE behind the gate, nor the phase
/// of a divided PCLK.
#[test]
fn an_lptim_on_another_clock_than_hclk_keeps_it() {
    let mut b = bench();
    b.or(RCC_CCIPR, LPTIM_LSI).at(100).or(RCC_CSR, 1).set(reg::CR, ENABLE);
    let text = b.clocks(RCC_APBENR1, 0, 110).unwrap_err();
    assert!(text.contains("an LPTIM that is on, on the LSI or the LSE"), "{text}");

    let mut b = bench();
    b.or(RCC_CFGR, 0b100 << 12);
    b.set(reg::CR, ENABLE);
    let text = b.clocks(RCC_APBENR1, 0, 110).unwrap_err();
    assert!(text.contains("an LPTIM that is on, with an APB prescaler above 1"), "{text}");
    b.set(reg::CR, 0);
    assert_eq!(b.clocks(RCC_APBENR1, 0, 111), Ok(()));
}
