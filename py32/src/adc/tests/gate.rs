//! What the ADC does without its clock, once RCC_APBENR2 has stopped it. RM
//! section 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual
//! peripherals and memories can be stopped at any time to reduce power
//! consumption".

use super::*;

const RCC_CFGR: u32 = 0x4002_1008;
const ADCEN: u32 = 1 << 20;

/// A conversion stands still without PCLK, and goes on where it was. That is a
/// finding.
#[test]
fn a_conversion_stands_still_without_the_clock() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    let start = b.start();
    assert_eq!(b.clocks(RCC_APBENR2, 0, start + 6), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, ADCEN, start + 1006), Ok(()));
    assert_eq!(b.until(EOC), start + 1000 + CONVERSION);
    assert_eq!(b.read(reg::DR), code(1.0));
    assert_eq!(b.stopped(), ["an ADC"]);
}

/// So does a calibration.
#[test]
fn a_calibration_stands_still_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.set(reg::CR, ADCAL);
    let done = b.now() + CALIBRATION / 2;
    assert_eq!(b.clocks(RCC_APBENR2, 0, done - 50), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, ADCEN, done + 950), Ok(()));
    assert_eq!(b.at(done + 999).read(reg::CR), ADCAL);
    assert_eq!(b.at(done + 1000).read(reg::CR), 0);
    assert_eq!(b.stopped(), ["an ADC"]);
}

/// A trigger that comes and goes without the clock starts nothing. The next one
/// does.
#[test]
fn a_trigger_is_missed_without_the_clock() {
    let mut b = triggered_by(TIM3, 1000, EXTSEL_TIM3_TRGO | EXTEN_RISING);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.start();
    let started = run_timer(&mut b, TIM3);
    assert_eq!(b.clocks(RCC_APBENR2, 0, started + 500), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, ADCEN, started + 1500), Ok(()));
    assert_eq!(b.at(started + 1900).read(reg::ISR), 0);
    let done = b.until(EOC) - started;
    assert!((2000..2000 + CONVERSION + 4).contains(&done), "{done}");
}

/// An ADC with ADEN set that converts nothing may lose its clock, and one that
/// is off.
#[test]
fn an_idle_adc_may_lose_its_clock() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CR, ADEN);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 200), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, ADCEN, 1200), Ok(()));
    let start = b.at(1201).set(reg::CR, ADSTART).now();
    assert_eq!(b.until(EOC), start + CONVERSION);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 1300), Ok(()));
    assert!(b.kinds().is_empty(), "{:?}", b.kinds());
}

/// The model covers neither the HSI behind the gate, nor the phase of a divided
/// PCLK.
#[test]
fn an_adc_on_another_clock_than_hclk_keeps_it() {
    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.set(reg::CFGR2, 0b1000 << 28).set(reg::CR, ADEN);
    let text = b.clocks(RCC_APBENR2, 0, 110).unwrap_err();
    assert!(text.contains("an ADC that is on, on the HSI"), "{text}");

    let mut b = with_inputs(&[("PA1", 1.0)]);
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    let start = b.start();
    let text = b.clocks(RCC_APBENR2, 0, start + 6).unwrap_err();
    assert!(text.contains("a busy ADC with an APB prescaler above 1"), "{text}");
}
