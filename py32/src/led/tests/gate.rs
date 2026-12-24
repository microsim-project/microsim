//! What the LED controller does without its clock, once RCC_APBENR2 has stopped
//! it. RM section
//! 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual peripherals
//! and memories can be stopped at any time to reduce power consumption".

use microsim_core::FindingKind;
use microsim_core::sim::Time;

use super::*;

const LEDEN: u32 = 1 << 23;

/// The digit that is lit stays lit without the clock, and the scan goes on
/// where it was. That is a finding.
#[test]
fn a_scan_stands_still_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.set(reg::TR, 5 << 8 | 20).set(reg::CR, 1 << 1 | LEDON);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 110), Ok(()));
    assert_eq!(shown(b.at(600)), lit(0));
    assert_eq!(b.clocks(RCC_APBENR2, LEDEN, 1110), Ok(()));
    assert_eq!(b.at(1119).read(reg::IR), 0);
    assert_eq!(b.at(1120).read(reg::IR), FLAG);
    assert_eq!(shown(b.at(1121)), NONE);
    assert_eq!(shown(b.at(1126)), lit(1));
    assert_eq!(b.stopped(), ["an LED controller"]);
}

/// Without a scan, as with T2 at 0 (RM section 16.3.3), nothing is at work.
#[test]
fn a_controller_that_does_not_scan_may_lose_its_clock() {
    let mut b = bench();
    b.set(reg::TR, 20).set(reg::CR, LEDON);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 110), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, LEDEN, 200), Ok(()));
    assert_eq!(b.read(reg::CR), LEDON);
    assert_eq!(b.stopped(), [""; 0]);
}

/// The phase of a divided PCLK is not modelled.
#[test]
fn a_scan_on_a_divided_pclk_keeps_its_clock() {
    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::TR, 5 << 8 | 20).set(reg::CR, LEDON);
    let text = b.clocks(RCC_APBENR2, 0, 110).unwrap_err();
    assert!(text.contains("an LED controller that scans, with an APB prescaler"), "{text}");
    b.set(reg::CR, 0);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 111), Ok(()));
}

/// A system reset puts the outputs back as at power-on, also if the clock was
/// stopped while a digit was lit.
#[test]
fn a_reset_without_the_clock_puts_the_outputs_back() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.set(reg::TR, 5 << 8 | 20).set(reg::CR, 1 << 1 | LEDON);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 110), Ok(()));
    assert_eq!(shown(b.at(200)), lit(0));
    b.system_reset();
    route(&mut b);
    let later = b.mcu.now() + Time::from_us(1);
    b.mcu.advance_to(later).unwrap();
    // Pins that float read as neither.
    for (pins, level) in [(&COM_PINS[..], Level::High), (&SEGMENT_PINS[..], Level::Low)] {
        for pin in pins {
            assert_eq!(b.mcu.nets().level(b.mcu.pin(pin).unwrap()), level, "{pin}");
        }
    }
}
