//! What a comparator does without its clock, once RCC_APBENR2 has stopped it.
//! RM section 15.3.7: "APB clock and COMP clock are controlled by
//! RCC_APBENR2.COMP1EN (and RCC_APBENR2.COMP2EN)".

use super::*;

const COMPS: u32 = 0b11 << 21;

/// The latch and the filter need the clock (RM section 15.3.3), so the output
/// holds without it, and follows the comparison once it is back.
#[test]
fn the_output_holds_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.pair(0);
    let out = b.mcu.nets().find("COMP1_OUT").unwrap();
    let now = b.now();
    assert_eq!(b.clocks(RCC_APBENR2, 0, now), Ok(()));
    b.volts("PA1", 3.0).wait(1000);
    assert_eq!(b.mcu.nets().level(out), Level::Low);
    let now = b.now();
    assert_eq!(b.clocks(RCC_APBENR2, COMPS, now), Ok(()));
    assert!(!b.out(COMP1));
    assert!(b.wait(1).out(COMP1));
    assert_eq!(b.stopped(), ["a comparator"]);
}

/// A comparison that is as before once the clock is back changes nothing.
#[test]
fn a_change_that_ends_without_the_clock_is_missed() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.pair(0);
    let now = b.now();
    assert_eq!(b.clocks(RCC_APBENR2, 0, now), Ok(()));
    b.volts("PA1", 3.0).wait(500).volts("PA1", 1.0).wait(500);
    let now = b.now();
    assert_eq!(b.clocks(RCC_APBENR2, COMPS, now), Ok(()));
    assert_eq!(b.changes_after(100), None);
}

/// The filter's periods are those of the clock: RM section 15.3.8 and figure
/// 15-3.
#[test]
fn the_filter_waits_for_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.put(COMP1 + reg::FR, 9 << 16 | FLTEN).pair(0).volts("PA1", 3.0).wait(5);
    let now = b.now();
    assert_eq!(b.clocks(RCC_APBENR2, 0, now), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, COMPS, now + 1000), Ok(()));
    // The latch takes the change in the first cycle, and ten periods follow.
    assert_eq!(b.changes_after(100), Some(6));
}

/// One that is off may lose its clock, and one on a divided PCLK may not.
#[test]
fn a_comparator_loses_its_clock_only_where_that_is_modelled() {
    let mut b = bench();
    b.put(COMP1, PA1 | PB1);
    assert_eq!(b.clocks(RCC_APBENR2, 0, 110), Ok(()));
    assert_eq!(b.stopped(), [""; 0]);

    let mut b = bench();
    b.put(0x4002_1008, 0b100 << 12).pair(0); // RCC_CFGR: PPRE
    let now = b.now();
    let text = b.clocks(RCC_APBENR2, 0, now).unwrap_err();
    assert!(text.contains("a comparator that is on, with an APB prescaler above 1"), "{text}");
}
