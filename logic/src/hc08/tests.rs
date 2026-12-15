//! Tests cite Texas Instruments' SNx4HC08 datasheet, SCLS081 rev J.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use crate::testing::{two_input_contenders, two_input_delay, two_input_table};

/// Table 7-1: Y is high only while A and B are both high.
#[test]
fn each_gate_is_an_and() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(table, [[L, L, L, H]; 4]);
}

/// Section 5.7: tpd from A or B to Y at VCC = 4.5 V is 10 ns typical, and at
/// most 20 ns at 25 °C and 25 ns from −40 °C to 85 °C.
#[test]
fn y_follows_its_inputs_after_tpd() {
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 10), (Timing::MAX_SN74_4V5, 25)] {
        let delay = two_input_delay(|sim, gates| add(sim, gates, timing), true);
        assert_eq!(delay, Time::from_ns(tpd));
    }
}

/// The outputs are push-pull: another driver on one is a contention.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(contenders, ["74HC08 1Y", "74HC08 2Y", "74HC08 3Y", "74HC08 4Y"]);
}
