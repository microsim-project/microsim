//! Tests cite Texas Instruments' SNx4HC00 datasheet, SCLS181 rev H.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{two_input_contenders, two_input_delay, two_input_table};

/// Each gate's Y is low only while A and B are both high.
///
/// Table 8-1.
#[test]
fn each_gate_is_a_nand() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(table, [[H, H, H, L]; 4]);
}

/// Y follows A and B after tpd, 9 ns typical at 4.5 V.
///
/// Section 6.7: tpd from A or B to Y at VCC = 4.5 V is 9 ns typical, and at
/// most 18 ns at 25 °C and 23 ns from −40 °C to 85 °C.
#[test]
fn y_follows_its_inputs_after_tpd() {
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 9), (Timing::MAX_SN74_4V5, 23)] {
        let delay = two_input_delay(|sim, gates| add(sim, gates, timing), true);
        assert_eq!(delay, Time::from_ns(tpd));
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 8.3: the outputs are balanced CMOS push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(contenders, ["74HC00 1Y", "74HC00 2Y", "74HC00 3Y", "74HC00 4Y"]);
}
