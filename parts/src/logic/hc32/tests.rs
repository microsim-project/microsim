//! Tests cite Texas Instruments' SNx4HC32 datasheet, SCLS200 rev F.

use microsim_core::param::{Limits, Values};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{SN74_2V, SN74HC32, Timing, add};
use crate::logic::gates::gate_pins;
use microsim_logic::testing::{two_input_contenders, two_input_delay, two_input_table};

/// Each gate's Y is low only while A and B are both low.
///
/// Table 8-1.
#[test]
fn each_gate_is_an_or() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(table, [[L, H, H, H]; 4]);
}

/// Y follows A and B after tpd, 10 ns typical at 4.5 V.
///
/// Section 6.8: tpd from A or B to Y at VCC = 4.5 V is 10 ns typical, and at
/// most 20 ns at 25 °C and 25 ns from −40 °C to 85 °C.
#[test]
fn y_follows_its_inputs_after_tpd() {
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 10), (Timing::MAX_SN74_4V5, 25)] {
        let delay = two_input_delay(|sim, gates| add(sim, gates, timing), false);
        assert_eq!(delay, Time::from_ns(tpd));
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 8.3.1: the outputs are balanced CMOS push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_4V5));
    assert_eq!(contenders, ["1Y", "2Y", "3Y", "4Y"]);
}

/// The SN74HC32's D, DB, N, NS and PW packages put 1A, 1B and 1Y on pins 1, 2
/// and 3, 2A, 2B and 2Y on 4, 5 and 6, 3A, 3B and 3Y on 9, 10 and 8, and 4A, 4B
/// and 4Y on 12, 13 and 11, with GND on 7 and VCC on 14.
///
/// Section 5, figure 5-1 and the pin functions table.
#[test]
fn the_pinout_follows_the_datasheet() {
    assert_eq!(gate_pins(&SN74HC32), [[1, 2, 3], [4, 5, 6], [9, 10, 8], [12, 13, 11]]);
}

/// Section 6.8: tpd at VCC = 2 V is 50 ns typical at 25 °C, and at most 125 ns from
/// −40 °C to 85 °C.
#[test]
fn y_is_slower_at_a_lower_supply() {
    assert_eq!(SN74HC32.columns[0].parameters, SN74_2V);
    let delay = Limits {
        minimum: None,
        typical: Some(Time::from_ns(50)),
        maximum: Some(Time::from_ns(125)),
    };
    assert_eq!(SN74_2V.row("tpd").unwrap().values, Values::Time(delay));
}
