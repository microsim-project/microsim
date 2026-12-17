//! Tests cite Texas Instruments' SNx4HC138 datasheet, SCLS107 rev G.

use microsim_core::sim::Sim;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};

use super::{Pins, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

/// A 74HC138 with its inputs in the order of table 8-1: G1, G2A, G2B, C, B
/// and A.
fn chip(timing: Timing) -> impl Fn(&mut Sim, [NetId; 6], [NetId; 8]) {
    move |sim, [g1, g2a, g2b, c, b, a], y| {
        add(sim, Pins { select: [a, b, c], g1, g2a, g2b, y }, timing);
    }
}

/// The outputs follow the function table, row by row.
///
/// Table 8-1, as the datasheet gives it.
#[test]
fn the_outputs_follow_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G1 G2A G2B C B A  Y0 Y1 Y2 Y3 Y4 Y5 Y6 Y7
        "X H X  X X X  H H H H H H H H",
        "X X H  X X X  H H H H H H H H",
        "L X X  X X X  H H H H H H H H",
        "H L L  L L L  L H H H H H H H",
        "H L L  L L H  H L H H H H H H",
        "H L L  L H L  H H L H H H H H",
        "H L L  L H H  H H H L H H H H",
        "H L L  H L L  H H H H L H H H",
        "H L L  H L H  H H H H H L H H",
        "H L L  H H L  H H H H H H L H",
        "H L L  H H H  H H H H H H H L",
    ];
    check_function_table(chip(Timing::TYPICAL_4V5), &rows);
}

/// An unknown select input leaves every output unknown only while the chip is
/// enabled.
///
/// While the chip is enabled, a select input that is not a plain 0 or 1 leaves
/// every output unknown. While an enable is inactive, table 8-1 marks the
/// select inputs X, and every output is high.
#[test]
fn an_unknown_select_input_matters_only_while_enabled() {
    let chip = chip(Timing::TYPICAL_4V5);
    assert_eq!(settled(&chip, [H, L, L, L, U, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [L, L, L, L, U, L]), [Level::High; 8]);
    assert_eq!(settled(&chip, [U, L, L, L, L, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [U, H, L, L, L, L]), [Level::High; 8]);
}

/// The outputs follow the select and enable inputs after tpd, 18 ns typical at
/// 4.5 V.
///
/// Section 6.9: tpd from A, B or C, and from an enable, to any Y at VCC = 4.5
/// V, 18 ns typical. Section 6.10: at most 45 ns from A, B or C and 39 ns from
/// an enable over −40 °C to 85 °C.
#[test]
fn outputs_follow_their_inputs_after_tpd() {
    let enabled = [true, false, false, false, false, false];
    let mut a_high = enabled;
    a_high[5] = true;
    let mut disabled = enabled;
    disabled[0] = false;
    for (timing, select, enable) in [(Timing::TYPICAL_4V5, 18, 18), (Timing::MAX_SN74_4V5, 45, 39)]
    {
        let chip = chip(timing);
        // Y0 rises and Y1 falls when A rises.
        assert_eq!(output_delay(&chip, enabled, a_high, 0), Time::from_ns(select));
        assert_eq!(output_delay(&chip, enabled, a_high, 1), Time::from_ns(select));
        // Y0 rises when G1 falls.
        assert_eq!(output_delay(&chip, enabled, disabled, 0), Time::from_ns(enable));
        assert_eq!(output_delay(&chip, disabled, enabled, 0), Time::from_ns(enable));
    }
}

/// When a select and an enable input change at the same instant, the
/// output follows after the slower of their delays.
///
/// The datasheet does not say. The slower delay of section 6.10 is the
/// one the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longer_delay() {
    let disabled = [false, false, false, false, false, false];
    let y1 = [true, false, false, false, false, true];
    let delay = output_delay(chip(Timing::MAX_SN74_4V5), disabled, y1, 1);
    assert_eq!(delay, Time::from_ns(45));
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// The datasheet does not name the output stage. The model drives the outputs
/// both high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::TYPICAL_4V5), [H, L, L, L, L, L]);
    assert_eq!(contenders, std::array::from_fn(|y| format!("74HC138 Y{y}")));
}
