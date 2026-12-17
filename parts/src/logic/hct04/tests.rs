//! Tests cite Texas Instruments' SNx4HCT04 datasheet, SCLS042 rev F.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{inverter_contenders, inverter_delay, inverter_table};

/// Each inverter's Y is high while A is low, and low while A is high.
///
/// Table 7-1.
#[test]
fn each_inverter_inverts() {
    let table = inverter_table(|sim, inverters| add(sim, inverters, Timing::TYPICAL_4V5));
    assert_eq!(table, [[H, L]; 6]);
}

/// Y follows A after tpd, 14 ns typical at 4.5 V.
///
/// Section 5.5: tpd from A to Y at VCC = 4.5 V is 14 ns typical, and at most 20
/// ns at 25 °C and 25 ns for the SN74HCT04.
#[test]
fn y_follows_a_after_tpd() {
    let cases = [(Timing::TYPICAL_4V5, 14), (Timing::MAX_25C_4V5, 20), (Timing::MAX_SN74_4V5, 25)];
    for (timing, tpd) in cases {
        let delay = inverter_delay(|sim, inverters| add(sim, inverters, timing));
        assert_eq!(delay, Time::from_ns(tpd));
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 6, figure 6-1: the outputs are measured with the load circuit for
/// push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = inverter_contenders(|sim, inverters| add(sim, inverters, Timing::TYPICAL_4V5));
    assert_eq!(contenders, std::array::from_fn(|y| format!("74HCT04 {}Y", y + 1)));
}

/// The SN74HCT04's D, N, NS and PW packages put the inverters' A and Y on pins
/// 1 and 2, 3 and 4, 5 and 6, 9 and 8, 11 and 10, and 13 and 12, with GND on 7
/// and VCC on 14.
///
/// Section 4, the J, D, N, NS or PW package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{PACKAGE, pinout};

    let inverters = pinout(package_nets(PACKAGE.pins));
    assert_eq!(
        inverters.map(|inverter| [inverter.a, inverter.y].map(pin_number)),
        [[1, 2], [3, 4], [5, 6], [9, 8], [11, 10], [13, 12]]
    );
    check_pinout(PACKAGE, inverters.iter().flat_map(|inverter| [inverter.a, inverter.y]));
}
