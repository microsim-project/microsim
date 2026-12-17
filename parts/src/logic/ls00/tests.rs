//! Tests cite Texas Instruments' SN74LS00 datasheet, SDLS025D.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{two_input_contenders, two_input_delay_after, two_input_table};

/// Each gate follows the function table.
///
/// Section 8.4, table 1.
#[test]
fn each_gate_is_a_nand() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(table, [[H, H, H, L]; 4]);
}

/// Y rises tPLH and falls tPHL after A changes, with B at H.
///
/// Section 6.9, switching characteristics of the SNx4LS00 at VCC = 5 V and 25
/// °C: tPLH from A or B to Y is 9 ns typical and 15 ns at most, and tPHL 10 ns
/// typical and 15 ns at most.
#[test]
fn y_follows_its_inputs_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 9, 10), (Timing::MAX_5V, 15, 15)] {
        let add = |sim: &mut Builder, gates| add(sim, gates, timing);
        let a_rises = two_input_delay_after(add, true, true);
        let a_falls = two_input_delay_after(add, true, false);
        let (rise, fall) = (a_falls, a_rises);
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Section 9.2.1: the outputs have "unbalanced output drive with IOL and IOH".
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["1Y", "2Y", "3Y", "4Y"]);
}

/// The SN74LS00's D, DB, N and NS packages put 1A, 1B and 1Y on pins 1, 2 and
/// 3, 2A, 2B and 2Y on pins 4, 5 and 6, 3A, 3B and 3Y on pins 10, 9 and 8, 4A,
/// 4B and 4Y on pins 13, 12 and 11, with GND on pin 7 and VCC on pin 14.
///
/// SDLS025D section 5, the pin configuration of the SN74LS00's D, DB, N and NS
/// packages.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{PACKAGE, pinout};

    let gates = pinout(package_nets(PACKAGE.pins));
    assert_eq!(
        gates.map(|gate| [gate.a, gate.b, gate.y].map(pin_number)),
        [[1, 2, 3], [4, 5, 6], [10, 9, 8], [13, 12, 11]]
    );
    check_pinout(PACKAGE, gates.iter().flat_map(|gate| [gate.a, gate.b, gate.y]));
}
