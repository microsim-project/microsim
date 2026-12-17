//! Tests cite Texas Instruments' SN74LS32 datasheet, SDLS100, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{two_input_contenders, two_input_delay_after, two_input_table};

/// Each gate follows the function table.
///
/// Page 1, function table.
#[test]
fn each_gate_is_an_or() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(table, [[L, H, H, H]; 4]);
}

/// Y rises tPLH and falls tPHL after A changes, with B at L.
///
/// Page 4, switching characteristics of the SN74LS32 at VCC = 5 V and 25 °C:
/// tPLH and tPHL from A or B to Y are 14 ns typical and 22 ns at most.
#[test]
fn y_follows_its_inputs_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 14, 14), (Timing::MAX_5V, 22, 22)] {
        let add = |sim: &mut Builder, gates| add(sim, gates, timing);
        let a_rises = two_input_delay_after(add, false, true);
        let a_falls = two_input_delay_after(add, false, false);
        let (rise, fall) = (a_rises, a_falls);
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 4 gives each output a high-level output current, IOH, and a low-level
/// one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["1Y", "2Y", "3Y", "4Y"]);
}

/// The SN74LS32's D and N packages put 1A, 1B and 1Y on pins 1, 2 and 3, 2A, 2B
/// and 2Y on pins 4, 5 and 6, 3A, 3B and 3Y on pins 9, 10 and 8, 4A, 4B and 4Y
/// on pins 12, 13 and 11, with GND on pin 7 and VCC on pin 14.
///
/// SDLS100 page 1, the SN74LS32's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{PACKAGE, pinout};

    let gates = pinout(package_nets(PACKAGE.pins));
    assert_eq!(
        gates.map(|gate| [gate.a, gate.b, gate.y].map(pin_number)),
        [[1, 2, 3], [4, 5, 6], [9, 10, 8], [12, 13, 11]]
    );
    check_pinout(PACKAGE, gates.iter().flat_map(|gate| [gate.a, gate.b, gate.y]));
}
