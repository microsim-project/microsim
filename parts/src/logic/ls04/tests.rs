//! Tests cite Texas Instruments' SN74LS04 datasheet, SDLS029C, by page, as it
//! has no section numbers.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{inverter_contenders, inverter_delay_after, inverter_table};

/// Each inverter follows the function table.
///
/// Page 2, function table.
#[test]
fn each_inverter_inverts() {
    let table = inverter_table(|sim, inverters| add(sim, inverters, Timing::TYPICAL_5V));
    assert_eq!(table, [[H, L]; 6]);
}

/// Y rises tPLH after A falls, and falls tPHL after A rises.
///
/// Page 6, switching characteristics of the SN74LS04 at VCC = 5 V and 25 °C:
/// tPLH from A to Y is 9 ns typical and 15 ns at most, and tPHL 10 ns typical
/// and 15 ns at most.
#[test]
fn y_follows_a_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 9, 10), (Timing::MAX_5V, 15, 15)] {
        let add = |sim: &mut _, inverters| add(sim, inverters, timing);
        let (rise, fall) = (inverter_delay_after(add, false), inverter_delay_after(add, true));
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 6 gives each output a high-level output current, IOH, and a low-level
/// one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = inverter_contenders(|sim, inverters| add(sim, inverters, Timing::TYPICAL_5V));
    assert_eq!(
        contenders,
        ["74LS04 1Y", "74LS04 2Y", "74LS04 3Y", "74LS04 4Y", "74LS04 5Y", "74LS04 6Y"]
    );
}

/// The SN74LS04's D, DB, N and NS packages put 1A and 1Y on pins 1 and 2, 2A
/// and 2Y on pins 3 and 4, 3A and 3Y on pins 5 and 6, 4A and 4Y on pins 9 and
/// 8, 5A and 5Y on pins 11 and 10, 6A and 6Y on pins 13 and 12, with GND on pin
/// 7 and VCC on pin 14.
///
/// SDLS029C page 1, the SN74LS04's D, DB, N or NS package, top view.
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
