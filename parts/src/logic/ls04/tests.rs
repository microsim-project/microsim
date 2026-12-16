//! Tests cite Texas Instruments' SN74LS04 datasheet, SDLS029C, by page, as it has no section
//! numbers.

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
/// Page 6, switching characteristics of the SN74LS04 at VCC = 5 V and 25 °C: tPLH from A to Y is 9
/// ns typical and 15 ns at most, and tPHL 10 ns typical and 15 ns at most.
#[test]
fn y_follows_a_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 9, 10), (Timing::MAX_5V, 15, 15)] {
        let add = |sim: &mut _, inverters| add(sim, inverters, timing);
        let (rise, fall) = (inverter_delay_after(add, false), inverter_delay_after(add, true));
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both levels.
///
/// Page 6 gives each output a high-level output current, IOH, and a low-level one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = inverter_contenders(|sim, inverters| add(sim, inverters, Timing::TYPICAL_5V));
    assert_eq!(
        contenders,
        ["74LS04 1Y", "74LS04 2Y", "74LS04 3Y", "74LS04 4Y", "74LS04 5Y", "74LS04 6Y"]
    );
}
