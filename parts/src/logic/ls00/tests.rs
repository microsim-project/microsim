//! Tests cite Texas Instruments' SN74LS00 datasheet, SDLS025D.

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
/// Section 6.9, switching characteristics of the SNx4LS00 at VCC = 5 V and 25 °C: tPLH from A or B
/// to Y is 9 ns typical and 15 ns at most, and tPHL 10 ns typical and 15 ns at most.
#[test]
fn y_follows_its_inputs_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 9, 10), (Timing::MAX_5V, 15, 15)] {
        let add = |sim: &mut _, gates| add(sim, gates, timing);
        let a_rises = two_input_delay_after(add, true, true);
        let a_falls = two_input_delay_after(add, true, false);
        let (rise, fall) = (a_falls, a_rises);
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both levels.
///
/// Section 9.2.1: the outputs have "unbalanced output drive with IOL and IOH".
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["74LS00 1Y", "74LS00 2Y", "74LS00 3Y", "74LS00 4Y"]);
}
