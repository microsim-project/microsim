//! Tests cite Texas Instruments' SN54LS02/SN74LS02 datasheet, SDLS027, revised March 1988, by
//! page, as it has no section numbers.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{two_input_contenders, two_input_delay_after, two_input_table};

/// Each gate's Y is high only while A and B are both low.
///
/// Page 1, function table.
#[test]
fn each_gate_is_a_nor() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(table, [[H, L, L, L]; 4]);
}

/// Y falls tPHL after A rises, and rises tPLH after A falls, with B low.
///
/// Page 4, switching characteristics of the SN74LS02 at VCC = 5 V and 25 °C: tPLH and tPHL from
/// A or B to Y are 10 ns typical and 15 ns at most.
#[test]
fn y_follows_its_inputs_after_tplh_and_tphl() {
    for (timing, tpd) in [(Timing::TYPICAL_5V, 10), (Timing::MAX_5V, 15)] {
        let add = |sim: &mut _, gates| add(sim, gates, timing);
        let fall = two_input_delay_after(add, false, true);
        let rise = two_input_delay_after(add, false, false);
        assert_eq!((rise, fall), (Time::from_ns(tpd), Time::from_ns(tpd)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both levels.
///
/// Page 4 gives each output a high-level output current, IOH, and a low-level one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["74LS02 1Y", "74LS02 2Y", "74LS02 3Y", "74LS02 4Y"]);
}
