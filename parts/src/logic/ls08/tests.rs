//! Tests cite Texas Instruments' SN74LS08 datasheet, SDLS033, by page, as it has no section
//! numbers.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{two_input_contenders, two_input_delay_after, two_input_table};

/// Each gate follows the function table.
///
/// Page 1, function table.
#[test]
fn each_gate_is_an_and() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(table, [[L, L, L, H]; 4]);
}

/// Y rises tPLH and falls tPHL after A changes, with B at H.
///
/// Page 4, switching characteristics of the SN74LS08 at VCC = 5 V and 25 °C: tPLH from A or B to Y
/// is 8 ns typical and 15 ns at most, and tPHL 10 ns typical and 20 ns at most.
#[test]
fn y_follows_its_inputs_after_tplh_and_tphl() {
    for (timing, tplh, tphl) in [(Timing::TYPICAL_5V, 8, 10), (Timing::MAX_5V, 15, 20)] {
        let add = |sim: &mut _, gates| add(sim, gates, timing);
        let a_rises = two_input_delay_after(add, true, true);
        let a_falls = two_input_delay_after(add, true, false);
        let (rise, fall) = (a_rises, a_falls);
        assert_eq!((rise, fall), (Time::from_ns(tplh), Time::from_ns(tphl)));
    }
}

/// Another driver on an output is a contention, as the outputs drive both levels.
///
/// Page 4 gives each output a high-level output current, IOH, and a low-level one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["74LS08 1Y", "74LS08 2Y", "74LS08 3Y", "74LS08 4Y"]);
}
