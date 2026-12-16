//! Tests cite Texas Instruments' SNx4HC04 datasheet, SCLS078 rev H.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level::{High as H, Low as L};

use super::{Timing, add};
use microsim_logic::testing::{inverter_contenders, inverter_delay, inverter_table};

/// Each inverter's Y is high while A is low, and low while A is high.
///
/// Table 8-1.
#[test]
fn each_inverter_inverts() {
    let table = inverter_table(|sim, inverters| add(sim, inverters, Timing::TYPICAL_4V5));
    assert_eq!(table, [[H, L]; 6]);
}

/// Y follows A after tpd, 9 ns typical at 4.5 V.
///
/// Section 6.7: tpd from A to Y at VCC = 4.5 V is 9 ns typical, and at most
/// 19 ns at 25 °C and 24 ns from −40 °C to 85 °C.
#[test]
fn y_follows_a_after_tpd() {
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 9), (Timing::MAX_SN74_4V5, 24)] {
        let delay = inverter_delay(|sim, inverters| add(sim, inverters, timing));
        assert_eq!(delay, Time::from_ns(tpd));
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 8.3.1: the outputs are balanced CMOS push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = inverter_contenders(|sim, inverters| add(sim, inverters, Timing::TYPICAL_4V5));
    assert_eq!(
        contenders,
        ["74HC04 1Y", "74HC04 2Y", "74HC04 3Y", "74HC04 4Y", "74HC04 5Y", "74HC04 6Y"]
    );
}
