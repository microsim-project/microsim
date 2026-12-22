//! Tests cite Texas Instruments' CDx4HC138 datasheet, SCHS147 rev J, for the
//! CD74HCT138.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};

use super::{Pins, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74HCT138 with its inputs in the order of table 7-1: G2, G̅1, G̅0, A2, A1 and
/// A0.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 6], [NetId; 8]) {
    move |sim, [g2, g1, g0, a2, a1, a0], y| {
        add(sim, Pins { address: [a0, a1, a2], g0, g1, g2, y }, timing);
    }
}

/// The outputs follow the function table, row by row.
///
/// Table 7-1, as the datasheet gives it.
#[test]
fn the_outputs_follow_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G2 G̅1 G̅0 A2 A1 A0  Y0 Y1 Y2 Y3 Y4 Y5 Y6 Y7
        "X X H  X X X  H H H H H H H H",
        "L X X  X X X  H H H H H H H H",
        "X H X  X X X  H H H H H H H H",
        "H L L  L L L  L H H H H H H H",
        "H L L  L L H  H L H H H H H H",
        "H L L  L H L  H H L H H H H H",
        "H L L  L H H  H H H L H H H H",
        "H L L  H L L  H H H H L H H H",
        "H L L  H L H  H H H H H L H H",
        "H L L  H H L  H H H H H H L H",
        "H L L  H H H  H H H H H H H L",
    ];
    check_function_table(chip(Timing::MAX_25C_4V5), &rows);
}

/// An unknown address or enable input leaves every output unknown only while no
/// other enable is inactive.
///
/// Table 7-1: while an enable is inactive, the other inputs are X, and every
/// output is high.
#[test]
fn an_unknown_input_matters_only_while_no_other_enable_is_inactive() {
    let chip = chip(Timing::MAX_25C_4V5);
    assert_eq!(settled(&chip, [H, L, L, L, U, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [L, L, L, L, U, L]), [Level::High; 8]);
    assert_eq!(settled(&chip, [U, L, L, L, L, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [U, H, L, L, L, L]), [Level::High; 8]);
}

/// The outputs follow the address inputs and G2 after their own delays.
///
/// Section 5.5, HCT types at VCC = 4.5 V and a load of 50 pF: tpd from address
/// to output and from G2 to output of the 'HCT138, at most 35 ns at 25 °C, 44
/// ns over −40 °C to 85 °C and 53 ns over −55 °C to 125 °C.
#[test]
fn outputs_follow_the_address_and_g2_after_tpd() {
    let enabled = [true, false, false, false, false, false];
    let mut a0_high = enabled;
    a0_high[5] = true;
    let mut disabled = enabled;
    disabled[0] = false;
    let cases = [(Timing::MAX_25C_4V5, 35), (Timing::MAX_85C_4V5, 44), (Timing::MAX_125C_4V5, 53)];
    for (timing, tpd) in cases {
        let chip = chip(timing);
        // Y0 rises and Y1 falls when A0 rises.
        assert_eq!(output_delay(&chip, enabled, a0_high, 0), ns(tpd));
        assert_eq!(output_delay(&chip, enabled, a0_high, 1), ns(tpd));
        // Y0 rises when G2 falls, and falls when G2 rises.
        assert_eq!(output_delay(&chip, enabled, disabled, 0), ns(tpd));
        assert_eq!(output_delay(&chip, disabled, enabled, 0), ns(tpd));
    }
}

/// The outputs follow G̅0 and G̅1 after the delay the datasheet gives for the
/// 'HCT238.
///
/// Section 5.5, HCT types at VCC = 4.5 V and a load of 15 pF: tpd from G̅0 and
/// G̅1 to output of the 'HCT238, at most 40 ns at 25 °C, 50 ns over −40 °C to 85
/// °C and 60 ns over −55 °C to 125 °C. The section gives no such delay for the
/// 'HCT138, only for its HC types.
#[test]
fn outputs_follow_g0_and_g1_after_the_hct238_delay() {
    let enabled = [true, false, false, false, false, false];
    let cases = [(Timing::MAX_25C_4V5, 40), (Timing::MAX_85C_4V5, 50), (Timing::MAX_125C_4V5, 60)];
    for (timing, tpd) in cases {
        let chip = chip(timing);
        for enable in [1, 2] {
            let mut disabled = enabled;
            disabled[enable] = true;
            assert_eq!(output_delay(&chip, enabled, disabled, 0), ns(tpd));
            assert_eq!(output_delay(&chip, disabled, enabled, 0), ns(tpd));
        }
    }
}

/// When an address and an enable input change at the same instant, the output
/// follows after the longer of their delays.
///
/// Section 5.5 gives delays for one input changing at a time. The longer is the
/// one the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longer_delay() {
    let disabled = [true, true, false, false, false, false];
    let y1 = [true, false, false, false, false, true];
    assert_eq!(output_delay(chip(Timing::MAX_85C_4V5), disabled, y1, 1), ns(50));
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 6, figure 6-1: the outputs are measured with the load circuit for
/// push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::MAX_25C_4V5), [H, L, L, L, L, L]);
    assert_eq!(contenders, std::array::from_fn(|y| format!("Y{y}")));
}

/// The CD74HCT138's N, D, NS and PW packages put A0 to A2 on pins 1 to 3, G̅0,
/// G̅1 and G2 on 4 to 6, Y7 on 7, and Y6 to Y0 on 9 to 15, with GND on 8 and VCC
/// on 16.
///
/// Section 4, the J, N, D, NS or PW package, top view, and the pin functions
/// table.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HCT138, pinout};

    let wiring = CD74HCT138.wiring(package_nets(CD74HCT138.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.address.map(pin_number), [1, 2, 3]);
    assert_eq!([pins.g0, pins.g1, pins.g2].map(pin_number), [4, 5, 6]);
    assert_eq!(pins.y.map(pin_number), [15, 14, 13, 12, 11, 10, 9, 7]);
    check_pinout(
        CD74HCT138.package(),
        pins.address.into_iter().chain([pins.g0, pins.g1, pins.g2]).chain(pins.y),
    );
}

/// Section 5.5, HCT types: each delay at most, and the typical one of the
/// address.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::{Sim, Time};

    use super::{CD74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(
        of(CD74_4V5, Param::Typical),
        Timing { address_to_y: Time::from_ns(14), ..Timing::MAX_85C_4V5 }
    );
    assert_eq!(of(CD74_4V5, Param::Maximum), Timing::MAX_85C_4V5);
}
