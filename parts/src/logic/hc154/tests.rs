//! Tests cite Texas Instruments' CD74HC154 datasheet, SCHS152 rev D.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};

use super::{Pins, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

/// A 74HC154 with its inputs in the order of the truth table: E1, E2, A3,
/// A2, A1 and A0.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 6], [NetId; 16]) {
    move |sim, [e1, e2, a3, a2, a1, a0], y| {
        add(sim, Pins { address: [a0, a1, a2, a3], e1, e2, y }, timing);
    }
}

/// The outputs follow the truth table, row by row.
///
/// The truth table on page 2, as the datasheet gives it.
#[test]
fn the_outputs_follow_the_truth_table() {
    #[rustfmt::skip]
    let rows = [
        // E1 E2  A3 A2 A1 A0  Y0 to Y15
        "L L  L L L L  L H H H H H H H H H H H H H H H",
        "L L  L L L H  H L H H H H H H H H H H H H H H",
        "L L  L L H L  H H L H H H H H H H H H H H H H",
        "L L  L L H H  H H H L H H H H H H H H H H H H",
        "L L  L H L L  H H H H L H H H H H H H H H H H",
        "L L  L H L H  H H H H H L H H H H H H H H H H",
        "L L  L H H L  H H H H H H L H H H H H H H H H",
        "L L  L H H H  H H H H H H H L H H H H H H H H",
        "L L  H L L L  H H H H H H H H L H H H H H H H",
        "L L  H L L H  H H H H H H H H H L H H H H H H",
        "L L  H L H L  H H H H H H H H H H L H H H H H",
        "L L  H L H H  H H H H H H H H H H H L H H H H",
        "L L  H H L L  H H H H H H H H H H H H L H H H",
        "L L  H H L H  H H H H H H H H H H H H H L H H",
        "L L  H H H L  H H H H H H H H H H H H H H L H",
        "L L  H H H H  H H H H H H H H H H H H H H H L",
        "L H  X X X X  H H H H H H H H H H H H H H H H",
        "H L  X X X X  H H H H H H H H H H H H H H H H",
        "H H  X X X X  H H H H H H H H H H H H H H H H",
    ];
    check_function_table(chip(Timing::MAX_25C_4V5), &rows);
}

/// An unknown address input leaves every output unknown only while both enables
/// are low.
///
/// While both enables are low, an address input that is not a plain 0 or 1
/// leaves every output unknown. While an enable is high, the truth table marks
/// the address X, and every output is high.
#[test]
fn an_unknown_address_matters_only_while_enabled() {
    let chip = chip(Timing::MAX_25C_4V5);
    assert_eq!(settled(&chip, [L, L, L, U, L, L]), [Level::Unknown; 16]);
    assert_eq!(settled(&chip, [L, H, L, U, L, L]), [Level::High; 16]);
    assert_eq!(settled(&chip, [U, L, L, L, L, L]), [Level::Unknown; 16]);
    assert_eq!(settled(&chip, [U, H, L, L, L, L]), [Level::High; 16]);
}

/// The outputs follow the address and enable inputs after tpd, at most 35 ns at
/// 4.5 V and 25 °C.
///
/// Switching Specifications: tPLH and tPHL from the address, E1 or E2 to an
/// output at VCC = 4.5 V and 50 pF, at most 35 ns at 25 °C and 44 ns over −40
/// °C to 85 °C.
#[test]
fn outputs_follow_their_inputs_after_tpd() {
    let enabled = [false; 6];
    let mut a0_high = enabled;
    a0_high[5] = true;
    for (timing, tpd) in [(Timing::MAX_25C_4V5, 35), (Timing::MAX_85C_4V5, 44)] {
        let chip = chip(timing);
        let tpd = Time::from_ns(tpd);
        // Y0 rises and Y1 falls when A0 rises.
        assert_eq!(output_delay(&chip, enabled, a0_high, 0), tpd);
        assert_eq!(output_delay(&chip, enabled, a0_high, 1), tpd);
        // Y0 rises when E1 or E2 rises, and falls when it falls again.
        for enable in [0, 1] {
            let mut disabled = enabled;
            disabled[enable] = true;
            assert_eq!(output_delay(&chip, enabled, disabled, 0), tpd);
            assert_eq!(output_delay(&chip, disabled, enabled, 0), tpd);
        }
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// The datasheet does not name the output stage. The model drives the outputs
/// both high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::MAX_25C_4V5), [L; 6]);
    assert_eq!(contenders, std::array::from_fn(|y| format!("Y{y}")));
}

/// The CD74HC154's PDIP and SOIC packages put Y0 to Y10 on pins 1 to 11, Y11 to
/// Y15 on 13 to 17, E1 and E2 on 18 and 19, and A3 to A0 on 20 to 23, with GND
/// on 12 and VCC on 24.
///
/// Page 1, the pinout of the CD74HC154's PDIP and SOIC packages, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HC154, pinout};

    let wiring = CD74HC154.wiring(package_nets(CD74HC154.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.address.map(pin_number), [23, 22, 21, 20]);
    assert_eq!([pins.e1, pins.e2].map(pin_number), [18, 19]);
    assert_eq!(pins.y.map(pin_number), [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17]);
    check_pinout(
        CD74HC154.package(),
        pins.address.into_iter().chain([pins.e1, pins.e2]).chain(pins.y),
    );
}

/// Pages 4 and 5, HC types: each delay at 2 V, where there is no typical one,
/// and near 5 V.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::{Sim, Time};

    use super::{CD74_2V, CD74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(CD74_4V5, Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(CD74_4V5, Param::Maximum), Timing::MAX_85C_4V5);

    let maximum = Timing { address_to_y: Time::from_ns(220), enable_to_y: Time::from_ns(220) };
    assert_eq!(of(CD74_2V, Param::Maximum), maximum);
    assert_eq!(of(CD74_2V, Param::Typical), maximum);
}
