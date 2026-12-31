//! Tests cite Texas Instruments' SN74HCS138 datasheet, SCLS832 rev B.

use microsim_core::param::{Param, Parameters, Table};
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Sim, Time};

use super::{AT_2V, AT_4V5, Pins, SN74HCS138, Timing, add, pinout};
use crate::testing::{
    contenders, function_table_check, output_delay, package_nets, pin_number, pinout_check, settled,
};

/// A 74HCS138 with its inputs in the order of table 8-1: G2, G1, G0, A2, A1 and
/// A0.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 6], [NetId; 8]) {
    move |sim, [g2, g1, g0, a2, a1, a0], y| {
        add(sim, Pins { address: [a0, a1, a2], g0, g1, g2, y }, timing);
    }
}

/// Table 8-1, as the datasheet gives it.
#[test]
fn the_outputs_follow_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G2 G1 G0 A2 A1 A0  Y0 Y1 Y2 Y3 Y4 Y5 Y6 Y7
        "X H X  X X X  H H H H H H H H",
        "X X H  X X X  H H H H H H H H",
        "L X X  X X X  H H H H H H H H",
        "H L L  L L L  L H H H H H H H",
        "H L L  L L H  H L H H H H H H",
        "H L L  L H L  H H L H H H H H",
        "H L L  L H H  H H H L H H H H",
        "H L L  H L L  H H H H L H H H",
        "H L L  H L H  H H H H H L H H",
        "H L L  H H L  H H H H H H L H",
        "H L L  H H H  H H H H H H H L",
    ];
    function_table_check(chip(Timing::TYPICAL_4V5), &rows);
}

/// Table 8-1 marks the address inputs X while a strobe is inactive, and every
/// output is high then.
#[test]
fn an_unknown_address_input_matters_only_while_enabled() {
    let chip = chip(Timing::TYPICAL_4V5);
    assert_eq!(settled(&chip, [H, L, L, L, U, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [L, L, L, L, U, L]), [Level::High; 8]);
    assert_eq!(settled(&chip, [U, L, L, L, L, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [U, H, L, L, L, L]), [Level::High; 8]);
}

/// Section 6.6: tpd at 4.5 V is 8 ns typically and at most 19 ns, from an
/// address input as from a strobe.
#[test]
fn outputs_follow_their_inputs_after_tpd() {
    let enabled = [true, false, false, false, false, false];
    let a0_high = [true, false, false, false, false, true];
    let disabled = [false; 6];
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 8), (Timing::MAX_4V5, 19)] {
        let chip = chip(timing);
        // Y0 rises and Y1 falls when A0 rises, and Y0 rises when G2 falls.
        assert_eq!(output_delay(&chip, enabled, a0_high, 0), Time::from_ns(tpd));
        assert_eq!(output_delay(&chip, enabled, a0_high, 1), Time::from_ns(tpd));
        assert_eq!(output_delay(&chip, enabled, disabled, 0), Time::from_ns(tpd));
        assert_eq!(output_delay(&chip, disabled, enabled, 0), Time::from_ns(tpd));
    }
}

/// Section 8.3.1: the outputs are balanced CMOS push-pull ones.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::TYPICAL_4V5), [H, L, L, L, L, L]);
    assert_eq!(contenders, std::array::from_fn(|y| format!("Y{y}")));
}

/// Table 5-1.
#[test]
fn the_pinout_follows_the_datasheet() {
    let wiring = SN74HCS138.wiring(package_nets(&SN74HCS138));
    let pins = pinout(&|pin| wiring.pads[pin]);
    assert_eq!(pins.address.map(pin_number), [1, 2, 3]);
    let strobes = [pins.g0, pins.g1, pins.g2];
    assert_eq!(strobes.map(pin_number), [4, 5, 6]);
    assert_eq!(pins.y.map(pin_number), [15, 14, 13, 12, 11, 10, 9, 7]);
    pinout_check(&SN74HCS138, pins.address.into_iter().chain(strobes).chain(pins.y));
}

/// Section 6.6: each delay at 2 V and at 4.5 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| {
        let timing = Timing::of(&Parameters::new(table).params(param), &sim);
        [timing.address_to_y, timing.strobe_to_y]
    };
    assert_eq!(of(AT_4V5, Param::Typical), [8, 8].map(Time::from_ns));
    assert_eq!(of(AT_4V5, Param::Maximum), [19, 19].map(Time::from_ns));
    assert_eq!(of(AT_2V, Param::Typical), [21, 22].map(Time::from_ns));
    assert_eq!(of(AT_2V, Param::Maximum), [53, 54].map(Time::from_ns));
}
