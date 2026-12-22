//! Tests cite Texas Instruments' CDx4HC139 datasheet, SCHS148D, for the
//! CD74HCT139, by page, as it has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};

use super::{Decoder, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74HCT139 with one decoder's inputs, in the order of the truth table, E̅, A1
/// and A0, and its outputs on the nets a bench gives, and the other decoder's
/// pins on nets of their own.
fn chip(timing: Timing, decoder: usize) -> impl Fn(&mut Builder, [NetId; 3], [NetId; 4]) {
    move |sim, [e, a1, a0], y| {
        let mut decoders = [1, 2].map(|number| Decoder {
            select: ["A0", "A1"].map(|pin| sim.add_net(format!("{number}{pin}"))),
            e: sim.add_net(format!("{number}E")),
            y: [0, 1, 2, 3].map(|index| sim.add_net(format!("{number}Y{index}"))),
        });
        decoders[decoder] = Decoder { select: [a0, a1], e, y };
        add(sim, decoders, timing);
    }
}

/// Each decoder's outputs follow the truth table, row by row, while the other
/// decoder's inputs are left open.
///
/// Page 2, truth table, with its columns Y3 to Y0 in the model's order Y0 to
/// Y3. Page 1: the two decoders are independent.
#[test]
fn each_decoder_follows_the_truth_table() {
    #[rustfmt::skip]
    let rows = [
        // E̅ A1 A0  Y0 Y1 Y2 Y3
        "L L L  L H H H",
        "L L H  H L H H",
        "L H L  H H L H",
        "L H H  H H H L",
        "H X X  H H H H",
    ];
    for decoder in 0..2 {
        check_function_table(chip(Timing::TYPICAL_5V, decoder), &rows);
    }
}

/// An unknown select input leaves every output unknown only while the decoder
/// is enabled, and an unknown E̅ leaves them unknown whatever the select inputs
/// do.
///
/// Page 2, truth table: while E̅ is high, A1 and A0 are X, and every output is
/// high.
#[test]
fn an_unknown_select_input_matters_only_while_enabled() {
    let chip = chip(Timing::TYPICAL_5V, 0);
    assert_eq!(settled(&chip, [L, U, L]), [Level::Unknown; 4]);
    assert_eq!(settled(&chip, [H, U, L]), [Level::High; 4]);
    assert_eq!(settled(&chip, [U, L, L]), [Level::Unknown; 4]);
}

/// The outputs follow the select inputs and E̅ after tPLH and tPHL.
///
/// Page 5, HCT types: tPLH and tPHL from A0 or A1 and from E̅ to the outputs, 14
/// ns typical at VCC = 5 V and a load of 15 pF. At VCC = 4.5 V and a load of 50
/// pF, at most 34 ns at 25 °C, 43 ns over −40 °C to 85 °C and 51 ns over −55 °C
/// to 125 °C.
#[test]
fn outputs_follow_their_inputs_after_tpd() {
    let y0 = [false, false, false];
    let y1 = [false, false, true];
    let disabled = [true, false, false];
    let cases = [
        (Timing::TYPICAL_5V, 14),
        (Timing::MAX_25C_4V5, 34),
        (Timing::MAX_85C_4V5, 43),
        (Timing::MAX_125C_4V5, 51),
    ];
    for (timing, tpd) in cases {
        for decoder in 0..2 {
            let chip = chip(timing, decoder);
            // A0 rises: Y0 rises and Y1 falls.
            assert_eq!(output_delay(&chip, y0, y1, 0), ns(tpd));
            assert_eq!(output_delay(&chip, y0, y1, 1), ns(tpd));
            // E̅ rises and falls: Y0 rises and falls.
            assert_eq!(output_delay(&chip, y0, disabled, 0), ns(tpd));
            assert_eq!(output_delay(&chip, disabled, y0, 0), ns(tpd));
        }
    }
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 4, DC electrical specifications, HCT types: each output has a VOH while
/// sourcing current and a VOL while sinking it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    for (decoder, number) in [(0, 1), (1, 2)] {
        let contenders = contenders(chip(Timing::TYPICAL_5V, decoder), [L, L, L]);
        assert_eq!(contenders, std::array::from_fn(|y| format!("{number}Y{y}")));
    }
}

/// The CD74HCT139's PDIP and SOIC packages put 1E̅, 1A0 and 1A1 on pins 1 to 3,
/// 1Y0 to 1Y3 on 4 to 7, 2Y3 to 2Y0 on 9 to 12, and 2A1, 2A0 and 2E̅ on 13 to
/// 15, with GND on 8 and VCC on 16.
///
/// Page 1, pinout, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HCT139, pinout};

    let wiring = CD74HCT139.wiring(package_nets(CD74HCT139.package().pins));
    let decoders = pinout(&|pin| wiring.pins[pin]);
    let numbers =
        decoders.map(|d| (d.select.map(pin_number), pin_number(d.e), d.y.map(pin_number)));
    assert_eq!(numbers, [([2, 3], 1, [4, 5, 6, 7]), ([14, 13], 15, [12, 11, 10, 9])]);
    check_pinout(
        CD74HCT139.package(),
        decoders.iter().flat_map(|d| d.select.into_iter().chain([d.e]).chain(d.y)),
    );
}

/// Page 5, HCT types: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::Sim;

    use super::{CD74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(CD74_4V5, Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(CD74_4V5, Param::Maximum), Timing::MAX_85C_4V5);
}
