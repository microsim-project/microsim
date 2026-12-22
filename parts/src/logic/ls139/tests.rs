//! Tests cite Texas Instruments' SN74LS139A datasheet, SDLS013A, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop};

use super::{Decoder, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74LS139 with one decoder's inputs, in the order of the function table, G,
/// B and A, and its outputs on the nets a bench gives, and the other decoder's
/// pins on nets of their own.
fn chip(timing: Timing, decoder: usize) -> impl Fn(&mut Builder, [NetId; 3], [NetId; 4]) {
    move |sim, [g, b, a], y| {
        let mut decoders = [1, 2].map(|number| Decoder {
            select: ["A", "B"].map(|pin| sim.add_net(format!("{number}{pin}"))),
            g: sim.add_net(format!("{number}G")),
            y: [0, 1, 2, 3].map(|index| sim.add_net(format!("{number}Y{index}"))),
        });
        decoders[decoder] = Decoder { select: [a, b], g, y };
        add(sim, decoders, timing);
    }
}

/// Each decoder's outputs follow the function table, row by row, while the
/// other decoder's inputs are left open.
///
/// Page 1, function table. Page 2, logic diagram: the two decoders share no
/// logic.
#[test]
fn each_decoder_follows_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G B A  Y0 Y1 Y2 Y3
        "H X X  H H H H",
        "L L L  L H H H",
        "L L H  H L H H",
        "L H L  H H L H",
        "L H H  H H H L",
    ];
    for decoder in 0..2 {
        check_function_table(chip(Timing::TYPICAL_5V, decoder), &rows);
    }
}

/// An unknown select input leaves every output unknown only while the decoder
/// is enabled, and an unknown G leaves them unknown whatever the select inputs
/// do.
///
/// Page 1, function table: while G is high, B and A are X, and every output is
/// high.
#[test]
fn an_unknown_select_input_matters_only_while_enabled() {
    let chip = chip(Timing::TYPICAL_5V, 0);
    assert_eq!(settled(&chip, [L, U, L]), [Level::Unknown; 4]);
    assert_eq!(settled(&chip, [H, U, L]), [Level::High; 4]);
    assert_eq!(settled(&chip, [U, L, L]), [Level::Unknown; 4]);
}

/// A select input reaches an output that decodes it as 0 through two levels of
/// logic, and one that decodes it as 1 through three.
///
/// Page 3, switching characteristics of the SN74LS139A at VCC = 5 V and 25 °C,
/// from binary select to any output: through 2 levels, tPLH 13 ns typical and
/// 20 ns at most, tPHL 22 ns and 33 ns. Through 3, tPLH 18 ns and 29 ns, tPHL
/// 25 ns and 38 ns. Page 2, logic diagram: Y0 takes A inverted once, Y1 twice.
#[test]
fn outputs_follow_a_select_input_through_two_or_three_levels() {
    let y0 = [false, false, false];
    let y1 = [false, false, true];
    for (timing, [two_rise, two_fall, three_rise, three_fall]) in
        [(Timing::TYPICAL_5V, [13, 22, 18, 25]), (Timing::MAX_5V, [20, 33, 29, 38])]
    {
        for decoder in 0..2 {
            let chip = chip(timing, decoder);
            // A rises: Y0 rises through two levels, Y1 falls through three.
            assert_eq!(output_delay(&chip, y0, y1, 0), ns(two_rise));
            assert_eq!(output_delay(&chip, y0, y1, 1), ns(three_fall));
            // A falls: Y0 falls through two levels, Y1 rises through three.
            assert_eq!(output_delay(&chip, y1, y0, 0), ns(two_fall));
            assert_eq!(output_delay(&chip, y1, y0, 1), ns(three_rise));
        }
    }
}

/// G reaches the outputs through two levels of logic.
///
/// Page 3, switching characteristics of the SN74LS139A at VCC = 5 V and 25 °C,
/// from enable to any output, through 2 levels: tPLH 16 ns typical and 24 ns at
/// most, tPHL 21 ns and 32 ns.
#[test]
fn outputs_follow_g_through_two_levels() {
    let enabled = [false, false, false];
    let disabled = [true, false, false];
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [16, 21]), (Timing::MAX_5V, [24, 32])] {
        for decoder in 0..2 {
            let chip = chip(timing, decoder);
            assert_eq!(output_delay(&chip, enabled, disabled, 0), ns(rise));
            assert_eq!(output_delay(&chip, disabled, enabled, 0), ns(fall));
        }
    }
}

/// When G and a select input change at the same instant, an output follows
/// after the longer of their delays.
///
/// Page 3 gives delays for one input changing at a time. The longer is the one
/// the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longer_delay() {
    // G falls and A rises: Y1 falls, 21 ns from G and 25 ns from A through
    // three levels.
    let disabled = [true, false, false];
    let y1 = [false, false, true];
    assert_eq!(output_delay(chip(Timing::TYPICAL_5V, 0), disabled, y1, 1), ns(25));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 2, schematics of inputs and outputs: each output is a totem pole, which
/// drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    for (decoder, number) in [(0, 1), (1, 2)] {
        let contenders = contenders(chip(Timing::TYPICAL_5V, decoder), [L, L, L]);
        assert_eq!(contenders, std::array::from_fn(|y| format!("{number}Y{y}")));
    }
}

/// The outputs at power-on take the select inputs' delays.
///
/// No document says how long the outputs take after power-on. The model treats
/// power-on as a change of every select input.
#[test]
fn the_outputs_settle_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let nets: [NetId; 14] = std::array::from_fn(|index| sim.add_net(format!("N{index}")));
    let [a1, b1, g1, a2, b2, g2, y1 @ .., y2_0, y2_1, y2_2, y2_3] = nets;
    let decoders = [
        Decoder { select: [a1, b1], g: g1, y: y1 },
        Decoder { select: [a2, b2], g: g2, y: [y2_0, y2_1, y2_2, y2_3] },
    ];
    let u1 = sim.add_component("U1", Some("74LS139"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), decoders, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    for (net, level) in [(a1, H), (b1, L), (g1, L), (a2, L), (b2, L), (g2, L)] {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, level);
    }
    assert_eq!(sim.run_until(ns(100)), Ok(Stop::Deadline));
    // Y1 falls through three levels from A and two from B: the longer, 25 ns.
    assert_eq!(sim.nets().history(y1[1]).last(), Some(&(ns(25), Level::Low)));
    // Y0 falls through two levels from both: 22 ns.
    assert_eq!(sim.nets().history(y2_0).last(), Some(&(ns(22), Level::Low)));
}

/// The SN74LS139A's D and N packages put 1G, 1A and 1B on pins 1 to 3, 1Y0 to
/// 1Y3 on 4 to 7, 2Y3 to 2Y0 on 9 to 12, and 2B, 2A and 2G on 13 to 15, with
/// GND on 8 and VCC on 16.
///
/// SDLS013A page 1, the SN74LS139A's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS139A, pinout};

    let wiring = SN74LS139A.wiring(package_nets(SN74LS139A.package().pins));
    let decoders = pinout(&|pin| wiring.pins[pin]);
    let numbers =
        decoders.map(|d| (d.select.map(pin_number), pin_number(d.g), d.y.map(pin_number)));
    assert_eq!(numbers, [([2, 3], 1, [4, 5, 6, 7]), ([14, 13], 15, [12, 11, 10, 9])]);
    check_pinout(
        SN74LS139A.package(),
        decoders.iter().flat_map(|d| d.select.into_iter().chain([d.g]).chain(d.y)),
    );
}

/// SDLS013A page 3: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::Sim;

    use super::{TABLE, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(TABLE, Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(TABLE, Param::Maximum), Timing::MAX_5V);
}
