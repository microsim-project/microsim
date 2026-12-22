//! Tests cite Texas Instruments' SN74LS138 datasheet, SDLS014, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop};

use super::{Pins, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74LS138 with its inputs in the order of the function table: G1, G2A, G2B,
/// C, B and A.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 6], [NetId; 8]) {
    move |sim, [g1, g2a, g2b, c, b, a], y| {
        add(sim, Pins { select: [a, b, c], g1, g2a, g2b, y }, timing);
    }
}

/// The outputs follow the function table, row by row.
///
/// Page 2, function table, where G2 is high while G2A or G2B is.
#[test]
fn the_outputs_follow_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G1 G2A G2B C B A  Y0 Y1 Y2 Y3 Y4 Y5 Y6 Y7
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
    check_function_table(chip(Timing::TYPICAL_5V), &rows);
}

/// An unknown select input leaves every output unknown only while the chip is
/// enabled.
///
/// Page 2, function table: while an enable is inactive, the select inputs are
/// X, and every output is high.
#[test]
fn an_unknown_select_input_matters_only_while_enabled() {
    let chip = chip(Timing::TYPICAL_5V);
    assert_eq!(settled(&chip, [H, L, L, L, U, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [L, L, L, L, U, L]), [Level::High; 8]);
    assert_eq!(settled(&chip, [U, L, L, L, L, L]), [Level::Unknown; 8]);
    assert_eq!(settled(&chip, [U, H, L, L, L, L]), [Level::High; 8]);
}

/// A select input reaches an output that decodes it as 0 through two levels of
/// logic, and one that decodes it as 1 through three.
///
/// Page 4, switching characteristics of the SN74LS138 at VCC = 5 V and 25 °C,
/// from binary select to any output: through 2 levels, tPLH 11 ns typical and
/// 20 ns at most, tPHL 18 ns and 41 ns. Through 3, tPLH 21 ns and 27 ns, tPHL
/// 20 ns and 39 ns. Page 2, logic diagram: Y0 takes A inverted once, Y1 twice.
#[test]
fn outputs_follow_a_select_input_through_two_or_three_levels() {
    let y0 = [true, false, false, false, false, false];
    let y1 = [true, false, false, false, false, true];
    for (timing, [two_rise, two_fall, three_rise, three_fall]) in
        [(Timing::TYPICAL_5V, [11, 18, 21, 20]), (Timing::MAX_5V, [20, 41, 27, 39])]
    {
        let chip = chip(timing);
        // A rises: Y0 rises through two levels, Y1 falls through three.
        assert_eq!(output_delay(&chip, y0, y1, 0), ns(two_rise));
        assert_eq!(output_delay(&chip, y0, y1, 1), ns(three_fall));
        // A falls: Y0 falls through two levels, Y1 rises through three.
        assert_eq!(output_delay(&chip, y1, y0, 0), ns(two_fall));
        assert_eq!(output_delay(&chip, y1, y0, 1), ns(three_rise));
    }
}

/// G2A and G2B reach the outputs through two levels of logic, and G1 through
/// three.
///
/// Page 4, switching characteristics of the SN74LS138 at VCC = 5 V and 25 °C,
/// from enable to any output: through 2 levels, tPLH 12 ns typical and 18 ns at
/// most, tPHL 20 ns and 32 ns. Through 3, tPLH 14 ns and 26 ns, tPHL 13 ns and
/// 38 ns. Page 2, logic diagram: G1 has an inverter that G2A and G2B do not.
#[test]
fn outputs_follow_an_enable_through_two_or_three_levels() {
    let enabled = [true, false, false, false, false, false];
    let g1_low = [false, false, false, false, false, false];
    let g2a_high = [true, true, false, false, false, false];
    let g2b_high = [true, false, true, false, false, false];
    for (timing, [two_rise, two_fall, three_rise, three_fall]) in
        [(Timing::TYPICAL_5V, [12, 20, 14, 13]), (Timing::MAX_5V, [18, 32, 26, 38])]
    {
        let chip = chip(timing);
        assert_eq!(output_delay(&chip, enabled, g2a_high, 0), ns(two_rise));
        assert_eq!(output_delay(&chip, g2a_high, enabled, 0), ns(two_fall));
        assert_eq!(output_delay(&chip, enabled, g2b_high, 0), ns(two_rise));
        assert_eq!(output_delay(&chip, g2b_high, enabled, 0), ns(two_fall));
        assert_eq!(output_delay(&chip, enabled, g1_low, 0), ns(three_rise));
        assert_eq!(output_delay(&chip, g1_low, enabled, 0), ns(three_fall));
    }
}

/// When a select and an enable input change at the same instant, an output
/// follows after the longer of their delays.
///
/// Page 4 gives delays for one input changing at a time. The longer is the one
/// the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longer_delay() {
    // G1 rises and A rises: Y1 falls, through three levels from both, 13 ns
    // from G1 and 20 ns from A.
    let disabled = [false, false, false, false, false, false];
    let y1 = [true, false, false, false, false, true];
    assert_eq!(output_delay(chip(Timing::TYPICAL_5V), disabled, y1, 1), ns(20));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 3, schematics: each output is a totem pole, which drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::TYPICAL_5V), [H, L, L, L, L, L]);
    assert_eq!(contenders, std::array::from_fn(|y| format!("Y{y}")));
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
    let [a, b, c, g1, g2a, g2b, y @ ..] = nets;
    let u1 = sim.add_component("U1", Some("74LS138"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), Pins { select: [a, b, c], g1, g2a, g2b, y }, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    for (net, level) in [(a, H), (b, L), (c, L), (g1, H), (g2a, L), (g2b, L)] {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, level);
    }
    assert_eq!(sim.run_until(ns(100)), Ok(Stop::Deadline));
    // Y1 falls through three levels from A, and two from B and C: the longest,
    // 20 ns.
    assert_eq!(sim.nets().history(y[1]).last(), Some(&(ns(20), Level::Low)));
}

/// The SN74LS138's D and N packages put A, B and C on pins 1 to 3, G2A, G2B and
/// G1 on 4 to 6, Y7 on 7 and Y6 to Y0 on 9 to 15, with GND on 8 and VCC on 16.
///
/// SDLS014 page 1, the SN74LS138's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS138, pinout};

    let wiring = SN74LS138.wiring(package_nets(SN74LS138.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.select.map(pin_number), [1, 2, 3]);
    assert_eq!([pins.g1, pins.g2a, pins.g2b].map(pin_number), [6, 4, 5]);
    assert_eq!(pins.y.map(pin_number), [15, 14, 13, 12, 11, 10, 9, 7]);
    check_pinout(
        SN74LS138.package(),
        pins.select.into_iter().chain([pins.g1, pins.g2a, pins.g2b]).chain(pins.y),
    );
}

/// SDLS014 page 4: each delay, typical and at most.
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
