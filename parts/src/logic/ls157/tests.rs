//! Tests cite Texas Instruments' SN74LS157 datasheet, SDLS058, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop};

use super::{Pins, Selector, Timing, add};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74LS157 with G, A/B and one selector's A and B, in the order of the
/// function table, and its Y on the nets a bench gives, and the other selectors
/// on nets of their own.
fn chip(timing: Timing, selector: usize) -> impl Fn(&mut Builder, [NetId; 4], [NetId; 1]) {
    move |sim, [g, select, a, b], [y]| {
        let mut selectors = [1, 2, 3, 4].map(|number| Selector {
            a: sim.add_net(format!("{number}A")),
            b: sim.add_net(format!("{number}B")),
            y: sim.add_net(format!("{number}Y")),
        });
        selectors[selector] = Selector { a, b, y };
        add(sim, Pins { select, g, selectors }, timing);
    }
}

/// Each selector's Y follows the function table, row by row.
///
/// Page 1, function table, the column of the 'LS157. Page 3, logic diagram: G
/// and A/B are common to the four selectors.
#[test]
fn each_selector_follows_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // G A/B A B  Y
        "H X X X  L",
        "L L L X  L",
        "L L H X  H",
        "L H X L  L",
        "L H X H  H",
    ];
    for selector in 0..4 {
        check_function_table(chip(Timing::TYPICAL_5V, selector), &rows);
    }
}

/// An unknown input leaves Y unknown only where the function table does not
/// mark it X.
///
/// Page 1, function table: while G is high, A/B, A and B are X. While G is low,
/// the data input A/B does not select is X. The table gives no level for an A/B
/// that is neither high nor low, even where A and B agree.
#[test]
fn an_unknown_input_matters_only_where_y_depends_on_it() {
    let chip = chip(Timing::TYPICAL_5V, 0);
    assert_eq!(settled(&chip, [U, L, H, H]), [Level::Unknown]);
    assert_eq!(settled(&chip, [H, U, U, U]), [Level::Low]);
    assert_eq!(settled(&chip, [L, U, H, H]), [Level::Unknown]);
    assert_eq!(settled(&chip, [L, L, H, U]), [Level::High]);
    assert_eq!(settled(&chip, [L, H, U, L]), [Level::Low]);
    assert_eq!(settled(&chip, [L, L, U, H]), [Level::Unknown]);
}

/// Y follows its data input, G and A/B after the delays the datasheet gives
/// from each.
///
/// Page 5, switching characteristics of the 'LS157 at VCC = 5 V and 25 °C: from
/// data, tPLH and tPHL 9 ns typical and 14 ns at most. From G, tPLH 13 ns and
/// 20 ns, tPHL 14 ns and 21 ns. From A/B, tPLH 15 ns and 23 ns, tPHL 18 ns and
/// 27 ns.
#[test]
fn y_follows_each_input_after_its_delays() {
    for (timing, [data_rise, data_fall, g_rise, g_fall, select_rise, select_fall]) in
        [(Timing::TYPICAL_5V, [9, 9, 13, 14, 15, 18]), (Timing::MAX_5V, [14, 14, 20, 21, 23, 27])]
    {
        for selector in 0..4 {
            let chip = chip(timing, selector);
            // G low, A/B low: A rises and falls.
            let a_low = [false, false, false, false];
            let a_high = [false, false, true, false];
            assert_eq!(output_delay(&chip, a_low, a_high, 0), ns(data_rise));
            assert_eq!(output_delay(&chip, a_high, a_low, 0), ns(data_fall));
            // G low, A/B high: B rises and falls.
            let b_low = [false, true, false, false];
            let b_high = [false, true, false, true];
            assert_eq!(output_delay(&chip, b_low, b_high, 0), ns(data_rise));
            assert_eq!(output_delay(&chip, b_high, b_low, 0), ns(data_fall));
            // A high: G falls and rises.
            let strobed = [true, false, true, false];
            assert_eq!(output_delay(&chip, strobed, a_high, 0), ns(g_rise));
            assert_eq!(output_delay(&chip, a_high, strobed, 0), ns(g_fall));
            // A low and B high: A/B rises and falls.
            let shows_a = [false, false, false, true];
            let shows_b = [false, true, false, true];
            assert_eq!(output_delay(&chip, shows_a, shows_b, 0), ns(select_rise));
            assert_eq!(output_delay(&chip, shows_b, shows_a, 0), ns(select_fall));
        }
    }
}

/// When G and A/B change at the same instant, Y follows after the longer of
/// their delays.
///
/// Page 5 gives delays for one input changing at a time. The longer is the one
/// the output is sure to have settled by.
#[test]
fn y_follows_simultaneous_changes_after_the_longer_delay() {
    // A low and B high. G falls and A/B rises: Y rises, 13 ns from G and 15 ns
    // from A/B.
    let strobed = [true, false, false, true];
    let shows_b = [false, true, false, true];
    assert_eq!(output_delay(chip(Timing::TYPICAL_5V, 0), strobed, shows_b, 0), ns(15));
}

/// A change of the data input A/B does not select leaves a change of Y on its
/// way alone.
///
/// Page 1, function table: Y does not depend on the data input A/B does not
/// select. Page 5: from A/B, tPLH 15 ns typical.
#[test]
fn the_unselected_data_input_does_not_hasten_y() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let [g, select, a, b, y] = ["G", "A/B", "A", "B", "Y"].map(|name| sim.add_net(name));
    let selectors = std::array::from_fn(|index| match index {
        0 => Selector { a, b, y },
        _ => Selector {
            a: sim.add_net(format!("A{index}")),
            b: sim.add_net(format!("B{index}")),
            y: sim.add_net(format!("Y{index}")),
        },
    });
    let u1 = sim.add_component("U1", Some("74LS157"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), Pins { select, g, selectors }, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let [g, select, a, b] =
        [g, select, a, b].map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER));
    for (driver, level) in [(g, L), (select, L), (a, L), (b, H)] {
        sim.drive(driver, level);
    }
    assert_eq!(sim.run_until(ns(1000)), Ok(Stop::Deadline));
    sim.drive(select, H);
    assert_eq!(sim.run_until(ns(1005)), Ok(Stop::Deadline));
    // A, no longer selected, falls 5 ns into the change of A/B.
    sim.drive(a, H);
    assert_eq!(sim.run_until(ns(1100)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().history(y).last(), Some(&(ns(1015), Level::High)));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 3, schematics of inputs and outputs: each output of the 'LS157 is a
/// totem pole, which drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    for selector in 0..4 {
        let contenders = contenders(chip(Timing::TYPICAL_5V, selector), [L, L, L, L]);
        assert_eq!(contenders, [format!("{}Y", selector + 1)]);
    }
}

/// Y at power-on takes the longest delay of the inputs it depends on.
///
/// No document says how long the outputs take after power-on. The model treats
/// power-on as a change of every input.
#[test]
fn the_outputs_settle_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let nets: [NetId; 14] = std::array::from_fn(|index| sim.add_net(format!("N{index}")));
    let [g, select, a1, b1, y1, a2, b2, y2, rest @ ..] = nets;
    let [a3, b3, y3, a4, b4, y4] = rest;
    let selectors = [
        Selector { a: a1, b: b1, y: y1 },
        Selector { a: a2, b: b2, y: y2 },
        Selector { a: a3, b: b3, y: y3 },
        Selector { a: a4, b: b4, y: y4 },
    ];
    let u1 = sim.add_component("U1", Some("74LS157"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), Pins { select, g, selectors }, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    for (net, level) in [(g, L), (select, L), (a1, H), (a2, L), (a3, H), (a4, L)] {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, level);
    }
    for net in [b1, b2, b3, b4] {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, L);
    }
    assert_eq!(sim.run_until(ns(100)), Ok(Stop::Deadline));
    // Y rises after the longest tPLH, 15 ns from A/B, and falls after the
    // longest tPHL, 18 ns.
    assert_eq!(sim.nets().history(y1).last(), Some(&(ns(15), Level::High)));
    assert_eq!(sim.nets().history(y2).last(), Some(&(ns(18), Level::Low)));
}

/// The SN74LS157's D and N packages put A/B on pin 1, 1A, 1B and 1Y on 2 to 4,
/// 2A, 2B and 2Y on 5 to 7, 3Y, 3B and 3A on 9 to 11, 4Y, 4B and 4A on 12 to
/// 14, and G on 15, with GND on 8 and VCC on 16.
///
/// SDLS058 page 1, the SN74LS157's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS157, pinout};

    let wiring = SN74LS157.wiring(package_nets(SN74LS157.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.select, pins.g].map(pin_number), [1, 15]);
    let selectors = pins.selectors.map(|s| [s.a, s.b, s.y].map(pin_number));
    assert_eq!(selectors, [[2, 3, 4], [5, 6, 7], [11, 10, 9], [14, 13, 12]]);
    check_pinout(
        SN74LS157.package(),
        [pins.select, pins.g]
            .into_iter()
            .chain(pins.selectors.iter().flat_map(|s| [s.a, s.b, s.y])),
    );
}

/// SDLS058 page 5: each delay, typical and at most.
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
