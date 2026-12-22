//! Tests cite Texas Instruments' SNx4HC153 datasheet, SCLS112 rev E.

use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

use super::{Pins, Section, Timing, add};

/// A 74HC153 with `timing` whose section `index` has its inputs on B, A, C0 to
/// C3 and G, in the order of the function table's columns, and its Y on the
/// output. The other section's pins are on nets of their own.
fn one_section(timing: Timing, index: usize) -> impl Fn(&mut Builder, [NetId; 7], [NetId; 1]) {
    move |sim, [b, a, c0, c1, c2, c3, g], [y]| {
        let mut sections: [Section; 2] = std::array::from_fn(|n| {
            let mut net = |name: &str| sim.add_net(format!("{}{name}", n + 1));
            Section { g: net("G"), c: [net("C0"), net("C1"), net("C2"), net("C3")], y: net("Y") }
        });
        sections[index] = Section { g, c: [c0, c1, c2, c3], y };
        add(sim, Pins { a, b, sections }, timing);
    }
}

/// While G is high, Y is low. While G is low, Y shows the data input that B and
/// A select.
///
/// Section 7.3, the function table, with the columns B, A, C0, C1, C2, C3, G
/// and Y.
#[test]
fn each_section_follows_the_function_table() {
    let rows = [
        "X X X X X X H L",
        "L L L X X X L L",
        "L L H X X X L H",
        "L H X L X X L L",
        "L H X H X X L H",
        "H L X X L X L L",
        "H L X X H X L H",
        "H H X X X L L L",
        "H H X X X H L H",
    ];
    for index in 0..2 {
        check_function_table(one_section(Timing::TYPICAL_4V5, index), &rows);
    }
}

/// A and B select for both sections at once.
///
/// Section 7.3, note 1: "Select inputs A and B are common to both sections."
#[test]
fn a_and_b_select_for_both_sections() {
    use Drive::{High, Low};
    let chip = |sim: &mut Builder, [a, b, g1, g2, c2]: [NetId; 5], [y1, y2]: [NetId; 2]| {
        // In each section, C2 is high and the other data inputs are tied
        // low to the board's supply.
        let rails = sim.rails(sim.component()).unwrap();
        let supply = sim.add_component("supply", None);
        sim.set_rails(supply, rails);
        let mut net = |name: &str| {
            let net = sim.add_net(name);
            let mut supply = sim.build(supply);
            let driver = supply.add_driver(net, Electrical::PLACEHOLDER);
            supply.drive(driver, Low);
            net
        };
        let sections = [(g1, y1, "1"), (g2, y2, "2")].map(|(g, y, n)| Section {
            g,
            c: [net(&format!("{n}C0")), net(&format!("{n}C1")), c2, net(&format!("{n}C3"))],
            y,
        });
        add(sim, Pins { a, b, sections }, Timing::TYPICAL_4V5);
    };
    let both = |a, b| settled(chip, [a, b, Low, Low, High]);
    assert_eq!(both(Low, High), [Level::High; 2]);
    assert_eq!(both(High, High), [Level::Low; 2]);
}

/// An A or B that is not a plain 0 or 1 gives an unknown Y while G is low, even
/// where every data input agrees, and a low Y while G is high.
///
/// Section 7.3: the function table gives no level for such a select. Section
/// 9.1: inputs "must not ever be left floating".
#[test]
fn an_unclear_select_makes_y_unknown_unless_strobed_off() {
    use Drive::{High, Low};
    for unclear in [Drive::Unknown, Drive::HighZ] {
        let section = one_section(Timing::TYPICAL_4V5, 0);
        let y = |g| settled(&section, [Low, unclear, High, High, High, High, g]);
        assert_eq!(y(Low), [Level::Unknown]);
        assert_eq!(y(High), [Level::Low]);
    }
}

/// Y follows A or B after tpd from the select, a data input after tpd from the
/// data, and G after tpd from G.
///
/// Section 5.5, with CL = 50 pF at VCC = 4.5 V: tpd from A or B to Y is 21 ns
/// typical and 38 ns at most for the SN74HC153 from −40 °C to 85 °C, from data
/// to Y 17 ns and 35 ns, and from G to Y 11 ns and 24 ns. Section 6: "tpd is
/// the maximum between tPLH and tPHL".
#[test]
fn y_follows_each_input_after_its_tpd() {
    let (l, h) = (false, true);
    // B, A, C0 to C3 and G, before and after, for a change of A, of C0 and of
    // G.
    let a_rises = ([l, l, l, h, l, l, l], [l, h, l, h, l, l, l]);
    let c0_rises = ([l, l, l, l, l, l, l], [l, l, h, l, l, l, l]);
    let g_falls = ([l, l, h, l, l, l, h], [l, l, h, l, l, l, l]);
    for (timing, select, data, strobe) in
        [(Timing::TYPICAL_4V5, 21, 17, 11), (Timing::MAX_SN74_4V5, 38, 35, 24)]
    {
        for index in 0..2 {
            let delay = |(from, to)| output_delay(one_section(timing, index), from, to, 0);
            assert_eq!(delay(a_rises), Time::from_ns(select));
            assert_eq!(delay(c0_rises), Time::from_ns(data));
            assert_eq!(delay(g_falls), Time::from_ns(strobe));
            // Each falls back as fast.
            let back = |(from, to)| delay((to, from));
            assert_eq!(back(a_rises), Time::from_ns(select));
            assert_eq!(back(c0_rises), Time::from_ns(data));
            assert_eq!(back(g_falls), Time::from_ns(strobe));
        }
    }
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Section 5.4: each output drives VOH and VOL at up to 6 mA at VCC = 4.5 V.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 12], [y1, y2]: [NetId; 2]| {
        let section = |at: usize, y| Section {
            g: inputs[at],
            c: [inputs[at + 1], inputs[at + 2], inputs[at + 3], inputs[at + 4]],
            y,
        };
        let sections = [section(2, y1), section(7, y2)];
        add(sim, Pins { a: inputs[0], b: inputs[1], sections }, Timing::TYPICAL_4V5);
    };
    assert_eq!(contenders(chip, [Drive::Low; 12]), ["1Y", "2Y"]);
}

/// The J, W, D, N, NS and PW packages put 1G and B on pins 1 and 2, 1C3 to 1C0
/// on 3 to 6, 1Y on 7, 2Y on 9, 2C0 to 2C3 on 10 to 13, and A and 2G on 14 and
/// 15, with GND on 8 and VCC on 16.
///
/// Section 4, the J, W, D, N, NS or PW package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC153, pinout};

    let wiring = SN74HC153.wiring(package_nets(SN74HC153.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.a, pins.b].map(pin_number), [14, 2]);
    let section = |s: Section| [s.g, s.c[0], s.c[1], s.c[2], s.c[3], s.y];
    assert_eq!(
        pins.sections.map(|s| section(s).map(pin_number)),
        [[1, 6, 5, 4, 3, 7], [15, 10, 11, 12, 13, 9]]
    );
    let nets = [pins.a, pins.b].into_iter().chain(pins.sections.into_iter().flat_map(section));
    check_pinout(SN74HC153.package(), nets);
}

/// Section 5.5: each delay at 2 V and at 4.5 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::{Sim, Time};

    use super::{SN74_2V, SN74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(SN74_4V5, Param::Typical), Timing::TYPICAL_4V5);
    assert_eq!(of(SN74_4V5, Param::Maximum), Timing::MAX_SN74_4V5);

    let maximum =
        Timing { select: Time::from_ns(190), data: Time::from_ns(158), strobe: Time::from_ns(125) };
    assert_eq!(of(SN74_2V, Param::Maximum), maximum);
    let typical =
        Timing { select: Time::from_ns(90), data: Time::from_ns(73), strobe: Time::from_ns(38) };
    assert_eq!(of(SN74_2V, Param::Typical), typical);
}
