//! Tests cite Texas Instruments' CDx4HC151 datasheet, SCHS150 rev D, for the
//! CD74HCT151.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

use super::{Pins, Timing, add};

/// A 74HCT151 with `timing` and its inputs in the order of the function table's
/// columns, C, B, A, D0 to D7 and G, and its outputs W and Y.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 12], [NetId; 2]) {
    move |sim, [c, b, a, d0, d1, d2, d3, d4, d5, d6, d7, g], [w, y]| {
        let d = [d0, d1, d2, d3, d4, d5, d6, d7];
        add(sim, Pins { select: [a, b, c], g, d, y, w }, timing);
    }
}

/// While G is high, Y is low and W high. While G is low, Y shows the data input
/// that C, B and A select, and W its complement.
///
/// Section 7.3, the function table, with the columns C, B, A, D0 to D7, G, W
/// and Y.
#[test]
fn the_outputs_follow_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // C B A  D0 D1 D2 D3 D4 D5 D6 D7  G  W Y
        "X X X  X X X X X X X X  H  H L",
        "L L L  L X X X X X X X  L  H L",
        "L L L  H X X X X X X X  L  L H",
        "L L H  X L X X X X X X  L  H L",
        "L L H  X H X X X X X X  L  L H",
        "L H L  X X L X X X X X  L  H L",
        "L H L  X X H X X X X X  L  L H",
        "L H H  X X X L X X X X  L  H L",
        "L H H  X X X H X X X X  L  L H",
        "H L L  X X X X L X X X  L  H L",
        "H L L  X X X X H X X X  L  L H",
        "H L H  X X X X X L X X  L  H L",
        "H L H  X X X X X H X X  L  L H",
        "H H L  X X X X X X L X  L  H L",
        "H H L  X X X X X X H X  L  L H",
        "H H H  X X X X X X X L  L  H L",
        "H H H  X X X X X X X H  L  L H",
    ];
    check_function_table(chip(Timing::MAX_25C_4V5), &rows);
}

/// A select input that is not a plain 0 or 1 makes both outputs unknown while G
/// is low, even where every data input agrees, and leaves Y low and W high
/// while G is high.
///
/// Section 7.3: the function table gives no level for such a select input.
#[test]
fn an_unclear_select_makes_the_outputs_unknown_unless_disabled() {
    use Drive::{High, Low};
    for unclear in [Drive::Unknown, Drive::HighZ] {
        let chip = chip(Timing::MAX_25C_4V5);
        let outputs = |g| {
            settled(&chip, [Low, unclear, Low, High, High, High, High, High, High, High, High, g])
        };
        assert_eq!(outputs(Low), [Level::Unknown; 2]);
        assert_eq!(outputs(High), [Level::High, Level::Low]);
    }
}

/// Each output follows a data input, a select input and G after the tpd from
/// that input to that output.
///
/// Section 5.5, HCT types: tpd from any data input to Y, any data input to W,
/// any select to Y, any select to W, enable to Y and enable to W. Typical at
/// VCC = 5 V and a load of 15 pF: 16, 15, 17, 18, 12 and 15 ns, the last in the
/// minimum column with the note that marks the other typical delays. At most,
/// at VCC = 4.5 V and a load of 50 pF: 38, 36, 41, 43, 29 and 36 ns at
/// 25 °C, 48, 45, 51, 54, 36 and 46 ns over −40 °C to 85 °C, and 57, 54, 62,
/// 65, 44 and 54 ns over −55 °C to 125 °C. Section 6: the greater of tPLH and
/// tPHL is tpd.
#[test]
fn each_output_follows_each_input_after_its_tpd() {
    let (l, h) = (false, true);
    // C, B, A, D0 to D7 and G, before and after, for a change of A, of D0 and
    // of G.
    let a_rises = ([l, l, l, l, h, l, l, l, l, l, l, l], [l, l, h, l, h, l, l, l, l, l, l, l]);
    let d0_rises = ([l; 12], [l, l, l, h, l, l, l, l, l, l, l, l]);
    let g_falls = ([l, l, l, h, l, l, l, l, l, l, l, h], [l, l, l, h, l, l, l, l, l, l, l, l]);
    let cases = [
        (Timing::TYPICAL_5V, [16, 15, 17, 18, 12, 15]),
        (Timing::MAX_25C_4V5, [38, 36, 41, 43, 29, 36]),
        (Timing::MAX_85C_4V5, [48, 45, 51, 54, 36, 46]),
        (Timing::MAX_125C_4V5, [57, 54, 62, 65, 44, 54]),
    ];
    for (timing, [data_y, data_w, select_y, select_w, enable_y, enable_w]) in cases {
        // Outputs 0 and 1 are W and Y.
        let delay = |(from, to), output| output_delay(chip(timing), from, to, output);
        for (change, to_y, to_w) in [
            (a_rises, select_y, select_w),
            (d0_rises, data_y, data_w),
            (g_falls, enable_y, enable_w),
        ] {
            assert_eq!(delay(change, 1), Time::from_ns(to_y));
            assert_eq!(delay(change, 0), Time::from_ns(to_w));
            // Each changes back as fast.
            let (from, to) = change;
            assert_eq!(delay((to, from), 1), Time::from_ns(to_y));
            assert_eq!(delay((to, from), 0), Time::from_ns(to_w));
        }
    }
}

/// When a data and a select input change at the same instant, each output
/// follows after the longer of their delays to it.
///
/// Section 5.5 gives delays for one input changing at a time. The longer is the
/// one the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longer_delay() {
    let (l, h) = (false, true);
    // A rises and D1 rises: Y rises, 51 ns from the select and 48 ns from the
    // data at 85 °C.
    let from = [l; 12];
    let to = [l, l, h, l, h, l, l, l, l, l, l, l];
    assert_eq!(output_delay(chip(Timing::MAX_85C_4V5), from, to, 1), Time::from_ns(51));
    assert_eq!(output_delay(chip(Timing::MAX_85C_4V5), from, to, 0), Time::from_ns(54));
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 6, figure 6-1: the outputs are measured with the load circuit for
/// push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::MAX_25C_4V5), [Drive::Low; 12]);
    assert_eq!(contenders, ["W", "Y"]);
}

/// The CD74HCT151's N and D packages put D3 to D0 on pins 1 to 4, Y, W and G on
/// 5 to 7, C, B and A on 9 to 11, and D7 to D4 on 12 to 15, with GND on 8 and
/// VCC on 16.
///
/// Section 4, the J, N or D package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HCT151, pinout};

    let wiring = CD74HCT151.wiring(package_nets(CD74HCT151.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.select.map(pin_number), [11, 10, 9]);
    assert_eq!(pins.d.map(pin_number), [4, 3, 2, 1, 15, 14, 13, 12]);
    assert_eq!([pins.y, pins.w, pins.g].map(pin_number), [5, 6, 7]);
    let nets = pins.select.into_iter().chain(pins.d).chain([pins.y, pins.w, pins.g]);
    check_pinout(CD74HCT151.package(), nets);
}

/// Section 5.5, HCT types: each delay, typical and at most.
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
