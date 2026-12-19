//! Tests cite Texas Instruments' SN74LS86A datasheet, SDLS124, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::Level::{High as H, Low as L};
use microsim_core::sim::net::{Drive, Level, Resistances};
use microsim_core::sim::{Sim, Stop, Time};

use super::{Timing, add};
use microsim_logic::testing::{
    four_gates, two_input_contenders, two_input_delay_after, two_input_table,
};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// Each gate's Y is high while A and B differ.
///
/// Page 1, description: "Y = A ⊕ B".
#[test]
fn each_gate_is_an_xor() {
    let table = two_input_table(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(table, [[L, H, H, L]; 4]);
}

/// Y follows a change of A after tPLH or tPHL for the level of B: longer while
/// B is high.
///
/// Page 4, switching characteristics of the SN74LS86A at VCC = 5 V and 25 °C:
/// with the other input low, tPLH is 12 ns typical and 23 ns at most, and tPHL
/// 10 ns typical and 17 ns at most. With it high, tPLH is 20 ns typical and 30
/// ns at most, and tPHL 13 ns typical and 22 ns at most.
#[test]
fn y_follows_an_input_after_delays_the_other_input_sets() {
    for (timing, expected) in
        [(Timing::TYPICAL_5V, [12, 10, 20, 13]), (Timing::MAX_5V, [23, 17, 30, 22])]
    {
        let add = |sim: &mut Builder, gates| add(sim, gates, timing);
        let delays = [
            // B low: A rising raises Y, A falling lowers it.
            two_input_delay_after(add, false, true),
            two_input_delay_after(add, false, false),
            // B high: A falling raises Y, A rising lowers it.
            two_input_delay_after(add, true, false),
            two_input_delay_after(add, true, true),
        ];
        assert_eq!(delays, expected.map(ns));
    }
}

/// An input that floats drives Y to a level nobody knows, after the shorter of
/// tPLH and tPHL.
///
/// No document says what an open TTL input reads as. Page 4 gives the delays.
#[test]
fn a_floating_input_makes_y_unknown_after_the_shorter_delay() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let gates = four_gates(&mut sim);
    let u1 = sim.add_component("U1", Some("74LS86"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), gates, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let [a, b] = [gates[0].a, gates[0].b]
        .map(|net| sim.build(bench).add_driver(net, Resistances::PLACEHOLDER));
    sim.drive(a, Drive::High);
    sim.drive(b, Drive::Low);
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(a, Drive::HighZ);
    });
    assert_eq!(sim.run_until(ns(200)), Ok(Stop::Deadline));
    // B low: tPLH 12 ns and tPHL 10 ns.
    assert_eq!(sim.nets().history(gates[0].y).last(), Some(&(ns(110), Level::Unknown)));
}

/// Where both inputs change at once and Y goes to a level nobody knows, it does
/// so after the longer of the delays they set.
///
/// Page 4 gives delays for one input changing at a time. For both at once it
/// gives none, and the model takes the longer.
#[test]
fn both_inputs_changing_at_once_take_the_longer_delay() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let gates = four_gates(&mut sim);
    let u1 = sim.add_component("U1", Some("74LS86"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), gates, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let [a, b] = [gates[0].a, gates[0].b]
        .map(|net| sim.build(bench).add_driver(net, Resistances::PLACEHOLDER));
    sim.drive(a, Drive::High);
    sim.drive(b, Drive::Low);
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(a, Drive::HighZ);
        cx.drive(b, Drive::High);
    });
    assert_eq!(sim.run_until(ns(200)), Ok(Stop::Deadline));
    // B now high sets tPLH 20 ns and tPHL 13 ns, A floating those for low.
    assert_eq!(sim.nets().history(gates[0].y).last(), Some(&(ns(113), Level::Unknown)));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 4 gives each output a high-level output current, IOH, and a low-level
/// one, IOL.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = two_input_contenders(|sim, gates| add(sim, gates, Timing::TYPICAL_5V));
    assert_eq!(contenders, ["1Y", "2Y", "3Y", "4Y"]);
}

/// The SN74LS86A's D and N packages put 1A, 1B and 1Y on pins 1, 2 and 3, 2A,
/// 2B and 2Y on pins 4, 5 and 6, 3A, 3B and 3Y on pins 9, 10 and 8, 4A, 4B and
/// 4Y on pins 12, 13 and 11, with GND on pin 7 and VCC on pin 14.
///
/// SDLS124 page 1, the SN74LS86A's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{PACKAGE, pinout};

    let gates = pinout(package_nets(PACKAGE.pins));
    assert_eq!(
        gates.map(|gate| [gate.a, gate.b, gate.y].map(pin_number)),
        [[1, 2, 3], [4, 5, 6], [9, 10, 8], [12, 13, 11]]
    );
    check_pinout(PACKAGE, gates.iter().flat_map(|gate| [gate.a, gate.b, gate.y]));
}
