//! Tests cite Texas Instruments' SNx4HC10 datasheet, SCLS083 rev E.

use microsim_core::param::{Limits, Values};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_logic::ThreeInputs;
use microsim_logic::testing::{check_function_table, contenders, output_delay, settled};

use super::{SN74_2V, SN74HC10, Timing, add};
use crate::logic::gates::gate_pins;

/// A 74HC10 with `timing` whose gate `index` has its A, B and C on the inputs
/// and its Y on the output. The other gates' pins are on nets of their own.
fn one_gate(timing: Timing, index: usize) -> impl Fn(&mut Builder, [NetId; 3], [NetId; 1]) {
    move |sim, [a, b, c], [y]| {
        let mut gates: [ThreeInputs; 3] = std::array::from_fn(|n| {
            let mut net = |name: &str| sim.add_net(format!("{}{name}", n + 1));
            ThreeInputs { a: net("A"), b: net("B"), c: net("C"), y: net("Y") }
        });
        gates[index] = ThreeInputs { a, b, c, y };
        add(sim, gates, timing);
    }
}

/// Each gate's Y is low only while A, B and C are all high.
///
/// Table 8-1.
#[test]
fn each_gate_is_a_nand() {
    let rows = ["H H H L", "L X X H", "X L X H", "X X L H"];
    for index in 0..3 {
        check_function_table(one_gate(Timing::TYPICAL_4V5, index), &rows);
    }
}

/// Y follows A, B and C after tpd: 10 ns typical at 4.5 V, and 24 ns at most
/// for the SN74HC10.
///
/// Section 6.6: tpd from A, B or C to Y at VCC = 4.5 V is 10 ns typical, and at
/// most 19 ns at 25 °C and 24 ns from −40 °C to 85 °C.
#[test]
fn y_follows_its_inputs_after_tpd() {
    for (timing, tpd) in [(Timing::TYPICAL_4V5, 10), (Timing::MAX_SN74_4V5, 24)] {
        for input in 0..3 {
            let mut to = [true; 3];
            to[input] = false;
            // One input falling from all high raises Y, and rising back lowers
            // it.
            let rise = output_delay(one_gate(timing, 0), [true; 3], to, 0);
            let fall = output_delay(one_gate(timing, 0), to, [true; 3], 0);
            assert_eq!((rise, fall), (Time::from_ns(tpd), Time::from_ns(tpd)), "input {input}");
        }
    }
}

/// While an input floats or is at a level nobody knows, Y is driven to a level
/// nobody knows.
///
/// Section 8.3.2: a CMOS input is high impedance, and the datasheet gives an
/// open one no level.
#[test]
fn an_unclear_input_makes_y_unknown() {
    for unclear in [Drive::HighZ, Drive::Unknown] {
        let y = settled(one_gate(Timing::TYPICAL_4V5, 1), [Drive::High, unclear, Drive::High]);
        assert_eq!(y, [Level::Unknown]);
    }
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 8.3.1: the outputs are balanced CMOS push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 9], [y1, y2, y3]: [NetId; 3]| {
        let gates = [(0, y1), (3, y2), (6, y3)].map(|(at, y)| ThreeInputs {
            a: inputs[at],
            b: inputs[at + 1],
            c: inputs[at + 2],
            y,
        });
        add(sim, gates, Timing::TYPICAL_4V5);
    };
    assert_eq!(contenders(chip, [Drive::Low; 9]), ["1Y", "2Y", "3Y"]);
}

/// The D, N, NS, PW and J packages put 1A and 1B on pins 1 and 2, 2A, 2B, 2C
/// and 2Y on 3 to 6, 3Y, 3A, 3B and 3C on 8 to 11, and 1Y and 1C on 12 and 13,
/// with GND on 7 and VCC on 14.
///
/// Section 5, figure 5-1 and the pin functions.
#[test]
fn the_pinout_follows_the_datasheet() {
    assert_eq!(gate_pins(&SN74HC10), [[1, 2, 13, 12], [3, 4, 5, 6], [9, 10, 11, 8]]);
}

/// Section 6.6: tpd at VCC = 2 V is 35 ns typical at 25 °C, and at most 120 ns from
/// −40 °C to 85 °C.
#[test]
fn y_is_slower_at_a_lower_supply() {
    assert_eq!(SN74HC10.columns[0].parameters, SN74_2V);
    let delay = Limits {
        minimum: None,
        typical: Some(Time::from_ns(35)),
        maximum: Some(Time::from_ns(120)),
    };
    assert_eq!(SN74_2V.row("tpd").unwrap().values, Values::Time(delay));
}
