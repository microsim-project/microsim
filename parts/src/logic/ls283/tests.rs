//! Tests cite Texas Instruments' SN74LS283 datasheet, SDLS095A, by page, as it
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

/// A 74LS283 with its inputs in the order C0, A1 to A4 and B1 to B4, and its
/// outputs in the order Σ1 to Σ4 and C4.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 9], [NetId; 5]) {
    move |sim, [c0, a1, a2, a3, a4, b1, b2, b3, b4], [s1, s2, s3, s4, c4]| {
        let pins = Pins { a: [a1, a2, a3, a4], b: [b1, b2, b3, b4], c0, sum: [s1, s2, s3, s4], c4 };
        add(sim, pins, timing);
    }
}

/// The inputs for C0 and the words A and B, in the order of [`chip`].
fn word(c0: bool, a: u8, b: u8) -> [bool; 9] {
    let mut inputs = [c0; 9];
    for bit in 0..4 {
        inputs[1 + bit] = a >> bit & 1 == 1;
        inputs[5 + bit] = b >> bit & 1 == 1;
    }
    inputs
}

/// The first two bits follow the function table, row by row.
///
/// Page 1, function table, and its note: A1, B1, A2, B2 and C0 give Σ1, Σ2 and
/// the internal carry C2. With A3 and A4 high and B3 and B4 low, the carry
/// passes through to C4.
#[test]
fn the_first_two_bits_follow_the_function_table() {
    #[rustfmt::skip]
    let table = [
        // A1 B1 A2 B2  Σ1 Σ2 C2 with C0 low, then with C0 high
        "L L L L  L L L  H L L",
        "H L L L  H L L  L H L",
        "L H L L  H L L  L H L",
        "H H L L  L H L  H H L",
        "L L H L  L H L  H H L",
        "H L H L  H H L  L L H",
        "L H H L  H H L  L L H",
        "H H H L  L L H  H L H",
        "L L L H  L H L  H H L",
        "H L L H  H H L  L L H",
        "L H L H  H H L  L L H",
        "H H L H  L L H  H L H",
        "L L H H  L L H  H L H",
        "H L H H  H L H  L H H",
        "L H H H  H L H  L H H",
        "H H H H  L H H  H H H",
    ];
    let rows: Vec<String> = table
        .iter()
        .flat_map(|row| {
            let fields: Vec<&str> = row.split_whitespace().collect();
            let [a1, b1, a2, b2] = [fields[0], fields[1], fields[2], fields[3]];
            [("L", &fields[4..7]), ("H", &fields[7..10])]
                .map(|(c0, out)| format!("{c0} {a1} {a2} {b1} {b2}  {}", out.join(" ")))
        })
        .collect();
    let rows: Vec<&str> = rows.iter().map(String::as_str).collect();
    let chip = chip(Timing::TYPICAL_5V);
    // C0, A1, A2, B1 and B2 from the bench. A3 and A4 high, B3 and B4 low.
    let bits = move |sim: &mut Builder,
                     [c0, a1, a2, b1, b2]: [NetId; 5],
                     [s1, s2, c4]: [NetId; 3]| {
        let [a3, a4, b3, b4, s3, s4] = ["A3", "A4", "B3", "B4", "Σ3", "Σ4"].map(|n| sim.add_net(n));
        // The board ties them to its supply.
        let rails = sim.rails(sim.component()).unwrap();
        let mut supply = sim.build_component("supply", None).on(rails);
        for (net, drive) in [(a3, H), (a4, H), (b3, L), (b4, L)] {
            let driver = supply.add_driver(net, Electrical::PLACEHOLDER);
            supply.drive(driver, drive);
        }
        chip(sim, [c0, a1, a2, a3, a4, b1, b2, b3, b4], [s1, s2, s3, s4, c4]);
    };
    check_function_table(bits, &rows);
}

/// The outputs are the sum of A, B and C0, for every input.
///
/// Page 1, description: "These improved full adders perform the addition of two
/// 4-bit binary words. The sum (Σ) outputs are provided for each bit and the
/// resultant carry (C4) is obtained from the fourth bit."
#[test]
fn the_outputs_are_the_sum_of_a_b_and_c0() {
    let chip = chip(Timing::TYPICAL_5V);
    for c0 in [false, true] {
        for a in 0..16 {
            for b in 0..16 {
                let drives = word(c0, a, b).map(|high| if high { H } else { L });
                let sum = a + b + u8::from(c0);
                let expected: [Level; 5] = std::array::from_fn(|bit| match sum >> bit & 1 {
                    1 => Level::High,
                    _ => Level::Low,
                });
                assert_eq!(settled(&chip, drives), expected, "{a} + {b} + {c0}");
            }
        }
    }
}

/// An unknown input leaves unknown the outputs that depend on it, and no
/// others.
///
/// Page 1, function table and its note: Σ1 and Σ2 are given by the inputs of
/// bits 1 and 2 and C0 alone. A carry is high where two of A, B and the carry
/// below are high, and low where two are low, whatever the third.
#[test]
fn an_unknown_input_leaves_unknown_only_the_outputs_that_depend_on_it() {
    let chip = chip(Timing::TYPICAL_5V);
    let [low, high, unknown] = [Level::Low, Level::High, Level::Unknown];
    // A3 unknown, B3 low, no carry into bit 3: Σ3 is unknown, the carry out of
    // bit 3 is low.
    assert_eq!(settled(&chip, [L, L, L, U, L, L, L, L, L]), [low, low, unknown, low, low]);
    // A3 unknown, B3 high: the carry out of bit 3 is unknown, and so is Σ4.
    // With A4 and B4 low, C4 is low whatever that carry is.
    assert_eq!(settled(&chip, [L, L, L, U, L, L, L, H, L]), [low, low, unknown, unknown, low]);
    // A1 and B1 high, C0 unknown: Σ1 is unknown, the carry out of bit 1 is
    // high.
    assert_eq!(settled(&chip, [U, H, L, L, L, H, L, L, L]), [unknown, high, low, low, low]);
}

/// Each Σ follows C0 after the delay from C0 to any Σ.
///
/// Page 4, switching characteristics of the SN74LS283 at VCC = 5 V and 25 °C,
/// from C0 to any Σ: tPLH 16 ns typical and 24 ns at most, tPHL 15 ns and 24
/// ns.
#[test]
fn each_sum_follows_c0_after_its_delays() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [16, 15]), (Timing::MAX_5V, [24, 24])] {
        let chip = chip(timing);
        // 0 + 0 + C0: Σ1 follows C0.
        assert_eq!(output_delay(&chip, word(false, 0, 0), word(true, 0, 0), 0), ns(rise));
        assert_eq!(output_delay(&chip, word(true, 0, 0), word(false, 0, 0), 0), ns(fall));
        // 7 + 0 + C0: Σ4 rises and Σ1 to Σ3 fall as C0 rises.
        assert_eq!(output_delay(&chip, word(false, 7, 0), word(true, 7, 0), 3), ns(rise));
        assert_eq!(output_delay(&chip, word(false, 7, 0), word(true, 7, 0), 2), ns(fall));
    }
}

/// Each Σ follows its own A and B after the delay from Ai or Bi to Σi.
///
/// Page 4, switching characteristics of the SN74LS283 at VCC = 5 V and 25 °C,
/// from Ai or Bi to Σi: tPLH and tPHL 15 ns typical and 24 ns at most.
#[test]
fn each_sum_follows_its_own_operands_after_their_delays() {
    for (timing, delay) in [(Timing::TYPICAL_5V, 15), (Timing::MAX_5V, 24)] {
        let chip = chip(timing);
        for bit in 0..4 {
            let one = 1 << bit;
            assert_eq!(output_delay(&chip, word(false, 0, 0), word(false, one, 0), bit), ns(delay));
            assert_eq!(output_delay(&chip, word(false, one, 0), word(false, 0, 0), bit), ns(delay));
            assert_eq!(output_delay(&chip, word(false, 0, 0), word(false, 0, one), bit), ns(delay));
            assert_eq!(output_delay(&chip, word(false, 0, one), word(false, 0, 0), bit), ns(delay));
        }
    }
}

/// A Σ follows an A or B of a lower bit after the longer of the delays from Ai
/// or Bi to Σi and from C0 to any Σ.
///
/// Page 4 gives no delay from an A or B to the Σ of a higher bit. Both of those
/// it gives run through the look-ahead logic that carries a lower bit to a
/// higher one (page 2, logic diagram). Typical, tPLH 15 ns and 16 ns, tPHL 15
/// ns and 15 ns. At most, 24 ns for both.
#[test]
fn a_sum_follows_a_lower_operand_after_the_longer_delay() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [16, 15]), (Timing::MAX_5V, [24, 24])] {
        let chip = chip(timing);
        // 14 + 1 + A1: Σ4 falls as A1 rises and the carry reaches it, and rises
        // as A1 falls.
        assert_eq!(output_delay(&chip, word(false, 14, 1), word(false, 15, 1), 3), ns(fall));
        assert_eq!(output_delay(&chip, word(false, 15, 1), word(false, 14, 1), 3), ns(rise));
    }
}

/// C4 follows C0 after the delay from C0 to C4.
///
/// Page 4, switching characteristics of the SN74LS283 at VCC = 5 V and 25 °C,
/// from C0 to C4: tPLH 11 ns typical and 17 ns at most, tPHL 11 ns and 22 ns.
#[test]
fn c4_follows_c0_after_its_delays() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [11, 11]), (Timing::MAX_5V, [17, 22])] {
        let chip = chip(timing);
        assert_eq!(output_delay(&chip, word(false, 15, 0), word(true, 15, 0), 4), ns(rise));
        assert_eq!(output_delay(&chip, word(true, 15, 0), word(false, 15, 0), 4), ns(fall));
    }
}

/// C4 follows any A or B after the delay from Ai or Bi to C4.
///
/// Page 4, switching characteristics of the SN74LS283 at VCC = 5 V and 25 °C,
/// from Ai or Bi to C4: tPLH 11 ns typical and 17 ns at most, tPHL 12 ns and 17
/// ns.
#[test]
fn c4_follows_the_operands_after_their_delays() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [11, 12]), (Timing::MAX_5V, [17, 17])] {
        let chip = chip(timing);
        for bit in 0..4 {
            // 15 + 0 + 1 carries out. B of any bit takes it there from 15 -
            // 2^bit + 0 + 1.
            let others = 15 - (1 << bit);
            let one = 1 << bit;
            let without = word(true, others, 0);
            let with = word(true, others, one);
            assert_eq!(output_delay(&chip, without, with, 4), ns(rise));
            assert_eq!(output_delay(&chip, with, without, 4), ns(fall));
        }
    }
}

/// When several inputs change at the same instant, an output follows after the
/// longest of their delays.
///
/// Page 4 gives delays for one input changing at a time. The longest is the one
/// the output is sure to have settled by.
#[test]
fn outputs_follow_simultaneous_changes_after_the_longest_delay() {
    // A2 and C0 rise: Σ2 rises, 15 ns from A2 and 16 ns from C0.
    let from = word(false, 0, 0);
    let to = word(true, 2, 0);
    assert_eq!(output_delay(chip(Timing::TYPICAL_5V), from, to, 1), ns(16));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 2, schematics of inputs and outputs: each output of the 'LS283 is a
/// totem pole, which drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::TYPICAL_5V), [L; 9]);
    assert_eq!(contenders, ["Σ1", "Σ2", "Σ3", "Σ4", "C4"]);
}

/// The outputs at power-on take the longest delay of the inputs they depend on.
///
/// No document says how long the outputs take after power-on. The model treats
/// power-on as a change of every input.
#[test]
fn the_outputs_settle_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let nets: [NetId; 14] = std::array::from_fn(|index| sim.add_net(format!("N{index}")));
    let [c0, a1, a2, a3, a4, b1, b2, b3, b4, s1, s2, s3, s4, c4] = nets;
    let pins = Pins { a: [a1, a2, a3, a4], b: [b1, b2, b3, b4], c0, sum: [s1, s2, s3, s4], c4 };
    let u1 = sim.add_component("U1", Some("74LS283"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::TYPICAL_5V);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    // 1 + 0 + 0.
    for (net, high) in [c0, a1, a2, a3, a4, b1, b2, b3, b4].into_iter().zip(word(false, 1, 0)) {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, if high { H } else { L });
    }
    assert_eq!(sim.run_until(ns(100)), Ok(Stop::Deadline));
    // Σ1 rises after the longest tPLH into it, 16 ns from C0.
    assert_eq!(sim.nets().history(s1).last(), Some(&(ns(16), Level::High)));
}

/// The SN74LS283's D and N packages put Σ2, B2 and A2 on pins 1 to 3, Σ1, A1,
/// B1 and C0 on 4 to 7, C4 and Σ4 on 9 and 10, B4, A4 and Σ3 on 11 to 13, and
/// A3 and B3 on 14 and 15, with GND on 8 and VCC on 16.
///
/// SDLS095A page 1, the SN74LS283's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS283, pinout};

    let wiring = SN74LS283.wiring(package_nets(SN74LS283.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.a.map(pin_number), [5, 3, 14, 12]);
    assert_eq!(pins.b.map(pin_number), [6, 2, 15, 11]);
    assert_eq!(pins.sum.map(pin_number), [4, 1, 13, 10]);
    assert_eq!([pins.c0, pins.c4].map(pin_number), [7, 9]);
    check_pinout(
        SN74LS283.package(),
        pins.a.into_iter().chain(pins.b).chain(pins.sum).chain([pins.c0, pins.c4]),
    );
}

/// SDLS095A page 4: each delay, typical and at most.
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
