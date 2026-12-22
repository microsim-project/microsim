//! Tests cite Texas Instruments' CDx4HC283 datasheet, SCHS176 rev E.

use microsim_core::sim::Builder;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High as H, Low as L, Unknown as U};
use microsim_core::sim::net::{Level, NetId};

use super::{Pins, Timing, add};
use microsim_logic::testing::{contenders, output_delay, settled};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A 74HC283 with its inputs in the order CIN, A0 to A3 and B0 to B3, and its
/// outputs in the order S0 to S3 and COUT.
fn chip(timing: Timing) -> impl Fn(&mut Builder, [NetId; 9], [NetId; 5]) {
    move |sim, [c_in, a0, a1, a2, a3, b0, b1, b2, b3], [s0, s1, s2, s3, c_out]| {
        let pins =
            Pins { a: [a0, a1, a2, a3], b: [b0, b1, b2, b3], c_in, s: [s0, s1, s2, s3], c_out };
        add(sim, pins, timing);
    }
}

/// The inputs for CIN and the words A and B, in the order of [`chip`].
fn word(c_in: bool, a: u8, b: u8) -> [bool; 9] {
    let mut inputs = [c_in; 9];
    for bit in 0..4 {
        inputs[1 + bit] = a >> bit & 1 == 1;
        inputs[5 + bit] = b >> bit & 1 == 1;
    }
    inputs
}

/// The timings the tests check, with the figures section 5.5 gives for them.
const TIMINGS: [(Timing, Figures); 3] = [
    (
        Timing::TYPICAL_5V,
        Figures {
            c_in_to_s: [13, 15, 16, 19],
            c_in_to_c_out: 16,
            operand_to_c_out: 16,
            operand_to_s: 18,
        },
    ),
    (
        Timing::MAX_25C_4V5,
        Figures {
            c_in_to_s: [32, 36, 39, 46],
            c_in_to_c_out: 39,
            operand_to_c_out: 39,
            operand_to_s: 42,
        },
    ),
    (
        Timing::MAX_85C_4V5,
        Figures {
            c_in_to_s: [40, 45, 49, 58],
            c_in_to_c_out: 49,
            operand_to_c_out: 49,
            operand_to_s: 53,
        },
    ),
];

/// Delays from section 5.5, in nanoseconds.
struct Figures {
    c_in_to_s: [u64; 4],
    c_in_to_c_out: u64,
    operand_to_c_out: u64,
    operand_to_s: u64,
}

/// S0 to S3 and COUT are the sum of A, B and CIN.
///
/// Section 7.1: the adders "add two 4-bit binary numbers and generate a
/// carry-out bit if the sum exceeds 15".
#[test]
fn the_outputs_are_the_sum_of_a_b_and_c_in() {
    let chip = chip(Timing::TYPICAL_5V);
    for c_in in [false, true] {
        for a in 0..16 {
            for b in 0..16 {
                let drives = word(c_in, a, b).map(|high| if high { H } else { L });
                let sum = a + b + u8::from(c_in);
                let expected: [Level; 5] = std::array::from_fn(|bit| match sum >> bit & 1 {
                    1 => Level::High,
                    _ => Level::Low,
                });
                assert_eq!(settled(&chip, drives), expected, "{a} + {b} + {c_in}");
            }
        }
    }
}

/// An unknown input leaves unknown the outputs that depend on it, and no
/// others.
///
/// Section 9.1: inputs "must not ever be left floating", and the datasheet
/// gives no output for one that is. A carry is high where two of A, B and the
/// carry below are high, and low where two are low, whatever the third.
#[test]
fn an_unknown_input_leaves_unknown_only_the_outputs_that_depend_on_it() {
    let chip = chip(Timing::TYPICAL_5V);
    let [low, high, unknown] = [Level::Low, Level::High, Level::Unknown];
    // A2 unknown, B2 high: S2 and the carry out of bit 2 are unknown, and so is
    // S3. With A3 and B3 low, COUT is low whatever that carry is.
    assert_eq!(settled(&chip, [L, L, L, U, L, L, L, H, L]), [low, low, unknown, unknown, low]);
    // A0 and B0 high, CIN unknown: S0 is unknown, the carry out of bit 0 is
    // high.
    assert_eq!(settled(&chip, [U, H, L, L, L, H, L, L, L]), [unknown, high, low, low, low]);
}

/// Each S follows CIN after its own delay from CIN, rising and falling alike.
///
/// Section 5.5, tPLH and tPHL from CIN to S0, S1, S2 and S3: 13, 15, 16 and 19
/// ns typical at VCC = 5 V with 15 pF, 32, 36, 39 and 46 ns at most at 4.5 V
/// and 25 °C with 50 pF, and 40, 45, 49 and 58 ns at most from −40 °C to 85 °C.
#[test]
fn each_s_follows_c_in_after_its_own_delay() {
    for (timing, figures) in TIMINGS {
        let chip = chip(timing);
        for (bit, delay) in figures.c_in_to_s.into_iter().enumerate() {
            // 2^bit - 1 + 0 + CIN: S of `bit` rises as CIN rises, and falls
            // back.
            let a = (1 << bit) - 1;
            let delay = ns(delay);
            assert_eq!(output_delay(&chip, word(false, a, 0), word(true, a, 0), bit), delay);
            assert_eq!(output_delay(&chip, word(true, a, 0), word(false, a, 0), bit), delay);
        }
    }
}

/// COUT follows CIN after the delay from CIN to COUT.
///
/// Section 5.5, tPLH and tPHL from CIN to COUT: 16 ns typical, and at most 39
/// ns at 25 °C and 49 ns from −40 °C to 85 °C.
#[test]
fn c_out_follows_c_in_after_its_delay() {
    for (timing, figures) in TIMINGS {
        let chip = chip(timing);
        let delay = ns(figures.c_in_to_c_out);
        assert_eq!(output_delay(&chip, word(false, 15, 0), word(true, 15, 0), 4), delay);
        assert_eq!(output_delay(&chip, word(true, 15, 0), word(false, 15, 0), 4), delay);
    }
}

/// Each S follows its own A and B after the delay from An or Bn to Sn.
///
/// Section 5.5, tPLH and tPHL from An or Bn to Sn: 18 ns typical, and at most
/// 42 ns at 25 °C and 53 ns from −40 °C to 85 °C.
#[test]
fn each_s_follows_its_own_operands_after_their_delay() {
    for (timing, figures) in TIMINGS {
        let chip = chip(timing);
        let delay = ns(figures.operand_to_s);
        for bit in 0..4 {
            let one = 1 << bit;
            assert_eq!(output_delay(&chip, word(false, 0, 0), word(false, one, 0), bit), delay);
            assert_eq!(output_delay(&chip, word(false, one, 0), word(false, 0, 0), bit), delay);
            assert_eq!(output_delay(&chip, word(false, 0, 0), word(false, 0, one), bit), delay);
            assert_eq!(output_delay(&chip, word(false, 0, one), word(false, 0, 0), bit), delay);
        }
    }
}

/// COUT follows any A or B after the delay from An or Bn to COUT.
///
/// Section 5.5, tPLH and tPHL from An or Bn to COUT: 16 ns typical, and at most
/// 39 ns at 25 °C and 49 ns from −40 °C to 85 °C.
#[test]
fn c_out_follows_the_operands_after_their_delay() {
    for (timing, figures) in TIMINGS {
        let chip = chip(timing);
        let delay = ns(figures.operand_to_c_out);
        for bit in 0..4 {
            // 15 + 0 + 1 carries out. B of any bit takes it there from 15 -
            // 2^bit + 0 + 1.
            let others = 15 - (1 << bit);
            let without = word(true, others, 0);
            let with = word(true, others, 1 << bit);
            assert_eq!(output_delay(&chip, without, with, 4), delay);
            assert_eq!(output_delay(&chip, with, without, 4), delay);
        }
    }
}

/// An S follows an A or B of a lower bit after the longer of the delays from An
/// or Bn to Sn and from CIN to that S.
///
/// Section 5.5 gives no delay from an A or B to the S of a higher bit, which it
/// reaches through the carry. For S3, 18 and 19 ns typical, 42 and 46 ns at 25
/// °C, 53 and 58 ns from −40 °C to 85 °C. For S1, 18 and 15 ns typical.
#[test]
fn an_s_follows_a_lower_operand_after_the_longer_delay() {
    for (timing, figures) in TIMINGS {
        let chip = chip(timing);
        let s3 = ns(figures.operand_to_s.max(figures.c_in_to_s[3]));
        // 6 + 1 + A0: S3 rises as A0 rises and the carry reaches it, and falls
        // as A0 falls.
        assert_eq!(output_delay(&chip, word(false, 6, 1), word(false, 7, 1), 3), s3);
        assert_eq!(output_delay(&chip, word(false, 7, 1), word(false, 6, 1), 3), s3);
    }
    let chip = chip(Timing::TYPICAL_5V);
    // 0 + 1 + A0: S1 rises as A0 rises.
    assert_eq!(output_delay(&chip, word(false, 0, 1), word(false, 1, 1), 1), ns(18));
}

/// Another driver on an output is a contention, as the outputs are push-pull.
///
/// Section 6, figure 6-1: the load circuit for a push-pull output. Section 7.3:
/// balanced CMOS push-pull outputs.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = contenders(chip(Timing::TYPICAL_5V), [L; 9]);
    let names = ["S0", "S1", "S2", "S3", "COUT"];
    assert_eq!(contenders, names);
}

/// The J, N and D packages put S1, B1 and A1 on pins 1 to 3, S0, A0, B0 and CIN
/// on 4 to 7, COUT and S3 on 9 and 10, B3, A3 and S2 on 11 to 13, and A2 and B2
/// on 14 and 15, with GND on 8 and VCC on 16.
///
/// Section 4, the J, N or D package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HC283, pinout};

    let wiring = CD74HC283.wiring(package_nets(CD74HC283.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.a.map(pin_number), [5, 3, 14, 12]);
    assert_eq!(pins.b.map(pin_number), [6, 2, 15, 11]);
    assert_eq!(pins.s.map(pin_number), [4, 1, 13, 10]);
    assert_eq!([pins.c_in, pins.c_out].map(pin_number), [7, 9]);
    check_pinout(
        CD74HC283.package(),
        pins.a.into_iter().chain(pins.b).chain(pins.s).chain([pins.c_in, pins.c_out]),
    );
}

/// Section 5.5, HC types: each delay at 2 V, where there is no typical one, and
/// near 5 V.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::{Sim, Time};

    use super::{CD74_2V, CD74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(CD74_4V5, Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(CD74_4V5, Param::Maximum), Timing::MAX_85C_4V5);

    let maximum = Timing {
        c_in_to_s: [200, 225, 245, 290].map(Time::from_ns),
        operand_to_s: Time::from_ns(265),
        c_in_to_c_out: Time::from_ns(245),
        operand_to_c_out: Time::from_ns(245),
    };
    assert_eq!(of(CD74_2V, Param::Maximum), maximum);
    assert_eq!(of(CD74_2V, Param::Typical), maximum);
}
