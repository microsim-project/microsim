//! Tests cite Fuman's FM6047 datasheet, S&CIC1879 version 1.0.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Element, Level};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{FM6047, OUT, PARAMETERS, Pins, REGISTER_1, Timing, pinout};
use crate::description::testing::Bench;
use crate::testing::{package_nets, pin_number, pinout_check};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: over every minimum of pages 5 and 7.
const HALF: Time = ns(50);

/// An FM6047 at 5 V with the longest delays, OE high and the other inputs low.
fn bench() -> Bench {
    bench_at(5.0)
}

fn bench_at(volts: f64) -> Bench {
    let mut bench = Bench::at(&FM6047, volts, None);
    bench.set(&["SDI", "CLK", "LE"], false);
    bench.set(&["OE"], true);
    bench.run(HALF);
    bench
}

/// Set a pin and hold it.
fn hold(bench: &mut Bench, pin: &str, high: bool) {
    bench.set(&[pin], high);
    bench.run(HALF);
}

fn clock(bench: &mut Bench, bit: bool) {
    hold(bench, "SDI", bit);
    hold(bench, "CLK", true);
    hold(bench, "CLK", false);
}

/// Shift `word` in, the most significant bit first, with LE high for the last
/// `clocks`, and let LE fall.
fn command(bench: &mut Bench, word: u16, clocks: u32) {
    for bit in (0..16).rev() {
        if bit + 1 == clocks {
            hold(bench, "LE", true);
        }
        clock(bench, word >> bit & 1 != 0);
    }
    if clocks == 0 {
        hold(bench, "LE", true);
    }
    hold(bench, "LE", false);
}

/// The outputs that sink a current, bit 0 for OUT0, if each is known to or not.
fn sinking(bench: &Bench) -> Option<u16> {
    OUT.iter().enumerate().try_fold(0, |word, (bit, pin)| match bench.level(pin) {
        Level::Low => Some(word | 1 << bit),
        Level::Floating => Some(word),
        _ => None,
    })
}

/// Shift `word` in, latch it with `clocks`, and turn the outputs on.
fn show(bench: &mut Bench, word: u16, clocks: u32) -> Option<u16> {
    command(bench, word, clocks);
    hold(bench, "OE", true);
    hold(bench, "OE", false);
    sinking(bench)
}

/// The fault that a command of `clocks` clocks with `word` stops the run with.
fn stopped_by(word: u16, clocks: u32) -> &'static str {
    let mut bench = bench();
    for bit in (0..clocks.max(16)).rev() {
        if bit + 1 == clocks {
            hold(&mut bench, "LE", true);
        }
        clock(&mut bench, bit < 16 && word >> bit & 1 != 0);
    }
    bench.set(&["LE"], false);
    match bench.sim.run_until(bench.sim.now() + HALF) {
        Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) => what,
        result => panic!("{clocks} clocks: {result:?}"),
    }
}

/// Page 4: LE high for 3 rising edges of CLK is DATA_LATCH, which "latches the
/// 16 bits of data to the output channels". Page 6, the truth table: the last
/// bit that was shifted in is OUT0's, and the first OUT15's.
#[test]
fn three_clocks_with_le_high_latch_the_data() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0b1010_0110_0000_0001, 3), Some(0b1010_0110_0000_0001));
    assert_eq!(bench.findings(), []);
}

/// Page 11, the second diagram: LE is high between two rising edges of CLK, and
/// the output changes. Page 4 has no command without a clock, but the firmware
/// of Pimoroni's Galactic Unicorn latches this way.
#[test]
fn a_pulse_on_le_without_a_clock_latches_the_data() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0x8421, 0), Some(0x8421));
    assert_eq!(bench.findings(), []);
}

/// Page 6, the truth table: a rising edge of CLK with LE high puts the data on
/// the outputs. Page 4 has no command with one clock.
#[test]
fn a_single_clock_with_le_high_latches_the_data() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0x1248, 1), Some(0x1248));
}

/// Page 6, the truth table: without LE, the outputs do not change.
#[test]
fn data_that_is_not_latched_is_not_shown() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0x00FF, 3), Some(0x00FF));
    for _ in 0..16 {
        clock(&mut bench, true);
    }
    hold(&mut bench, "OE", true);
    hold(&mut bench, "OE", false);
    assert_eq!(sinking(&bench), Some(0x00FF));
}

/// Page 1: while OE is low, the chip "buffers 16 bits of display data", so that
/// the next can be shifted in. Page 2: OE "buffers the data at its falling
/// edge".
///
/// The truth table on page 6 changes the outputs at once instead, while OE is
/// low. The model follows the text and the block diagram on page 3, which has
/// the two registers. It is not tested on hardware.
#[test]
fn data_that_is_latched_while_the_outputs_are_on_shows_from_the_next_falling_edge_of_oe() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0x00FF, 3), Some(0x00FF));
    command(&mut bench, 0xFF00, 3);
    assert_eq!(sinking(&bench), Some(0x00FF));
    hold(&mut bench, "OE", true);
    assert_eq!(sinking(&bench), Some(0));
    hold(&mut bench, "OE", false);
    assert_eq!(sinking(&bench), Some(0xFF00));
}

/// The datasheet asks for no time between LE and OE. The Galactic Unicorn's
/// firmware lets both fall with one instruction, and shows the data that it
/// latches so.
#[test]
fn data_that_is_latched_as_oe_falls_is_shown() {
    let mut bench = bench();
    for bit in (0..16).rev() {
        clock(&mut bench, 0x5AA5 >> bit & 1 != 0);
    }
    hold(&mut bench, "LE", true);
    bench.set(&["LE", "OE"], false);
    bench.run(HALF);
    assert_eq!(sinking(&bench), Some(0x5AA5));
    assert_eq!(bench.findings(), []);
}

/// Page 2: "while OE is high, OUT0 to OUT15 are off".
#[test]
fn every_output_is_off_while_oe_is_high() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0xFFFF, 3), Some(0xFFFF));
    hold(&mut bench, "OE", true);
    assert_eq!(sinking(&bench), Some(0));
}

/// Page 7: OE to OUTn takes 28 ns typically and 31 ns at most, and CLK to SOUT
/// 22 ns and 30 ns.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let mut of = |param| Timing::of(&Parameters::new(PARAMETERS).params(param), &sim.build(u1));
    let typical = of(Param::Typical);
    assert_eq!([typical.oe_to_out, typical.clk_to_sdo], [ns(28), ns(22)]);
    let longest = of(Param::Maximum);
    assert_eq!([longest.oe_to_out, longest.clk_to_sdo], [ns(31), ns(30)]);
}

/// When `pin` last changed, after `since`.
fn delay(bench: &Bench, pin: &str, since: Time) -> Time {
    bench.sim.nets().history(bench.pin(pin)).last().unwrap().0 - since
}

/// Page 7: tpLH3 and tpHL3 are at most 31 ns.
#[test]
fn an_output_follows_oe_after_its_delay() {
    let mut bench = bench();
    show(&mut bench, 0x0001, 3);
    for level in [true, false] {
        let at = bench.sim.now();
        hold(&mut bench, "OE", level);
        assert_eq!(delay(&bench, "OUT0", at), ns(31), "OE {level}");
    }
}

/// Page 6, the truth table: SDO is the bit 15 before the one that was shifted
/// in, and changes at the rising edge of CLK. Page 7: at most 30 ns after it.
#[test]
fn sdo_shows_the_last_bit_of_the_shift_register() {
    let mut bench = bench();
    clock(&mut bench, true);
    for _ in 0..14 {
        clock(&mut bench, false);
        assert_eq!(bench.level("SDO"), Level::Unknown);
    }
    let at = bench.sim.now() + HALF;
    clock(&mut bench, false);
    assert_eq!((bench.level("SDO"), delay(&bench, "SDO", at)), (Level::High, ns(30)));
    clock(&mut bench, false);
    assert_eq!(bench.level("SDO"), Level::Low);
}

/// The datasheet does not say what the registers hold after power-up.
#[test]
fn outputs_that_are_on_before_any_data_are_at_a_level_nobody_knows() {
    let mut bench = bench();
    assert_eq!(sinking(&bench), Some(0));
    hold(&mut bench, "OE", false);
    for pin in OUT {
        assert_eq!(bench.level(pin), Level::Unknown, "{pin}");
    }
}

/// Page 4: LE high for 11 clocks is WR_REG1, "write configuration register 1".
/// It is no data for the outputs.
#[test]
fn the_configuration_that_is_known_to_work_is_taken_and_leaves_the_outputs() {
    let mut bench = bench();
    assert_eq!(show(&mut bench, 0x0F0F, 3), Some(0x0F0F));
    command(&mut bench, REGISTER_1, 11);
    hold(&mut bench, "OE", true);
    hold(&mut bench, "OE", false);
    assert_eq!(sinking(&bench), Some(0x0F0F));
}

/// Page 4 names the registers and does not say what is in them.
#[test]
fn another_configuration_stops_the_run() {
    let what = "WR_REG1 with another value than 0xFFCE";
    for bit in 0..16 {
        assert_eq!(stopped_by(REGISTER_1 ^ 1 << bit, 11), what, "bit {bit}");
    }
    assert_eq!(stopped_by(REGISTER_1, 12), "WR_REG2, LE high for 12 clocks,");
    assert_eq!(stopped_by(REGISTER_1, 10), "WR_REG3, LE high for 10 clocks,");
}

/// Page 4: RESET_OEN is "a soft reset", and 5 clocks latch which outputs are
/// open. 4 to 10 are reserved but for those that are listed.
#[test]
fn a_command_without_a_model_stops_the_run() {
    assert_eq!(stopped_by(0, 2), "RESET_OEN, LE high for 2 clocks,");
    assert_eq!(stopped_by(0, 5), "OpenState LATCH, LE high for 5 clocks,");
    for clocks in [4, 6, 7, 8, 9, 13, 16, 17] {
        let what = "LE high for a number of clocks that is no command";
        assert_eq!(stopped_by(0, clocks), what, "{clocks} clocks");
    }
}

/// Page 8: LE has a pull-down of 300 kΩ and OE a pull-up of 300 kΩ, typically.
/// So the outputs of a chip whose OE is open are off.
#[test]
fn an_open_le_is_low_and_an_open_oe_is_high() {
    let mut bench = Bench::new(&FM6047, None);
    bench.run(HALF);
    assert_eq!((bench.level("LE"), bench.level("OE")), (Level::Low, Level::High));
    assert_eq!(sinking(&bench), Some(0));
    // 300 kΩ against the pull halves the supply of 5 V.
    let [vcc, gnd] = ["VCC", "GND"].map(|rail| bench.sim.nets().find(rail).unwrap());
    let resistance = Resistance::from_ohms(300_000);
    for (pin, to) in [("LE", vcc), ("OE", gnd)] {
        let net = bench.pin(pin);
        let resistor = Element::Resistor { ends: [net, to], resistance };
        bench.sim.build(bench.component).element_add(resistor);
        bench.run(HALF);
        let volts = bench.sim.nets().voltage(net, gnd).unwrap();
        assert!((volts - 2.5).abs() < 1e-6, "{pin} at {volts} V");
    }
}

/// The findings that the inputs give as `drive` moves them.
fn findings(drive: impl FnOnce(&mut Bench)) -> Vec<(FindingKind, &'static str)> {
    let mut bench = bench();
    for kind in [FindingKind::PulseDuration, FindingKind::SetupTime, FindingKind::HoldTime] {
        bench.sim.allow(kind);
    }
    clock(&mut bench, false);
    drive(&mut bench);
    bench.run(HALF);
    bench.findings()
}

/// Set `pin` for `span`, and then to the other level.
fn pulse(bench: &mut Bench, pin: &str, high: bool, span: Time) {
    bench.set(&[pin], high);
    bench.run(span);
    bench.set(&[pin], !high);
}

/// Pages 5 and 7: twCLK is at least 20 ns for either level, twLE 20 ns, TSW_LE
/// 10 ns and twOE 40 ns for either level.
#[test]
fn a_pulse_that_is_too_short_is_a_finding() {
    let cases = [
        ("CLK", true, 20, "CLK high"),
        ("CLK", false, 20, "CLK low"),
        ("LE", true, 20, "LE high"),
        ("LE", false, 10, "LE low"),
        ("OE", true, 40, "OE high"),
        ("OE", false, 40, "OE low"),
    ];
    for (pin, high, minimum, by) in cases {
        let of = |span| {
            findings(|bench| {
                hold(bench, pin, !high);
                pulse(bench, pin, high, ns(span));
            })
        };
        assert_eq!(of(minimum), [], "{by}");
        assert_eq!(of(minimum - 1), [(FindingKind::PulseDuration, by)]);
    }
}

/// Page 7: tSETUP1 and tHOLD1 are at least 5 ns, which the diagram on page 11
/// has between SDI and CLK's rising edge. Page 5 has 3 ns.
#[test]
fn sdi_that_changes_too_close_to_clk_is_a_finding() {
    let of = |first: &str, second: &str, span| {
        findings(|bench| {
            bench.set(&[first], true);
            bench.run(ns(span));
            bench.set(&[second], true);
        })
    };
    assert_eq!(of("SDI", "CLK", 5), []);
    assert_eq!(of("SDI", "CLK", 4), [(FindingKind::SetupTime, "SDI before CLK↑")]);
    assert_eq!(of("CLK", "SDI", 5), []);
    assert_eq!(of("CLK", "SDI", 4), [(FindingKind::HoldTime, "SDI after CLK↑")]);
}

/// Page 5: TSU_LE, from LE's rising edge to CLK's, and THD_LE, from CLK's to
/// LE's falling edge, are at least 7 ns. Page 7: tSETUP2, which page 11 has
/// from LE's falling edge to CLK's rising one, is at least 5 ns.
#[test]
fn le_that_changes_too_close_to_clk_is_a_finding() {
    let rising = |span| {
        findings(|bench| {
            bench.set(&["LE"], true);
            bench.run(ns(span));
            hold(bench, "CLK", true);
        })
    };
    assert_eq!(rising(7), []);
    assert_eq!(rising(6), [(FindingKind::SetupTime, "LE↑ before CLK↑")]);
    let falling = |span| {
        findings(|bench| {
            hold(bench, "LE", true);
            bench.set(&["CLK"], true);
            bench.run(ns(span));
            bench.set(&["LE"], false);
        })
    };
    assert_eq!(falling(7), []);
    assert_eq!(falling(6), [(FindingKind::HoldTime, "LE↓ after CLK↑")]);
    let next = |span| {
        findings(|bench| {
            hold(bench, "LE", true);
            bench.set(&["LE"], false);
            bench.run(ns(span));
            hold(bench, "CLK", true);
        })
    };
    assert_eq!(next(5), []);
    assert_eq!(next(4), [(FindingKind::SetupTime, "LE↓ before CLK↑")]);
}

/// A floating SDI is an input that nothing holds.
#[test]
fn a_floating_sdi_that_is_shifted_in_is_a_finding() {
    let mut bench = bench();
    bench.sim.allow(FindingKind::FloatingInput);
    bench.release(&["SDI"]);
    bench.run(HALF);
    hold(&mut bench, "CLK", true);
    assert_eq!(bench.findings(), [(FindingKind::FloatingInput, "SDI")]);
}

/// Page 7: the supply is 3.3 V to 5.5 V.
#[test]
fn it_runs_at_its_lowest_supply() {
    let mut bench = bench_at(3.3);
    assert_eq!(show(&mut bench, 0xC0DE, 3), Some(0xC0DE));
    assert_eq!(bench.findings(), []);
}

/// What the registers held is lost with the power.
#[test]
fn a_loss_of_power_turns_the_outputs_off_and_loses_the_data() {
    let mut bench = bench();
    show(&mut bench, 0xFFFF, 3);
    bench.power(false);
    bench.run(HALF);
    assert_eq!(sinking(&bench), Some(0));
    bench.power(true);
    bench.run(HALF);
    assert_eq!(bench.level("OUT0"), Level::Unknown);
}

/// The pins as the drawing on page 2 numbers them.
#[test]
fn the_pinout_is_the_datasheets() {
    let net = package_nets(&FM6047);
    let number = |name: &str| FM6047.numbers(name).next().unwrap();
    let Pins { sdi, clk, le, oe, out, sdo } = pinout(&|name| net(number(name)));
    assert_eq!([sdi, clk, le, oe, sdo].map(pin_number), [2, 3, 4, 21, 22]);
    assert_eq!(out.map(pin_number), std::array::from_fn(|output| output as u8 + 5));
    assert_eq!([number("GND"), number("REXT"), number("VDD")], [1, 23, 24]);
    pinout_check(&FM6047, out.into_iter().chain([sdi, clk, le, oe, sdo, net(23)]));
}
