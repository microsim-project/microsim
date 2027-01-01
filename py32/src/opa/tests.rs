//! Tests of the operational amplifiers against the PY32F040 Reference Manual
//! V0.2 ("RM") and the PY32F040 Datasheet V1.1 ("DS"), on
//! [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_core::FindingKind;
use microsim_core::sim::net::{Element, SourceId};
use microsim_core::units::Resistance;
use microsim_loader::Segment;

use super::*;
use crate::py32f040::{Config, device};
use crate::testing::{Bench, RCC_APBENR1, RCC_CFGR};
use crate::{py32f031, py32f071_e, py32f072, py32f072_e};

const OPA: u32 = 0x4001_0300;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_APBENR2: u32 = 0x4002_1040;
/// OPAEN in RCC_APBENR1, and OPARST in RCC_APBRSTR1.
const OPAEN: u32 = 1 << 30;
const VCC: f64 = 3.3;
/// Cycles of tstart, 20 µs.
const START: u64 = 160;
/// More than an output takes to settle.
const SETTLED: u64 = 40;

fn bench() -> Bench {
    bench_of(Config::new(device()))
}

fn bench_of(config: Config) -> Bench {
    let mut b = Bench::with(config, OPA).enable(RCC_APBENR1, OPAEN);
    b.mcu.volts_set(VCC);
    b.at(100);
    b
}

impl Bench {
    #[track_caller]
    fn later(&mut self, cycles: u64) -> &mut Self {
        let now = self.mcu.cycles();
        self.at(now + cycles)
    }

    fn net(&self, pin: &str) -> NetId {
        self.mcu.pad(pin).unwrap()
    }

    fn source(&mut self, pin: &str, volts: f64) -> SourceId {
        let (net, gnd) = (self.net(pin), self.mcu.rails.gnd);
        self.mcu.sim.source_add(net, gnd, volts)
    }

    fn turn(&mut self, source: SourceId, volts: f64) -> &mut Self {
        let now = self.mcu.now();
        self.mcu.nets_mut().source_set(source, volts, now);
        self
    }

    /// Put a resistor between two nets.
    fn resistor(&mut self, name: &str, ends: [NetId; 2], ohms: u64) -> &mut Self {
        let resistance = Resistance::from_ohms(ohms);
        let mut part = self.mcu.sim.component_build(name, None);
        part.element_add(Element::Resistor { ends, resistance });
        self
    }

    /// Switch on amplifier `which` with its output on its pin.
    #[track_caller]
    fn amplifier_enable(&mut self, which: usize) -> &mut Self {
        self.set(reg::CR1, EN[which]).set(reg::CR0, OEN[which])
    }

    fn volts_of(&self, net: NetId) -> Option<f64> {
        self.mcu.nets().voltage(net, self.mcu.rails.gnd)
    }

    #[track_caller]
    fn assert_volts(&self, pin: &str, expected: f64) {
        let volts = self.volts_of(self.net(pin)).expect("the pin has a voltage");
        assert!((volts - expected).abs() < 1e-4, "{volts} V, not {expected} V");
    }

    fn seen(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    #[track_caller]
    fn stops(&mut self, cycles: u64) -> String {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        self.mcu.advance_to(end).unwrap_err().to_string()
    }
}

/// Figure 17-1 and DS table 3-1: the pins of the positive input, the negative
/// input and the output, and for the PY32F07x's OPA3 figure 19-1 of its
/// reference manual.
const AT: [[&str; 3]; 3] =
    [["PA9", "PA10", "PA8"], ["PA7", "PA6", "PA5"], ["PB13", "PB12", "PB14"]];

/// The bench with the output of amplifier `which` at its negative input, and a
/// source of `volts` at the positive one.
fn follower(which: usize, volts: f64) -> (Bench, SourceId) {
    follower_on(bench(), which, volts)
}

fn follower_on(mut b: Bench, which: usize, volts: f64) -> (Bench, SourceId) {
    let [plus, minus, out] = AT[which];
    let ends = [b.net(minus), b.net(out)];
    let source = b.source(plus, volts);
    b.resistor("R1", ends, 1_000).amplifier_enable(which);
    (b, source)
}

/// Puya's example OPA_VoltageFollow, with OPA2, and the same with OPA1.
#[test]
fn an_output_at_the_negative_input_follows_the_positive_one() {
    for which in [0, 1] {
        let out = AT[which][2];
        let (mut b, source) = follower(which, 1.0);
        b.later(START + SETTLED).assert_volts(out, 1.0);
        for volts in [2.5, 0.3, 0.301, 3.0] {
            b.turn(source, volts).later(SETTLED).assert_volts(out, volts);
        }
        assert_eq!(b.seen(), []);
    }
}

/// RM section 17.3: "amplified by using external components to form an
/// amplifier". 10 kΩ and 90 kΩ make ten times the input.
#[test]
fn resistors_set_the_gain_of_a_non_inverting_amplifier() {
    let mut b = bench();
    let (minus, out, gnd) = (b.net("PA6"), b.net("PA5"), b.mcu.rails.gnd);
    let source = b.source("PA7", 0.1);
    b.resistor("R1", [minus, gnd], 10_000).resistor("R2", [out, minus], 90_000);
    b.amplifier_enable(1).later(START + SETTLED).assert_volts("PA5", 1.0);
    b.turn(source, 0.25).later(SETTLED).assert_volts("PA5", 2.5);
    assert_eq!(b.seen(), []);
}

/// The other circuit that every amplifier serves: the output is as far below
/// 1.65 V as the input is above it, twice over.
#[test]
fn an_inverting_amplifier_works_around_the_voltage_of_its_positive_input() {
    let mut b = bench();
    let (minus, out, input) = (b.net("PA6"), b.net("PA5"), b.net("PB1"));
    b.source("PA7", 1.65);
    let source = b.source("PB1", 1.65);
    b.resistor("R1", [input, minus], 10_000).resistor("R2", [out, minus], 20_000);
    b.amplifier_enable(1).later(START + SETTLED).assert_volts("PA5", 1.65);
    b.turn(source, 2.15).later(SETTLED).assert_volts("PA5", 0.65);
    b.turn(source, 1.15).later(SETTLED).assert_volts("PA5", 2.65);
    assert_eq!(b.seen(), []);
}

/// RM section 17.1: the two "can be cascaded using external resistors".
#[test]
fn one_amplifier_can_drive_the_other() {
    let mut b = bench();
    b.source("PA9", 0.5);
    let [_, minus, out] = AT[0].map(|pin| b.net(pin));
    let [plus2, minus2, out2] = AT[1].map(|pin| b.net(pin));
    let gnd = b.mcu.rails.gnd;
    b.resistor("R1", [minus, gnd], 10_000).resistor("R2", [out, minus], 10_000);
    b.resistor("R3", [out, plus2], 1_000);
    b.resistor("R4", [minus2, gnd], 10_000).resistor("R5", [out2, minus2], 20_000);
    b.set(reg::CR1, EN[0] | EN[1]).set(reg::CR0, OEN[0] | OEN[1]);
    b.later(START + 3 * SETTLED).assert_volts("PA8", 1.0);
    b.assert_volts("PA5", 3.0);
    assert_eq!(b.seen(), []);
}

/// DS table 5-29, VOUT: 0.1 V to VCCA - 0.2 V.
#[test]
fn an_output_stays_within_its_range() {
    let (mut b, source) = follower(1, 0.0);
    b.later(START + SETTLED).assert_volts("PA5", 0.1);
    b.turn(source, 3.3).later(SETTLED).assert_volts("PA5", 3.1);
    b.turn(source, 1.0).later(SETTLED).assert_volts("PA5", 1.0);
    // The end of the range moves with the supply.
    b.turn(source, 2.6).later(SETTLED);
    b.mcu.volts_set(2.7);
    b.later(SETTLED).assert_volts("PA5", 2.5);
    b.mcu.volts_set(3.0);
    b.later(SETTLED).assert_volts("PA5", 2.6);
    assert_eq!(b.seen(), []);
}

/// Without feedback any difference of the inputs takes the output to an end of
/// its range.
#[test]
fn an_output_without_feedback_goes_to_an_end_of_its_range() {
    let mut b = bench();
    b.source("PA6", 1.0);
    let source = b.source("PA7", 1.001);
    b.amplifier_enable(1).later(START + SETTLED).assert_volts("PA5", 3.1);
    b.turn(source, 0.999).later(SETTLED).assert_volts("PA5", 0.1);
    b.turn(source, 1.001).later(SETTLED).assert_volts("PA5", 3.1);
    assert_eq!(b.seen(), []);
}

/// Feedback to the positive input makes a Schmitt trigger: 100 kΩ from the
/// output and 10 kΩ from 1.65 V put its thresholds at 1.51 V and 1.78 V.
#[test]
fn feedback_to_the_positive_input_gives_a_hysteresis() {
    let mut b = bench();
    let (plus, out, middle) = (b.net("PA7"), b.net("PA5"), b.net("PB1"));
    b.source("PB1", 1.65);
    let source = b.source("PA6", 1.0);
    b.resistor("R1", [middle, plus], 10_000).resistor("R2", [out, plus], 100_000);
    b.amplifier_enable(1).later(START + SETTLED).assert_volts("PA5", 3.1);
    for (input, output) in [(1.77, 3.1), (1.79, 0.1), (1.52, 0.1), (1.50, 3.1), (1.77, 3.1)] {
        b.turn(source, input).later(SETTLED).assert_volts("PA5", output);
    }
    assert_eq!(b.seen(), []);
}

/// DS table 5-29, SR: 7 V/µs. A step of 2.1 V takes 0.3 µs, 2.4 cycles.
#[test]
fn an_output_moves_at_the_slew_rate() {
    let (mut b, source) = follower(1, 0.5);
    b.later(START + SETTLED).turn(source, 2.6).later(2).assert_volts("PA5", 0.5);
    b.later(2).assert_volts("PA5", 2.6);
}

/// DS table 5-29, tstart: at most 20 µs.
#[test]
fn an_output_is_unknown_until_every_amplifier_would_have_started() {
    let (mut b, _) = follower(1, 1.0);
    let out = b.net("PA5");
    assert_eq!(b.mcu.nets().level(out), Level::Unknown);
    b.later(START - 2);
    assert_eq!(b.volts_of(out), None);
    b.later(SETTLED).assert_volts("PA5", 1.0);
    // Off, it lets go of the pin.
    b.set(reg::CR1, 0).later(1);
    assert_eq!(b.mcu.nets().level(out), Level::Floating);
    assert_eq!(b.seen(), []);
}

/// Section 17.4.1: OPA_CR0 puts an output on its pin. Figure 17-1 has the ADC
/// and the comparator before that.
#[test]
fn an_output_reaches_its_pin_only_with_its_bit_in_opa_cr0() {
    let mut b = bench();
    b.source("PA6", 1.0);
    b.source("PA7", 2.0);
    b.set(reg::CR1, EN[1]).later(START + SETTLED);
    let inside = b.mcu.nets().find("U1.OPA2_VIN").or_else(|| b.mcu.nets().find("OPA2_VIN"));
    let (inside, out) = (inside.expect("the signal"), b.net("PA5"));
    assert_eq!(b.volts_of(inside), Some(3.1));
    assert_eq!(b.mcu.nets().level(out), Level::Floating);
    b.set(reg::CR0, OEN[1]).later(1).assert_volts("PA5", 3.1);
    b.set(reg::CR0, 0).later(1);
    assert_eq!(b.mcu.nets().level(out), Level::Floating);
    assert_eq!(b.seen(), []);
}

/// RM section 14.3.5: OPA1_VIN and OPA2_VIN are channels 21 and 22. OPA3_VIN is
/// channel 23 of the PY32F07x (PY32F07X Reference Manual V0.2 section 16.3.5).
#[test]
fn the_adc_converts_the_outputs() {
    const ADC: u32 = 0x4001_2400;
    for which in [0, 1, 2] {
        let device = if which == 2 { py32f072::device() } else { device() };
        let (mut b, _) = follower_on(bench_of(Config::new(device)), which, 1.65);
        b.or(RCC_APBENR2, 1 << 9).later(START + SETTLED);
        // 239.5 cycles of sampling, more than tsamp_int, and a start by
        // software.
        let mut put = |offset, value| b.mcu.write(ADC + offset, Size::Word, value).unwrap();
        put(0x0C, 0o7777);
        put(0x38, 21 + which as u32);
        put(0x08, 0x001E_0001);
        b.later(START);
        b.mcu.write(ADC + 0x08, Size::Word, 0x005E_0001).unwrap();
        b.later(600);
        assert_eq!(b.mcu.read(ADC + 0x50, Size::Word).unwrap(), 2048);
        assert_eq!(b.seen(), []);
    }
}

#[test]
fn an_input_at_no_known_voltage_is_a_finding_with_the_output_on_its_pin() {
    let mut b = bench();
    b.source("PA6", 1.0);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.set(reg::CR1, EN[1]).later(START + SETTLED);
    assert_eq!(b.seen(), []);
    b.set(reg::CR0, OEN[1]).later(SETTLED);
    assert_eq!(b.seen(), [FindingKind::FloatingInput]);
    // It works once the input has a voltage.
    b.source("PA7", 2.0);
    b.later(SETTLED).assert_volts("PA5", 3.1);
    assert_eq!(b.seen().len(), 1);
}

/// DS table 5-29, ILOAD: at most 2.2 mA.
#[test]
fn an_output_that_carries_more_than_its_most_current_is_a_finding() {
    for (ohms, expected) in [(1_000, &[][..]), (800, &[FindingKind::Overcurrent][..])] {
        let (mut b, _) = follower(1, 2.0);
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let ends = [b.net("PA5"), b.mcu.rails.gnd];
        b.resistor("R2", ends, ohms).later(START + SETTLED).assert_volts("PA5", 2.0);
        assert_eq!(b.seen(), expected, "{ohms} ohms");
    }
}

/// DS table 5-29: VCCA from 2.2 V on, and VIN from 0 V to VCCA.
#[test]
fn what_the_datasheet_rules_out_is_refused() {
    let (mut b, _) = follower(1, 1.0);
    b.later(START + SETTLED);
    b.mcu.volts_set(2.1);
    assert!(b.stops(2).contains("VCC below 2.2 V"));

    let (mut b, source) = follower(1, 1.0);
    b.later(START + SETTLED).turn(source, 3.4);
    assert!(b.stops(2).contains("outside 0 V to VCC"));
}

/// No document says what an amplifier does without its clock.
#[test]
fn the_clock_of_an_amplifier_that_is_on_cannot_be_stopped() {
    let mut b = bench();
    b.set(reg::CR1, EN[0]);
    let on = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
    let error = b.mcu.write(RCC_APBENR1, Size::Word, on & !OPAEN).unwrap_err();
    assert!(error.to_string().contains("operational amplifier that is on"), "{error}");
    let mut b = bench();
    b.set(reg::CR1, EN[0]).set(reg::CR1, 0);
    b.mcu.write(RCC_APBENR1, Size::Word, on & !OPAEN).unwrap();
    assert!(b.unreadable(reg::CR0).contains("clock disabled"));
}

/// RM section 17.4. DS section 2.12 has two amplifiers, so the bits of OPA3 are
/// not there.
#[test]
fn the_registers_have_only_the_bits_of_two_amplifiers() {
    let mut b = bench();
    b.set(reg::CR0, OEN[0] | OEN[1]).set(reg::CR1, EN[0] | EN[1]);
    assert_eq!(b.read(reg::CR0), 0x42);
    assert_eq!(b.read(reg::CR1), 0x60);
    assert!(b.refused(reg::CR0, 1 << 11).contains("OPA3"));
    assert!(b.refused(reg::CR1, 1 << 7).contains("OPA3"));
    assert!(b.refused(reg::CR0, 1).contains("reserved"));
    assert!(b.refused(reg::CR1, 1).contains("reserved"));
}

/// RM section 7.4.11: OPARST.
#[test]
fn a_reset_by_rcc_switches_the_amplifiers_off() {
    let (mut b, _) = follower(1, 1.0);
    b.later(START + SETTLED);
    b.mcu.write(RCC_APBRSTR1, Size::Word, OPAEN).unwrap();
    b.mcu.write(RCC_APBRSTR1, Size::Word, 0).unwrap();
    b.later(1);
    assert_eq!((b.read(reg::CR0), b.read(reg::CR1)), (0, 0));
    let out = b.net("PA5");
    assert_eq!(b.mcu.nets().level(out), Level::Floating);
}

/// A slow clock makes the amplifier late, not wrong.
#[test]
fn an_output_settles_with_a_slow_clock() {
    let (mut b, _) = follower(1, 1.0);
    // SYSCLK divided by 512.
    b.or(RCC_CFGR, 0b1111 << 8).later(20).assert_volts("PA5", 1.0);
    assert_eq!(b.seen(), []);
}

/// RM table 6-2: the amplifiers do not work in Stop mode, whose end no document
/// says anything of for them.
#[test]
fn stop_mode_with_an_amplifier_on_is_refused() {
    for on in [true, false] {
        let mut b = bench();
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let words =
            [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        b.mcu.write(RCC_APBENR1, Size::Word, OPAEN).unwrap();
        b.set(reg::CR1, if on { EN[0] } else { 0 });
        let end = b.mcu.now() + Time::from_us(50);
        let result = b.mcu.advance_to(end).map_err(|fault| fault.to_string());
        let refused =
            result.is_err_and(|fault| fault.contains("Stop mode with an operational amplifier"));
        assert_eq!(refused, on);
    }
}

/// PY32F07X Reference Manual V0.2 chapter 19: OPA3 has bit 11 of OPA_CR0 and
/// bit 7 of OPA_CR1. The PY32F07X-E's V0.2 has the same.
#[test]
fn the_py32f07x_has_a_third_amplifier() {
    for device in [py32f072::device(), py32f071_e::device(), py32f072_e::device()] {
        let (mut b, source) = follower_on(bench_of(Config::new(device)), 2, 1.0);
        assert_eq!((b.read(reg::CR0), b.read(reg::CR1)), (1 << 11, 1 << 7));
        b.later(START + SETTLED).assert_volts("PB14", 1.0);
        b.turn(source, 2.5).later(SETTLED).assert_volts("PB14", 2.5);
        assert!(b.refused(reg::CR0, 1 << 12).contains("reserved"));
        assert!(b.refused(reg::CR1, 1 << 8).contains("reserved"));
        assert_eq!(b.seen(), []);
    }
}

// ---- the PY32F031 ----

fn f031() -> Bench {
    let mut b = bench_of(Config::new(py32f031::device()));
    b.mcu.volts_set(VCC);
    b
}

fn f021() -> Bench {
    let mut b = bench_of(Config::new(crate::py32f021::device()));
    b.mcu.volts_set(VCC);
    b
}

/// PY32F031 Reference Manual V0.6 figure 16-1 and Datasheet V1.1 table 3-2: the
/// pins of the PY32F031's amplifiers. Its registers have the same bits by
/// sections 16.4.1 and 16.4.2, OPA_OENR and OPA_CR.
#[test]
fn the_py32f031_has_two_amplifiers_on_its_own_pins() {
    for (which, [plus, minus, out]) in
        [["PA9", "PA10", "PA8"], ["PB3", "PA15", "PB4"]].into_iter().enumerate()
    {
        let mut b = f031();
        let ends = [b.net(minus), b.net(out)];
        let source = b.source(plus, 1.0);
        b.resistor("R1", ends, 1_000).amplifier_enable(which);
        assert_eq!((b.read(reg::CR0), b.read(reg::CR1)), (OEN[which], EN[which]));
        b.later(START + SETTLED).assert_volts(out, 1.0);
        b.turn(source, 2.5).later(SETTLED).assert_volts(out, 2.5);
        assert!(b.refused(reg::CR0, 1 << 11).contains("OPA3"));
        assert_eq!(b.seen(), []);
    }
}

/// PY32F031 Datasheet V1.1 table 5-31: VOUT is 0.2 V to VCCA - 0.2 V, where the
/// PY32F031 Reference Manual V0.6 section 16.2 has 0.1 V.
#[test]
fn an_output_of_the_py32f031_goes_down_to_0_2_v() {
    let mut b = f031();
    b.source("PA10", 1.0);
    let source = b.source("PA9", 0.9);
    b.amplifier_enable(0).later(START + SETTLED).assert_volts("PA8", 0.2);
    b.turn(source, 1.1).later(SETTLED).assert_volts("PA8", 3.1);
}

/// PY32F021 Datasheet (Chinese) V0.5 table 5-26: VOUT is 0.1 V to VCC - 0.2 V.
#[test]
fn an_output_of_the_py32f021_goes_down_to_0_1_v() {
    let mut b = f021();
    b.source("PA10", 1.0);
    let source = b.source("PA9", 0.9);
    b.amplifier_enable(0).later(START + SETTLED).assert_volts("PA8", 0.1);
    b.turn(source, 1.1).later(SETTLED).assert_volts("PA8", 3.1);
}

/// PY32F021 Datasheet (Chinese) V0.5 table 5-26, IO: at most 2.2 mA.
#[test]
fn an_output_of_the_py32f021_carries_2_2_ma() {
    for (ohms, expected) in [(950, &[][..]), (870, &[FindingKind::Overcurrent][..])] {
        let mut b = f021();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let (follow, load) = ([b.net("PA10"), b.net("PA8")], [b.net("PA8"), b.mcu.rails.gnd]);
        b.source("PA9", 2.0);
        b.resistor("R1", follow, 1_000).resistor("R2", load, ohms);
        b.amplifier_enable(0).later(START + SETTLED).assert_volts("PA8", 2.0);
        assert_eq!(b.seen(), expected, "{ohms} ohms");
    }
}

/// PY32F031 Datasheet V1.1 table 5-31, SR: 8 V/µs. A step of 2 V takes two
/// cycles.
#[test]
fn an_output_of_the_py32f031_moves_at_8_volts_a_microsecond() {
    let mut b = f031();
    let ends = [b.net("PA10"), b.net("PA8")];
    let source = b.source("PA9", 0.5);
    b.resistor("R1", ends, 1_000).amplifier_enable(0);
    b.later(START + SETTLED).turn(source, 2.5).later(1).assert_volts("PA8", 0.5);
    b.later(1).assert_volts("PA8", 2.5);
}

/// PY32F031 Datasheet V1.1 table 5-31, IO: at most 1 mA.
#[test]
fn an_output_of_the_py32f031_carries_1_ma() {
    for (ohms, expected) in [(2_100, &[][..]), (1_900, &[FindingKind::Overcurrent][..])] {
        let mut b = f031();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let (follow, load) = ([b.net("PA10"), b.net("PA8")], [b.net("PA8"), b.mcu.rails.gnd]);
        b.source("PA9", 2.0);
        b.resistor("R1", follow, 1_000).resistor("R2", load, ohms);
        b.amplifier_enable(0).later(START + SETTLED).assert_volts("PA8", 2.0);
        assert_eq!(b.seen(), expected, "{ohms} ohms");
    }
}

/// PY32F072 Datasheet V1.3 table 5-28, SR: 8 V/µs. A step of 2 V takes 0.25 µs,
/// two cycles, where the PY32F040's needs three, and so does the PY32F072-E's,
/// whose Datasheet V1.2 has 7 V/µs in table 5-30.
#[test]
fn an_output_of_the_py32f07x_moves_at_8_volts_a_microsecond() {
    for (device, there) in
        [(device(), false), (py32f072::device(), true), (py32f072_e::device(), false)]
    {
        let (mut b, source) = follower_on(bench_of(Config::new(device)), 1, 0.5);
        b.later(START + SETTLED).turn(source, 2.5).later(2);
        let out = b.net("PA5");
        assert_eq!(b.volts_of(out).is_some_and(|volts| volts > 2.4), there);
    }
}

mod f032;
mod l090;
