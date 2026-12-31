//! Tests of EXTEN against the CH32V003 Reference Manual V1.9 ("RM") and the
//! CH32V003 Datasheet V1.8 ("DS").
//!
//! The chip is on 3.3 V, and HCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Element, SourceId};
use microsim_core::units::Resistance;

use super::*;
use crate::ch32v003::{Config, Standalone, device};
use crate::testing::{refused, *};

const EXTEN: u32 = 0x4002_3800;
/// More than the output takes to start and to settle.
const SETTLED: Time = Time::from_us(5);

fn powered() -> Standalone {
    // PD7 is not NRST.
    let mut mcu = chip_of(Config::new(device()).option("RST_MODE", 0b11));
    mcu.volts_set(3.3);
    mcu
}

fn net(mcu: &Standalone, pad: &str) -> NetId {
    mcu.pad(pad).unwrap()
}

fn source(mcu: &mut Standalone, pad: &str, volts: f64) -> SourceId {
    let (net, gnd) = (net(mcu, pad), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, volts)
}

fn turn(mcu: &mut Standalone, source: SourceId, volts: f64) {
    let now = mcu.now();
    mcu.nets_mut().source_set(source, volts, now);
}

fn resistor(mcu: &mut Standalone, name: &str, ends: [NetId; 2], ohms: u64) {
    let resistance = Resistance::from_ohms(ohms);
    let mut part = mcu.sim.component_build(name, None);
    part.element_add(Element::Resistor { ends, resistance });
}

fn volts(mcu: &Standalone, pad: &str) -> Option<f64> {
    mcu.nets().voltage(net(mcu, pad), mcu.rails.gnd)
}

#[track_caller]
fn assert_volts(mcu: &Standalone, expected: f64) {
    let volts = volts(mcu, "PD4").expect("PD4 has a voltage");
    assert!((volts - expected).abs() < 1e-4, "{volts} V, not {expected} V");
}

fn findings(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

#[track_caller]
fn fault(mcu: &mut Standalone) -> String {
    let until = mcu.now() + SETTLED;
    mcu.advance_to(until).unwrap_err().to_string()
}

/// The chip with PD4 at PA1, and a source of `volts` at PA2.
fn follower(volts: f64) -> (Standalone, SourceId) {
    let mut mcu = powered();
    let ends = [net(&mcu, "PA1"), net(&mcu, "PD4")];
    resistor(&mut mcu, "R1", ends, 1_000);
    let source = source(&mut mcu, "PA2", volts);
    set(&mut mcu, EXTEN, LKUPEN | OPA_EN);
    (mcu, source)
}

/// RM section 17.2.1: LKUPEN is set after a reset, by the table of the bits.
/// LKUPRST is cleared by writing 1.
#[test]
fn the_bits_of_exten_ctr_read_back() {
    let mut mcu = powered();
    assert_eq!(read(&mut mcu, EXTEN), LKUPEN);
    set(&mut mcu, EXTEN, LDOTRIM | LKUPRST | OPA_PSEL | OPA_NSEL);
    assert_eq!(read(&mut mcu, EXTEN), LDOTRIM | OPA_PSEL | OPA_NSEL);
    for bit in (0..32).filter(|bit| (WRITABLE | LKUPRST) >> bit & 1 == 0) {
        refused(&mut mcu, EXTEN, 1 << bit, "reserved bit in EXTEN_CTR");
    }
    assert!(mcu.read(EXTEN, Size::Byte).is_err());
}

/// DS table 2-1: OPP0 is PA2, OPN0 is PA1 and OPO is PD4.
#[test]
fn an_output_at_the_negative_input_follows_the_positive_one() {
    let (mut mcu, source) = follower(1.0);
    wait(&mut mcu, SETTLED);
    assert_volts(&mcu, 1.0);
    for volts in [2.5, 0.3, 0.301, 3.0] {
        turn(&mut mcu, source, volts);
        wait(&mut mcu, SETTLED);
        assert_volts(&mcu, volts);
    }
    assert_eq!(findings(&mcu), []);
}

/// DS section 1.4.17: small signals "are amplified and fed into the ADC", whose
/// channel 7 is PD4 (DS table 2-1). 10 kΩ and 90 kΩ make ten times the input.
#[test]
fn the_adc_converts_an_amplified_voltage() {
    const ADC: u32 = 0x4001_2400;
    let mut mcu = powered();
    let [minus, out, gnd] = [net(&mcu, "PA1"), net(&mcu, "PD4"), mcu.rails.gnd];
    source(&mut mcu, "PA2", 0.165);
    resistor(&mut mcu, "R1", [minus, gnd], 10_000);
    resistor(&mut mcu, "R2", [out, minus], 90_000);
    set(&mut mcu, EXTEN, OPA_EN);
    let apb2 = read(&mut mcu, RCC_APB2PCENR);
    set(&mut mcu, RCC_APB2PCENR, apb2 | 1 << 9);
    pins_set_up(&mut mcu, GPIOD, &[4], 0);
    // The longest sampling of channel 7, ADON, and SWSTART.
    set(&mut mcu, ADC + 0x10, 0b111 << 21);
    set(&mut mcu, ADC + 0x34, 7);
    set(&mut mcu, ADC + 0x08, 1 | 0b111 << 17 | 1 << 20);
    wait(&mut mcu, Time::from_us(20));
    assert_volts(&mcu, 1.65);
    set(&mut mcu, ADC + 0x08, 1 | 0b111 << 17 | 1 << 20 | 1 << 22);
    wait(&mut mcu, Time::from_us(500));
    assert_eq!(read(&mut mcu, ADC + 0x4C), 512);
    assert_eq!(findings(&mcu), []);
}

/// RM section 17.2.1: OPA_PSEL and OPA_NSEL select channel 1, which DS table
/// 2-1 has at PD7 and PD0. DS section 1.4.17: the amplifier is a comparator
/// too. DS table 3-26: the output is 5 mV from ground and 180 mV from VDD.
#[test]
fn psel_and_nsel_select_the_inputs_of_a_comparator() {
    let mut mcu = powered();
    for (pad, volts) in [("PA2", 1.0), ("PD7", 2.0), ("PA1", 1.5), ("PD0", 0.5)] {
        source(&mut mcu, pad, volts);
    }
    for (selected, expected) in [
        (0, 0.005),
        (OPA_PSEL, 3.12),
        (0, 0.005),
        (OPA_NSEL, 3.12),
        (OPA_PSEL | OPA_NSEL, 3.12),
        (0, 0.005),
    ] {
        set(&mut mcu, EXTEN, OPA_EN | selected);
        wait(&mut mcu, SETTLED);
        assert_volts(&mcu, expected);
    }
    assert_eq!(findings(&mcu), []);
}

/// DS table 3-26, VOHSAT: the end of the range moves with VDD.
#[test]
fn an_output_at_an_end_of_its_range_follows_the_supply() {
    let (mut mcu, _) = follower(3.0);
    wait(&mut mcu, SETTLED);
    assert_volts(&mcu, 3.0);
    mcu.volts_set(3.1);
    wait(&mut mcu, SETTLED);
    assert_volts(&mcu, 2.92);
}

/// DS table 3-26, SR: 7.7 V/µs. A step of 2.1 V takes 0.27 µs.
#[test]
fn the_output_moves_at_the_slew_rate() {
    let (mut mcu, source) = follower(0.5);
    wait(&mut mcu, SETTLED);
    turn(&mut mcu, source, 2.6);
    // Two cycles, and an instruction ends there.
    wait(&mut mcu, Time::from_ns(250));
    assert_volts(&mcu, 0.5);
    wait(&mut mcu, Time::from_ns(500));
    assert_volts(&mcu, 2.6);
}

/// DS table 3-26, tWAKUP: 520 ns. Off, the amplifier lets go of the pin.
#[test]
fn the_output_is_unknown_until_the_amplifier_has_woken() {
    let (mut mcu, _) = follower(1.0);
    wait(&mut mcu, Time::from_ns(500));
    assert_eq!((volts(&mcu, "PD4"), level(&mcu, "PD4")), (None, Level::Unknown));
    wait(&mut mcu, SETTLED);
    assert_volts(&mcu, 1.0);
    set(&mut mcu, EXTEN, 0);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD4"), Level::Floating);
    set(&mut mcu, EXTEN, OPA_EN);
    wait(&mut mcu, SETTLED);
    mcu.reset(Reset::Software).unwrap();
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(level(&mcu, "PD4"), Level::Floating);
}

#[test]
fn an_input_at_no_known_voltage_is_a_finding() {
    let mut mcu = powered();
    mcu.sim.allow(FindingKind::FloatingInput);
    source(&mut mcu, "PA1", 1.0);
    set(&mut mcu, EXTEN, OPA_EN);
    wait(&mut mcu, SETTLED);
    assert_eq!(findings(&mcu), [FindingKind::FloatingInput]);
    // It works once the input has a voltage.
    source(&mut mcu, "PA2", 2.0);
    wait(&mut mcu, SETTLED);
    assert_volts(&mcu, 3.12);
    assert_eq!(findings(&mcu).len(), 1);
}

/// DS table 3-26, ILOAD: at most 1.5 mA.
#[test]
fn an_output_that_carries_more_than_its_most_current_is_a_finding() {
    for (ohms, expected) in [(1_400, &[][..]), (1_300, &[FindingKind::Overcurrent][..])] {
        let (mut mcu, _) = follower(2.0);
        mcu.sim.allow(FindingKind::Overcurrent);
        let ends = [net(&mcu, "PD4"), mcu.rails.gnd];
        resistor(&mut mcu, "R2", ends, ohms);
        wait(&mut mcu, SETTLED);
        assert_eq!(findings(&mcu), expected, "{ohms} ohms");
    }
}

/// DS table 3-26: VDD from 2.8 V on, and CMIR from 0 V to VDD.
#[test]
fn what_the_datasheet_rules_out_is_refused() {
    let (mut mcu, _) = follower(1.0);
    wait(&mut mcu, SETTLED);
    mcu.volts_set(2.75);
    let text = fault(&mut mcu);
    assert!(text.contains("VDD below 2.8 V"), "{text}");
    let (mut mcu, source) = follower(1.0);
    wait(&mut mcu, SETTLED);
    turn(&mut mcu, source, 3.4);
    let text = fault(&mut mcu);
    assert!(text.contains("outside 0 V to VDD"), "{text}");
}
