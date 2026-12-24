//! What a chip reads its pins as by their voltage, at the pins: DS13867 rev 4
//! tables 50 and 53 for the STM32C031, and DS12232 rev 5 table 51 for the
//! STM32G071.
//!
//! The core sleeps while the test reads and writes registers, as a debugger
//! would. A source holds the pin under test.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Rails, SourceId};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};

use crate::{Config, Description, Standalone, stm32c031, stm32g071};

const GPIOA: u32 = 0x5000_0000;
const MODER: u32 = GPIOA;
const PUPDR: u32 = GPIOA + 0x0C;
const IDR: u32 = GPIOA + 0x10;
const EXTI: u32 = 0x4002_1800;

/// `device` at `vcc` volts, sleeping with GPIOA clocked, and a source that
/// holds `pin` at 0 V.
fn chip(device: &'static Description, vcc: f64, pin: &str) -> (Standalone, SourceId) {
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    mcu.set_volts(vcc);
    let (net, gnd) = (mcu.pin(pin).unwrap(), mcu.rails.gnd);
    let source = mcu.sim.add_source(net, gnd, 0.0);
    mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // IOPENR: GPIOA
    (mcu, source)
}

/// Make PA`pin` an input.
fn input(mcu: &mut Standalone, pin: u32) {
    let moder = mcu.read(MODER, Size::Word).unwrap();
    mcu.write(MODER, Size::Word, moder & !(0b11 << (2 * pin))).unwrap();
}

/// What PA`pin` of `device` at `vcc` volts reads as in IDR at `volts`, or
/// `None` if that is a finding.
fn reads(device: &'static Description, vcc: f64, pin: u32, volts: f64) -> Option<u32> {
    let (mut mcu, source) = chip(device, vcc, &format!("PA{pin}"));
    input(&mut mcu, pin);
    mcu.sim.set_source(source, volts);
    mcu.sim.allow(FindingKind::UnknownInput);
    let bit = mcu.read(IDR, Size::Word).unwrap() >> pin & 1;
    mcu.sim.findings().is_empty().then_some(bit)
}

/// DS13867 rev 4 table 50: VIL is at most 0.3 VDDIO1, and VIH at least
/// 0.7 VDDIO1. Between them nothing says what the pin reads.
#[test]
fn a_pin_reads_low_up_to_vil_and_high_from_vih() {
    let reads = |vcc, volts| reads(stm32c031::device(), vcc, 0, volts);
    assert_eq!(reads(3.0, 0.0), Some(0));
    assert_eq!(reads(3.0, 0.9), Some(0));
    assert_eq!(reads(3.0, 0.91), None);
    assert_eq!(reads(3.0, 2.09), None);
    assert_eq!(reads(3.0, 2.1), Some(1));
    assert_eq!(reads(3.0, 3.0), Some(1));
    assert_eq!(reads(2.0, 1.4), Some(1));
    assert_eq!(reads(3.3, 1.8), None, "an output of a 1.8 V supply");
}

/// DS12232 rev 5 table 51: VIL of an FT_c pad, such as PA8's, is at most
/// 0.25 VDDIO1 below 2.7 V. That of the others, such as PA0's, is 0.3 VDDIO1.
#[test]
fn an_ft_c_pad_has_a_lower_vil_below_2_7_v() {
    let reads = |vcc, pin, volts| reads(stm32g071::device(), vcc, pin, volts);
    assert_eq!(reads(2.0, 0, 0.55), Some(0));
    assert_eq!(reads(2.0, 8, 0.55), None);
    assert_eq!(reads(2.0, 8, 0.5), Some(0));
    assert_eq!(reads(3.0, 8, 0.9), Some(0));
    assert_eq!(reads(2.0, 8, 1.4), Some(1));
}

/// DS12232 rev 5 table 12 gives PA8, PB15, PD0 and PD2 the I/O structure FT_c.
#[test]
fn the_ft_c_pads_are_those_of_the_datasheet() {
    let own: Vec<_> = stm32g071::device().inputs.own.keys().collect();
    assert_eq!(own, ["PA8", "PB15", "PD0", "PD2"]);
}

/// A source holds the pin against its pull-down: RM0490 rev 6 section 8.4.4,
/// PUPDR.
#[test]
fn a_pin_that_a_source_holds_reads_by_its_voltage_against_the_pull() {
    let (mut mcu, source) = chip(stm32c031::device(), 3.3, "PA0");
    input(&mut mcu, 0);
    let pupdr = mcu.read(PUPDR, Size::Word).unwrap();
    mcu.write(PUPDR, Size::Word, pupdr | 0b10).unwrap();
    assert_eq!(mcu.read(IDR, Size::Word).unwrap() & 1, 0);
    mcu.sim.set_source(source, 3.3);
    assert_eq!(mcu.read(IDR, Size::Word).unwrap() & 1, 1);
}

/// An EXTI line sees an edge as the voltage of its pin passes VIH, and none
/// as it only reaches between VIL and VIH, which is a finding.
///
/// RM0490 rev 6 section 14.5.4.
#[test]
fn an_exti_line_sees_an_edge_as_the_voltage_passes_vih() {
    let (mut mcu, source) = chip(stm32c031::device(), 3.0, "PA0");
    input(&mut mcu, 0);
    mcu.write(EXTI, Size::Word, 1).unwrap(); // RTSR1
    mcu.write(EXTI + 0x80, Size::Word, 0xFFF8_0001).unwrap(); // IMR1
    mcu.sim.allow(FindingKind::UnknownInput);
    let mut pending = |volts, us| {
        mcu.sim.set_source(source, volts);
        assert_eq!(mcu.advance_to(Time::from_us(us)), Ok(Stop::Deadline));
        (mcu.read(EXTI + 0x0C, Size::Word).unwrap(), mcu.sim.findings().len())
    };
    assert_eq!(pending(1.5, 10), (0, 1));
    assert_eq!(pending(0.0, 20), (0, 1));
    assert_eq!(pending(2.1, 30), (1, 1));
}

/// DS13867 rev 4 table 53: VIL(NRST) is at most 0.3 VDD, and VIH(NRST) at
/// least 0.7 VDD.
#[test]
fn nrst_resets_the_chip_up_to_vil_and_not_from_vih() {
    let (mut mcu, source) = chip(stm32c031::device(), 3.0, "PF2");
    let mut held = |volts, us| {
        mcu.sim.set_source(source, volts);
        assert_eq!(mcu.advance_to(Time::from_us(us)), Ok(Stop::Deadline));
        mcu.chip.held_in_reset()
    };
    assert!(!held(3.0, 10));
    assert!(held(0.9, 20));
    assert!(!held(2.1, 30));
    let stop = {
        mcu.sim.set_source(source, 1.5);
        mcu.advance_to(Time::from_us(40))
    };
    let text = stop.unwrap_err().to_string();
    assert!(text.contains("PF2"), "{text}");
}

/// A part on another supply drives the pin to that supply's voltage.
#[test]
fn an_output_of_a_1_8_v_part_into_a_chip_at_3_3_v_is_a_finding() {
    let mut mcu = Standalone::new(Config::new(stm32c031::device()).skip_start_up()).unwrap();
    mcu.set_volts(3.3);
    mcu.write(0x4002_1034, Size::Word, 1).unwrap(); // IOPENR: GPIOA
    input(&mut mcu, 0);
    let (net, gnd) = (mcu.pin("PA0").unwrap(), mcu.rails.gnd);
    let vcc = mcu.sim.add_net("1V8");
    mcu.sim.add_source(vcc, gnd, 1.8);
    let part = mcu.sim.add_component("U2", None);
    mcu.sim.set_rails(part, Rails { vcc, gnd });
    let driver = mcu.nets_mut().add_driver(net, part, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    let text = mcu.read(IDR, Size::Word).unwrap_err().to_string();
    assert!(text.contains("PA0"), "{text}");
}
