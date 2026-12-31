//! What the DACs of an ATtiny1614 put on their outputs. The test bench writes
//! their registers, as the program would. The supply is 5 V. Section numbers
//! are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0x6A0;
const DATA: u32 = 0x6A1;
const DAC1_CTRLA: u32 = 0x6A8;
const VREF_CTRLA: u32 = 0xA0;

const RUNSTDBY: u8 = 1 << 7;
const OUTEN: u8 = 1 << 6;
const ENABLE: u8 = 1 << 0;

const OUT: &str = "PA6";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// An idle chip whose DAC0 has the reference `level` and `data`, and is on
/// with its pin for long enough for the reference to start.
fn bench(level: u8, data: u8) -> Bench {
    let mut mcu = Bench::new(IDLE);
    mcu.volts_set(5.0);
    mcu.run_for(10);
    mcu.put(VREF_CTRLA, level).unwrap();
    mcu.put(DATA, data).unwrap();
    mcu.put(CTRLA, OUTEN | ENABLE).unwrap();
    mcu.run_for(100);
    mcu
}

/// The voltage of the pin, if somebody knows it.
fn volts(mcu: &Bench) -> Option<f64> {
    mcu.nets().voltage(mcu.pad(OUT).unwrap(), mcu.rails.gnd)
}

/// Sections 31.2 and 18.5.1: between GND and the reference, in 256 steps, for
/// each voltage of the reference.
#[test]
fn the_output_is_the_data_as_a_part_of_the_reference() {
    for (level, reference) in [(0, 0.55), (1, 1.1), (2, 2.5), (3, 4.3), (4, 1.5)] {
        for data in [0, 1, 128, 255] {
            let output = volts(&bench(level, data)).unwrap();
            let expected = reference * f64::from(data) / 256.0;
            assert!((output - expected).abs() < 1e-5, "{data} of {reference} V: {output} V");
        }
    }
}

/// Section 31.3.2: "the DAC will convert" as soon as DATA is written.
#[test]
fn the_output_follows_the_data() {
    let mut mcu = bench(2, 128);
    assert!((volts(&mcu).unwrap() - 1.25).abs() < 1e-5);
    mcu.put(DATA, 64).unwrap();
    mcu.run_for(1);
    assert!((volts(&mcu).unwrap() - 0.625).abs() < 1e-5);
    assert_eq!((mcu.get(DATA), mcu.get(CTRLA)), (64, OUTEN | ENABLE));
}

/// Section 31.5.1: OUTEN connects the output to the pin, and ENABLE has the
/// DAC on.
#[test]
fn the_pin_floats_without_outen_or_enable() {
    for ctrla in [0, OUTEN, ENABLE] {
        let mut mcu = bench(2, 128);
        mcu.put(CTRLA, ctrla).unwrap();
        mcu.run_for(1);
        assert_eq!(mcu.level(OUT), Level::Floating, "{ctrla:#x}");
    }
}

/// Section 31.2: "Only DAC0 has an output driver for an external pin".
#[test]
fn the_other_dacs_have_no_pin() {
    let mut mcu = Bench::new(IDLE);
    let fault = mcu.put(DAC1_CTRLA, OUTEN).unwrap_err();
    assert_fault(&fault, "DAC1", "a DAC that has no pin");
}

/// Table 36-22: the reference of 2.5 V needs 2.9 V.
#[test]
fn a_supply_too_low_for_the_reference_faults() {
    let mut mcu = Bench::new(IDLE);
    mcu.volts_set(2.8);
    mcu.put(VREF_CTRLA, 2).unwrap();
    mcu.put(CTRLA, ENABLE).unwrap();
    assert_fault(&mcu.fault(), "DAC0", "VDD is too low for");
}

/// Section 31.5.1: RUNSTDBY has the DAC go on in standby mode, and table 11-3
/// has it off in power-down mode.
#[test]
fn the_dac_is_off_in_deep_sleep() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "lds r16, 0x1C
        sts 0x50, r16
        sleep
        rjmp .-2"
    );
    for (mode, ctrla, is_on) in
        [(0, 0, true), (1, 0, false), (1, RUNSTDBY, true), (2, RUNSTDBY, false)]
    {
        let mut mcu = Bench::new(program);
        mcu.volts_set(5.0);
        mcu.put(0x1C, mode << 1 | 1).unwrap();
        mcu.put(VREF_CTRLA, 2).unwrap();
        mcu.put(DATA, 128).unwrap();
        mcu.put(CTRLA, ctrla | OUTEN | ENABLE).unwrap();
        mcu.run_for(200);
        assert!(mcu.sleeps());
        assert_eq!(volts(&mcu).is_some(), is_on, "mode {mode}, CTRLA {ctrla:#x}");
    }
}

/// Section 31.5: both registers are zero after a reset.
#[test]
fn a_reset_switches_the_dac_off() {
    let mut mcu = bench(2, 128);
    mcu.put(0x41, 1).unwrap();
    mcu.run_for(2_000);
    assert_eq!((mcu.get(DATA), mcu.get(CTRLA)), (0, 0));
    assert_eq!(mcu.level(OUT), Level::Floating);
}
