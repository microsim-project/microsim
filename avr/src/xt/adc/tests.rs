//! What the ADCs of an ATtiny1614 convert, and when. The test bench writes
//! their registers, as the program would, and drives the pins. The supply is
//! 5 V, and CLK_ADC is CLK_PER / 4 but where a test says otherwise. Section
//! numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Drive::{self, High, HighZ, Low, Unknown};
use microsim_core::units::Voltage;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, config};

const CTRLA: u32 = 0x600;
const CTRLB: u32 = 0x601;
const CTRLC: u32 = 0x602;
const CTRLD: u32 = 0x603;
const CTRLE: u32 = 0x604;
const SAMPCTRL: u32 = 0x605;
const MUXPOS: u32 = 0x606;
const COMMAND: u32 = 0x608;
const EVCTRL: u32 = 0x609;
const INTCTRL: u32 = 0x60A;
const INTFLAGS: u32 = 0x60B;
const RES: u32 = 0x610;
const WINLT: u32 = 0x612;
const WINHT: u32 = 0x614;
const CALIB: u32 = 0x616;
/// From a register of ADC0 to that of ADC1.
const ADC1: u32 = 0x40;

const VREF_CTRLA: u32 = 0xA0;
const VREF_CTRLB: u32 = 0xA1;
const VREF_CTRLC: u32 = 0xA2;
const DAC0_CTRLA: u32 = 0x6A0;
const DAC0_DATA: u32 = 0x6A1;
const ASYNCCH0: u32 = 0x182;
const ASYNCUSER1: u32 = 0x193;
const ASYNCUSER12: u32 = 0x19E;
const CLKCTRL_MCLKCTRLB: u32 = 0x61;

const RUNSTBY: u8 = 1 << 7;
const RESSEL: u8 = 1 << 2;
const FREERUN: u8 = 1 << 1;
const ENABLE: u8 = 1 << 0;
/// REFSEL, with PRESC at 4.
const INTERNAL: u8 = 1;
const VDD: u8 = 1 << 4 | 1;
const VREFA: u8 = 2 << 4 | 1;
const ASDV: u8 = 1 << 4;
const RESRDY: u8 = 1 << 0;
const WCMP: u8 = 1 << 1;

/// The cycles from STCONV to the result: a start of 4 / 2 + 2, and 13 cycles of
/// CLK_ADC.
const CONVERSION: u64 = 4 + 13 * 4;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn volts(volts: f64) -> Drive {
    Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64))
}

/// An idle chip on 5 V whose ADC0 is on with VDD as its reference, and
/// converts PA1, which is at 2 V.
fn bench() -> Bench {
    started(Bench::new(IDLE))
}

fn without(erratum: Erratum) -> Bench {
    started(Bench::without(erratum, IDLE))
}

fn started(mut mcu: Bench) -> Bench {
    mcu.volts_set(5.0);
    mcu.pin("PA1", volts(2.0));
    mcu.run_for(10);
    set(&mut mcu, &[(CTRLC, VDD), (MUXPOS, 1), (CTRLA, ENABLE)]);
    mcu
}

fn set(mcu: &mut Bench, writes: &[(u32, u8)]) {
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
}

fn get16(mcu: &mut Bench, addr: u32) -> u16 {
    u16::from_le_bytes([mcu.get(addr), mcu.get(addr + 1)])
}

fn put16(mcu: &mut Bench, addr: u32, value: u16) {
    let [low, high] = value.to_le_bytes();
    set(mcu, &[(addr, low), (addr + 1, high)]);
}

/// Convert with the ADC whose registers are `adc` above ADC0's, for how many
/// cycles, and the result.
fn convert(mcu: &mut Bench, adc: u32) -> (u64, u16) {
    mcu.put(adc + COMMAND, 1).unwrap();
    let start = mcu.cycles();
    while mcu.get(adc + INTFLAGS) & RESRDY == 0 {
        assert_eq!(mcu.get(adc + COMMAND), 1);
        assert!(mcu.cycles() < start + 100_000);
        mcu.run_for(1);
    }
    let took = mcu.cycles() - start;
    (took, get16(mcu, adc + RES))
}

/// The kind of the finding that a conversion of ADC0 stops with.
#[track_caller]
fn finding(mcu: &mut Bench) -> FindingKind {
    let fault = mcu.put(COMMAND, 1).err().unwrap_or_else(|| mcu.fault());
    let ComponentFault::Finding { kind, .. } = fault else { panic!("not a finding: {fault}") };
    kind
}

/// Section 30.3.2.5, with the 2^n steps of section 30.2.2.1: 2 V of 5 V is
/// 409.6 / 1024. Voltages above the reference give the highest code (section
/// 30.3.2.4.2).
#[test]
fn the_result_is_the_input_as_a_part_of_the_reference() {
    let mut mcu = bench();
    for (input, code) in [(2.0, 409), (0.0, 0), (2.5, 512), (4.99, 1021), (5.0, 1023)] {
        mcu.pin("PA1", volts(input));
        mcu.run_for(1);
        assert_eq!(convert(&mut mcu, 0).1, code, "{input} V");
    }
}

/// Section 30.5.1: RESSEL has the result with eight bits.
#[test]
fn a_result_of_eight_bits_lacks_the_lowest_two() {
    let mut mcu = bench();
    mcu.put(CTRLA, RESSEL | ENABLE).unwrap();
    assert_eq!(convert(&mut mcu, 0), (CONVERSION, 409 >> 2));
}

/// Sections 30.3.2.2 and 30.3.2.3: PRESC / 2 + 2 cycles, and 13 of CLK_ADC.
/// Microchip's simulator takes PRESC / 4 + 1 cycles more.
#[test]
fn a_conversion_takes_thirteen_cycles_of_the_prescaled_clock() {
    for (presc, division) in [(1, 4), (2, 8), (3, 16), (4, 32), (5, 64)] {
        let mut mcu = bench();
        mcu.put(CTRLC, VDD & !7 | presc).unwrap();
        assert_eq!(convert(&mut mcu, 0).0, division / 2 + 2 + 13 * division);
        assert_eq!(mcu.get(COMMAND), 0);
        // And so does the next.
        assert_eq!(convert(&mut mcu, 0).0, division / 2 + 2 + 13 * division);
    }
}

/// Section 30.3.2.3: the input is taken two cycles of CLK_ADC after the start.
#[test]
fn the_input_is_taken_after_two_cycles() {
    for (change, code) in [(4 + 8 - 1, 819), (4 + 8 + 1, 409)] {
        let mut mcu = bench();
        let start = mcu.cycles();
        mcu.put(COMMAND, 1).unwrap();
        mcu.pin_at("PA1", volts(4.0), start + change);
        mcu.run_for(CONVERSION);
        assert_eq!(get16(&mut mcu, RES), code, "changed after {change}");
    }
}

/// Section 30.3.2.3: 2 + SAMPDLY + SAMPLEN cycles.
#[test]
fn the_sample_delay_and_length_are_added_to_each_sample() {
    let mut mcu = bench();
    mcu.put(CTRLD, 5).unwrap();
    assert_eq!(convert(&mut mcu, 0).0, CONVERSION + 5 * 4);
    set(&mut mcu, &[(CTRLD, 0), (SAMPCTRL, 31)]);
    assert_eq!(convert(&mut mcu, 0).0, CONVERSION + 31 * 4);
}

/// Section 30.5.4: INITDLY is before the first sample after the ADC is enabled,
/// or gets its internal reference. In Microchip's simulator it is two cycles of
/// CLK_ADC shorter.
#[test]
fn the_initialisation_delay_is_before_the_first_conversion_alone() {
    for (initdly, delay) in [(1, 16), (2, 32), (3, 64), (4, 128), (5, 256)] {
        let mut mcu = bench();
        set(&mut mcu, &[(CTRLD, initdly << 5), (VREF_CTRLA, 2 << 4), (VREF_CTRLB, 2)]);
        mcu.run_for(100);
        assert_eq!(convert(&mut mcu, 0).0, CONVERSION + delay * 4);
        assert_eq!(convert(&mut mcu, 0).0, CONVERSION);
        mcu.put(CTRLC, INTERNAL).unwrap();
        assert_eq!(convert(&mut mcu, 0).0, CONVERSION + delay * 4);
        assert_eq!(convert(&mut mcu, 0).0, CONVERSION);
    }
}

/// Section 30.5.2: SAMPNUM results are added up.
#[test]
fn samples_are_accumulated() {
    for (sampnum, samples) in [(1, 2), (2, 4), (3, 8), (4, 16), (5, 32), (6, 64)] {
        let mut mcu = bench();
        mcu.put(CTRLB, sampnum).unwrap();
        let took = 4 + 13 * 4 * u64::from(samples);
        assert_eq!(convert(&mut mcu, 0), (took, 409 * samples));
    }
}

/// Section 30.5.4: ASDV increments SAMPDLY after each sample.
#[test]
fn the_sample_delay_varies_by_itself() {
    let mut mcu = bench();
    set(&mut mcu, &[(CTRLB, 2), (CTRLD, ASDV | 14)]);
    // 14, 15, 0 and 1.
    assert_eq!(convert(&mut mcu, 0).0, 4 + 4 * (13 * 4 + 30));
    assert_eq!(mcu.get(CTRLD), ASDV | 2);
}

/// Section 30.3.2.3: in free-running mode a conversion follows the other.
#[test]
fn conversions_follow_each_other_in_free_running_mode() {
    let mut mcu = bench();
    mcu.put(CTRLA, FREERUN | ENABLE).unwrap();
    mcu.put(COMMAND, 1).unwrap();
    let start = mcu.cycles();
    for conversion in 0..3 {
        let due = start + CONVERSION + conversion * 13 * 4;
        mcu.run_to(due - 2);
        assert_eq!(mcu.get(INTFLAGS), 0);
        mcu.run_to(due);
        assert_eq!((mcu.get(INTFLAGS), mcu.get(COMMAND)), (RESRDY, 1));
        mcu.put(INTFLAGS, RESRDY).unwrap();
    }
    // Section 2.4.7 of DS80000886C: disabling the ADC stops it for sure.
    mcu.put(CTRLA, FREERUN).unwrap();
    mcu.run_for(200);
    assert_eq!((mcu.get(INTFLAGS), mcu.get(COMMAND)), (0, 0));
}

/// Section 30.5.7: the pins, the DACs, the reference and GND.
#[test]
fn the_inputs_are_those_of_each_adc() {
    let mut mcu = bench();
    mcu.put(VREF_CTRLA, 2 << 4 | 2).unwrap();
    mcu.put(VREF_CTRLC, 1 << 4).unwrap();
    mcu.put(VREF_CTRLB, 0b01_0010).unwrap();
    set(&mut mcu, &[(DAC0_DATA, 128), (DAC0_CTRLA, 1)]);
    set(&mut mcu, &[(ADC1 + CTRLC, VDD), (ADC1 + CTRLA, ENABLE)]);
    for (pin, input) in [("PA5", 1.0), ("PA7", 3.0), ("PB1", 3.5), ("PB0", 4.0)] {
        mcu.pin(pin, volts(input));
    }
    mcu.run_for(100);
    // DAC0 has half of 2.5 V. ADC1's reference is 1.1 V.
    let first = [(1, 409), (5, 204), (7, 614), (10, 716), (11, 819), (0x1C, 256), (0x1D, 512)];
    let second = [(1, 204), (3, 614), (0x1C, 256), (0x1D, 225), (0x1F, 0)];
    for (adc, inputs) in [(0, &first[..]), (ADC1, &second)] {
        for &(muxpos, code) in inputs {
            mcu.put(adc + MUXPOS, muxpos).unwrap();
            assert_eq!(convert(&mut mcu, adc).1, code, "MUXPOS {muxpos:#x} at {adc:#x}");
        }
    }
}

/// Section 30.5.7: DAC1 and DAC2 are inputs of ADC1.
#[test]
fn the_second_adc_has_the_other_dacs() {
    const DAC1_CTRLA: u32 = 0x6A8;
    const DAC2_CTRLA: u32 = 0x6B0;
    let mut mcu = bench();
    set(&mut mcu, &[(VREF_CTRLC, 2), (0xA3, 2), (DAC1_CTRLA + 1, 64), (DAC2_CTRLA + 1, 192)]);
    set(&mut mcu, &[(DAC1_CTRLA, 1), (DAC2_CTRLA, 1)]);
    set(&mut mcu, &[(ADC1 + CTRLC, VDD), (ADC1 + CTRLA, ENABLE)]);
    mcu.run_for(100);
    for (muxpos, code) in [(0x1E, 128), (0x1B, 384)] {
        mcu.put(ADC1 + MUXPOS, muxpos).unwrap();
        assert_eq!(convert(&mut mcu, ADC1).1, code);
    }
}

/// Section 30.5.3: REFSEL has the internal reference, VDD or VREFA.
#[test]
fn the_reference_is_vrefs_vdd_or_that_of_a_pin() {
    let mut mcu = bench();
    mcu.pin("PA1", volts(1.0));
    mcu.pin("PA5", volts(4.0));
    mcu.put(VREF_CTRLA, 2 << 4).unwrap();
    for (refsel, code) in [(INTERNAL, 409), (VDD, 204), (VREFA, 256)] {
        mcu.put(CTRLC, refsel).unwrap();
        mcu.run_for(100);
        assert_eq!(convert(&mut mcu, 0).1, code);
    }
}

/// Table 36-22: a reference takes 25 us to start, here 84 cycles.
#[test]
fn a_reference_that_is_yet_to_start_is_a_finding() {
    let mut mcu = bench();
    mcu.put(VREF_CTRLA, 2 << 4).unwrap();
    mcu.put(CTRLC, INTERNAL).unwrap();
    mcu.run_for(60);
    assert_eq!(finding(&mut mcu), FindingKind::SetupTime);

    let mut mcu = bench();
    mcu.put(VREF_CTRLA, 2 << 4).unwrap();
    mcu.put(CTRLC, INTERNAL).unwrap();
    mcu.run_for(80);
    // It is only used with the sample.
    assert_eq!(convert(&mut mcu, 0).1, 819);
}

/// Table 36-22: the reference of 4.3 V needs 4.75 V.
#[test]
fn a_supply_too_low_for_the_reference_faults() {
    let mut mcu = bench();
    mcu.volts_set(4.5);
    set(&mut mcu, &[(VREF_CTRLA, 3 << 4), (CTRLC, INTERNAL), (COMMAND, 1)]);
    assert_fault(&mcu.fault(), "ADC0", "VDD is too low for");
}

/// Section 30.5.5: WINCM compares the result with WINLT and WINHT.
#[test]
fn the_window_comparator_flags_the_results_that_wincm_selects() {
    // Below, at the low limit, between, at the high one, and above.
    let codes = [100, 204, 409, 614, 819];
    let modes = [
        (0, [false; 5]),
        (1, [true, false, false, false, false]),
        (2, [false, false, false, false, true]),
        (3, [false, false, true, false, false]),
        (4, [true, false, false, false, true]),
    ];
    let mut mcu = bench();
    put16(&mut mcu, WINLT, 204);
    put16(&mut mcu, WINHT, 614);
    assert_eq!((get16(&mut mcu, WINLT), get16(&mut mcu, WINHT)), (204, 614));
    for (mode, expected) in modes {
        mcu.put(CTRLE, mode).unwrap();
        for (code, expected) in codes.into_iter().zip(expected) {
            mcu.pin("PA1", volts(f64::from(code) * 5.0 / 1024.0 + 0.001));
            mcu.run_for(1);
            mcu.put(COMMAND, 1).unwrap();
            mcu.run_for(CONVERSION);
            let flags = if expected { WCMP | RESRDY } else { RESRDY };
            assert_eq!(mcu.get(INTFLAGS), flags, "{code} in mode {mode}");
            assert_eq!(get16(&mut mcu, RES), code);
        }
    }
}

/// DS80000886C section 2.4.5: a read of RESH clears the flags, and one of RESL
/// does not, unlike section 30.5.11.
#[test]
fn a_read_of_the_high_byte_clears_the_flags() {
    let mut mcu = bench();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(CONVERSION);
    mcu.get(RES);
    assert_eq!(mcu.get(INTFLAGS), RESRDY);
    mcu.get(RES + 1);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// DS40002205A section 30.5.12: the flags are cleared by "reading the Result
/// (ADCn.RES) register", whose low byte comes first.
#[test]
fn without_the_erratum_a_read_of_the_low_byte_clears_the_flags() {
    let mut mcu = without(Erratum::AdcResultHigh);
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(CONVERSION);
    mcu.get(RES);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// Table 30-2: RESRDY and WCOMP have vectors of their own.
#[test]
fn a_result_requests_the_interrupts_of_its_flags() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "jmp main
        .org 4 * 20
        jmp result
        .org 4 * 21
        jmp window
        .org 4 * 30
        result: ldi r20, 1
        lds r16, 0x611
        reti
        window: ldi r21, 1
        ldi r16, 2
        sts 0x60B, r16
        reti
        main: ldi r16, 0x11
        sts 0x602, r16
        ldi r16, 0x1F
        sts 0x606, r16
        ldi r16, 1
        sts 0x604, r16
        sts 0x612, r16
        clr r17
        sts 0x613, r17
        ldi r16, 3
        sts 0x60A, r16
        ldi r16, 1
        sts 0x600, r16
        sts 0x608, r16
        sei
        rjmp .-2"
    ));
    mcu.halt();
    // The first handler's read cleared both flags.
    assert_eq!((mcu.r(20), mcu.r(21)), (1, 0));
    mcu.put(INTCTRL, WCMP).unwrap();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(100);
    assert_eq!(mcu.r(21), 1);
}

/// Section 30.3.2.1: STARTEI has the rising edge of an event start a
/// conversion.
#[test]
fn an_event_starts_a_conversion() {
    for (adc, user, pin) in [(0, ASYNCUSER1, 1), (ADC1, ASYNCUSER12, 0)] {
        let mut mcu = bench();
        mcu.pin("PA2", Low);
        mcu.pin("PA4", volts(2.0));
        mcu.run_for(1);
        // Channel 0 has PA2.
        set(&mut mcu, &[(ASYNCCH0, 0x0C), (user, 3), (adc + MUXPOS, pin)]);
        set(&mut mcu, &[(adc + CTRLC, VDD), (adc + CTRLA, ENABLE)]);
        let start = mcu.cycles();
        mcu.pin_at("PA2", High, start + 10);
        mcu.pin_at("PA2", Low, start + 100);
        mcu.run_for(20);
        assert_eq!(mcu.get(adc + COMMAND), 0);
        mcu.run_for(100);
        mcu.put(adc + EVCTRL, 1).unwrap();
        let start = mcu.cycles();
        mcu.pin_at("PA2", High, start + 10);
        mcu.pin_at("PA2", Low, start + 20);
        mcu.run_for(15);
        assert_eq!(mcu.get(adc + COMMAND), 1);
        mcu.run_to(start + 10 + CONVERSION - 2);
        assert_eq!(mcu.get(adc + INTFLAGS), 0);
        mcu.run_for(4);
        assert_eq!((mcu.get(adc + INTFLAGS), mcu.get(adc + COMMAND)), (RESRDY, 0));
        assert_eq!(get16(&mut mcu, adc + RES), 409);
        mcu.run_for(200);
        assert_eq!(mcu.get(adc + INTFLAGS), 0);
    }
}

/// Section 30.3.2.4: a change of the input during a conversion counts for the
/// next. It may do so for this one within a cycle of CLK_ADC of the start.
#[test]
fn the_input_is_locked_during_a_conversion() {
    let mut mcu = bench();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(8);
    mcu.put(MUXPOS, 0x1F).unwrap();
    mcu.run_for(CONVERSION - 8);
    assert_eq!(get16(&mut mcu, RES), 409);
    assert_eq!(convert(&mut mcu, 0).1, 0);
    mcu.put(COMMAND, 1).unwrap();
    assert_fault(&mcu.put(MUXPOS, 1).unwrap_err(), "ADC0", "within a cycle of CLK_ADC");
}

/// Section 30.5.1: disabling the ADC stops its conversion.
#[test]
fn disabling_the_adc_aborts_its_conversion() {
    let mut mcu = bench();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(20);
    mcu.put(CTRLA, 0).unwrap();
    assert_eq!(mcu.get(COMMAND), 0);
    mcu.run_for(100);
    assert_eq!(mcu.get(INTFLAGS), 0);
    mcu.put(CTRLA, ENABLE).unwrap();
    assert_eq!(convert(&mut mcu, 0), (CONVERSION, 409));
}

/// A second start during a conversion does nothing, as in Microchip's
/// simulator.
#[test]
fn a_start_during_a_conversion_does_nothing() {
    let mut mcu = bench();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(20);
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(CONVERSION - 20);
    assert_eq!((mcu.get(INTFLAGS), mcu.get(COMMAND)), (RESRDY, 0));
}

/// A voltage that nobody knows is a finding, and so is reading what came of it.
#[test]
fn an_unknown_input_is_a_finding() {
    for (drive, expected) in
        [(HighZ, FindingKind::FloatingInput), (Unknown, FindingKind::UnknownInput)]
    {
        let mut mcu = bench();
        mcu.pin("PA1", drive);
        assert_eq!(finding(&mut mcu), expected);
    }
    let mut mcu = bench();
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu.pin("PA1", HighZ);
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(CONVERSION);
    assert!(mcu.read(RES, Size::Byte).is_err());
    let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// Section 30.3.2.2 and table 36-26: CLK_ADC is 50 kHz to 1.5 MHz, or 2 MHz
/// with 8 bits, and 260 kHz with a reference of 0.55 V.
#[test]
fn a_clock_out_of_range_is_a_finding() {
    let clock = FindingKind::ClockFrequency;
    // CLK_PER is 3.33 MHz.
    for (ctrla, ctrlc) in [(ENABLE, 0x10), (ENABLE, 0x16), (ENABLE, 0x02)] {
        let mut mcu = bench();
        set(&mut mcu, &[(CTRLA, ctrla), (CTRLC, ctrlc)]);
        mcu.run_for(100);
        assert_eq!(finding(&mut mcu), clock, "CTRLC {ctrlc:#x}");
    }
    let mut mcu = bench();
    set(&mut mcu, &[(CTRLA, RESSEL | ENABLE), (CTRLC, 0x10), (CALIB, 0)]);
    // An instruction of the program takes two cycles, so 29 are seen as 30.
    assert_eq!(convert(&mut mcu, 0), (30, 102));
    // At 5 MHz, a quarter of that is 1.25 MHz and a half of it 2.5 MHz.
    let mut mcu = bench();
    set(&mut mcu, &[(CLKCTRL_MCLKCTRLB, 3), (CTRLA, RESSEL | ENABLE), (CTRLC, 0x10)]);
    mcu.run_for(5);
    mcu.put(CALIB, 0).unwrap();
    assert_eq!(finding(&mut mcu), clock);
}

/// DS80000886C sections 2.4.3 and 2.4.4: above 1.5 MHz the ADC needs DUTYCYC
/// clear and 2.7 V.
#[test]
fn a_fast_clock_is_an_erratum_without_an_even_duty_cycle_or_at_low_supplies() {
    for (calib, supply) in [(1, 5.0), (0, 2.6)] {
        let mut mcu = bench();
        mcu.pin("PA1", volts(1.0));
        mcu.volts_set(supply);
        set(&mut mcu, &[(CTRLA, RESSEL | ENABLE), (CTRLC, 0x10), (CALIB, calib)]);
        assert_eq!(finding(&mut mcu), FindingKind::Erratum, "{supply} V");
    }
}

/// DS80000886C section 2.4.1.
#[test]
fn a_sample_length_with_a_sample_delay_faults() {
    for ctrld in [1, ASDV] {
        let mut mcu = bench();
        set(&mut mcu, &[(SAMPCTRL, 1), (CTRLD, ctrld), (COMMAND, 1)]);
        assert_fault(&mcu.fault(), "ADC0", "SAMPLEN and SAMPDLY");
    }
}

/// DS40002205A section 30.3.2.3: a sample takes "2 + SAMPDLY + SAMPLEN" cycles
/// of CLK_ADC.
#[test]
fn without_the_erratum_the_sample_length_and_delay_add_up() {
    let mut mcu = without(Erratum::AdcSampleLength);
    set(&mut mcu, &[(SAMPCTRL, 3), (CTRLD, 2)]);
    assert_eq!(convert(&mut mcu, 0).0, CONVERSION + 5 * 4);
}

/// Have an event start a conversion, and disable the ADC during it.
fn disabled_during_an_event(mcu: &mut Bench) -> Result<(), ComponentFault> {
    mcu.pin("PA2", Low);
    mcu.run_for(1);
    set(mcu, &[(ASYNCCH0, 0x0C), (ASYNCUSER1, 3), (EVCTRL, 1)]);
    mcu.pin("PA2", High);
    mcu.run_for(10);
    assert_eq!(mcu.get(COMMAND), 1);
    mcu.put(CTRLA, 0)
}

/// DS80000886C section 2.4.2.
#[test]
fn disabling_the_adc_during_a_conversion_by_an_event_faults() {
    let fault = disabled_during_an_event(&mut bench()).unwrap_err();
    assert_fault(&fault, "ADC0", "an event started");
}

/// The event is over with its conversion: DS80000887C section 2.3.1 has
/// revision C without the erratum.
#[test]
fn without_the_erratum_disabling_the_adc_ends_a_conversion_by_an_event() {
    let mut mcu = without(Erratum::AdcPendingEvent);
    disabled_during_an_event(&mut mcu).unwrap();
    mcu.put(CTRLA, ENABLE).unwrap();
    mcu.run_for(2 * CONVERSION);
    assert_eq!((mcu.get(INTFLAGS), mcu.get(COMMAND)), (0, 0));
}

/// DS80000886C sections 2.4.6 and 2.4.7.
#[test]
fn changing_the_settings_in_free_running_mode_faults() {
    let mut mcu = bench();
    set(&mut mcu, &[(CTRLA, FREERUN | ENABLE), (COMMAND, 1)]);
    mcu.run_for(20);
    for register in [CTRLB, CTRLC, SAMPCTRL, MUXPOS, WINLT, WINHT] {
        assert_fault(&mcu.put(register, 0).unwrap_err(), "ADC0", "in free-running mode");
    }
    assert_fault(&mcu.put(CTRLA, ENABLE).unwrap_err(), "ADC0", "clearing FREERUN");
}

/// DS40002205A section 30.3.2.4.1: "Since the next conversion has already
/// started automatically, the next result will reflect the previous channel
/// selection. The subsequent conversions will reflect the new channel
/// selection." The thresholds have their effect at once.
#[test]
fn without_the_erratum_the_conversion_after_the_next_has_another_input() {
    let mut mcu = without(Erratum::AdcFreeRunning);
    mcu.pin("PA2", volts(4.0));
    set(&mut mcu, &[(CTRLA, FREERUN | ENABLE), (COMMAND, 1)]);
    mcu.run_for(CONVERSION + 4);
    set(&mut mcu, &[(INTFLAGS, 0xFF), (MUXPOS, 2), (CTRLE, 2)]);
    put16(&mut mcu, WINHT, 800);
    for (code, flags) in [(409, RESRDY), (819, WCMP | RESRDY)] {
        mcu.run_for(13 * 4);
        assert_eq!((mcu.get(INTFLAGS), get16(&mut mcu, RES)), (flags, code));
    }
    let fault = mcu.put(CTRLB, 1).unwrap_err();
    assert_fault(&fault, "ADC0", "settings during a conversion");
}

/// The datasheet does not say what else a change does during a conversion.
#[test]
fn changing_other_settings_during_a_conversion_faults() {
    let mut mcu = bench();
    mcu.put(COMMAND, 1).unwrap();
    mcu.run_for(20);
    let writes = [(CTRLA, RESSEL | ENABLE), (CTRLB, 1), (CTRLC, VDD + 1), (CTRLD, 1)];
    for (register, value) in writes.into_iter().chain([(SAMPCTRL, 1), (CALIB, 0)]) {
        let fault = mcu.put(register, value).unwrap_err();
        assert_fault(&fault, "ADC0", "settings during a conversion");
    }
    assert_fault(&mcu.put(COMMAND, 0).unwrap_err(), "ADC0", "a zero written to STCONV");
    // The threshold is only used at the end.
    mcu.put(CTRLE, 1).unwrap();
    put16(&mut mcu, WINLT, 0x3FF);
    mcu.run_for(CONVERSION - 20);
    assert_eq!(mcu.get(INTFLAGS), WCMP | RESRDY);
}

/// What the register descriptions reserve, and what the ADC cannot do.
#[test]
fn reserved_settings_fault() {
    let mut mcu = bench();
    let reserved = [
        (CTRLB, 7, "samples"),
        (CTRLC, 0x30, "reference"),
        (CTRLD, 6 << 5, "delay"),
        (CTRLE, 5, "window"),
    ];
    for (register, value, text) in reserved {
        assert_fault(&mcu.put(register, value).unwrap_err(), "ADC0", text);
    }
    assert_fault(&mcu.put(RES, 0).unwrap_err(), "ADC0", "a write of the ADC's result");
    mcu.put(CTRLA, 0).unwrap();
    assert_fault(&mcu.put(COMMAND, 1).unwrap_err(), "ADC0", "with the ADC disabled");
    // Table 5-1: neither AIN8 nor AIN9 has a pin, and ADC0 has no DAC2.
    let inputs = [(8, "no pin"), (9, "no pin"), (0x10, "reserved input"), (0x1B, "reserved input")];
    for (muxpos, text) in inputs {
        let mut mcu = bench();
        set(&mut mcu, &[(MUXPOS, muxpos), (COMMAND, 1)]);
        assert_fault(&mcu.fault(), "ADC0", text);
    }
}

/// Section 18.5.2: "ADC with external reference requires ADCnREFEN to be zero".
#[test]
fn a_forced_reference_with_vrefa_faults() {
    let mut mcu = bench();
    mcu.pin("PA5", volts(3.0));
    set(&mut mcu, &[(VREF_CTRLB, 2), (CTRLC, VREFA), (COMMAND, 1)]);
    assert_fault(&mcu.fault(), "ADC0", "ADCnREFEN");
}

/// Table 5-1: ADC1 has no VREFA.
#[test]
fn the_second_adc_has_no_reference_pin() {
    let mut mcu = bench();
    set(&mut mcu, &[(ADC1 + MUXPOS, 0x1F), (ADC1 + CTRLC, VREFA), (ADC1 + CTRLA, ENABLE)]);
    mcu.put(ADC1 + COMMAND, 1).unwrap();
    assert_fault(&mcu.fault(), "ADC1", "no such pin");
}

/// A program that starts a conversion of GND, and sleeps in the mode in r17
/// with CTRLA in r18.
const SLEEPS: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "jmp main
    .org 4 * 20
    lds r16, 0x611
    inc r20
    reti
    .org 4 * 30
    main: lds r17, 0x1C
    lds r18, 0x1D
    ldi r16, 0x11
    sts 0x602, r16
    ldi r16, 0x1F
    sts 0x606, r16
    ldi r16, 1
    sts 0x60A, r16
    sts 0x600, r18
    sts 0x608, r16
    sts 0x50, r17
    sei
    sleep
    rjmp .-2"
);

fn sleeper(mode: u8, ctrla: u8) -> Bench {
    let mut mcu = Bench::new(SLEEPS);
    set(&mut mcu, &[(0x1C, mode << 1 | 1), (0x1D, ctrla)]);
    mcu
}

/// Section 30.3.5: the ADC goes on in idle mode, and in standby mode with
/// RUNSTBY, and wakes the chip.
#[test]
fn a_conversion_wakes_the_chip() {
    for (mode, ctrla) in [(0, ENABLE), (1, RUNSTBY | ENABLE)] {
        let mut mcu = sleeper(mode, ctrla);
        mcu.run_for(60);
        assert!(mcu.sleeps());
        mcu.halt();
        assert_eq!(mcu.r(20), 1);
        assert!(!mcu.sleeps());
    }
}

/// Section 30.3.5: "the ongoing conversion is aborted" or its result invalid,
/// so entering such a mode during a conversion faults.
#[test]
fn a_sleep_mode_that_stops_the_adc_during_a_conversion_faults() {
    for (mode, ctrla) in [(1, ENABLE), (2, RUNSTBY | ENABLE)] {
        let mut mcu = sleeper(mode, ctrla);
        assert_fault(&mcu.fault(), "ADC0", "a sleep mode that stops the ADC");
    }
}

/// Section 30.5.1: RUNSTBY has the ADC take events in standby mode.
#[test]
fn an_event_starts_a_conversion_in_standby_mode() {
    for (ctrla, expected) in [(RUNSTBY | ENABLE, 1), (ENABLE, 0)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "rjmp .+2
            nop
            ldi r16, 3
            sts 0x50, r16
            sleep
            rjmp .-2"
        ));
        mcu.pin("PA2", Low);
        set(&mut mcu, &[(ASYNCCH0, 0x0C), (ASYNCUSER1, 3), (EVCTRL, 1)]);
        set(&mut mcu, &[(CTRLC, VDD), (MUXPOS, 0x1F), (CTRLA, ctrla)]);
        mcu.run_for(50);
        assert!(mcu.sleeps());
        mcu.pin("PA2", High);
        mcu.run_for(100);
        assert_eq!(mcu.get(INTFLAGS), expected);
    }
}

/// Section 30.4: every register has its value from before a reset no more.
#[test]
fn a_reset_ends_a_conversion() {
    let mut mcu = bench();
    put16(&mut mcu, WINHT, 5);
    mcu.put(COMMAND, 1).unwrap();
    // RSTCTRL.SWRR.
    mcu.put(0x41, 1).unwrap();
    mcu.run_for(2_000);
    let read = [CTRLA, CTRLC, MUXPOS, COMMAND, INTFLAGS, WINHT, CALIB].map(|addr| mcu.get(addr));
    assert_eq!(read, [0, 0, 0, 0, 0, 0, 1]);
}

// ---- temperature sensor ----

const TEMPSENSE: u8 = 0x1E;
/// VREF.CTRLA for 1.1 V, and CTRLC for it, SAMPCAP and a CLK_ADC of 833 kHz,
/// of which 32 us are 27 cycles.
const INT11V: u8 = 1 << 4;
const SAMPCAP: u8 = 1 << 6;
const INITDLY: u8 = 2 << 5;
const SAMPLEN: u8 = 27;

/// An idle chip at `celsius` whose ADC0 is set up by the steps of section
/// 30.3.2.6, but for what `others` writes after them.
fn thermometer(celsius: f64, others: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(config().temperature(celsius), IDLE);
    mcu.volts_set(3.0);
    mcu.run_for(10);
    set(&mut mcu, &[(VREF_CTRLA, INT11V), (CTRLC, SAMPCAP | INTERNAL), (MUXPOS, TEMPSENSE)]);
    set(&mut mcu, &[(CTRLD, INITDLY), (SAMPCTRL, SAMPLEN)]);
    set(&mut mcu, others);
    mcu.put(CTRLA, ENABLE).unwrap();
    mcu
}

/// The temperature in kelvin that the code of section 30.3.2.6 makes of a
/// result.
fn kelvin(mcu: &mut Bench, reading: u16) -> u32 {
    let (gain, offset) = (mcu.get(0x1120), mcu.get(0x1121) as i8);
    let mut temp = (i32::from(reading) - i32::from(offset)) as u32;
    temp *= u32::from(gain);
    temp += 0x80;
    temp >> 8
}

/// Section 30.3.2.6: the result and the calibration in the signature row give
/// the temperature in kelvin. Table 36-28: the resolution is 0.55 °C.
#[test]
fn the_temperature_sensor_gives_the_temperature_with_its_calibration() {
    for celsius in [-40.0, 0.0, 24.85, 25.0, 85.0, 125.0] {
        let mut mcu = thermometer(celsius, &[]);
        let (_, reading) = convert(&mut mcu, 0);
        let error = f64::from(kelvin(&mut mcu, reading)) - (celsius + 273.15);
        assert!(error.abs() < 0.8, "{celsius}: {error}");
    }
    let mut readings = [20.0, 30.0].map(|celsius| convert(&mut thermometer(celsius, &[]), 0).1);
    readings[1] -= readings[0];
    assert_eq!(readings[1], 18);
}

/// Section 6.10.2.3: TEMPSENSE0 is unsigned, and TEMPSENSE1 is signed.
#[test]
fn the_signature_row_has_the_calibration_of_the_temperature_sensor() {
    let mut mcu = Bench::new(IDLE);
    assert_eq!([0x1120, 0x1121].map(|addr| mcu.get(addr)), [141, 0xFB]);
}

/// Section 30.3.2.6 selects "the internal voltage reference" of 1.1 V, for
/// which the calibration is.
#[test]
fn the_temperature_sensor_against_another_reference_faults() {
    for other in [(CTRLC, SAMPCAP | VDD), (VREF_CTRLA, 0), (VREF_CTRLA, 2 << 4)] {
        let mut mcu = thermometer(25.0, &[other]);
        mcu.sim.allow(FindingKind::ClockFrequency);
        mcu.put(COMMAND, 1).unwrap();
        assert_fault(&mcu.fault(), "ADC0", "against another reference than that of 1.1 V");
    }
}

/// Nobody knows the temperature of a chip whose test gives none.
#[test]
fn the_temperature_sensor_without_a_temperature_faults() {
    let mut mcu = Bench::new(IDLE);
    set(&mut mcu, &[(VREF_CTRLA, INT11V), (CTRLC, INTERNAL), (MUXPOS, TEMPSENSE)]);
    set(&mut mcu, &[(CTRLD, INITDLY), (SAMPCTRL, SAMPLEN), (CTRLA, ENABLE), (COMMAND, 1)]);
    assert_fault(&mcu.fault(), "ADC0", "without a temperature for it to read");
}

/// Section 30.3.2.6: "select SAMPLEN >= 32 us x fCLK_ADC". A sample has two
/// cycles more than that (section 30.3.2.3), so that 25 are enough.
#[test]
fn a_short_sample_of_the_temperature_sensor_is_a_finding() {
    let findings = |samplen| {
        let mut mcu = thermometer(25.0, &[(SAMPCTRL, samplen)]);
        mcu.sim.allow(FindingKind::SetupTime);
        convert(&mut mcu, 0);
        mcu.sim.findings().iter().map(|finding| finding.by).collect::<Vec<_>>()
    };
    assert_eq!(findings(24), ["a sample of the temperature sensor of less than 32 us"]);
    assert_eq!(findings(25), [""; 0]);
}

/// Section 30.3.2.6: selecting the channel "enables the temperature sensor",
/// and INITDLY is to be 32 us or longer. So is a wait by the program.
#[test]
fn a_sample_as_the_temperature_sensor_starts_is_a_finding() {
    let findings = |ctrld, wait| {
        let mut mcu = thermometer(25.0, &[(CTRLD, ctrld)]);
        mcu.sim.allow(FindingKind::SetupTime);
        mcu.run_for(wait);
        convert(&mut mcu, 0);
        mcu.sim.findings().iter().map(|finding| finding.by).collect::<Vec<_>>()
    };
    let by = "a sample of the temperature sensor within 32 us of its start";
    assert!(findings(0, 0).contains(&by));
    assert!(findings(1 << 5, 0).contains(&by));
    assert_eq!(findings(INITDLY, 0), [""; 0]);
    // 32 us are 107 cycles of CLK_PER.
    assert!(findings(0, 90).contains(&by));
    assert!(!findings(0, 110).contains(&by));
}
