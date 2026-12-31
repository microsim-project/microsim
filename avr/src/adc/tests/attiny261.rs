//! The ADC and the analog comparator of the ATtiny861A where they differ from
//! the ATtiny85's: chapters 14 and 15 of doc8197C, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny861a::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 21.
const DIDR0: u16 = 0x21;
const DIDR1: u16 = 0x22;
const ADCSRB: u16 = 0x23;
const ADCL: u16 = 0x24;
const ADCH: u16 = 0x25;
const ADCSRA: u16 = 0x26;
const ADMUX: u16 = 0x27;
const ACSRA: u16 = 0x28;
const ACSRB: u16 = 0x29;
const OCR0B: u16 = 0x32;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const PINA: u16 = 0x39;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const WDTCR: u16 = 0x41;
const PCMSK0: u16 = 0x43;
const TCCR1B: u16 = 0x4F;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;

/// ADMUX's REFS1:0, and REFS2 of ADCSRB (table 15-4).
const VCC_REF: u8 = 0;
const AREF: u8 = 1 << 6;
const INT: u8 = 1 << 7;
const INT_BYPASSED: u8 = 1 << 7 | 1 << 6;
const REFS2: u8 = 1 << 4;

/// MUX4:0 for the 1.1 V reference and 0 V, and for the temperature sensor with
/// MUX5 of ADCSRB (table 15-5).
const V1_1: u8 = 0b1_1110;
const GND: u8 = 0b1_1111;
const SENSOR: u8 = 0b1_1111;
const MUX5: u8 = 1 << 3;

const BIN: u8 = 1 << 7;
const GSEL: u8 = 1 << 6;

/// ACSRA's ACME, section 14.2.1.
const ACME: u8 = 1 << 2;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC10 (table 15-5).
const PINS: [&str; 11] =
    ["PA0", "PA1", "PA2", "PA4", "PA5", "PA6", "PA7", "PB4", "PB5", "PB6", "PB7"];

/// The pins of AIN0 to AIN2 of table 10-3, and the ATtiny861's ATDF. Figure 1-1
/// has AIN0 on PA6 and AIN1 on PA7.
const AIN: [&str; 3] = ["PA7", "PA6", "PA5"];

/// An ATtiny861A at 8 MHz, with every parameter typical and PB7 an I/O pin.
fn tiny() -> Board {
    Board::new(device())
        .unprogram("CKDIV8")
        .program("RSTDISBL")
        .skip_start_up()
        .params(Param::Typical)
}

/// A chip of `board` that runs NOPs, at [`VCC`]. Its findings do not stop it.
fn idle(board: Board) -> Standalone {
    let mut mcu = build_for(board, |a: &mut Asm| {
        for _ in 0..1000 {
            a.nop();
        }
        a.rjmp(0);
    });
    mcu.volts_set(VCC);
    for kind in [
        FindingKind::ClockFrequency,
        FindingKind::SetupTime,
        FindingKind::FloatingInput,
        FindingKind::UndefinedRegister,
    ] {
        mcu.sim.allow(kind);
    }
    mcu
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

fn run_for(mcu: &mut Standalone, cycles: u64) -> Result<(), Fault> {
    let end = mcu.cycles() + cycles;
    while mcu.cycles() < end {
        mcu.step()?;
    }
    Ok(())
}

/// The result in ADCH and ADCL.
fn result(mcu: &mut Standalone) -> u16 {
    u16::from(get(mcu, ADCL)) | u16::from(get(mcu, ADCH)) << 8
}

/// The result of a conversion with `admux` and `adcsrb`, the reference settled,
/// with the pins at `pins`.
fn converted(board: Board, admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADCSRB, adcsrb);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}, {adcsrb:#010b}");
    result(&mut mcu)
}

/// The fault that a conversion stops the chip with, whose supply is `vcc`.
fn refused_at(vcc: f64, admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> Fault {
    let mut mcu = idle(tiny());
    mcu.volts_set(vcc);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADCSRB, adcsrb);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    run_for(&mut mcu, 3_000).unwrap_err()
}

fn refused(admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> Fault {
    refused_at(VCC, admux, adcsrb, pins)
}

fn undefined_in_adc(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("ADC", PeripheralFault::Undefined { what }))
}

/// How many cycles of the ADC's clock a conversion takes that is asked for
/// now, from its start to [`SEEN_AFTER`] before the CPU sees it end.
fn takes(mcu: &mut Standalone) -> u64 {
    let cycle = mcu.cycles();
    set(mcu, ADCSRA, START | ADIF);
    let start = adc(mcu, |regs| regs.edge_from(cycle));
    (until_adif(mcu) - SEEN_AFTER - start) / ADC_CYCLE
}

/// Table 15-5: MUX5:0 0 to 10 are ADC0 to ADC10, on PA0 to PA2 and PA4 to PB7.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..11 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..11).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, 0, &pins), 256, "ADC{channel}");
    }
}

/// Table 15-5: 1.1 V and 0 V are channels of their own.
#[test]
fn the_internal_reference_and_0_v_are_channels() {
    assert_eq!(converted(tiny(), V1_1, 0, &[]), 225);
    assert_eq!(converted(tiny(), INT | V1_1, REFS2, &[]), 440);
    assert_eq!(converted(tiny(), GND, 0, &[]), 0);
}

/// Table 15-4: VCC, AREF on PA3, 1.1 V, 2.56 V, and 2.56 V with a capacitor on
/// PA3. REFS2 does not matter to the first two.
#[test]
fn refs_selects_the_reference() {
    let pins = [("PA1", 0.5505)];
    let with_aref = [("PA1", 0.5505), ("PA3", 2.5)];
    for refs2 in [0, REFS2] {
        assert_eq!(converted(tiny(), VCC_REF | 1, refs2, &pins), 112);
        assert_eq!(converted(tiny(), AREF | 1, refs2, &with_aref), 225);
    }
    for (refs, refs2, code) in [(INT, 0, 512), (INT, REFS2, 220), (INT_BYPASSED, REFS2, 220)] {
        assert_eq!(converted(tiny(), refs | 1, refs2, &pins), code, "{refs:#010b}");
    }
    let fault = undefined_in_adc("a reserved reference of the ADC (REFS)");
    assert_eq!(refused(INT_BYPASSED | 1, 0, &pins), fault);
}

/// Table 15-4: "Internal 2.56V voltage reference (VCC > 3.0V)".
#[test]
fn the_2_56_v_reference_needs_3_v() {
    let fault = undefined_in_adc("the ADC's 2.56 V reference with VCC below 3 V (REFS)");
    assert_eq!(refused_at(2.9, INT | GND, REFS2, &[]), fault);
}

/// Table 15-4: with the capacitor, "external voltages may not be applied to the
/// pin!"
#[test]
fn the_bypassed_reference_faults_on_a_pin_that_is_held() {
    let what =
        "an internal reference of the ADC on a pin that something else holds at a voltage (REFS)";
    let fault = refused(INT_BYPASSED | GND, REFS2, &[("PA3", 1.0)]);
    assert_eq!(fault, undefined_in_adc(what));
}

/// Section 10.2.1: "Pullup and output driver are disabled on PA3 when the pin
/// is used as an external reference or internal voltage reference with external
/// capacitor at the AREF pin."
#[test]
fn aref_takes_pa3_from_its_port() {
    for ddr in [1 << 3, 0] {
        let mut mcu = idle(tiny());
        set(&mut mcu, PORTA, 1 << 3);
        set(&mut mcu, DDRA, ddr);
        let pa3 = mcu.pad("PA3").unwrap();
        for (refs, refs2, level) in [
            (VCC_REF, 0, Level::High),
            (AREF, 0, Level::Floating),
            (INT, 0, Level::High),
            (INT, REFS2, Level::High),
            (INT_BYPASSED, REFS2, Level::Floating),
        ] {
            set(&mut mcu, ADCSRB, refs2);
            set(&mut mcu, ADMUX, refs);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(mcu.nets().level(pa3), level, "{refs:#010b}, {refs2:#010b}");
        }
        // REFS2 alone, in ADCSRB.
        set(&mut mcu, ADMUX, VCC_REF);
        set(&mut mcu, ADCSRB, 0);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(mcu.nets().level(pa3), Level::High);
    }
}

/// Section 15.13.3: when REFS "are changed, the next conversion will take 25
/// ADC clock cycles". REFS2 is one of them, in ADCSRB.
#[test]
fn the_conversion_after_a_change_of_refs_takes_25_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INT | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADCSRB, REFS2);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INT | V1_1);
    assert_eq!(takes(&mut mcu), 13, "MUX4:0 alone");
}

/// Table 15-5, note 1: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_an_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (INT | GND, 7_900, vec![FindingKind::SetupTime]),
        (INT | GND, 8_000, vec![]),
        (V1_1, 7_900, vec![FindingKind::SetupTime]),
        (V1_1, 8_000, vec![]),
        (GND, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait}");
    }
    // From one to the other, by REFS2 in ADCSRB.
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, INT | GND);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_000).unwrap();
    set(&mut mcu, ADCSRB, REFS2);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [FindingKind::SetupTime]);
}

/// Table 15-5, from 001011 to 011101: the inputs and the gain of each channel.
const PAIRS: [(u8, usize, usize, f64); 19] = [
    (0b001011, 0, 1, 20.0),
    (0b001100, 0, 1, 1.0),
    (0b001101, 1, 1, 20.0),
    (0b001110, 2, 1, 20.0),
    (0b001111, 2, 1, 1.0),
    (0b010000, 2, 3, 1.0),
    (0b010001, 3, 3, 20.0),
    (0b010010, 4, 3, 20.0),
    (0b010011, 4, 3, 1.0),
    (0b010100, 4, 5, 20.0),
    (0b010101, 4, 5, 1.0),
    (0b010110, 5, 5, 20.0),
    (0b010111, 6, 5, 20.0),
    (0b011000, 6, 5, 1.0),
    (0b011001, 8, 9, 20.0),
    (0b011010, 8, 9, 1.0),
    (0b011011, 9, 9, 20.0),
    (0b011100, 10, 9, 20.0),
    (0b011101, 10, 9, 1.0),
];

/// Table 15-5, from 100000 to 111110: likewise, with the gain while GSEL is
/// clear, and while it is set.
const GSEL_PAIRS: [(u8, usize, usize, f64, f64); 31] = [
    (0b100000, 0, 1, 20.0, 32.0),
    (0b100001, 0, 1, 1.0, 8.0),
    (0b100010, 1, 0, 20.0, 32.0),
    (0b100011, 1, 0, 1.0, 8.0),
    (0b100100, 1, 2, 20.0, 32.0),
    (0b100101, 1, 2, 1.0, 8.0),
    (0b100110, 2, 1, 20.0, 32.0),
    (0b100111, 2, 1, 1.0, 8.0),
    (0b101000, 2, 0, 20.0, 32.0),
    (0b101001, 2, 0, 1.0, 8.0),
    (0b101010, 0, 2, 20.0, 32.0),
    (0b101011, 0, 2, 1.0, 8.0),
    (0b101100, 4, 5, 20.0, 32.0),
    (0b101101, 4, 5, 1.0, 8.0),
    (0b101110, 5, 4, 20.0, 32.0),
    (0b101111, 5, 4, 1.0, 8.0),
    (0b110000, 5, 6, 20.0, 32.0),
    (0b110001, 5, 6, 1.0, 8.0),
    (0b110010, 6, 5, 20.0, 32.0),
    (0b110011, 6, 5, 1.0, 8.0),
    (0b110100, 6, 4, 20.0, 32.0),
    (0b110101, 6, 4, 1.0, 8.0),
    (0b110110, 4, 6, 20.0, 32.0),
    (0b110111, 4, 6, 1.0, 8.0),
    (0b111000, 0, 0, 20.0, 32.0),
    (0b111001, 0, 0, 1.0, 8.0),
    (0b111010, 1, 1, 20.0, 32.0),
    (0b111011, 2, 2, 20.0, 32.0),
    (0b111100, 4, 4, 20.0, 32.0),
    (0b111101, 5, 5, 20.0, 32.0),
    (0b111110, 6, 6, 20.0, 32.0),
];

/// Check that `mux` with `gsel` converts the difference of two channels at
/// `gain`, in the bipolar mode.
///
/// Section 15.11.3: the result is (VPOS - VNEG) · 512 / VREF · GAIN, in two's
/// complement.
fn check_differential(mux: u8, gsel: u8, positive: usize, negative: usize, gain: f64) {
    // No two pairs have the same difference, and none exceeds VCC.
    const MARKS: [u8; 11] = [0, 1, 4, 13, 28, 33, 47, 54, 64, 70, 72];
    let volts = |n: usize| 0.2 + f64::from(MARKS[n]) * 0.063 / gain;
    let pins: Vec<_> = (0..11).map(|n| (PINS[n], volts(n))).collect();
    let code = (volts(positive) - volts(negative)) * gain * 512.0 / VCC;
    let code = code.floor() as i16 as u16 & 0x3FF;
    let mux5 = if mux & 1 << 5 != 0 { MUX5 } else { 0 };
    let result = converted(tiny(), mux & 0b1_1111, BIN | gsel | mux5, &pins);
    assert_eq!(result, code, "{mux:#08b}, GSEL {gsel:#04x}");
}

#[test]
fn each_differential_channel_has_its_inputs_and_gain() {
    for (mux, positive, negative, gain) in PAIRS {
        check_differential(mux, 0, positive, negative, gain);
    }
}

/// Section 15.13.4: GSEL "selects the 32x gain instead of the 20x gain and the
/// 8x gain instead of the 1x gain".
#[test]
fn gsel_selects_the_gains_of_8_and_32() {
    for (mux, positive, negative, clear, set) in GSEL_PAIRS {
        check_differential(mux, 0, positive, negative, clear);
        check_differential(mux, GSEL, positive, negative, set);
    }
}

/// Table 15-5 gives the channels below 100000 gains of 1 and 20 alone, where
/// section 15.13.4 has GSEL change any.
#[test]
fn gsel_faults_with_a_channel_that_has_no_gain_for_it() {
    let what = "an ADC conversion with GSEL set of a channel whose table has no gain of 8 or 32 \
                (ADCSRB GSEL, MUX5:0 below 0x20)";
    let pins: Vec<_> = PINS.map(|pin| (pin, 2.0)).into();
    for (mux, ..) in PAIRS {
        assert_eq!(refused(mux, BIN | GSEL, &pins), undefined_in_adc(what), "{mux:#08b}");
    }
    // A single ended channel has no gain to select.
    assert_eq!(converted(tiny(), 0, GSEL, &[("PA0", 1.25)]), 256);
}

/// Section 15.11.2: without BIN the result is (VPOS - VNEG) · 1024 / VREF ·
/// GAIN, "from 0x000 (0d) to 0x3FF (+1023d)".
#[test]
fn a_unipolar_differential_result_is_in_1024ths_of_the_reference() {
    for (pa0, mux, code) in
        [(3.25, 0b0_1100, 256), (2.0625, 0b0_1011, 256), (3.0, 0b0_1011, 1023), (2.0, 0b0_1100, 0)]
    {
        let pins = [("PA0", pa0), ("PA1", 2.0)];
        assert_eq!(converted(tiny(), mux, 0, &pins), code, "{pa0} V, {mux:#08b}");
    }
}

/// Section 15.11.3: "from 0x200 (-512d) through 0x000 (+0d) to 0x1FF (+511d)".
#[test]
fn a_bipolar_result_ends_at_the_reference() {
    for (pa1, code) in [(0.0, 0x1FF), (4.0, 0x200)] {
        let pins = [("PA0", 2.0), ("PA1", pa1)];
        assert_eq!(converted(tiny(), 0b0_1011, BIN, &pins), code);
    }
}

/// A negative difference in the unipolar mode is "saturated to zero" by section
/// 15.11.2, and "saturated to the voltage reference" by section 15.13.4.
#[test]
fn a_negative_difference_without_bin_faults() {
    let what = "a differential ADC conversion of a negative voltage in unipolar mode (ADCSRB BIN)";
    let fault = refused(0b0_1100, 0, &[("PA0", 1.0), ("PA1", 2.0)]);
    assert_eq!(fault, undefined_in_adc(what));
}

/// Table 15-2: 230 LSB at -40 °C, 300 at 25 °C and 370 at 85 °C. Section 15.12:
/// "The internal 1.1V voltage reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 230), (25.0, 300), (85.0, 370)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, INT | SENSOR, MUX5, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    for (refs, refs2) in [(VCC_REF, 0), (INT, REFS2)] {
        assert_eq!(refused(refs | SENSOR, refs2 | MUX5, &[]), undefined_in_adc(what));
    }
}

/// Section 15.13.3: ADLAR is bit 5 of ADMUX, and all its bits are R/W. Section
/// 15.13.4: bit 5 of ADCSRB "will always read zero".
#[test]
fn admux_has_adlar_and_adcsrb_a_reserved_bit() {
    let mut mcu = idle(tiny());
    for (register, kept) in [(ADMUX, 0xFF), (ADCSRB, 0b1101_1111)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA1", 3.76);
    set(&mut mcu, ADMUX, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADMUX, 1 << 5 | 1);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Section 15.13.5: DIDR0 has ADC6D to ADC3D, AREFD and ADC2D to ADC0D, which
/// are the pins' own bits of port A.
#[test]
fn didr0_disables_the_digital_inputs_of_port_a() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTA, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..8 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINA), !(1 << bit));
        assert_eq!(get(&mut mcu, DIDR0), 1 << bit);
    }
}

/// Section 15.13.6: DIDR1 has ADC10D to ADC7D in bits 7 to 4, for PB7 to PB4.
#[test]
fn didr1_disables_the_digital_inputs_of_the_upper_half_of_port_b() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 4..8 {
        set(&mut mcu, DIDR1, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB), !(1 << bit));
        assert_eq!(get(&mut mcu, DIDR1), 1 << bit);
    }
    set(&mut mcu, DIDR1, 0x0F);
    assert_eq!(get(&mut mcu, DIDR1), 0, "bits 3 to 0 are read only");
}

/// Section 15.13.5 has a disabled input "always read as zero", and the tables
/// of section 10.2 have ADCnD be DIEOV, which enables it if the pin change
/// interrupt does DIEOE.
#[test]
fn a_pin_change_interrupt_on_a_disabled_input_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTA, 1);
    set(&mut mcu, DIDR0, 1);
    set(&mut mcu, PCMSK0, 1);
    let fault = mcu.write(u32::from(GIMSK), Size::Byte, 1 << 5).unwrap_err();
    let fault = format!("{fault:?}");
    assert!(fault.contains("on a pin whose digital input is disabled (DIDRn)"), "{fault}");
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 1.25);
    set(&mut mcu, PORTB, 1 << 6);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, GIFR, 0xFF);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 15-6: INT0, Timer/Counter0's compare match A, overflow and compare
/// match B, Timer/Counter1's overflow and the watchdog start conversions.
/// Section 15.4: they do so with their interrupts disabled.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer0 = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let timer1 = |mcu: &mut Standalone| set(mcu, TCCR1B, 1);
    // PB6 as an output, which its port drives low.
    let low = |mcu: &mut Standalone| {
        set(mcu, PORTB, 0);
        set(mcu, DDRB, 1 << 6);
    };
    // WDIE, for the interrupt mode, in which a time-out sets WDIF: after 16 ms,
    // or 128,000 cycles.
    let watchdog = |mcu: &mut Standalone| {
        set(mcu, WDTCR, 1 << 6);
        run_for(mcu, 125_000).unwrap();
        assert!(!adc(mcu, |regs| regs.adif));
    };
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer0), 256, "compare match A");
    assert_eq!(triggered(0b100, &[], timer0), 256, "overflow");
    assert_eq!(triggered(0b101, &[(OCR0B, 0x10)], timer0), 256, "compare match B");
    assert_eq!(triggered(0b110, &[], timer1), 256, "Timer/Counter1's overflow");
    assert_eq!(triggered(0b111, &[], watchdog), 256, "the watchdog");
}

/// A trigger that the watchdog drives, with a sleep mode that stops the ADC's
/// clock, has no defined conversion.
#[test]
fn power_down_with_the_watchdog_as_the_trigger_faults() {
    let mut mcu = build_for(tiny(), |a| {
        a.ldi(16, 0b111).sts(ADCSRB, 16).ldi(16, ADEN | ADATE | BY_64).sts(ADCSRA, 16);
        a.ldi(16, 1 << 5 | 0b10 << 3).sts(MCUCR, 16).sleep().halt();
    });
    let what = "a sleep mode that stops the ADC's clock with the watchdog triggering it (ADTS)";
    assert_eq!(mcu.run(100), Err(undefined_in_adc(what)));
}

// ---- the analog comparator ----

/// ACO as ACSRA reads it, with ACSRA, ACSRB, ADCSRA, ADMUX and ADCSRB, and the
/// pins as given, and the kinds of the findings.
fn aco(registers: [u8; 5], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [ACSRA, ACSRB, ADCSRA, ADMUX, ADCSRB].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSRA) & ACO != 0, kinds(&mcu))
}

/// Table 14-1: with ACME clear, or ADEN set, ACM2:0 select the positive and the
/// negative input from AIN0 to AIN2. The table has ACM 000 alone for ACME and
/// ADEN both set, and section 14.1 has them all.
#[test]
fn acm_selects_both_inputs_of_the_comparator() {
    let table =
        [(0, 0, 1), (1, 0, 2), (2, 1, 0), (3, 1, 2), (4, 2, 0), (5, 2, 1), (6, 2, 1), (7, 2, 1)];
    for (acm, positive, negative) in table {
        let unused = 3 - positive - negative;
        for (volts, high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
            for third in [0.5, 4.5] {
                let pins = [
                    (AIN[positive], volts[0]),
                    (AIN[negative], volts[1]),
                    (AIN[unused], third),
                    ("PA0", if high { 4.5 } else { 0.5 }),
                ];
                for (acsra, adcsra) in [(0, 0), (0, ADEN | BY_64), (ACME, ADEN | BY_64)] {
                    let registers = [acsra, acm, adcsra, 0, 0];
                    assert_eq!(aco(registers, &pins), (high, vec![]), "ACM {acm:#05b}");
                }
            }
        }
    }
}

/// Table 14-1: with ACME set and ADEN clear, MUX5:0 select ADC0 to ADC10 for
/// the negative input, and ACM2:0 the positive one. ACME is in ACSRA (section
/// 14.2.1), though section 14.1 names ADCSRB.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    for (acm, positive) in [(0b000, 0), (0b010, 1), (0b011, 1), (0b100, 2), (0b111, 2)] {
        for (channel, pin) in (0..).zip(PINS).filter(|&(_, pin)| pin != AIN[positive]) {
            for (volts, high) in [(2.0, true), (3.0, false)] {
                let mut pins = PINS.map(|other| (other, 5.0 - volts));
                pins.iter_mut().find(|(other, _)| *other == pin).unwrap().1 = volts;
                pins.iter_mut().find(|(other, _)| *other == AIN[positive]).unwrap().1 = 2.5;
                let registers = [ACME, acm, 0, channel, 0];
                assert_eq!(aco(registers, &pins), (high, vec![]), "ADC{channel}, {acm:#05b}");
            }
        }
    }
}

/// Table 14-1 leaves out ACM 001 with ACME set and ADEN clear, and has no other
/// channels than the pins.
#[test]
fn acme_with_inputs_that_the_table_does_not_have_is_a_finding() {
    let pins = PINS.map(|pin| (pin, 2.0));
    for registers in [
        [ACME, 0b001, 0, 0, 0],
        [ACME, 0, 0, 0b0_1011, 0],
        [ACME, 0, 0, V1_1, 0],
        [ACME, 0, 0, 0, MUX5],
    ] {
        let (_, kinds) = aco(registers, &pins);
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{registers:?}");
    }
}

/// Bit 6 of ADCSRB is GSEL (section 15.13.4), and does not have the ADC's
/// multiplexer select the comparator's input, as ACME does there on the
/// ATtiny85.
#[test]
fn gsel_is_not_acme() {
    let pins = [("PA7", 2.5), ("PA6", 2.0), ("PA0", 4.0)];
    assert_eq!(aco([0, 0, 0, 0, GSEL], &pins), (true, vec![]));
}

/// Section 14.2.1: with ACBG "an internal 1.1V reference voltage replaces the
/// positive input". It is in the place of whichever ACM2:0 select.
#[test]
fn acbg_replaces_the_positive_input() {
    for (acm, negative) in [(0b000, "PA6"), (0b010, "PA7")] {
        for (volts, high) in [(1.0, true), (1.2, false)] {
            let result = aco([ACBG, acm, 0, 0, 0], &[(negative, volts)]);
            assert_eq!(result, (high, vec![]), "{volts} V, {acm:#05b}");
        }
    }
}

/// Section 14.2.2: HLEV and ACM2:0 are R/W, and bits 5 to 3 are read as zero.
/// The hysteresis of HSEL is not modelled.
#[test]
fn acsrb_has_acm_and_hlev_and_hsel_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ACSRB, 0x7F);
    assert_eq!(get(&mut mcu, ACSRB), 0b0100_0111);
    let fault = mcu.write(u32::from(ACSRB), Size::Byte, 1 << 7).unwrap_err();
    let fault = format!("{fault:?}");
    assert!(fault.contains("the analog comparator's hysteresis (ACSRB HSEL)"), "{fault}");
}
