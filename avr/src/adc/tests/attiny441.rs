//! The ADC and the two analog comparators of the ATtiny841 where they differ
//! from the other chips': chapters 14 to 16 of doc8495H, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny841::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 27.
const ADCSRB: u16 = 0x24;
const ADCSRA: u16 = 0x25;
const ADCL: u16 = 0x26;
const ADCH: u16 = 0x27;
const ADMUXB: u16 = 0x28;
const ADMUXA: u16 = 0x29;
const ACSR0A: u16 = 0x2A;
const ACSR0B: u16 = 0x2B;
const ACSR1A: u16 = 0x2C;
const ACSR1B: u16 = 0x2D;
const TIFR1: u16 = 0x2E;
const TIFR2: u16 = 0x30;
const PINB: u16 = 0x36;
const PINA: u16 = 0x39;
const DDRB: u16 = 0x37;
const TCCR1B: u16 = 0x4E;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const TIFR0: u16 = 0x58;
const GIFR: u16 = 0x5A;
const DIDR0: u16 = 0x60;
const DIDR1: u16 = 0x61;
const PUEB: u16 = 0x62;
const PUEA: u16 = 0x63;
const TCCR2B: u16 = 0xC9;

/// REFS2:0 of ADMUXB (table 16-4).
const V1_1: u8 = 0b001 << 5;
const V2_2: u8 = 0b010 << 5;
const V4_096: u8 = 0b011 << 5;
const AREF: u8 = 0b100 << 5;
/// With an internal reference, a capacitor on AREF.
const BYPASSED: u8 = 0b100 << 5;

/// MUX5:0 of the channels without a pin (table 16-3).
const SENSOR: u8 = 0b00_1100;
const BANDGAP: u8 = 0b00_1101;
const GND: u8 = 0b00_1110;
const SUPPLY: u8 = 0b00_1111;

/// The bits of ACSRnA (sections 14.1.1 and 15.1.1), and those of ACSRnB that
/// give the comparator the ADC's multiplexer (sections 14.1.2 and 15.1.2).
const ACD: u8 = 1 << 7;
const ACIC: u8 = 1 << 2;
const ACNMUX0: u8 = 1 << 2;
const ACME1: u8 = 1 << 2;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC11 (tables 10-3 and 10-5).
const PINS: [&str; 12] =
    ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB2", "PB3", "PB1", "PB0"];

/// An ATtiny841 at 8 MHz, with every parameter typical and PB3 an I/O pin.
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
        FindingKind::SpeedGrade,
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

/// The result of a conversion with `admuxa` and `admuxb`, the reference
/// settled, with the pins at `pins`.
fn converted(board: Board, admuxa: u8, admuxb: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADMUXA, admuxa);
    set(&mut mcu, ADMUXB, admuxb);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admuxa:#010b}, {admuxb:#010b}");
    result(&mut mcu)
}

/// The fault that a conversion stops the chip with, whose supply is `vcc`.
fn refused_at(vcc: f64, admuxa: u8, admuxb: u8, pins: &[(&str, f64)]) -> Fault {
    let mut mcu = idle(tiny());
    mcu.volts_set(vcc);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADMUXA, admuxa);
    set(&mut mcu, ADMUXB, admuxb);
    set(&mut mcu, ADCSRA, START);
    run_for(&mut mcu, 3_000).unwrap_err()
}

fn refused(admuxa: u8, admuxb: u8, pins: &[(&str, f64)]) -> Fault {
    refused_at(VCC, admuxa, admuxb, pins)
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

/// Table 16-3: MUX5:0 0 to 11 are ADC0 to ADC11. Table 10-5 has ADC10 on PB1
/// and ADC11 on PB0, where the ATDF has them the other way round.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..12 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..12).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, 0, &pins), 256, "ADC{channel}");
    }
}

/// Table 16-3: 1.1 V, 0 V and the supply voltage are channels of their own.
#[test]
fn the_bandgap_0_v_and_the_supply_are_channels() {
    assert_eq!(converted(tiny(), BANDGAP, 0, &[]), 225);
    assert_eq!(converted(tiny(), BANDGAP, V4_096, &[]), 275);
    assert_eq!(converted(tiny(), GND, 0, &[]), 0);
    assert_eq!(converted(tiny(), SUPPLY, V4_096, &[]), 1023);
}

/// Table 16-4: VCC, three internal references, AREF on PA0, and the internal
/// ones with a capacitor on PA0.
#[test]
fn refs_selects_the_reference() {
    let pins = [("PA1", 0.5505)];
    for (refs, code) in [(0, 112), (V1_1, 512), (V2_2, 256), (V4_096, 137)] {
        assert_eq!(converted(tiny(), 1, refs, &pins), code, "{refs:#010b}");
        if refs != 0 {
            assert_eq!(converted(tiny(), 1, BYPASSED | refs, &pins), code, "{refs:#010b}");
        }
    }
    let with_aref = [("PA1", 0.5505), ("PA0", 2.5)];
    assert_eq!(converted(tiny(), 1, AREF, &with_aref), 225);
}

/// Tables 25-5 and 25-17: the reference of 2.2 V is for a VCC from 2.3 V on,
/// and that of 4.096 V for one from 4.2 V.
#[test]
fn the_higher_references_need_a_higher_supply() {
    let what = "the ADC's 2.2 V reference with VCC below 2.3 V, or that of 4.096 V with VCC \
                below 4.2 V (REFS)";
    for (refs, vcc) in [(V2_2, 2.29), (V4_096, 4.19), (BYPASSED | V4_096, 4.19)] {
        assert_eq!(refused_at(vcc, GND, refs, &[]), undefined_in_adc(what));
    }
}

/// Table 16-4: "Connected, with external bypass capacitor connected to pin". A
/// pin that is held at a voltage would fight the reference.
#[test]
fn the_bypassed_reference_faults_on_a_pin_that_is_held() {
    let what =
        "an internal reference of the ADC on a pin that something else holds at a voltage (REFS)";
    for refs in [V1_1, V2_2, V4_096] {
        let fault = refused(GND, BYPASSED | refs, &[("PA0", 1.0)]);
        assert_eq!(fault, undefined_in_adc(what));
    }
}

/// Table 10-4: REFS2 disconnects PA0's port from the pin.
#[test]
fn refs2_takes_pa0_from_its_port() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEA, 1);
    let pa0 = mcu.pad("PA0").unwrap();
    for (refs, level) in [
        (0, Level::High),
        (AREF, Level::Floating),
        (V1_1, Level::High),
        (V4_096, Level::High),
        (BYPASSED | V1_1, Level::Floating),
        (BYPASSED | V4_096, Level::Floating),
        (0, Level::High),
    ] {
        set(&mut mcu, ADMUXB, refs);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(mcu.nets().level(pa0), level, "{refs:#010b}");
    }
}

/// Table 16-3, note 2: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_an_internal_reference_is_a_finding() {
    for (admuxa, refs, wait, findings) in [
        (GND, V1_1, 7_900, vec![FindingKind::SetupTime]),
        (GND, V1_1, 8_000, vec![]),
        (BANDGAP, 0, 7_900, vec![FindingKind::SetupTime]),
        (BANDGAP, 0, 8_000, vec![]),
        (GND, 0, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUXA, admuxa);
        set(&mut mcu, ADMUXB, refs);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admuxa:#010b}, {refs:#010b} after {wait}");
    }
    // From one to another.
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, GND);
    set(&mut mcu, ADMUXB, V1_1);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_000).unwrap();
    set(&mut mcu, ADMUXB, V2_2);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [FindingKind::SetupTime]);
}

/// Table 16-3, from 010000 to 101101: the positive and the negative input of
/// each differential channel. Those from 110000 on swap those from 010000.
const PAIRS: [(u8, usize, usize); 30] = [
    (0b01_0000, 0, 1),
    (0b01_0001, 0, 3),
    (0b01_0010, 1, 2),
    (0b01_0011, 1, 3),
    (0b01_0100, 2, 3),
    (0b01_0101, 3, 4),
    (0b01_0110, 3, 5),
    (0b01_0111, 3, 6),
    (0b01_1000, 3, 7),
    (0b01_1001, 4, 5),
    (0b01_1010, 4, 6),
    (0b01_1011, 4, 7),
    (0b01_1100, 5, 6),
    (0b01_1101, 5, 7),
    (0b01_1110, 6, 7),
    (0b01_1111, 8, 9),
    (0b10_0000, 0, 0),
    (0b10_0001, 1, 1),
    (0b10_0010, 2, 2),
    (0b10_0011, 3, 3),
    (0b10_0100, 4, 4),
    (0b10_0101, 5, 5),
    (0b10_0110, 6, 6),
    (0b10_0111, 7, 7),
    (0b10_1000, 8, 8),
    (0b10_1001, 9, 9),
    (0b10_1010, 10, 8),
    (0b10_1011, 10, 9),
    (0b10_1100, 11, 8),
    (0b10_1101, 11, 9),
];

/// Convert the differential channel `mux` with GSEL1:0 at `gsel`, `positive` a
/// quarter of the reference above `negative` with `gain`, or below.
/// Section 16.11.2: the result is (VPOS - VNEG) · 512 / VREF · GAIN, in two's
/// complement.
fn check_differential(mux: u8, gsel: u8, positive: usize, negative: usize, gain: f64) {
    for (code, expected) in [(128.5, 128), (-128.5, 0x400 - 129)] {
        let volts = 2.5 + code / 512.0 * VCC / gain;
        let pins: Vec<_> = (0..12)
            .map(|n| (PINS[n], if n == positive && n != negative { volts } else { 2.5 }))
            .collect();
        let expected = if positive == negative { 0 } else { expected };
        assert_eq!(converted(tiny(), mux, gsel, &pins), expected, "{mux:#08b}, gain {gain}");
    }
}

/// Tables 16-3 and 16-5: each differential channel has its inputs, and a gain
/// of 1.
#[test]
fn each_differential_channel_has_its_inputs() {
    for (mux, positive, negative) in PAIRS {
        check_differential(mux, 0, positive, negative, 1.0);
        if mux < 0b10_0000 {
            check_differential(mux | 0b10_0000, 0, negative, positive, 1.0);
        }
    }
}

/// Table 16-5: GSEL1:0 select a gain of 1, 20 or 100 for any of them, and 11 is
/// reserved.
#[test]
fn gsel_selects_a_gain_of_1_20_or_100() {
    for (gsel, gain) in [(0, 1.0), (1, 20.0), (2, 100.0)] {
        check_differential(0b01_0000, gsel, 0, 1, gain);
        check_differential(0b10_1100, gsel, 11, 8, gain);
    }
    let pins = PINS.map(|pin| (pin, 2.5));
    let what = "a reserved gain of the ADC (GSEL)";
    assert_eq!(refused(0b01_0000, 3, &pins), undefined_in_adc(what));
    // A single ended channel has no gain.
    assert_eq!(converted(tiny(), 0, 3, &[("PA0", 1.25)]), 256);
}

/// Section 16.11.2: "from 0x200 (-512d) through 0x000 (+0d) to 0x1FF (+511d)".
#[test]
fn a_differential_result_ends_at_the_reference() {
    for (pa1, code) in [(0.0, 0x1FF), (4.0, 0x200)] {
        let pins = [("PA0", 2.0), ("PA1", pa1)];
        assert_eq!(converted(tiny(), 0b01_0000, 1, &pins), code);
    }
}

/// Table 16-3 leaves 101110 and 101111 without inputs.
#[test]
fn the_reserved_channels_fault() {
    for mux in [0b10_1110, 0b10_1111] {
        let what = "an ADC conversion of a reserved channel (MUX5:0)";
        assert_eq!(refused(mux, 0, &[]), undefined_in_adc(what), "{mux:#08b}");
    }
}

/// Table 16-2: 235 LSB at -40 °C, 300 at 25 °C and 360 at 85 °C. Section 16.12:
/// "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 235), (25.0, 300), (85.0, 360)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, SENSOR, V1_1, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    for refs in [0, V2_2, V4_096] {
        assert_eq!(refused(SENSOR, refs, &[]), undefined_in_adc(what));
    }
}

/// Table 16-1: the first conversion takes 26 cycles of the ADC's clock and the
/// next ones 15.
#[test]
fn the_first_conversion_takes_26_cycles_and_the_next_15() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu), takes(&mut mcu)], [26, 15, 15]);
}

/// Table 16-1, note 1: "When gain amplifier is active, also includes the first
/// conversion after a change in channel, reference or gain setting." The
/// differential channels are those with the amplifier.
#[test]
fn a_changed_differential_channel_takes_26_cycles_again() {
    let mut mcu = idle(tiny());
    for pin in PINS {
        hold(&mut mcu, pin, 1.0);
    }
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [26, 15]);
    for (register, value, expected) in [
        (ADMUXA, 0b00_0001, 15),
        (ADMUXB, V1_1, 15),
        (ADMUXA, 0b01_0000, 26),
        (ADMUXB, V1_1 | 1, 26),
        (ADMUXB, V2_2 | 1, 26),
        (ADMUXA, 0b01_0100, 26),
        (ADMUXA, 0b00_0000, 15),
    ] {
        set(&mut mcu, register, value);
        assert_eq!([takes(&mut mcu), takes(&mut mcu)], [expected, 15], "{register:#x}: {value:#x}");
    }
}

/// Table 16-1: the first conversion samples its input 15 cycles after it
/// starts, and the next ones 4.
#[test]
fn a_conversion_samples_after_15_cycles_and_then_4() {
    for (conversions, sampled) in [(0, 15), (1, 4)] {
        for (late, expected) in [(false, 819), (true, 204)] {
            let mut mcu = idle(tiny());
            let source = hold(&mut mcu, "PA1", 1.0);
            set(&mut mcu, ADMUXA, 1);
            for _ in 0..conversions {
                takes(&mut mcu);
            }
            let cycle = mcu.cycles();
            set(&mut mcu, ADCSRA, START | ADIF);
            let sample = adc(&mcu, |regs| regs.edge_from(cycle)) + sampled * ADC_CYCLE;
            let change = if late { sample + 1 } else { sample - 1 };
            while mcu.cycles() < change {
                mcu.step().unwrap();
            }
            mcu.sim.source_set(source, 4.0);
            until_adif(&mut mcu);
            assert_eq!(result(&mut mcu), expected, "after {conversions}, late {late}");
        }
    }
}

/// Sections 16.13.1, 16.13.2 and 16.13.5: the bits that the registers have.
/// ADLAR of ADCSRB left adjusts the result "immediately".
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    for (register, kept) in [(ADMUXA, 0x3F), (ADMUXB, 0b1110_0011), (ADCSRB, 0x0F)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA1", 3.76);
    set(&mut mcu, ADMUXA, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, 1 << 3);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Section 16.13.6: DIDR0 has ADC7D to ADC0D, the pins' own bits of port A.
/// Section 16.13.7: DIDR1 has ADC9D for PB3, ADC8D for PB2, ADC10D for PB1 and
/// ADC11D for PB0.
#[test]
fn didr0_and_didr1_disable_the_digital_inputs_of_the_ports() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEA, 0xFF);
    set(&mut mcu, PUEB, 0x0F);
    run_for(&mut mcu, 4).unwrap();
    for (didr, input, bits) in [(DIDR0, PINA, 8), (DIDR1, PINB, 4)] {
        let all = (0xFF_u16 >> (8 - bits)) as u8;
        for bit in 0..bits {
            set(&mut mcu, didr, 1 << bit);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(get(&mut mcu, input), all & !(1 << bit), "{input:#x}, bit {bit}");
            assert_eq!(get(&mut mcu, didr), 1 << bit);
        }
        set(&mut mcu, didr, 0);
    }
    set(&mut mcu, DIDR1, 0xF0);
    assert_eq!(get(&mut mcu, DIDR1), 0, "bits 7 to 4 read as zero");
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA5", 1.25);
    hold(&mut mcu, "PA1", 1.0);
    let ain01 = hold(&mut mcu, "PA2", 2.0);
    set(&mut mcu, PUEB, 1 << 1);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, GIFR, 0xFF);
    set(&mut mcu, ADMUXA, 5);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    mcu.sim.source_set(ain01, 0.5);
    if adts != 0b001 {
        run_for(&mut mcu, 4_000).unwrap();
        assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}: not the comparator");
    }
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 16-7: analog comparator 0, INT0, Timer/Counter0's compare match A and
/// overflow, and Timer/Counter1's compare match A, overflow and capture start
/// conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer0 = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let timer1 = |mcu: &mut Standalone| set(mcu, TCCR1B, 1);
    // PB1 as an output, which its port drives low.
    let low = |mcu: &mut Standalone| set(mcu, DDRB, 1 << 1);
    // ICP1, PA7, falls, which ICES1 clear selects.
    let capture = |mcu: &mut Standalone| set(mcu, PUEA, 0);
    let pulled = [(PUEA, 1 << 7)];
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "analog comparator 0");
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer0), 256, "Timer/Counter0's compare match A");
    assert_eq!(triggered(0b100, &[], timer0), 256, "Timer/Counter0's overflow");
    assert_eq!(triggered(0b101, &[(0x4A, 0x10)], timer1), 256, "Timer/Counter1's match A");
    assert_eq!(triggered(0b110, &[], timer1), 256, "Timer/Counter1's overflow");
    let with_low = |mcu: &mut Standalone| {
        capture(mcu);
        // PA7 as an output, which its port drives low.
        set(mcu, 0x3A, 1 << 7);
    };
    assert_eq!(triggered(0b111, &pulled, with_low), 256, "Timer/Counter1's capture");
}

/// Table 16-1: an auto triggered conversion takes 15.5 cycles of the ADC's
/// clock, as the trigger resets the prescaler.
#[test]
fn an_auto_triggered_conversion_takes_15_5_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, GND);
    takes(&mut mcu);
    set(&mut mcu, ADCSRB, 0b100);
    set(&mut mcu, TIFR0, 1);
    set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
    set(&mut mcu, TCCR0B, 1);
    while get(&mut mcu, TIFR0) & 1 == 0 {
        mcu.step().unwrap();
    }
    let overflow = mcu.cycles();
    let taken = until_adif(&mut mcu) - overflow;
    let expected = 15 * ADC_CYCLE + ADC_CYCLE / 2;
    assert!((expected..expected + 8).contains(&taken), "{taken}");
}

// ---- the analog comparators ----

/// ACOn of the comparator `n` as ACSRnA reads it, with ACSRnA, ACSRnB, ADCSRA
/// and ADMUXA, and the pins as given, and the kinds of the findings.
fn aco(n: u8, registers: [u8; 4], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    let control = if n == 0 { ACSR0A } else { ACSR1A };
    for (addr, value) in [control, control + 1, ADCSRA, ADMUXA].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, control) & ACO != 0, kinds(&mcu))
}

/// The pins of AINn0 and AINn1 (table 10-3).
const AIN: [[&str; 2]; 2] = [["PA1", "PA2"], ["PA3", "PA4"]];

/// Tables 14-1, 15-2 and 15-5: each comparator has a pair of pins of its own.
#[test]
fn each_comparator_compares_its_own_pins() {
    for n in [0, 1] {
        let [positive, negative] = AIN[usize::from(n)];
        let other = AIN[usize::from(1 - n)];
        for (volts, high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
            let pins = [
                (positive, volts[0]),
                (negative, volts[1]),
                (other[0], volts[1]),
                (other[1], volts[0]),
            ];
            assert_eq!(aco(n, [0; 4], &pins), (high, vec![]), "comparator {n}");
        }
    }
}

/// Table 14-5: ACPMUX2 selects the bandgap reference as the first one's
/// positive input, and table 15-2: ACBG1 as the second one's.
#[test]
fn the_bandgap_is_a_positive_input() {
    for n in [0, 1] {
        let negative = AIN[usize::from(n)][1];
        for (volts, high) in [(1.0, true), (1.2, false)] {
            let result = aco(n, [ACBG, 0, 0, 0], &[(negative, volts)]);
            assert_eq!(result, (high, vec![]), "comparator {n}, {volts} V");
        }
    }
}

/// Table 14-4: ACNMUX 01 has the ADC's multiplexer select the first one's
/// negative input, whether the ADC is enabled or not. Table 15-5: ACME1 does so
/// for the second one only while the ADC is off.
#[test]
fn the_adcs_multiplexer_selects_the_negative_input() {
    for (n, multiplexed) in [(0, ACNMUX0), (1, ACME1)] {
        let [positive, own] = AIN[usize::from(n)];
        for (channel, pin) in (0..).zip(PINS).filter(|(_, pin)| *pin != positive && *pin != own) {
            for (volts, high) in [(2.0, true), (3.0, false)] {
                // The others are on the other side.
                let mut pins = PINS.map(|pin| (pin, 5.0 - volts));
                pins.iter_mut().find(|(other, _)| *other == pin).unwrap().1 = volts;
                pins.iter_mut().find(|(other, _)| *other == positive).unwrap().1 = 2.5;
                let result = |adcsra| aco(n, [0, multiplexed, adcsra, channel], &pins);
                assert_eq!(result(0), (high, vec![]), "ADC{channel} on comparator {n}");
                let enabled = if n == 0 { high } else { !high };
                assert_eq!(result(ADEN | BY_64), (enabled, vec![]), "ADC{channel} with ADEN");
            }
        }
    }
}

/// Section 15.1.1: ACD1 is set after reset, and the second comparator off, so
/// that ACO1 changes nothing. Section 14.1.1 has the first on.
#[test]
fn the_second_comparator_is_off_until_acd1_is_cleared() {
    let mut mcu = idle(tiny());
    let sources = AIN.map(|[positive, negative]| {
        hold(&mut mcu, negative, 2.0);
        hold(&mut mcu, positive, 1.0)
    });
    assert_eq!(get(&mut mcu, ACSR0A) & ACD, 0);
    assert_eq!(get(&mut mcu, ACSR1A), ACD);
    let flags = |mcu: &mut Standalone| [ACSR0A, ACSR1A].map(|acsr| get(mcu, acsr) & ACI != 0);
    let toggle = |mcu: &mut Standalone, volts| {
        for source in sources {
            mcu.sim.source_set(source, volts);
        }
        run_for(mcu, 20).unwrap();
    };
    run_for(&mut mcu, 20).unwrap();
    toggle(&mut mcu, 3.0);
    assert_eq!(flags(&mut mcu), [true, false]);
    set(&mut mcu, ACSR0A, ACI);
    set(&mut mcu, ACSR1A, ACI);
    run_for(&mut mcu, 20).unwrap();
    set(&mut mcu, ACSR1A, ACI);
    toggle(&mut mcu, 1.0);
    assert_eq!(flags(&mut mcu), [true, true]);
}

/// Sections 14.1.1 and 15.1.1: ACIC0 has the first comparator capture
/// Timer/Counter1, and ACIC1 the second one Timer/Counter2.
#[test]
fn each_comparator_captures_a_timer_of_its_own() {
    for (n, acsr) in [(0, ACSR0A), (1, ACSR1A)] {
        for (acic, captured) in [(0, false), (ACIC, true)] {
            let mut mcu = idle(tiny());
            let [positive, negative] = AIN[n];
            hold(&mut mcu, negative, 2.0);
            let source = hold(&mut mcu, positive, 1.0);
            // ICES, for the rising edge of ACOn.
            set(&mut mcu, TCCR1B, 1 << 6 | 1);
            set(&mut mcu, TCCR2B, 1 << 6 | 1);
            set(&mut mcu, acsr, acic);
            run_for(&mut mcu, 20).unwrap();
            for tifr in [TIFR1, TIFR2] {
                set(&mut mcu, tifr, 0xFF);
            }
            mcu.sim.source_set(source, 3.0);
            run_for(&mut mcu, 20).unwrap();
            let flags = [TIFR1, TIFR2].map(|tifr| get(&mut mcu, tifr) & 1 << 5 != 0);
            let expected = [captured && n == 0, captured && n == 1];
            assert_eq!(flags, expected, "comparator {n}, ACIC {acic}");
        }
    }
}

/// Sections 14.1.2 and 15.1.2: the bits that ACSR0B and ACSR1B have. The
/// hysteresis and the output on a pin are not modelled, and tables 14-4 and
/// 14-5 have reserved inputs.
#[test]
fn acsr0b_and_acsr1b_fault_with_what_is_not_modelled() {
    let mut mcu = idle(tiny());
    for (register, written) in [(ACSR0B, 0b0110_0100), (ACSR1B, 0b0110_1111)] {
        set(&mut mcu, register, written);
        assert_eq!(get(&mut mcu, register), 0b0100_0100, "{register:#x}");
        set(&mut mcu, register, 0);
    }
    let mut refused = |register: u16, value: u8, what: &str| {
        let fault = mcu.write(u32::from(register), Size::Byte, value.into()).unwrap_err();
        let fault = format!("{fault:?}");
        assert!(fault.contains(what), "{fault}");
    };
    for register in [ACSR0B, ACSR1B] {
        refused(register, 1 << 7, "the analog comparator's hysteresis (ACSRnB HSELn)");
        refused(register, 1 << 4, "the analog comparator's output on its pin (ACSRnB ACOEn)");
    }
    for reserved in [0b0001, 0b0010, 0b0011, 0b1000, 0b1100] {
        refused(ACSR0B, reserved, "a reserved input of the analog comparator");
    }
}

/// Section 16.13.1: a change of MUX5:0 during a conversion "will not go into
/// effect until the conversion is complete". What the comparator on the
/// multiplexer gets until then is not said.
#[test]
fn a_change_of_the_channel_during_a_conversion_faults_with_a_comparator_on_it() {
    for (acnmux, faults) in [(0, false), (ACNMUX0, true)] {
        let mut mcu = idle(tiny());
        for pin in PINS {
            hold(&mut mcu, pin, 1.0);
        }
        set(&mut mcu, ACSR0B, acnmux);
        set(&mut mcu, ADCSRA, START);
        run_for(&mut mcu, 200).unwrap();
        let written = mcu.write(u32::from(ADMUXA), Size::Byte, 5);
        assert_eq!(written.is_err(), faults, "{written:?}");
        if faults {
            continue;
        }
        until_adif(&mut mcu);
        assert_eq!(get(&mut mcu, ADMUXA), 5);
    }
}
