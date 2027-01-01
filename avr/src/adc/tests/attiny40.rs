//! The ADC and the analog comparator of the ATtiny40 where they differ from the
//! other chips': chapters 14 and 15 of doc8263B, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny40::{PART, Standalone, device};
use crate::testing::reduced_build_for;

// The registers' addresses in data memory, chapter 22.
const PINA: u16 = 0x00;
const PUEA: u16 = 0x03;
const PINB: u16 = 0x04;
const PUEB: u16 = 0x07;
const PORTCR: u16 = 0x08;
const PCMSK1: u16 = 0x0A;
const GIMSK: u16 = 0x0C;
const DIDR0: u16 = 0x0D;
const ADCL: u16 = 0x0E;
const ADCH: u16 = 0x0F;
const ADMUX: u16 = 0x10;
const ADCSRB: u16 = 0x11;
const ADCSRA: u16 = 0x12;
const ACSRB: u16 = 0x13;
const ACSRA: u16 = 0x14;
const TCCR0B: u16 = 0x18;
const DDRC: u16 = 0x1C;
const PUEC: u16 = 0x1E;
const OCR1B: u16 = 0x21;
const TCCR1A: u16 = 0x24;
const TIFR: u16 = 0x25;
const CLKPSR: u16 = 0x36;
const MCUCR: u16 = 0x3A;
const CCP: u16 = 0x3C;

/// The signature that opens CLKPSR (section 4.8.1).
const SIGNATURE: u8 = 0xD8;

/// REFS of ADMUX (table 15-3).
const V1_1: u8 = 1 << 6;

/// MUX3:0 of the channels without a pin (table 15-4).
const GROUND: u8 = 0b1100;
const INTERNAL: u8 = 0b1101;
const SENSOR: u8 = 0b1110;

/// Bits of ACSRA and of ACSRB (sections 14.2.1 and 14.2.2).
const ACBG: u8 = 1 << 6;
const ACIC: u8 = 1 << 2;
const ACME: u8 = 1 << 2;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of AIN0 and AIN1 (table 10-3), which are ADC1 and ADC2 too.
const AIN0: &str = "PA1";
const AIN1: &str = "PA2";

/// The pin of ADCn (tables 10-3 and 10-7).
fn pin(channel: u8) -> String {
    if channel < 8 { format!("PA{channel}") } else { format!("PB{}", channel - 8) }
}

/// An ATtiny40 with every parameter typical.
fn tiny() -> Board {
    Board::new(device()).skip_start_up().params(Param::Typical)
}

/// A chip of `board` that runs NOPs at 8 MHz, at [`VCC`]. Its findings do not
/// stop it.
fn idle(board: Board) -> Standalone {
    let mut mcu = reduced_build_for(board, |a: &mut Asm| {
        a.ldi(16, SIGNATURE).out(CCP, 16).ldi(16, 0).out(CLKPSR, 16);
        let here = a.here();
        for _ in 0..200 {
            a.nop();
        }
        a.rjmp(here);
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
    run_for(&mut mcu, 20).unwrap();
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

fn hold(mcu: &mut Standalone, pin: &str, volts: f64) -> SourceId {
    let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, volts)
}

fn adc<T>(mcu: &Standalone, read: impl FnOnce(&Regs) -> T) -> T {
    let id = mcu.chip.io.peripherals.find("ADC").unwrap();
    mcu.chip.io.peripherals.typed::<Adc>(id).regs(read)
}

/// Step until ADIF is set, and return the cycles then.
fn until_adif(mcu: &mut Standalone) -> u64 {
    for _ in 0..100_000 {
        if adc(mcu, |regs| regs.adif) {
            return mcu.cycles();
        }
        mcu.step().unwrap();
    }
    panic!("ADIF never set");
}

fn kinds(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

/// The result in ADCH and ADCL.
fn result(mcu: &mut Standalone) -> u16 {
    u16::from(get(mcu, ADCL)) | u16::from(get(mcu, ADCH)) << 8
}

/// The result of a conversion with `admux`, the reference settled, with the
/// pins at `pins`.
fn converted(board: Board, admux: u8, pins: &[(String, f64)]) -> u16 {
    let mut mcu = idle(board);
    for (pin, volts) in pins {
        hold(&mut mcu, pin, *volts);
    }
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
}

/// The fault that a conversion stops the chip with.
fn refused(admux: u8) -> Fault {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    run_for(&mut mcu, 3_000).unwrap_err()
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

/// Table 15-4: MUX3:0 0 to 11 are ADC0 to ADC11, on PA0 to PA7 and PB0 to PB3.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..12 {
        let volts = |n| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..12).map(|n| (pin(n), volts(n))).collect();
        assert_eq!(converted(tiny(), channel, &pins), 256, "ADC{channel}");
    }
}

/// Table 15-4: 0 V and the internal 1.1 V are channels of their own, and 1111
/// is reserved.
#[test]
fn ground_and_the_internal_reference_are_channels_and_the_last_is_reserved() {
    assert_eq!(converted(tiny(), GROUND, &[]), 0);
    assert_eq!(converted(tiny(), INTERNAL, &[]), 225);
    assert_eq!(converted(tiny(), V1_1 | INTERNAL, &[]), 1023);
    let what = "an ADC conversion of a reserved channel (MUX3:0)";
    assert_eq!(refused(0b1111), undefined_in_adc(what));
}

/// Table 15-3: VCC or 1.1 V. Section 15.11: the result is VIN · 1024 / VREF.
#[test]
fn refs_selects_the_reference() {
    let pins = [(pin(1), 0.5505)];
    assert_eq!(converted(tiny(), 1, &pins), 112);
    assert_eq!(converted(tiny(), V1_1 | 1, &pins), 512);
}

/// Table 15-4, note 1: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (V1_1 | GROUND, 7_900, vec![FindingKind::SetupTime]),
        (V1_1 | GROUND, 8_000, vec![]),
        (INTERNAL, 7_900, vec![FindingKind::SetupTime]),
        (INTERNAL, 8_000, vec![]),
        (GROUND, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait}");
    }
}

/// Table 15-2: 235 LSB at -40 °C, 300 at 25 °C and 360 at 85 °C. Section 15.12:
/// "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 235), (25.0, 300), (85.0, 360)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, V1_1 | SENSOR, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(SENSOR), undefined_in_adc(what));
}

/// Table 15-1: the first conversion takes 25 cycles of the ADC's clock and the
/// next ones 13. Section 15.13.1: so does the next one after a change of REFS,
/// but not of MUX.
#[test]
fn the_first_conversion_and_one_after_a_change_of_refs_take_25_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, GROUND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INTERNAL);
    assert_eq!(takes(&mut mcu), 13);
    set(&mut mcu, ADMUX, V1_1 | INTERNAL);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
}

/// Table 15-1: an input is sampled 13.5 cycles after the start of the first
/// conversion, and 1.5 after that of a later one.
#[test]
fn a_conversion_samples_at_the_times_of_table_15_1() {
    for (first, halves) in [(true, 27), (false, 3)] {
        let sampled = |later: u64| {
            let mut mcu = idle(tiny());
            let source = hold(&mut mcu, "PA0", 1.25);
            if !first {
                takes(&mut mcu);
            }
            let cycle = mcu.cycles();
            set(&mut mcu, ADCSRA, START | ADIF);
            let start = adc(&mcu, |regs| regs.edge_from(cycle));
            let sample = start + halves * ADC_CYCLE / 2;
            while mcu.cycles() < sample + later - 4 {
                mcu.step().unwrap();
            }
            mcu.sim.source_set(source, 3.75);
            until_adif(&mut mcu);
            result(&mut mcu)
        };
        assert_eq!([sampled(0), sampled(8)], [768, 256], "first: {first}");
    }
}

/// Sections 15.13.1, 15.13.4 and 15.13.5: the bits that the registers have.
/// ADLAR of ADCSRB left adjusts the result "immediately".
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    // The bits for the touch hardware are in the next test.
    for (register, written, kept) in
        [(ADMUX, 0b1100_1111, 0b0100_1111), (ADCSRB, 0b0011_1111, 0b1111), (DIDR0, 0xFF, 0xFF)]
    {
        set(&mut mcu, register, written);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA4", 3.76);
    set(&mut mcu, ADMUX, 4);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, 1 << 3);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Sections 14.2.2, 15.13.1 and 15.13.4: REFEN, ADC0EN, VDEN, VDPD, ACLP, ACCE
/// and ACIRS1:0 are "reserved for QTouch, always write as zero". HSEL's
/// hysteresis is not modelled.
#[test]
fn the_bits_for_the_touch_hardware_and_the_hysteresis_fault() {
    let touch = "the hardware for capacitive touch sensing";
    for (register, bits, what) in [
        (ADMUX, vec![5, 4], touch),
        (ADCSRB, vec![7, 6], touch),
        (ACSRB, vec![5, 3, 1, 0], touch),
        (ACSRB, vec![7], "the analog comparator's hysteresis"),
    ] {
        for bit in bits {
            let mut mcu = idle(tiny());
            let fault = mcu.write(u32::from(register), Size::Byte, 1 << bit).unwrap_err();
            let fault = format!("{fault:?}");
            assert!(fault.contains(what), "{register:#x}, {bit}: {fault}");
        }
    }
    // HLEV does nothing without HSEL, and bit 4 is reserved.
    let mut mcu = idle(tiny());
    set(&mut mcu, ACSRB, 1 << 6 | 1 << 4 | ACME);
    assert_eq!(get(&mut mcu, ACSRB), 1 << 6 | ACME);
}

/// Section 15.13.5: "The corresponding PIN register bit will always read as
/// zero when this bit is set."
#[test]
fn didr0_disables_the_digital_inputs_of_port_a() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEA, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..8 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINA), !(1 << bit), "{bit}");
    }
}

/// Section 15.13.6: ADC8D to ADC11D, bits 4 to 7 of PORTCR, do the same for
/// PB0 to PB3.
#[test]
fn portcr_disables_the_digital_inputs_of_port_b() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEB, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..4 {
        set(&mut mcu, PORTCR, 0x10 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PORTCR), 0x10 << bit);
        assert_eq!(get(&mut mcu, PINB), 0x0F & !(1 << bit), "{bit}");
    }
    set(&mut mcu, PORTCR, 0);
    run_for(&mut mcu, 4).unwrap();
    assert_eq!(get(&mut mcu, PINB), 0x0F);
}

/// Tables 10-8 and 10-9: DIEOV of PB0 to PB3 is PCINTn with PCIE1, so that an
/// enabled pin change interrupt keeps the input on. DIEOE of PB3 in table 10-8
/// is "PCINT11 • PCIE1 • ADC11D", which would leave the input on with ADC11D
/// alone. The other three have a "+" before ADCnD, and so has the model.
#[test]
fn a_pin_change_interrupt_keeps_a_disabled_input_on() {
    for bit in 0..4 {
        let mut mcu = idle(tiny());
        set(&mut mcu, PUEB, 0xFF);
        set(&mut mcu, PORTCR, 0x10 << bit);
        set(&mut mcu, PCMSK1, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB), 0x0F & !(1 << bit), "{bit}");
        set(&mut mcu, GIMSK, 1 << 5);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB), 0x0F, "{bit}");
    }
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA5", 1.25);
    hold(&mut mcu, AIN0, 1.0);
    let ain1 = hold(&mut mcu, AIN1, 2.0);
    // INT0, PC2, and ICP1, PC1, start high.
    set(&mut mcu, PUEC, 1 << 2 | 1 << 1);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, ADMUX, 5);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    mcu.sim.source_set(ain1, 0.5);
    if adts != 0b001 {
        run_for(&mut mcu, 4_000).unwrap();
        assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}: not the comparator");
    }
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 15-6: the analog comparator, INT0, Timer/Counter0's compare match A
/// and overflow, and Timer/Counter1's compare match B, overflow and capture
/// start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer0 = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let timer1 = |mcu: &mut Standalone| set(mcu, TCCR1A, 1);
    // An output, which its port drives low.
    let low = |bit: u8| move |mcu: &mut Standalone| set(mcu, DDRC, 1 << bit);
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "the analog comparator");
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10 << 6)], low(2)), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer0), 256, "Timer/Counter0's compare match A");
    assert_eq!(triggered(0b100, &[], timer0), 256, "Timer/Counter0's overflow");
    assert_eq!(triggered(0b101, &[(OCR1B, 0x10)], timer1), 256, "Timer/Counter1's match B");
    assert_eq!(triggered(0b110, &[], timer1), 256, "Timer/Counter1's overflow");
    // ICES1 clear selects the falling edge.
    assert_eq!(triggered(0b111, &[(TCCR1A, 1 << 6)], low(1)), 256, "Timer/Counter1's capture");
}

// ---- the analog comparator ----

/// ACO with ACSRA, ACSRB, ADCSRA and ADMUX, and the pins as given, and the
/// kinds of the findings.
fn aco(registers: [u8; 4], pins: &[(String, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for (pin, volts) in pins {
        hold(&mut mcu, pin, *volts);
    }
    for (addr, value) in [ACSRA, ACSRB, ADCSRA, ADMUX].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 8_100).unwrap();
    (get(&mut mcu, ACSRA) & ACO != 0, kinds(&mcu))
}

/// Chapter 14: AIN0 is the positive input and AIN1 the negative one.
#[test]
fn the_comparator_compares_ain0_with_ain1() {
    for ([positive, negative], high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
        let pins = [(AIN0.to_owned(), positive), (AIN1.to_owned(), negative)];
        assert_eq!(aco([0; 4], &pins), (high, vec![]));
    }
}

/// Section 14.2.1: ACBG selects the bandgap reference as the positive input.
/// Table 20-4: it has 1.1 V.
#[test]
fn the_bandgap_is_a_positive_input() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        let pins = [(AIN1.to_owned(), volts)];
        assert_eq!(aco([ACBG, 0, 0, 0], &pins), (high, vec![]), "{volts} V");
    }
}

/// Section 8.3.1: "the user must always allow the reference to start up before
/// the output from the Analog Comparator or ADC is used", after ACBG is set,
/// unless the brown-out detector has it on. No table gives the time. The model
/// has the 1 ms of table 15-4, note 1.
#[test]
fn reading_aco_as_the_bandgap_starts_is_a_finding_without_the_brown_out_detector() {
    let findings = |bodlevel| {
        let mut mcu = idle(tiny().fuse("BODLEVEL", bodlevel));
        hold(&mut mcu, AIN1, 1.0);
        set(&mut mcu, ACSRA, ACBG);
        run_for(&mut mcu, 7_900).unwrap();
        get(&mut mcu, ACSRA);
        kinds(&mcu)
    };
    assert_eq!(findings(0b111), [FindingKind::SetupTime]);
    assert_eq!(findings(0b101), []);
}

/// Table 14-1: the ADC's multiplexer selects the negative input with ACME set
/// and, by section 14.2.2, ADEN clear. AIN1 is it otherwise.
#[test]
fn acme_selects_the_adcs_multiplexer_while_the_adc_is_off() {
    // ADC1 is AIN0, and ADC2 is AIN1.
    for channel in [0, 3, 7, 8, 9, 10, 11] {
        for (volts, high) in [(2.0, true), (3.0, false)] {
            // AIN1 and the other channels are on the other side of AIN0.
            let of = |n| match n {
                1 => 2.5,
                n if n == channel => volts,
                _ => 5.0 - volts,
            };
            let pins: Vec<_> = (0..12).map(|n| (pin(n), of(n))).collect();
            for (acsrb, adcsra, expected) in
                [(ACME, 0, high), (ACME, ADEN | BY_64, !high), (0, 0, !high)]
            {
                let result = aco([0, acsrb, adcsra, channel], &pins);
                assert_eq!(result, (expected, vec![]), "ADC{channel}, {acsrb:#x}, {adcsra:#x}");
            }
        }
    }
}

/// Section 14.2.1: ACIC has the comparator capture Timer/Counter1.
#[test]
fn the_comparator_captures_timer_1_with_acic() {
    for (acic, captured) in [(0, false), (ACIC, true)] {
        let mut mcu = idle(tiny());
        hold(&mut mcu, AIN1, 2.0);
        let source = hold(&mut mcu, AIN0, 1.0);
        // ICEN1, and ICES1 for the rising edge of ACO.
        set(&mut mcu, TCCR1A, 1 << 6 | 1 << 4 | 1);
        set(&mut mcu, ACSRA, acic);
        run_for(&mut mcu, 20).unwrap();
        set(&mut mcu, TIFR, 0xFF);
        mcu.sim.source_set(source, 3.0);
        run_for(&mut mcu, 20).unwrap();
        assert_eq!(get(&mut mcu, TIFR) & 1 << 7 != 0, captured, "ACIC {acic}");
    }
}
