//! The ADC and the analog comparator of the ATtiny102 and 104: chapters 18 and
//! 19 of doc42505D, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny102;
use crate::attiny104::{PART, Standalone, device};
use crate::testing::reduced_build_for;

// The registers' addresses in data memory, chapter 24.
const DDRA: u16 = 0x01;
const PUEA: u16 = 0x03;
const PINB: u16 = 0x04;
const DDRB: u16 = 0x05;
const PORTB: u16 = 0x06;
const PUEB: u16 = 0x07;
const UCSR0B: u16 = 0x0D;
const PCMSK0: u16 = 0x0F;
const PCMSK1: u16 = 0x10;
const PCICR: u16 = 0x12;
const EIMSK: u16 = 0x13;
const EICRA: u16 = 0x15;
const DIDR0: u16 = 0x17;
const ADCL: u16 = 0x19;
const ADCH: u16 = 0x1A;
const ADMUX: u16 = 0x1B;
const ADCSRB: u16 = 0x1C;
const ADCSRA: u16 = 0x1D;
const ACSRB: u16 = 0x1E;
const ACSRA: u16 = 0x1F;
const OCR0BL: u16 = 0x24;
const TIFR0: u16 = 0x2A;
const TCCR0B: u16 = 0x2D;
const PRR: u16 = 0x35;
const CLKPSR: u16 = 0x36;
const SMCR: u16 = 0x3A;
const CCP: u16 = 0x3C;

/// The signature that opens CLKPSR (section 8.12.1).
const SIGNATURE: u8 = 0xD8;

/// REFS of ADMUX (table 19-3).
const V1_1: u8 = 0b01 << 6;
const V2_2: u8 = 0b10 << 6;
const V4_3: u8 = 0b11 << 6;

/// Bits of ACSRA and of ACSRB (sections 18.4.1 and 18.4.2).
const ACD: u8 = 1 << 7;
const ACBG: u8 = 1 << 6;
const ACIC: u8 = 1 << 2;
const ACOE: u8 = 1 << 1;
const ACPMUX: u8 = 1 << 0;

/// RXEN0 of UCSR0B.
const RXEN: u8 = 1 << 4;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC7 (table 19-2), of which AIN0 and AIN1 share the
/// first two and ACO the last (table 6-1).
const PINS: [&str; 8] = ["PA0", "PA1", "PA5", "PA6", "PB0", "PB1", "PB2", "PB3"];
const AIN0: &str = PINS[0];
const AIN1: &str = PINS[1];
const ACO_PIN: &str = PINS[7];

/// An ATtiny104 with every parameter typical.
fn tiny() -> Board {
    Board::new(device()).skip_start_up().params(Param::Typical)
}

/// An ATtiny102 with every parameter typical.
fn tiny_102() -> Board {
    Board::new(attiny102::device()).skip_start_up().params(Param::Typical)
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
        FindingKind::FloatingInput,
        FindingKind::UndefinedRegister,
        FindingKind::UnknownInput,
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

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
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

/// A chip of `board` that has converted with `admux`, with the pins at `pins`.
fn converting(board: Board, admux: u8, pins: &[(&str, f64)]) -> Standalone {
    let mut mcu = idle(board);
    for (pin, volts) in pins {
        hold(&mut mcu, pin, *volts);
    }
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    mcu
}

/// The result of a conversion of `board` with `admux` and the pins at `pins`.
fn converted(board: Board, admux: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = converting(board, admux, pins);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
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

/// Table 19-2: MUX2:0 are ADC0 to ADC7, on PA0, PA1, PA5, PA6 and PB0 to PB3.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..8 {
        let volts = |n| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..8).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, &pins), 256, "ADC{channel}");
    }
}

/// Table 6-1: the ATtiny102 has no pin for ADC2, ADC3 and ADC4.
#[test]
fn a_channel_without_a_pin_on_the_attiny102_floats() {
    for (channel, pin) in PINS.into_iter().enumerate() {
        let has_pin = !(2..=4).contains(&channel);
        let pins = if has_pin { vec![(pin, 1.25)] } else { vec![] };
        let mut mcu = converting(tiny_102(), channel as u8, &pins);
        if has_pin {
            assert_eq!((kinds(&mcu), result(&mut mcu)), (vec![], 256), "ADC{channel}");
        } else {
            assert_eq!(kinds(&mcu), [FindingKind::FloatingInput], "ADC{channel}");
        }
    }
}

/// Table 19-3: VCC, 1.1 V, 2.2 V or 4.3 V. Section 19.14.1: the result is
/// VIN · 1024 / VREF.
#[test]
fn refs_selects_the_reference() {
    for (refs, code) in [(0, 204), (V1_1, 931), (V2_2, 465), (V4_3, 238)] {
        for board in [tiny(), tiny_102()] {
            assert_eq!(converted(board, refs | 1, &[(AIN1, 1.0005)]), code, "{refs:#010b}");
        }
    }
}

/// The datasheet does not say what becomes of a reference above VCC. Table 22-8
/// has the gain error of that of 4.3 V measured with VCC at 4.0 V.
#[test]
fn a_reference_above_vcc_faults() {
    for (refs, needs) in [(V2_2, 2.2), (V4_3, 4.3)] {
        for (vcc, is_refused) in [(needs - 0.05, true), (needs + 0.05, false)] {
            let mut mcu = idle(tiny());
            mcu.volts_set(vcc);
            hold(&mut mcu, AIN0, 1.0);
            set(&mut mcu, ADMUX, refs);
            set(&mut mcu, ADCSRA, START);
            let what = "an internal reference of the ADC above VCC (REFS)";
            let expected = if is_refused { Err(undefined_in_adc(what)) } else { Ok(()) };
            assert_eq!(run_for(&mut mcu, 2_500), expected, "{refs:#010b} at {vcc} V");
        }
    }
}

/// Table 19-1: the first conversion takes 26 cycles of the ADC's clock and the
/// next ones 15. Its note 1 has the first also after a change of REFS "When
/// gain amplifier is active", which the chip does not have. Section 19.15.2
/// has 25 and 13 cycles for them in the text of ADSC.
#[test]
fn the_first_conversion_takes_26_cycles_and_later_ones_15() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, AIN0, 1.0);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [26, 15]);
    set(&mut mcu, ADMUX, V1_1);
    assert_eq!(takes(&mut mcu), 15);
}

/// Table 19-1: an input is sampled 15 cycles after the start of the first
/// conversion, and 4 after that of a later one.
#[test]
fn a_conversion_samples_at_the_times_of_table_19_1() {
    for (first, cycles) in [(true, 15), (false, 4)] {
        let sampled = |later: u64| {
            let mut mcu = idle(tiny());
            let source = hold(&mut mcu, AIN0, 1.25);
            if !first {
                takes(&mut mcu);
            }
            let cycle = mcu.cycles();
            set(&mut mcu, ADCSRA, START | ADIF);
            let sample = adc(&mcu, |regs| regs.edge_from(cycle)) + cycles * ADC_CYCLE;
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

/// Table 19-1: in free running mode a conversion takes 15 cycles too.
#[test]
fn free_running_mode_converts_every_15_cycles() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, AIN0, 1.0);
    set(&mut mcu, ADCSRA, START | ADATE);
    let mut ends = [0; 3];
    for end in &mut ends {
        *end = until_adif(&mut mcu);
        set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
    }
    assert_eq!([ends[1] - ends[0], ends[2] - ends[1]], [15 * ADC_CYCLE; 2]);
}

/// Table 22-8: the ADC's clock is between 50 and 1000 kHz.
#[test]
fn a_clock_of_the_adc_outside_50_to_1000_khz_is_a_finding() {
    for (adps, clkps, is_finding) in
        [(2, 0, true), (3, 0, false), (7, 0, false), (7, 1, true), (6, 1, false)]
    {
        let mut mcu = idle(tiny());
        hold(&mut mcu, AIN0, 1.0);
        set(&mut mcu, CCP, SIGNATURE);
        set(&mut mcu, CLKPSR, clkps);
        set(&mut mcu, ADCSRA, ADEN | ADSC | adps);
        until_adif(&mut mcu);
        let expected: &[_] = if is_finding { &[FindingKind::ClockFrequency] } else { &[] };
        assert_eq!(kinds(&mcu), expected, "ADPS {adps}, CLKPS {clkps}");
    }
}

/// Sections 19.15.1, 19.15.3, 19.15.6 and 18.4.2: the bits that the registers
/// have.
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    for (register, kept) in
        [(ADMUX, 0b1100_0111), (ADCSRB, 0b1000_0111), (DIDR0, 0xFF), (ACSRB, 0b0000_0011)]
    {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept, "{register:#x}");
        set(&mut mcu, register, 0);
    }
}

/// Section 19.15.3: ADLAR, bit 7 of ADCSRB, left adjusts the result
/// "immediately".
#[test]
fn adlar_left_adjusts_the_result() {
    let mut mcu = converting(tiny(), 3, &[(PINS[3], 3.76)]);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, 1 << 7);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Section 19.15.6: with ADCnD set "The corresponding PIN Register bit will
/// always read as zero".
#[test]
fn didr0_disables_the_digital_inputs_of_the_channels() {
    for bit in 0..8 {
        let mut mcu = idle(tiny());
        // RESET is not an I/O pin.
        set(&mut mcu, PUEA, !(1 << 2));
        set(&mut mcu, PUEB, 0xF);
        run_for(&mut mcu, 4).unwrap();
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        for (channel, pin) in PINS.into_iter().enumerate() {
            let pinx = if pin.starts_with("PA") { 0x00 } else { PINB };
            let of_pin = pin.as_bytes()[2] - b'0';
            let high = get(&mut mcu, pinx) & 1 << of_pin != 0;
            assert_eq!(high, channel != bit, "ADC{bit}D, {pin}");
        }
    }
}

/// Tables 14-4 to 14-10: PCINTn • PCIEn are in DIEOE and DIEOV of a pin, and
/// INT0 ENABLE in those of PB1, so that they keep a disabled input on.
#[test]
fn an_enabled_interrupt_keeps_a_disabled_input_on() {
    for (interrupts, is_high) in [
        (vec![], false),
        (vec![(PCMSK1, 1 << 1)], false),
        (vec![(PCMSK1, 1 << 1), (PCICR, 1 << 1)], true),
        (vec![(EIMSK, 1)], true),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, PUEB, 1 << 1);
        run_for(&mut mcu, 4).unwrap();
        // ADC5D, of PB1.
        set(&mut mcu, DIDR0, 1 << 5);
        for &(register, value) in &interrupts {
            set(&mut mcu, register, value);
        }
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB) & 1 << 1 != 0, is_high, "{interrupts:x?}");
    }
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, PINS[2], 1.25);
    hold(&mut mcu, AIN0, 1.0);
    let ain1 = hold(&mut mcu, AIN1, 2.0);
    // PA7, INT0, PB1, and ICP0, PB2, start high.
    set(&mut mcu, PUEA, 1 << 7);
    set(&mut mcu, PUEB, 1 << 1 | 1 << 2);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, ADMUX, 2);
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

/// Table 19-5: the analog comparator, INT0, Timer/Counter0's compare match A,
/// overflow and compare match B, pin change interrupt 0 and Timer/Counter0's
/// capture start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    // An output, which its port drives low.
    let low = |ddr: u16, bit: u8| move |mcu: &mut Standalone| set(mcu, ddr, 1 << bit);
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "the analog comparator");
    assert_eq!(triggered(0b010, &[(EICRA, 0b10)], low(DDRB, 1)), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer), 256, "compare match A");
    assert_eq!(triggered(0b100, &[], timer), 256, "overflow");
    assert_eq!(triggered(0b101, &[(OCR0BL, 0x10)], timer), 256, "compare match B");
    assert_eq!(triggered(0b110, &[(PCMSK0, 1 << 7)], low(DDRA, 7)), 256, "pin change 0");
    // ICES0 clear selects the falling edge.
    assert_eq!(triggered(0b111, &[], low(DDRB, 2)), 256, "capture");
}

/// Table 19-5 has pin change interrupt request 0 alone.
#[test]
fn a_pin_change_of_port_b_triggers_no_conversion() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, PINS[2], 1.25);
    set(&mut mcu, PUEB, 1);
    set(&mut mcu, PCMSK1, 1);
    set(&mut mcu, ADCSRB, 0b110);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 20).unwrap();
    set(&mut mcu, DDRB, 1);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif));
}

/// Table 19-1: a conversion that a trigger starts takes 15.5 cycles from it.
#[test]
fn a_triggered_conversion_ends_15_5_cycles_after_its_trigger() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, AIN0, 1.0);
    takes(&mut mcu);
    set(&mut mcu, PUEB, 1 << 1);
    set(&mut mcu, EICRA, 0b10);
    run_for(&mut mcu, 8).unwrap();
    set(&mut mcu, ADCSRB, 0b010);
    set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
    run_for(&mut mcu, 100).unwrap();
    set(&mut mcu, DDRB, 1 << 1);
    let from = mcu.cycles();
    let halves = (until_adif(&mut mcu) - from) / (ADC_CYCLE / 2);
    assert_eq!(halves, 31);
}

/// Section 11.5.1, and table 11-1: power-down stops the ADC's clock, while INT0
/// and pin changes are detected.
#[test]
fn power_down_with_a_pin_triggering_the_adc_faults() {
    for adts in [0b010, 0b110] {
        let mut mcu = reduced_build_for(tiny(), |a: &mut Asm| {
            for (register, value) in
                [(ADCSRB, adts), (ADCSRA, ADEN | ADATE | 0b011), (SMCR, 0b0101)]
            {
                a.ldi(16, value).out(register, 16);
            }
            a.sleep().halt();
        });
        assert!(mcu.run(1_000).is_err(), "{adts:#05b}");
    }
}

/// Section 11.6.2: "The ADC must be disabled before shut down."
#[test]
fn shutting_the_enabled_adc_down_faults() {
    for (adcsra, is_refused) in [(0, false), (ADEN, true)] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADCSRA, adcsra);
        let result = mcu.write(u32::from(PRR), Size::Byte, 1 << 1);
        let result = result.and_then(|()| run_for(&mut mcu, 8));
        assert_eq!(result.is_err(), is_refused, "ADCSRA {adcsra:#x}");
    }
}

// ---- the analog comparator ----

/// A chip with ACSRA and ACSRB as given, and the pins, after 20 cycles.
fn comparing([acsra, acsrb]: [u8; 2], pins: &[(&str, f64)]) -> Standalone {
    let mut mcu = idle(tiny());
    for (pin, volts) in pins {
        hold(&mut mcu, pin, *volts);
    }
    set(&mut mcu, ACSRA, acsra);
    set(&mut mcu, ACSRB, acsrb);
    run_for(&mut mcu, 20).unwrap();
    mcu
}

/// ACO of [`comparing`], and the kinds of the findings.
fn aco(registers: [u8; 2], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = comparing(registers, pins);
    (get(&mut mcu, ACSRA) & ACO != 0, kinds(&mcu))
}

/// Section 18.1: AIN0 is the positive input and AIN1 the negative one.
#[test]
fn the_comparator_compares_ain0_with_ain1() {
    for ([positive, negative], high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
        assert_eq!(aco([0; 2], &[(AIN0, positive), (AIN1, negative)]), (high, vec![]));
    }
}

/// Section 18.4.1: the bandgap reference is the positive input "When ACPMUX bit
/// is also set", besides ACBG. Table 22-4: it has 1.1 V.
#[test]
fn acbg_and_acpmux_select_the_bandgap_as_the_positive_input() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        // AIN0 has the comparison the other way round.
        let pins = [(AIN0, if high { 0.5 } else { 3.0 }), (AIN1, volts)];
        assert_eq!(aco([ACBG, ACPMUX], &pins), (high, vec![]), "{volts} V");
        assert_eq!(aco([ACBG, 0], &pins), (!high, vec![]), "{volts} V, without ACPMUX");
    }
}

/// Section 18.3 advises to enable the reference before it is selected. What the
/// positive input is without it is not said.
#[test]
fn reading_aco_with_the_bandgap_selected_and_off_is_a_finding() {
    let (_, findings) = aco([0, ACPMUX], &[(AIN0, 3.0), (AIN1, 2.0)]);
    assert_eq!(findings, [FindingKind::UndefinedRegister]);
}

/// Section 18.4.1: ACIC has the comparator capture Timer/Counter0.
#[test]
fn the_comparator_captures_timer_0_with_acic() {
    for (acic, captured) in [(0, false), (ACIC, true)] {
        let mut mcu = idle(tiny());
        hold(&mut mcu, AIN1, 2.0);
        let source = hold(&mut mcu, AIN0, 1.0);
        // ICES0, for the rising edge of ACO.
        set(&mut mcu, TCCR0B, 1 << 6 | 1);
        set(&mut mcu, ACSRA, acic);
        run_for(&mut mcu, 20).unwrap();
        set(&mut mcu, TIFR0, 0xFF);
        mcu.sim.source_set(source, 3.0);
        run_for(&mut mcu, 20).unwrap();
        assert_eq!(get(&mut mcu, TIFR0) & 1 << 5 != 0, captured, "ACIC {acic}");
    }
}

/// Section 18.4.2: ACOE "connects" ACO to its pin, PB3 by table 6-1. Table
/// 14-9: DDOV and PVOE are ACOE, and PVOV ACO • ACOE. DDOE is "RxEN0 + (RxEN0 •
/// ACOE)", of which the second RxEN0 has likely lost a bar.
#[test]
fn acoe_has_pb3_be_an_output_with_aco() {
    for (ddr, port, rxen) in [(0, 0, 0), (1 << 3, 0, 0), (1 << 3, 1 << 3, 0), (0, 0, RXEN)] {
        let mut mcu = idle(tiny());
        hold(&mut mcu, AIN1, 2.0);
        let source = hold(&mut mcu, AIN0, 1.0);
        set(&mut mcu, PORTB, port);
        set(&mut mcu, DDRB, ddr);
        set(&mut mcu, UCSR0B, rxen);
        set(&mut mcu, ACSRB, ACOE);
        for (volts, expected) in [(1.0, Level::Low), (3.0, Level::High), (1.0, Level::Low)] {
            mcu.sim.source_set(source, volts);
            run_for(&mut mcu, 20).unwrap();
            let high = get(&mut mcu, ACSRA) & ACO != 0;
            assert_eq!(high, expected == Level::High);
            assert_eq!(level(&mcu, ACO_PIN), expected, "DDRB {ddr:#x}, PORTB {port:#x}, {rxen:#x}");
        }
        set(&mut mcu, ACSRB, 0);
        run_for(&mut mcu, 4).unwrap();
        let expected = match (ddr, port) {
            (0, _) => Level::Floating,
            (_, 0) => Level::Low,
            _ => Level::High,
        };
        assert_eq!(level(&mcu, ACO_PIN), expected, "without ACOE");
    }
}

/// Table 14-9: PUOE is ACOE and PUOV 0.
#[test]
fn acoe_disables_the_pull_up_of_pb3() {
    let mut mcu = comparing([0, ACOE], &[(AIN0, 1.0), (AIN1, 2.0)]);
    set(&mut mcu, PUEB, 1 << 3);
    run_for(&mut mcu, 4).unwrap();
    assert_eq!(level(&mcu, ACO_PIN), Level::Low);
}

/// Section 18.4.2 has ACOE put out ACO, which is undefined with an input that
/// floats or without one, and low with the comparator off.
#[test]
fn an_output_that_nobody_knows_has_no_level() {
    for (registers, ain0, expected) in [
        ([0, ACOE], Some(3.0), Level::High),
        ([0, ACOE], None, Level::Unknown),
        ([0, ACOE | ACPMUX], Some(3.0), Level::Unknown),
        ([ACD, ACOE], Some(3.0), Level::Low),
    ] {
        let mut pins = vec![(AIN1, 2.0)];
        pins.extend(ain0.map(|volts| (AIN0, volts)));
        let mcu = comparing(registers, &pins);
        assert_eq!(level(&mcu, ACO_PIN), expected, "{registers:x?}, {ain0:?}");
    }
}
