//! The ADC and the analog comparator of the ATtiny13A where they differ from
//! those of the other ATtinys: chapters 13 and 14 of DS40002307A, at 9.6 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny13a::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 20.
const ADCSRB: u16 = 0x23;
const ADCL: u16 = 0x24;
const ADCH: u16 = 0x25;
const ADCSRA: u16 = 0x26;
const ADMUX: u16 = 0x27;
const ACSR: u16 = 0x28;
const DIDR0: u16 = 0x34;
const PCMSK: u16 = 0x35;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const OCR0B: u16 = 0x49;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;

/// ADMUX's REFS0 for the internal reference (table 14-2), and ADLAR.
const INTERNAL: u8 = 1 << 6;
const ADLAR: u8 = 1 << 5;

/// ADPS for clocks of the ADC of 150 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC3 (table 14-3).
const PINS: [&str; 4] = ["PB5", "PB2", "PB4", "PB3"];

/// An ATtiny13A at 9.6 MHz, with every parameter typical and PB5 an I/O pin.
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
        for _ in 0..500 {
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

/// The result of a conversion with `admux`, with the pins at `pins`.
fn converted(admux: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
}

/// How many cycles of the ADC's clock a conversion takes that is asked for
/// now, from its start to [`SEEN_AFTER`] before the CPU sees it end.
fn takes(mcu: &mut Standalone) -> u64 {
    let cycle = mcu.cycles();
    set(mcu, ADCSRA, START | ADIF);
    let start = adc(mcu, |regs| regs.edge_from(cycle));
    (until_adif(mcu) - SEEN_AFTER - start) / ADC_CYCLE
}

/// Table 14-3: MUX1:0 0 to 3 are ADC0 to ADC3, on PB5, PB2, PB4 and PB3.
/// Section 14.11: the result is VIN · 1024 / VREF.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..4 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..4).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(channel as u8, &pins), 256, "ADC{channel}");
    }
}

/// Table 14-2: REFS0 selects VCC or the internal reference, which table 18-8
/// has at 1.1 V.
#[test]
fn refs0_selects_vcc_or_1_1_v() {
    let pins = [("PB2", 0.5505)];
    assert_eq!(converted(1, &pins), 112);
    assert_eq!(converted(INTERNAL | 1, &pins), 512);
}

/// Sections 14.12.1 and 14.12.4: the reserved bits of ADMUX and ADCSRB "will
/// always read as zero". ADLAR is bit 5.
#[test]
fn admux_and_adcsrb_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    for (register, kept) in [(ADMUX, 0b0110_0011), (ADCSRB, 0b0100_0111)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PB2", 3.76);
    set(&mut mcu, ADMUX, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADMUX, ADLAR | 1);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Table 14-1: the first conversion takes 25 cycles and the others 13. Unlike
/// on the ATtiny84A and ATtiny85, so do those after a change of the reference:
/// section 14.6.2 has the first "may be inaccurate" only.
#[test]
fn a_change_of_the_reference_takes_no_longer() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PB5", 1.0);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INTERNAL);
    assert_eq!(takes(&mut mcu), 13);
}

/// Table 14-1: the first conversion samples its input 13.5 cycles after it
/// starts. Section 14.5 has "14.5 ADC clock cycles after the start of an first
/// conversion". The table is what the ATmega2560's datasheet has in both
/// places.
// TODO: measure it on an ATtiny13A.
#[test]
fn the_first_conversion_samples_13_5_cycles_after_it_starts() {
    for (late, expected) in [(false, 819), (true, 204)] {
        let mut mcu = idle(tiny());
        let source = hold(&mut mcu, "PB5", 1.0);
        let cycle = mcu.cycles();
        set(&mut mcu, ADCSRA, START);
        let start = adc(&mcu, |regs| regs.edge_from(cycle));
        let sample = start + 13 * ADC_CYCLE + ADC_CYCLE / 2;
        let change = if late { sample + 1 } else { sample - 1 };
        while mcu.cycles() < change {
            mcu.step().unwrap();
        }
        mcu.sim.source_set(source, 4.0);
        until_adif(&mut mcu);
        assert_eq!(result(&mut mcu), expected, "late {late}");
    }
}

/// Section 14.12.5: AIN0D and AIN1D of DIDR0 are for PB0 and PB1, ADC1D for
/// PB2, ADC3D for PB3, ADC2D for PB4 and ADC0D for PB5: the pins' own bits.
#[test]
fn didr0_disables_the_digital_inputs_of_port_b() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..6 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB), 0x3F & !(1 << bit));
        assert_eq!(get(&mut mcu, DIDR0), 1 << bit);
    }
    set(&mut mcu, DIDR0, 0xC0);
    assert_eq!(get(&mut mcu, DIDR0), 0, "bits 7 and 6 read as zero");
}

/// Section 14.12.5 has a disabled input "always read as zero", and tables 10-4
/// and 10-5 have ADCnD be DIEOV, which enables it if the pin change interrupt
/// does DIEOE.
#[test]
fn a_pin_change_interrupt_on_a_disabled_input_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 1 << 3);
    set(&mut mcu, DIDR0, 1 << 3);
    set(&mut mcu, PCMSK, 1 << 3);
    let fault = mcu.write(u32::from(GIMSK), Size::Byte, 1 << 5).unwrap_err();
    let fault = format!("{fault:?}");
    assert!(fault.contains("on a pin whose digital input is disabled (DIDR0)"), "{fault}");
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PB3", 1.25);
    set(&mut mcu, PORTB, 1 << 1);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, GIFR, 0xFF);
    set(&mut mcu, ADMUX, 3);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 14-5: INT0, Timer/Counter0's compare match A, overflow and compare
/// match B, and the pin change interrupt request start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    // PB1 as an output, which its port drives low.
    let low = |mcu: &mut Standalone| {
        set(mcu, PORTB, 0);
        set(mcu, DDRB, 1 << 1);
    };
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer), 256, "compare match A");
    assert_eq!(triggered(0b100, &[], timer), 256, "overflow");
    assert_eq!(triggered(0b101, &[(OCR0B, 0x10)], timer), 256, "compare match B");
    assert_eq!(triggered(0b110, &[(PCMSK, 1 << 1)], low), 256, "a pin change");
}

/// Table 14-5 has no source 111.
#[test]
fn the_reserved_auto_trigger_source_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADCSRB, 0b111);
    let written = mcu.write(u32::from(ADCSRA), Size::Byte, u32::from(ADEN | ADATE));
    let fault = format!("{:?}", written.unwrap_err());
    assert!(fault.contains("a reserved auto trigger source of the ADC (ADTS)"), "{fault}");
}

/// Table 14-5 has the pin change interrupt as a trigger, which a sleep mode
/// that stops the ADC's clock leaves without a defined conversion.
#[test]
fn power_down_with_a_pin_change_as_the_trigger_faults() {
    let mut mcu = build_for(tiny(), |a| {
        a.ldi(16, 0b110).sts(ADCSRB, 16).ldi(16, ADEN | ADATE | BY_64).sts(ADCSRA, 16);
        a.ldi(16, 1 << 5 | 0b10 << 3).sts(MCUCR, 16).sleep().halt();
    });
    let what = "a sleep mode that stops the ADC's clock with a pin change interrupt triggering it \
                (ADTS)";
    let fault = in_peripheral("ADC", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_u1(PART, fault)));
}

// ---- the analog comparator ----

/// ACO as ACSR reads it, with ADCSRA, ADMUX, ADCSRB and ACSR, and the pins as
/// given.
fn aco([adcsra, admux, adcsrb, acsr]: [u8; 4], pins: &[(&str, f64)]) -> bool {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [(ADCSRA, adcsra), (ADMUX, admux), (ADCSRB, adcsrb), (ACSR, acsr)] {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    assert_eq!(kinds(&mcu), []);
    get(&mut mcu, ACSR) & ACO != 0
}

/// Table 13-1: AIN1, PB1, is the negative input, or with ACME set and ADEN
/// clear one of ADC0 to ADC3, by MUX1:0. AIN0 is PB0.
#[test]
fn the_comparator_takes_ain1_or_a_channel_of_the_adc() {
    for (volts, high) in [(2.0, true), (3.0, false)] {
        assert_eq!(aco([0; 4], &[("PB0", 2.5), ("PB1", volts)]), high);
        for (channel, pin) in (0..).zip(PINS) {
            let pins = [("PB0", 2.5), (pin, volts), ("PB1", 5.0 - volts)];
            assert_eq!(aco([0, channel, ACME, 0], &pins), high, "ADC{channel}");
            let enabled = [ADEN | BY_64, channel, ACME, 0];
            assert_eq!(aco(enabled, &pins), !high, "ADC{channel}, ADEN");
        }
    }
}

/// Section 13.2.2: with ACBG, bit 6 of ACSR, the "fixed internal bandgap
/// reference voltage" is the positive input, 1.1 V.
#[test]
fn acbg_selects_the_bandgap_reference() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        assert_eq!(aco([0, 0, 0, 1 << 6], &[("PB1", volts)]), high, "{volts} V");
    }
}

/// Reading a floating pin is a finding, as on the other chips.
#[test]
fn a_floating_channel_is_a_finding() {
    let mut mcu = idle(tiny());
    let pb3 = mcu.pad("PB3").unwrap();
    assert_eq!(mcu.nets().level(pb3), Level::Floating);
    set(&mut mcu, ADMUX, 3);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [FindingKind::FloatingInput]);
}
