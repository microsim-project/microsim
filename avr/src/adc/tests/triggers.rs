//! Auto triggering, from DS40002211A section 26.3, table 26-6 and ADTS in
//! section 26.8.5.
//!
//! The chip runs NOPs, and the tests write the registers between them.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical};

use super::*;

/// NOPs, a cycle each, so that a test can stop at any cycle.
const NOPS: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        .rept 30000
        nop
        .endr
    halt:
        rjmp halt
    "
);

// The registers of the sources, as the ATmega2560 has them (DS40002211A
// chapter 33).
const TIFR0: u16 = 0x35;
const TCCR0B: u16 = 0x45;
const TCNT0: u16 = 0x46;
const OCR0A: u16 = 0x47;
const TCCR1B: u16 = 0x81;
const TCNT1L: u16 = 0x84;
const TCNT1H: u16 = 0x85;
const OCR1BL: u16 = 0x8A;
const OCR1BH: u16 = 0x8B;
const EICRA: u16 = 0x69;

/// ADTS for each source of table 26-6.
const COMPARATOR: u8 = 1;
const INT0: u8 = 2;
const TC0_COMPARE_A: u8 = 3;
const TC0_OVERFLOW: u8 = 4;
const TC1_COMPARE_B: u8 = 5;
const TC1_OVERFLOW: u8 = 6;
const TC1_CAPTURE: u8 = 7;

pub(super) fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

/// A chip whose ADC has done its first conversion and is auto triggered from
/// the source of `adts`, at clk / `adps`.
fn following(adts: u8, adps: u8) -> Standalone {
    follow(chip(board(), NOPS, 0, 0, 0), adts, adps)
}

/// The chip `mcu`, as [`following`] has it.
pub(super) fn follow(mut mcu: Standalone, adts: u8, adps: u8) -> Standalone {
    set(&mut mcu, ADMUX, AVCC | GND);
    set(&mut mcu, ADCSRA, ADEN | ADSC | adps);
    until_adif(&mut mcu);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | adps);
    mcu
}

/// The edge from which the prescaler counts.
pub(super) fn prescaler_from(mcu: &Standalone) -> u64 {
    adc(mcu, |regs| regs.prescaler_from.unwrap())
}

/// Step for `cycles` cycles, and return whether a trigger reset the prescaler
/// meanwhile.
pub(super) fn triggers_within(mcu: &mut Standalone, cycles: u64) -> bool {
    let (before, end) = (prescaler_from(mcu), mcu.cycles() + cycles);
    while mcu.cycles() < end {
        mcu.step().unwrap();
        if prescaler_from(mcu) != before {
            return true;
        }
    }
    false
}

/// A driver on `pin`, low.
fn driven_low(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let driver = mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::Low);
    driver
}

/// Section 26.3: "When a positive edge occurs on the selected trigger signal,
/// the ADC prescaler is reset and a conversion is started." Section 26.8.5: "A
/// conversion will be triggered by the rising edge of the selected Interrupt
/// Flag", one of table 26-6, whether its interrupt is enabled or not.
#[test]
fn the_rising_edge_of_the_flag_adts_selects_starts_a_conversion() {
    type Raise = fn(&mut Standalone);
    let sources: [(u8, Raise); 7] = [
        (COMPARATOR, |mcu| {
            // ACO stays low, as at reset, then rises, which sets ACI as ACIS
            // has it at reset.
            hold(mcu, "PE2", 1.0);
            let ain1 = hold(mcu, "PE3", 2.0);
            triggers_within(mcu, 100);
            mcu.sim.set_source(ain1, 0.5);
        }),
        (INT0, |mcu| {
            set(mcu, EICRA, 0b11);
            let int0 = driven_low(mcu, "PD0");
            triggers_within(mcu, 100);
            mcu.drive(int0, Drive::High);
        }),
        (TC0_COMPARE_A, |mcu| {
            set(mcu, OCR0A, 0x10);
            set(mcu, TCCR0B, 1);
        }),
        (TC0_OVERFLOW, |mcu| set(mcu, TCCR0B, 1)),
        (TC1_COMPARE_B, |mcu| {
            set(mcu, OCR1BH, 0);
            set(mcu, OCR1BL, 0x10);
            set(mcu, TCCR1B, 1);
        }),
        (TC1_OVERFLOW, |mcu| {
            set(mcu, TCNT1H, 0xFF);
            set(mcu, TCNT1L, 0);
            set(mcu, TCCR1B, 1);
        }),
        (TC1_CAPTURE, |mcu| {
            let icp1 = driven_low(mcu, "PD4");
            // ICES1, a rising edge.
            set(mcu, TCCR1B, 1 << 6 | 1);
            triggers_within(mcu, 100);
            mcu.drive(icp1, Drive::High);
        }),
    ];
    for (adts, raise) in sources {
        let mut mcu = following(adts, BY_16);
        assert!(!triggers_within(&mut mcu, 1000), "ADTS {adts}: before its flag rises");
        raise(&mut mcu);
        assert!(triggers_within(&mut mcu, 1000), "ADTS {adts}");
        until_adif(&mut mcu);
    }
}

/// Table 26-1: an auto triggered conversion samples its input 2 cycles of the
/// ADC's clock after the trigger, and takes 13.5. The CPU sees it end a cycle
/// later than it does a conversion that ADSC starts, as in Microchip's
/// simulator core for the ATmega168P.
#[test]
fn an_auto_triggered_conversion_ends_13_5_adc_clock_cycles_after_its_trigger() {
    for (adps, division) in [(BY_2, 2), (BY_16, 16), (BY_128, 128)] {
        let mut mcu = following(TC0_OVERFLOW, adps);
        set(&mut mcu, TCCR0B, 1);
        assert!(triggers_within(&mut mcu, 300));
        let trigger = prescaler_from(&mcu);
        assert_eq!(
            until_adif(&mut mcu),
            trigger + 27 * division / 2 + SEEN_AFTER + 1,
            "{division}"
        );
    }
}

/// Section 26.3: "The ADSC bit will be read as one during a conversion,
/// independently of how the conversion was started." In Microchip's simulator
/// core for the ATmega168P the CPU reads it so from 3 cycles after the start,
/// which is half a cycle of the ADC's clock after the trigger.
#[test]
fn adsc_reads_as_set_3_cycles_after_an_auto_triggered_conversion_starts() {
    let mut mcu = following(TC0_OVERFLOW, BY_16);
    set(&mut mcu, TCCR0B, 1);
    assert!(triggers_within(&mut mcu, 300));
    let trigger = prescaler_from(&mcu);
    let mut adsc = || {
        mcu.step().unwrap();
        mcu.read(ADCSRA.into(), Size::Byte).unwrap() & u32::from(ADSC) != 0
    };
    assert!(!adsc(), "the conversion is only asked for");
    while !adsc() {}
    assert_eq!(mcu.cycles(), trigger + 8 + 3);
}

/// Table 26-1: auto triggered conversions sample two cycles of the ADC's clock
/// after the start. Section 26.4: "Three additional CPU clock cycles are used
/// for synchronization logic."
#[test]
fn an_auto_triggered_conversion_samples_2_adc_clock_cycles_and_3_cycles_after_its_trigger() {
    // ADC0 goes from 1 V to 2 V in the cycle before or after the sample.
    for (at, volts) in [(2 * 16 + 3 - 1, 2.0), (2 * 16 + 3 + 1, 1.0)] {
        let mut mcu = following(TC0_OVERFLOW, BY_16);
        set(&mut mcu, ADMUX, AVCC);
        let adc0 = hold(&mut mcu, "PF0", 1.0);
        set(&mut mcu, TCCR0B, 1);
        assert!(triggers_within(&mut mcu, 300));
        let trigger = prescaler_from(&mcu);
        while mcu.cycles() < trigger + at {
            mcu.step().unwrap();
        }
        mcu.sim.set_source(adc0, 2.0);
        until_adif(&mut mcu);
        let expected = code(volts, VCC);
        assert_eq!(adc(&mcu, |regs| regs.result), Some(expected), "{at} cycles after it");
    }
}

/// Section 26.3: "If the trigger signal still is set when the conversion
/// completes, a new conversion will not be started."
#[test]
fn a_flag_still_set_as_its_conversion_ends_starts_no_other() {
    let mut mcu = following(TC0_OVERFLOW, BY_16);
    set(&mut mcu, TCCR0B, 1);
    until_adif(&mut mcu);
    set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_16);
    assert!(!triggers_within(&mut mcu, 2000));
}

/// Section 26.3: "If another positive edge occurs on the trigger signal during
/// conversion, the edge will be ignored." The next edge after it starts one.
#[test]
fn an_edge_during_a_conversion_is_ignored() {
    let mut mcu = following(TC0_OVERFLOW, BY_128);
    set(&mut mcu, TCCR0B, 1);
    assert!(triggers_within(&mut mcu, 300));
    let first = prescaler_from(&mcu);
    // TOV0 rises again 256 cycles later, during the conversion of 1728.
    set(&mut mcu, TIFR0, 1);
    until_adif(&mut mcu);
    assert_eq!(prescaler_from(&mcu), first);
    set(&mut mcu, TIFR0, 1);
    assert!(triggers_within(&mut mcu, 300));
    assert_eq!(prescaler_from(&mcu), first + 7 * 256);
}

/// Section 26.8.5: "switching from a trigger source that is cleared to a
/// trigger source that is set, will generate a positive edge on the trigger
/// signal. If ADEN in ADCSRA is set, this will start a conversion." The ADC
/// looks at the new source a cycle after the write.
#[test]
fn switching_from_a_clear_source_to_a_set_one_starts_a_conversion() {
    let mut mcu = following(TC1_COMPARE_B, BY_16);
    set(&mut mcu, TCCR0B, 1);
    assert!(!triggers_within(&mut mcu, 300), "TOV0 is not selected");
    let written = mcu.cycles();
    set(&mut mcu, ADCSRB, TC0_OVERFLOW);
    assert!(triggers_within(&mut mcu, 10));
    assert_eq!(prescaler_from(&mcu), written + 1);
}

/// Figure 26-2 has the edge detector in front of ADATE, so setting ADATE while
/// the selected flag is set is no edge.
#[test]
fn setting_adate_while_the_selected_flag_is_set_starts_nothing() {
    let mut mcu = following(TC0_OVERFLOW, BY_16);
    set(&mut mcu, ADCSRA, ADEN | ADIF | BY_16);
    set(&mut mcu, TCCR0B, 1);
    assert!(!triggers_within(&mut mcu, 300));
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_16);
    assert!(!triggers_within(&mut mcu, 200));
}

/// Section 26.8.5: "Switching to Free Running mode (ADTS[2:0]=0) will not cause
/// a trigger event, even if the ADC Interrupt Flag is set."
#[test]
fn switching_to_free_running_mode_starts_nothing_even_with_adif_set() {
    let mut mcu = chip(board(), NOPS, 0, 0, 0);
    set(&mut mcu, ADMUX, AVCC | GND);
    set(&mut mcu, ADCSRA, ADEN | ADSC | BY_16);
    until_adif(&mut mcu);
    set(&mut mcu, ADCSRB, TC0_OVERFLOW);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_16);
    set(&mut mcu, ADCSRB, 0);
    assert!(!triggers_within(&mut mcu, 2000));
    assert!(!adc(&mcu, Regs::busy));
}

/// INT0 is detected in power-down mode, where the ADC has no clock: the
/// datasheet does not say what becomes of its trigger.
#[test]
fn a_sleep_that_stops_the_adc_with_int0_as_its_trigger_faults() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            sts ADCSRB, r18
            sts ADMUX, r17
            sts ADCSRA, r16
            ldi r22, 0x05           ; power-down, SE
            out SMCR, r22
            sleep
        halt:
            rjmp halt
        "
    );
    let mcu = chip(board(), program, ADEN | ADATE | BY_128, AVCC | GND, INT0);
    let what = "a sleep mode that stops the ADC's clock with INT0 triggering it (ADTS)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Section 26.4.1: "If differential channels are used and conversions are
/// started by Auto Triggering, the ADC must be switched off between
/// conversions", as the trigger resets the prescaler and the conversion "will
/// not be valid". One but the first since ADEN faults.
#[test]
fn an_auto_triggered_differential_conversion_but_the_first_faults() {
    let mut mcu = following(TC0_OVERFLOW, BY_128);
    set(&mut mcu, ADMUX, AVCC | 0b1_0000);
    set(&mut mcu, TCCR0B, 1);
    let what = "an auto triggered differential conversion of the ADC but the first since ADEN \
                (ADATE)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Section 26.4.1 has differential conversions "synchronized to the internal
/// clock CKADC2 equal to half the ADC clock", and the first since ADEN valid
/// when a trigger starts it. An ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/triggered.c`) has the trigger's reset of the prescaler
/// leave CKADC2 counting from ADEN, but toggle it if the ADC's clock is high.
/// The conversion starts at the first rising edge of the ADC's clock after a
/// rise of CKADC2 at or after the reset, takes 25 cycles of the ADC's clock,
/// and ends without the cycle that a single ended one takes more.
#[test]
fn an_auto_triggered_first_differential_conversion_follows_ckadc2_from_aden() {
    // The quarters of CKADC2's period from ADEN, and the rise after the
    // trigger in cycles of the ADC's clock.
    for (since, rise) in [(32, 2), (96, 1), (160, 1), (224, 0)] {
        let mut mcu = chip(board(), NOPS, 0, 0, 0);
        set(&mut mcu, ADMUX, AVCC | 0b1_0000);
        set(&mut mcu, ADCSRB, TC0_OVERFLOW);
        set(&mut mcu, ADCSRA, ADEN | ADATE | BY_128);
        let enabled = adc(&mcu, |regs| regs.enabled_at.unwrap());
        while mcu.cycles() < enabled + since {
            mcu.step().unwrap();
        }
        set(&mut mcu, TCNT0, 0xFF);
        set(&mut mcu, TCCR0B, 1);
        assert!(triggers_within(&mut mcu, 10));
        let trigger = prescaler_from(&mcu);
        assert!((trigger - enabled).abs_diff(since) < 8, "{since}");
        let end = trigger + rise * 128 + 64 + 25 * 128;
        assert_eq!(until_adif(&mut mcu), end + SEEN_AFTER, "{since} cycles after ADEN");
    }
}
