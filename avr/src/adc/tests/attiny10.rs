//! The ADC of the ATtiny5 and 10: chapter 14 of DS40002060A, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny10::{PART, Standalone, device};
use crate::testing::reduced_build_for;
use crate::{attiny4, attiny5};

// The registers' addresses in data memory, chapter 19.
const PINB: u16 = 0x00;
const DDRB: u16 = 0x01;
const PORTB: u16 = 0x02;
const PUEB: u16 = 0x03;
const PCMSK: u16 = 0x10;
const PCIFR: u16 = 0x11;
const PCICR: u16 = 0x12;
const EIMSK: u16 = 0x13;
const EIFR: u16 = 0x14;
const EICRA: u16 = 0x15;
const DIDR0: u16 = 0x17;
const ADCL: u16 = 0x19;
const ADMUX: u16 = 0x1B;
const ADCSRB: u16 = 0x1C;
const ADCSRA: u16 = 0x1D;
const ACSR: u16 = 0x1F;
const OCR0BL: u16 = 0x24;
const TCNT0H: u16 = 0x29;
const TCNT0L: u16 = 0x28;
const TCCR0B: u16 = 0x2D;
const PRR: u16 = 0x35;
const CLKPSR: u16 = 0x36;
const SMCR: u16 = 0x3A;
const CCP: u16 = 0x3C;

/// The signature that opens CLKPSR (section 5.8.1).
const SIGNATURE: u8 = 0xD8;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// An ATtiny10 with PB3 an I/O pin.
fn tiny() -> Board {
    Board::new(device()).program("RSTDISBL").skip_start_up().params(Param::Typical)
}

/// The start of a program that has the chip run at 8 MHz.
fn fast(a: &mut Asm) {
    a.ldi(16, SIGNATURE).out(CCP, 16).ldi(16, 0).out(CLKPSR, 16);
}

/// A chip of `board` that runs NOPs at 8 MHz, at [`VCC`]. Its findings do not
/// stop it.
fn idle(board: Board) -> Standalone {
    let mut mcu = reduced_build_for(board, |a| {
        fast(a);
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
        FindingKind::SupplyRange,
        FindingKind::SpeedGrade,
        FindingKind::UndefinedRegister,
        FindingKind::UnknownInput,
    ] {
        mcu.sim.allow(kind);
    }
    run_for(&mut mcu, 20);
    mcu
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

fn run_for(mcu: &mut Standalone, cycles: u64) {
    let end = mcu.cycles() + cycles;
    run_to(mcu, end);
}

fn run_to(mcu: &mut Standalone, cycle: u64) {
    while mcu.cycles() < cycle {
        mcu.step().unwrap();
    }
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

/// The result of a conversion of `channel`, with the pins at `pins`.
fn converted(board: Board, channel: u8, pins: &[(&str, f64)]) -> u8 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADMUX, channel);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{channel}");
    get(&mut mcu, ADCL)
}

/// Start a conversion now, and return the cycle in which it starts.
fn started(mcu: &mut Standalone) -> u64 {
    let cycle = mcu.cycles();
    set(mcu, ADCSRA, START | ADIF);
    adc(mcu, |regs| regs.edge_from(cycle))
}

/// Table 14-2: MUX1:0 0 to 3 are ADC0 to ADC3, on PB0 to PB3.
#[test]
fn each_channel_converts_its_own_pin() {
    let attiny5 = Board::new(attiny5::device());
    let attiny5 = attiny5.program("RSTDISBL").skip_start_up().params(Param::Typical);
    for board in [tiny(), attiny5] {
        for channel in 0..4 {
            let volts = |n: u8| if n == channel { 1.25 } else { 3.75 };
            let pins = [("PB0", volts(0)), ("PB1", volts(1)), ("PB2", volts(2)), ("PB3", volts(3))];
            assert_eq!(converted(board.clone(), channel, &pins), 64, "ADC{channel}");
        }
    }
}

/// Section 14.11: "ADCL = VIN · 256 / VCC". Section 14.6.2: "Channels that
/// exceed VREF will result in codes saturated at 0xFF."
#[test]
fn a_result_is_the_input_in_256ths_of_vcc() {
    for (volts, expected) in [(0.0, 0), (1.0, 51), (2.5, 128), (4.97, 254), (5.0, 255), (5.4, 255)]
    {
        assert_eq!(converted(tiny(), 0, &[("PB0", volts)]), expected, "{volts} V");
    }
}

/// Sections 14.12.1, 14.12.3 and 14.12.5: the reserved bits "will always read
/// zero". ADCL is read-only (14.12.4).
#[test]
fn the_registers_have_the_bits_of_section_14_12() {
    let mut mcu = idle(tiny());
    for (addr, bits) in [(ADMUX, 0x03), (ADCSRB, 0x07), (DIDR0, 0x0F), (ADCL, 0)] {
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
    }
    set(&mut mcu, ADCSRA, ADATE | ADIE | ADPS);
    assert_eq!(get(&mut mcu, ADCSRA), ADATE | ADIE | ADPS);
}

/// Section 14.2: "The ADC is not available in ATtiny4/9."
#[test]
fn the_attiny4_has_no_adc() {
    let mut mcu = idle(Board::new(attiny4::device()).skip_start_up());
    assert!(mcu.read(ADCL.into(), Size::Byte).is_err());
}

/// Table 14-1: the first conversion takes 25 cycles of the ADC's clock, and the
/// next ones 13.
#[test]
fn the_first_conversion_takes_25_cycles_and_the_next_ones_13() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PB0", 1.0);
    for expected in [25, 13, 13] {
        let start = started(&mut mcu);
        assert_eq!((until_adif(&mut mcu) - SEEN_AFTER - start) / ADC_CYCLE, expected);
    }
}

/// The result of a conversion whose input, on PB0, goes from 1 V to 4 V at the
/// cycle `change`.
fn changing(mcu: &mut Standalone, source: SourceId, change: u64) -> u8 {
    run_to(mcu, change);
    mcu.sim.source_set(source, 4.0);
    until_adif(mcu);
    mcu.sim.source_set(source, 1.0);
    get(mcu, ADCL)
}

/// Table 14-1: the first conversion samples its input 16.5 cycles after it
/// starts, and a normal one 3.5. Section 14.5 has "3 ADC clock cycles after the
/// start of a normal conversion and 16 ADC clock cycles after the start of a
/// first conversion". The model has the table's.
// TODO: measure it on an ATtiny10.
#[test]
fn a_conversion_samples_3_5_cycles_after_it_starts_and_the_first_16_5() {
    for (late, expected) in [(false, 204), (true, 51)] {
        let mut mcu = idle(tiny());
        let source = hold(&mut mcu, "PB0", 1.0);
        for halves in [33, 7] {
            let sample = started(&mut mcu) + halves * ADC_CYCLE / 2;
            let change = if late { sample + 1 } else { sample - 1 };
            assert_eq!(changing(&mut mcu, source, change), expected, "{halves}, late {late}");
        }
    }
}

/// Table 14-1: an auto triggered conversion samples its input 4 cycles after
/// the trigger and takes 13.5. Section 14.5 has it sample "two ADC clock cycles
/// after the rising edge on the trigger source signal", with "Three additional
/// CPU clock cycles" for synchronisation. The model has the table's cycles and
/// the text's three.
// TODO: measure it on an ATtiny10.
#[test]
fn an_auto_triggered_conversion_samples_4_cycles_after_its_trigger_and_takes_13_5() {
    for (late, expected) in [(false, 204), (true, 51)] {
        let mut mcu = idle(tiny());
        let source = hold(&mut mcu, "PB0", 1.0);
        // The first conversion is a longer one.
        started(&mut mcu);
        until_adif(&mut mcu);
        set(&mut mcu, ADCSRB, 0b100);
        set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
        run_for(&mut mcu, 10);
        // Timer/Counter0 overflows soon.
        set(&mut mcu, TCNT0H, 0xFF);
        set(&mut mcu, TCNT0L, 0xF0);
        set(&mut mcu, TCCR0B, 1);
        while !adc(&mcu, Regs::busy) {
            mcu.step().unwrap();
        }
        let trigger = adc(&mcu, |regs| regs.prescaler_from.unwrap());
        let sample = trigger + 4 * ADC_CYCLE + 3;
        let change = if late { sample + 1 } else { sample - 1 };
        assert_eq!(changing(&mut mcu, source, change), expected, "late {late}");
        assert_eq!(mcu.cycles(), trigger + 27 * ADC_CYCLE / 2 + SEEN_AFTER + TRIGGERED_LATER);
    }
}

/// Section 14.4: in free running mode the ADC converts on and on, "constantly
/// sampling and updating the ADC data register". Reading ADCL does not keep the
/// result, as there is no ADCH.
#[test]
fn free_running_mode_updates_adcl_though_it_is_read() {
    let mut mcu = idle(tiny());
    let source = hold(&mut mcu, "PB0", 1.0);
    set(&mut mcu, ADCSRA, START | ADATE);
    until_adif(&mut mcu);
    assert_eq!(get(&mut mcu, ADCL), 51);
    mcu.sim.source_set(source, 4.0);
    run_for(&mut mcu, 14 * ADC_CYCLE);
    assert_eq!(get(&mut mcu, ADCSRA) & ADSC, ADSC);
    run_for(&mut mcu, 14 * ADC_CYCLE);
    assert_eq!(get(&mut mcu, ADCL), 204);
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before. PB1 has a pull-up.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u8 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PB3", 1.25);
    set(&mut mcu, PUEB, 0b111);
    run_for(&mut mcu, 8);
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, EIFR, 0xFF);
    set(&mut mcu, PCIFR, 0xFF);
    set(&mut mcu, ACSR, 1 << 4); // ACI
    set(&mut mcu, ADMUX, 3);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000);
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    event(&mut mcu);
    until_adif(&mut mcu);
    get(&mut mcu, ADCL)
}

/// Table 14-4: the analog comparator, INT0, Timer/Counter0's compare match A,
/// overflow, compare match B and capture, and the pin change interrupt request
/// start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    // The port drives a pin low.
    let low = |bit: u8| {
        move |mcu: &mut Standalone| {
            set(mcu, PORTB, 0);
            set(mcu, DDRB, 1 << bit);
        }
    };
    assert_eq!(triggered(0b001, &[], low(0)), 64, "the comparator");
    assert_eq!(triggered(0b010, &[(EICRA, 0b10)], low(2)), 64, "INT0");
    assert_eq!(triggered(0b011, &[], timer), 64, "compare match A");
    assert_eq!(triggered(0b100, &[], timer), 64, "overflow");
    assert_eq!(triggered(0b101, &[(OCR0BL, 0x10)], timer), 64, "compare match B");
    assert_eq!(triggered(0b110, &[(PCMSK, 1 << 1)], low(1)), 64, "a pin change");
    assert_eq!(triggered(0b111, &[], low(1)), 64, "a capture of ICP0");
}

/// A sleep mode that stops the ADC's clock leaves a pin change as the trigger
/// without a defined conversion.
#[test]
fn power_down_with_a_pin_change_as_the_trigger_faults() {
    let mut mcu = reduced_build_for(tiny(), |a| {
        fast(a);
        a.ldi(16, 0b110).out(ADCSRB, 16).ldi(16, ADEN | ADATE | BY_64).out(ADCSRA, 16);
        a.ldi(16, 0b010 << 1 | 1).out(SMCR, 16).sleep().halt();
    });
    let what = "a sleep mode that stops the ADC's clock with a pin change interrupt triggering it \
                (ADTS)";
    let fault = in_peripheral("ADC", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_u1(PART, fault)));
}

/// Section 14.7: in ADC noise reduction and idle mode the ADC starts "a
/// conversion once the CPU has been halted", whose interrupt wakes the CPU. It
/// takes vector 11 (table 10-1).
#[test]
fn a_sleep_starts_a_conversion_that_wakes_the_chip() {
    for smcr in [NOISE_REDUCTION, IDLE] {
        let mut mcu = reduced_build_for(tiny(), |a| {
            a.rjmp(12);
            while a.here() < 10 {
                a.nop();
            }
            a.rjmp(11).input(20, ADCL);
            fast(a);
            a.ldi(16, ADEN | ADIE | BY_64).out(ADCSRA, 16);
            a.ldi(16, smcr).out(SMCR, 16).sei().sleep().halt();
        });
        mcu.volts_set(VCC);
        hold(&mut mcu, "PB0", 1.0);
        // The handler is at 11, before the program.
        for _ in 0..10_000 {
            if mcu.cpu.r[20] == 51 {
                break;
            }
            mcu.step().unwrap();
        }
        assert_eq!(mcu.cpu.r[20], 51, "{smcr:#x}");
    }
}

/// Table 17-8: the ADC's clock is of 50 to 200 kHz.
#[test]
fn a_clock_of_the_adc_outside_50_to_200_khz_is_a_finding() {
    // 8 MHz divided by 32, 64 and 128, and 1 MHz by 32.
    for (clkps, adps, found) in
        [(0, 0b101, true), (0, 0b110, false), (0, 0b111, false), (3, 0b101, true)]
    {
        let mut mcu = idle(tiny());
        hold(&mut mcu, "PB0", 1.0);
        set(&mut mcu, CCP, SIGNATURE);
        set(&mut mcu, CLKPSR, clkps);
        run_for(&mut mcu, 4);
        set(&mut mcu, ADCSRA, ADEN | ADSC | adps);
        until_adif(&mut mcu);
        let expected = Vec::from_iter(found.then_some(FindingKind::ClockFrequency));
        assert_eq!(kinds(&mcu), expected, "{clkps} {adps:#05b}");
    }
}

/// Section 14.1 and table 17-8: the ADC's supply is of 2.5 V to 5.5 V.
#[test]
fn a_conversion_with_vcc_below_2_5_v_is_a_finding() {
    for (volts, found) in [(2.6, false), (2.4, true)] {
        let mut mcu = idle(tiny());
        // Slowed down first, to be within figure 17-1.
        set(&mut mcu, CCP, SIGNATURE);
        set(&mut mcu, CLKPSR, 3);
        run_for(&mut mcu, 4);
        mcu.volts_set(volts);
        run_for(&mut mcu, 4);
        hold(&mut mcu, "PB0", 1.0);
        set(&mut mcu, ADCSRA, ADEN | ADSC | 0b011);
        until_adif(&mut mcu);
        let expected = Vec::from_iter(found.then_some(FindingKind::SupplyRange));
        assert_eq!(kinds(&mcu), expected, "{volts} V");
    }
}

/// Section 14.12.5: with ADCnD set "the digital input buffer on the
/// corresponding ADC pin is disabled", and PINB reads 0.
#[test]
fn didr0_disables_the_digital_inputs_of_port_b() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEB, 0x0F);
    run_for(&mut mcu, 4);
    for bit in 0..4 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4);
        assert_eq!(get(&mut mcu, PINB), 0x0F & !(1 << bit), "{bit}");
    }
}

/// Tables 11-4 and 11-5: an enabled pin change interrupt is in DIEOV of every
/// pin, and an enabled INT0 in that of PB2. Both keep a disabled input on.
/// Table 11-4 has DIEOV of PB3 be RSTDISBL • PCINT3 • PCIE0.
#[test]
fn an_enabled_interrupt_keeps_a_disabled_input_on() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PUEB, 0x0F);
    set(&mut mcu, DIDR0, 0x0F);
    set(&mut mcu, PCMSK, 0b1010);
    run_for(&mut mcu, 4);
    assert_eq!(get(&mut mcu, PINB), 0);
    set(&mut mcu, PCICR, 1);
    run_for(&mut mcu, 4);
    assert_eq!(get(&mut mcu, PINB), 0b1010);
    set(&mut mcu, EICRA, 0b10);
    set(&mut mcu, EIMSK, 1);
    run_for(&mut mcu, 4);
    assert_eq!(get(&mut mcu, PINB), 0b1110);
    set(&mut mcu, EIMSK, 0);
    run_for(&mut mcu, 4);
    assert_eq!(get(&mut mcu, PINB), 0b1010);
}

/// Section 8.4.2: PRADC shuts the ADC down, and "The ADC must be disabled
/// before shut down."
#[test]
fn pradc_faults_with_the_adc_enabled() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PRR, 1 << 1);
    set(&mut mcu, PRR, 0);
    set(&mut mcu, ADCSRA, ADEN);
    set(&mut mcu, PRR, 1 << 1);
    let what = "shutting the ADC down while it is enabled (PRADC, ADCSRA ADEN)";
    let fault = in_peripheral("ADC", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(4), Err(in_u1(PART, fault)));
}
