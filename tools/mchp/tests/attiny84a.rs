//! Microsim's ATtiny84A against Microchip's simulator core for it: both run
//! the same program, and after every instruction the CPU state and the cycle
//! count must agree. At the end, so must SRAM.
//!
//! A disagreement is a mistake on one side. The datasheet, DS40002269A, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny84a::{Config, Standalone, device};
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_mchp::{Model, Space};

/// `rjmp .`, which ends a program when interrupts are off.
const HALT: u16 = 0xCFFF;

/// DS40002269A figure 5-2: SRAM.
const RAM: std::ops::RangeInclusive<u16> = 0x0060..=0x025F;

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    r: [u8; 32],
}

fn ours(mcu: &Standalone) -> State {
    State { pc: mcu.cpu.pc, cycle: mcu.cycles(), sp: mcu.cpu.sp, sreg: mcu.cpu.sreg, r: mcu.cpu.r }
}

fn theirs(model: &Model, offset: u64) -> State {
    State {
        pc: model.pc(),
        cycle: model.cycles().wrapping_sub(offset),
        sp: model.sp(),
        sreg: model.sreg(),
        r: model.registers(),
    }
}

/// Run the program `elf` on both until it halts, comparing after every step:
/// one instruction or one interrupt entry, once the side that is behind has
/// caught up. PA0 is at 2 V and PA1 at 1 V on ours, as Microchip's core has no
/// pins, and `r` sets registers before the start on both. Returns what the
/// first disagreement is, if there is one.
fn compare(elf: &[u8], r: &[(u8, u8)]) -> Result<(), String> {
    let segments = elf_parse(elf, EM_AVR).unwrap();
    let config = Config::new(device()).unprogram("CKDIV8").skip_start_up().params(Param::Typical);
    let mut mcu = Standalone::new(config).unwrap();
    for (pin, volts) in [("PA0", 2.0), ("PA1", 1.0)] {
        let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
        mcu.sim.source_add(net, gnd, volts);
    }
    // The programs convert faster than a differential channel may, to be short.
    mcu.sim.allow(FindingKind::ClockFrequency);
    mcu.load(&segments).unwrap();
    let mut model = Model::attiny84a().unwrap();
    for segment in &segments {
        model.flash_load(segment.addr, &segment.data);
    }
    model.reset();
    for &(register, value) in r {
        mcu.cpu.r[usize::from(register)] = value;
        model.poke(Space::Data, register.into(), value);
    }
    let offset = model.cycles();
    let mut steps = 0;
    let mut before = ours(&mcu);
    loop {
        let (ours, theirs) = (ours(&mcu), theirs(&model, offset));
        if ours != theirs {
            return Err(format!(
                "step {steps} disagrees\nbefore:    {before:02x?}\nmicrosim:  {ours:02x?}\nmicrochip: {theirs:02x?}"
            ));
        }
        let opcode = mcu.mem.flash_word(ours.pc).unwrap();
        if opcode == HALT && ours.sreg & 0x80 == 0 {
            break;
        }
        before = ours;
        mcu.step().unwrap_or_else(|fault| panic!("step {steps}: Microsim faulted: {fault}"));
        // Microchip's core enters an interrupt in the same step as the
        // instruction before it. Whichever side is behind catches up.
        for _ in 0..1_000 {
            let theirs = model.cycles().wrapping_sub(offset);
            if theirs < mcu.cycles() {
                model.step();
            } else if mcu.cycles() < theirs {
                mcu.step().unwrap_or_else(|fault| panic!("step {steps}: {fault}"));
            } else {
                break;
            }
        }
        steps += 1;
    }
    for addr in RAM {
        let (ours, theirs) = (mcu.mem.peek(addr).unwrap(), model.peek(Space::Data, addr.into()));
        if ours != theirs {
            return Err(format!("SRAM differs at {addr:#06x}: {ours:#04x}, {theirs:#04x}"));
        }
    }
    Ok(())
}

/// Convert three times with ADMUX from r17 and ADPS 3, each r18 loops of 3
/// cycles after the one before, and poll ADSC.
const CONVERT: &[u8] = avr_asm!(
    mcu = "attiny84a",
    "
        ldi r16, 1 << ADEN | 3
        out ADCSRA, r16
        ldi r20, 3
    again:
        mov r19, r18
    wait:
        dec r19
        brne wait
        out ADMUX, r17
        sbi ADCSRA, ADSC
    poll:
        sbic ADCSRA, ADSC
        rjmp poll
        dec r20
        brne again
    halt:
        rjmp halt
    "
);

/// Table 16-1: conversions, single ended and differential, take the same cycles
/// whenever they start.
#[test]
fn conversions_take_as_long_as_in_microchips_core() {
    for admux in [0b10_0000, 0b00_1000] {
        for wait in 1..=24 {
            let result = compare(CONVERT, &[(17, admux), (18, wait)]);
            result.unwrap_or_else(|why| panic!("ADMUX {admux:#04x}, r18 {wait}: {why}"));
        }
    }
}

/// Section 16.13.1 has the conversion after a change of REFS take 25 cycles of
/// the ADC's clock. Microchip's core has it take 13, as any other.
#[test]
fn known_disagreement_the_conversion_after_a_change_of_refs() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            ldi r16, 1 << MUX5
            out ADMUX, r16
            ldi r16, 1 << ADEN | 1 << ADSC | 3
            out ADCSRA, r16
        first:
            sbic ADCSRA, ADSC
            rjmp first
            ldi r16, 1 << REFS0 | 1 << MUX5
            out ADMUX, r16
            sbi ADCSRA, ADSC
        second:
            sbic ADCSRA, ADSC
            rjmp second
        halt:
            rjmp halt
        "
    );
    assert!(compare(program, &[]).is_err());
}

/// Timer/Counter0 in CTC mode and Timer/Counter1 in fast PWM mode, with their
/// interrupts, whose vectors are a word each (table 9-1).
#[test]
fn the_timers_interrupt_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            rjmp main
            .rept 5
            reti
            .endr
            rjmp tim1_compa
            reti
            rjmp tim1_ovf
            rjmp tim0_compa
            .rept 7
            reti
            .endr
        tim1_compa:
            inc r21
            in r24, TCNT0
            st X+, r24
            reti
        tim1_ovf:
            inc r22
            in r24, TCNT1L
            in r25, TCNT1H
            st X+, r24
            reti
        tim0_compa:
            inc r23
            in r24, TCNT0
            reti
        main:
            ldi r26, 0x60
            ldi r27, 0
            ldi r16, 37
            out OCR0A, r16
            ldi r16, 1 << WGM01
            out TCCR0A, r16
            ldi r16, 1 << OCIE0A
            sts TIMSK0, r16
            ldi r16, 1 << CS00
            out TCCR0B, r16
            ldi r16, 1 << WGM11
            out TCCR1A, r16
            ldi r16, 1 << WGM13 | 1 << WGM12
            out TCCR1B, r16
            ldi r16, 0
            out ICR1H, r16
            out OCR1AH, r16
            ldi r16, 200
            out ICR1L, r16
            ldi r16, 90
            out OCR1AL, r16
            ldi r16, 1 << OCIE1A | 1 << TOIE1
            out TIMSK1, r16
            ldi r16, 1 << WGM13 | 1 << WGM12 | 1 << CS10
            out TCCR1B, r16
            sei
        loop:
            in r18, TIFR0
            in r19, TIFR1
            cpi r22, 10
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Section 18.9.1: SPMEN clears if no SPM comes "within four clock cycles", as
/// it does on the ATmega2560. Microchip's core has it read as set for a cycle
/// more.
#[test]
fn known_disagreement_spmen_reads_as_set_for_five_cycles() {
    let program = avr_asm!(
        mcu = "attiny84a",
        "
            ldi r16, 1 << SPMEN
            out SPMCSR, r16
            in r17, SPMCSR
            in r18, SPMCSR
            in r19, SPMCSR
            in r20, SPMCSR
            in r21, SPMCSR
        halt:
            rjmp halt
        "
    );
    let why = compare(program, &[]).unwrap_err();
    assert!(why.starts_with("step 7 disagrees"), "{why}");
}
