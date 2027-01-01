//! Microsim's ATtiny4313 and ATtiny2313A against Microchip's simulator core for
//! them, as [`compare`] does.
//!
//! A disagreement is a mistake on one side. The datasheet, doc8246B, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny4313::device;
use microsim_avr::cpu::Classic;
use microsim_mchp::{Model, Space};

use crate::attiny::{Chip, HALT, cycles_to_halt};

/// The ATtiny4313, whose inputs are low on ours, as they are in Microchip's
/// core. Table 5-2 has its SRAM.
fn chip() -> Chip {
    let volts = &[("PD0", 0.0), ("PD2", 0.0), ("PD3", 0.0), ("PD6", 0.0)];
    Chip::new(device(), Model::attiny4313, 0x0060..=0x015F, volts)
}

/// Run the program `elf` on both.
fn compare(elf: &[u8], r: &[(u8, u8)]) -> Result<(), String> {
    crate::attiny::compare::<Classic>(&chip(), elf, r)
}

/// Section 4.5 has the stack pointer in "one 8-bit register" and chapter 24 has
/// 0x3E reserved, on both chips. In Microchip's core the ATtiny4313 has an SPH
/// of one bit, as its RAMEND, 0x015F, needs, and as Microsim has it. Microsim
/// keeps the bits as written that its SRAM does not need.
///
/// On the ATtiny2313A SPH reads as 0 in the core, where Microsim faults, and
/// EEAR7 as written, where section 5.4.1 and Microsim have it read as 0
/// (`avr/src/attiny2313a_family/tests.rs`).
#[test]
fn the_attiny4313_has_sph_in_microchips_core_and_the_attiny2313a_has_not() {
    let chips = [
        (Model::attiny2313a as fn() -> _, 0x00DF, 0x00FF, 0),
        (Model::attiny4313, 0x015F, 0x01FF, 1),
    ];
    for (model, ram_end, sp, sph) in chips {
        let mut model = model().unwrap();
        // ldi r16, 0xFF; out SPH, r16; out SPL, r16; out EEAR, r16;
        // in r0, EEAR; in r1, SPH; rjmp .
        let words = [0xEF0Fu16, 0xBF0E, 0xBF0D, 0xBB0E, 0xB20E, 0xB61E, HALT];
        let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        model.flash_load(0, &bytes);
        model.reset();
        assert_eq!(model.sp(), ram_end);
        while model.pc() < 6 {
            model.step();
        }
        let r = [0, 1].map(|at| model.peek(Space::Data, at));
        assert_eq!((model.sp(), r), (sp, [0xFF, sph]));
    }
}

/// Timer/Counter0 in CTC mode and Timer/Counter1 in fast PWM mode, with their
/// interrupts, whose flags and masks share TIFR and TIMSK, and whose vectors
/// are a word each (table 9-1).
#[test]
fn the_timers_interrupt_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny4313",
        "
            rjmp main
            .rept 3
            reti
            .endr
            rjmp tim1_compa
            rjmp tim1_ovf
            .rept 7
            reti
            .endr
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
            ldi r16, 1 << OCIE1A | 1 << TOIE1 | 1 << OCIE0A
            out TIMSK, r16
            ldi r16, 1 << WGM13 | 1 << WGM12 | 1 << CS10
            out TCCR1B, r16
            sei
        loop:
            in r18, TIFR
            in r19, TIMSK
            cpi r22, 10
            brlo loop
            cli
            ldi r16, 1 << OCF1B | 1 << OCF0B
            out TIFR, r16
            in r18, TIFR
        halt:
            rjmp halt
        "
    );
    compare(program, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Send four bytes back to back with UBRRL from r17 and UCSRC from r18, and
/// wait for TXC.
const SEND: &[u8] = avr_asm!(
    mcu = "attiny4313",
    "
        out UBRRL, r17
        ldi r16, 1 << TXEN
        out UCSRB, r16
        out UCSRC, r18
        ldi r20, 4
        ldi r19, 0xA5
    again:
        sbis UCSRA, UDRE
        rjmp again
        sbi UCSRA, TXC
        out UDR, r19
        inc r19
        dec r20
        brne again
    sent:
        sbis UCSRA, TXC
        rjmp sent
    halt:
        rjmp halt
    "
);

/// Section 14.10.4: frames of five and eight bits, with one or two stop bits
/// and parity, last as long as in Microchip's core. The first starts up to a
/// bit apart, as [`known_disagreement_udre_stays_clear_until_the_start_bit`]
/// has it, so that four of them have to end within a bit of each other.
#[test]
fn four_frames_of_the_usart_last_as_long_as_in_microchips_core() {
    for ubrr in [1, 3] {
        for (ucsrc, bits) in [(0b0000_0110, 10), (0b0011_1110, 12), (0b0010_0000, 8)] {
            let r = [(17, ubrr), (18, ucsrc)];
            let [ours, theirs] = cycles_to_halt::<Classic>(&chip(), SEND, &r);
            let bit = 16 * (u64::from(ubrr) + 1);
            let what = format!("UBRR {ubrr}, UCSRC {ucsrc:#010b}: {ours} and {theirs}");
            assert!(ours.abs_diff(theirs) <= bit, "{what}");
            assert!((4 * bits * bit..(4 * bits + 2) * bit).contains(&ours), "{what}");
        }
    }
}

/// Section 14.6.1: "The Shift Register is loaded with new data if it is in idle
/// state (no ongoing transmission)". In Microchip's core that comes at once, so
/// that UDRE reads as set right after a write of UDR. Microsim's USART, on
/// every chip, loads it at the next tick of the bit clock, with the start bit.
// TODO: measure on hardware when UDRE rises after a write of UDR.
#[test]
fn known_disagreement_udre_stays_clear_until_the_start_bit() {
    let program = avr_asm!(
        mcu = "attiny4313",
        "
            ldi r16, 1
            out UBRRL, r16
            ldi r16, 1 << TXEN
            out UCSRB, r16
            out UDR, r16
            nop
            in r17, UCSRA
        halt:
            rjmp halt
        "
    );
    let why = compare(program, &[]).unwrap_err();
    assert!(why.starts_with("step 7 disagrees"), "{why}");
}

/// Toggle USCK with PINB, 1 to 4 cycles apart, with PORTB5 on DI, and read
/// USISR and USIDR in the cycles after. Writes of both come at the cycle of a
/// clock too, and around it.
const EDGES: &[u8] = avr_asm!(
    mcu = "attiny4313",
    "
        ldi r16, 1 << 7 | 1 << 6 | 1 << 5
        out DDRB, r16
        out USICR, r17
        ldi r16, 0xA5
        out USIDR, r16
        ldi r16, 0x7D
        out USISR, r16
        ldi r16, 1 << 7
        ldi r18, 1 << 7 | 1 << 5
        ldi r24, 1 << 4
        out PINB, r18
        in r0, USISR
        in r1, USISR
        in r2, USISR
        in r3, USISR
        out PINB, r16
        in r4, USIDR
        in r5, USIDR
        in r6, USIDR
        in r7, USIDR
        out PINB, r16
        out PINB, r18
        in r8, USISR
        in r9, USIDR
        in r10, USISR
        in r11, USIDR
        out PINB, r16
        out USIDR, r16
        in r12, USIDR
        in r13, USISR
        out PINB, r16
        nop
        out USIDR, r16
        in r14, USIDR
        in r15, USISR
        out PINB, r16
        out USISR, r24
        in r19, USIDR
        in r20, USISR
        out PINB, r16
        nop
        out USISR, r24
        in r21, USISR
        in r22, USISR
    halt:
        rjmp halt
    "
);

/// An edge of USCK, PB7, shifts, counts and sets its flags in the same cycle,
/// also where a write comes in that cycle.
#[test]
fn the_usi_follows_an_edge_of_usck_in_the_same_cycle_as_in_microchips_core() {
    for usicr in [0x18, 0x1C, 0x08, 0x0C] {
        let result = compare(EDGES, &[(17, usicr)]);
        result.unwrap_or_else(|why| panic!("USICR {usicr:#04x}: {why}"));
    }
}

/// The registers whose bits are the ATtiny4313's own, after ones are written to
/// all of them.
#[test]
fn registers_read_back_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny4313",
        "
            ldi r16, 0xFF
            out UBRRH, r16
            in r0, UBRRH
            out PCMSK, r16
            in r1, PCMSK
            out PCMSK1, r16
            in r2, PCMSK1
            out PCMSK2, r16
            in r3, PCMSK2
            out DIDR, r16
            in r4, DIDR
            out TIMSK, r16
            in r5, TIMSK
            out EEAR, r16
            in r7, EEAR
            out DDRD, r16
            in r9, DDRD
            out GTCCR, r16
            in r10, GTCCR
            out PRR, r16
            in r11, PRR
        halt:
            rjmp halt
        "
    );
    compare(program, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Set BODS by the sequence of section 7.5.3, 1 to 4 cycles after BODSE, and
/// read BODCR in the cycles after.
#[test]
fn bodcr_follows_its_sequence_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny4313",
        "
            ldi r16, 0b11
            ldi r17, 0b10
            out 0x07, r16
            in r0, 0x07
            out 0x07, r17
            in r1, 0x07
            in r2, 0x07
            in r3, 0x07
            nop
            in r4, 0x07
            out 0x07, r16
            nop
            nop
            nop
            out 0x07, r17
            in r5, 0x07
            nop
            nop
            nop
            out 0x07, r16
            nop
            nop
            nop
            nop
            out 0x07, r17
            in r6, 0x07
        halt:
            rjmp halt
        "
    );
    compare(program, &[]).unwrap_or_else(|why| panic!("{why}"));
}

/// Section 7.5.3: BODS "is automatically cleared after three clock cycles". In
/// Microchip's core it is after four, as in that of the ATmega168P.
#[test]
fn known_disagreement_bods_stays_set_a_cycle_longer() {
    let program = avr_asm!(
        mcu = "attiny4313",
        "
            ldi r16, 0b11
            ldi r17, 0b10
            out 0x07, r16
            out 0x07, r17
            nop
            nop
            nop
            in r0, 0x07
        halt:
            rjmp halt
        "
    );
    let why = compare(program, &[]).unwrap_err();
    assert!(why.starts_with("step 8 disagrees"), "{why}");
}
