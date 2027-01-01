//! Microsim's ATtiny20 against Microchip's simulator core for it, as
//! [`compare`] does. The instructions of the reduced core are compared in
//! `attiny10.rs`.
//!
//! A disagreement is a mistake on one side. The datasheet, doc8235F, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny20::device;
use microsim_avr::cpu::Reduced;
use microsim_mchp::Model;

use crate::attiny::Chip;

/// Run the program `elf` on both, with the inputs low on ours, as they are in
/// Microchip's core.
fn compare(elf: &[u8]) {
    let chip = Chip {
        device: device(),
        model: Model::attiny20,
        // Figure 5-1.
        ram: 0x0040..=0x00BF,
        volts: &[
            ("PA0", 0.0),
            ("PA1", 0.0),
            ("PA2", 0.0),
            ("PA3", 0.0),
            ("PA4", 0.0),
            ("PA5", 0.0),
            ("PA6", 0.0),
            ("PA7", 0.0),
            ("PB0", 0.0),
            ("PB1", 0.0),
            ("PB2", 0.0),
        ],
        // Section 4.4: r16 to r31.
        first_register: 16,
        unprogram: &[],
    };
    let result = crate::attiny::compare::<Reduced>(&chip, elf, &[]);
    result.unwrap_or_else(|why| panic!("{why}"));
}

/// SRAM of 128 bytes, and a stack that starts at its end (section 4.8.2).
#[test]
fn the_stack_and_sram_agree_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny20",
        "
            in r16, 0x3D
            push r16
            ldi r17, 0x5A
            push r17
            pop r18
            pop r19
            ldi r30, 0xBF
            ldi r31, 0
            st Z, r17
            ld r20, Z
            ld r21, -Z
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Timer/Counter0 in fast PWM up to OCR0A, with an interrupt at the top and one
/// at each compare match, whose handlers read the counter. Table 9-1: vectors
/// 10 to 12.
#[test]
fn the_interrupts_of_timer_0_come_when_microchips_core_has_them() {
    let program = avr_asm!(
        mcu = "attiny20",
        "
            rjmp main
            reti
            reti
            reti
            reti
            reti
            reti
            reti
            reti
            rjmp match_a
            rjmp match_b
            rjmp overflow
            reti
            reti
            reti
            reti
            reti
        overflow:
            inc r20
            in r22, 0x17
            reti
        match_a:
            inc r21
            in r22, 0x17
            reti
        match_b:
            in r24, 0x17
            reti
        main:
            ldi r16, 150
            out 0x16, r16
            ldi r16, 97
            out 0x15, r16
            ldi r16, 0b111
            out 0x26, r16
            ldi r16, 0b11
            out 0x19, r16
            ldi r16, 0b1001
            out 0x18, r16
            sei
        loop:
            in r18, 0x25
            cpi r20, 6
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Timer/Counter1 in fast PWM up to ICR1, likewise. Table 9-1: vectors 7 to 9.
#[test]
fn the_interrupts_of_timer_1_come_when_microchips_core_has_them() {
    let program = avr_asm!(
        mcu = "attiny20",
        "
            rjmp main
            reti
            reti
            reti
            reti
            reti
            rjmp match_a
            rjmp match_b
            rjmp overflow
            reti
            reti
            reti
            reti
            reti
            reti
            reti
            reti
        overflow:
            inc r20
            in r22, 0x20
            in r23, 0x21
            reti
        match_a:
            inc r21
            in r22, 0x20
            in r23, 0x21
            reti
        match_b:
            in r24, 0x20
            in r25, 0x21
            reti
        main:
            ldi r16, 0b10
            out 0x24, r16
            ldi r16, 0b11000
            out 0x23, r16
            ldi r16, 1
            out 0x1B, r16
            ldi r16, 0
            out 0x1A, r16
            out 0x1F, r16
            out 0x1D, r16
            ldi r16, 40
            out 0x1E, r16
            ldi r16, 97
            out 0x1C, r16
            ldi r16, 0b111000
            out 0x26, r16
            ldi r16, 0b11001
            out 0x23, r16
            sei
        loop:
            in r18, 0x25
            cpi r20, 6
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// The registers whose bits are the ATtiny20's own, after ones are written to
/// each, and then zeros, so that no output drives against the inputs' sources.
///
/// DDRB, PORTB and PUEB are without their bit 3, that of the RESET pin, which
/// reads as written in Microchip's core and as 0 in Microsim (see the same test
/// of the ATtiny10).
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn registers_read_back_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny20",
        "
            ldi r26, 0x60
            ldi r27, 0
            ldi r18, 0
            ldi r19, 0xF7
            ldi r16, 0xFF
            out 0x01, r16
            in r17, 0x01
            out 0x01, r18
            st X+, r17
            out 0x02, r16
            in r17, 0x02
            out 0x02, r18
            st X+, r17
            out 0x03, r16
            in r17, 0x03
            out 0x03, r18
            st X+, r17
            out 0x05, r19
            in r17, 0x05
            out 0x05, r18
            st X+, r17
            out 0x07, r19
            in r17, 0x07
            out 0x07, r18
            st X+, r17
            out 0x06, r19
            in r17, 0x06
            out 0x06, r18
            st X+, r17
            out 0x08, r16
            in r17, 0x08
            out 0x08, r18
            st X+, r17
            out 0x09, r16
            in r17, 0x09
            out 0x09, r18
            st X+, r17
            out 0x0A, r16
            in r17, 0x0A
            out 0x0A, r18
            st X+, r17
            out 0x0C, r16
            in r17, 0x0C
            out 0x0C, r18
            st X+, r17
            out 0x0D, r16
            in r17, 0x0D
            out 0x0D, r18
            st X+, r17
            out 0x15, r16
            in r17, 0x15
            out 0x15, r18
            st X+, r17
            out 0x16, r16
            in r17, 0x16
            out 0x16, r18
            st X+, r17
            out 0x19, r16
            in r17, 0x19
            out 0x19, r18
            st X+, r17
            out 0x24, r16
            in r17, 0x24
            out 0x24, r18
            st X+, r17
            out 0x29, r16
            in r17, 0x29
            out 0x29, r18
            st X+, r17
            out 0x2B, r16
            in r17, 0x2B
            out 0x2B, r18
            st X+, r17
            out 0x35, r16
            in r17, 0x35
            out 0x35, r18
            st X+, r17
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Table 15-1: the first conversion takes 25 cycles of the ADC's clock, the
/// next one 13. The program converts twice for each ADPS, polling ADSC.
#[test]
fn conversions_take_as_long_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny20",
        "
            ldi r16, 0xD8
            out 0x3C, r16
            ldi r16, 0
            out 0x36, r16
            ldi r17, 1 << 7 | 1
        prescaler:
            out 0x12, r17
            ldi r20, 2
        again:
            sbi 0x12, 6
        wait:
            sbic 0x12, 6
            rjmp wait
            in r18, 0x12
            in r19, 0x0E
            in r19, 0x0F
            dec r20
            brne again
            out 0x12, r16
            inc r17
            cpi r17, 1 << 7 | 8
            brne prescaler
        halt:
            rjmp halt
        "
    );
    compare(program);
}
