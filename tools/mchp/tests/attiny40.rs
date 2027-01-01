//! Microsim's ATtiny40 against Microchip's simulator core for it, as
//! [`compare`] does. The instructions of the reduced core are compared in
//! `attiny10.rs`.
//!
//! A disagreement is a mistake on one side. The datasheet, doc8263B, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny40::device;
use microsim_avr::cpu::Reduced;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_mchp::Model;

use crate::attiny::Chip;

/// Run the program `elf` on both, with the inputs low on ours, as they are in
/// Microchip's core.
fn compare(elf: &[u8]) {
    let chip = Chip {
        device: device(),
        model: Model::attiny40,
        // Figure 5-1.
        ram: 0x0040..=0x013F,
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
            ("PB3", 0.0),
            ("PC0", 0.0),
            ("PC1", 0.0),
            ("PC2", 0.0),
            ("PC4", 0.0),
            ("PC5", 0.0),
        ],
        // Section 4.4: r16 to r31.
        first_register: 16,
        unprogram: &[],
    };
    let result = crate::attiny::compare::<Reduced>(&chip, elf, &[]);
    result.unwrap_or_else(|why| panic!("{why}"));
}

/// SRAM of 256 bytes, and a stack that starts at its end and goes on below
/// 0x100 (section 4.8.2).
#[test]
fn the_stack_and_sram_agree_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            in r16, 0x3D
            in r17, 0x3E
            push r16
            push r17
            pop r18
            pop r19
            ldi r30, 0x3F
            ldi r31, 1
            st Z, r17
            ld r20, Z
            ldi r20, 65
        fill:
            push r20
            dec r20
            brne fill
            in r21, 0x3D
            in r22, 0x3E
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// The table of section 4.8.2 has the bits of SPH as read only. The program can
/// write them in both.
#[test]
fn sph_can_be_written_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            ldi r16, 0
            out 0x3E, r16
            in r17, 0x3E
            ldi r16, 0xC0
            out 0x3D, r16
            push r16
            in r18, 0x3D
            in r19, 0x3E
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Table 5-1: what RAMAR and RAMDR are of the data space, at both ends of both
/// parts of SRAM, and with an instruction that tests a bit.
#[test]
fn the_ram_interface_agrees_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            ldi r20, 0x40
            ldi r21, 0xFF
            ldi r22, 0x00
            ldi r23, 0x3F
            ldi r16, 0x11
            out 0x20, r20
            out 0x1F, r16
            ldi r16, 0x22
            out 0x20, r21
            out 0x1F, r16
            ldi r16, 0x33
            out 0x20, r22
            out 0x1F, r16
            ldi r16, 0x44
            out 0x20, r23
            out 0x1F, r16
            in r17, 0x1F
            in r18, 0x20
            sbic 0x1F, 7
            ldi r25, 1
            sbis 0x1F, 6
            ldi r25, 2
            in r19, 0x1F
            ldi r30, 0x00
            ldi r31, 1
            ld r24, Z
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// SBI and CBI on RAMDR replace the byte in Microchip's core, where section 5.3
/// has them "only operate on the specified bit". They are a fault in Microsim.
#[test]
fn sbi_and_cbi_on_ramdr_replace_the_byte_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            ldi r20, 0x80
            out 0x20, r20
            ldi r16, 0x44
            out 0x1F, r16
            sbi 0x1F, 7
            in r17, 0x1F
            out 0x1F, r16
            cbi 0x1F, 2
            in r18, 0x1F
        halt:
            rjmp halt
        "
    );
    let mut model = Model::attiny40().unwrap();
    for segment in &elf_parse(program, EM_AVR).unwrap() {
        model.flash_load(segment.addr, &segment.data);
    }
    model.reset();
    for _ in 0..10 {
        model.step();
    }
    assert_eq!(model.registers()[17..19], [0x80, 0x04]);
}

/// Timer/Counter0 in fast PWM up to OCR0A, with an interrupt at the top and one
/// at each compare match, whose handlers read the counter. Table 9-1: vectors
/// 11 to 13.
#[test]
fn the_interrupts_of_timer_0_come_when_microchips_core_has_them() {
    let program = avr_asm!(
        mcu = "attiny40",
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

/// Timer/Counter1 in 8 bits, which overflows, and then in CTC mode up to OCR1A,
/// with the interrupts of its compare matches and overflow. Table 9-1: vectors
/// 8 to 10.
#[test]
fn the_interrupts_of_timer_1_come_when_microchips_core_has_them() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            rjmp main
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
            reti
            reti
            reti
        overflow:
            inc r20
            in r22, 0x23
            reti
        match_a:
            inc r21
            in r22, 0x23
            reti
        match_b:
            in r24, 0x23
            reti
        main:
            ldi r16, 150
            out 0x22, r16
            ldi r16, 97
            out 0x21, r16
            ldi r16, 0b111000
            out 0x26, r16
            ldi r16, 0b001
            out 0x24, r16
            sei
        loop:
            in r18, 0x25
            cpi r20, 3
            brlo loop
            cli
            ldi r16, 0b1001
            out 0x24, r16
            ldi r20, 0
            sei
        again:
            in r18, 0x25
            cpi r21, 8
            brlo again
            cli
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Timer/Counter1 in 16 bits, up to a compare match with OCR1B and OCR1A and
/// over its overflow.
#[test]
fn timer_1_in_16_bits_agrees_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            rjmp main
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
            reti
            reti
            reti
        overflow:
            inc r20
            in r22, 0x23
            in r23, 0x27
            reti
        match_a:
            inc r21
            in r24, 0x23
            in r25, 0x27
            reti
        match_b:
            inc r19
            reti
        main:
            ldi r16, 0x80
            out 0x24, r16
            ldi r16, 0xFF
            out 0x27, r16
            ldi r16, 0x00
            out 0x23, r16
            ldi r16, 0xFF
            out 0x21, r16
            ldi r16, 0x80
            out 0x22, r16
            ldi r16, 0b111000
            out 0x26, r16
            ldi r16, 0x81
            out 0x24, r16
            sei
        loop:
            in r18, 0x25
            cpi r20, 1
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Section 13.3.1: PSR in TCCR0B resets the prescaler of both timers, and with
/// TSM it holds them.
#[test]
fn tsm_and_psr_act_on_both_timers_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
        "
            ldi r16, 0b010
            out 0x18, r16
            out 0x24, r16
            ldi r20, 11
        first:
            dec r20
            brne first
            ldi r17, 0b010010
            out 0x18, r17
            in r18, 0x17
            in r19, 0x23
            in r21, 0x18
            ldi r20, 9
        second:
            in r18, 0x17
            in r19, 0x23
            dec r20
            brne second
            ldi r17, 0b110010
            out 0x18, r17
            in r21, 0x18
            ldi r20, 9
        held:
            in r18, 0x17
            in r19, 0x23
            dec r20
            brne held
            out 0x18, r16
            ldi r20, 9
        last:
            in r18, 0x17
            in r19, 0x23
            dec r20
            brne last
            in r21, 0x18
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// The registers whose bits are the ATtiny40's own, after ones are written to
/// each, and then zeros, so that no output drives against the inputs' sources.
///
/// DDRC, PORTC and PUEC are without their bit 3, that of the RESET pin, which
/// reads as written in Microchip's core and as 0 in Microsim (see the same test
/// of the ATtiny10).
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn registers_read_back_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny40",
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
            out 0x05, r16
            in r17, 0x05
            out 0x05, r18
            st X+, r17
            out 0x06, r16
            in r17, 0x06
            out 0x06, r18
            st X+, r17
            out 0x07, r16
            in r17, 0x07
            out 0x07, r18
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
            out 0x1A, r16
            in r17, 0x1A
            out 0x1A, r18
            st X+, r17
            out 0x1C, r19
            in r17, 0x1C
            out 0x1C, r18
            st X+, r17
            out 0x1D, r19
            in r17, 0x1D
            out 0x1D, r18
            st X+, r17
            out 0x1E, r19
            in r17, 0x1E
            out 0x1E, r18
            st X+, r17
            out 0x21, r16
            in r17, 0x21
            out 0x21, r18
            st X+, r17
            out 0x22, r16
            in r17, 0x22
            out 0x22, r18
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
        mcu = "attiny40",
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
