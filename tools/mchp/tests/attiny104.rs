//! Microsim's ATtiny102 and ATtiny104 against Microchip's simulator cores for
//! them, as [`compare`] does. The instructions of the reduced core are compared
//! in `attiny10.rs`. The chips differ in their pins alone, so that both run
//! each program.
//!
//! A disagreement is a mistake on one side. The datasheet, doc42505D, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::cpu::Reduced;
use microsim_avr::{attiny102, attiny104};
use microsim_mchp::Model;

use crate::attiny::{Chip, cycles_to_halt};

/// Both chips, with the inputs low on ours, as they are in Microchip's cores,
/// but for PB2, on which the USART sends.
fn chips() -> [Chip; 2] {
    [
        Chip {
            device: attiny102::device(),
            model: Model::attiny102,
            // Figure 9-1.
            ram: 0x0040..=0x005F,
            volts: &[("PA0", 0.0), ("PA1", 0.0), ("PB1", 0.0), ("PB3", 0.0)],
            // Section 8.6: r16 to r31.
            first_register: 16,
            unprogram: &[],
        },
        Chip {
            device: attiny104::device(),
            model: Model::attiny104,
            ram: 0x0040..=0x005F,
            volts: &[
                ("PA0", 0.0),
                ("PA1", 0.0),
                ("PA3", 0.0),
                ("PA4", 0.0),
                ("PA5", 0.0),
                ("PA6", 0.0),
                ("PA7", 0.0),
                ("PB0", 0.0),
                ("PB1", 0.0),
                ("PB3", 0.0),
            ],
            first_register: 16,
            unprogram: &[],
        },
    ]
}

/// Run the program `elf` on both sides of both chips.
fn compare(elf: &[u8]) {
    for chip in chips() {
        let result = crate::attiny::compare::<Reduced>(&chip, elf, &[]);
        result.unwrap_or_else(|why| panic!("{}: {why}", chip.device.name));
    }
}

/// SRAM of 32 bytes, and a stack that starts at its end (section 8.8).
#[test]
fn the_stack_and_sram_agree_with_microchips_cores() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            in r16, 0x3D
            in r17, 0x3E
            push r16
            ldi r18, 0x5A
            push r18
            pop r19
            pop r20
            ldi r30, 0x40
            ldi r31, 0
            st Z, r18
            ld r21, Z+
            ldi r30, 0x5F
            ld r22, -Z
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Flash is in data memory from 0x4000 on (section 9.3).
#[test]
fn flash_reads_as_data_as_in_microchips_cores() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            ldi r30, 0
            ldi r31, 0x40
            ld r16, Z+
            ld r17, Z+
            ld r18, Z
            ldi r30, 0xFE
            ldi r31, 0x43
            ld r19, Z+
            ld r20, Z
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Timer/Counter0 in fast PWM up to ICR0, with an interrupt at the top and one
/// at each compare match, whose handlers read the counter. Table 13-1: vectors
/// 6 to 8.
#[test]
fn the_interrupts_of_timer_0_come_when_microchips_cores_have_them() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            rjmp main
            reti
            reti
            reti
            reti
            rjmp overflow
            rjmp match_a
            rjmp match_b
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
            in r22, 0x28
            in r23, 0x29
            reti
        match_a:
            inc r21
            in r22, 0x28
            in r23, 0x29
            reti
        match_b:
            in r24, 0x28
            in r25, 0x29
            reti
        main:
            ldi r16, 0b10
            out 0x2E, r16
            ldi r16, 0b11000
            out 0x2D, r16
            ldi r16, 1
            out 0x23, r16
            ldi r16, 0
            out 0x22, r16
            out 0x27, r16
            out 0x25, r16
            ldi r16, 40
            out 0x26, r16
            ldi r16, 97
            out 0x24, r16
            ldi r16, 0b111
            out 0x2B, r16
            ldi r16, 0b11001
            out 0x2D, r16
            sei
        loop:
            in r18, 0x2A
            cpi r20, 6
            brlo loop
            cli
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// The USART sends two frames at each of two speeds, polled by UDRE0 and TXC0.
const SEND: &[u8] = avr_asm!(
    mcu = "attiny104",
    "
            ldi r20, 0\n            ldi r21, 1 << 3\n            ldi r22, 1 << 6\n        speed:\n            out 0x09, r20\n            out 0x0D, r21\n            ldi r17, 0xA5\n            out 0x08, r17\n        empty:\n            in r18, 0x0E\n            sbrs r18, 5\n            rjmp empty\n            out 0x08, r20\n        sent:\n            in r18, 0x0E\n            sbrs r18, 6\n            rjmp sent\n            out 0x0E, r22\n            subi r20, 0xFD\n            cpi r20, 6\n            brne speed\n        halt:\n            rjmp halt\n    "
);

/// Table 15-1: a bit takes 16 (UBRR0 + 1) cycles. The first frame starts up to
/// a bit apart, as the test of the ATtiny4313 of a known disagreement over UDRE
/// has it, so that the frames have to end within a bit of each other.
#[test]
fn frames_take_as_long_as_in_microchips_cores() {
    for chip in chips() {
        let [ours, theirs] = cycles_to_halt::<Reduced>(&chip, SEND, &[]);
        let what = format!("{}: {ours} and {theirs}", chip.device.name);
        // Bits of 16 and of 64 cycles.
        assert!(ours.abs_diff(theirs) <= 16 + 64, "{what}");
        assert!((20 * 80..22 * 80 + 100).contains(&ours), "{what}");
    }
}

/// The registers whose bits are these chips' own, after ones are written to
/// each, and then zeros, so that no output drives against the inputs' sources.
///
/// DDRA, PORTA and PUEA are without their bit 2, that of the RESET pin, which
/// reads as written in Microchip's core and as 0 in Microsim (see the same test
/// of the ATtiny10).
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn registers_read_back_as_in_microchips_cores() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            ldi r26, 0x40
            ldi r27, 0
            ldi r18, 0
            ldi r19, 0xFB
            ldi r16, 0xFF
            out 0x01, r19
            in r17, 0x01
            out 0x01, r18
            st X+, r17
            out 0x02, r19
            in r17, 0x02
            out 0x02, r18
            st X+, r17
            out 0x03, r19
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
            out 0x0F, r16
            in r17, 0x0F
            out 0x0F, r18
            st X+, r17
            out 0x10, r16
            in r17, 0x10
            out 0x10, r18
            st X+, r17
            out 0x12, r16
            in r17, 0x12
            out 0x12, r18
            st X+, r17
            out 0x13, r16
            in r17, 0x13
            out 0x13, r18
            st X+, r17
            out 0x15, r16
            in r17, 0x15
            out 0x15, r18
            st X+, r17
            out 0x16, r16
            in r17, 0x16
            out 0x16, r18
            st X+, r17
            out 0x17, r16
            in r17, 0x17
            out 0x17, r18
            st X+, r17
            out 0x1B, r16
            in r17, 0x1B
            out 0x1B, r18
            st X+, r17
            out 0x1C, r16
            in r17, 0x1C
            out 0x1C, r18
            st X+, r17
            out 0x1E, r16
            in r17, 0x1E
            out 0x1E, r18
            st X+, r17
            out 0x23, r16
            in r17, 0x23
            out 0x23, r18
            st X+, r17
            out 0x25, r16
            in r17, 0x25
            out 0x25, r18
            st X+, r17
            out 0x27, r16
            in r17, 0x27
            out 0x27, r18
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

/// Table 19-1: a conversion takes 15 cycles of the ADC's clock. The program
/// converts three times for each ADPS, and polls ADSC for the last two.
///
/// The first conversion takes 26 cycles by the table, and 29 in Microchip's
/// cores, so that the program only waits until it is over in both.
#[test]
fn conversions_take_as_long_as_in_microchips_cores() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            ldi r16, 0xD8
            out 0x3C, r16
            ldi r16, 0
            out 0x36, r16
            ldi r17, 1 << 7 | 1
        prescaler:
            out 0x1D, r17
            sbi 0x1D, 6
            ldi r20, 5
            ldi r21, 0
        delay:
            dec r21
            brne delay
            dec r20
            brne delay
            ldi r20, 2
        again:
            sbi 0x1D, 6
        wait:
            sbic 0x1D, 6
            rjmp wait
            in r18, 0x1D
            in r19, 0x19
            in r19, 0x1A
            dec r20
            brne again
            out 0x1D, r16
            inc r17
            cpi r17, 1 << 7 | 8
            brne prescaler
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// REMAP moves ICP0 from PB2, which is high, to PA4, which is low, and back
/// (section 17.14.10). Either is an edge, which sets ICF0 as ICES0 has it.
#[test]
fn moving_icp0_to_a_pin_at_another_level_captures_as_in_microchips_cores() {
    let program = avr_asm!(
        mcu = "attiny104",
        "
            ldi r16, 1 << 2
            out 0x06, r16
            out 0x05, r16
            ldi r16, 1
            out 0x2D, r16
            nop
            nop
            nop
            nop
            ldi r18, 0xFF
            out 0x2A, r18
            ldi r17, 1 << 1
            ldi r19, 0
            out 0x2F, r17
            nop
            nop
            nop
            nop
            nop
            in r20, 0x2A
            out 0x2A, r18
            ldi r16, 0x41
            out 0x2D, r16
            nop
            nop
            nop
            nop
            out 0x2A, r18
            nop
            nop
            out 0x2F, r19
            nop
            nop
            nop
            nop
            nop
            in r21, 0x2A
        halt:
            rjmp halt
        "
    );
    compare(program);
}
