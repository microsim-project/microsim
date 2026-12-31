//! Microsim's ATtiny10 against Microchip's simulator core for it, as
//! [`compare`] does.
//!
//! A disagreement is a mistake on one side. The datasheet, DS40002060A, decides
//! which.

use microsim_asm::avr_asm;
use microsim_avr::attiny10::device;
use microsim_avr::cpu::Reduced;
use microsim_mchp::Model;

use crate::attiny::Chip;

/// Run the program `elf` on both, with the inputs low on ours, as they are in
/// Microchip's core.
fn compare(elf: &[u8]) {
    let chip = Chip {
        device: device(),
        model: Model::attiny10,
        // Figure 5-1.
        ram: 0x0040..=0x005F,
        volts: &[("PB0", 0.0), ("PB1", 0.0), ("PB2", 0.0)],
        // Section 4.4: r16 to r31.
        first_register: 16,
        unprogram: &[],
    };
    let result = crate::attiny::compare::<Reduced>(&chip, elf, &[]);
    result.unwrap_or_else(|why| panic!("{why}"));
}

/// Every arithmetic, logic and bit instruction of chapter 20, on each two of
/// ten values in r16 and r17, with the flags of each into the next.
#[test]
fn arithmetic_agrees_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r27, hi8(values + 0x4000)
            ldi r31, hi8(values + 0x4000)
            ldi r26, lo8(values)
        first:
            ld r16, X+
            ldi r30, lo8(values)
        second:
            ld r17, Z+
            mov r18, r16
            add r18, r17
            adc r18, r17
            sub r18, r17
            sbc r18, r17
            mov r19, r16
            subi r19, 0x35
            sbci r19, 0x81
            and r19, r17
            mov r20, r16
            or r20, r17
            eor r20, r16
            andi r20, 0x7E
            ori r20, 0x18
            com r20
            neg r20
            inc r20
            dec r20
            mov r21, r16
            cp r21, r17
            cpc r21, r17
            cpi r21, 0x80
            lsr r21
            ror r21
            asr r21
            swap r21
            lsl r21
            rol r21
            tst r21
            bst r16, 3
            bld r21, 6
            clr r22
            ser r23
            sec
            seh
            sev
            ses
            sbc r22, r17
            clc
            clh
            clv
            cls
            clz
            cln
            sez
            sen
            set
            clt
            cpi r30, lo8(end)
            brne 1f
            cpi r26, lo8(end)
            breq halt
            rjmp first
        1:  rjmp second
        halt:
            rjmp halt
        values:
            .byte 0x00, 0x01, 0x0F, 0x10, 0x35, 0x7F, 0x80, 0x81, 0xAA, 0xFF
        end:
        "
    );
    compare(program);
}

/// The branches and skips, taken and not, over one word, as LDS and STS have
/// one here.
#[test]
fn branches_and_skips_take_as_long_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r17, 1
            ldi r16, 3
        loop:
            dec r16
            brne loop
            breq 1f
            nop
        1:  cpse r16, r16
            sts 0x40, r16
            cpse r16, r17
            nop
            sbrc r16, 0
            lds r18, 0x40
            sbrs r16, 0
            nop
            sbi 0x02, 0
            sbic 0x02, 0
            nop
            sbis 0x02, 0
            nop
            cbi 0x02, 0
            sbis 0x02, 0
            nop
            rjmp halt
            nop
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Loads and stores through each pointer in each mode, LDS and STS in one word,
/// and the stack, in SRAM.
#[test]
fn loads_stores_and_the_stack_agree_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r26, 0x40
            ldi r27, 0
            ldi r28, 0x48
            ldi r29, 0
            ldi r30, 0x50
            ldi r31, 0
            ldi r16, 0x5A
            st X, r16
            st X+, r16
            inc r16
            st X+, r16
            st -X, r16
            st Y, r16
            st Y+, r16
            inc r16
            st Y+, r16
            st -Y, r16
            st Z, r16
            st Z+, r16
            inc r16
            st Z+, r16
            st -Z, r16
            ld r17, X
            ld r17, X+
            ld r17, -X
            ld r18, Y
            ld r18, Y+
            ld r18, -Y
            ld r19, Z
            ld r19, Z+
            ld r19, -Z
            sts 0x47, r16
            lds r20, 0x47
            sts 0x55, r19
            lds r21, 0x55
            push r16
            push r17
            pop r22
            pop r23
            rcall sub
            ldi r30, pm_lo8(sub)
            ldi r31, pm_hi8(sub)
            icall
            ldi r30, pm_lo8(halt)
            ldi r31, pm_hi8(halt)
            ijmp
        sub:
            push r16
            pop r24
            ret
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Section 5.1: the flash is in the data space from 0x4000. How long a load
/// from there takes is in chapter 20.
#[test]
fn a_load_from_the_flash_agrees_with_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r30, lo8(table)
            ldi r31, hi8(table + 0x4000)
            ld r16, Z
            ld r16, Z+
            ld r17, Z+
            ld r18, -Z
        halt:
            rjmp halt
        table:
            .byte 0x12, 0x34, 0x56, 0x78
        "
    );
    compare(program);
}

/// Timer 0 in fast PWM up to ICR0, with an interrupt at the top and one at
/// each compare match, whose handlers read the counter.
#[test]
fn the_interrupts_of_timer_0_come_when_microchips_core_has_them() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            rjmp main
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
            ldi r16, 0
            out 0x23, r16
            out 0x27, r16
            out 0x25, r16
            ldi r16, 150
            out 0x22, r16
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

/// The registers whose bits are the ATtiny10's own, after ones are written to
/// all of them.
///
/// PUEB is without its bit 3, that of the RESET pin. It reads as written in
/// Microchip's core and as 0 in Microsim, as the bits of that pin do on every
/// chip. DS40002061B section 14.3.2 has it so for the ATmega328P, and the
/// ATtiny10's datasheet does not say.
#[test]
fn registers_read_back_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r16, 0xFF
            out 0x2B, r16
            in r17, 0x2B
            out 0x10, r16
            in r18, 0x10
            out 0x12, r16
            in r19, 0x12
            out 0x13, r16
            in r20, 0x13
            out 0x15, r16
            in r21, 0x15
            out 0x17, r16
            in r22, 0x17
            ldi r25, 0x07
            out 0x03, r25
            in r23, 0x03
            out 0x35, r16
            in r24, 0x35
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Section 4.8.1: CCP opens the protected registers for four instructions'
/// cycles. The clock's prescaler goes from 8 to 4 and stays there.
#[test]
fn ccp_opens_clkpsr_as_long_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r16, 0xD8
            ldi r17, 2
            ldi r18, 1
            out 0x3C, r16
            nop
            nop
            nop
            out 0x36, r17
            in r20, 0x36
            out 0x3C, r16
            nop
            nop
            nop
            nop
            out 0x36, r18
            in r21, 0x36
        halt:
            rjmp halt
        "
    );
    compare(program);
}

/// Table 14-1: the first conversion takes 25 cycles of the ADC's clock, the
/// next one 13. The program converts twice for each ADPS, polling ADSC, and
/// reads the flag.
#[test]
fn conversions_take_as_long_as_in_microchips_core() {
    let program = avr_asm!(
        mcu = "attiny10",
        "
            ldi r16, 0
            out 0x1B, r16
            ldi r17, 1 << 7 | 1
        prescaler:
            out 0x1D, r17
            ldi r20, 2
        again:
            sbi 0x1D, 6
        wait:
            sbic 0x1D, 6
            rjmp wait
            in r18, 0x1D
            in r19, 0x19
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
