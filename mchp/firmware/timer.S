; Timer0 interrupts at clk/1, where the prescaler plays no part: overflow
; and both compare interrupts, taken from a busy loop and in CTC mode.
; Microsim and Microchip's core are compared after every step.
;
; It does not sleep: waking from idle takes Microchip's core two cycles more
; than the datasheet gives, which microchip/mchp/tests/compare.rs pins down.
;
; r2, r3 and r4 count the overflow, compare A and compare B interrupts.

TIFR0 = 0x15
GPIOR0 = 0x1E
TCCR0A = 0x24
TCCR0B = 0x25
OCR0A = 0x27
OCR0B = 0x28
TIMSK0 = 0x6E

.section .text
.global _start
_start:
    jmp main
    .org 14 * 4
    jmp compare_a
    jmp compare_b
    jmp overflow

compare_a:
    inc r3
    reti

compare_b:
    inc r4
    out GPIOR0, r4
    reti

overflow:
    inc r2
    reti

main:
    ldi r16, 100
    out OCR0A, r16
    ldi r16, 200
    out OCR0B, r16
    ldi r16, 7
    sts TIMSK0, r16
    ldi r16, 1
    out TCCR0B, r16         ; clk/1
    sei

    ; Four overflows in a busy loop.
busy:
    mov r16, r2
    cpi r16, 4
    brlo busy

    ; CTC mode, clearing at OCR0A = 50, until compare A has come 20 times.
    ldi r16, 50
    out OCR0A, r16
    ldi r16, 2
    out TCCR0A, r16
ctc:
    mov r16, r3
    cpi r16, 20
    brlo ctc

    cli
done:
    rjmp done
