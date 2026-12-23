; The external and pin change interrupts, with pins driven from outside:
; INT0 (PD2) and INT1 (PD3), and PCINT0 (PB0), PCINT9 (PC1) and PCINT20
; (PD4), one in each group. Microsim and Microchip's core are compared
; after every step.
;
; The test moves the firmware on from one phase to the next by toggling
; PB1, which no interrupt watches:
; 1. INT0 on any change, INT1 on a falling edge, the three pin changes.
; 2. INT0 on a low level.
; 3. INT0 off, while PD2 falls and rises.
; 4. INT0 on a rising edge: INTF0 shows the rise of phase 3. EIFR goes to
;    r20.
; 5. PCMSK2 cleared, while PD4 changes.
; Then EIFR and PCIFR go to r21 and r22.
;
; r2 to r6 count the INT0, INT1, PCINT0, PCINT1 and PCINT2 interrupts.

PINB = 0x03
EIFR = 0x1C
EIMSK = 0x1D
PCIFR = 0x1B
PCICR = 0x68
EICRA = 0x69
PCMSK0 = 0x6B
PCMSK1 = 0x6C
PCMSK2 = 0x6D

.section .text
.global _start
_start:
    jmp main
    jmp int0
    jmp int1
    jmp pcint0
    jmp pcint1
    jmp pcint2

int0:
    inc r2
    reti
int1:
    inc r3
    reti
pcint0:
    inc r4
    reti
pcint1:
    inc r5
    reti
pcint2:
    inc r6
    reti

main:
    ldi r16, 0x09           ; INT1 falling, INT0 any change
    sts EICRA, r16
    ldi r16, 0x03
    out EIMSK, r16
    ldi r16, 0x01
    sts PCMSK0, r16         ; PB0
    ldi r16, 0x02
    sts PCMSK1, r16         ; PC1
    ldi r16, 0x10
    sts PCMSK2, r16         ; PD4
    ldi r16, 0x07
    sts PCICR, r16
    sei

phase1:
    sbis PINB, 1
    rjmp phase1
    ldi r16, 0x08           ; INT1 falling, INT0 low level
    sts EICRA, r16

phase2:
    sbic PINB, 1
    rjmp phase2
    ldi r16, 0x02           ; INT1 only
    out EIMSK, r16

phase3:
    sbis PINB, 1
    rjmp phase3
    ldi r16, 0x0B           ; INT1 falling, INT0 rising
    sts EICRA, r16
    nop
    nop
    nop
    nop
    in r20, EIFR
    ldi r16, 0x01
    out EIFR, r16

phase4:
    sbic PINB, 1
    rjmp phase4
    sts PCMSK2, r1

phase5:
    sbis PINB, 1
    rjmp phase5
    cli
    in r21, EIFR
    in r22, PCIFR
done:
    rjmp done
