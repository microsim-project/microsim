; EEPROM reads, with the contents from the .eeprom section. Microsim and
; Microchip's core are compared after every step.
;
; 1. Reads by SBI and by OUT, from both ends of the EEPROM and the middle.
;    Each halts the CPU for four cycles.
; 2. EEAR read back after 0xFF is written to both bytes: only the bits that
;    address the EEPROM stay.
; 3. EECR read back after EEPM is written with a read, and after EEPE is
;    written without EEMPE, which does nothing.
; 4. EEDR written by software, then replaced by a read.
; 5. The EEPROM Ready interrupt enabled, with a read in between: the
;    handler runs after every instruction until EERIE is cleared.
;
; r2 to r7 get the bytes read. r8 to r12 get EEARH, EEARL, EECR twice and
; EEDR. r20 counts the EEPROM Ready interrupts, and r21 gets one more read
; made with them enabled.

EECR = 0x1F
EEDR = 0x20
EEARL = 0x21
EEARH = 0x22
EERIE = 3
EERE = 0

.section .eeprom, "aw", @progbits
    .byte 0x11, 0x22, 0x33
    .org 0x100
    .byte 0x5A
    .org 0x1FF
    .byte 0xA5

.section .text
.global _start
_start:
    jmp main
.org 22 * 4
    jmp ee_ready

ee_ready:
    inc r20
    reti

; Read the byte at \address into \register, by SBI.
.macro read register, address
    ldi r16, hi8(\address)
    out EEARH, r16
    ldi r16, lo8(\address)
    out EEARL, r16
    sbi EECR, EERE
    in \register, EEDR
.endm

main:
    ; 1.
    read r2, 0x000
    read r3, 0x002
    read r4, 0x100
    read r5, 0x1FF
    read r6, 0x080
    ldi r16, 1
    out EEARL, r16
    out EECR, r16
    in r7, EEDR

    ; 2.
    ldi r16, 0xFF
    out EEARH, r16
    out EEARL, r16
    in r8, EEARH
    in r9, EEARL

    ; 3.
    ldi r16, 0x31
    out EECR, r16
    in r10, EECR
    ldi r16, 0x02
    out EECR, r16
    in r11, EECR

    ; 4.
    ldi r16, 0x07
    out EEDR, r16
    in r12, EEDR
    read r12, 0x001

    ; 5.
    ldi r16, 1 << EERIE
    out EECR, r16
    sei
    nop
    read r21, 0x100
    nop
    cbi EECR, EERIE
    nop
    nop
    cli

done:
    rjmp done
