; Directed test of what only a chip with more than 128 kB of flash does: the
; ATmega2560's three-byte return addresses, EICALL, EIJMP and ELPM. It is
; compared instruction by instruction against simavr and Microchip's
; simulator, so it only needs to run each case, not check results itself.
;
; build.sh links .far at byte 0x30000, word 0x18000, which only EIND
; reaches, and .table at byte 0xFFFC, so that the table runs across the
; 64 kB that Z reaches. The interrupt taken above 128 kB is EE READY, which
; no timer decides the time of.

RAMPZ = 0x3B                ; I/O addresses, DS40002211A chapter 33
EIND = 0x3C
EECR = 0x1F
EERIE = 3

.section .text
.global _start
_start:
    jmp main
    .org 30 * 4             ; EE READY, vector 31 of table 14-1
    jmp ee_ready

; Section 9.2.1.3: "The EEPROM Ready interrupt generates a constant
; interrupt when EEPE is cleared", so the handler disables it.
ee_ready:
    inc r25
    cbi EECR, EERIE
    reti

main:
    ; ---- ELPM across the 64 kB boundary ----
    ldi r16, 0
    out RAMPZ, r16
    ldi r30, 0xFE
    ldi r31, 0xFF           ; RAMPZ:Z = 0x0FFFE
    elpm r2, Z+
    elpm r3, Z+             ; carries into RAMPZ
    elpm r4, Z+
    elpm r5, Z
    elpm                    ; r0
    in r6, RAMPZ
    ldi r16, 3
    out RAMPZ, r16
    ldi r30, 0xFE
    ldi r31, 0xFF
    elpm r7, Z+             ; the last bytes of flash
    elpm r8, Z

    ; ---- EICALL and RET, and CALL within the far section ----
    ldi r16, 1
    out EIND, r16
    ldi r30, lo8(pm(far_call))
    ldi r31, hi8(pm(far_call))
    eicall
    ; ---- EIJMP there and JMP back ----
    ldi r30, lo8(pm(far_jump))
    ldi r31, hi8(pm(far_jump))
    eijmp
back:
    ; ---- an interrupt taken above 128 kB ----
    ldi r30, lo8(pm(far_wait))
    ldi r31, hi8(pm(far_wait))
    eicall
    cli
done:
    rjmp done

.section .far, "ax", @progbits
far_call:
    in r20, 0x3D            ; SPL, with three bytes pushed
    call far_leaf
    rcall far_leaf
    ret
far_leaf:
    in r21, 0x3D
    ret
far_jump:
    ldi r22, 0x5A
    jmp back
far_wait:
    ldi r25, 0
    sei
    sbi EECR, EERIE         ; pending at once: no write is in progress
1:  cpi r25, 1
    brlo 1b
    sbi EECR, EERIE         ; and once more, from another instruction
    nop
    nop
    cli
    ret

.section .table, "a", @progbits
    .byte 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88
