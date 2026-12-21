; Directed test of instruction forms that compiled C rarely or never uses.
; It is compared instruction by instruction against simavr, so it only needs
; to execute each form with interesting operands, not check results itself.
;
; GPIOR0 (I/O address 0x1E) is a general-purpose register with no hardware
; behind it, which makes it safe for the I/O bit instructions.

GPIOR0 = 0x1E

; Two bytes of RAM for stores. Built for a chip with less RAM than the
; ATmega328P, the build gives another address.
#ifndef SCRATCH
#define SCRATCH 0x0500
#endif

.section .text
.global _start
_start:
    ; ---- all pointer load and store modes ----
    ldi r26, 0x10
    ldi r27, 0x02           ; X = 0x0210
    ldi r28, 0x10
    ldi r29, 0x03           ; Y = 0x0310
    ldi r30, 0x10
    ldi r31, 0x04           ; Z = 0x0410
    ldi r16, 0xA1
    ldi r17, 0xB2
    ldi r18, 0xC3
    st X, r16
    st X+, r17
    st X+, r18
    st -X, r16
    st -X, r18
    st Y+, r16
    st Y+, r17
    st -Y, r18
    std Y+0, r17
    std Y+1, r16
    std Y+63, r18
    st Z+, r18
    st Z+, r16
    st -Z, r17
    std Z+0, r16
    std Z+33, r17
    std Z+63, r18
    ld r0, X
    ld r1, X+
    ld r2, X+
    ld r3, -X
    ld r4, -X
    ld r5, Y+
    ld r6, Y+
    ld r7, -Y
    ld r8, -Y
    ldd r9, Y+1
    ldd r10, Y+63
    ld r11, Z+
    ld r12, Z+
    ld r13, -Z
    ld r14, -Z
    ldd r15, Z+33
    ldd r19, Z+63
    lds r20, 0x0210
    sts SCRATCH, r20

    ; ---- program memory reads ----
    ldi r30, lo8(table)
    ldi r31, hi8(table)
    lpm
    lpm r21, Z
    lpm r22, Z+
    lpm r23, Z+
    lpm r24, Z+
    adiw r30, 1
    lpm r25, Z

    ; ---- multiplies, including the fractional and mixed-sign forms ----
    ldi r16, 0x80
    ldi r17, 0x80
    mul r16, r17
    muls r16, r17
    mulsu r16, r17
    fmul r16, r17
    fmuls r16, r17
    fmulsu r16, r17
    ldi r18, 0xC0
    ldi r19, 0x40
    mulsu r18, r19
    fmul r18, r19
    fmuls r18, r19
    fmulsu r18, r19
    fmulsu r19, r18
    ldi r20, 0xFF
    ldi r21, 0x00
    fmul r20, r20
    fmuls r20, r20
    fmulsu r20, r20
    fmul r20, r21
    muls r20, r21

    ; ---- I/O bit instructions, with skips over one and two words ----
    sbi GPIOR0, 0
    sbi GPIOR0, 7
    cbi GPIOR0, 0
    sbic GPIOR0, 0          ; bit clear: skips one word
    inc r16
    sbic GPIOR0, 7          ; bit set: no skip
    inc r16
    sbis GPIOR0, 7          ; bit set: skips two words
    sts SCRATCH + 1, r16
    sbis GPIOR0, 0          ; bit clear: no skip
    lds r17, SCRATCH
    sbic GPIOR0, 3          ; bit clear: skips two words
    jmp _start
    in r22, GPIOR0
    out GPIOR0, r20
    cbi GPIOR0, 4

    ; ---- register skips over one and two words ----
    cpse r16, r16
    call _start
    cpse r16, r17
    nop
    sbrc r21, 0
    jmp _start
    sbrs r20, 7
    lds r1, 0x0100
    sbrs r21, 0
    nop

    ; ---- calls, returns and the flag instructions ----
    rcall leaf
    call leaf
    ldi r30, pm_lo8(leaf)
    ldi r31, pm_hi8(leaf)
    icall
    ldi r30, pm_lo8(after_ijmp)
    ldi r31, pm_hi8(after_ijmp)
    ijmp
    nop
after_ijmp:
    ldi r16, pm_lo8(after_reti)
    push r16
    ldi r16, pm_hi8(after_reti)
    push r16
    reti                    ; returns to after_reti and sets I
    nop
after_reti:
    cli
    sec
    sez
    sen
    sev
    ses
    seh
    set
    in r23, 0x3F
    clc
    clz
    cln
    clv
    cls
    clh
    clt
    in r24, 0x3F
    ldi r25, 0x55
    bst r25, 0
    bld r24, 7
    bst r25, 1
    bld r25, 6
    swap r25
    wdr
    nop

    ; ---- every conditional branch, taken and not taken ----
    ldi r16, 0x7F
    ldi r17, 0x01
    add r16, r17            ; 0x80: N and V set, S clear, H set
    brcs 1f
    brcc 1f
1:  breq 2f
    brne 2f
2:  brmi 3f
    brpl 3f
3:  brvs 4f
    brvc 4f
4:  brlt 5f
    brge 5f
5:  brhs 6f
    brhc 6f
6:  brts 7f
    brtc 7f
7:  brie 8f
    brid 8f
8:  sub r16, r16            ; Z set, others clear
    brne 9f
    breq 9f
9:  brpl 10f
    brmi 10f
10: brvc 11f
    brvs 11f
11: brge 12f
    brlt 12f
12: brhc 13f
    brhs 13f
13: rjmp 14f
    nop
14: jmp done
    nop
done:
    rjmp done

leaf:
    inc r2
    ret

table:
    .byte 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC
