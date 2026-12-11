@ Directed instruction test for the Cortex-M0+ core: every ARMv6-M
@ instruction, with the edge cases of flags and shift amounts. Compared
@ step by step against Unicorn, so it only needs to run, not check itself.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    .section .vectors, "a"
    .word _stack_top
    .word reset

    .text
    .thumb_func
    .global reset
reset:
    @ Immediate moves, adds and compares around the flag edges.
    movs r0, #0
    movs r1, #255
    adds r2, r1, #7
    subs r3, r0, #1
    cmp r0, #0
    cmp r1, #200
    adds r1, #200
    subs r1, #255
    ldr r4, =0x7fffffff
    adds r5, r4, #1         @ signed overflow
    ldr r4, =0x80000000
    subs r5, r4, #1         @ signed overflow the other way
    ldr r6, =0xffffffff
    adds r5, r6, r6         @ carry out
    adds r5, r6, #1         @ zero with carry
    subs r5, r0, r0
    subs r5, r6, r4

    @ Shifts by immediates, including the encodings that mean 32.
    ldr r0, =0x80000001
    lsls r1, r0, #0
    lsls r1, r0, #1
    lsls r1, r0, #31
    lsrs r1, r0, #1
    lsrs r1, r0, #31
    lsrs r1, r0, #32
    asrs r1, r0, #1
    asrs r1, r0, #31
    asrs r1, r0, #32
    ldr r0, =0x40000002
    asrs r1, r0, #32
    lsrs r1, r0, #32

    @ Shifts and rotates by registers, with amounts 0, 1, 31, 32, 33, 255
    @ and one whose bottom byte is small but the rest is not.
    ldr r7, =shift_amounts
    movs r6, #0
1:  ldrb r2, [r7, r6]
    ldr r0, =0x80000001
    lsls r0, r2
    ldr r0, =0x80000001
    lsrs r0, r2
    ldr r0, =0x80000001
    asrs r0, r2
    ldr r0, =0x40000002
    asrs r0, r2
    ldr r0, =0x80000001
    rors r0, r2
    adds r6, #1
    cmp r6, #9
    bne 1b
    ldr r2, =0x00000104     @ bottom byte 4
    ldr r0, =0x12345678
    lsls r0, r2
    rors r0, r2

    @ The register-register data processing group.
    ldr r0, =0xf0f0f0f0
    ldr r1, =0x0ff00ff0
    movs r2, r0
    ands r2, r1
    movs r2, r0
    eors r2, r1
    movs r2, r0
    orrs r2, r1
    movs r2, r0
    bics r2, r1
    mvns r2, r1
    tst r0, r1
    tst r1, r1
    cmp r0, r1
    cmn r0, r1
    rsbs r2, r1, #0
    movs r3, #0
    rsbs r2, r3, #0
    movs r2, r0
    muls r2, r1, r2
    movs r2, #0
    muls r2, r0, r2

    @ ADCS and SBCS with the carry clear and set.
    movs r2, #0
    cmp r2, #1              @ carry clear
    movs r2, r0
    adcs r2, r1
    movs r2, r0
    sbcs r2, r1
    cmp r2, r2              @ carry set
    movs r2, r0
    adcs r2, r1
    movs r2, r0
    sbcs r2, r1
    ldr r3, =0xffffffff
    cmp r2, r2
    movs r2, #0
    adcs r2, r3             @ 0 + -1 + 1: zero with carry
    ldr r3, =0x7fffffff
    movs r2, #0
    cmp r2, #1
    movs r2, #0
    sbcs r2, r3

    @ Three-register and small-immediate adds and subtracts.
    movs r0, #5
    movs r1, #7
    adds r2, r0, r1
    subs r2, r0, r1
    adds r2, r0, #7
    subs r2, r0, #7
    subs r2, r0, #5

    @ High registers: ADD, MOV, CMP.
    ldr r0, =0x12345678
    mov r8, r0
    mov r9, r8
    add r9, r0
    add r0, r9
    mov r10, r9
    cmp r10, r9
    cmp r8, r0
    cmp r0, r8
    mov r11, sp
    add r11, sp
    mov r12, r11
    add r1, sp, #16
    add sp, r1              @ low bits of SP stay clear
    mov sp, r11
    ldr r0, =_stack_top
    mov sp, r0
    mov r1, pc
    add r1, pc

    @ Extends and byte reversals.
    ldr r0, =0x89abcdef
    sxtb r1, r0
    sxth r1, r0
    uxtb r1, r0
    uxth r1, r0
    rev r1, r0
    rev16 r1, r0
    revsh r1, r0
    ldr r0, =0x0000807f
    revsh r1, r0
    sxtb r1, r0
    sxth r1, r0

    @ Loads and stores, all sizes and addressing forms.
    ldr r7, =0x20000000
    ldr r0, =0x8081f2f3
    str r0, [r7]
    str r0, [r7, #124]
    strh r0, [r7, #8]
    strh r0, [r7, #62]
    strb r0, [r7, #12]
    strb r0, [r7, #31]
    ldr r1, [r7]
    ldr r1, [r7, #124]
    ldrh r1, [r7, #8]
    ldrh r1, [r7, #62]
    ldrb r1, [r7, #12]
    ldrb r1, [r7, #31]
    movs r6, #4
    str r0, [r7, r6]
    movs r6, #20
    strh r0, [r7, r6]
    movs r6, #23
    strb r0, [r7, r6]
    movs r6, #4
    ldr r1, [r7, r6]
    movs r6, #20
    ldrh r1, [r7, r6]
    ldrsh r1, [r7, r6]
    movs r6, #23
    ldrb r1, [r7, r6]
    ldrsb r1, [r7, r6]
    movs r6, #22
    ldrsb r1, [r7, r6]
    ldr r1, literal
    adr r2, literal
    ldr r1, [r2]

    @ SP-relative loads and stores, and SP arithmetic.
    sub sp, #16
    str r0, [sp]
    str r7, [sp, #12]
    ldr r1, [sp, #12]
    add r2, sp, #8
    add r2, sp, #1020
    add sp, #16
    sub sp, #508
    add sp, #508

    @ Multiple loads and stores, with and without writeback.
    movs r0, #1
    movs r1, #2
    movs r2, #3
    movs r3, #4
    ldr r7, =0x20000040
    stmia r7!, {r0-r3}
    ldr r7, =0x20000040
    ldmia r7!, {r4-r6}
    ldr r7, =0x20000040
    ldmia r7, {r0, r7}      @ base in the list: no writeback
    ldr r7, =0x20000040
    stmia r7!, {r7}         @ the base as the lowest register stores its old value
    ldr r7, =0x20000040
    ldmia r7!, {r0}

    @ Stack.
    push {r0-r7}
    push {r0, lr}
    pop {r1, r2}
    pop {r0-r7}

    @ Calls and returns.
    bl call_lr
    ldr r0, =call_pop
    blx r0
    ldr r0, =call_bx
    blx r0
    adr r0, mov_target
    adds r0, #1
    mov pc, r0
    .align 2
mov_target:
    movs r1, #0
    add pc, r1              @ to its own address + 4, past one NOP
    nop
    nop

    @ Every condition, taken and not taken.
    ldr r7, =flag_values
    movs r6, #0
2:  ldr r0, [r7, r6]
    msr apsr_nzcvq, r0
    beq 3f
3:  bne 3f
3:  bcs 3f
3:  bcc 3f
3:  bmi 3f
3:  bpl 3f
3:  bvs 3f
3:  bvc 3f
3:  bhi 3f
3:  bls 3f
3:  bge 3f
3:  blt 3f
3:  bgt 3f
3:  ble 3f
3:  mrs r1, apsr
    adds r6, #4
    cmp r6, #64
    bne 2b

    @ Special registers and barriers.
    mrs r0, msp
    mrs r1, psp
    mrs r2, primask
    mrs r3, control
    mrs r4, xpsr
    mrs r4, ipsr
    mrs r4, epsr
    mrs r4, iapsr
    cpsid i
    mrs r2, primask
    cpsie i
    mrs r2, primask
    movs r0, #1
    msr primask, r0
    mrs r2, primask
    movs r0, #0
    msr primask, r0
    ldr r0, =0x20001000
    msr psp, r0
    movs r0, #2
    msr control, r0         @ thread mode now uses the process stack
    isb
    push {r0, r1}
    mov r1, sp
    mrs r2, psp
    mrs r3, msp
    pop {r0, r1}
    movs r0, #0
    msr control, r0
    isb
    mov r1, sp
    dsb
    dmb
    nop
    yield
    sev

done:
    b done

call_lr:
    bx lr
    .thumb_func
call_pop:
    push {r4, lr}
    movs r4, #9
    pop {r4, pc}
    .thumb_func
call_bx:
    mov r0, lr
    bx r0

    .align 2
literal:
    .word 0xdeadbeef
shift_amounts:
    .byte 0, 1, 2, 31, 32, 33, 64, 128, 255
    .align 2
flag_values:
    .word 0x00000000, 0x10000000, 0x20000000, 0x30000000
    .word 0x40000000, 0x50000000, 0x60000000, 0x70000000
    .word 0x80000000, 0x90000000, 0xa0000000, 0xb0000000
    .word 0xc0000000, 0xd0000000, 0xe0000000, 0xf0000000
    .ltorg
