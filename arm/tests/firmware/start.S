@ Startup for C programs on the bare machine: copy .data, clear .bss, call
@ main, then stop on a branch to itself, which the emulator reads as the end.
@ Handlers a program does not define go to default_handler, which also
@ stops there.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    .section .vectors, "a"
    .word _stack_top
    .word reset
    .word NMI_Handler
    .word HardFault_Handler
    .rept 7
    .word 0
    .endr
    .word SVC_Handler
    .word 0, 0
    .word PendSV_Handler
    .word SysTick_Handler
    .rept 32
    .word default_handler
    .endr

    .macro handler name
    .weak \name
    .thumb_set \name, default_handler
    .endm
    handler NMI_Handler
    handler HardFault_Handler
    handler SVC_Handler
    handler PendSV_Handler
    handler SysTick_Handler

    .text
    .thumb_func
    .global reset
reset:
    ldr r0, =_data_start
    ldr r1, =_data_end
    ldr r2, =_data_load
1:  cmp r0, r1
    bhs 2f
    ldr r3, [r2]
    str r3, [r0]
    adds r0, #4
    adds r2, #4
    b 1b
2:  ldr r0, =_bss_start
    ldr r1, =_bss_end
    movs r2, #0
3:  cmp r0, r1
    bhs 4f
    str r2, [r0]
    adds r0, #4
    b 3b
4:
#ifdef __ARM_FP
    @ Let the code use the FPU: CPACR's CP10 and CP11 permit any access.
    ldr r0, =0xE000ED88
    ldr r1, =0x00F00000
    str r1, [r0]
    dsb
    isb
#endif
    bl main
done:
    b done

    .thumb_func
default_handler:
    b default_handler
