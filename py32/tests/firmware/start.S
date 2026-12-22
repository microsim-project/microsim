@ Startup for C programs on the PY32F030: the vector table and calling main.
@ The programs have no .data or .bss.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    .section .vectors, "a"
    .word _stack_top
    .word main
    .word default_handler  @ NMI
    .word default_handler  @ HardFault
    .rept 7
    .word 0
    .endr
    .word default_handler  @ SVC
    .word 0, 0
    .word default_handler  @ PendSV
    .word SysTick_Handler
    .rept 32
    .word default_handler
    .endr

    .text
    .thumb_func
default_handler:
    b default_handler
