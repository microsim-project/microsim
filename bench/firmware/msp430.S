; Startup for C programs on the bare machine: copy .data, clear .bss, call main,
; then stop on a jump to itself, which the simulator reads as the end.
        .section .start, "ax"
        .global _start
_start:
        mov     #_stack_top, r1
        mov     #_data_start, r12
        mov     #_data_load, r13
1:      cmp     #_data_end, r12
        jhs     2f
        mov     @r13+, 0(r12)
        incd    r12
        jmp     1b
2:      mov     #_bss_start, r12
3:      cmp     #_bss_end, r12
        jhs     4f
        clr     0(r12)
        incd    r12
        jmp     3b
4:      call    #main
        jmp     .

; The compiler asks for parts of its own start-up code, which this one replaces.
        .global __crt0_call_exit, __crt0_init_bss, __crt0_movedata
        .set    __crt0_call_exit, 0
        .set    __crt0_init_bss, 0
        .set    __crt0_movedata, 0

        .section .vector, "a"
        .word   _start
