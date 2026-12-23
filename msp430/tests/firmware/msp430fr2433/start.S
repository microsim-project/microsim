; Start the test firmware: the stack at the top of RAM, then main. The
; reset vector, vector 63 at 0FFFEh, points here, and Timer0_A3's CCR0
; vector, vector 60 at 0FFF8h, to timer0_a0. SLASE59F table 6-4.

        .section .text.start, "ax"
        .global _start
_start:
        mov     #0x3000, r1
        call    #main
        jmp     .

        .section .vector60, "a"
        .word   timer0_a0

        .section .reset, "a"
        .word   _start
