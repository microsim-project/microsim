; Start the test firmware: the stack at the top of RAM, then main. The
; reset vector, vector 15 at 0FFFEh, points here. SLAS735J table 5.

        .section .text.start, "ax"
        .global _start
_start:
        mov     #0x0400, r1
        call    #main
        jmp     .

        .section .vectors, "a"
        .space  2 * 15
        .word   _start
