# Startup for C programs on the bare machine: copy .data, clear .bss, call main,
# then stop on a jump to itself, which the simulator reads as the end.
    .section .start, "ax"
    .global reset
reset:
    la sp, _stack_top
    la a0, _data_start
    la a1, _data_end
    la a2, _data_load
1:  bgeu a0, a1, 2f
    lw a3, 0(a2)
    sw a3, 0(a0)
    addi a0, a0, 4
    addi a2, a2, 4
    j 1b
2:  la a0, _bss_start
    la a1, _bss_end
3:  bgeu a0, a1, 4f
    sw zero, 0(a0)
    addi a0, a0, 4
    j 3b
4:  call main
    j .
