/* The program of CPU1, where NXP's linker script has a place for it. */

    .syntax unified
    .section .core1_code, "a"
    .align 2
    .global cpu1_image, cpu1_image_end
cpu1_image:
    .incbin "cpu1.bin"
cpu1_image_end:
