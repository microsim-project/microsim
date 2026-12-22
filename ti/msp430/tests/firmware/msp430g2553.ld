/* The MSP430G2553's memory, for the test firmware: RAM at 0200h, 512
 * bytes, flash at 0C000h up to the vectors at 0FFE0h. SLAS735J table 8.
 * The firmware keeps no data in RAM to initialise, so there is no .data
 * and no .bss. */

MEMORY
{
    RAM (rwx) : ORIGIN = 0x0200, LENGTH = 0x0200
    FLASH (rx) : ORIGIN = 0xC000, LENGTH = 0x3FE0
    VECTORS (r) : ORIGIN = 0xFFE0, LENGTH = 0x0020
}

ENTRY(_start)

SECTIONS
{
    .text : { KEEP(*(.text.start)) *(.text .text.*) *(.rodata .rodata.*) } > FLASH
    .vectors : { KEEP(*(.vectors)) } > VECTORS
    .data : { *(.data .data.*) } > RAM
    .bss : { *(.bss .bss.*) *(COMMON) } > RAM
}

ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "the firmware has data to initialise")
