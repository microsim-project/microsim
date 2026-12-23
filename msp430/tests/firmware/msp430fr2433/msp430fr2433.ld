/* The MSP430FR2433's memory, for the test firmware: RAM at 2000h, 4 kB,
 * FRAM at 0C400h up to the vectors and signatures at 0FF80h. SLASE59F
 * table 6-23. The firmware keeps no data in RAM to initialise, so there
 * is no .data and no .bss, and it loads only the two vectors it uses. */

MEMORY
{
    RAM (rwx) : ORIGIN = 0x2000, LENGTH = 0x1000
    FRAM (rx) : ORIGIN = 0xC400, LENGTH = 0x3B80
    VECTOR60 (r) : ORIGIN = 0xFFF8, LENGTH = 2
    RESET (r) : ORIGIN = 0xFFFE, LENGTH = 2
}

ENTRY(_start)

SECTIONS
{
    .text : { KEEP(*(.text.start)) *(.text .text.*) *(.rodata .rodata.*) } > FRAM
    .vector60 : { KEEP(*(.vector60)) } > VECTOR60
    .reset : { KEEP(*(.reset)) } > RESET
    .data : { *(.data .data.*) } > RAM
    .bss : { *(.bss .bss.*) *(COMMON) } > RAM
}

ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "the firmware has data to initialise")
