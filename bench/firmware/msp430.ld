/* The bare MSP430X machine, in its lower 64 KB. The first 256 bytes of RAM are
   left for the results. */
MEMORY
{
    RAM (rwx)   : ORIGIN = 0x0300, LENGTH = 0x4000 - 0x0300
    FLASH (rx)  : ORIGIN = 0x4000, LENGTH = 0xFF80 - 0x4000
    VECTOR (r)  : ORIGIN = 0xFFFE, LENGTH = 2
}

ENTRY(_start)

SECTIONS
{
    .text : { KEEP(*(.start)) *(.text* .lower.text*) *(.rodata*) . = ALIGN(2); } > FLASH
    .vector : { KEEP(*(.vector)) } > VECTOR
    .data : {
        _data_start = .;
        *(.data*)
        . = ALIGN(2);
        _data_end = .;
    } > RAM AT > FLASH
    _data_load = LOADADDR(.data);
    .bss (NOLOAD) : {
        _bss_start = .;
        *(.bss*) *(COMMON)
        . = ALIGN(2);
        _bss_end = .;
    } > RAM
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
    /DISCARD/ : { *(.eh_frame*) }
}
