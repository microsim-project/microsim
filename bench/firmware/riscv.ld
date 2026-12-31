/* The bare Hazard3 machine. The first 256 bytes of RAM are left for the
   results. */
MEMORY
{
    FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 64K
    RAM (rwx)  : ORIGIN = 0x20000100, LENGTH = 64K - 256
}

ENTRY(reset)

SECTIONS
{
    .text : { KEEP(*(.start)) *(.text*) *(.rodata* .srodata*) . = ALIGN(4); } > FLASH
    .data : {
        _data_start = .;
        *(.data* .sdata*)
        . = ALIGN(4);
        _data_end = .;
    } > RAM AT > FLASH
    _data_load = LOADADDR(.data);
    .bss (NOLOAD) : {
        _bss_start = .;
        *(.bss* .sbss*) *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > RAM
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
