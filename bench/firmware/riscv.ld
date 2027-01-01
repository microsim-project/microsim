/* A bare RISC-V machine, whose _flash and _ram the command line gives. The first
   256 bytes of RAM are left for the results. */
MEMORY
{
    FLASH (rx) : ORIGIN = _flash, LENGTH = 64K
    RAM (rwx)  : ORIGIN = _ram + 256, LENGTH = 64K - 256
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
