/* The build gives the sizes: _flash_size and _ram_size. */
MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = _flash_size
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = _ram_size
}

ENTRY(reset)

SECTIONS
{
    .vectors : { KEEP(*(.vectors)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
    .data : { _data = .; *(.data*) . = ALIGN(4); _data_end = .; } > RAM AT > FLASH
    _data_image = LOADADDR(.data);
    .bss (NOLOAD) : { *(.bss*) *(COMMON) . = ALIGN(4); _bss_end = .; } > RAM
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
