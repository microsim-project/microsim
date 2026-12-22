/* PY32F030x8: 64 KiB of flash, 8 KiB of RAM. */
MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 8K
}

ENTRY(main)

SECTIONS
{
    .vectors : { KEEP(*(.vectors)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .data : { *(.data*) *(.bss*) *(COMMON) } > RAM
    ASSERT(SIZEOF(.data) == 0, "the startup code sets up no .data or .bss")
    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
