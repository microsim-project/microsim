/* The Non-secure program: bank 2 of the flash, and SRAM1. */
MEMORY
{
    FLASH (rx) : ORIGIN = 0x08040000, LENGTH = 256K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 192K
}
INCLUDE sections.ld
