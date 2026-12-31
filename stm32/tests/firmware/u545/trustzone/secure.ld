/* The Secure program: bank 1 of the flash with the gateways at its end, and
   SRAM2, all at their secure aliases. */
MEMORY
{
    FLASH (rx) : ORIGIN = 0x0C000000, LENGTH = 248K
    NSC (rx)   : ORIGIN = 0x0C03E000, LENGTH = 8K
    RAM (rwx)  : ORIGIN = 0x30030000, LENGTH = 64K
}
INCLUDE sections.ld
SECTIONS
{
    .gnu.sgstubs : { *(.gnu.sgstubs*) . = ALIGN(32); } > NSC
}
