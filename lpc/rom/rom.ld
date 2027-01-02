/* The addresses of the ROM that firmware knows, by `fsl_iap.c` and `fsl_power.c` of
 * NXP's SDK, and a place for the rest. */
PHDRS {
    start PT_LOAD;
    driver PT_LOAD;
    skboot PT_LOAD;
    power PT_LOAD;
    read PT_LOAD;
    functions PT_LOAD;
    ffr PT_LOAD;
    code PT_LOAD;
}

SECTIONS {
    .tree_start 0x130010F0 : { KEEP(*(.tree_start)) } :start
    .tree_driver 0x13001100 : { KEEP(*(.tree_driver)) } :driver
    .tree_skboot 0x13001118 : { KEEP(*(.tree_skboot)) } :skboot
    .power 0x13001204 : { KEEP(*(.power)) } :power
    .read 0x13007538 : { KEEP(*(.read)) } :read
    /* The version is before the functions, and three reserved words after. */
    driver_start = 0x13010000;
    .driver 0x13010004 : { KEEP(*(.driver)) } :functions
    .driver_ffr 0x13010028 : { KEEP(*(.driver_ffr)) } :ffr
    .text 0x13010100 : { KEEP(*(.preset)) *(.text*) *(.rodata*) } :code
    /DISCARD/ : { *(.comment) *(.ARM.*) *(.note*) }
}
