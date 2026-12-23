#!/bin/sh
# Rebuild the checked-in MSP430G2553 test firmware, as ELF files. Needs
# msp430-elf-gcc. Its newlib is built for MSP430X only, so the firmware
# brings its own start-up and linker script.
set -eu
cd "$(dirname "$0")"

# build OUTPUT [GCC FLAGS...]
build() {
    output=$1
    shift
    # The registers are at low addresses, which GCC takes for null pointers
    # without --param=min-pagesize=0. --nmagic keeps the ELF headers out of
    # the segments, which would put them below flash.
    msp430-elf-gcc -mcpu=msp430 -Os -ffreestanding -nostdlib -Wall -Wextra \
        --param=min-pagesize=0 -Wl,--nmagic \
        -T msp430g2553.ld -o "$output.elf" "$@" start.S blink_print.c
}

# Hello on USCI_A0 and P1.0 blinking, at the calibrated 1 MHz and 16 MHz.
build blink_print
build blink_print-16mhz -DFAST
