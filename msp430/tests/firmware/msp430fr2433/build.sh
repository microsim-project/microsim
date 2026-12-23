#!/bin/sh
# Rebuild the checked-in MSP430FR2433 test firmware, as ELF files. Needs
# msp430-elf-gcc. The firmware brings its own start-up and linker script,
# as the G2553's in the directory above does.
set -eu
cd "$(dirname "$0")"

# build OUTPUT [GCC FLAGS...]
build() {
    output=$1
    shift
    # The registers are at low addresses, which GCC takes for null pointers
    # without --param=min-pagesize=0. --nmagic keeps the ELF headers out of
    # the segments, which would put them below FRAM.
    msp430-elf-gcc -mcpu=msp430x -Os -ffreestanding -nostdlib -Wall -Wextra \
        --param=min-pagesize=0 -Wl,--nmagic \
        -T msp430fr2433.ld -o "$output.elf" "$@" start.S blink_print.c
}

# Hello on eUSCI_A0 and P1.0 blinking, at 1048576 Hz and 16 MHz.
build blink_print
build blink_print-16mhz -DFAST
