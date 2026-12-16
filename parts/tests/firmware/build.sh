#!/bin/sh
# Rebuild the checked-in test firmware. Needs avr-gcc and avr-libc.
set -eu
cd "$(dirname "$0")"

# Bit-banging a 74HC595.
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o shift.elf shift.c
