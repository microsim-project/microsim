#!/bin/sh
# Rebuild the firmware the comparison with Microchip's core runs: the AVR
# test programs, built for the ATmega168P. Needs avr-gcc and avr-libc.
set -eu
cd "$(dirname "$0")"
avr=../../avr/tests/firmware

for opt in O0 Os O2; do
    avr-gcc -mmcu=atmega168p -"$opt" -Wall -Wextra -o "arith-$opt.elf" ../../../firmware/arith.c
done

# The ATmega168P's SRAM ends at 0x04FF.
avr-gcc -mmcu=atmega168p -nostartfiles -nostdlib -DSCRATCH=0x0400 -o instr.elf "$avr/instr.S"

avr-gcc -mmcu=atmega168p -nostartfiles -nostdlib -o timer.elf timer.S
avr-gcc -mmcu=atmega168p -nostartfiles -nostdlib -o exint.elf exint.S
avr-gcc -mmcu=atmega168p -nostartfiles -nostdlib -o eeprom.elf eeprom.S
