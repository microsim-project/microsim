#!/bin/sh
# Rebuild the checked-in test firmware. Needs avr-gcc and avr-libc.
set -eu
cd "$(dirname "$0")"

avr-gcc -mmcu=atmega328p -DCHIP='"ATmega328P"' -Os -Wall -Wextra -o hello.elf hello.c
for chip in ATmega2560 ATmega32U4 ATmega16U2; do
    mcu=$(echo "$chip" | tr 'A-Z' 'a-z')
    avr-gcc -mmcu="$mcu" -DCHIP="\"$chip\"" -Os -Wall -Wextra -o "hello-$mcu.elf" hello.c
done
