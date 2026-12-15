#!/bin/sh
# Rebuild the checked-in test firmware. Needs avr-gcc and avr-libc.
set -eu
cd "$(dirname "$0")"

avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o hello.elf hello.c
