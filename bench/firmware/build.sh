#!/bin/sh
# Rebuild the arithmetic program for the bare machines whose crates do not have
# it themselves. Needs riscv32-none-elf-gcc and msp430-elf-gcc, both with
# newlib, avr-gcc with avr-libc, and SDCC.
#
# The QingKe and the MSP430's own CPU have none, as GCC's libraries are not for
# RV32E and for the MSP430X only. The AVRrc has none, as the ATtiny10 has 1 kB of
# flash. The W65C02S has none, as cc65 does not take C99.
set -eu
cd "$(dirname "$0")"

arith=../../firmware/arith.c

# GCC's libraries are for a core with an FPU, which neither the RP2350's Hazard3
# nor the ESP32-C3's CPU has: hence no floats, and no warning about the integer
# routines, which are the same for all.
rv32() {
    riscv32-none-elf-gcc -march="$1" -mabi=ilp32 -O2 -Wall -Wextra \
        -nostartfiles -Wl,--defsym=_flash="$2" -Wl,--defsym=_ram="$3" -T riscv.ld \
        -Wl,--no-warn-mismatch -Wl,--no-warn-rwx-segments \
        -DNO_FLOAT -DRESULTS_ADDRESS="$3" -o "$4" riscv.S "$arith"
}
rv32 rv32imac_zicsr_zba_zbb_zbs 0x00000000 0x20000000 arith-rv32.elf
rv32 rv32imc_zicsr 0x42000000 0x3FC80000 arith-esp-rv.elf

# With -ftree-ter, which -O1 and up turn on, GCC 14.4 miscompiles the 32-bit
# arithmetic. GDB's simulator gets the same wrong results.
msp430-elf-gcc -mcpu=msp430x -msmall -mhwmult=none -O2 -fno-tree-ter -Wall -Wextra \
    --param=min-pagesize=0     -nostartfiles -T msp430.ld -Wl,--nmagic -Wl,--no-warn-rwx-segments \
    -DRESULTS_ADDRESS=0x0200 -o arith-msp430x.elf msp430.S "$arith"

# avr-gcc does not find the library and the start-up code of the AVRxt chips in
# the avr-libc of nixpkgs, so this names their directory.
avr_libc="$(dirname "$(avr-gcc -mmcu=atmega328p -print-file-name=crtatmega328p.o)")/.."
avr-gcc -mmcu=attiny1614 -B"$avr_libc/avrxmega3/" -L"$avr_libc/avrxmega3" -O2 -Wall -Wextra \
    -o arith-avrxt.elf "$arith"

# SDCC's floats do not round as the host's do. Its warning 110 is about code that
# it optimised.
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
sdcc -mstm8 --std-c11 --opt-code-speed --disable-warning 110 -Dmain=arith \
    -DNO_FLOAT -DRESULTS_ADDRESS=0x1000 -c -o "$work/arith.rel" "$arith"
sdcc -mstm8 --std-c11 -c -o "$work/stm8.rel" stm8.c
sdcc -mstm8 -o "$work/arith.ihx" "$work/stm8.rel" "$work/arith.rel"
mv "$work/arith.ihx" arith-stm8.ihx
