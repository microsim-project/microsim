#!/bin/sh
# Rebuild the checked-in test firmware for the bare Cortex-M0+ machine.
# Needs arm-none-eabi-gcc with newlib.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb"
LINK="-nostartfiles -T bare.ld -specs=nano.specs -specs=nosys.specs"

# The shared arithmetic test, at several optimisation levels, because each
# uses a different mix of instructions.
for opt in O0 Os O2; do
    $CC -"$opt" -Wall -Wextra $LINK -o "arith-$opt.elf" start.S ../../../../firmware/arith.c
done

# SVC, SysTick and PendSV handlers.
$CC -O2 -Wall -Wextra $LINK -o exceptions.elf start.S exceptions.c

# Directed instruction test, without the C runtime.
$CC -nostdlib -T bare.ld -o instr.elf instr.S
