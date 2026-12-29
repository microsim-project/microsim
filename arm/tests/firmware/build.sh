#!/bin/sh
# Rebuild the checked-in test firmware for the bare Cortex-M0+, Cortex-M4 and
# Cortex-M33 machines.
# Needs arm-none-eabi-gcc with newlib.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb"
LINK="-nostartfiles -T bare.ld -specs=nano.specs -specs=nosys.specs"

# The shared arithmetic test, at several optimisation levels, because each
# uses a different mix of instructions.
for opt in O0 Os O2; do
    $CC -"$opt" -Wall -Wextra $LINK -o "arith-$opt.elf" start.S ../../../firmware/arith.c
done

# The same for the Cortex-M4 with its FPU. Contracting a multiply and an add
# into VFMA would round differently from the host's expected results.
for opt in O0 Os O2; do
    arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb \
        -ffp-contract=off -"$opt" -Wall -Wextra \
        $LINK -o "arith-m4f-$opt.elf" start.S ../../../firmware/arith.c
done

# The same for the Cortex-M33, with its FPU and without.
for opt in O0 Os O2; do
    arm-none-eabi-gcc -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb \
        -ffp-contract=off -"$opt" -Wall -Wextra \
        $LINK -o "arith-m33f-$opt.elf" start.S ../../../firmware/arith.c
done
for opt in O0 Os O2; do
    arm-none-eabi-gcc -mcpu=cortex-m33 -mfloat-abi=soft -mthumb -"$opt" -Wall -Wextra \
        $LINK -o "arith-m33-$opt.elf" start.S ../../../firmware/arith.c
done

# SVC, SysTick and PendSV handlers.
$CC -O2 -Wall -Wextra $LINK -o exceptions.elf start.S exceptions.c

# Directed instruction test, without the C runtime.
$CC -nostdlib -T bare.ld -o instr.elf instr.S
