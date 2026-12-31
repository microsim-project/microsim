#!/bin/sh
# Rebuild the checked-in stand-in for the boot ROM.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

arm-none-eabi-gcc -mcpu=cortex-m33+nodsp -mthumb -mfloat-abi=soft -Os -std=c11 \
    -ffreestanding -fno-tree-loop-distribute-patterns -mno-unaligned-access \
    -Wall -Wextra -Werror -nostdlib -nostartfiles -s \
    -T rom.ld -Wl,--nmagic,--no-warn-rwx-segments,--build-id=none \
    -o rom.elf rom.c
arm-none-eabi-readelf -S rom.elf | grep -q '\.data\|\.bss' && {
    echo "the ROM has variables" >&2
    exit 1
}
exit 0
