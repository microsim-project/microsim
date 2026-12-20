#!/bin/sh
# Rebuild the checked-in STM32G071 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T g071.ld"

# Hello on USART2, then PA5 blinking from SysTick.
$CC $LINK -o hello.elf hello.c
