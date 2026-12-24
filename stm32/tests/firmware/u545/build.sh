#!/bin/sh
# Rebuild the checked-in STM32U545 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m33+nofp -mfloat-abi=soft -mthumb -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T u545.ld"

# PA5 blinking from SysTick, and USART1 echoing in upper case, each on the
# MSIS's 4 MHz and at 160 MHz from PLL1.
for name in blink echo; do
    $CC $LINK -o $name.elf $name.c
    $CC $LINK -DFAST -o $name-160mhz.elf $name.c
done
