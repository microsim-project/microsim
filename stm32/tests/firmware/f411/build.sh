#!/bin/sh
# Rebuild the checked-in STM32F411 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T f411.ld"

# PA5 blinking from SysTick, and USART2 echoing in upper case, each on the
# HSI's 16 MHz and at 100 MHz from the PLL.
for name in blink echo; do
    $CC $LINK -o $name.elf $name.c
    $CC $LINK -DFAST -o $name-100mhz.elf $name.c
done
