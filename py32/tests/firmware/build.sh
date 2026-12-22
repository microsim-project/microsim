#!/bin/sh
# Rebuild the checked-in PY32F030 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T py32f030.ld"

# PA5 blinking from SysTick, at 8 MHz and at 48 MHz from the PLL.
$CC $LINK -o blink.elf start.S blink.c
$CC $LINK -DPLL -o blink-48mhz.elf start.S blink.c

# USART1 saying hello and then echoing in upper case.
$CC $LINK -o echo.elf start.S echo.c
