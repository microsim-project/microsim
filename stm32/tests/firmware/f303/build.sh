#!/bin/sh
# Rebuild the checked-in STM32F303 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T f303.ld"

# USART2 echoing in upper case and PA5 blinking, at the reset clock, and at
# 72 MHz from the PLL.
$CC $LINK -o echo.elf echo.c
$CC $LINK -DPLL -o echo-72mhz.elf echo.c
