#!/bin/sh
# Rebuild the checked-in STM32C031 test firmware.
# Needs arm-none-eabi-gcc.
set -eu
cd "$(dirname "$0")"

CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -Wall -Wextra"
LINK="-nostartfiles -nostdlib -T c031.ld"

# PA5 blinking from SysTick, counting the core clock and the reference.
$CC $LINK -o blink.elf start.S blink.c
$CC $LINK -DREFERENCE -o blink-reference.elf start.S blink.c

# USART2 echoing in upper case, from interrupts.
$CC $LINK -o echo.elf start.S echo.c
# The same at HCLK = 48 MHz and PCLK = 24 MHz, and without the flash wait
# state that needs.
$CC $LINK -DFAST -o echo-48mhz.elf start.S echo.c
$CC $LINK -DFAST -DNO_WAIT_STATE -o echo-no-wait-state.elf start.S echo.c

# PA5 toggled in a busy loop, for benchmarking peripheral accesses.
$CC $LINK -o toggle.elf start.S toggle.c
