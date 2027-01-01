#!/bin/sh
# Rebuild the checked-in programs that others wrote for a CH32V.
# Needs riscv32-none-elf-gcc and curl, and the network to fetch the sources.
#
# Most are examples, unchanged, of ch32fun, https://github.com/cnlohr/ch32fun,
# by CNLohr and others, under the MIT licence in LICENSE-ch32fun.txt. They are
# built with its options for a CH32V003, and with its libgcc, as that of
# riscv32-none-elf-gcc is not for RV32E.
set -eu
cd "$(dirname "$0")"

HERE=$(pwd)
COMMIT=cf6a465fa8b0eb3c37e3a329a8041ba57f3ee455
SOURCE=$(cd ../../.. && pwd)/target/tmp/ch32fun-$COMMIT
for file in LICENSE ch32fun/ch32fun.c ch32fun/ch32fun.h ch32fun/ch32fun.ld \
    ch32fun/ch32v003hw.h examples/blink/blink.c \
    examples/exti_pin_change_isr/exti_pin_change_isr.c \
    examples/systick_irq/systick_irq.c examples/tim1_pwm/tim1_pwm.c \
    examples/tim2_encoder/tim2_encoder.c examples/uart_tx_dma/uart_tx_dma.c \
    examples/usart_dma_rx_circular/usart_dma_rx_circular.c \
    examples/dma_gpio/dma_gpio.c examples/dma_spi/dma_spi.c \
    examples/spi_slave/spi_slave.c examples/i2c_oled/i2c_oled.c examples/i2c_oled/bomb.h \
    examples/i2c_slave/i2c_slave.c examples/i2c_slave/i2c_slave.h extralibs/ssd1306.h \
    examples/adc_polled/adc_polled.c examples/adc_injection/adc_injection.c \
    examples/adc_fixed_fs/adc_fixed_fs.c examples/gpio_and_adc/gpio_and_adc.c \
    examples/standby_autowake/standby_autowake.c \
    examples/flashtest/flashtest.c extralibs/ssd1306_i2c.h extralibs/font_8x8.h misc/libgcc.a; do
    [ -e "$SOURCE/$file" ] || curl -sSf --create-dirs -o "$SOURCE/$file" \
        "https://raw.githubusercontent.com/cnlohr/ch32fun/$COMMIT/$file"
done
cp "$SOURCE/LICENSE" LICENSE-ch32fun.txt

cd "$SOURCE"
riscv32-none-elf-gcc -E -P -x c -DTARGET_MCU=CH32V003 -DMCU_PACKAGE=1 -DTARGET_MCU_LD=0 \
    -DTARGET_MCU_MEMORY_SPLIT=1 ch32fun/ch32fun.ld > ch32v003.ld

# build PROGRAM SOURCE FUNCONF...: a program with its settings of ch32fun.
build() {
    program=$1 source=$2
    shift 2
    mkdir -p "$program"
    printf '#define %s\n' "$@" > "$program/funconfig.h"
    riscv32-none-elf-gcc -march=rv32ec -mabi=ilp32e -DCH32V003 -Os -flto -ffunction-sections \
        -fdata-sections -fmessage-length=0 -msmall-data-limit=8 \
        -fno-tree-loop-distribute-patterns -static-libgcc -nostdlib -Wall \
        -I"$program" -Ich32fun -Iextralibs -T ch32v003.ld -Wl,--gc-sections -s \
        -o "$HERE/$program.elf" ch32fun/ch32fun.c "$source" -Lmisc -lgcc
    chmod a-x "$HERE/$program.elf"
}
# Four pins blinking at 2 Hz, at 48 MHz from the PLL. ch32fun prints through the
# debug module, which waits for a debugger, unless it is told not to.
build ch32fun-blink examples/blink/blink.c "FUNCONF_USE_DEBUGPRINTF 0"
# A pin's rising edge requests an interrupt, whose handler makes a pulse.
build ch32fun-exti examples/exti_pin_change_isr/exti_pin_change_isr.c "FUNCONF_USE_DEBUGPRINTF 0"
# Prints over USART1 how long 500 ms took, which it counts with SysTick's
# interrupt.
build ch32fun-systick examples/systick_irq/systick_irq.c "FUNCONF_SYSTICK_USE_HCLK 1" \
    "FUNCONF_USE_DEBUGPRINTF 0" "FUNCONF_USE_UARTPRINTF 1"
# Makes PWM on two channels of TIM1, whose duty changes every 5 ms.
build ch32fun-tim1-pwm examples/tim1_pwm/tim1_pwm.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# Prints over USART1 how far an encoder at TIM2 turned.
build ch32fun-tim2-encoder examples/tim2_encoder/tim2_encoder.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# The DMA sends "Hello World!" through USART1 each second.
build ch32fun-uart-tx-dma examples/uart_tx_dma/uart_tx_dma.c "FUNCONF_USE_DEBUGPRINTF 0"
# The DMA stores the commands that USART1 receives, in circular mode.
build ch32fun-uart-rx-dma examples/usart_dma_rx_circular/usart_dma_rx_circular.c \
    "FUNCONF_USE_DEBUGPRINTF 0" "FUNCONF_USE_UARTPRINTF 1"
# TIM1 has the DMA write a byte to port C at 4 MHz, from a buffer whose halves
# the interrupts at half and at the end fill.
build ch32fun-dma-gpio examples/dma_gpio/dma_gpio.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 0" "FUNCONF_USE_USBPRINTF 0" "FUNCONF_NULL_PRINTF 1"
# The DMA sends eight bytes through SPI1, with PC0 as its chip select.
build ch32fun-spi-dma examples/dma_spi/dma_spi.c "FUNCONF_USE_DEBUGPRINTF 0"
# SPI1 as a target takes four bytes and answers with four, and USART1 prints
# them.
build ch32fun-spi-slave examples/spi_slave/spi_slave.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# I2C1 as a controller draws on an SSD1306.
build ch32fun-i2c-oled examples/i2c_oled/i2c_oled.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# I2C1 as a target with three registers, the first of which PA2 shows.
build ch32fun-i2c-slave examples/i2c_slave/i2c_slave.c "FUNCONF_USE_DEBUGPRINTF 0"
# Each prints over USART1 what the ADC converts: PD4 by software, four pins with
# a pull as an injected group without end, and four pins as ch32fun's
# funAnalogRead() reads them.
build ch32fun-adc-polled examples/adc_polled/adc_polled.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
build ch32fun-adc-injection examples/adc_injection/adc_injection.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
build ch32fun-gpio-and-adc examples/gpio_and_adc/gpio_and_adc.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# TIM1 has the ADC convert PC4 at 4.8 kHz, and the DMA stores the results, which
# USART1 sends as they are.
build ch32fun-adc-timer examples/adc_fixed_fs/adc_fixed_fs.c "FUNCONF_USE_DEBUGPRINTF 0" \
    "FUNCONF_USE_UARTPRINTF 1"
# The one with SysTick's interrupt, printing through the debug module, as ch32fun
# does by default.
build ch32fun-systick-debugprintf examples/systick_irq/systick_irq.c \
    "FUNCONF_SYSTICK_USE_HCLK 1" "FUNCONF_USE_DEBUGPRINTF 1"
# Erases a page of the flash, programs it and prints what it reads.
build ch32fun-flashtest examples/flashtest/flashtest.c "FUNCONF_SYSTICK_USE_HCLK 1" \
    "FUNCONF_USE_DEBUGPRINTF 0" "FUNCONF_USE_UARTPRINTF 1"
# Goes into Standby mode, and prints through the debug module each time that the
# automatic wake-up wakes it. The example standby_btn is not here, as it writes to
# PWR_CTLR without PWR's clock, which is a fault.
build ch32fun-standby-autowake examples/standby_autowake/standby_autowake.c \
    "FUNCONF_USE_DEBUGPRINTF 1"

# The boot loader twiboot, unchanged, by Daniel Wiese under the MIT licence in
# LICENSE-twiboot.txt: https://github.com/Gamadril/twiboot-ch32v003. It is built
# as its Makefile does, but without debug information. It is at address 0, where
# the system memory shows, takes programs over I2C at the address 0x29 and
# starts the one in the flash after a second without a command.
COMMIT=75b81e3f24849ca86892fd4cc241438ca02fda5e
SOURCE=$(cd "$HERE/../../.." && pwd)/target/tmp/twiboot-$COMMIT
for file in LICENSE Link.ld boot_twiboot.c startup_bl.c ch32v00x.h; do
    [ -e "$SOURCE/$file" ] || curl -sSf --create-dirs -o "$SOURCE/$file" \
        "https://raw.githubusercontent.com/Gamadril/twiboot-ch32v003/$COMMIT/$file"
done
cp "$SOURCE/LICENSE" "$HERE/LICENSE-twiboot.txt"
cd "$SOURCE"
riscv32-none-elf-gcc -march=rv32ec_zicsr -mabi=ilp32e -fsigned-char -fno-common -Os \
    -fno-strict-aliasing -std=gnu99 -Wall -Wno-main -ffunction-sections -fdata-sections \
    -DTWI_ADDRESS=0x29 -DFLASH_PAGE_SIZE=64 -I. -T Link.ld -nostdlib -nostartfiles \
    -Wl,--gc-sections -s -o "$HERE/twiboot.elf" startup_bl.c boot_twiboot.c
chmod a-x "$HERE/twiboot.elf"
