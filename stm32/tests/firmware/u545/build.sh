#!/bin/sh
# Rebuild the checked-in STM32U545 test firmware.
# Needs arm-none-eabi-gcc with newlib, and TinyUSB, a submodule of the Pico SDK,
# or in the folder that TINYUSB names.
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

# A serial port over the USB, with TinyUSB.
tinyusb="${TINYUSB:-../../../../vendor/pico-sdk/lib/tinyusb}"
if [ ! -d "$tinyusb/src" ]; then
    echo "fetch TinyUSB: git submodule update --init vendor/pico-sdk" >&2
    echo "and git -C vendor/pico-sdk submodule update --init lib/tinyusb" >&2
    exit 1
fi
$CC -DFAST -DSTM32U545xx -Iserial -I"$tinyusb/src" -ffunction-sections -fdata-sections \
    -Wl,--gc-sections --specs=nano.specs -nostartfiles -T u545.ld -o serial.elf serial/serial.c \
    "$tinyusb/src/tusb.c" "$tinyusb/src/common/tusb_fifo.c" "$tinyusb/src/device/usbd.c" \
    "$tinyusb/src/device/usbd_control.c" "$tinyusb/src/class/cdc/cdc_device.c" \
    "$tinyusb/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c"
