#!/bin/sh
# Rebuild the checked-in STM32U545 test firmware.
# Needs arm-none-eabi-gcc with newlib, rustup, and TinyUSB, a submodule of the
# Pico SDK, or in the folder that TINYUSB names.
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

# A Secure and a Non-secure program, with the calls between them that GCC makes
# of cmse_nonsecure_entry and cmse_nonsecure_call. The first one's link gives the
# addresses of its gateways to the second one's.
gateways=$(mktemp)
HARD="arm-none-eabi-gcc -mcpu=cortex-m33 -mfloat-abi=hard -mthumb -Os -Wall -Wextra"
HARD="$HARD -nostartfiles -nostdlib -Ltrustzone"
$HARD -mcmse -T secure.ld -Wl,--cmse-implib,--out-implib="$gateways" \
    -o trustzone-secure.elf trustzone/secure.c -lgcc
$HARD -T nonsecure.ld -o trustzone-nonsecure.elf trustzone/nonsecure.c "$gateways"
arm-none-eabi-strip trustzone-secure.elf trustzone-nonsecure.elf
rm "$gateways"

# Three programs with embassy-rs: one that uses the SPI, the I2C and a USART by
# DMA, one that plays and records with the SAI, and a serial port over the USB.
# They hold no paths of this machine. The
# crates that they link are under the Apache License 2.0, which LICENSE-APACHE of
# this crate has, or the MIT licence, at your choice, but for cordyceps and void,
# which have the licence in embassy/LICENSE-MIT.txt.
target=../../../../target/u545-firmware
flags="target.'thumbv8m.main-none-eabihf'.rustflags = [
    '--remap-path-prefix=$(pwd)=/source',
    '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
]"
(cd embassy && cargo --config "$flags" build --release --locked \
    --target thumbv8m.main-none-eabihf --target-dir "../$target")
for name in buses sound usb_serial; do
    arm-none-eabi-strip -o "embassy-$name.elf" \
        "$target/thumbv8m.main-none-eabihf/release/$name"
done

# A serial port over the USB, with TinyUSB, and over the OTG_FS of the STM32U575.
tinyusb="${TINYUSB:-../../../../vendor/pico-sdk/lib/tinyusb}"
if [ ! -d "$tinyusb/src" ]; then
    echo "fetch TinyUSB: git submodule update --init vendor/pico-sdk" >&2
    echo "and git -C vendor/pico-sdk submodule update --init lib/tinyusb" >&2
    exit 1
fi
# tinyusb_build CHIP OUT PROGRAM SOURCE...: a program with its tusb_config.h next
# to it, and the files of TinyUSB's that it needs.
tinyusb_build() {
    chip=$1 out=$2 program=$3
    shift 3
    $CC -DFAST -D"$chip" -I"$(dirname "$program")" -Iserial -I"$tinyusb/src" -ffunction-sections \
        -fdata-sections -Wl,--gc-sections --specs=nano.specs -nostartfiles -T u545.ld -o "$out" \
        "$program" "$tinyusb/src/tusb.c" "$tinyusb/src/common/tusb_fifo.c" "$@"
}
# serial_build CHIP OUT DRIVER...: with the files of a driver of TinyUSB's.
serial_build() {
    chip=$1 out=$2
    shift 2
    tinyusb_build "$chip" "$out" serial/serial.c "$tinyusb/src/device/usbd.c" \
        "$tinyusb/src/device/usbd_control.c" "$tinyusb/src/class/cdc/cdc_device.c" \
        "$@"
}
serial_build STM32U545xx serial.elf "$tinyusb/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c"
serial_build STM32U575xx ../u575/serial.elf "$tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c" \
    "$tinyusb/src/portable/synopsys/dwc2/dwc2_common.c"

# The host of a USB keyboard on the OTG_FS of the STM32U575, with TinyUSB.
tinyusb_build STM32U575xx ../u575/keys.elf keys/keys.c "$tinyusb/src/host/usbh.c" \
    "$tinyusb/src/class/hid/hid_host.c" "$tinyusb/src/portable/synopsys/dwc2/hcd_dwc2.c" \
    "$tinyusb/src/portable/synopsys/dwc2/dwc2_common.c"
