#!/bin/sh
# Rebuild the checked-in STM32U5A5 test firmware.
# Needs arm-none-eabi-gcc with newlib, git and rustup, and the network to fetch
# TinyUSB and the crates.
set -eu
cd "$(dirname "$0")"

# TinyUSB at a commit on the way to 0.22, as 0.18, which the other chips'
# programs have, selects a PHY that this chip has not when it is set to full
# speed. It is under the MIT License, in LICENSE of its repository.
commit=17fe81878154dce24b42b8ad98edcb5e00ef0fa0
tinyusb=../../../../target/tmp/tinyusb
[ -d "$tinyusb/.git" ] || git init -q "$tinyusb"
git -C "$tinyusb" cat-file -e "$commit" 2>/dev/null ||
    git -C "$tinyusb" fetch -q --depth 1 --filter=blob:none \
        https://github.com/hathach/tinyusb.git "$commit"
git -C "$tinyusb" sparse-checkout set src
git -C "$tinyusb" checkout -q "$commit"

# build OUT PROGRAM SOURCE...: a program of ../u545 with its tusb_config.h next
# to it, and the files of TinyUSB's that it needs.
build() {
    out=$1 program=../u545/$2
    shift 2
    arm-none-eabi-gcc -mcpu=cortex-m33+nofp -mfloat-abi=soft -mthumb -Os -Wall -Wextra \
        -DFAST -DSTM32U5A5xx -I"$(dirname "$program")" -I../u545/serial -I"$tinyusb/src" \
        -ffunction-sections -fdata-sections -Wl,--gc-sections --specs=nano.specs -nostartfiles \
        -T ../u545/u545.ld -o "$out" "$program" "$tinyusb/src/tusb.c" \
        "$tinyusb/src/common/tusb_fifo.c" \
        "$tinyusb/src/portable/synopsys/dwc2/dwc2_common.c" "$@"
}
# A serial port over the OTG_HS at full speed, and the host of a keyboard.
build serial.elf serial/serial.c "$tinyusb/src/device/usbd.c" \
    "$tinyusb/src/class/cdc/cdc_device.c" \
    "$tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c"
build keys.elf keys/keys.c "$tinyusb/src/host/usbh.c" "$tinyusb/src/class/hid/hid_host.c" \
    "$tinyusb/src/portable/synopsys/dwc2/hcd_dwc2.c"

# A program with embassy-rs, which holds no paths of this machine. The crates that
# it links are under the Apache License 2.0, which LICENSE-APACHE of this crate
# has, or the MIT licence, at your choice, but for cordyceps and void, which have
# the licence in embassy/LICENSE-MIT.txt.
target=../../../../target/u5a5-firmware
flags="target.'thumbv8m.main-none-eabihf'.rustflags = [
    '--remap-path-prefix=$(pwd)=/source',
    '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
]"
(cd embassy && cargo --config "$flags" build --release --locked \
    --target thumbv8m.main-none-eabihf --target-dir "../$target")
arm-none-eabi-strip -o embassy-ports.elf \
    "$target/thumbv8m.main-none-eabihf/release/ports"
