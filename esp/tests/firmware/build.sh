#!/bin/sh
# Rebuild the checked-in ESP32-C3 test firmware, as the images that are flashed
# at 0x10000, behind the boot loader and the partition table.
# Needs the shell of ESP-IDF v5.5.2, whose export.sh sets IDF_PATH and has
# esptool, and Rust with the riscv32imc-unknown-none-elf target. Also needs the
# network, for the crates that Cargo.lock names.
set -eu
cd "$(dirname "$0")"
target="$(cd ../../.. && pwd)/target/esp-firmware"

# Programs for an ESP32-C3 Super Mini, with esp-hal: its LED blinking, UART0
# echoing in upper case, from its interrupt, and a greeting over USB.
(
    cd hal
    # The sources' paths are in the program, for its panics.
    cargo --config "target.riscv32imc-unknown-none-elf.rustflags = [
        '--remap-path-prefix=$(pwd)=/source',
        '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
    ]" build --release --locked --target-dir "$target/hal"
)
for program in blink echo hello; do
    esptool.py --chip esp32c3 elf2image --flash_mode dio --flash_freq 80m --flash_size 2MB \
        -o "hal-$program.bin" \
        "$target/hal/riscv32imc-unknown-none-elf/release/$program"
done

# The same three programs with ESP-IDF and its FreeRTOS, and the boot loader and
# the partition table that it makes for them.
for program in blink echo hello; do
    build="$target/idf-$program"
    defaults=sdkconfig.defaults
    if [ "$program" = hello ]; then defaults="$defaults;sdkconfig.usb"; fi
    idf.py -C idf -B "$build" -D "SDKCONFIG=$build/sdkconfig" \
        -D "SDKCONFIG_DEFAULTS=$defaults" -D "PROGRAM=$program" build
    cp "$build/$program.bin" "idf-$program.bin"
done
cp "$target/idf-blink/bootloader/bootloader.bin" idf-bootloader.bin
cp "$target/idf-blink/partition_table/partition-table.bin" partitions.bin
