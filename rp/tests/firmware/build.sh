#!/bin/sh
# Rebuild the checked-in RP2040 and RP2350 test firmware.
# Needs Rust with the thumbv6m-none-eabi target, arm-none-eabi-g++ with newlib,
# Raspberry Pi's riscv32-pico-elf-gcc from the releases of pico-sdk-tools, CMake,
# make and Python, all of which `nix develop .#rpi-firmware` has. Also needs the
# network, for the crates that Cargo.lock names and the sources of PicoRVD.
set -eu
cd "$(dirname "$0")"

# Programs for a Raspberry Pi Pico, with embassy-rs: its LED blinking, UART0
# echoing in upper case, from interrupts, and a button that toggles the LED,
# from the pin's interrupt.
(cd pico && cargo build --release --locked --target-dir ../../../../target/rp-firmware)
for program in blink echo button; do
    cp "../../../target/rp-firmware/thumbv6m-none-eabi/release/$program" "$program.elf"
done

# A program for a Pimoroni Galactic Unicorn, which drives its LED matrix with the
# crates of pimoroni-unicorn-rs. Cargo fetches these from the commit that
# Cargo.toml names, and rustup the nightly toolchain that they need.
(
    cd unicorn
    # The sources' paths are in the program, for its panics.
    cargo --config "target.thumbv6m-none-eabi.rustflags = [
        '--remap-path-prefix=$(pwd)=/source',
        '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
    ]" build --release --locked --target-dir ../../../../target/rp-firmware
)
cp ../../../target/rp-firmware/thumbv6m-none-eabi/release/unicorn unicorn.elf

# Ten programs for a Raspberry Pi Pico with the Pico SDK, one that divides and
# prints, one that is a serial port over USB, one that measures with the ADC and
# prints, one that runs both cores, one that is the host of a USB keyboard, one
# that the watchdog resets, one that measures its clocks, one that stops its PLL,
# one that sleeps, and one that goes dormant. The SDK is a submodule, and so is
# TinyUSB in the SDK.
sdk="$(cd ../../../vendor/pico-sdk && pwd)"
if [ ! -f "$sdk/pico_sdk_init.cmake" ]; then
    echo "fetch the Pico SDK: git submodule update --init vendor/pico-sdk" >&2
    exit 1
fi
if [ ! -d "$sdk/lib/tinyusb/src" ]; then
    echo "fetch TinyUSB: git -C vendor/pico-sdk submodule update --init lib/tinyusb" >&2
    exit 1
fi
build=../../../target/rp-firmware/sdk
build2350=../../../target/rp-firmware/sdk2350
PICO_SDK_PATH="$sdk" cmake -S sdk -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel
for program in divide shout measure launch keys reboot frequencies revive sleep \
    dormant; do
    cp "$build/$program.elf" "$program.elf"
done

# Nine programs for a Raspberry Pi Pico 2: one that blinks, one that prints and
# echoes on UART0, one that uses the ADC, an I2C and an SPI, one that runs both
# cores, one that uses the PIO blocks and the DMA, one that is a serial port over
# USB, one that is the host of a keyboard and one that saves power, for each
# architecture of the RP2350, and one that computes with doubles, for Arm.
for target in riscv:riscv32-pico-elf arm-s:arm-none-eabi; do
    platform="${target%%:*}"
    PICO_SDK_PATH="$sdk" cmake -S sdk2350 -B "$build2350-$platform" \
        -DCMAKE_BUILD_TYPE=Release -DPICO_PLATFORM="rp2350-$platform" \
        -DPICO_GCC_TRIPLE="${target##*:}"
    cmake --build "$build2350-$platform" --parallel
    cp "$build2350-$platform/pico2.elf" "pico2-${platform%-s}.elf"
done
for program in serial sensors cores blocks shout keys naps; do
    cp "$build2350-riscv/$program.elf" "pico2-$program.elf"
    cp "$build2350-arm-s/$program.elf" "pico2-$program-arm.elf"
done
cp "$build2350-arm-s/double.elf" pico2-double-arm.elf

# The debugger PicoRVD for a CH32V003, unchanged, by aappleby under the MIT
# licence in LICENSE-picorvd.txt: https://github.com/aappleby/picorvd. It builds
# in the folder `bin` of its sources, where it looks for a header that it makes.
commit=4310ade17a3930dc43ce5cc59b38acc85db11e19
source=../../../target/tmp/picorvd-$commit
if [ ! -f "$source/CMakeLists.txt" ]; then
    mkdir -p "$source"
    curl -sSfL -o "$source.tar.gz" "https://github.com/aappleby/picorvd/archive/$commit.tar.gz"
    tar xzf "$source.tar.gz" -C "$source" --strip-components=1 --no-same-owner
fi
PICO_SDK_PATH="$sdk" cmake -S "$source" -B "$source/bin" -DCMAKE_BUILD_TYPE=Release \
    -DPICO_BOARD=pico -DPICO_NO_PICOTOOL=1 -DCMAKE_EXE_LINKER_FLAGS=-Wl,--strip-debug
cmake --build "$source/bin" --parallel
cp "$source/bin/picorvd.elf" picorvd.elf
chmod a-x picorvd.elf
cp "$source/LICENSE" LICENSE-picorvd.txt
