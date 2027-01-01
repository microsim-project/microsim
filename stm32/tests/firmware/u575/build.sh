#!/bin/sh
# Rebuild the checked-in STM32U575 test firmware but for serial.elf and keys.elf,
# which tests/firmware/u545/build.sh builds.
# Needs rustup, and the network to fetch the crates.
set -eu
cd "$(dirname "$0")"

# Two programs with embassy-rs: a serial port over the OTG_FS, and one that reads
# a flash through the OCTOSPIM. They hold no paths of this machine. The crates that they link are under the Apache License 2.0, which
# LICENSE-APACHE of this crate has, or the MIT licence, at your choice, but for
# cordyceps and void, which have the licence in embassy/LICENSE-MIT.txt.
target=../../../../target/u575-firmware
flags="target.'thumbv8m.main-none-eabihf'.rustflags = [
    '--remap-path-prefix=$(pwd)=/source',
    '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
]"
(cd embassy && cargo --config "$flags" build --release --locked \
    --target thumbv8m.main-none-eabihf --target-dir "../$target")
for name in flash usb_serial; do
    arm-none-eabi-strip -o "embassy-$name.elf" \
        "$target/thumbv8m.main-none-eabihf/release/$name"
done
