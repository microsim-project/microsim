#!/bin/sh
# Rebuild the checked-in RP2040 test firmware.
# Needs Rust with the thumbv6m-none-eabi target, and the network for the
# crates that Cargo.lock names.
set -eu
cd "$(dirname "$0")"

# The LED of a Raspberry Pi Pico blinking, with embassy-rs.
(cd blink && cargo build --release --locked --target-dir ../../../../target/rp-firmware)
cp ../../../target/rp-firmware/thumbv6m-none-eabi/release/blink blink.elf
