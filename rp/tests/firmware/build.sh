#!/bin/sh
# Rebuild the checked-in RP2040 test firmware.
# Needs Rust with the thumbv6m-none-eabi target, and the network for the
# crates that Cargo.lock names.
set -eu
cd "$(dirname "$0")"

# Programs for a Raspberry Pi Pico, with embassy-rs: its LED blinking, UART0
# echoing in upper case, from interrupts, and a button that toggles the LED,
# from the pin's interrupt.
(cd pico && cargo build --release --locked --target-dir ../../../../target/rp-firmware)
for program in blink echo button; do
    cp "../../../target/rp-firmware/thumbv6m-none-eabi/release/$program" "$program.elf"
done
