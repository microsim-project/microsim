# Changelog

What changes for users of `microsim-cli`.

## 0.3.0 (unreleased)

- Needs Rust 1.95 or later. It was 1.91.
- Runs firmware on the CH32V003. `--swio` attaches a debug probe to it and
  prints what firmware built with ch32fun prints through the debug module.
- Runs firmware on the nRF52840, with a 32 MHz and a 32.768 kHz crystal.
- Runs firmware on the LPC55S69, with a 16 MHz and a 32.768 kHz crystal.

## 0.2.0

Released together with `microsim` 0.2.0, without changes of its own.

## 0.1.0

The first release, with `microsim run`. It runs firmware on an AVR or STM32
part, prints what the firmware sends over its serial port, and writes the
waveforms of the part's pins to a VCD file.
