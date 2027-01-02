# Changelog

What changes for users of `microsim-registry`.

## 0.2.0

Builds the CH32V003, the nRF52840, the LPC55S69, the ESP32-C3, the RP2350, the
ATtinys, the new STM32s and PY32s, and the STM32F303xE and STM32F411xE by the
names of their parts.

### Breaking changes

- Uses `microsim-avr` 0.3.0, `microsim-core` 0.3.0, `microsim-desc` 0.3.0,
  `microsim-loader` 0.3.0, `microsim-msp430` 0.3.0, `microsim-parts` 0.3.0,
  `microsim-py32` 0.3.0, `microsim-rp` 0.3.0, `microsim-stm32` 0.3.0 and
  `microsim-stm8` 0.3.0.
- Needs Rust 1.95 or later. It was 1.91.

### New chips

- The STM32F303xE, the STM32F411xE and the STM32U5s are parts now, such as the
  `STM32F411RET`. Those of the STM32F411xE and the STM32U5s have a `Die`, for
  the temperature that their sensor measures.
- The RP2040 and the RP2350 have a feature each, `rp2040` and `rp2350`. `rp`
  turns on both. The RP2350A and the RP2350B of `microsim-rp` 0.3.0 are parts
  now, and need the image of their boot ROM as the memory `rom`. They start with
  the Cortex-M33, and with the fuse `BOOT_ARCH` at 1 with the Hazard3.
- The feature `avr-classic` has the classic AVRs, `avr-rc` those and the
  ATtiny4, ATtiny5, ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102 and
  ATtiny104, and `avr-xt` the tinyAVR 0-, 1- and 2-series. `avr` turns on all of
  them.
- The feature `ch32` has the CH32V003 of `microsim-ch32` 0.1.0, as
  `Family::Ch32`.
- The feature `nrf` has the nRF52840 of `microsim-nrf` 0.1.0, as `Family::Nrf`.
- The feature `lpc` has the LPC55S69 of `microsim-lpc` 0.1.0, as `Family::Lpc`.
- The feature `esp32c3` has the ESP32-C3 of `microsim-esp` 0.1.0, as
  `Family::Esp`, and `esp` turns it on. It needs the image of its boot ROM as
  the memory `rom`.

### Other changes

- Each series of the STM32 has a feature: `stm32c0`, `stm32f3`, `stm32f4`,
  `stm32g0` and `stm32u5`. `stm32` turns on all of them, as before.
- `PartBuilder::fuse` also sets a whole fuse byte of an AVR, by the names `LOW`,
  `HIGH` and `EXTENDED`, but not together with a fuse in it.
- Adds `Listing::documents`, the datasheet and the other documents of a part.

## 0.1.0

The first release, with the registry of parts and the builder that `microsim`
had before.
