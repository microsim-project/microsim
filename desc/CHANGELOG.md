# Changelog

What changes for users of `microsim-desc`.

## 0.2.0 (unreleased)

- An interrupt in a chip file may give `source`, the bit of the peripheral's
  first source in the register that shows which sources request it.
- Breaking: `Interrupt` has a new field, `source`.
- Breaking: describes ARMv8-M cores, such as the Cortex-M33, in `[core.armv8m]`:
  `Core` has a new variant, `Armv8m`.
- Breaking: `[core.armv7m]` has a new key, `bit_band`, and `Armv7mCore` a new
  field, for the Cortex-M4's bit-band aliases.
- Breaking: uses `microsim-core` 0.2.0.
- Breaking: `Parameter::set` and `set_param` fail with
  `microsim_core::part::SetupError`, which was a `String`.

## 0.1.0

The first release, with the format that FORMAT.md describes.
