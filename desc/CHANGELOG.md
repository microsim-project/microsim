# Changelog

What changes for users of `microsim-desc`.

## 0.2.0 (unreleased)

Describes ARMv8-M cores and the Cortex-M4's bit-band aliases.

- Breaking: describes ARMv8-M cores, such as the Cortex-M33, in `[core.armv8m]`:
  `Core` has a new variant, `Armv8m`.
- Breaking: `[core.armv7m]` has a new key, `bit_band`, and `Armv7mCore` a new
  field, for the Cortex-M4's bit-band aliases.
- Breaking: `Interrupt` has a new field, `source`, which an interrupt in a chip
  file may give: the bit of the peripheral's first source in the register that
  shows which sources request it.
- Breaking: `Parameter::set` and `set_param` fail with
  `microsim_core::part::SetupError`, which was a `String`.
- Breaking: uses `microsim-core` 0.2.0.

## 0.1.0

The first release, with the format that FORMAT.md describes.
