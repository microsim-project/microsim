# Changelog

What changes for users of `microsim-arm`.

## 0.2.0 (unreleased)

- `Layout::place_sources` has a peripheral's sources of an interrupt line start
  at another bit than 0.
- An ARMv7-M core no longer counts as asleep after an instruction that takes no
  cycles, such as a store right after a load. A chip with one stopped, or skipped
  the time until its next event.
- An ARMv7-M core takes a cycle more for a load or store whose address uses the
  result of a 16-bit shift by a register, as after other data processing.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Breaking: `mcu::Layout::pad` replaces `pin`.

## 0.1.0

The first release, with the ARMv6-M core of the Cortex-M0+ and the ARMv7-M core
of the Cortex-M4.
