# Changelog

What changes for users of `microsim-riscv`.

## 0.3.0 (unreleased)

- Breaking: the Hazard3 core and its bare machine are in the module `hazard3`,
  such as `hazard3::Cpu` for `Cpu`.
- The QingKe V2A core of the CH32V003 and a bare machine, in the module `qingke`.
  It runs RV32EC and WCH's own XW. Its cycle counts are provisional. SysTick
  counts, without its interrupts.
- `qingke::Mcu`, a microcontroller with a QingKe V2A core, and
  `qingke::Describe` and `qingke::Builder`, which describe one.
- Breaking: the noun comes first in the names of functions.
- Breaking: uses `microsim-core` 0.3.0 and `microsim-loader` 0.3.0.
- Needs Rust 1.95 or later. It was 1.91.

## 0.2.0

- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

## 0.1.0

The first release, with the Hazard3 core of the RP2350.
