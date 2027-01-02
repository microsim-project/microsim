# Changelog

What changes for users of `microsim-stm8`.

## 0.3.0

Corrects the core where it differs from an STM8S103F3, and builds the STM8S105
and STM8S207 in 32-pin packages.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0, `microsim-desc` 0.3.0 and `microsim-loader` 0.3.0.
- Needs Rust 1.95 or later. It was 1.91.

### Additions

- The STM8S105 and STM8S207 in 32-pin packages, such as the STM8S105K4T, can be
  built. Their I2C has pins only with AFR6 set in OPT2, and the STM8S207's UART1
  has none.
- `Bus` has `read_unused`, a read whose value the instruction drops.

### Fixes

- Corrects the core where an STM8S103F3 differs:
  - LDW and the other instructions on a word in memory access its low byte
    first. LDW of a running timer's 16-bit counter then reads a wrong low byte,
    as RM0016 warns, and LDW of a 16-bit ARR, PSCR or CCRi does not write it
    right.
  - DIV and DIVW take 2 to 17 cycles by their operands. They always took 17.
  - CLR reads its operand, which a peripheral's register can notice.
  - A division by zero clears Z, also of a dividend of 0.
  - POP CC and IRET set bit 6 of CC.
- An I2C that the AFR bits of OPT2 leave without pins no longer sets BUSY.
- Firmware whose own write resets the chip, such as one that clears T6 of
  WWDG_CR, no longer panics.

## 0.2.0

Hides the models of the peripherals, and makes the errors of what a test sets
typed.

- Breaking: the models of the peripherals, such as `uart` and `clk`, are no
  longer public, nor is what a chip's description says to them. Of
  `Description`, `name` and `new` are. The chips, their `Config`, `Mcu` and
  `Standalone`, the core in `cpu` and the machine in `bare` stay as they were.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Breaking: `Config::param`, `param_force` and `unique_id` fail with
  `microsim_core::part::SetupError`, which was a `String`.

## 0.1.0

The first release, with the STM8 core and the STM8S003, STM8S103, STM8S105 and
STM8S207.
