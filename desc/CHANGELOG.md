# Changelog

What changes for users of `microsim-desc`.

## 0.3.0

Describes RISC-V cores, chips with a core of either architecture, the reduced
and the newer AVR cores, and the documents and symbols of a chip, which every
chip now has to name.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0.
- `Chip` has a new field, `documents`, its datasheet, manuals and errata. A chip
  file has to name them with the key of the same name, and the family file
  describes each in a table such as `[document.RM0490]`.
- `Parameter` has a new field, `description`, and a family file a table
  `[symbols]`, which says what each symbol of its chips' parameters stands for.
  A chip with a parameter that it lacks is refused.
- Describes the RISC-V core Hazard3 in `[core.hazard3]`: `Core` has a new
  variant, `Hazard3`.
- `Core` has a new variant, `QingkeV2a`, for WCH's RISC-V core, and a chip file
  a table `[core.qingkev2a]`.
- `Core` has a new variant, `EspRv`, for the ESP-RISC-V CPU of the ESP32-C3, and
  a chip file a table `[core.esprv]`.
- `Chip` has a new field, `alternative_core`, and a chip file a table of the
  same name: the core that a chip with two architectures can run in place of its
  first.
- `ArmCore` has a new field, `io_port`, and `[core.arm]` a key of the same name:
  the addresses of the core's single-cycle I/O port.
- `Peripheral` has a new field, `shares`, which a peripheral in a chip file may
  give: the peripheral at the same base address whose addresses it shares, so
  that their registers may overlap.
- `Register` has a new field, `fields`, and the registers of a kind and of
  `[shared]` a key of the same name: names for some of their bits.
- `Part` has new fields, `parameters` and `output`, and a part in a chip file
  the keys `parameter` and `output`: where its parameters and its outputs differ
  from the chip's, as on a part for higher temperatures.
  `Chip::checked_parameters_of` and `Chip::checked_outputs_of` give a part's.
- `Chip` has a new field, `alternative_thresholds`, and a chip file a table of
  the same name: input thresholds that a register selects.
- `AvrCore` has a new field, `vector_words`, and `[core.avr]` a key of the same
  name: how many words an interrupt vector takes.
- `AvrCore` has a new field, `spm_ignores_other_commands`, and `[core.avr]` a
  key of the same name: whether SPMCSR ignores what is no command.
- `AvrCore` has a new field, `spm_erase_pages`, and `[core.avr]` a key of the
  same name: how many pages self-programming erases at once.
- `AvrClocks` has a new field, `rc_by_osccal`, and `[core.avr.clocks]` a key of
  the same name: points of the RC oscillator's frequency over OSCCAL.
- `AvrClocks` has a new field, `reset_ck`, and `[core.avr.clocks]` a key of the
  same name: the cycles of the clock in the delay from reset.
- Needs Rust 1.95 or later. It was 1.91.

### Additions

- A family file may say with `pad` how it names the pads of its ports, such as
  `PIO1_5`, and with `port_bits` that one peripheral has the bits of all ports.
  The pads of a single port may be named without its number, such as `GPIO13`.
- A kind may give its `interrupts` by variant.
- `Core::checked` says whether a core's description is checked.

## 0.2.0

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
