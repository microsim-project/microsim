# Chips

A chip is built from a description of it, with a model for each kind of
peripheral it has. Everything the description has that no model covers is
still there, and faults when firmware touches it.

## Descriptions

A description is a set of TOML files in our own format, which
[Chip description format](chip-format.md) defines:

- a **family file** with the rules every chip of the family follows
- a **kind file** for each kind of peripheral, such as the STM32C0's USART,
  with its registers, interrupts and signals
- a **chip file** for each chip: its core, memories, which peripheral of which
  kind sits where, its pads and packages, and its fuses

The descriptions are with the crates that model the families, and
[Chip descriptions](chipdesc.md) lists them. A board is described the same way,
with its memories and peripherals where it decodes them.

The format is ours, not a vendor's, because the vendors' files are not the
datasheet. They have mistakes, and they leave out what a simulation needs,
such as clock gates, reset values and pins. Our files are written from the
datasheet and the reference manual, and cite them by document, revision and
section.

### Parts

A chip is sold as parts: the chip in a package, with the memory sizes and
shipped fuses of that part. A part's name is its ordering code as the chip
file has it, such as "STM32C031F4P" or "ATmega328P-AU", so it fixes the
package. A longer code, with a temperature grade or a packing, is not a name,
unless parts differ by it, as the PY32F030's supply does by its temperature
grade.

`microsim::registry` lists the parts of every chip that the enabled families
describe, and finds one by name, in any case. Each family's crate has a table
of its chips, `CHIPS`, which the registry reads. A name that is not a part,
such as "ATmega328P", is an error that lists the parts close to it with their
packages.

### Checked entries

An entry that someone has compared with the document it cites says
`checked = true`. The models use only checked entries, so nothing reaches the
simulation that no one has read in the datasheet.

### Vendor files are witnesses

A vendor's SVD or ATDF, or TI's msp430-gcc support files, are witnesses, not
sources. `tools/svd2chipdesc`, `tools/atdf2chipdesc` and
`tools/msp430gcc2chipdesc` draft a description from one, with every entry
unchecked, as a start for writing one by hand. Tests then compare each
description with the vendor's file. Every difference is listed with the
section of the datasheet that decides it.

## Models

A model is written once for a kind of peripheral and serves every chip that
has that kind. It says which registers it implements, at which offsets, and
which signals it uses. Reading a description checks that it agrees, and fails
if it does not, as when a register is at another offset than the model has it.
So a chip that is built runs as described.

- STM32: a `stm32::Family` maps each kind to its model. A crate for another
  vendor's chips can define a family of its own, with models from `stm32`
  beside its own.
- AVR: `avr/src/device.rs` works out which model takes which
  registers, vectors and pins, by their names in the description.

A Cortex-M chip is a core from `arm`, the ARMv6-M, the ARMv7-M or the ARMv8-M
one, with a vendor's peripherals put around it by `core::chip::layout::Builder`,
which `arm::mcu` re-exports. The builder holds the core's config and a `Layout`
of memories, peripherals and pins, which is the same for each core, so that
peripheral models do not depend on it. A core of another architecture with 32-bit
addresses can use it too. An AVR chip is built in the AVR crate. Both run in a simulation through
`core::chip::Machine`, the same for every core.

A `Machine` has one core, or two that share its memory and peripherals, as on
the RP2040. Two take turns: the one that is furthest behind in time goes next,
one instruction at a time, or one word at a time for an instruction that moves
several.

Chip-wide state that several peripherals depend on, such as the STM32's clock
tree and clock gates, is owned by the chip and shared with the peripherals
through their bus context. Peripherals hear of each other only through it and
through nets.

## Parts

A `Part` is the outside view of what was placed in a simulation, the same for
a chip of any core: its component, its name and the nets of its pins. A part
that runs code has its CPU as an `Id<dyn Cpu>`, which `Sim::cpu` hands back
to ask how far it has run.

`microsim::part` builds one by its name, without the caller knowing its
family, as [Wiring parts](guide/parts.md) shows. Each step is checked against
the part's description. A part around the chips is built the same way, if it has
a description of its own (see [Peripherals](peripherals.md)).

A family takes part through a `Blueprint`: its configuration, with what the
builder asks of it, such as setting a fuse or a parameter. Every family has one.
A family refuses what it does not model. An RP2040, an RP2350 or an ESP32-C3 takes
no firmware: it runs its boot ROM, whose image is its memory `rom`. That of the
first two loads the firmware from the flash on the board. The flash of the
ESP32-C3 has no model yet.

## Faults and findings

The simulation refuses to guess. A register without a model that acted as plain
memory could make broken firmware look like it works, so it is a `Fault`, which
stops the run and shows what to model next. A finding is softer: something that
works by luck on hardware. [Faults and findings](guide/findings.md) has what
each of them covers.

A finding says what noticed it, such as the pin `CP`, and in which component.
A model is built through the `Builder` of a component, which `Sim::build`
gives, and its findings name that component. The board builder builds each part
it places in its own, such as "IC7 (74HCT574)", and a chip is one too, such as
"U1 (ATmega328P-AU)". `core/src/finding.rs` lists the kinds.
