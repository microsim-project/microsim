# Chips

A chip is built from a description of it, with a model for each kind of
peripheral it has. Everything the description has that no model covers is
still there, and faults when firmware touches it.

## Descriptions

A description is a set of TOML files in our own format, which
`desc/FORMAT.md` defines:

- a **family file** with the rules every chip of the family follows
- a **kind file** for each kind of peripheral, such as the STM32C0's USART,
  with its registers, interrupts and signals
- a **chip file** for each chip: its core, memories, which peripheral of which
  kind sits where, its pads and packages, and its fuses

The descriptions are with the crates that model the families: `stm32/chips/c0`,
`py32/chips/f0`, `stm8/chips/stm8s`, `avr/chips/atmega48`,
`avr/chips/atmega16u4`, `avr/chips/atmega640`, `avr/chips/atmega8u2`,
`avr/chips/attiny13a`, `avr/chips/attiny2313a`, `avr/chips/attiny24a`,
`avr/chips/attiny25`, `avr/chips/attiny48`, `avr/chips/attiny261a`,
`avr/chips/attiny441`, `avr/chips/attiny828`, `avr/chips/attiny1634`,
`avr/chips/attiny87`, `avr/chips/attiny43u`, `rp/chips/rp2040`,
`nrf/chips/nrf52`, `msp430/chips/x2xx` and `msp430/chips/fr2xx`. A board is
described the same way, with its memories and peripherals where it decodes them:
`wdc/boards/sbc`.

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
one, with a vendor's peripherals put around it by `arm::mcu::Builder`. The
builder holds the core's config and a `Layout` of memories, peripherals and
pins, which is the same for each core, so that peripheral models do not depend
on it. An AVR chip is built in the AVR crate. Both run in a simulation through
`core::chip::Machine`, the same for every core.

A `Machine` has one core, or two that share its memory and peripherals, as on
the RP2040. Two take turns: the one that is furthest behind in time goes next,
one instruction at a time, or one word at a time for an instruction that moves
several.

Chip-wide state that several peripherals depend on, such as the STM32's clock
tree and clock gates, is owned by the chip and shared with the peripherals
through their bus context. Peripherals hear of each other only through it and
through nets.

## Parts in a simulation

A `Part` is the outside view of what was placed in a simulation, the same for
a chip of any core: its component, its name and the nets of its pins. A part
that runs code has its CPU as an `Id<dyn Cpu>`, which `Sim::cpu` hands back
to ask how far it has run.

`microsim::part` builds one by its name, without the caller knowing its
family. A part around the chips is built the same way, such as an
`SN74HC595N`, if it has a description of its own (see
[Peripherals](peripherals.md)):

```rust
let rails = sim.supply_add("VCC", "GND", 5.0);
let u1 = microsim::part("ATmega328P-PU")?
    .pad("PB5", led)?
    .rails(rails)
    .fuse("CKSEL", 0b1111)?
    .firmware(&elf)?
    .memory("eeprom", &settings)?
    .build("U1", &mut sim)?;
let xtal = Pins { input: u1.pad("PB6")?, output: u1.pad("PB7")?, ground: rails.gnd };
let crystal = Crystal::new(Frequency::from_mhz(16));
let mut y1 = sim.component_build("Y1", None);
crystal_add(&mut y1, xtal, crystal, Capacitance::from_pf(22));
```

Each step is checked against the part's description, and fails at once: a
pad must be on a pin of the part's package, and a fuse must be one the chip
has. A pin is wired by its pad's name, as firmware has it, or by its name in
the package, such as `"19"`, as a netlist has it. A memory is programmed by its
name in the description.

A crystal is a part of the board, on the nets of the chip's pins, and so are its
load capacitors. The chip's fuses or its firmware decide whether it runs from
the crystal (see [Analog parts](analog.md)). A clock from outside is one too: an
oscillator on the net of the chip's clock pin.

A part is powered through its supply pins. Each is wired by its name in the
package, as any pin, and `rails` powers those that are left: a supply from the
positive rail and a ground from the ground. A supply or a ground on no net
fails the build, as a chip without power does nothing. A pin for a reference
or a regulator's capacitor may stay open. A chip's drivers are between one
pair of rails, so supplies on different nets are refused, and grounds too. The
exception is a supply that no modelled pad is on, as an RP2040's DVDD or an
STM32's VBAT, if the chip's description says so. A supply that the chip can make
for itself is not on the rails: `rails` leaves an RP2040's DVDD to its
regulator, by wiring it to VREG_VOUT.

The supplies need a voltage, which `Sim::supply_add` holds between the rails it
adds. While a chip runs, each supply is checked against the operating range that
the part's datasheet gives. A supply at 0 V is a finding of the kind
`Unpowered`, one whose voltage nobody knows a finding of the kind
`UnknownVoltage`, and one outside its range a finding of the kind `SupplyRange`,
at the start or whenever it happens. A clock that is faster than the datasheet
allows at the supply's voltage, as 16 MHz is for an ATmega328P at 3.3 V, is a
finding of the kind `SpeedGrade`, but not while the chip is held in reset or
sleeps in a mode that stops the clock. `Sim::allow` lets any of them pass, and
`Sim::allow_on` those on one net, as for a supply that a test switches off.

A chip whose pads have no supply runs no code and drives no pin, whether or not
the finding is allowed. When the supply returns, the chip starts as at power-on:
RAM and registers are as nothing has written them, the start-up time and the
board's clock count from then, and only flash, EEPROM and fuses are kept. The
chip's cycles go on counting. A supply of its own, such as a battery on an
STM32's VBAT, that stays on meanwhile is a fault, as nothing models what it
keeps running. A chip that lacks only a supply that no modelled pad is on, as an
RP2040 its DVDD, runs on after the finding. So does one whose supply is below
its range but not at 0 V.

A parameter of the datasheet is set by its symbol, as the datasheet writes
it, such as `.param("tRSTTEMPO", "312 us")?` for a value measured on
hardware, or `.param("tRSTTEMPO", Param::Maximum)?`. A value of its own has
to be within the datasheet's limits, unless `param_force` sets it, and
`.params(Param::Typical)` chooses for every parameter of the part. What is
not chosen, the simulation chooses: anywhere between the limits, as its seed
decides, unless `Sim::params_set` says otherwise. `Param::Corner` keeps it to
the limits themselves.

What the outputs drive through is such a parameter: `ROL` for one that drives
low and `ROH` for one that drives high. `RPU` is the resistance of a pull-up.

A number that tells one chip from another, such as the DS18B20's serial number,
is a parameter as well, set by its hexadecimal digits:
`.param("serial", "00000A1B2C3D")?`. Unless it is set, it follows from the
seed and the part's reference, whatever is chosen for the other parameters.

A chip's errata differ between its silicon revisions. A part is of the revision
that its description is of, usually the latest, unless `.revision("Y")?` chooses
another that the description lists. The STM32G071's lists B, Y and X. The model
then has the errata of that revision, and DBG_IDCODE reads as it. The ATtiny85's
lists B, which has no BODS, and C.

A family takes part through a `Blueprint`: its configuration, with what the
builder asks of it, such as setting a fuse or a parameter. Every family has one.
A family refuses what it does not model. An RP2040 takes no firmware: it runs
its boot ROM, whose image is its memory `rom`, and the boot ROM loads the
firmware from the flash on the board.

## Faults

The simulation refuses to guess. A `Fault` stops the run and says why:

- A register the description has but no model implements faults with the
  peripheral's and the register's names: "TIM3: CR1 is not modelled yet".
- A setting a model does not cover, such as a timer's PWM mode or the
  Cortex-M0+'s deep sleep, faults naming the setting, and its peripheral if it
  has one.
- An access to an address with nothing there faults with the address.
- What the architecture leaves UNPREDICTABLE faults, rather than taking one
  chip's behaviour.
- Every fault names the component it happened in first, as in "IC3 (PCF8574):
  …", and a fault in a peripheral names the peripheral next.
- A short circuit names the net and the components that force it high and low.
  A simulation that does not settle names the components that keep waking each
  other.

A register without a model that acted as plain memory could make broken
firmware look like it works. A fault shows what to model next.

## Findings

A finding is softer than a fault: something that works by luck on hardware, if
at all, such as reading an input that nothing drives, or a setup time violated
at a flip-flop. A finding stops the run as a fault does, unless the simulation
was told to allow that kind of finding, everywhere or on the net it is about.
Allowed findings are still recorded. `core/src/finding.rs` lists the kinds.

A finding says what noticed it, such as the pin `CP`, and in which component.
A model is built through the `Builder` of a component, which `Sim::build`
gives, and its findings name that component. The board builder builds each part
it places in its own, such as "IC7 (74HCT574)", and a chip is one too, such as
"U1 (ATmega328P-AU)".
