# Design

How Microsim is built, and why. [README.md](../README.md) has the goals and
[AGENTS.md](../AGENTS.md) the rules for working on it. The details are in each
crate's documentation, which these pages point to rather than repeat.

- [Time](time.md): one timeline, instants and their rounds, clocks, and CPUs
  that run ahead of everything else.
- [Chips](chips.md): chips built from descriptions, a model per kind of
  peripheral, and faults on everything else.
- [Peripherals](peripherals.md): registers and an `async` function, counters
  that catch up by arithmetic, and the cores.
- [Testing](testing.md): tests at the pins, the datasheet as the judge, and
  other simulators as witnesses.

## Layers

```
┌──────────────────────────────────────────────────────────────────┐
│ Frontends: the CLI                                         cli   │
├──────────────────────────────────────────────────────────────────┤
│ The façade users depend on                            microsim   │
├────────────────────────┬─────────────────────┬───────────────────┤
│ Chips                  │ Cores               │ Off the chip      │
│ stm32: STM32C0         │ arm: Cortex-M0+     │ devices: a serial │
│ microchip/avr: ATmega  │ microchip/avr: AVR  │   port            │
│ wdc: a W65C02S board   │ wdc: W65C02S        │ logic: gates,     │
│                        │ riscv: Hazard3      │   74HC00, 04, 08, │
│                        │ stm8: STM8          │   32, 74, 86,     │
│                        │                     │   138, 154, 165,  │
│                        │                     │   244, 245, 573,  │
│                        │                     │   595, 74LS00,    │
│                        │                     │   02, 04, 08, 32, │
│                        │                     │   86, 138, 139,   │
│                        │                     │   245, CD4017B    │
│                        │                     │ parts: W25Q16JV,  │
│                        │                     │   24XX EEPROMs,   │
│                        │                     │   MCP23017,       │
│                        │                     │   MCP23S17,       │
│                        │                     │   PCF8574,        │
│                        │                     │   PCA9685,        │
│                        │                     │   DS3231,         │
│                        │                     │   DS18B20, I²C,   │
│                        │                     │   1-Wire, SPI     │
├────────────────────────┴─────────────────────┴───────────────────┤
│ Descriptions: chipdesc, with drafts from svd and microchip/atdf  │
├──────────────────────────────────────────────────────────────────┤
│ core: time, nets, tasks, devices, chips, faults, findings, VCD   │
│ loader: ELF and Intel HEX                                        │
└──────────────────────────────────────────────────────────────────┘
```

- `core` knows no chip. It has the simulation (`sim`): time, nets, the tasks
  and devices on a board, and the loop that runs them. It also has what every
  chip is made of: a `Machine` that runs a core with its memory and
  peripherals (`chip`), and the framework peripherals are written in
  (`peripheral`).
- `arm`, `microchip/avr`, `riscv`, `stm8` and `wdc` each have a CPU core.
  `riscv` and `stm8` have a bare machine with only flash and RAM. `arm` also
  has a machine for a Cortex-M0+ with a vendor's peripherals around it, which
  `stm32` fills in. The AVR crate has its chips itself, and `wdc` a board
  with RAM, ROM, W65C22s and W65C51Ns at addresses the board decodes.
- `chipdesc` reads chip descriptions. `svd` and `microchip/atdf` read the
  vendors' own, and `tools/svd2chipdesc` and `tools/atdf2chipdesc` draft
  descriptions from them.
- `logic`, `parts` and `devices` are what sits on the board around a chip.
  `logic` has the pins and gates parts are written with, and the 74-series
  logic chips. `parts` has models of other real parts, such as memories,
  held to their datasheets: what firmware does against the datasheet is a
  finding. `devices` has test equipment, such as a serial port, which is
  idealised and is how a test drives the board and reads it.
- `microsim` re-exports the others behind features. The CLI and any other
  frontend use it, and add no simulation logic of their own.
- `microchip/mchp`, `tools/simavr-trace` and `tools/unicorn-trace` run other
  simulators for the differential tests.
- `asm` assembles the small programs of the tests.

## Principles

These shape everything in the pages that follow. AGENTS.md has them in full.

- **Never silently wrong.** What is not modelled faults when firmware touches
  it. What works by luck on hardware is a finding.
- **Deterministic.** The libraries do no I/O and never read the wall clock.
  The same firmware and inputs give the same run.
- **Library first.** The crates are the product.
- **Async first.** Peripherals and devices are `async` tasks that wait on
  registers, pins and clocks.
