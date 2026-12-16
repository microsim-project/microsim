# Design

Microsim's goal is to provide deterministic and cycle-accurate simulation of
digital circuits, and later of mixed digital and analog ones. It is implemented
in [Rust][rust], with a library-first approach. It is designed to be used as a
library, allowing you to reproduce your board in software, load firmware, and
write unit tests that simulate stimuli and capture effects.

## Principles

The principles follow from what Microsim is designed for, which is testing
firmware and electronic circuits like ordinary software.

- **Never silently wrong.** What is not modelled faults when firmware touches
  it. What works by luck on hardware is a finding. This lets Microsim report
  what hardware may let pass, for example undefined behaviour, the conditions a
  chip's errata describe, and signals outside a datasheet's limits, such as a
  pulse shorter than the minimum.
- **Hardware decides.** By default, models follow the vendor's documents.
  Vendor's documents are encoded as unit tests, which cite the source of the
  data. Tests are run against other simulators as witnesses. Where possible,
  behaviour is checked on real hardware, because datasheets can be wrong.
  Where a test on hardware disagrees with a datasheet, the hardware wins.
  Where sources disagree and no hardware test settles it, the code names both.
- **Deterministic.** The libraries do no I/O and never read the wall clock.
  The same firmware and inputs should always give the same run.
- **Library first.** The crates are the product. It's possible to build on top
  of Microsim, but using it as a library is the first-class use-case it is
  designed for.
- **Async first.** Peripherals and devices are `async` tasks that wait on
  registers, pins and clocks. Implementing cores and peripherals is much
  cleaner using the abstractions that async brings.
- **Tests work at the pins.** Tests drive and read the pins, as a test bench
  would. Firmware symbols are not the default, as production firmware has none.
- **Chips come from descriptions,** with a model per kind of peripheral.
  Often, manufacturers have families of chips that are related and differ only
  in RAM, flash and peripherals. Using descriptions instead of hard-coding
  variants in software makes it easy to add support for new models.

## Layers

```
┌──────────────────────────────────────────────────────────────────┐
│ Frontends: the CLI                                         cli   │
├──────────────────────────────────────────────────────────────────┤
│ The façade users depend on                            microsim   │
├───────────────────────────┬──────────────────────┬───────────────┤
│ Chips                     │ Cores                │ Off the chip  │
│ st/stm32: STM32C031       │ cores/arm: Cortex-M0+│ devices       │
│ rp: RP2040                │ cores/riscv: Hazard3 │ logic         │
│ microchip/avr: ATmega328P,│ microchip/avr: AVR   │ parts         │
│   ATmega168P              │ st/stm8: STM8        │               │
│ wdc: a W65C02S board      │ wdc: W65C02S         │               │
├───────────────────────────┴──────────────────────┴───────────────┤
│ Descriptions: chipdesc, with drafts from tools/svd and           │
│ microchip/atdf                                                   │
├──────────────────────────────────────────────────────────────────┤
│ core: time, nets, tasks, devices, chips, faults, findings, VCD   │
│ loader: ELF and Intel HEX                                        │
└──────────────────────────────────────────────────────────────────┘
```

### Command-line Interface

The Microsim command-line interface, in `microsim-cli`, is currently a stub.
`microsim run` runs firmware on a single chip with nothing connected to it: an
ATmega328P, an ATmega168P, an STM32C031 or the W65C02S board. It can attach a
serial port to the chip's serial pins and print what the firmware sends, and
write the waveforms of the chip's pins to a [VCD][vcd] file.

### Microsim crate

The `microsim` crate is a façade crate. It re-exports the other crates that
make up Microsim, allowing you to easily add it to a project as a single
dependency, without having to worry about picking the right versions for the
crates. Each chip family and architecture is behind a feature, and `full` turns
on all of them. The CLI and any other frontend use it, and add no simulation
logic of their own.

### Parts and devices

The `microsim-logic` crate has the primitives that digital logic is built from.
This includes pins, [gates][gate], [buffers][buffer] and [decoders][decoder],
written as `async` processes on nets, and the [I²C][i2c], [SPI][spi] and
[1-Wire][1wire] protocols that parts on a bus share.

The `microsim-parts` crate has models of real parts, built on these primitives
and held to their datasheets. This includes [74-series][7400] and
[4000-series][4000] logic chips, memories, I/O expanders, a [PWM
controller][pwm], a [real-time clock][rtc] and a temperature sensor, each group
behind a feature. If the parts are driven in a way that violates the
specification, they generate findings.

The `microsim-devices` crate has test equipment, for example serial ports. It
is idealised and designed to be driven by a test.

### Chips

Microsim implements chips from different vendors. These are implemented
according to the manufacturer's datasheets and reference manuals, and
cross-tested against other simulators. Validating timing and behaviour on
hardware where the documents are ambiguous is planned.

Every chip is instantiated from a chip description, which is implemented in
`microsim-chipdesc`. This is similar to SVD files or ATDF files, but has
specific information that Microsim needs. The `svd2chipdesc` and
`atdf2chipdesc` tools (in `tools/`) draft a chip description from a vendor's
[SVD][svd] or ATDF file, which `microsim-svd` and `microsim-atdf` read. The vendors'
files stay witnesses: tests check the descriptions against them.

The chips that are currently implemented are:

- The [ATmega328P][atmega328p] and [ATmega168P][atmega168p], in the
  `microsim-avr` crate.
- The [STM32C031][stm32c031], in the `microsim-stm32` crate.
- The Raspberry Pi [RP2040][rp2040], in the `microsim-rp` crate.
- A single-board computer with a [W65C02S][w65c02s], [W65C22s][w65c22] and
  [W65C51Ns][w65c51n], in the `microsim-wdc` crate.

### CPU cores

Each CPU core is in its own crate. A core that more than one vendor's chips use
is in `cores`, and the others stay with their vendor.

- `microsim-arm` (`cores/arm`) has the [Cortex-M0+][cortex-m0plus], and a
  machine for it with a vendor's peripherals around it, which `microsim-stm32`
  and `microsim-rp` fill in.
- `microsim-riscv` (`cores/riscv`) has the [Hazard3][hazard3] core of the
  [RP2350][rp2350], a [RISC-V][riscv] core, and a bare machine with only flash
  and RAM.
- `microsim-stm8` (`st/stm8`) has the [STM8][stm8] core, and a bare machine
  too.
- `microsim-avr` (`microchip/avr`) has the [AVR][avr] core, together with its
  chips.
- `microsim-wdc` (`wdc`) has the [W65C02S][w65c02s], together with its board.

### Core

The `microsim-core` crate has the simulation, which consists of time, nets, the
tasks and devices on a board, and the loop that runs them, with the faults and
findings that stop a run and the VCD output. It also has the `Machine` struct
that every chip is made up of, and the framework peripherals are written in.

The `microsim-loader` crate reads firmware: [ELF][elf] files and
[Intel HEX][ihex].

### Examples

The `examples` directory has programs built on the façade, such as
[Conway's Game of Life][life] on a grid of ATmega328Ps, with the cells'
firmware.

### Tools

The tools are what the tests and chip descriptions are made with. Microsim does
not depend on them.

- `microchip/mchp`, `tools/simavr-trace`, `tools/unicorn-trace` and
  `tools/hazard3-trace` run other simulators for the differential tests:
  Microchip's own, [simavr][simavr], [Unicorn][unicorn] and Hazard3's RTL.
- `tools/asm` assembles the small programs of the tests with the platform's own
  toolchain.
- `tools/svd`, `tools/svd2chipdesc` and `tools/atdf2chipdesc` read the vendors'
  descriptions and draft chip descriptions from them.

## Further reading

- [Time](time.md): one timeline, instants and their rounds, clocks, and CPUs
  that run ahead of everything else.
- [Chips](chips.md): chips built from descriptions, a model per kind of
  peripheral, and faults on everything else.
- [Peripherals](peripherals.md): registers and an `async` function, counters
  that catch up by arithmetic, and the cores.
- [Testing](testing.md): tests at the pins, the datasheet as the judge, and
  other simulators as witnesses.


[7400]: https://en.wikipedia.org/wiki/7400-series_integrated_circuits
[4000]: https://en.wikipedia.org/wiki/4000-series_integrated_circuits
[i2c]: https://en.wikipedia.org/wiki/I2C
[1wire]: https://en.wikipedia.org/wiki/1-Wire
[pwm]: https://en.wikipedia.org/wiki/Pulse-width_modulation
[rtc]: https://en.wikipedia.org/wiki/Real-time_clock
[gate]: https://en.wikipedia.org/wiki/Logic_gate
[buffer]: https://en.wikipedia.org/wiki/Digital_buffer
[decoder]: https://en.wikipedia.org/wiki/Binary_decoder
[spi]: https://en.wikipedia.org/wiki/Serial_Peripheral_Interface
[vcd]: https://en.wikipedia.org/wiki/Value_change_dump
[elf]: https://en.wikipedia.org/wiki/Executable_and_Linkable_Format
[ihex]: https://en.wikipedia.org/wiki/Intel_HEX
[life]: https://en.wikipedia.org/wiki/Conway%27s_Game_of_Life
[riscv]: https://en.wikipedia.org/wiki/RISC-V
[rust]: https://www.rust-lang.org/
[svd]: https://arm-software.github.io/CMSIS_5/SVD/html/svd_Format_pg.html
[atmega328p]: https://www.microchip.com/en-us/product/atmega328p
[atmega168p]: https://www.microchip.com/en-us/product/atmega168p
[avr]: https://ww1.microchip.com/downloads/en/DeviceDoc/AVR-InstructionSet-Manual-DS40002198.pdf
[stm32c031]: https://www.st.com/en/microcontrollers-microprocessors/stm32c031c6.html
[stm8]: https://www.st.com/en/microcontrollers-microprocessors/stm8-8-bit-mcus.html
[rp2040]: https://www.raspberrypi.com/products/rp2040/
[rp2350]: https://www.raspberrypi.com/products/rp2350/
[cortex-m0plus]: https://developer.arm.com/Processors/Cortex-M0-Plus
[hazard3]: https://github.com/Wren6991/Hazard3
[w65c02s]: https://www.westerndesigncenter.com/wdc/w65c02s-chip.php
[w65c22]: https://www.westerndesigncenter.com/wdc/w65c22-chip.php
[w65c51n]: https://www.westerndesigncenter.com/wdc/w65c51n-chip.php
[simavr]: https://github.com/buserror/simavr
[unicorn]: https://www.unicorn-engine.org/
