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

An arrow points from a crate to a crate it depends on.

```mermaid
flowchart TD
    cli["cli<br>the command line"] --> microsim["microsim<br>the façade"]
    microsim --> registry & chips & cores & board
    registry["registry<br>parts by name"] --> chips & parts
    boards --> registry

    subgraph chips [Chips]
        stm32["stm32<br>STM32C031, STM32G071,<br>STM32F303, STM32F411,<br>STM32U545"]
        py32["py32<br>PY32F030, PY32F003,<br>PY32F002A, PY32F002B,<br>PY32F002B-C, PY32F021,<br>PY32F031, PY32F032,<br>PY32F040, PY32F040-E,<br>PY32F071, PY32F071-E,<br>PY32F072, PY32F072-E,<br>PY32L020"]
        rp["rp<br>RP2040"]
        nrf["nrf<br>nRF52840"]
        avr["avr<br>ATmega328P, ATmega168P,<br>ATmega32U4, ATmega2560,<br>ATmega16U2, ATtiny13A,<br>ATtiny2313A, ATtiny4313,<br>ATtiny24A, ATtiny44A,<br> ATtiny84A, ATtiny25,<br>ATtiny45, ATtiny85,<br>ATtiny48, ATtiny88,<br>ATtiny261A, ATtiny461A,<br>ATtiny861A, ATtiny441,<br>ATtiny841, ATtiny828,<br>ATtiny1634, ATtiny87,<br>ATtiny167, ATtiny43U<br>and the AVR core"]
        stm8["stm8<br>STM8S003, STM8S103,<br>STM8S105, STM8S207<br>and the STM8 core"]
        msp430["msp430<br>MSP430G2553, MSP430FR2433<br>and the MSP430 core"]
        wdc["wdc<br>a W65C02S board<br>and its core"]
    end

    subgraph cores [Cores]
        arm["arm<br>Cortex-M0+, Cortex-M4, Cortex-M33"]
        riscv["riscv<br>Hazard3"]
    end

    subgraph board [Off the chip]
        parts["parts<br>real parts"] --> proto["proto<br>I²C, SPI, 1-Wire, USB, CAN"]
        devices["devices<br>test equipment"] --> proto
        netlist["netlist<br>KiCad netlists"]
        boards["board<br>boards from files<br>and netlists"] --> parts & netlist
    end

    py32 --> stm32
    stm32 & rp & nrf --> arm
    chips --> desc["desc<br>chip descriptions"]
    chips & cores & board --> core["core<br>time, nets, pins, tasks, chips,<br>faults, findings, VCD"]
    core --> loader["loader<br>ELF and Intel HEX"]
```

### Command-line Interface

The Microsim command-line interface, in `microsim-cli`, is currently a stub.
`microsim run` runs firmware on a single part with nothing connected to it:
any AVR, STM32 or nRF52840 part of the registry, by its ordering code, such as
`ATmega328P-PU` or `STM32C031C6T`. It can attach a serial port to the part's
serial pins and print what the firmware sends, and write the waveforms of the
part's pins to a [VCD][vcd] file.

### Microsim crate

The `microsim` crate is a façade crate. It re-exports the other crates that
make up Microsim, allowing you to easily add it to a project as a single
dependency, without having to worry about picking the right versions for the
crates. Each chip family and architecture is behind a feature, and `full` turns
on all of them. The CLI and any other frontend use it, and add no simulation
logic of their own.

The `microsim-registry` crate has the registry of the parts that the enabled
families describe. It builds a chip or a part by its ordering code, whatever its
family. The façade re-exports both.

### Parts and devices

The `microsim-proto` crate has the protocols that parts and chips on a bus
share: [I²C][i2c], [SPI][spi], [1-Wire][1wire], USB and CAN, at the
level of the pins. I²C, SPI and 1-Wire come with a bench that stands in for the
controller.

The `microsim-parts` crate has models of real parts, held to their datasheets,
and the [gates][gate], [buffers][buffer] and [decoders][decoder] that they are
made of. The parts include [74-series][7400] and [4000-series][4000] logic
chips, memories, I/O expanders, a [PWM controller][pwm], a [real-time
clock][rtc], a clock oscillator and a temperature sensor, each group behind a
feature. If the parts are driven in a way that violates the
specification, they generate findings.

The `microsim-netlist` crate reads the netlists that boards are built from:
which components a board has and which of their pins each net connects. It
reads the netlists that [KiCad][kicad] exports, and holds them as plain data,
knowing nothing of what the components do.

The `microsim-board` crate builds a board with no code of its own, from a board
file or from its netlist.

A board file is a TOML file that lists a board's components, by their ordering
codes or their values, and what each of their pins is on. A board can be a
component of another, so a test setup can use an Arduino as a part.
`board/FORMAT.md` defines the format. `board/boards` has the boards that come
with Microsim, which other board files use by their names.

For a board from a netlist, a catalogue says which part of `microsim-parts` each
component's value stands for, and the board's nets keep the netlist's names. A
component the catalogue does not know, or a chip whose supply pins are not on
the supply, is an error. Components such as LEDs are left out by name, with a
reason.

The `microsim-devices` crate has test equipment, for example serial ports. It
is idealised and designed to be driven by a test.

### Chips

Microsim implements chips from different vendors. These are implemented
according to the manufacturer's datasheets and reference manuals, and
cross-tested against other simulators. Validating timing and behaviour on
hardware where the documents are ambiguous is planned.

Every chip is instantiated from a chip description, which is implemented in
`microsim-desc`. This is similar to SVD files or ATDF files, but has
specific information that Microsim needs. The `svd2chipdesc` and
`atdf2chipdesc` tools (in `tools/`) draft a chip description from a vendor's
[SVD][svd] or ATDF file, which `microsim-svd` and `microsim-atdf` read, and
`msp430gcc2chipdesc` from TI's msp430-gcc support files, which
`microsim-msp430-gcc` reads. The vendors' files stay witnesses: tests check the
descriptions against them.

The chips that are currently implemented are:

- In the `microsim-avr` crate, the [ATmega328P][atmega328p] and
  [ATmega168P][atmega168p] without timer 2's asynchronous operation and the
  TWI's arbitration and bus errors. The [ATmega32U4][atmega32u4] without its
  ADC's temperature sensor, and the TWI's arbitration and bus errors. The
  [ATmega2560][atmega2560] without timer 2's asynchronous operation and the
  TWI's arbitration and bus errors. The [ATmega16U2][atmega16u2] without its comparator's digital
  input disable, its watchdog's clock dividers above 7, its unique serial
  number, or direct drive and reading of D+ and D-. The
  [ATtiny13A][attiny13a], ATtiny2313A, [ATtiny4313][attiny4313], ATtiny24A,
  ATtiny44A and [ATtiny84A][attiny84a]. The ATtiny25, ATtiny45 and
  [ATtiny85][attiny85] without the ATtiny15's clock. The ATtiny48 and
  [ATtiny88][attiny88] without the TWI's arbitration and bus errors. The
  ATtiny261A, ATtiny461A and [ATtiny861A][attiny861a] without the hysteresis of
  their comparator. The ATtiny441 and [ATtiny841][attiny841] without their
  TWI's collisions, the hysteresis and the output pins of their comparators, the
  sampled brown-out detector and the pins' high drive. The
  [ATtiny828][attiny828] without the collisions of its TWI, the hysteresis of
  its comparator, the sampled brown-out detector and the high drive of port C.
  The [ATtiny1634][attiny1634] without the collisions of its TWI, the hysteresis
  of its comparator, the sampled brown-out detector and the hardware for touch
  sensing. The [ATtiny87 and 167][attiny167] without a clock switch to or
  from what is on XTAL1, the clock monitoring of their watchdog, the current
  source and the output of the voltage reference. The [ATtiny43U][attiny43u]
  without its boost converter.
- The [STM32C031][stm32c031], STM32G071 and STM32F303, in the `microsim-stm32`
  crate, and the STM32F411 and the STM32U545 with models of some of their
  peripherals, which the documentation of `stm32f411` and `stm32u545` lists.
- The [STM8S003, STM8S103, STM8S105 and STM8S207][stm8], in the `microsim-stm8`
  crate.
- The [MSP430G2553 and MSP430FR2433][msp430], in the `microsim-msp430` crate.
- The Puya [PY32F030][py32f0], [PY32F003][py32f0] and [PY32F002A][py32f0], in
  the `microsim-py32` crate, without TIM1's channel 4 as the ADC's hardware
  trigger.
- The Puya [PY32F002B][py32f0] and its wafer version C, the
  [PY32F002B-C][py32f0], in the same crate, without TIM1's channel 4 as the
  ADC's hardware trigger.
- The Puya [PY32L020][py32f0], in the same crate, without TIM1's channel 4 as
  the ADC's hardware trigger, and with Deep_stop mode only while the LSI clocks
  nothing and the comparators are off.
- The Puya [PY32F021][py32f0], in the same crate, as a description with models
  of some of its peripherals, which the crate's documentation lists.
- The Puya [PY32F031][py32f0], in the same crate, as a description with models
  of some of its peripherals, which the crate's documentation lists.
- The Puya [PY32F032][py32f0], in the same crate, as a description with models
  of some of its peripherals, which the crate's documentation lists.
- The Puya [PY32F040][py32f0], [PY32F071][py32f0] and [PY32F072][py32f0], and
  their later versions, the [PY32F040-E][py32f0], [PY32F071-E][py32f0] and
  [PY32F072-E][py32f0], in the same crate, as descriptions with models of some
  of their peripherals, which the crate's documentation lists.
- The Raspberry Pi [RP2040][rp2040], in the `microsim-rp` crate.
- The Nordic [nRF52840][nrf52840], in the `microsim-nrf` crate, with its core
  and memories, and of the peripherals the CLOCK, the POWER, the NVMC, the write
  protection of the ACL, the UICR, the FICR, the GPIO, the GPIOTE, the SAADC,
  the TIMERs, the RTCs, the WDT, the PWMs, the UART, the UARTEs, the SPIs, the
  SPIMs, the SPISs, the TWIs, the TWIMs, the TWISs, the QSPI, the USBD, the
  TEMP, the RNG, the PPI, the EGUs and the FPU's interrupt.
- A single-board computer with a [W65C02S][w65c02s], [W65C22s][w65c22] and
  [W65C51Ns][w65c51n], in the `microsim-wdc` crate.

### CPU cores

A core that more than one chip family uses has a crate of its own. The others
are in the crate of their family.

- `microsim-arm` (`arm`) has the [Cortex-M0+][cortex-m0plus], and a
  machine for it with a vendor's peripherals around it, which `microsim-stm32`
  and `microsim-rp` fill in. It also has the ARMv7-M core of the
  [Cortex-M4][cortex-m4], a type of its own, which the STM32F303, the STM32F411
  and the nRF52840 are built on, and the ARMv8-M core of the [Cortex-M33][cortex-m33], another,
  for the STM32U545. What the two run alike is shared as functions.
- `microsim-riscv` (`riscv`) has the [Hazard3][hazard3] core of the
  [RP2350][rp2350], a [RISC-V][riscv] core, and a bare machine with only flash
  and RAM.
- `microsim-stm8` (`stm8`) has the [STM8][stm8] core, a bare machine, and
  its chips.
- `microsim-msp430` (`msp430`) has the [MSP430][msp430] core, a bare
  machine, and its chips.
- `microsim-avr` (`avr`) has the [AVR][avr] core, together with its chips.
- `microsim-wdc` (`wdc`) has the [W65C02S][w65c02s], together with its board.

### Core

The `microsim-core` crate has the simulation, which consists of time, nets,
pins, the tasks and devices on a board, and the loop that runs them, with the
faults and findings that stop a run and the VCD output. It also has the
`Machine` struct that every chip is made up of, and the framework peripherals
are written in.

The `microsim-loader` crate reads firmware: [ELF][elf] files and
[Intel HEX][ihex].

### Examples

The `examples` directory has programs built on the façade, such as
[Conway's Game of Life][life] on a grid of ATmega328Ps, with the cells'
firmware.

### Tools

The tools are what the tests and chip descriptions are made with. Microsim does
not depend on them.

- `tools/mchp`, `tools/simavr-trace`, `tools/unicorn-trace`,
  `tools/hazard3-trace`, `tools/ucsim-trace` and `tools/msp430-trace` run other
  simulators for the differential tests: Microchip's own, [simavr][simavr],
  [Unicorn][unicorn], Hazard3's RTL, SDCC's ucsim_stm8 and GDB's MSP430
  simulator.
- `tools/asm` assembles the small programs of the tests with the platform's own
  toolchain.
- `tools/svd`, `tools/atdf`, `tools/msp430-gcc`, `tools/svd2chipdesc`,
  `tools/atdf2chipdesc` and `tools/msp430gcc2chipdesc` read the vendors'
  descriptions and draft chip descriptions from them.

## Further reading

- [Time](time.md): one timeline, instants and their rounds, clocks, and CPUs
  that run ahead of everything else.
- [Analog parts](analog.md): parts as data on the nets, and what happens where
  their effect is not modelled.
- [Chips](chips.md): chips built from descriptions, a model per kind of
  peripheral, and faults on everything else.
- [Chip descriptions](chipdesc.md): where the descriptions are, how one is
  drafted, checked and tested, and how it becomes a chip.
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
[kicad]: https://www.kicad.org/
[elf]: https://en.wikipedia.org/wiki/Executable_and_Linkable_Format
[ihex]: https://en.wikipedia.org/wiki/Intel_HEX
[life]: https://en.wikipedia.org/wiki/Conway%27s_Game_of_Life
[riscv]: https://en.wikipedia.org/wiki/RISC-V
[rust]: https://www.rust-lang.org/
[svd]: https://arm-software.github.io/CMSIS_5/SVD/html/svd_Format_pg.html
[atmega328p]: https://www.microchip.com/en-us/product/atmega328p
[atmega168p]: https://www.microchip.com/en-us/product/atmega168p
[atmega32u4]: https://www.microchip.com/en-us/product/atmega32u4
[atmega2560]: https://www.microchip.com/en-us/product/atmega2560
[atmega16u2]: https://www.microchip.com/en-us/product/atmega16u2
[attiny13a]: https://www.microchip.com/en-us/product/attiny13a
[attiny4313]: https://www.microchip.com/en-us/product/attiny4313
[attiny84a]: https://www.microchip.com/en-us/product/attiny84a
[attiny85]: https://www.microchip.com/en-us/product/attiny85
[attiny88]: https://www.microchip.com/en-us/product/attiny88
[attiny861a]: https://www.microchip.com/en-us/product/attiny861a
[attiny841]: https://www.microchip.com/en-us/product/attiny841
[attiny828]: https://www.microchip.com/en-us/product/attiny828
[attiny1634]: https://www.microchip.com/en-us/product/attiny1634
[attiny167]: https://www.microchip.com/en-us/product/attiny167
[attiny43u]: https://www.microchip.com/en-us/product/attiny43u
[avr]: https://ww1.microchip.com/downloads/en/DeviceDoc/AVR-InstructionSet-Manual-DS40002198.pdf
[stm32c031]: https://www.st.com/en/microcontrollers-microprocessors/stm32c031c6.html
[py32f0]: https://www.puyasemi.com/en/py32_series.html
[stm8]: https://www.st.com/en/microcontrollers-microprocessors/stm8-8-bit-mcus.html
[msp430]: https://www.ti.com/microcontrollers-mcus-processors/msp430-microcontrollers/overview.html
[nrf52840]: https://www.nordicsemi.com/Products/nRF52840
[rp2040]: https://www.raspberrypi.com/products/rp2040/
[rp2350]: https://www.raspberrypi.com/products/rp2350/
[cortex-m0plus]: https://developer.arm.com/Processors/Cortex-M0-Plus
[cortex-m4]: https://developer.arm.com/Processors/Cortex-M4
[cortex-m33]: https://developer.arm.com/Processors/Cortex-M33
[hazard3]: https://github.com/Wren6991/Hazard3
[w65c02s]: https://www.westerndesigncenter.com/wdc/w65c02s-chip.php
[w65c22]: https://www.westerndesigncenter.com/wdc/w65c22-chip.php
[w65c51n]: https://www.westerndesigncenter.com/wdc/w65c51n-chip.php
[simavr]: https://github.com/buserror/simavr
[unicorn]: https://www.unicorn-engine.org/
