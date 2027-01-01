# Architecture

Microsim is a set of crates, one for each layer and each chip family. An arrow
points from a crate to a crate it depends on. Those that follow from other
arrows are left out. The registry has every chip crate but `wdc`, which the façade
depends on itself.

```mermaid
flowchart TD
    cli["cli<br>the command line"] --> microsim["microsim<br>the façade"]
    microsim --> boards["board<br>boards from files"] & devices["devices<br>test equipment"]
    boards --> registry["registry<br>parts by name"] & netlist["netlist<br>KiCad netlists"]
    registry --> chips & parts["parts<br>real parts"]
    parts & devices --> proto["proto<br>bus protocols"]

    subgraph chips [Chips]
        py32 --> armchips["stm32<br>rp<br>nrf<br>lpc"]
        ch32 --> armchips
        esp
        others["avr, stm8<br>msp430, wdc<br>with their cores"]
    end

    armchips --> arm["arm<br>Cortex-M cores"]
    ch32 & esp --> riscv
    chips --> desc["desc<br>chip descriptions"]
    arm & riscv["riscv<br>RISC-V cores"] & desc & proto --> core["core<br>the simulation"]
    microsim --> riscv
    core --> loader["loader<br>ELF and Intel HEX"]
```

## Command line

The `microsim` command, in `microsim-cli`, runs firmware on a single part with
nothing connected to it. `microsim run` takes any AVR, STM32, CH32V003, nRF52840
or LPC55S69 part of the registry, by its ordering code, such as `ATmega328P-PU`
or `STM32C031C6T`. It can attach a serial port to the part's serial pins and
print what the firmware sends, or a debug probe to a CH32V003, and write the
waveforms of the part's pins to a [VCD][vcd] file.

## The façade

The `microsim` crate is a façade crate. It re-exports the other crates that
make up Microsim, allowing you to easily add it to a project as a single
dependency, without having to worry about picking the right versions for the
crates. Each chip family and architecture is behind a feature, and `full` turns
on all of them. The CLI and any other frontend use it, and add no simulation
logic of their own.

The `microsim-registry` crate has the registry of the parts that the enabled
families describe. It builds a chip or a part by its ordering code, whatever its
family. The façade re-exports both.

## Parts and devices

The `microsim-proto` crate has the protocols that parts and chips on a bus
share: [I²C][i2c], [I²S][i2s], [SPI][spi], [1-Wire][1wire], USB and CAN, at the
level of the pins. I²C, I²S, SPI and 1-Wire come with a bench that stands in for
the controller.

The `microsim-parts` crate has models of real parts, held to their datasheets,
and the [gates][gate], [buffers][buffer] and [decoders][decoder] that they are
made of. The parts include [74-series][7400] and [4000-series][4000] logic
chips, memories, I/O expanders, a [PWM controller][pwm], a [real-time
clock][rtc], a clock oscillator, a temperature sensor and a transistor, each group
behind a feature. If the parts are driven in a way that violates the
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
The [format](board-format.md) has a page of its own. `board/boards` has the
boards that come with Microsim, which other board files use by their names.

For a board from a netlist, a catalogue says which part of `microsim-parts` each
component's value stands for, and the board's nets keep the netlist's names. A
component the catalogue does not know, or a chip whose supply pins are not on
the supply, is an error. Components such as LEDs are left out by name, with a
reason.

The `microsim-devices` crate has test equipment, for example serial ports, or a
monitor that tells how long each LED of a matrix was lit. It is idealised and
designed to be driven by a test.

## Chips

Microsim implements chips from different vendors. These are implemented
according to the manufacturer's datasheets and reference manuals, and
cross-tested against other simulators. Where the documents leave
timing or behaviour open, a test on hardware settles it where there is one.

Every chip is instantiated from a chip description, which is implemented in
`microsim-desc`. This is similar to SVD files or ATDF files, but has
specific information that Microsim needs. The `svd2chipdesc` and
`atdf2chipdesc` tools (in `tools/`) draft a chip description from a vendor's
[SVD][svd] or ATDF file, which `microsim-svd` and `microsim-atdf` read, and
`msp430gcc2chipdesc` from TI's msp430-gcc support files, which
`microsim-msp430-gcc` reads. The vendors' files stay witnesses: tests check the
descriptions against them.

[Supported hardware](hardware.md) lists the chips.

## CPU cores

A core that more than one chip family uses has a crate of its own. The others
are in the crate of their family.

- `microsim-arm` (`arm`) has the [Cortex-M0+][cortex-m0plus], and a machine for
  it with a vendor's peripherals around it, which `microsim-stm32` and
  `microsim-rp` fill in. It also has the ARMv7-M core of the
  [Cortex-M4][cortex-m4], a type of its own, which the STM32F303, the STM32F411
  and the nRF52840 are built on, and the ARMv8-M core of the
  [Cortex-M33][cortex-m33], another, for the STM32U5, the LPC55S69 and the
  RP2350. What the two run alike is shared as functions.
- `microsim-riscv` (`riscv`) has [RISC-V][riscv] cores, each in a module of its
  own with a bare machine with only flash and RAM: the [Hazard3][hazard3] in
  `hazard3`, the QingKe V2A in `qingke`, and the ESP-RISC-V CPU of the ESP32-C3
  in `esp_rv`. Each also has the microcontroller that a chip is built on: the
  [RP2350][rp2350] in `microsim-rp`, the [CH32V003][ch32v003] in
  `microsim-ch32`, and the [ESP32-C3][esp32c3] in `microsim-esp`. What the cores
  run alike is shared as functions.
- `microsim-stm8` (`stm8`) has the [STM8][stm8] core, a bare machine, and its
  chips.
- `microsim-msp430` (`msp430`) has the [MSP430][msp430] core, a bare machine,
  and its chips.
- `microsim-avr` (`avr`) has the [AVR][avr] core, together with its chips.
- `microsim-wdc` (`wdc`) has the [W65C02S][w65c02s], together with its board.

## Core

The `microsim-core` crate has the simulation, which consists of time, nets,
pins, the air that radios share, the tasks and devices on a board, and the loop
that runs them, with the faults and findings that stop a run and the VCD output.
It also has the `Machine` struct that every chip is made up of, and the
framework peripherals are written in.

The `microsim-loader` crate reads firmware: [ELF][elf] files and
[Intel HEX][ihex].

## Examples

The `examples` directory has programs built on the façade, such as
[Conway's Game of Life][life] on a grid of ATmega328Ps, with the cells'
firmware.

## Tools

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

[7400]: https://en.wikipedia.org/wiki/7400-series_integrated_circuits
[4000]: https://en.wikipedia.org/wiki/4000-series_integrated_circuits
[i2c]: https://en.wikipedia.org/wiki/I2C
[i2s]: https://en.wikipedia.org/wiki/I2S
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
[svd]: https://arm-software.github.io/CMSIS_5/SVD/html/svd_Format_pg.html
[avr]: https://ww1.microchip.com/downloads/en/DeviceDoc/AVR-InstructionSet-Manual-DS40002198.pdf
[stm8]: https://www.st.com/en/microcontrollers-microprocessors/stm8-8-bit-mcus.html
[msp430]: https://www.ti.com/microcontrollers-mcus-processors/msp430-microcontrollers/overview.html
[rp2350]: https://www.raspberrypi.com/products/rp2350/
[cortex-m0plus]: https://developer.arm.com/Processors/Cortex-M0-Plus
[cortex-m4]: https://developer.arm.com/Processors/Cortex-M4
[cortex-m33]: https://developer.arm.com/Processors/Cortex-M33
[hazard3]: https://github.com/Wren6991/Hazard3
[ch32v003]: https://www.wch-ic.com/products/CH32V003.html
[esp32c3]: https://www.espressif.com/en/products/socs/esp32-c3
[w65c02s]: https://www.westerndesigncenter.com/wdc/w65c02s-chip.php
[simavr]: https://github.com/buserror/simavr
[unicorn]: https://www.unicorn-engine.org/
