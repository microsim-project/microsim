# Testing

[AGENTS.md][agents] has the rules for writing tests and the commands
that run them. This page is about what the tests are measured against.

## Hardware is the judge

A model follows the vendor's documents, and so do its tests: each behaviour
a datasheet describes has a test that cites the document, its revision and
the section. A test states what the datasheet says, not what the code
happens to do.

Datasheets can be wrong. Where a test on hardware disagrees with the
datasheet, or settles what it leaves open, the hardware wins and the test
cites it. Where sources disagree and nothing settles it, a comment above the
test names both.

## Other simulators are witnesses

The differential tests run the same programs on other simulators and compare
their state with ours. Where they disagree, the datasheet decides, unless
hardware has shown it wrong.

- **Unicorn** for the ARM cores: its Cortex-M0 for the ARMv6-M core, its
  Cortex-M4 for the ARMv7-M core and its Cortex-M33 for the ARMv8-M core. It
  does not count cycles, so it witnesses what instructions do, not how long
  they take.
- **simavr** for the AVR core: registers, memory and the cycle count.
- **Hazard3's RTL** for the Hazard3 core, at the revision in the RP2350,
  simulated with Verilator: registers and the cycle count, and memory at the
  end. The RTL is the design itself, so where it and the datasheet disagree
  on what the RP2350 does, the RTL is the likelier to be right. Random
  programs and random encodings exercise it beyond the hand-written tests.
- **The Hazard3 core** for the QingKe V2A core and the ESP-RISC-V CPU: every
  16-bit instruction of the C extension and the base instructions with random
  operands, from random registers. They share their arithmetic, which this does
  not check.
- **ucsim_stm8**, SDCC's simulator, for the STM8 core: registers and the cycle
  count, and RAM at the end. The instructions whose cycles it counts otherwise
  than the manual are listed in the test.
- **GDB's MSP430 simulator** for the MSP430 core and CPUX: registers, and RAM at
  the end. It does not count cycles.
- **Microchip's simulator cores** for the ATmega168P and the ATmega2560, in
  `tools/mchp`. Each is compiled from Microchip's hardware description of
  the chip, so it witnesses the peripherals too, where the datasheet says
  nothing.

All but Microchip's are compared after every instruction, apart from what is
compared at the end.

Test suites that others wrote are witnesses too:

- **SingleStepTests**, the wdc65c02 set, for the W65C02S core: 10,000
  instructions for each opcode, with the registers and memory before and after
  and every bus cycle.
- **Klaus Dormann's functional tests** for the W65C02S core: programs that
  test every instruction and run to a trap at success or at the failed check.
- **riscv-arch-test**, the RISC-V certification tests, for the Hazard3 core,
  the ESP-RISC-V CPU and the QingKe V2A: programs that check themselves against
  results of the Sail reference model.

The first two are read from submodules in `vendor`, so their tests are
`#[ignore]`d. The programs of riscv-arch-test are checked in.

The vendors' description files, SVD, ATDF and TI's support files, are witnesses
in the same way for our chip descriptions (see [Chips](chips.md)).

The simulators but Microchip's need tracers that `nix develop` builds, so their
tests are `#[ignore]`d. Microchip's cores come from the `resources` submodule
and run only on Linux on x86-64.

## Tests work at the pins

A test drives a chip's pins and watches them, as a test bench would. Firmware
symbols are not the default, as production firmware has none.

## Physical quantities

A sensor measures something, such as a temperature. The test gives it as a
`Quantity`: a value from the start of the run, and the values it steps to at
later simulated times. The value is what the sensor measures, its errors
included, so the test decides how far it is from the truth. A part that is
built by its name measures nothing until the test sets it, through the part's
handle. Firmware that reads such a value stops the run.

A part reads the quantity as of when it measures, and keeps to its
datasheet's resolution and conversion time. Where the datasheet leaves open
when a measurement is made, the part reads the quantity over every time it
could have been, and the bits in which the results differ are unknown.

The past is fixed: a test sets a quantity only for times still to come, so a
run stays deterministic.

The temperature of a chip's die, which its own temperature sensor measures, is
set by `Config::temperature`: one value for the whole run, or a `Quantity`. One
`Quantity` can be shared by a chip and the sensors next to it. For a chip on its
own, `Standalone::within` takes the simulation that the `Quantity` is of. A chip
that is built by its name has its temperature set through its handle, like any
part: `part.handle::<Die>()`. Only a chip whose temperature sensor is modelled
has that handle.

## Test programs

Small programs are written in the test itself, in assembly, with macros of
`microsim_asm` such as `avr_asm!` and `thumb_asm!`. The platform's own toolchain
assembles them, and each crate keeps the results in `tests/asm`, so that the
tests build without the toolchain.

Larger test firmware, in C, is checked in as ELF files next to its source and
the `build.sh` that rebuilds it.

[agents]: https://github.com/microsim-project/microsim/blob/main/AGENTS.md
