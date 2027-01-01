# How it compares

There are other good ways to run firmware without a board. They make different
choices, and for some uses they are the better ones. This page says what
Microsim does differently, and when to use something else. What it says about
the other projects is from their documentation as of January 2027, unless it
links to another source.

| | Simulates | Time comes from | Made for |
|---|---|---|---|
| Microsim | a microcontroller and the circuit around it, at the pins | the documented cycles of each instruction and peripheral | tests of firmware and boards, in Rust |
| [mimop][mimop] | a board with a microcontroller, and parts on its pins | one cycle for each instruction on Arm and RISC-V, the datasheet's cycles on AVR | running, debugging and testing firmware, also in the browser |
| [Renode][renode] | whole systems, and networks of them | the number of instructions, at a set speed | developing and testing software for embedded systems |
| [Wokwi][wokwi] | a microcontroller with parts, in the browser | not stated in its documentation | trying things out, teaching, and tests in CI |
| [QEMU][qemu] | whole systems, up to servers | the host's clock, or the number of instructions | running operating systems and software fast |
| [simavr][simavr] | AVR microcontrollers | the cycles of the AVR core | running and debugging AVR firmware |
| [CMEmu][cmemu] | a Cortex-M3 microcontroller, the CC2650 | cycles measured on the chip | measuring how long code takes |
| [RSpice][rspice] | analog and digital circuits, without firmware | the equations of the circuit | designing circuits |

## What Microsim does differently

Others have some of these too, but no other project on this page has them all:

- **It is strict.** Firmware that touches hardware that is not modelled stops
  with a fault. So does firmware that does what works on hardware only by luck,
  with a finding. Many simulators aim to keep the firmware running, which is the
  right choice for developing software, but can hide a bug from a test.
- **It works at the pins.** Parts are on nets, as on a board, and signals have
  levels and timing. A pull-up that is missing, two outputs that drive one net,
  or a clock that is too fast for a memory are errors that a test can catch.
- **It varies the chip.** Where a datasheet gives a range, such as for how long
  an oscillator takes to start, the value follows from the seed. One test can
  run on many chips that all meet the datasheet.
- **It is a library.** A test is a Rust function that builds the board, and runs
  with `cargo test` on your own machine.

This has a price. Microsim puts accuracy before speed, supports fewer systems
than Renode, and has no GDB server yet.

## mimop

mimop is the closest to Microsim. It is written in Rust too, runs unmodified
firmware, gives the same result on every run, and stops when the firmware uses
something that it does not emulate. Its [tests][mimop-testing] can be Rust
functions that wait for output and drive pins, or scenarios in TypeScript. Both
projects support the RP2040, the RP2350, the nRF52840, the ATmega328P, the
STM32G071 and the STM32F411.

mimop is further along as a tool for developers. It has a command line that
connects to GDB and probe-rs, runs in the [browser][mimop-web], and emulates
both cores of the RP2350, of which Microsim has one. It has been tested with
Zephyr, FreeRTOS and Tock, and has chips that Microsim lacks, such as the
STM32H743.

Microsim goes further in detail:

- **Timing.** In mimop, most instructions of Arm and RISC-V cores [take one
  cycle][mimop-timing], and flash wait states and the entry of an exception take
  none. Microsim counts the cycles that the documents of the core and the chip
  give.
- **The circuit.** In mimop, parts such as displays and memories connect to the
  pins of a board. In Microsim, the chip is one part among others on a circuit
  of nets, with supplies, resistors and crystals. It reports what is wrong
  there, such as a floating input or two outputs that drive one net.
- **Real chips.** Microsim varies what a datasheet leaves open with the seed,
  and some of its behaviour is checked on hardware. mimop's documentation says
  that it has not been compared with real chips yet.

Use mimop to develop and debug firmware, to try something in the browser, or to
run an operating system on one of its boards. Use Microsim to test firmware
together with the circuit around it, or where the timing matters.

## Renode

Renode, by Antmicro, runs unmodified firmware on simulated boards, and is made
for automated tests, which are written with [Robot Framework][robot]. It
supports many more architectures, from Cortex-M to Cortex-A, x86, RISC-V, SPARC,
POWER and Xtensa, and can simulate several devices that talk to each other over
wired and wireless networks.

The main difference is the level of detail. In Renode, virtual time follows from
the number of instructions and [a speed in MIPS][renode-time], 100 by default.
That is enough for most software, but not for how many cycles an interrupt or a
bit-banged protocol takes. An access to a peripheral that does not exist is [a
warning in its log][renode-log], and the firmware carries on.

Use Renode for large systems, such as those that run Linux or Zephyr on several
nodes, for the many boards that Microsim does not have, or to debug with GDB.
Use Microsim if the timing, the pins or the circuit matter to your test.

## Wokwi

Wokwi runs in the browser and in Visual Studio Code. You draw a circuit from
parts such as displays and sensors, and see it work. It [supports][wokwi-chips]
many ESP32s, which Microsim does not have yet, and some AVR, STM32 and Raspberry
Pi chips. You can add [chips of your own][wokwi-custom], in C for example.

Its tests are [scenarios in YAML][wokwi-scenarios], which press buttons, set
sensors, and wait for serial output. In CI, they [run on Wokwi's
servers][wokwi-ci], where a plan has a limit on the minutes per month.

Use Wokwi to learn, to prototype, or to show something to others. Use Microsim
for tests that run offline and need to look closer than at the serial output and
the level of a pin.

## QEMU and Unicorn

QEMU is fast and runs whole operating systems. It has few microcontrollers, and
models only a part of each: its [STM32 machines][qemu-stm32] have no GPIO, DMA
or I²C, for example. Time is either that of the host or follows from the number
of instructions. QEMU [does not attempt][qemu-icount] to emulate how long an
instruction takes on hardware.

[Unicorn][unicorn] is the CPU of QEMU as a library, without any peripherals.
Microsim uses it in its own tests, as a witness for what instructions do.

Use QEMU for software that hardly depends on the microcontroller, such as the
unit tests of a library, or for an operating system. Use Unicorn to run a piece
of machine code on its own.

## simavr

simavr runs the firmware of many AVR chips, works with GDB, and writes the
signals of pins to VCD files. It is a C library, so a program can connect parts
of its own to the pins. Microsim's tests compare its AVR cores with simavr.

Use simavr for an AVR that Microsim does not have, to debug with GDB, or from C.
Use Microsim for its findings, and for boards with more than an AVR on them.

## CMEmu

CMEmu is a research project of the University of Warsaw. It models TI's CC2650,
which has a Cortex-M3, and aims to be exact to the cycle. Its authors worked out
the timing from public documents and from measurements by code that runs on the
chip. Their [paper][cmemu-paper] shows how far timing can go, and what that
takes.

Microsim starts from the cycles that the documents give, and corrects them where
a measurement on hardware shows otherwise. Where nobody has measured it, its
timing may be off.

## RSpice and other circuit simulators

RSpice is a SPICE simulator in Rust. It solves the equations of a circuit, and
so gives the voltages and currents of analog parts such as transistors,
amplifiers and filters. It can simulate digital logic in Verilog next to them,
but it does not run firmware on a microcontroller. Its source is available,
under a [licence of its own][rspice-license] that asks for a separate agreement
to build it into another product. [ngspice][ngspice] is a well-known open source
alternative.

Microsim does the opposite. It runs the firmware, and of the analog circuit it
solves only [what digital signals need][analog], such as pull-ups and dividers.
A capacitor on a signal is not modelled yet, and stops the run if a part reads
that signal.

The two answer different questions, and complement each other. Use RSpice or
ngspice to find out whether a converter is stable or a filter has the right
cut-off. Use Microsim to find out whether the firmware does the right thing. The
two cannot be connected to each other yet.

## Real hardware

A test on a real board is the final word, and Microsim does not replace it. But
a board has to be there, is hard to share between developers and CI, and is only
one of the many chips that a datasheet allows. It also does not say why it
failed, or that it worked only by luck.

Run most of your tests in Microsim, and a few on the board.

## Other projects

These have shaped Microsim too, or may be of use to you:

- **[stm32-emulator][stm32-emulator]**: an emulator for the STM32 in Rust, which
  takes the registers from SVD files and models some of the peripherals.
- **[zmu][zmu]**: an emulator for Cortex-M cores in Rust.
- **[stm32-rs][stm32-rs]** and **[stm32-data][stm32-data]**: descriptions of the
  STM32 chips that programs can read.
- **[SystemC][systemc]** and **[cocotb][cocotb]**: models of hardware and tests
  for it, written as processes that wait on events.

[analog]: analog.md
[cmemu-paper]: https://www.mimuw.edu.pl/~mbanaszek/publications/matraszek-mswim2025.pdf
[cmemu]: https://github.com/mimuw-distributed-systems-group/cmemu
[cocotb]: https://www.cocotb.org/
[mimop-testing]: https://github.com/sksat/mimop/blob/main/docs/testing.md
[mimop-timing]: https://github.com/sksat/mimop/blob/main/docs/mcu.md#instruction-timing
[mimop-web]: https://mimop.dev
[mimop]: https://github.com/sksat/mimop
[ngspice]: https://ngspice.sourceforge.io/
[qemu-icount]: https://www.qemu.org/docs/master/devel/tcg-icount.html
[qemu-stm32]: https://www.qemu.org/docs/master/system/arm/stm32.html
[qemu]: https://www.qemu.org/
[renode-log]: https://veecle.ai/blog/what-simulation-cant-catch
[renode-time]: https://renode.readthedocs.io/en/latest/advanced/time_framework.html
[renode]: https://renode.io/
[robot]: https://robotframework.org/
[rspice-license]: https://github.com/JaimeHW/RSpice/blob/main/LICENSE
[rspice]: https://github.com/JaimeHW/RSpice
[simavr]: https://github.com/buserror/simavr
[stm32-data]: https://github.com/embassy-rs/stm32-data
[stm32-emulator]: https://github.com/nviennot/stm32-emulator
[stm32-rs]: https://github.com/stm32-rs/stm32-rs
[systemc]: https://systemc.org/
[unicorn]: https://www.unicorn-engine.org/
[wokwi-chips]: https://docs.wokwi.com/getting-started/supported-hardware
[wokwi-ci]: https://docs.wokwi.com/wokwi-ci/getting-started
[wokwi-custom]: https://docs.wokwi.com/chips-api/getting-started
[wokwi-scenarios]: https://docs.wokwi.com/wokwi-ci/automation-scenarios
[wokwi]: https://wokwi.com/
[zmu]: https://github.com/jjkt/zmu
