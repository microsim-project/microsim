# Microsim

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

## Contents

[How it compares](comparison.md) has the differences to other simulators, and when
to use which.

How to use it:

- [Getting started](guide/getting-started.md): a first test.
- [Writing a test](guide/tests.md): running, reading and driving pins, scripts,
  and seeds.
- [Wiring parts](guide/parts.md): chips, crystals, supplies and other parts.
- [Boards from files](guide/boards.md): boards that come with Microsim, board
  files, and KiCad netlists.
- [Faults and findings](guide/findings.md): why a run stops, and how to let a
  finding pass.
- [Command line](guide/cli.md): firmware on a part, without writing code.

The design:

- [Architecture](architecture.md): the crates, what each has, and which depends
  on which.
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

To look things up:

- [Supported hardware](hardware.md): the chips, cores and boards, and what they
  lack.
- [Chip description format](chip-format.md): every key of the files that
  describe a chip.
- [Board file format](board-format.md): every key of the files that describe a
  board.

[rust]: https://www.rust-lang.org/
