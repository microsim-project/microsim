# Contributing

Microsim is open for contributions. It only becomes more useful when people use
it, find bugs, and figure out how it best fits into their workflows.

There are several ways to contribute, and most of them do not need you to write
any code. For all of them, the place to start is an [issue][issues].

## Report bugs

Microsim should behave as the real hardware does. Where it does not, that is a
bug:

- Firmware works in Microsim, but fails on the real chip.
- Firmware works on the real chip, but fails in Microsim.
- Firmware works in both, but Microsim is inaccurate, for example in its timing
  or in the value of a register.

Two cases look like bugs, but may not be:

- **Faults.** Not every peripheral is modelled, and firmware that touches one
  that is not stops with a fault that names it. This is intended, but do open an
  issue if you need the peripheral. It helps to decide what to model next.
- **Findings.** Microsim stops at behaviour that works on hardware only by luck,
  such as reading a floating input. If you think that a finding is wrong, report
  it. [Faults and findings](docs/guide/findings.md) explains both.

A good report has:

- the version or commit of Microsim, and the exact part number of the chip,
- what you expected, and what happened instead,
- how you know what is right: a measurement on hardware, or the section of the
  datasheet,
- the smallest firmware and test that show it, if you can share them. Runs are
  deterministic, so these are usually enough to reproduce it.

## Verify against real hardware

Datasheets can be wrong or leave things open, so we try to verify Microsim
against real hardware. This is limited by the chips we have, which are far from
all those that Microsim [supports](docs/hardware.md).

If you have one of them and would like to run some tests on it, open an issue
that says which chip and board you have, and what you can measure with, such as
a debug probe or a logic analyser. We can then figure out together what is worth
testing. A board and a way to flash it are enough for many tests.

## Use it in development

Try Microsim on a real project and tell us how it went. What worked well? What
was painful, confusing or missing? What kept you from using it? Suggestions for
improvements are welcome, and so are reports that it just worked.

[Getting started](docs/guide/getting-started.md) has a first test.

## Improve the documentation

If something in the documentation is wrong, unclear or missing, open an issue or
a pull request. The source of the [book][book] is in [docs](docs/README.md), and
`just book` builds it. The Rust examples in the guide are run as tests.

## Add support for a chip

Open an issue before you start, so that we can agree on the scope and nobody
does the same work twice. It does not have to be a whole chip: a single
peripheral is useful too.

A chip that is related to a supported one may need little more than a
description. A new family needs models of its peripherals, and maybe of its
core. These pages explain how it works:

- [Chips](docs/chips.md): how a chip is built from its description.
- [Chip descriptions](docs/chipdesc.md): how to draft, check and test one.
- [Peripherals](docs/peripherals.md): how to write a model.
- [Testing](docs/testing.md): how models are tested.

Models follow the vendor's documents. Every behaviour that a datasheet describes
has a unit test, with a comment that cites the document and the section.

## Changing the code

`nix develop` opens a shell with everything for working on Microsim: the Rust
toolchain of `rust-toolchain.toml`, the compilers for the test firmware, the
tools that `scripts/check.sh` needs, and the reference simulators that the
differential tests compare against.

[AGENTS.md](AGENTS.md) has the conventions for code, tests, changelogs and
commit messages, for people as well as for agents. Before you open a pull
request, run the checks, and the tests of the crates that you touched:

```sh
scripts/check.sh
just test-crate microsim-stm32
```

Some tests need the `resources` submodule, which
`git submodule update --init resources` fetches. In the shell of `nix develop`,
this runs the differential tests too:

```sh
cargo test --workspace --no-fail-fast -- --include-ignored
```

Some of these need files that we cannot distribute, such as boot ROMs, and fail
without them. AGENTS.md lists which, and how to provide them.

Contributions are dual licensed under MIT and Apache 2.0, as the
[README](README.md#license) describes.

[book]: https://microsim-project.github.io/microsim/
[issues]: https://github.com/microsim-project/microsim/issues
