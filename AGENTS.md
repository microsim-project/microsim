# Agents

Microsim runs unmodified firmware on simulated microcontrollers, with the
hardware around them simulated too, so that embedded systems can be tested like
ordinary software. [README.md](README.md) has the goals and
[docs](docs/README.md) the design.

## Principles

- **Never silently wrong.** Hardware that is not modelled faults when the
  firmware touches it, naming the peripheral and register. It never acts as a
  plain register file. Behaviour that works by luck on hardware, such as
  reading a floating input, is a finding.
- **Hardware decides.** Models follow the vendor's documents, but documents
  can be wrong: where a test on hardware shows otherwise, the hardware wins.
  Reference simulators (simavr, Unicorn, Microchip's simulator) are
  witnesses, not judges. Where sources disagree and no hardware test settles
  it, a comment above the test names both.
- **Deterministic.** The same firmware and inputs give the same run. The
  libraries do no I/O and never read the wall clock. Frontends such as the CLI
  do that.
- **Library first.** The crates are the product. The CLI and any other
  frontend sit on top and add no simulation logic of their own.
- **Async first.** Peripherals and devices are written as `async` tasks that
  wait on registers, pins and clocks. A state machine is the exception, for
  where it is clearly simpler.
- **Tests work at the pins,** as a test bench would. Firmware symbols are not
  the default, as production firmware has none.
- **Chips come from descriptions.** A chip is built from its description in
  our own format (`desc`), with a model registered per kind of
  peripheral. Vendor files, ATDF and SVD, are witnesses that tests check the
  descriptions against. Do not hard-wire one variant's layout.
- Devices are `Send`. Do not work around that with `unsafe impl Send`.

## Layout

Only what the names do not say:

- `microsim` is the façade crate that users depend on. It re-exports the others
  behind features.
- Each chip family has a crate, such as `stm32` or `avr`. A CPU core that more
  than one family uses has a crate of its own, such as `arm`. Other cores are
  in the crate of their family.
- Each STM32 series has a feature in `stm32`, which `full` turns on too. A new
  series gets one, and a line in the README. `registry` and
  `microsim` have a feature of the same name, which their `stm32` turns on.
- Each ARM architecture has a feature in `arm`, which the crates of the chips turn
  on for their cores. Each RISC-V core has one in `riscv`. `microsim` has them
  too.
- The three AVR cores have a feature each, with their chips: `classic`, `rc` and
  `xt` in `avr`, and `avr-classic`, `avr-rc` and `avr-xt` in `registry` and
  `microsim`. `rc` turns on `classic`, whose peripherals its chips have.
- The RP2040 and the RP2350 have a feature each in `rp`, `registry` and
  `microsim`.
- The ESP32-C3 has a feature in `esp`, `registry` and `microsim`, where `esp` turns
  it on. Another chip of Espressif gets one too.
- Crates that are not part of the product, such as those in `tools`, have
  `publish = false` in their `Cargo.toml`. Every other crate is published.
- `bench` has the benchmarks of the cores, chips and peripherals, in one table
  that `just bench` prints. The one of the Game of Life is with its example.
- `docs` is also a book, which `just book` builds with mdBook from `book.toml`.
  A new page needs a line in `docs/SUMMARY.md`. The examples in `docs/guide` are
  doctests of `microsim`, which names each page in its `lib.rs`. `docs/theme`
  has the book's colours, the script that draws its Mermaid diagrams and the one
  with the list of versions. A push to `main` publishes it at
  <https://microsim-project.github.io/microsim/>, in the folder `main` of the
  site that `scripts/site.sh` builds, with the API documentation next to it. The
  other folders are the documentation of the releases.
- Each chip and part has a page in the book, under "Supported hardware". Its
  hand-written half is in the `docs` folder of its crate, such as
  `avr/docs/atmega328p.md`: what the part is, what is not modelled and what a user
  has to know. A line `<!-- hardware: ATmega328P -->` stands for the other half,
  which `tools/mdbook-hardware` makes from the description as mdBook runs it: the
  ordering codes, pins, parameters and documents. A new chip or part needs a page.
  Take the gaps from the code, not from `docs/hardware.md`. Those that have no page
  yet are in `tools/mdbook-hardware/missing.txt`. A crate's first page needs the
  folder in `extra-watch-dirs` of `book.toml`.
- `resources` is a git submodule with the Microchip device packs and SVDs of
  other vendors. Some tests need it:

  ```sh
  git submodule update --init resources
  ```

- `vendor` has test suites by others as git submodules: those for the W65C02S
  core's ignored tests, and riscv-arch-test, from which
  `riscv/tests/arch/build.sh` builds the checked-in programs of the RISC-V
  cores' tests, in `nix develop .#riscv-arch-test`. It also has Arduino's core
  for AVR and two versions of LUFA, from which `avr/tests/firmware/build.sh`
  builds a sketch, the Leonardo's boot
  loader, the Uno's USB to serial firmware and two of LUFA's demos, and the
  Pico SDK, with which `rp/tests/firmware/build.sh` builds nineteen programs,
  four of them with TinyUSB, a submodule of the SDK, and PicoRVD, a debugger for
  the CH32V003, whose sources it downloads. With TinyUSB
  `stm32/tests/firmware/u545/build.sh` builds a serial port over USB and the host
  of a keyboard. From
  Nordic's nrfx, `nrf/tests/firmware/build.sh` builds the nRF52840's programs,
  one of them with TinyUSB, and from the two parts of NXP's MCUXpresso SDK,
  `lpc/tests/firmware/build.sh` builds the LPC55S69's, two of them with TinyUSB
  too. `lpc/tests/solo2/build.sh` builds the firmware of Solo 2, a security key,
  with rustup and flip-link:

  ```sh
  git submodule update --init vendor
  git -C vendor/pico-sdk submodule update --init lib/tinyusb
  ```

- Test firmware is checked in as ELF files, next to its source and a `build.sh`
  that rebuilds it. Change the source, rerun `build.sh` and commit both. The one
  in `rp` needs Raspberry Pi's RISC-V toolchain, which `nix develop
  .#rpi-firmware` has. The stand-in for the LPC55S69's boot ROM, in `lpc/rom`, is
  done the same way.
- Small test programs are written inline with `microsim_asm::avr_asm!` or
  `thumb_asm!`, which assemble them with the platform's toolchain. Each crate
  keeps the results in `tests/asm`, so that the tests build without it. After
  changing one, run `scripts/asm-cache.sh` and commit the cache.
- `tools` has what the tests and descriptions are made with, which the product
  does not depend on: `asm`, the readers `svd`, `atdf` and `msp430-gcc`, which
  reads TI's msp430-gcc support files, the reference tracers for the
  differential tests, `mchp`, which loads Microchip's simulator from the
  `resources` submodule, and the tools that draft chip descriptions from SVD,
  ATDF and TI's support files.

## Datasheets

Every modelled component, on the chip or off it, has its datasheet or manual in
the private `../datasheets` repository: the PDF, a `pdftotext -layout` extract
and an entry in `index.toml`. Add the document before or together with the
model. Read what it says from the extract, never from memory.

The family file of a chip has the same id, revision and URL in `[document]`, and
the chip file names it. A parameter's symbol needs a description in the family
file's `[symbols]`. Chips that lack either do not load. Parts off the chip have
both in their `Description`, as `documents` and `symbols`.

## Code

- Prefer simple, clear code over clever code. Cleverness has to earn its place:
  keep it only where a measurement shows it pays off in performance, and say so
  in a comment.
- Function names put the noun first: `net_add`, not `add_net`. The docs then list
  related functions together. Predicates (`is_`, `has_`), conversions and
  builders (`from_`, `as_`, `with_`) and names without a noun (`run_until`) keep
  their form.

## Tests

- Every behaviour has a unit test.
- Every behaviour a datasheet describes, such as a cycle count, a register's
  bits or a timing limit, has a unit test of its own. A comment cites the
  document's number and revision and the section or page, such as `DS40002061B
  section 8.4`.
- Test against what the datasheet says, not against what the code does.
- Name tests as sentences that state the behaviour:
  `erased_eeprom_reads_as_all_ones`.
- The integration tests of a crate are one binary, `tests/tests.rs`, so that
  they run in parallel. Add a `mod` line there for each new file in `tests`, or
  it does not run. To run one file, name its module:

  ```sh
  cargo test -p microsim-stm32 --all-features --test tests blink::
  ```
- The differential tests against simavr, Unicorn, Hazard3's RTL, ucsim_stm8,
  GDB's MSP430 simulator and Microchip's simulator are `#[ignore]`d. `nix
  develop` sets `SIMAVR_TRACE`, `UNICORN_TRACE`, `HAZARD3_TRACE`, `UCSIM_TRACE`
  and `MSP430_TRACE` to tracers it builds, and then they run with:

  ```sh
  cargo test --workspace --no-fail-fast -- --include-ignored
  ```
- The tests that run the RP2040's boot ROM are `#[ignore]`d too. The ROM's
  image is not in the repository, as parts of it may only be used on an RP2040.
  They need `RP2040_BOOTROM` to name the 16 kB image of a B2 chip.
- Those of the RP2350's boot ROM run by default. Its images are in
  `rp/tests/bootrom`, for the tests alone: no crate has them in it.
- So do those of the ESP32-C3's, whose image is in `esp/tests/bootrom`, with
  ESP-IDF's second stage boot loader in `esp/tests/firmware/bootloader`. Both are
  Espressif's, and for the tests alone too.
  `esp/tests/firmware/build.sh` builds the programs behind it, which needs the
  shell of ESP-IDF v5.5.2 and Rust for `riscv32imc-unknown-none-elf`. `nix develop`
  has neither.
- So is the test that runs the boot loader of the XIAO nRF52840, whose image has
  Nordic's SoftDevice in it. It needs `XIAO_NRF52840_BOOTLOADER` to name
  `xiao_nrf52840_ble_bootloader-0.11.0_s140_7.3.0.hex` of the release 0.11.0 of
  Adafruit's nRF52 boot loader.
- So are the tests of the MSP430 descriptions against TI's msp430-gcc support
  files, and of the drafts made from them, which are not in the repository
  either. They need `MSP430_SUPPORT_FILES` to name the `include` directory of
  TI's `msp430-gcc-support-files-1.207.zip`. `nix develop` sets it, and CI
  downloads the archive.
- So are the tests of the PY32's descriptions against Puya's SVDs, which come
  without a licence. They need `PY32F030_SVD`, `PY32F003_SVD`, `PY32F002A_SVD`,
  `PY32F002B_SVD`, `PY32F021_SVD`, `PY32F031_SVD`, `PY32F032_SVD`,
  `PY32F040_SVD`, `PY32F040E_SVD`, `PY32F071_SVD`, `PY32F071E_SVD`,
  `PY32F072_SVD` and `PY32F072E_SVD` to name `PY32F030xx.svd`, `PY32F003xx.svd`,
  `PY32F002Axx.svd`, `PY32F002Bxx.svd`, `PY32F021xx.svd`, `PY32F031xx.svd`,
  `PY32F032xx.svd`, `PY32F040xx.svd`, `PY32F040Exx.svd`, `PY32F071xx.svd`,
  `PY32F071Exx.svd`, `PY32F072xx.svd` and `PY32F072Exx.svd` in `CMSIS/SVD` of
  Puya's pack `Puya.PY32F0xx_DFP.1.2.8.pack`, and `PY32L020_SVD` and
  `PY32L090_SVD` to name `PY32L020xx.svd` and `PY32L090xx.svd` in that of
  `Puya.PY32L0xx_DFP.1.0.3.pack`.
- So is the test of the parts' documents against the `datasheets` repository. It
  needs `DATASHEETS_INDEX` to name its `index.toml`.
- So is the test of the CH32V003's description against WCH's SVD, which comes
  without a licence too. It needs `CH32V003_SVD` to name `CH32V003xx.svd`, which
  comes with WCH's SDK.
- So is the test of the ESP32-C3's description against Espressif's SVD, until the
  `resources` submodule has it. It needs `ESP32C3_SVD` to name `esp32c3.svd` of
  Espressif's repository `svd`.
- So is the test that runs the firmware of Solo 2 on an LPC55S69, `solo2::` of
  `microsim-lpc`, which takes two minutes. CI runs it.

## Checks

`nix develop` has everything the checks need. Before handing over a change,
run:

```sh
scripts/check.sh
```

It checks TOML and Rust formatting, clippy with warnings denied, the docs, the
book, each feature alone and the dependencies with cargo-deny. It runs no tests.
Run those of the modules that you touched yourself:

```sh
just test-crate microsim-stm32 spi::
```

CI runs the same checks and all the tests, and builds with the oldest supported
Rust, which is `rust-version` in `Cargo.toml`. It also builds the Nix package,
and runs the tests in the shell of `nix develop`, with the differential tests.

## Benchmarks

`just bench` measures how fast the simulator runs, in wall time and in host
instructions, which valgrind counts. For a change that may cost speed, keep the
results of the commit before it and compare:

```sh
just bench --save             # before, with nothing uncommitted
just bench --against HEAD     # after
```

Go by the instructions, as wall time varies by a few percent. The results are in
`bench/results`, which git ignores.

## Writing

This covers documentation, comments, commit messages and issues.

- British spelling: behaviour, modelled, initialise. Quotes from documents keep
  their own spelling.
- Few semicolons. A full stop usually does it.
- Terse and precise. Say what exists, not its history or plans.
- Doc comments start with a one-sentence summary of what the item is or does.
  Detail follows after a blank line.
- Wrap Rust at 100 columns and Markdown at 80.

## Versions and changelogs

Every published crate has a `CHANGELOG.md`.

- A change that users of a crate notice gets an entry in the crate's changelog,
  in the same change. That includes a simulation that gives another result with
  the same API, as it can make a user's test fail.
- Refactoring, tests and documentation get none.
- Entries go under the next version, at the top, marked "(unreleased)".
- `microsim/CHANGELOG.md` gets a simple entry in she shape of "core: Bump to
  0.2", which at the time of release is expanded to a high summary entry of the
  changes in the crate.

Each published crate has a version of its own, apart from `microsim` and
`microsim-cli`, which share the one in the root `Cargo.toml`.

- If the changelog's top version is released, the first entry after it starts
  the next version: a patch, such as 0.1.1, or a minor version, such as 0.2.0,
  if the change is breaking. A breaking change turns an unreleased patch into a
  minor version.
- Set the version in the crate's `Cargo.toml`, and the same version for it in
  the root `Cargo.toml`, in the same change.
- After a patch, the crates that depend on it keep their versions, as their
  published releases accept it. The exceptions are `microsim-py32` and
  `microsim-ch32`, which use parts of `microsim-stm32` that are not its API and
  so require its exact version: a patch of `microsim-stm32` gives them one too.
- After a breaking change, the crates that depend on it, directly or not, get a
  new minor version too, with an entry that names the new version of the
  dependency. Otherwise they do not work together with crates that use it. For
  `microsim-core`, that is every crate but `microsim-loader` and
  `microsim-netlist`.
- `just semver` compares the APIs with the published crates and fails if a
  version is too low for its changes. It does not see changes in behaviour, or
  those that a crate only re-exports, and skips crates that are not on crates.io.

To release:

1. Clean up the unreleased section of each crate's changelog. Compare it with
   the commits since the last release, add what is missing, and merge entries
   about the same thing. Put breaking changes first, and group a long section
   under headings, such as one for each chip.
2. Start the section with a summary of a sentence or a short paragraph. A
   section with a single entry needs none.
3. Write the entries of `microsim/CHANGELOG.md` from the summaries, one for each
   re-exported crate that has a new version, such as "stm32: Bumps to 0.2, which
   adds the STM32F411". The detail is only in the crate's changelog.
4. Give `microsim` and `microsim-cli` a new version if they do not have one yet.
5. Take the "(unreleased)" off, and update the version in the examples of the
   READMEs and of `docs/guide/getting-started.md`.
6. Publish the crates whose versions are new, and tag each as
   `microsim-core-v0.1.1`. `microsim` and `microsim-cli` share a tag, `v0.2.0`.
7. Pushing that shared tag has `release.yml` create its release on GitHub, with
   the book and the API documentation attached, and publish them on the site. If
   it fails, run it again with `gh workflow run release.yml -f tag=v0.3.0`. To
   take a version off the site, delete the archive from its release and run
   `pages.yml`.

## Commits

- Agents do not commit, stage or rebase. Commits are signed with a key only the
  maintainer holds. End a change with a suggested commit message.
- Each change is one step that passes the checks on its own.
- A commit message is a one-line summary in the imperative, after the short
  name of the component it changes: "parts: Model the 74HC595". The short name
  is the crate's without `microsim-`, such as `stm32` or `cli`, or `docs` for
  the documentation. A body, if needed, is plain prose that says what changed
  and why, without Markdown.

## Issues

Work is tracked in Linear, in the project "microsim". Move an issue to In
Progress when starting it, move it to "In Review" when commits exist and move
them to "Done" when it is merged. Don't reference tickets in commit messages.

