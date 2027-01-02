# Chip descriptions

Every chip in Microsim is built from a description. These are TOML files in our
own format, which are read by the `microsim-desc` crate. This page says
where the descriptions are, how one is written and checked, and how it becomes
a chip. [Chip description format](chip-format.md) defines every key.

## The files

A description is three kinds of file. A **family file**, `family.toml`, has
the rules every chip of a family follows, such as the default register size
and the access widths, and says what the symbols of the parameters stand for and
which documents there are. A **kind file** describes one kind of peripheral, such
as the STM32C0's USART, with its registers, interrupts and signals. A **chip
file** says which peripheral of which kind sits where, and has the chip's
documents, core, memories, parts, pads, packages, fuses and parameters.

The files are with the crates that model each family:

| Directory              | Chips                             |
| ---------------------- | --------------------------------- |
| `stm32/chips/c0`       | STM32C031                         |
| `stm32/chips/g0`       | STM32G071                         |
| `stm32/chips/f3`       | STM32F303xE                       |
| `stm32/chips/f4`       | STM32F411xE                       |
| `stm32/chips/u5`       | STM32U535, STM32U545, STM32U575, STM32U585, STM32U595, STM32U599, STM32U5A5, STM32U5A9 |
| `py32/chips/f0`        | PY32F030, PY32F003, PY32F002A, PY32F002B, PY32F002B-C, PY32F021, PY32F031, PY32F032, PY32F040, PY32F040-E, PY32F071, PY32F071-E, PY32F072, PY32F072-E, PY32L020, PY32L090 |
| `stm8/chips/stm8s`     | STM8S003, STM8S103, STM8S105, STM8S207 |
| `avr/chips/atmega48`   | ATmega328P, ATmega168P            |
| `avr/chips/atmega16u4` | ATmega32U4                        |
| `avr/chips/atmega640`  | ATmega2560                        |
| `avr/chips/atmega8u2`  | ATmega16U2                        |
| `avr/chips/attiny4`    | ATtiny4, ATtiny5, ATtiny9, ATtiny10 |
| `avr/chips/attiny20`   | ATtiny20                          |
| `avr/chips/attiny40`   | ATtiny40                          |
| `avr/chips/attiny102`  | ATtiny102, ATtiny104              |
| `avr/chips/attiny13a`  | ATtiny13A                         |
| `avr/chips/attiny2313a` | ATtiny2313A, ATtiny4313          |
| `avr/chips/attiny24a`  | ATtiny24A, ATtiny44A, ATtiny84A   |
| `avr/chips/attiny25`   | ATtiny25, ATtiny45, ATtiny85      |
| `avr/chips/attiny48`   | ATtiny48, ATtiny88                |
| `avr/chips/attiny261a` | ATtiny261A, ATtiny461A, ATtiny861A |
| `avr/chips/attiny441`  | ATtiny441, ATtiny841              |
| `avr/chips/attiny828`  | ATtiny828                         |
| `avr/chips/attiny1634` | ATtiny1634                        |
| `avr/chips/attiny87`   | ATtiny87, ATtiny167               |
| `avr/chips/attiny43u`  | ATtiny43U                         |
| `avr/chips/attiny1614` | ATtiny202, ATtiny204, ATtiny402, ATtiny404, ATtiny406, ATtiny804, ATtiny806, ATtiny807, ATtiny1604, ATtiny1606, ATtiny1607, ATtiny212, ATtiny214, ATtiny412, ATtiny414, ATtiny416, ATtiny417, ATtiny814, ATtiny816, ATtiny817, ATtiny1614, ATtiny1616, ATtiny1617, ATtiny3216, ATtiny3217 |
| `avr/chips/attiny1624` | ATtiny424, ATtiny426, ATtiny427, ATtiny824, ATtiny826, ATtiny827, ATtiny1624, ATtiny1626, ATtiny1627, ATtiny3224, ATtiny3226, ATtiny3227 |
| `rp/chips/rp2040`      | RP2040                            |
| `rp/chips/rp2350`      | RP2350                            |
| `lpc/chips/lpc55`      | LPC55S69                          |
| `ch32/chips/v003`      | CH32V003                          |
| `esp/chips/esp32c3`    | ESP32-C3                          |
| `nrf/chips/nrf52`      | nRF52840                          |
| `msp430/chips/x2xx`    | MSP430G2553                       |
| `msp430/chips/fr2xx`   | MSP430FR2433                      |
| `wdc/boards/sbc`       | the W65C02S single-board computer |

A board is described the same way as a chip: the W65C02S board's file is its
schematic, with each chip where the board decodes it.

## From files to a chip

A crate compiles its files in with `include_str!` and passes them to
`microsim_desc::load`. That resolves them into a `Chip`, plain data with
nothing of a simulation in it. `load` refuses a key it does not know, and
checks that the files fit together, so nothing in a file is silently ignored.

The family's crate then builds its own description from the `Chip`. For the
STM32, `Description::new` picks a part, and for each peripheral asks
`stm32::model` for the model of its kind. A model lists the registers it
implements, with their offsets and reset values. If the description disagrees
with any of them, building fails, so a chip that is built runs as described.
The same step works out the clock gates, the pins of the part's package and
the routes from pads to the signals that the models use. What differs from
one chip to the next within the datasheet's limits, such as the reset
temporization tRSTTEMPO, is a parameter of the description: a time, a
frequency, a voltage, a resistance or a ratio, such as a duty cycle, with the
datasheet's minimum, typical and maximum.

A simulated chip takes one value of each parameter. Unless told otherwise,
it is anywhere between the minimum and the maximum, chosen by the
simulation's seed, the chip's reference designator and the parameter's
symbol, so that a run can be repeated and a test can run over many seeds. A
part can instead take the datasheet's minimum, typical value or maximum, for
one parameter or for all, or a value of its own, such as one measured on
hardware. `Param::Corner` has the seed choose between the minimum and the
maximum alone, as what fails usually fails at the limits.
`microsim_core::param` has the rules.

A register that the description has and no model implements is still there.
Touching it faults, naming the peripheral and the register.

### What differs between packages and parts

A part differs from the chip's other parts only in its package, the sizes of
its memories, the values its fuses are shipped with and its limits. The limits
are the range and the speed grade of its supplies, its parameters and the
outputs of its pads, such as those of a part for up to 125 °C. What else a
datasheet gives by package or part is written in those terms:

- **A function only some packages have** is that of a second pad, bonded to
  the same pin. On the STM32G071's packages of 25 to 32 pins, PC14's pin
  carries OSC_IN too, as PF0 shares it (DS12232 rev 5 table 12). Where the
  datasheet does not say whether the die has two pads or switches one, a
  comment says so, and a test on hardware settles it.
- **A peripheral only some parts have** is described for every part, when
  the parts share the die. Its model refuses what needs a pin the part's
  package lacks, such as a voltage reference without its VREF+ pin.
- **A memory whose size an option sets** has the size of the options as
  shipped. The family's crate refuses other values of that option until it
  models them, as the STM32 crate does for RAM_PARITY_CHECK.

## Writing a description

### Draft from the vendor's file

`tools/svd2chipdesc` drafts the family, kind and chip files from an SVD, and
`tools/atdf2chipdesc` from an ATDF:

```sh
cargo run -p svd2chipdesc -- \
    STM32C031.svd "ST's STM32C031.svd, pack 1.2.0" out
cargo run -p atdf2chipdesc -- \
    ATmega328P.atdf "Microchip's ATmega328P.atdf, pack 3.2.0" out
```

`tools/msp430gcc2chipdesc` drafts an MSP430's chip file from TI's msp430-gcc
support files, with a described chip of its family as the template. It uses the
family's kind files where TI's registers match them, and drafts a kind file for
the registers that match none:

```sh
cargo run -p msp430gcc2chipdesc -- msp430/chips/x2xx "$MSP430_SUPPORT_FILES" \
    msp430g2453 "TI's msp430-gcc-support-files 1.207" out
```

The source argument names the source in the files' comments. A tool never
overwrites a file, so a draft cannot replace checked work. What the draft
leaves for the reader goes to standard error. Every entry of a draft is
unchecked, and its header says so.

### Check it against the manual

A vendor's file is not the datasheet. It has mistakes, and it leaves out what a
simulation needs, such as clock gates, pads and packages. So each entry is
compared with the reference manual or datasheet, read from its text extract in
`../datasheets`. The file then cites the document, its revision and the
section, as in `# RM0490 rev 6 section 27.9.1`, and the entry says
`checked = true`. A register is checked only if both its entry in the kind
file and its peripheral's entry in the chip file are.

Where the vendor's file disagrees with the manual, the entry follows the
manual. A test on hardware overrules both. Where the documents leave a value
open and no hardware test settles it, the entry stays unchecked, and a
comment says why.

### Tests

Tests hold a description to its sources:

- **The vendor's file is a witness.** A test compares the description with the
  SVD or ATDF, and lists every difference with the section of the manual that
  decides it. `stm32/tests/c031_description.rs` does this for the
  STM32C031, and `avr/tests/atmega48_description.rs` for the ATmega328P and
  168P.
- **What is unchecked is known.** A test pins the list that `Chip::unchecked`
  gives, with the reason for each entry. The STM32's lists the registers of
  peripherals that have a model, so a model that uses an unchecked register
  fails it. The STM8, AVR and W65C02S crates go further, and refuse to build
  a chip whose models would use an unchecked entry.
- **The datasheet's tables.** Tests check what the models rely on against the
  datasheet's tables, such as the STM32C031's routes from pads to signals and
  the STM8S's clock gates and interrupt numbers.

## Adding a model for a kind

A model serves every chip whose description has its kind. For the STM32,
`stm32::model` maps a family and a kind to three things: the function that
adds the peripheral, the registers it implements, and the signals it uses with
their direction. Adding one is:

1. Write the model, with its registers and their reset values from the manual.
2. Register it with its family, in `model` of `stm32/src/c0.rs`, `g0.rs`,
   `f3.rs`, `f4.rs` or `u5.rs`, or in `common_model` if the C0 and the G0 share it.
3. Check the kind file's registers against the manual, and mark them checked.
4. Add the signals' routes to the routes test, checked against the
   datasheet's tables.

The STM8 crate does the same in `stm8/src/description.rs`. The AVR
crate's models claim registers by their names in the description, in
`avr/src/device.rs`.
