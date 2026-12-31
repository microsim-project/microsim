# Changelog

What changes for users of `microsim-board`.

## 0.3.0 (unreleased)

- Breaking: the keys of board files are singular: `pin`, `param` and
  `fuse`, which were `pins`, `params` and `fuses`. The fields of the types in
  `file` keep their names.
- Breaking: the noun comes first in the names of functions.
- Breaking: uses `microsim-core` 0.3.0, `microsim-loader` 0.3.0,
  `microsim-netlist` 0.2.0, `microsim-parts` 0.3.0 and `microsim-registry`
  0.2.0.
- Needs Rust 1.95 or later. It was 1.91.
- Has the board files of the NUCLEO-G071RB without its ST-LINK, of the Seeed
  Studio XIAO nRF52840, of the Raspberry Pi Pico W without its wireless chip and
  of Pimoroni's Galactic Unicorn without its LEDs, in `boards`.
- `catalogue::standard` has the 74HCS138, and `catalogue::ssm3j372r` makes the
  P-channel MOSFET SSM3J372R.
- A component of a board file can be a `transistor`, which is an SSM3J372R.
- `fuse` in a board file also takes a whole fuse byte of an AVR, by the names
  `LOW`, `HIGH` and `EXTENDED`.

## 0.2.0

Builds boards from board files, with `load`, and has those of the Arduino Uno R3
without its USB bridge and of the Raspberry Pi Pico.

- Breaking: `Part::new` and `Part::with_parameters` take how many pins the part
  has, in place of a `Package`, and `Part::pins` replaces its `package`. Only a
  part with a `Description` has its supply pins checked against the supply nets,
  and then every one of them, not only two of each supply.
- Breaking: `Error` is `#[non_exhaustive]`, so a `match` on it needs an arm for
  the rest.
- Breaking: `Error::Parameter` has the `SetupError` of `microsim-core` in
  `error`, in place of the text `why`.
- Breaking: `Error::Supply` has its `pin` as text, as `Error::NoSuchPin` has.
- Breaking: uses `microsim-core` 0.2.0.
- Builds boards from board files, TOML files that describe a board by its
  components and what connects them, with `load`. `file::File` reads one without
  building it, and `FORMAT.md` defines them.
- Has the board files of the Arduino Uno R3 without its USB bridge and of the
  Raspberry Pi Pico, in `boards`.
- `Error` gives the error that it wraps as its `source`.
- `Builder::volts` takes a `Voltage` as well as an `f64`.

## 0.1.0

The first release, which builds boards from their netlists.
