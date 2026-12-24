# Changelog

What changes for users of `microsim-board`.

## 0.2.0 (unreleased)

- Breaking: uses `microsim-core` 0.2.0.
- Breaking: `Error` is `#[non_exhaustive]`, so a `match` on it needs an arm for
  the rest.
- Reads board files, TOML files that describe a board, with `file::File`.
- Builds boards from board files, TOML files that describe a board by its
  components and what connects them, with `load`. `FORMAT.md` defines them.
- Has the board files of the Arduino Uno R3 without its USB bridge and of the
  Raspberry Pi Pico, in `boards`.
- Breaking: `Error::Parameter` has the `SetupError` of `microsim-core` in
  `error`, in place of the text `why`.
- `Error` gives the error that it wraps as its `source`.
- `Builder::volts` takes a `Voltage` as well as an `f64`.
- Breaking: `Part::new` and `Part::with_parameters` take how many pins the part
  has, in place of a `Package`, and `Part::pins` replaces its `package`. Only a
  part with a `Description` has its supply pins checked against the supply nets,
  and then every one of them, not only two of each supply.
- Breaking: `Error::Supply` has its `pin` as text, as `Error::NoSuchPin` has.

## 0.1.0

The first release, which builds boards from their netlists.
