# Changelog

What changes for users of `microsim-parts`.

## 0.2.0 (unreleased)

- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Parts no longer report a clock at exactly their maximum frequency, such as
  30 MHz, whose period is no whole number of picoseconds.
- Breaking: `Contents::check` fails with `microsim_core::part::SetupError`,
  which was a `String`.
- Breaking: `Description::package` and the `PACKAGE` of the resistor, the
  capacitor and the crystal are gone. `Description::pins` has the pins, and the
  new `Description::numbers` gives the numbers of those with a name, such as
  the supply pins.
- Breaking: `testing::package_nets` and `testing::check_pinout` take the
  part's `Description`.

## 0.1.0

The first release, with 74-series and 4000-series logic, memories, I/O
expanders, a PWM controller, a USB FIFO, a real-time clock, a thermometer, an
oscillator and passive parts.
