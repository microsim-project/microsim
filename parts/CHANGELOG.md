# Changelog

What changes for users of `microsim-parts`.

## 0.2.0 (unreleased)

- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Parts no longer report a clock at exactly their maximum frequency, such as
  30 MHz, whose period is no whole number of picoseconds.
- Breaking: `Contents::check` fails with `microsim_core::part::SetupError`,
  which was a `String`.

## 0.1.0

The first release, with 74-series and 4000-series logic, memories, I/O
expanders, a PWM controller, a USB FIFO, a real-time clock, a thermometer, an
oscillator and passive parts.
