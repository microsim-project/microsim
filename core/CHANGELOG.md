# Changelog

What changes for users of `microsim-core`.

## 0.1.1 (unreleased)

- A peripheral's wait for its clock to change, `Cx::clock_changed`, is no longer
  lost when the clock of another domain changes first.

## 0.1.0

The first release, with simulation time, nets and pins, tasks and devices, the
framework for peripherals, faults and findings, and waveform output as VCD.
