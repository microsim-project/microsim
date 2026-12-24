# Changelog

What changes for users of `microsim-proto`.

## 0.2.0 (unreleased)

- USB: a `Transceiver` and a `Function` also run inside a chip's peripheral that
  has a clock of its own, connected through a `Connection` with their `connect`.
  `Context` is what they need of the task or peripheral.
- USB: `Connection::release` lets go of the bus after a `Transceiver` was dropped
  while it sent something.
- USB: `Transceiver::send_resume_until` drives resume signalling until a future
  is done, for a device whose firmware ends it.
- Breaking: uses `microsim-core` 0.2.0.

## 0.1.0

The first release, with targets for I²C, SPI and 1-Wire, test benches that stand
in for their controllers, and USB.
