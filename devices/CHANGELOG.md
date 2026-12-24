# Changelog

What changes for users of `microsim-devices`.

## 0.2.0 (unreleased)

- Adds `can::CanNode`, a node of a CAN bus that sends and receives frames.
- Breaking: uses `microsim-core` 0.2.0.
- Adds `usb::cdc`, with the serial port of a CDC-ACM device on the USB host:
  `AcmPort` sends and receives its bytes, sets the line coding, DTR and RTS, and
  gives the states of the line that the device notifies the host of.

## 0.1.0

The first release, with a serial port and a USB host.
