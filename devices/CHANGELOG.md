# Changelog

What changes for users of `microsim-devices`.

## 0.2.0 (unreleased)

Adds a CAN node, and a USB serial port and isochronous transactions to the USB
host.

- Breaking: uses `microsim-core` 0.2.0.
- Adds `can::CanNode`, a node of a CAN bus that sends and receives frames.
- Adds `usb::cdc`, with the serial port of a CDC-ACM device on the USB host:
  `AcmPort` sends and receives its bytes, sets the line coding, DTR and RTS, and
  gives the states of the line that the device notifies the host of.
- The USB host has isochronous transactions, one in a frame, with
  `isochronous_out` and `isochronous_in`, and SET_INTERFACE with
  `set_interface`.
- The USB host takes descriptors longer than USB 2.0 defines and ignores the
  extra bytes, as section 9.5 says. The endpoint descriptors of audio devices
  are such.

## 0.1.0

The first release, with a serial port and a USB host.
