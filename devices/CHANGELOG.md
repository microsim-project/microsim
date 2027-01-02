# Changelog

What changes for users of `microsim-devices`.

## 0.3.0

Adds low and high speed and mass storage to the USB host, CAN FD, a debug probe
for the CH32V003, a matrix of LEDs and a radio.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0 and `microsim-proto` 0.3.0.
- `usb::Host::interrupt_in` and `interrupt_out` take the interval as a `u32`,
  which `EndpointDescriptor::period` gives. `EndpointDescriptor` has
  `transactions`, and `endpoint` for the `Endpoint` to use it with. `Enumerated`
  has `qualifier`.
- An endpoint descriptor whose wMaxPacketSize has reserved bits set is a
  finding.
- Needs Rust 1.95 or later. It was 1.91.

### Additions

- The USB host has low speed: `Host::low_speed` connects one to a bus with a
  low-speed device.
- The USB host has high speed: `usb::Host::high_speed` connects one to a bus
  with a device that may be capable of it, and `Host::speed` says what a reset
  found. It sends microframes, has packets of up to 512 and 1024 bytes, asks
  with PING before an OUT where it has to, and reads the device_qualifier and
  other_speed_configuration descriptors.
- Adds `usb::msc`, with the disk of a USB mass storage device on the USB host:
  `Disk` reads and writes blocks, and sends other SCSI commands.
- `CanNode` takes part in CAN FD, with `CanNode::flexible` for two bit rates and
  `CanNode::with_flexible` for a bit timing.
- Adds `swio::Probe`, a debug probe for the single wire of the CH32V003's debug
  interface, which halts, resumes and resets the core and reads and writes its
  registers and memory. `swio::Terminal` takes what firmware built with ch32fun
  prints through that interface.
- Adds `led_matrix::LedMatrix`, which works out from the nets of a matrix of
  LEDs how long each was lit, over a window or picture by picture.
- Adds `radio::Radio`, which sends the bits that a test gives it.

## 0.2.0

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
