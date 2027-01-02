# Changelog

What changes for users of `microsim-proto`.

## 0.3.0

Adds low and high speed to USB, CAN FD, I²S and TDM, and the checksums of SD
cards.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0.
- `usb::transaction::Endpoint` has `transactions`, `is_interrupt` and
  `needs_ping`, and `OutReply` has `Last`.
- `usb::Speed` has `High`, `usb::packet::TokenPid` `Ping`, `DataPid` `Data2` and
  `MData`, `HandshakePid` `Nyet`, and `PacketError` `HighSpeedEop`.
- `can::ErrorKind::Bit` has the bit that the node sent.
- Needs Rust 1.95 or later. It was 1.91.

### USB

- Low speed, 1.5 Mb/s. `Connection::with_speed` puts a connection on a bus at a
  `Speed`, `transaction::Host::connect` a host on such a connection, and
  `Transceiver::keep_alive_send` sends the keep-alive of a low-speed bus.
- High speed, 480 Mb/s. `Connection::with_high_speed` makes an end capable of
  it. `Transceiver::reset_send` of a host and `Transceiver::chirp` of a device
  then agree on it during a reset, and `Transceiver::speed` says what the bus is
  at. `packet::high_speed` has the symbols, and `Packet::from_bytes_at` takes
  the packets of a speed.
- `transaction::Host` and `Function` have the transactions of high speed: the
  PING and NYET of bulk and control endpoints, with `OutReply::Last` and
  `Function::ping`, and up to three isochronous transactions in a microframe.
  `Transceiver::test_run` has a port in one of the test modes.
- `Transceiver::reset_send_until` resets the bus until a future is done, for a
  host whose firmware times the reset.
- A line that a host pulls down and a device up is read by its voltage, so that
  a board can have both pull-downs of a host. The level was unknown, which was a
  finding. `Connection::levels` gives what a receiver reads of the lines. A
  transceiver also works behind series resistors, as many boards have them.

### CAN

- Adds CAN FD, in ISO's format and in Bosch's. `can::Node::with_flexible` has a
  node take part in it, with the timing of the data phase and the compensation
  of the transceiver's delay in a `can::Flexible`. `can::Frame::flexible` is a
  frame of up to 64 bytes.
- `can::Host` has `signals_errors`, for a node that takes an error as a protocol
  exception instead of signalling it, and `damaged`, which hears what arrived of
  a frame before its error, as a `can::Fragment`.
- `can::Mode` has `deaf`, for a node that sends but hears only itself.
  `can::Host` has `recoveries`, how long a node that is bus off waits, `pause`,
  for one that waits after its frames, and `signals_overload`.
- `can::Mode` has `forced`, a level that TX has whatever the node sends, and
  `can::Connection` has `drive`, with which a host puts it there at once.

### Other protocols

- New: `i2s` has I²S, its justified variants and TDM: a `Receiver` and a
  `Transmitter` for parts, and a test bench as the controller.
- New: `sd` has the checksums of SD cards, `crc7` and `crc16`.
- SPI: a `Target` with four data lines takes and sends bytes on two of them,
  with `dual_receive` and `dual_send`. `clocks` counts the clocks of a transfer,
  and `deselect_set` has /CS stay high for longer after one.

## 0.2.0

Adds the CAN bus and isochronous USB transactions.

- Breaking: uses `microsim-core` 0.2.0.
- Adds `can`, CAN 2.0 with standard and extended frames: `can::Node` sends and
  receives them bit by bit, arbitrates, acknowledges, resynchronises, and
  signals and counts errors, as a task or inside a chip's peripheral.
  `can::transceiver` connects a controller's TX and RX to a bus.
- USB: `transaction::Host` and `Function` have isochronous OUT and IN
  transactions, `isochronous_out` and `isochronous_in`.
- USB: a `Transceiver` and a `Function` also run inside a chip's peripheral that
  has a clock of its own, connected through a `Connection` with their `connect`.
  `Context` is what they need of the task or peripheral.
- USB: `Connection::release` lets go of the bus after a `Transceiver` was
  dropped while it sent something.
- USB: `Transceiver::send_resume_until` drives resume signalling until a future
  is done, for a device whose firmware ends it.
- USB: `Transceiver::receive_response_bytes` takes a response without looking at
  its CRC.
- USB: a `Transceiver` inside a peripheral whose clock was stopped tells a
  suspend, a resume or a reset that passed meanwhile from a packet. It took the
  resume for a packet with an error before.

## 0.1.0

The first release, with targets for I²C, SPI and 1-Wire, test benches that stand
in for their controllers, and USB.
