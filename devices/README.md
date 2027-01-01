# microsim-devices

What a test bench has to connect to a simulated chip's pins: a serial port, a
USB host, with the serial port or the disk of a USB device that has one, a node
on a CAN bus, and a debug probe for the CH32V003's single wire. A test drives
them through `async` methods. A monitor tells how long each LED of a matrix was
lit, and a radio sends the bits that a test gives it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
