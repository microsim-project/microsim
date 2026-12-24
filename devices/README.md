# microsim-devices

What a test bench has to connect to a simulated chip's pins: a serial port, and
a USB host, with the serial port of a USB device that has one. A test drives
them through `async` methods.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
