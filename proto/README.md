# microsim-proto

The protocols of the buses that Microsim's chips and parts share, at the level
of their pins: I²C, I²S, SPI, 1-Wire, USB and CAN.

A part that speaks one of them is written on top of these, such as an I²C
sensor on the I²C target. I²C, I²S, SPI and 1-Wire also have a test bench that
stands in for the controller.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
