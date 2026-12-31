# microsim-rp

Raspberry Pi's microcontrollers for Microsim: the RP2040, and the RP2350, of
which one Hazard3 core, the memories, the resets, the clocks and the GPIOs are
modelled.

Each chip needs its feature, `rp2040` or `rp2350`, and none is on by default.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
