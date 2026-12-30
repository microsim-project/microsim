# microsim-nrf

Nordic's microcontrollers for Microsim: the nRF52840. So far it has the core and
the memories, and no peripheral has a model but the FPU's interrupt.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
