# microsim-msp430

The MSP430 core of Microsim, and the chips built from it: the MSP430G2553 and
the MSP430FR2433.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
