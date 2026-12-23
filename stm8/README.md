# microsim-stm8

The STM8 core of Microsim, and the STM8S chips built from it: the STM8S003,
STM8S103, STM8S105 and STM8S207.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
