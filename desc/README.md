# microsim-desc

The file format that Microsim's chips are described in.

A description says what a chip has: its memories, pads, clocks and interrupts,
and its peripherals with their registers. The chip crates build their chips
from such files, with a model for each kind of peripheral.
[FORMAT.md](https://github.com/microsim-project/microsim/blob/main/desc/FORMAT.md)
describes the format.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
