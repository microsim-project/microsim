# microsim-board

Builds simulated boards from their netlists.

The builder takes a netlist, as KiCad exports it, and a catalogue that says
which model to use for each component. It makes the nets, places the parts on
them, and gives back a board whose nets are found by name or by pin.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
