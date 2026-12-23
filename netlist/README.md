# microsim-netlist

Reads the netlist of a board, as KiCad exports it: its components, and the nets
that connect their pins, as plain data. What the components do is up to
`microsim-board`, which builds a simulated board from a netlist.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
