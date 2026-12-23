# microsim-wdc

Western Design Center's W65C02S core for Microsim, and a board built around it
with RAM, ROM, W65C22s and W65C51Ns.

The core reads or writes its bus in every cycle, dummy cycles included, as the
chip does.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
