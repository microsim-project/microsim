# microsim-parts

Models of real parts that sit on a board around a chip, such as logic chips,
memories, I/O expanders, sensors, real-time clocks and oscillators.

Each part is written from its datasheet and held to it. What firmware does that
the datasheet forbids, such as missing a setup time, is a finding. What the
model does not cover stops the run with a fault that names it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
