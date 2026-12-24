# microsim-registry

The registry of the simulated chips and parts, by their ordering codes, such as
`ATmega328P-PU`, whatever their family.

It lists the parts that the enabled families describe, and has the builder that
wires a part, programs it and places it in a simulation.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
