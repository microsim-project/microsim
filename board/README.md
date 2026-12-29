# microsim-board

Builds simulated boards from board files or from netlists.

A board file is a TOML file that describes a board by its components and what
connects them. [FORMAT.md](https://github.com/microsim-project/microsim/blob/main/board/FORMAT.md)
defines it. One board can be a component of another, and its chips run the
firmware that the file names or that is given for the board. The Arduino Uno R3
without its USB bridge, the NUCLEO-G071RB without its ST-LINK and the Raspberry
Pi Pico come with the crate.

The netlist builder takes a netlist, as KiCad exports it, and a catalogue that
says which model to use for each component. It makes the nets, places the parts on
them, and gives back a board whose nets are found by name or by pin.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
