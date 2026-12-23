# microsim-riscv

The RISC-V core of Microsim: the Hazard3, as the RP2350 has it.

The crate also has a bare machine with only flash and RAM, for running programs
without a chip around them.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
