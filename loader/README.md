# microsim-loader

Reads the firmware images that Microsim runs: ELF and Intel HEX.

Both parsers return segments addressed by load address. Deciding which memory a
segment belongs to is up to the chip. The symbols of an ELF file are read on
their own, for tests that find their programs' labels.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
