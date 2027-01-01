# microsim-riscv

The RISC-V cores of Microsim: the Hazard3, as the RP2350 has it, WCH's
QingKe V2A, as the CH32V003 has it, and Espressif's ESP-RISC-V CPU, as the
ESP32-C3 has it.

Each needs its feature, `hazard3`, `qingke` or `esp-rv`, and none is on by default.

Each comes with a bare machine with only flash and RAM, for running programs
without a chip around them, and with a microcontroller that a chip is built on.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
