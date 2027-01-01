# microsim-esp

Espressif's microcontrollers for Microsim: the ESP32-C3, with its ESP-RISC-V
CPU. The SRAM, the RTC memory, the interrupt matrix, the GPIO with its matrix
and the IO MUX have models. What has none stops the run with a fault that names
the register when the firmware touches it.

The chip starts in its boot ROM, whose image is not part of Microsim. Whoever
builds the chip supplies it, or a program in the SRAM to start with.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
