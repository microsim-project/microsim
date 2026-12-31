# microsim-arm

The ARM Cortex-M cores of Microsim: the ARMv6-M core of the Cortex-M0+, the
ARMv7-M core of the Cortex-M4 and the ARMv8-M core of the Cortex-M33, each with
its NVIC, SysTick and System Control Block. The Cortex-M33 can have the Security
Extension, with the registers, the exceptions and the memory attribution of both
Security states, which call each other. An exception that would change the state
stops the run.

Each architecture needs its feature, and none is on by default: `armv6m`,
`armv7m` or `armv8m`.

The crate also has a bare machine with only flash and RAM, for running programs
without a chip around them. The chips are in crates of their own, such as
`microsim-stm32`.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
