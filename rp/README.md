# microsim-rp

Raspberry Pi's microcontrollers for Microsim: the RP2040, and the RP2350, of
which both cores, each a Cortex-M33 or a Hazard3, the memories, the resets, the clocks,
the GPIOs, the external flash, the UARTs, the SPIs, the I2Cs, the ADC, the
timers and the PWM are modelled. The boot ROM of either is not part of this
crate. Raspberry Pi publishes those of the RP2350 in the releases of
[pico-bootrom-rp2350](https://github.com/raspberrypi/pico-bootrom-rp2350/releases).

Each chip needs its feature, `rp2040` or `rp2350`, and none is on by default.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
