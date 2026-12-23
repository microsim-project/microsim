# microsim-core

The simulation that Microsim's chips and parts run in. Nothing in it knows
about any particular chip, it ties the various components installed in the
simulation together and drives them across the timeline.

A simulation has a timeline, the nets of a board, and what acts on them. This
includes parts written as `async` tasks or as polled devices, and CPUs that
execute firmware. Nothing runs every cycle. Each of them waits for a time or
for a net to change, and the simulation skips ahead to the next thing that has
something to do.

The crate also has what every microcontroller is made of, whatever its CPU
core: the clock, the bus and the peripherals on it, and the framework those
peripherals are written in. A CPU crate adds its core and the chip crates their
peripherals.

A run stops with a fault where the simulation will not guess, such as a short
circuit or firmware touching a register that is not modelled. What works by
luck on hardware, such as reading an input that nothing drives, is a finding.

It does no I/O and never reads the wall clock, so the same inputs always give
the same run.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
