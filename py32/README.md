# microsim-py32

Puya's PY32 microcontrollers for Microsim: the PY32F030, PY32F003, PY32F002A,
PY32F002B, PY32F002B-C, PY32F021, PY32F031, PY32F032, PY32F040, PY32F040-E,
PY32F071, PY32F071-E, PY32F072, PY32F072-E, PY32L020 and PY32L090.

The [page of each chip][hardware] has what is not modelled. That stops the run
with a fault that names it when the firmware touches it.

[hardware]: https://microsim-project.github.io/microsim/main/hardware.html

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
