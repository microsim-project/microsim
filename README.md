# Microsim

Microsim runs unmodified firmware (the same `.elf` you would flash) on an
emulated microcontroller. The surrounding hardware is simulated too, so you can
write ordinary automated tests against embedded systems:

```python
# The kind of test this project exists for
psu = Board("my_power_supply.yaml", firmware="build/psu.elf")
psu.uart.send("SET 7.0\n")
await psu.net("VOUT").settles_to(7.0, tol=0.05, timeout=ms(50))
```

## Goals

- **Faithful peripherals.** Model registers and peripheral behaviour from the
  reference manuals. Unmodelled hardware is never silently wrong. Firmware that
  touches it stops with a fault that names it.
- **Cycle accuracy, refined over time.** Every instruction, bus access and
  peripheral event happens at a defined point on one global timeline. Timing
  starts close to the real chip (from documented cycle tables) and gets closer
  as it's measured against real hardware.
- **Deterministic.** The same firmware, inputs and seed always produce the same
  run, so tests are reproducible and failures can be replayed.
- **Multi-architecture.** STM32 first. The design must not assume ARM.
- **Library first.** The core is a Rust crate with no I/O. The CLI, Python
  bindings, GDB server, waveform output and any UI are frontends on top of it.
- **Mixed-signal later.** Firmware that controls analog hardware (PWM to a
  converter, ADC reading the result) should eventually be testable in a closed
  loop.

## Non-goals (for now)

- Running fast enough to replace hardware for interactive use. Correctness and
  determinism come before speed.
- Modelling every peripheral of every chip at once. Peripherals are added as
  real firmware needs them.
- Analog simulation in v1 (see roadmap).

## Target hardware

| Priority | Core | Chips |
|---|---|---|
| 1 | ARMv6-M (Cortex-M0+) | STM32C0 / G0, RP2040 |
| 2 | ARMv7-M / ARMv7E-M (Cortex-M3 / M4F) | STM32F1 / F3 / F4 / G4 |
| 3 | RV32 (Hazard3) | RP2350 |
| 4 | ARMv8-M (Cortex-M33) | RP2350, STM32 U5 / H5 |
| Later | AVR | ATmega |
| Later | STM8 | STM8S003 / S103 / S105 / S207 |

The order may change to reach the first real test case (the power supply
firmware) sooner.

## Roadmap

1. **Core.** ARMv6-M interpreter, NVIC, SysTick, ELF loading. Differentially
   tested against Unicorn.
2. **Time.** Global scheduler and event queue, clock tree (RCC), GPIO, one
   general-purpose timer.
3. **Talk to it.** USART, Python test API (PyO3), log of accesses to unmodelled
   registers.
4. **See into it.** VCD waveform output (GTKWave / Surfer), GDB server.
5. **Behavioural plant models.** Simple Rust models of external hardware (e.g.
   an averaged buck-boost converter) for closed-loop tests.
6. **More cores.** RV32 for the RP2350's Hazard3, then ARMv7E-M with FPU
   and ARMv8-M.
7. **SPICE co-simulation.** ngspice in shared-library mode, synchronised with
   the emulator's event queue.
8. **Further out.** AVR, RP2040 PIO, a web UI (WASM) with live pin and
   peripheral views.

See [docs](docs/README.md) for the design.

## Using it

With Nix, run the command line tool straight from the repository:

```
nix run .# -- run --chip ATmega328P-PU firmware.elf --uart 38400
```

`nix develop` opens a shell with everything for working on Microsim: the
Rust toolchain of `rust-toolchain.toml`, avr-gcc, arm-none-eabi-gcc and cc65
for the test firmware, taplo and cargo-deny for `scripts/pre-commit.sh`, and
the reference tracers of the differential tests. In it, this runs those
tests too:

```
cargo test --workspace --no-fail-fast -- --include-ignored
```

## Prior art and references

- **Renode** (Antmicro). Full-system emulation framework with STM32 support and
  Robot Framework testing. It's the main reference for the user experience.
- **Wokwi.** Browser-based simulator with interactive circuits. A reference for
  what a UI could look like.
- **nviennot/stm32-emulator.** Rust STM32 emulator driven by SVD files with a
  subset of peripherals.
- **zmu.** Rust Cortex-M emulator (M0/M0+/M3/M4).
- **CMEmu.** Cycle-exact Cortex-M3 (TI CC2650) model built from in-code timing
  measurements. It's the reference for how far timing accuracy can go, and what
  that takes.
- **Unicorn / QEMU.** Used as a test oracle for instruction semantics, not as
  the execution engine.
- **stm32-rs** (patched SVDs) and **stm32-data** (machine-readable chip data,
  grouped by peripheral IP version).
- **SystemC / cocotb.** Prior art for writing hardware models and tests as
  processes that wait on events.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.
