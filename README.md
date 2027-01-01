<h1><img src="logo/banner.svg" alt="MicroSim logo" width="100%"></h1>

Microsim runs unmodified firmware (the same `.elf` you would flash) on an
emulated microcontroller. The surrounding hardware is simulated too, so you can
write ordinary automated tests against embedded systems:

```rust,no_run
use microsim::devices::serial::SerialPort;
use microsim::sim::{Sim, Stop, Time};

// An STM32C031 on a 3.3 V supply, with the firmware to test.
let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 3.3);
let elf = std::fs::read("firmware.elf").unwrap();
let mcu = microsim::part("STM32C031C6T")
    .and_then(|part| part.firmware(&elf))
    .and_then(|part| part.rails(rails).build("U1", &mut sim))
    .unwrap();

// A serial port on its USART pins, and a script that talks to it.
let mut bench = sim.component_build("bench", None).on(rails);
let (rx, tx) = (mcu.pad("PA3").unwrap(), mcu.pad("PA2").unwrap());
let mut port = SerialPort::new(&mut bench, rx, tx, 115_200);
let cx = bench.cx();
let script = bench.spawn(|_| async move {
    // Give the firmware time to start.
    cx.delay(Time::from_ms(1)).await;
    port.send(b"hello").await;
    let reply = port.bytes_receive(5).await;
    cx.stop();
    reply
});

// This firmware answers in upper case.
assert_eq!(sim.run_until(Time::from_secs(1)), Ok(Stop::Requested));
assert_eq!(sim.result_take(&script).unwrap(), b"HELLO");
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
- **Multi-architecture.** The design does not assume ARM.
- **Library first.** The core is a Rust crate with no I/O. The CLI and any other
  frontend sit on top of it.
- **Mixed-signal later.** Firmware that controls analog hardware (PWM to a
  converter, ADC reading the result) should eventually be testable in a closed
  loop.

## Non-goals (for now)

- Running fast enough to replace hardware for interactive use. Correctness and
  determinism come before speed.
- Modelling every peripheral of every chip at once. Peripherals are added as
  real firmware needs them.
- Analog simulation (see roadmap).

## Supported hardware

| Crate | Core | Chips |
|---|---|---|
| `microsim-stm32` | Cortex-M0+, Cortex-M4, Cortex-M33 | STM32C031, STM32G071, STM32F303, STM32F411, STM32U535, STM32U545, STM32U575, STM32U585 (some peripherals) |
| `microsim-py32` | Cortex-M0+ | PY32F030, PY32F003, PY32F002A, PY32F002B, PY32F002B-C, PY32F021, PY32F031, PY32F032, PY32F040, PY32F040-E, PY32F071, PY32F071-E, PY32F072, PY32F072-E, PY32L020, PY32L090 |
| `microsim-rp` | Cortex-M0+, Cortex-M33, Hazard3 (RV32) | RP2040, RP2350 (one core, the memories, the clocks, the GPIOs, the UARTs, the SPIs, the I2Cs, the ADC, the timers, the PWM and the external flash) |
| `microsim-lpc` | Cortex-M33 | LPC55S69 (few peripherals yet) |
| `microsim-nrf` | Cortex-M4 | nRF52840 (some peripherals) |
| `microsim-ch32` | QingKe V2A (RV32EC) | CH32V003 (some peripherals) |
| `microsim-avr` | AVR | ATmega328P, ATmega168P, ATmega32U4, ATmega2560, ATmega16U2, ATtiny4, ATtiny5, ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102, ATtiny104, ATtiny13A, ATtiny2313A, ATtiny4313, ATtiny24A, ATtiny44A, ATtiny84A, ATtiny25, ATtiny45, ATtiny85, ATtiny48, ATtiny88, ATtiny261A, ATtiny461A, ATtiny861A, ATtiny441, ATtiny841, ATtiny828, ATtiny1634, ATtiny87, ATtiny167, ATtiny43U, ATtiny1614, ATtiny1616, ATtiny1617 |
| `microsim-stm8` | STM8 | STM8S003, STM8S103, STM8S105, STM8S207 |
| `microsim-msp430` | MSP430 | MSP430G2553, MSP430FR2433 |
| `microsim-wdc` | W65C02S | a board with W65C22s and W65C51Ns |
| `microsim-riscv` | Hazard3, QingKe V2A (RV32) | the cores alone |

Not every peripheral of every chip is modelled. Firmware that touches one that
is not stops with a fault that names it. [Supported
hardware](docs/hardware.md) has the detail.

## Roadmap

- **More chips.** The rest of the RP2350, and more of the STM32 families.
- **Python test API** and a **GDB server**, as frontends on the library.
- **Behavioural plant models.** Simple Rust models of external hardware (e.g.
  an averaged buck-boost converter) for closed-loop tests.
- **Analog simulation** of the circuits around the chip.
- **A web UI** (WASM) with live pin and peripheral views.

The [book][book] has a guide and the design. Its source is in
[docs](docs/README.md).

[book]: https://microsim-project.github.io/microsim/

## Using it

In a Rust project, depend on the `microsim` crate, with a feature for each chip
family you need:

```toml
[dev-dependencies]
microsim = { version = "0.2", features = ["stm32"] }
```

From version 0.3, each series of the STM32 has a feature too, such as `stm32c0`.
Prefer it to `stm32`, which builds every series.

With Nix, run the command line tool straight from the repository:

```sh
nix run .# -- run --chip ATmega328P-PU firmware.elf --uart 38400
```

`nix develop` opens a shell with everything for working on Microsim: the
Rust toolchain of `rust-toolchain.toml`, avr-gcc, arm-none-eabi-gcc and cc65
for the test firmware, taplo, cargo-hack and cargo-deny for `scripts/check.sh`,
cargo-nextest, and the reference tracers of the differential tests.
In it, this runs those tests too:

```sh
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
