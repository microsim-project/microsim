<h1><img src="logo/banner.svg" alt="MicroSim logo" width="100%"></h1>

Microsim lets you test embedded systems like ordinary software. You define
your board in code, with its microcontroller, the parts around it and the wires
between them, and load the same firmware that you would flash. Your tests then
drive and read the pins, as a test bench would.

It is stricter than real hardware. Firmware that reads a floating input or runs
the chip faster than its supply allows may work on your desk, and fail in the
field. Microsim stops and tells you what went wrong, and where. Every run is
deterministic, so a failure can always be repeated, on your machine or in CI.

Here is an example of how you might use Microsim to test firmware:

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

Microsim is primarily a library. There is also a command-line tool, which runs
firmware on a single chip. Running tests against whole boards from it is in the
works.

The [book][book] has a guide and the design. Its source is in
[docs](docs/README.md).

## Goals

**Faithful hardware.** Model registers and peripheral behaviour from the
reference manuals. Unmodelled hardware is never silently wrong. Firmware that
touches it stops with a fault that names it. The goal is to model all errata of
a chip too, for the silicon revision you choose. Where a datasheet gives a
range and not one value, Microsim selects a value from it at random, so that
running a test several times with different seeds shows whether the firmware
works across the range.

**Cycle accuracy, refined over time.** Every instruction, bus access and
peripheral event happens at a defined point on one global timeline. Timing
starts close to the real chip (from documented cycle tables) and gets closer as
it's measured against real hardware.

**Deterministic.** The same firmware, inputs and seed always produce the same
run, so tests are reproducible and failures can be replayed. All randomness
derives from the seed.

**Multi-architecture.** The design does not assume ARM. Microsim is generic
over the underlying architecture.

**Library first.** The core is a Rust crate with no I/O. The command-line
interface and any other frontend sit on top of it, such as a Python API or a GDB
server later. This allows Microsim to be embedded in other applications.

**Mixed-signal later.** Firmware that controls analog hardware (PWM to a
converter, ADC reading the result) should eventually be testable in a closed
loop.

### Non-goals

**Speed.** Microsim prioritises accuracy of simulation over raw speed. If you
want speed, consider [QEMU][qemu] or [Renode][renode], which emulate whole
systems, or [Unicorn][unicorn], which emulates only the CPU.

**Graphical interface.** Microsim is designed to be used as a library or with
the command-line interface for automated testing. It is possible to build a
graphical interface on top of this, but that is out of scope for Microsim.

## Supported hardware

| Crate | Core | Chips |
|---|---|---|
| `microsim-stm32` | Cortex-M0+, Cortex-M4, Cortex-M33 | STM32C031, STM32G071, STM32F303, STM32F411, STM32U535, STM32U545, STM32U575, STM32U585, STM32U595, STM32U599, STM32U5A5, STM32U5A9 |
| `microsim-py32` | Cortex-M0+ | PY32F030, PY32F003, PY32F002A, PY32F002B, PY32F002B-C, PY32F021, PY32F031, PY32F032, PY32F040, PY32F040-E, PY32F071, PY32F071-E, PY32F072, PY32F072-E, PY32L020, PY32L090 |
| `microsim-rp` | Cortex-M0+, Cortex-M33, Hazard3 (RV32) | RP2040, RP2350 (some peripherals) |
| `microsim-lpc` | Cortex-M33 | LPC55S69 (some peripherals) |
| `microsim-nrf` | Cortex-M4 | nRF52840 (some peripherals) |
| `microsim-ch32` | QingKe V2A (RV32EC) | CH32V003 (some peripherals) |
| `microsim-esp` | ESP-RISC-V (RV32IMC) | ESP32-C3 (some peripherals) |
| `microsim-avr` | AVR | ATmega328P, ATmega168P, ATmega32U4, ATmega2560, ATmega16U2, and 66 ATtinys, from the ATtiny4 to the ATtiny3227 |
| `microsim-stm8` | STM8 | STM8S003, STM8S103, STM8S105, STM8S207 |
| `microsim-msp430` | MSP430 | MSP430G2553, MSP430FR2433 |
| `microsim-wdc` | W65C02S | a board with W65C22s and W65C51Ns |
| `microsim-riscv` | Hazard3, QingKe V2A, ESP-RISC-V (RV32) | the cores alone |

Not every peripheral of every chip is modelled. Firmware that touches one that
is not stops with a fault that names it. [Supported
hardware](docs/hardware.md) has the detail for every chip.

The table is for the `main` branch. The released version 0.2 has fewer chips.

## Getting started

In a Rust project, depend on the `microsim` crate, with a feature for each chip
family you need:

```toml
[dev-dependencies]
microsim = { version = "0.2", features = ["stm32"] }
```

From version 0.3, each series of the STM32 has a feature too, such as `stm32c0`.
Prefer it to `stm32`, which builds every series.

[Getting started](docs/guide/getting-started.md) in the book walks through a
first test.

To run firmware without writing any code, install the command-line tool. It has
the AVR and STM32 chips, and from version 0.3 the CH32V003, the nRF52840 and the
LPC55S69:

```sh
cargo install microsim-cli
microsim run --chip ATmega328P-PU firmware.elf --uart 38400
```

With Nix, you can run it straight from the repository instead:

```sh
nix run .# -- run --chip ATmega328P-PU firmware.elf --uart 38400
```

## How it compares

- **[mimop][mimop]** is the closest. It is a Rust library too, and adds a
  debugger and a browser client, but simplifies the timing of most chips, and
  simulates a board rather than a circuit.
- **[Renode][renode]** simulates larger systems and supports more of them, but
  its time follows from the number of instructions, and not from the cycles of
  the chip.
- **[Wokwi][wokwi]** lets you draw a circuit in the browser and see it work. It
  is made for trying things out, and its tests in CI run on its servers.
- **[QEMU][qemu]** is fast and runs whole operating systems, but models few
  microcontrollers, and only some of their peripherals.
- **[RSpice][rspice]** simulates analog and digital circuits, but runs no
  firmware. It answers other questions, and complements Microsim.

Microsim puts accuracy before speed, and supports fewer systems than Renode. In
return, it works at the level of the pins, follows the timing of the chip, and
stops at what hardware lets pass. The [comparison](docs/comparison.md) has more
on these and other projects, and when to use which.

## Contributing

Bug reports, tests on real hardware, feedback, documentation and support for new
chips are all welcome. [CONTRIBUTING.md](CONTRIBUTING.md) has the detail.

## License

Licensed under either of Apache License, Version 2.0
([LICENSE-APACHE](LICENSE-APACHE)) or MIT license ([LICENSE-MIT](LICENSE-MIT))
at your option.

Some test firmware and test data by others, and the submodules in `vendor` and
`resources`, come under licences of their own, which are noted next to them.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

[book]: https://microsim-project.github.io/microsim/
[mimop]: https://github.com/sksat/mimop
[qemu]: https://www.qemu.org/
[renode]: https://renode.io/
[rspice]: https://github.com/JaimeHW/RSpice
[unicorn]: https://www.unicorn-engine.org/
[wokwi]: https://wokwi.com/
