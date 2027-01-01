# Getting started

Microsim is a Rust library. A test builds a board in code, loads the firmware
that you would flash, runs it for some simulated time and looks at the pins.
The firmware can be written in any language, and is not changed for the test.

You need a Rust toolchain, and your firmware as an ELF file, which is what the
linker writes before anything turns it into a `.hex` or `.bin`.

## Add the crate

Each chip family is behind a feature, so that a build compiles only the chips it
needs. For an STM32:

```toml
[dev-dependencies]
microsim = { version = "0.2", features = ["stm32"] }

# Optional: a simulation runs much slower without optimisation.
[profile.dev.package."*"]
opt-level = 2
```

From version 0.3, each series of the STM32 has a feature too, such as `stm32c0`.
Prefer it to `stm32`, which builds every series.

The other families are `avr`, `py32`, `ch32`, `rp`, `nrf`, `lpc`, `esp`, `stm8`,
`msp430` and `wdc`.
[Supported hardware](../hardware.md) lists their chips.

## Write a test

This firmware blinks an LED on PA5 of an STM32C031, 100 ms on and 100 ms off. In
`tests/blink.rs`:

```rust,test_harness
use std::error::Error;

use microsim::sim::net::Level;
use microsim::sim::{Sim, Time};

#[test]
fn the_led_blinks() -> Result<(), Box<dyn Error>> {
#     std::env::set_current_dir("../stm32/tests/firmware")?;
    // A board with a 3.3 V supply and one chip.
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let u1 = microsim::part("STM32C031C6T")?
        .rails(rails)
        .firmware(&std::fs::read("blink.elf")?)?
        .build("U1", &mut sim)?;
    let led = u1.pad("PA5")?;

    // Off for the first 100 ms, and then on.
    sim.run_until(Time::from_ms(50))?;
    assert_eq!(sim.nets().level(led), Level::Low);
    sim.run_until(Time::from_ms(150))?;
    assert_eq!(sim.nets().level(led), Level::High);
    Ok(())
}
```

`cargo test` runs it like any other test. Step by step:

- `Sim` is one simulation, with its own time, which starts at zero.
- `supply_add` adds two nets and a voltage between them. A net is a wire of the
  board.
- `part` finds a chip by its ordering code, which fixes its package. A chip
  needs its supply connected, which `rails` does for all of its supply pins.
- `build` places it as the component U1. Errors name it so.
- `pad` gives the net that a pin of the chip is on.
- `run_until` runs to a point in simulated time, not for a span. It returns
  early with an error if something is wrong.

## When it fails

A run stops with an error when the firmware does something that Microsim does
not model, or that works on hardware only by luck. The message says which chip,
which peripheral and what. [Faults and findings](findings.md) explains both.

To see what the pins did, write their waveforms to a [VCD][vcd] file at the end
of the test, and open it in a viewer such as [GTKWave][gtkwave] or
[Surfer][surfer]:

```rust,standalone_crate
# use microsim::sim::{Sim, Time};
# let mut sim = Sim::new();
# sim.supply_add("VCC", "GND", 3.3);
# sim.run_until(Time::from_ms(1))?;
# std::env::set_current_dir(std::env::temp_dir())?;
let mut waves = String::new();
microsim::vcd::write_all(&mut waves, sim.nets(), sim.now())?;
std::fs::write("blink.vcd", waves)?;
# std::fs::remove_file("blink.vcd")?;
# Ok::<(), Box<dyn std::error::Error>>(())
```

## Next

- [Writing a test](tests.md): running, reading and driving pins, scripts, and
  seeds.
- [Wiring parts](parts.md): chips, crystals, and other parts on one board.
- [Boards from files](boards.md): an Arduino Uno, a board file of your own, or a
  KiCad netlist.
- [Command line](cli.md): run firmware without writing any code.

The [API documentation][docs] has every type.

[vcd]: https://en.wikipedia.org/wiki/Value_change_dump
[gtkwave]: https://gtkwave.github.io/gtkwave/
[surfer]: https://surfer-project.org/
[docs]: https://docs.rs/microsim
