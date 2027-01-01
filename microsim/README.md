# Microsim

Microsim runs unmodified firmware, the same `.elf` you would flash, on a
simulated microcontroller. The hardware around it is simulated too, so that you
can test embedded systems like ordinary software.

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

Runs are deterministic, and what is not modelled is never silently wrong: it
stops the run with a fault that names it.

Each chip family is behind a feature, so that a build compiles only the chips it
needs: `avr`, `stm32`, `py32`, `ch32`, `rp`, `nrf`, `lpc`, `esp`, `stm8`, `msp430`
and `wdc`, or `full` for everything.

```toml
[dev-dependencies]
microsim = { version = "0.2", features = ["stm32"] }
```

From version 0.3, each series of the STM32 has a feature too, such as `stm32c0`.
Prefer it to `stm32`, which builds every series.

The [documentation](https://docs.rs/microsim) lists the features and what each
has.
