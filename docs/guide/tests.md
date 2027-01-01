# Writing a test

A test works at the pins, as a test bench would: it drives the chip's inputs and
looks at its outputs. The firmware needs no changes and no test build.

The examples here are the body of a test that returns
`Result<(), Box<dyn Error>>`.

## Running

`Sim::run_until` runs to a point in time and says why it stopped:

- `Stop::Deadline`: the time was reached.
- `Stop::Halted`: nothing can happen any more, as when a chip sleeps with
  nothing left to wake it.
- `Stop::Requested`: a script asked for the end of the run.

An error is a [fault or a finding](findings.md). A test can run on after any
`Stop`, so it usually alternates between running, looking and driving.

A run that halts ends early, and time stays where nothing more could happen.
`Sim::advance_to` goes on to the given time all the same. Use it where the test
does something next that depends on the time, such as letting go of a button.

Time is simulated and has nothing to do with how long the test takes. A chip
that sleeps costs next to nothing, however long it does.

## Reading pins

`Nets::level` is the level of a net now, and `Nets::history` has every change
since the start, so timing can be checked after the run:

```rust,standalone_crate
use microsim::sim::{Sim, Time};

# std::env::set_current_dir("../stm32/tests/firmware")?;
let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 3.3);
let u1 = microsim::part("STM32C031C6T")?
    .rails(rails)
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
let led = u1.pad("PA5")?;
sim.run_until(Time::from_secs(1))?;

// The times of the last two changes. The LED toggles every 100 ms, but the
// chip's RC oscillator may be off by up to 3 %.
let history = sim.nets().history(led);
let [.., (off, _), (on, _)] = history[..] else { panic!("the LED does not blink") };
let half = on - off;
assert!(half > Time::from_ms(97) && half < Time::from_ms(103), "{half}");
# Ok::<(), Box<dyn std::error::Error>>(())
```

A level is not always high or low. A net that nothing drives is
`Level::Floating`, and one whose level nobody can know is `Level::Unknown`.

## Driving pins

Whatever drives a net is part of a component. A test adds one for itself, here
called "bench", and gives it a driver on the net. This one presses the reset
button, which pulls the reset pin PF2 low, and releases it again:

```rust,standalone_crate
use microsim::sim::net::{Drive, Electrical, Level};
use microsim::sim::{Sim, Time};

# std::env::set_current_dir("../stm32/tests/firmware")?;
# let mut sim = Sim::new();
# let rails = sim.supply_add("VCC", "GND", 3.3);
# let u1 = microsim::part("STM32C031C6T")?
#     .rails(rails)
#     .firmware(&std::fs::read("blink.elf")?)?
#     .build("U1", &mut sim)?;
# let led = u1.pad("PA5")?;
let mut bench = sim.component_build("bench", None).on(rails);
let button = bench.driver_add(u1.pad("PF2")?, Electrical::PLACEHOLDER);

sim.run_until(Time::from_ms(150))?;
assert_eq!(sim.nets().level(led), Level::High);

// Pressed for 10 ms: the LED's pin is an input again, which nothing drives. The
// chip does nothing meanwhile, so `run_until` would halt at once.
sim.drive(button, Drive::Low);
sim.advance_to(Time::from_ms(160))?;
assert_eq!(sim.nets().level(led), Level::Floating);

// Released: the firmware starts again, with the LED off.
sim.drive(button, Drive::HighZ);
sim.run_until(Time::from_ms(200))?;
assert_eq!(sim.nets().level(led), Level::Low);
# Ok::<(), Box<dyn std::error::Error>>(())
```

A button lets go of its net with `Drive::HighZ`, and the pin's pull-up takes it
high. `Drive::High` in its place would be a push-pull output, which is a short
circuit where something else pulls the net low. `Electrical::PLACEHOLDER` is for
a driver whose resistance does not matter to the test.

## Scripts

A conversation with the firmware is easier to write as a task: an `async` block
that the simulation runs alongside the chip. It waits for times, for changes of
nets, or for a device such as a serial port. This firmware sends back what it
receives in upper case:

```rust,standalone_crate
use microsim::devices::serial::SerialPort;
use microsim::sim::{Sim, Stop, Time};

# std::env::set_current_dir("../stm32/tests/firmware")?;
let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 3.3);
let u1 = microsim::part("STM32C031C6T")?
    .rails(rails)
    .firmware(&std::fs::read("echo.elf")?)?
    .build("U1", &mut sim)?;

let mut bench = sim.component_build("bench", None).on(rails);
// The port sends to the chip's RX pin, and listens on its TX pin.
let mut port = SerialPort::new(&mut bench, u1.pad("PA3")?, u1.pad("PA2")?, 115_200);
let script = bench.spawn(|cx| async move {
    // Give the firmware time to start.
    cx.delay(Time::from_ms(1)).await;
    port.send(b"hello").await;
    // Wait for the answer, but not for ever.
    let reply = cx.within(Time::from_ms(10), port.bytes_receive(5)).await;
    cx.stop();
    reply
});

assert_eq!(sim.run_until(Time::from_secs(1))?, Stop::Requested);
let reply = sim.result_take(&script).expect("the script has finished");
assert_eq!(reply.as_deref(), Some(&b"HELLO"[..]));
# Ok::<(), Box<dyn std::error::Error>>(())
```

`cx.stop()` ends the run as soon as the script is done, so the deadline can be
generous. `result_take` gives what the script returned, or `None` if it has not
finished.

`microsim::devices` also has a USB host, a node of a CAN bus, a radio, and a
terminal for what firmware built with ch32fun prints through the CH32V003's
debug interface. What the radios of chips send is in `sim.air()`.

## Seeds

A datasheet gives limits, not one value: a chip may take anywhere from 270 µs to
500 µs to start. Microsim chooses a value between them for each chip, which
follows from the simulation's seed. The same seed gives the same run, so a
failure can always be repeated. `Sim::new` has the seed 0.

To find out whether the firmware works on every chip and not only on this one,
run a test with several seeds. `Param::Corner` keeps every value to its limits,
which is where most failures are:

```rust,standalone_crate
use microsim::param::Param;
use microsim::sim::net::Level;
use microsim::sim::{Sim, Time};

# std::env::set_current_dir("../stm32/tests/firmware")?;
let elf = std::fs::read("blink.elf")?;
for seed in 0..10 {
    let mut sim = Sim::with_seed(seed);
    sim.params_set(Param::Corner);
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let u1 =
        microsim::part("STM32C031C6T")?.rails(rails).firmware(&elf)?.build("U1", &mut sim)?;
    let led = u1.pad("PA5")?;
    sim.run_until(Time::from_ms(150))?;
    assert_eq!(sim.nets().level(led), Level::High, "seed {seed}");
}
# Ok::<(), Box<dyn std::error::Error>>(())
```

[Wiring parts](parts.md#parameters) shows how to set one value.
