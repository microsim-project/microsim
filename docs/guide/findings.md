# Faults and findings

A run that goes wrong stops with an error, at the instant that it goes wrong. It
is either a fault, which the simulation cannot get past, or a finding, which a
test can allow.

## Faults

The simulation refuses to guess. A `Fault` stops the run and says why:

- A register the description has but no model implements faults with the
  peripheral's and the register's names: "TIM3: CR1 is not modelled yet".
- A setting a model does not cover, such as a timer's PWM mode or the
  Cortex-M0+'s deep sleep, faults naming the setting, and its peripheral if it
  has one.
- An access to an address with nothing there faults with the address.
- What the architecture leaves UNPREDICTABLE faults, rather than taking one
  chip's behaviour.
- Every fault names the component it happened in first, as in "IC3 (PCF8574):
  …", and a fault in a peripheral names the peripheral next.
- A short circuit names the net and the components that force it high and low.
  A simulation that does not settle names the components that keep waking each
  other.

Something that is "not modelled yet" is a gap in Microsim and says nothing about
the firmware. [Supported hardware](../hardware.md) lists the larger ones.

## Findings

A finding is softer than a fault: something that works by luck on hardware, if
at all, such as reading an input that nothing drives, or a setup time violated
at a flip-flop. It stops the run as a fault does, unless the test allows it.
Here a chip runs at 16 MHz from 3.3 V, which its datasheet does not allow:

```rust,standalone_crate
# use microsim::chip::oscillator::{Pins, crystal_add};
# use microsim::sim::net::Crystal;
# use microsim::units::{Capacitance, Frequency};
use microsim::FindingKind;
use microsim::sim::{Sim, Time};

# std::env::set_current_dir("../avr/tests/firmware")?;
# fn board(sim: &mut Sim, volts: f64) -> Result<(), Box<dyn std::error::Error>> {
#     let rails = sim.supply_add("VCC", "GND", volts);
#     let u1 = microsim::part("ATmega328P-PU")?
#         .rails(rails)
#         .fuse("LOW", 0xFF)?
#         .firmware(&std::fs::read("blink-sleep.elf")?)?
#         .build("U1", sim)?;
#     let xtal = Pins { input: u1.pad("PB6")?, output: u1.pad("PB7")?, ground: rails.gnd };
#     let crystal = Crystal::new(Frequency::from_mhz(16));
#     crystal_add(&mut sim.component_build("Y1", None), xtal, crystal, Capacitance::from_pf(22));
#     Ok(())
# }
// `board` places an ATmega328P with a 16 MHz crystal on a supply.
let mut sim = Sim::new();
board(&mut sim, 3.3)?;
let error = sim.run_until(Time::from_secs(1)).unwrap_err();
assert!(error.to_string().contains("was faster than the supply allows"), "{error}");

// The board is what it is: allow it.
let mut sim = Sim::new();
board(&mut sim, 3.3)?;
sim.allow(FindingKind::SpeedGrade);
sim.run_until(Time::from_secs(1))?;
assert!(sim.findings().iter().all(|finding| finding.kind == FindingKind::SpeedGrade));
# Ok::<(), Box<dyn std::error::Error>>(())
```

`Sim::allow` lets every finding of a kind pass, and `Sim::allow_on` only those
on one net, such as a data line that floats while its bus is idle. Prefer the
second where there is a net, as it hides less. Allowed findings are still
recorded, in `Sim::findings`.

A finding names what noticed it, such as the pin `CP`, the component, the net
and the time. `FindingKind` lists the kinds. The common ones are:

| Kind | What happened |
|---|---|
| `FloatingInput` | an input was read that nothing drives: a pull-up is missing, or a pin is not wired |
| `UnknownInput` | an input was read whose level nobody can know |
| `SetupTime`, `HoldTime`, `PulseDuration`, `ClockFrequency` | a signal was too fast for the part that it goes to |
| `Contention` | two outputs drove one net |
| `Overcurrent` | an output carried more current than its absolute maximum |
| `UnwrittenMemory` | the firmware used RAM that it had not written |
| `Busy` | the firmware gave a peripheral new work before the last was done |
| `Erratum` | the firmware or the board did what a chip's errata sheet warns of |
| `Reception` | a radio received a signal that it gets only by luck |
| `Undocumented` | the firmware did what the datasheet does not define, but a chip was seen to do something sensible |

## Supplies

These are about the supply of a chip or a part, at the start or whenever it
happens:

| Kind | What happened |
|---|---|
| `Unpowered` | a supply was at 0 V |
| `UnknownVoltage` | nobody knows the voltage of a supply, as nothing holds one |
| `SupplyRange` | a supply was outside the operating range of the datasheet |
| `SpeedGrade` | the clock was faster than the datasheet allows at the supply's voltage, while the chip was neither held in reset nor in a sleep mode that stops the clock |

A test that switches a supply off allows `Unpowered` on that net. A chip without
power does nothing, whether or not the finding is allowed: see [Wiring
parts](parts.md#supplies).
