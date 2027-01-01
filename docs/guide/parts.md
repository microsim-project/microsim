# Wiring parts

A board is parts whose pins share nets. `microsim::part` builds any part by its
ordering code, whether it is a chip that runs firmware or a part around it, such
as an `SN74HC595N`. A pin that is not wired is on a net of its own.

This board has an ATmega328P that shifts bytes into a 74HC595, with its clock
from a 16 MHz crystal:

```rust,standalone_crate
use microsim::chip::oscillator::{Pins, crystal_add};
use microsim::sim::net::{Crystal, Drive, Electrical, Level};
use microsim::sim::{Sim, Stop, Time};
use microsim::units::{Capacitance, Frequency};

# std::env::set_current_dir("../parts/tests/firmware")?;
let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 5.0);

// The chip, with the fuses of an Arduino Uno.
let u1 = microsim::part("ATmega328P-PU")?
    .rails(rails)
    .fuse("CKSEL", 0b1111)?
    .fuse("SUT", 0b11)?
    .fuse("CKDIV8", 1)?
    .firmware(&std::fs::read("shift.elf")?)?
    .build("U1", &mut sim)?;

// Its crystal, with a load capacitor of 22 pF on either side.
let xtal = Pins { input: u1.pad("PB6")?, output: u1.pad("PB7")?, ground: rails.gnd };
let crystal = Crystal::new(Frequency::from_mhz(16));
crystal_add(&mut sim.component_build("Y1", None), xtal, crystal, Capacitance::from_pf(22));

// The shift register, on the nets of the chip's pins. SRCLR is active low, and
// so is OE.
let u2 = microsim::part("SN74HC595N")?
    .rails(rails)
    .pad("SER", u1.pad("PB0")?)?
    .pad("SRCLK", u1.pad("PB1")?)?
    .pad("RCLK", u1.pad("PB2")?)?
    .pad("SRCLR", rails.vcc)?
    .pad("OE", rails.gnd)?
    .build("U2", &mut sim)?;

// Inputs are tied to the rails, which need a level for them to read.
let mut supply = sim.component_build("supply", None).on(rails);
let high = supply.driver_add(rails.vcc, Electrical::PLACEHOLDER);
let low = supply.driver_add(rails.gnd, Electrical::PLACEHOLDER);
sim.drive(high, Drive::High);
sim.drive(low, Drive::Low);

// The firmware sleeps for good once it has sent its last byte, 0x80.
assert_eq!(sim.run_until(Time::from_secs(1))?, Stop::Halted);
assert_eq!(sim.nets().level(u2.pad("QH")?), Level::High);
assert_eq!(sim.nets().level(u2.pad("QA")?), Level::Low);
# Ok::<(), Box<dyn std::error::Error>>(())
```

Each step is checked against the part's description, and fails at once: a
pad must be on a pin of the part's package, and a fuse must be one the chip
has.

## Pins

`pad` wires a pin by its pad's name, as firmware has it, such as `"PB5"`. `pin`
wires it by its name in the package, such as `"19"`, as a netlist has it. Both
take a net: one from another part's `pad`, a rail, or a new one from
`Sim::net_add`.

`supply_add` gives the rails a voltage but no logic level. A part whose input is
tied to a rail, as SRCLR and OE are above, needs a driver there as well, or it
reports a floating input. A [board file](boards.md) drives its supplies itself.

## Contents

- `firmware` takes an ELF file. For Intel HEX, give `segments` what
  `microsim::loader::ihex_parse` reads.
- `memory` programs a chip's memory by its name in the description, such as
  `"eeprom"`.
- `contents` is all that a memory chip holds, such as a serial flash.
- `fuse` sets a fuse as a programmer does. An STM32's option bytes are its
  fuses. What is not set is as shipped.

An RP2040 or an RP2350 takes no firmware: it runs its boot ROM, whose image is
its memory `rom`, and the boot ROM loads the firmware from the flash on the
board. The image does not come with Microsim. Raspberry Pi publishes those of
the RP2350 in the releases of [pico-bootrom-rp2350][rp2350-rom], one for each
revision, as `bootrom-combined.bin`. An RP2350 starts with its Cortex-M33, and
with its Hazard3 if the fuse `BOOT_ARCH` is 1. The boot ROM switches to the
other one for a program that needs it.

[rp2350-rom]: https://github.com/raspberrypi/pico-bootrom-rp2350/releases

## Clocks

A crystal is a part of the board, on the nets of the chip's pins, and so are its
load capacitors. The chip's fuses or its firmware decide whether it runs from
the crystal (see [Analog parts](../analog.md)). A clock from outside is one too:
an oscillator on the net of the chip's clock pin.

## Resistors and pull-ups

A resistor goes between two nets, such as the pull-up that an I²C bus needs:

```rust,standalone_crate
use microsim::parts::passive::resistor;
use microsim::sim::net::Level;
use microsim::sim::{Sim, Time};
use microsim::units::Resistance;

let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 3.3);
let sda = sim.net_add("SDA");
let mut r1 = sim.component_build("R1", Some("4k7")).on(rails);
resistor::add(&mut r1, [rails.vcc, sda], Resistance::from_ohms(4_700));

sim.run_until(Time::from_us(1))?;
assert_eq!(sim.nets().level(sda), Level::High);
# Ok::<(), Box<dyn std::error::Error>>(())
```

## Supplies

A part is powered through its supply pins. Each is wired by its name in the
package, as any pin, and `rails` powers those that are left: a supply from the
positive rail and a ground from the ground. A supply or a ground on no net
fails the build, as a chip without power does nothing. A pin for a reference
or a regulator's capacitor may stay open. A chip's drivers are between one
pair of rails, so supplies on different nets are refused, and grounds too. The
exception is a supply that no modelled pad is on, as an RP2040's DVDD or an
STM32's VBAT, if the chip's description says so. A supply that the chip can make
for itself is not on the rails: `rails` leaves an RP2040's DVDD to its
regulator, by wiring it to VREG_VOUT.

The supplies need a voltage, which `Sim::supply_add` holds between the rails it
adds. While a chip runs, each supply is checked against the operating range that
the part's datasheet gives, and its clock against what the datasheet allows at
that voltage. What does not hold is a [finding](findings.md#supplies).

`Sim::source_add` adds a supply that a test can change with `Sim::source_set`,
such as a battery that runs down. A chip whose pads have no supply runs no code
and drives no pin. When the supply returns, the chip starts as at power-on: RAM
and registers are as nothing has written them, the start-up time and the board's
clock count from then, and only flash, EEPROM and fuses are kept. The chip's
cycles go on counting. A supply of its own, such as a battery on an STM32's
VBAT, that stays on meanwhile is a fault, as nothing models what it keeps
running. A chip that lacks only a supply that no modelled pad is on, as an
RP2040 its DVDD, runs on after the finding. So does one whose supply is below
its range but not at 0 V.

## Parameters

A parameter of the datasheet is set by its symbol, as the datasheet writes
it. The STM32C031's start-up time is tRSTTEMPO:

```rust,standalone_crate
use microsim::param::Param;
use microsim::sim::Sim;

let mut sim = Sim::new();
let rails = sim.supply_add("VCC", "GND", 3.3);
microsim::part("STM32C031C6T")?
    .rails(rails)
    // A value measured on hardware.
    .param("tRSTTEMPO", "312 us")?
    // The slowest oscillator that the datasheet allows.
    .param("fHSI48", Param::Minimum)?
    // The typical value of everything else.
    .params(Param::Typical)
    .build("U1", &mut sim)?;
# Ok::<(), Box<dyn std::error::Error>>(())
```

A value of its own has to be within the datasheet's limits, unless
`param_force` sets it. What is not chosen, the simulation chooses: anywhere
between the limits, as its [seed](tests.md#seeds) decides, unless
`Sim::params_set` says otherwise.

What the outputs drive through is such a parameter: `ROL` for one that drives
low and `ROH` for one that drives high. `RPU` is the resistance of a pull-up.

A number that tells one chip from another, such as the DS18B20's serial number,
is a parameter as well, set by its hexadecimal digits:
`.param("serial", "00000A1B2C3D")?`. Unless it is set, it follows from the
seed and the part's reference, whatever is chosen for the other parameters.

## Silicon revisions

A chip's errata differ between its silicon revisions. A part is of the revision
that its description is of, usually the latest, unless `.revision("Y")?` chooses
another that the description lists. The STM32G071's lists B, Y and X. The model
then has the errata of that revision, and DBG_IDCODE reads as it. The ATtiny85's
lists B, which has no BODS, and C.

The RP2040's lists B0, B1 and B2, and the RP2350's A2, A3 and A4. Each has another version of the boot ROM, so
that without `.revision` the chip is of the one that its boot ROM is of.

## Finding a part

`microsim::registry` lists every part of the enabled families. A name that is
not a part, such as `ATmega328P` without its package, is an error that lists the
parts close to it.
