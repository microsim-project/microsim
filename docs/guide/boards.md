# Boards from files

A board can come from a file in place of code: a board that comes with Microsim,
a board file of your own, or a netlist from KiCad.

## A board that comes with Microsim

`microsim::board::boards` has the Arduino Uno R3, the NUCLEO-G071RB, the
Raspberry Pi Pico and the XIAO nRF52840. The end of each board's file lists what
it leaves out. A board takes firmware as its chip does, and its pins have the
names printed on it:

```rust,standalone_crate
use microsim::board::boards;
use microsim::sim::net::Level;
use microsim::sim::{Sim, Time};

# std::env::set_current_dir("../avr/tests/firmware")?;
let mut sim = Sim::new();
let uno = microsim::load(boards::ARDUINO_UNO_R3_SANS_USB)?
    .firmware(std::fs::read("blink-sleep.elf")?)
    .build(&mut sim)?;
let led = uno.net("D13").expect("the Uno has the pin");

// This firmware toggles the LED every second.
sim.run_until(Time::from_ms(500))?;
assert_eq!(sim.nets().level(led), Level::Low);
sim.run_until(Time::from_ms(1500))?;
assert_eq!(sim.nets().level(led), Level::High);
# Ok::<(), Box<dyn std::error::Error>>(())
```

The board has its resonator, its supplies and its fuses, so there is nothing
else to wire. The firmware starts at address 0, as there is no boot loader.
`uno.part("ZU4")` is the chip itself, by its reference in Arduino's schematic.

## A board file

A board file is a TOML file that lists the components and what each pin is on. A
board can be a component of another, so this one adds a shift register to an
Uno, in `shift.toml`:

```toml
name = "uno-with-shift-register"

[component.UNO]
board = "arduino-uno-r3-sans-usb"
firmware = "shift.elf"

[component.U1]
part = "SN74HC595N"

[component.U1.pin]
VCC = "UNO.5V"
GND = "UNO.GND"
SER = "UNO.D8"
SRCLK = "UNO.D9"
RCLK = "UNO.D10"
SRCLR = "UNO.5V"
OE = "UNO.GND"
```

The library reads no files, so the test reads the board file, and says how to
read those that it names:

```rust,standalone_crate
use microsim::sim::net::Level;
use microsim::sim::{Sim, Stop, Time};

# std::env::set_current_dir("../parts/tests/firmware")?;
# let guide = include_str!("../../docs/guide/boards.md");
# let toml = guide.split("```toml\n").nth(1).unwrap().split("```").next().unwrap();
# /*
let toml = std::fs::read_to_string("shift.toml")?;
# */
let mut sim = Sim::new();
let board = microsim::load(&toml)?
    .files(|path| std::fs::read(path).map_err(|error| error.to_string()))
    .build(&mut sim)?;

assert_eq!(sim.run_until(Time::from_secs(1))?, Stop::Halted);
let qh = board.net("U1.QH").expect("the board has the pin");
assert_eq!(sim.nets().level(qh), Level::High);
# Ok::<(), Box<dyn std::error::Error>>(())
```

`Board::net` finds a net by a pin of the board, such as `"D13"`, or of a
component, such as `"U1.QH"` or `"UNO.ZU4.PB5"`.

A key that the format does not have is an error, and so is a net with only one
connection, as it is most often a misspelt name. [Board file
format](../board-format.md) has every key.

## A netlist from KiCad

A netlist says which components a board has and what connects them, but not
what they do. A catalogue does: which part of Microsim each value stands for.
`catalogue::standard` has every part in `microsim-parts` that has a package.

```rust,standalone_crate
use microsim::board::{Builder, catalogue, netlist};
use microsim::sim::Sim;

// As KiCad exports it, here with one gate and an LED.
let netlist = netlist::kicad_read(
    "(export (version D)
       (components (comp (ref U1) (value 74LS00)) (comp (ref D1) (value RED)))
       (nets
         (net (code 1) (name VCC) (node (ref U1) (pin 14)))
         (net (code 2) (name GND) (node (ref U1) (pin 7)) (node (ref D1) (pin 1)))
         (net (code 3) (name /Y) (node (ref U1) (pin 3)) (node (ref D1) (pin 2)))))",
)?;
let catalogue = catalogue::standard();
let mut sim = Sim::new();
let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
    .volts(5.0)
    .leave_out("D1", "an LED: the test reads its net")
    .build(&mut sim)?;
assert_eq!(board.net("/Y"), board.pin("D1", "2"));
# Ok::<(), Box<dyn std::error::Error>>(())
```

Nothing is left out in silence: a component whose value the catalogue does not
know is an error until it is placed with `Builder::place` or left out with a
reason. The nets of a component that is left out are still there, for the test
to drive and to read.

`Catalogue::insert` adds a part under a value of your own, and
`Catalogue::resistors_read` takes the resistors from the netlist by their
values.
