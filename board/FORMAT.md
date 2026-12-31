Board files: TOML files that describe a board, by its components and what
connects them.

A board file describes a board that exists, such as an Arduino Uno, or a design
of your own, to write tests against. One board can be a component of another, as
an Uno is of a test setup.

A key that the format does not have is an error, so that nothing in a file is
silently ignored.

# A board

```toml
# An excerpt of an Arduino Uno R3. The whole file is in boards.

name = "arduino-uno-r3-sans-usb"

# Optional: the component that takes the firmware given for the board.
[firmware]
component = "ZU4"

# The supplies: each holds the net it is named after at a voltage above another.
[power.5V]
voltage = "5 V"
reference = "GND"

[power.3V3]
voltage = "3.3 V"
reference = "GND"

# The pins of the board, by the names printed on it, each with what it is on.
[pin]
5V = "5V"
3V3 = "3V3"
GND = "GND"
D7 = "ZU4.PD7"
RESET = "RESET"

[component.ZU4]
part = "ATmega328P-PU"
fuse = { CKDIV8 = 1, CKSEL = 0b1111 }
pin = { VCC = "5V", AVCC = "5V", GND = "GND", PB6 = "XTAL1", PB7 = "XTAL2", PC6 = "RESET" }

[component.Y2]
resonator = "16 MHz"
capacitors = "15 pF"
pin = { 1 = "XTAL2", 2 = "GND", 3 = "XTAL1" }

# Not simulated: U3, the ATmega16U2 that is the USB bridge.
```

# A board that uses another

```toml
name = "uno-with-pull-up"

[component.UNO]
board = "arduino-uno-r3-sans-usb"
firmware = "firmware.elf"

[component.R1]
resistor = "10 kohm"
tolerance = "5 %"
pin = { 1 = "UNO.D7", 2 = "UNO.5V" }
```

# Components

A component is under its reference designator, which has no full stop in it.
Exactly one key says what it is:

| Key         | What it is                                                    |
| ----------- | ------------------------------------------------------------- |
| `part`      | a part, by its ordering code, such as `"ATmega328P-PU"`       |
| `board`     | another board, by its name, or by its path if it ends in `.toml` |
| `resistor`  | a resistor, by its resistance                                 |
| `capacitor` | a capacitor, by its capacitance                               |
| `crystal`   | a crystal, or a resonator without capacitors, by its frequency |
| `resonator` | a ceramic resonator with its load capacitors in it, by its frequency |
| `transistor` | a transistor, by its part number, which is `"SSM3J372R"`      |

A resistor, a capacitor and a crystal have the pins `1` and `2`. A resonator has
the pins `1` and `3` at its ends, and `2`, to which its capacitors go. An
SSM3J372R has its gate on the pin `1`, its source on `2` and its drain on `3`. A
value is not zero.

The other keys are optional, but for `capacitors`:

| Key         | For               | What it gives                                   |
| ----------- | ----------------- | ----------------------------------------------- |
| `pin`       | all               | what each pin is on                             |
| `firmware`  | `part`, `board`   | the file with the firmware, ELF or Intel HEX    |
| `contents`  | `part`            | the file with all that a memory holds           |
| `memory`    | `part`            | files with the contents of a chip's memories, by name |
| `fuse`      | `part`            | the fuses that differ from those shipped        |
| `revision`  | `part`            | the silicon revision                            |
| `param`     | `part`            | parameters of the datasheet, by symbol          |
| `tolerance` | `resistor`        | the tolerance, without which it is exact        |
| `capacitors` | `resonator`      | the capacitance from either end to the pin 2    |

A fuse is a number, in the bits as the datasheet writes them. An AVR also takes
its fuse bytes whole, by the names `LOW`, `HIGH` and `EXTENDED`, as avrdude and
Arduino's `boards.txt` have them:

```toml
fuse = { LOW = 0xFF, HIGH = 0xDE, EXTENDED = 0xFD }
```

A byte and a fuse in it, such as `LOW` and `CKSEL`, are refused together.

A parameter is a value, such as `"70 ms"`, or `"minimum"`, `"typical"` or
`"maximum"`. One that is not given follows from the simulation's seed and the
component's reference, which is `UNO.ZU4` for a component inside the board UNO.
So renaming a component changes a run.

# Firmware

The firmware that is given for a board goes to the component that its
`[firmware]` names, in place of any that the board's file gives that component.
A board without `[firmware]` takes none.

A chip that runs its firmware from another component, as an RP2040 does from a
flash, has that component there, with the address at which the chip sees it:

```toml
[firmware]
component = "U2"
address = 0x1000_0000
```

What the firmware does not write there is as in the component's `contents`, or
erased.

Whoever loads a board can also give what a memory of a chip holds, by the chip's
reference and the memory's name, in place of what the file has in `memory`. The
boot ROM of an RP2040 is given so, as its image does not come with Microsim.

# Pins and nets

A pin of a part is named by its number in the package, such as `7`, by its pad,
such as `PB5`, or by its supply, such as `VCC`. The name of a supply stands for
every pin that carries it. A pin that carries several pads is connected whole,
whichever of them names it. A name with a full stop is quoted as a key:
`"P1.3"`. A pin that is given twice, as by its number and by its pad, is an
error.

What a pin is on is a net or another pin:

- A name without a full stop, such as `"SCK"`, is a net of this file. A net
  exists by being named.
- `"U1.PD7"` is pin PD7 of the component U1. Only the first full stop separates,
  so `"U2.P1.3"` is pin P1.3 of U2.
- `"UNO.D7"` is pin D7 of the board UNO, from its `[pin]`. A board's pins have
  no full stop in their names.
- `"UNO.ZU4.PD7"` is a pin of a component inside the board UNO, as if a wire were
  soldered to it.

Nets of two boards with the same name are not connected, not even `GND`. A
board that is a component has to be connected to be on the same ground.

A net with only one connection is an error, as it is most often a misspelt name.
The connections are the pins of components, the board's own `[pin]` and
`[power]`. A pin that is not given is unconnected, and floats.

# Power

`[power.5V]` holds the net `5V` at `voltage` above the net `reference`, as an
ideal source does. Both keys are required, and the voltage is above zero. It
stands for whatever supplies the board, such as USB or a battery, and for a
regulator that is not simulated.

A board that is a component keeps its supplies, so `"UNO.5V"` can power what is
around it. Supplies that form a loop are an error, whatever their voltages, as
where two hold the same net above the same reference.

Whoever loads a board can disable its supplies, to power it in another way: all
of them, with those of the boards inside it, or one by its name. That of a board
inside is named through it, as `UNO.5V`. A name that no supply has is an error.
The nets of a disabled supply are still there, and it does not hold them.

# Allowed findings

A run stops at a finding, such as an input that is read while nothing holds its
level. `[allow]` has the findings that a board has by design, each with the nets
or pins where it may be:

```toml
# The boot ROM reads the flash's data lines while nothing drives them.
[allow]
floating-inputs = ["U1.QSPI_SD0", "U1.QSPI_SD1"]
```

They are still recorded. `floating-inputs` is the only kind there is. A comment
gives the reason.

# Variants

A board's file is used as it is: a file that uses the board gives it firmware
and wires it, and changes nothing else. A board that is simulated in two ways
has two files, such as `arduino-uno-r3` and `arduino-uno-r3-sans-usb`, which
leaves out the USB bridge.

A component of the real board that a file leaves out is named in a comment, with
the reason.

# Files

A path is relative to the file that has it. The library reads no files. It is
given the board file's text, and asks its caller for each file that the text
names. Boards that Microsim has are found by their names. Their files are in
[boards](https://github.com/microsim-project/microsim/tree/main/board/boards), and name no other file.
