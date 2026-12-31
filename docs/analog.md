# Analog parts

A digital part does something by itself, so its model is a task that waits on
its pins. An analog part does not: what a resistor does follows from the whole
network it is in. So an analog part is data. It says what it is and which nets
it is on, as an `Element`, and whoever understands the network works out what
that does.

## Elements

The elements are resistors, capacitors and crystals. They are a closed `enum`,
so that code that reads a circuit has to say what it does with each kind. Their
values are exact, as a datasheet gives them: a `Resistance`, a `Capacitance`,
and for a crystal a `Frequency` and whatever else its datasheet has.

`Builder::element_add` puts one on its nets, for the component that is being
built. `Nets::elements_on` lists those on a net, so that a model can look at
the circuit on its pins. `microsim-parts` has a resistor, a capacitor and a
crystal to place on a board. A board can read its resistors from a netlist: see
`Catalogue::resistors_read` in `microsim-board`.

## What is solved

- A resistor from one of its component's rails to another net pulls that net,
  as a driver that pulls does. The net is at the voltage of the divider that
  its drivers and resistors form.
- Any other resistor connects its two nets. The nets that such resistors join
  are solved together whenever a driver on one of them changes: a series
  resistor, a divider that brings a signal down to a lower supply, or an R-2R
  ladder. The currents count too, so an output that carries too much through a
  resistor is found.
- An element between its component's rails, or with every terminal on one net,
  changes no voltage.

Any other element is unsolved: a capacitor on a signal, and every crystal.

### Outputs

An output connects its net to one of its rails through a resistance too, as
VOL and VOH at their currents give it. The resistance is that of the
datasheet's highest supply that the part's own reaches, and changes with it.
Where the datasheet has a typical voltage beside the limit, a part's output is
between the two, as its other parameters are. Where it has only the limit, an
output is as weak as that allows, unless a test sets what it measured. A real
one is likely stronger, so one that carries slightly too much current may not be
found.

An analog output, such as that of a DAC or of a voltage reference, drives a
voltage of its own above its GND: `Drive::Voltage`. It has a resistance and a
largest current like any other, and lets go with `Drive::HighZ`. It drives one
voltage after another, not a slope between them.

### Levels

Beside its voltage a net has a level, for models that do not read by voltage. A
net that a driver forces is at that driver's level, whatever resistors connect
to it. Any other takes the level of what pulls it, through resistors too. If it
is pulled both ways, as by a pull-up and by a low output behind a series
resistor, its level is unknown, and only its voltage says how an input with
thresholds reads it. So it is on a net that an analog output drives.

### Limits

- A net that is held, as a supply is, does not move, however much current a
  resistor draws from it.
- A resistor between two held nets does nothing. A supply behind one, as of a
  filter, is not connected by it.
- Resistors between circuits that share no ground leave a net unknown where
  outputs on both sides drive it.
- Where a driver drives a net to an unknown level, the voltages of all nets that
  resistors join to it are unknown.

## What is not solved

An unsolved element can be placed, and stops nothing by itself. The signals it
is on, and those that resistors join to them, are at an unknown level and have
no voltage, whatever drives them. When a model uses such a level, the run stops
with a fault that names the net and the parts:

```text
U2: a pin read NET at 1 µs, whose voltage depends on C1 (100nF): that is not
modelled yet
```

Allowing findings of the kind `UnknownInput` does not let this pass. That is
for what a board leaves unknown, not for what the simulation cannot work out.

This is strict. An output that drives an unsolved element reads back as
unknown too, even where the element is too weak to matter. A task that waits
for an edge on such a net waits for ever, as on any net at an unknown level.

A net with a source on it, or that a component or driver has as a rail, is
taken to be held. Elements on it, such as a decoupling capacitor, change
nothing there.

## Crystals

A crystal is passive: it drives nothing, and oscillates only with an
amplifier. That is in the chip, so the chip's oscillator looks for the crystal
and works out the clock from what it says of itself. There is no logic level on
a crystal's pins that a [clock on a net](time.md#clocks-on-nets) could stand
for.

`chip::oscillator::crystal_circuit` in `microsim-core` finds the crystal. It
knows the usual circuit:

- one crystal or ceramic resonator between the input and the output
- a capacitor or several from either end of it to ground, or none
- a feedback resistor across it, or none
- a resistor between the output and the crystal, or none

Anything else on those nets is refused by name: a crystal that is on one pin
only, a second one, any other element, and a part that drives or pulls one of
the nets. Inputs that only listen are fine.

A crystal needs its load capacitors, unless the chip has them inside. Where the
datasheet asks for one that is not on the board, starting the oscillator is a
finding of the kind `LoadCapacitor`, on the pin at that end. Many a board runs
without, but not reliably or not at the right frequency, so a test of one allows
the finding. An MSP430G2553 has the capacitors inside. So has an AVR's
low-frequency crystal oscillator, for a crystal with a load capacitance of up to
6 pF. How large the capacitors are is not checked.
`chip::oscillator::crystal_add` places a crystal together with its capacitors.

An STM8S runs its HSE from the crystal on OSCIN and OSCOUT, and an RP2040 its
XOSC from the one on XIN and XOUT. The chip looks for the crystal when the
firmware starts the oscillator, and faults over a circuit that it does not know,
or a crystal outside its datasheet's range, naming the part. An STM8S whose OPT4
has EXTCLK set runs its HSE from a clock on OSCIN instead, as the STM32s below
do. An RP2040 takes a clock on XIN in place of the crystal, with XOUT left open.
While the firmware leaves the XOSC disabled, the clock is there at once and may
have up to 50 MHz. With the XOSC enabled, it has to be one that a crystal could
give, and STABLE is set after the start-up delay.

An MSP430G2553 runs LFXT1 from the one on XIN and XOUT. LFXT1 is on from
power-on, so the chip looks for the crystal then, and again whenever LFXT1 gets
its pins back or is switched on. A missing crystal is no fault of the
simulation: LFXT1OF says so to the firmware, as on hardware. The crystal has to
give its start-up time, for which the datasheet has no value.

An AVR whose CKSEL fuses select a crystal oscillator needs the crystal before it
executes anything. It looks for the crystal between XTAL1 and XTAL2 as the
simulation starts, so the parts may be placed in any order. Without one, every
run stops with a fault that names CKSEL. `Standalone::start` starts the chip
without running it, for a test that has to know the clock first. On the
ATmega16U2 and ATmega32U4, firmware may start the oscillator later through
CLKSEL0, and on some ATtinys through CLKCR, CLKSR or CLKCSR. The chip looks
then. The start-up time counts the crystal's cycles from power-on: one that the
crystal gives is not added.

Where the CKSEL fuses or those registers select an external clock, the AVR runs
from the [clock on the net](time.md#clocks-on-nets) of XTAL1, at its frequency
and its edges. `clock::oscillator` of `microsim-parts` is a part that drives one. A
clock too fast for the chip is a fault, and one whose levels are not sure to
reach XTAL1's thresholds a finding. While the chip runs from it, the clock may
change by up to 2 %. More than that, or a stop, the datasheets leave undefined,
which is a fault. During a reset it may change in any way or stop, and the chip
then waits for it.

A W65C51N runs its baud rate generator from the one on XTLI and XTLO, while the
CPU beside it runs from PHI2. It looks for the crystal as the simulation starts
too. The single-board computer of `wdc/boards/sbc` has the crystal on it. On a
board without one, it runs from a clock on XTLI, with XTLO left open. The CPU
would run on without either, so that is a fault and not a wait.

The STM32s and the PY32s look for the crystals of their HSE and LSE when the
firmware sets HSEON or LSEON, and fault as an STM8S does. The crystal's own
start-up time counts, or else the datasheet's typical one. The pins are GPIO
pins until then, and again once the oscillator stops. While it runs, a change of
their setup is a fault, and so is starting it while the port drives or pulls
one. In the smaller packages of an STM32C031 the HSE and the LSE share their
pins, so the crystal's frequency decides which of them starts.

With HSEBYP set, their HSE runs from a clock on OSC_IN in place of a crystal,
and OSC_OUT stays a GPIO pin. The clock has to be there when the firmware sets
HSEON, and may not stop or change until it clears it. HSERDY rises with the
clock's next edge. As the system clock, it gives the chip its edges and not only
its frequency.
