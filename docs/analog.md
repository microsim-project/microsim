# Analog parts

A digital part does something by itself, so its model is a task that waits on
its pins. An analog part does not: what a resistor does follows from the whole
network it is in. So an analog part is data. It says what it is and which nets
it is on, as an `Element`, and whoever understands the network works out what
that does.

## Elements

The elements are resistors and capacitors. They are a closed `enum`, so that
code that reads a circuit has to say what it does with each kind. Their values
are a `Resistance` and a `Capacitance`, exact as a datasheet gives them.

`Builder::add_element` puts one on its nets, for the component that is being
built. `Nets::elements_on` lists those on a net, so that a model can look at
the circuit on its pins. `microsim-parts` has a resistor and a capacitor to
place on a board.

## What is solved

- A resistor from one of its component's rails to another net pulls that net,
  as a driver that pulls does. The net is at the voltage of the divider that
  its drivers and resistors form.
- An element between its component's rails, or with every terminal on one net,
  changes no voltage.

Any other element is unsolved. That includes a resistor between two signals
and a capacitor on a signal.

## What is not solved

An unsolved element can be placed, and stops nothing by itself. The signals it
is on are at an unknown level and have no voltage, whatever drives them. When
a model uses such a level, the run stops with a fault that names the net and
the parts:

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
