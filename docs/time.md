# Time

Everything in a simulation happens at a point on one timeline. Nothing runs
every cycle: each part works out when it next has something to do, and time
skips ahead to the earliest such moment. `core/src/sim` has it all.

## The timeline

`Time` is a `u64` of picoseconds, which covers about 213 days. It is the same
for every chip and device on a board, whatever their clocks. Arithmetic that
would leave the range panics, as an event at a wrapped time would go unnoticed.

The `Sim` owns the timeline, the nets, the devices and the tasks. A frontend
or a test asks it to run to a time. It stops there, at a fault, when a task
asks it to, or when nothing can happen any more: every CPU is blocked and no
event is pending.

## Instants and rounds

What runs at an instant does not change shared state directly. It sees the
nets as they were at the start of the instant, and what it wants changed, such
as a pin it drives, becomes an effect. Once everything due at the instant has
run, the `Sim` applies the effects. Two things at the same instant cannot see
each other's changes, so the order in which they run does not matter, and a
run is deterministic without anyone choosing an order.

Applying effects can change a net that something waits on. That runs at the
same instant, in a new round, and so on until nothing is left: only then does
time move on. Each round is what VHDL calls a delta cycle.

A net that two drivers force to opposite levels at the end of a round is a
short circuit, and stops the run.

A stimulus scheduled from outside for an instant is applied before anything
runs at that instant, so everything sees it.

## Tasks and devices

Behaviour is written as `async` tasks, run by the `Sim`'s own executor on
simulation time. A task waits for a time, a span, a change on a net, or a
signal from another task, through its `TaskCx`. No runtime that reads the wall
clock is involved.

A device is something on the board that keeps state of its own, such as a
chip. The `Sim` polls a device when the time it asked for has come or a net it
watches has changed. A device is `Send`, so that it, and the state it is in,
can move to another thread.

## Clocks belong to chips

The `Sim` knows only time. A clock belongs to the chip it drives, which counts
its edges and turns "at edge n" into a time. When firmware changes the
frequency, the clock records from which edge, and every wait for a later edge
moves with it. The chip's peripherals and its core all count its cycles.
Its edge 0 is when the chip is added to the simulation, which may be after
the simulation has run.

A clock has two frequencies: the actual one, at which its edges come, and the
nominal one. They differ for an RC oscillator and the clocks that come from it,
as the datasheet gives such an oscillator limits rather than one frequency. What
a datasheet allows, such as the fastest clock at a supply voltage, is judged by
the nominal frequency. Once firmware trims the oscillator, as with an AVR's
OSCCAL, it is judged by the actual one.

A chip's peripherals can sit in clock domains under its clock, each behind a
gate, as a clock controller's enable bits or a sleep mode stop them. A domain
runs while its gate and every gate above it are open, on the edges of the
chip's clock. A peripheral counts its own domain's cycles: while the domain is
stopped its count holds and it is not polled, and what woke it in the meantime
waits until the domain runs again. A register access to it sees the domain's
last edge. `core/src/chip/domain.rs` has them.

A domain can instead be an oscillator of its own, such as the crystal that a
UART times its bits from, whose edges need not fall on the chip's. A
peripheral in it counts the oscillator's edges and is polled at those it waits
for, between the chip's edges, so that what it drives changes at their times.
A path with no clock, such as a port's alternate function output, passes such a
change on at its time too, with `pass_on`.
The chip sees its interrupt requests at the chip's next edge. A register access
comes at an edge of the chip, and the peripheral sees it at its own last edge.
A synchroniser's delay between the two clocks is up to the model, where its
datasheet gives one.

A peripheral can start and stop an oscillator, as an RC oscillator runs only
while something needs it. Each start gives the time of its first edge, such as
once the oscillator is ready, and its edges' numbers carry on from where it
stopped. While it is stopped, the count and the waits for cycles of a peripheral
in it hold. The STM8's LSI is one, with its watchdog, auto-wakeup unit and
beeper. A peripheral can also switch an oscillator while it runs, to another
frequency or to the chip's own clock, as a clock generator selects its source.
The count carries on across the switch. The RP2040's `clk_peri` is one, with
its UARTs and SPIs.

## Clocks on nets

A clock on a wire, such as that of an oscillator that several chips share, is
one drive, `Drive::Clock`. It has a frequency, which may be divided, and the
time of its first rising edge, and is high for half of each period. It may be
driven before that edge, and is low until then. Its edges are at
the times that a chip's clock of that frequency has them. They are worked out
where somebody looks, so a clock that nobody looks at costs nothing, however
fast it is and however long it runs. The net's past has one entry for it.

A net that a clock drives has a level and a voltage in each half of the period.
Both are worked out when the clock starts, or when something else on the net
changes, and so is what each input reads. Resistors, thresholds, short circuits
and overcurrents work as with any other drive, and a short circuit in one half
is one from when the clock started.

Whoever looks at such a net has the choice:

- `Nets::wave` and `Nets::reading_wave` give the clock itself, and
  `TaskCx::wave_changed` waits until it starts, stops or becomes another. This
  is for what counts cycles.
- `Nets::level`, `Nets::changes_in` and the like give levels and edges, as for
  any net.
- `TaskCx::changed`, and a device that watches the net, are told of each edge.
  That costs an event for each, as the next edge is put on the timeline for as
  long as someone waits for it. A chip is told of the edges until the first
  that none of its peripherals waits for, and again from the next wait on.

A chip that runs from a clock on one of its pins has its edges at the clock's
rising edges. It asks for the clock as it starts, with
`chip::oscillator::external_clock`. Without one it waits, as on hardware, and
its edge 0 and start-up time count from when the clock comes. A clock that does
not come in the instant of the chip's power is a `NoClock` finding, which a test
of such a board allows. An AVR does this for XTAL1. An oscillator that the
firmware switches on, such as the HSE of an STM32, looks for its clock then. So
does an RP2040 when a clock generator starts to run from GPIN0, GPIN1 or XIN.
Its system clock and its RTC then have the edges on the pin.

A timer that counts a pin that carries a clock need not see its edges either.
`Wave::edges_to` has those that go one way, and says how many there are between
two times and when the n-th comes. An AVR's timers count Tn with it, the
RP2040's PWM its B inputs, and an STM8S's TIM1 ETR, TI1 or TI2. They wake only
for a count that raises an interrupt or changes an output, unless the clock is
too fast for the chip's own, when they have to look at each edge.

A chip puts a clock out the same way. The clock controller drives a net inside
the chip, and the port passes the clock on to the pin, as an STM8S does for
CLK_CCO, the STM32s and PY32s for MCO and the RP2040 for its four clock outputs.
As the clock changes, the output ends the high half it is in and goes on with
the next rising edge of the new one, so no pulse is cut short.

Everything that runs at the instant of an edge sees the level after it.

What two different clocks do to one net is not modelled, and neither is a clock
that drives a supply. The net is at an unknown level, and a model that reads it
stops the run with a fault that names the parts that drive the clocks. Two
clocks that force one net are a short circuit. Every clock is high for exactly
half of its period.

## The air

Radios share the air, `sim::air`, as the pins of a net share a wire. It knows
who sends which bits when, at which frequency, power and modulation, and keeps
all of it, as a net keeps its past. A signal loses 50 dB between two radios,
unless `Sim::air_loss_set` says otherwise, and takes no time to arrive.

What is sent are bits, as they are on the air, and not packets. What a receiver
makes of them is its own affair, and so is how weak a signal it takes and how
much interference it bears.

A sender adds bits once they have been sent. Nobody sees a bit before its end,
and nothing that runs in the same round sees a change, so that it does not
matter which of two radios runs first. A receiver waits for the next change with
`air_changed`, so one that listens to silence costs nothing.

## CPUs run ahead

A CPU executes on its own, ahead of the timeline, until it reaches outside
itself, as with an access to a peripheral. That access has to see the world as
it is at its cycle, so the CPU waits until everything due by then has
happened, then makes the access, and carries on. What the access sets off at
that instant happens before the core next reaches outside itself.

A core that sleeps, or goes round a loop that changes nothing, is blocked:
time skips ahead to whatever wakes it, such as a timer's flag or a change on a
pin.

With more than one CPU, the one furthest behind runs next, up to the time of
the next one. Its last instruction may overshoot that by a few cycles, but
what it does outside itself waits at its own time, so no other CPU sees it
early.

`core/src/chip.rs` does this for every chip, whatever its core.
