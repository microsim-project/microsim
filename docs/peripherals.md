# Peripherals

A peripheral is registers on the bus and, if it does anything over time, an
`async` function. `core/src/peripheral` has the framework, and its
documentation the details.

## Registers and an async function

The registers are a plain struct that implements `Registers`: what a read or
a write does, at the cycle it happens. A bus access has to return within the
access, so this side is synchronous.

What happens over time is one `async` function. It gets a `Cx`, through
which it reaches the registers and waits:

- `cx.written()` for a write to the registers
- `cx.clocks(n)` and `cx.until(cycle)` for cycles of its clock
- `cx.changed(net)` for a change on a net
- `cx.deferred()` for an access that the registers left for it to answer

It drives its pins with `cx.drive`. A USART's transmitter, in outline:

```rust
async fn transmit(cx: &Cx<Regs>) {
    loop {
        while cx.regs(|regs| regs.buffer.is_none()) {
            cx.written().await;
        }
        cx.drive(TXD, Drive::Low);
        cx.clocks(16).await;
        // ...
    }
}
```

`Async` puts the two together into a `Peripheral`, which the chip polls when
something the function waits for has happened. Parts that run side by side,
such as a transmitter and a receiver, are joined with `sim::join`.

A net that changes between two edges of the chip's clock has the function run at
the next edge, where it sees all that has changed by then and what it drives
changes. For what hardware does with no clock, such as a port that passes a
level on to a pin, `Async::between_edges` has it run at once. Such a function
leaves the rest of its work to the edge with `cx.edge()`.

A register that cannot answer within the access defers it, with
`cx.defer()?` in its read or write. The instruction that made the access
waits, as on a bus that stalls, until the function answers:

```rust
async fn serve(cx: Cx<Regs>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(25).await;
        cx.answer(access, Ok(0x1234));
    }
}
```

A bus master, such as a DMA, waits in the same way. Other accesses to the
peripheral, by the core or by bus masters, wait until it has answered. A
deferred access from outside the chip, such as a test's `read`, is a fault. A
function that never answers leaves who asked blocked.

A peripheral that a core runs code from, such as the cache in front of an
external flash, answers `peek` for what a read will give when that is
certain already and the read does nothing else. The core then goes on
without an access, as for memory. Every other read is an access, which costs
a round of the simulation.

A wait is for an event, never for every cycle. A loop of `cx.clocks(1)` is a
simulation that steps every cycle, in disguise.

A peripheral that only has registers, with nothing happening over time,
implements `Peripheral` itself.

## Counters catch up

A counter, such as the AVR's Timer/Counter0, is not counted cycle by cycle.
It records up to which cycle it has counted, and catches up by arithmetic when
its registers are accessed. It can say at which cycle it will next raise a
flag, and its `async` function waits for that cycle. The AVR timers, in
`avr/src/timer.rs`, are the example.

## Interrupts

A peripheral says which interrupts it requests, one bit per vector. A flag
raised at one clock edge requests its interrupt from the next. When the core
enters a handler, the peripheral hears of it, so that it can clear a flag
that the hardware clears then.

## Pins

A pin is a driver on a net. A peripheral sees the nets as they were at the
start of the instant, and what it drives is applied once everything at the
instant has run, as with everything else in the simulation (see
[Time](time.md)).

Off the chip, parts are written the same way. They are `async` tasks
that wait for edges on their input pins and drive their outputs, as a VHDL
process does. `core` has the pins, and `proto` the targets of I²C, SPI and
1-Wire buses. `parts` has gates, decoders and buffers, and the parts,
grouped by what they are for, such as logic chips like the 74HC595 and memories
like the W25Q16JV flash.

A part's `Description` says what a board needs to know of it: its names, its
pins, its supply and its parameters, with what their symbols stand for. It names
the part's datasheet too. A part placed from it is checked against its supply as
a chip is (see [Chips](chips.md)). Without power, its outputs are released and
its tasks end. They begin anew when the power returns, so what the
part held is lost, unless it is a memory that keeps it. Every part has a
description but the passive ones, the oscillator, the SD card and the USB
keyboard. That of a part without a supply, such as a transistor, says so, and
nothing is checked.

A memory is given its contents as a programmer writes them before the part goes
on the board. Without them, it holds what its datasheet says it is shipped with.
If the datasheet does not say, it cannot be built. What a test cannot see at the
pins, such as the bytes that an EEPROM holds later, it reaches by the part's
handle, `part.handle::<at28c16::Eeprom>()`. Each speed grade is a part of its
own, as its ordering code is.

A part can have a second supply. Its other pins may be at that one's levels, as
the UM245R's are at VIO's, or it may be a backup, as the DS3231's battery is,
that the part runs on when VCC is off. Either is wired by its pin.

A datasheet gives a part's timing for a few supply voltages. The part takes that
of the highest one that its supply reaches: at 3.3 V, a 74HC595 has the timing
for 2 V, as the next is for 4.5 V. It is at worst slower than the real part. The
timing is chosen when the part is placed, and a supply that falls below it later
stops the run.

`devices` has what a test bench has, such as a serial port.

## Cores

The CPU cores are interpreters, written here rather than taken from Unicorn or
QEMU. Those translate blocks of guest code into host code, which is fast but
knows nothing of cycles, so peripherals could not be interleaved with the core
at the cycle they act.

A core executes one instruction at a time, and counts the cycles each takes from
the vendor's tables, such as those of the Cortex-M0+ Technical Reference Manual
and the ATmega328P's instruction set summary. An instruction that reaches a
peripheral waits for the simulation to catch up to its cycle (see
[Time](time.md)).

Flash wait states cost time on the STM32F411, with its prefetch and caches, and
on the nRF52840, with its cache. There the core models its fetch unit, in
`arm/src/v7m/cpu/fetch_unit.rs`, and the chip says when its flash answers, and on
the nRF52840 when its RAM does. The other STM32s' flash latency is checked, so
that firmware running the clock too fast for it faults, but code from flash runs
as if it had none.

A Cortex-M's own registers, the NVIC, SysTick and the System Control Block, are
part of the core in `arm`, as they are part of the core on the chip.
