# Architecture

This document records the main design decisions and the reasons for them. It is
a starting point, not a specification. Change it as the code teaches us things.

## Overview

```
┌────────────────────────────────────────────────────────┐
│ Frontends: Python (PyO3) · GDB stub · VCD · CLI · WASM │
├────────────────────────────────────────────────────────┤
│ Scheduler: one global timeline + event queue           │
│ ↕ external participants (plant models, later SPICE)    │
├──────────────┬───────────────────────┬─────────────────┤
│ CPU cores    │ Bus / memory map      │ Pins & nets     │
│ ARMv6-M      │ RAM, flash (+ waits)  │ digital (v1)    │
│ ARMv7(E)-M   │ peripheral dispatch   │ analog (later)  │
│ ARMv8-M      │                       │                 │
│ AVR, RV32    │                       │                 │
├──────────────┴───────────────────────┴─────────────────┤
│ Peripherals: behaviour (hand-written)                  │
│ Registers: generated from SVD / stm32-data             │
└────────────────────────────────────────────────────────┘
```

## Decision 1: Write our own CPU cores

We write the instruction interpreters ourselves instead of building on Unicorn
or QEMU.

**Why:** Unicorn and QEMU translate whole blocks of guest code into host code.
That's fast, but it has no notion of cycles and can't interleave the CPU with
peripherals at cycle granularity. Hooking every memory access to get that
control makes them slow. They also don't help with AVR or the RP2040's PIO.

**How we stay correct:** we use Unicorn as a test oracle. Random and directed
instruction sequences run on both emulators, and register and memory state are
compared after each instruction.

**Start with ARMv6-M.** It has a small instruction set, simple and
well-documented timing, and it unlocks the RP2040 as well as the STM32C0 and
G0.

## Decision 2: Time is the backbone

- **One global time**, stored as a `u64` (picoseconds, or ticks of a base
  clock). No wall-clock time anywhere in the core.
- **Event-driven, not tick-driven.** Peripherals do not run every cycle. Each
  one works out its state lazily when it is accessed, and schedules its next
  interesting moment (overflow, byte done, conversion complete) on a priority
  queue.
- **The CPU runs until the next event**, the event is handled, and the CPU
  continues. Sleep and WFI skip straight to the next event.
- **Explicit clock tree.** RCC derives every peripheral clock. Changing a
  prescaler or PLL reschedules everything downstream.
- **Deterministic ordering.** Events at the same timestamp run in a defined
  order (FIFO by scheduling order to start with). If a model needs to see
  values only after everything else at that instant has updated, add delta
  cycles, as VHDL and SystemC do.
- **Anything can ask to run until time `t` and be woken at time `t`.** External
  participants (test scripts, plant models, later SPICE) plug into the timeline
  this way.

## Decision 3: Cores report their cost, the bus reports wait states

```rust
trait Cpu {
    /// Execute one instruction and return how many core cycles it took.
    fn step(&mut self, bus: &mut impl Bus) -> Cycles;
    fn raise_irq(&mut self, line: u16);
}

trait Bus {
    fn read(&mut self, addr: u32, size: Size) -> (u32, WaitStates);
    fn write(&mut self, addr: u32, size: Size, val: u32) -> WaitStates;
}
```

- Instruction timing starts from the cycle tables in ARM's Technical Reference
  Manuals.
- Memory-system timing (flash wait states, prefetch and accelerators, bus
  contention, DMA) belongs to the bus, so it can be refined later without
  touching the cores.
- Use generics, not `dyn`, in the hot loop.
- Exact timing on real chips is not fully documented and has to be measured on
  hardware. Keep a set of timing test programs that can run on both hardware
  and the emulator.

## Decision 4: Generate registers, hand-write behaviour

- `build.rs` generates register blocks from SVD files (`svd-parser`):
  addresses, reset values, writable masks, read-only fields, and fields that
  clear when 1 is written.
- Use patched SVDs from **stm32-rs**. The vendor SVD files contain errors.
- Use **stm32-data** to group peripherals by IP version. ST reuses the same
  USART, I2C or GPIO design across many families, so one model (for example
  `UsartV2`) covers many chips.
- **Unmodelled peripherals** default to behaving like plain memory and log
  every access. Firmware keeps running, and the log shows what to implement
  next.

## Decision 5: Registers are synchronous, behaviour can be async

A CPU read of a register must return within that bus access, so registers are
plain synchronous state. Behaviour over time (shifting out a byte, running a
conversion sequence, an I2C transaction) can be written as an `async` process
that waits on events:

```rust
async fn usart_tx(p: Periph<UsartRegs>) {
    loop {
        let byte = p.wait_write(TDR).await as u8;
        p.with(|r| r.isr.set_txe(false));

        let bit = p.clock_domain().period() * p.with(|r| r.brr) as u64;
        p.pin(TX).set(false);                 // start bit
        p.delay(bit).await;
        for i in 0..8 {
            p.pin(TX).set(byte >> i & 1 != 0);
            p.delay(bit).await;
        }
        p.pin(TX).set(true);                  // stop bit
        p.with(|r| r.isr.set_txe(true));
        p.irq_if(|r| r.cr1.txeie());
        p.delay(bit).await;
        p.with(|r| r.isr.set_tc(true));
    }
}
```

Rules:

- **Our own single-threaded executor**, driven by simulation time. No tokio or
  anything else that uses the wall clock.
- `delay(t)` schedules a wake-up in the event queue. `wait_write(reg)` wakes
  the task when the bus writes that register.
- **Wait on events, not on every clock tick.** A `clock(1).await` loop is
  tick-driven simulation in disguise.
- **Never hold a `RefCell` borrow across `.await`.** Set clippy's
  `await_holding_refcell_ref` lint to deny.

Use async for:

- external device models
- test scripts
- peripherals that run sequences over time: USART, I2C/SPI engines, ADC
  sequences, DMA, flash program and erase

Keep plain synchronous, event-scheduled code for:

- the CPU core and the bus
- fast counters such as timers and SysTick, which compute "overflow at time T"
  and schedule that one event

## Decision 6: Pins and nets are their own layer

- GPIO, the alternate-function mux and the pads drive **nets**.
- External models connect to nets, not to peripherals. This covers other MCUs,
  I2C and SPI devices, plant models, and later SPICE nodes.
- The net value type is an enum or trait so that analog can be added later. In
  v1 it carries a digital level with drive strength.
- VCD output records net changes, so waveforms come almost for free.

## Decision 7: Digital-only first, with analog seams

v1 does not simulate analog, but it keeps these interfaces so that adding
analog later doesn't require restructuring:

1. **ADC sampling goes through an interface**, `AnalogSource::voltage(pin, t)`,
   evaluated at the exact sample time. In v1 a test or a fixed value supplies
   it.
2. **Analog outputs are timestamped events.** PWM edges and DAC writes are
   events on pins, not side effects that disappear.
3. **Any participant can drive the scheduler** with "run until `t`" and "wake
   me at `t`" (Decision 2).
4. **Nets can carry a voltage later** (Decision 6).

Then grow analog in steps:

1. **Behavioural plant models in Rust.** For example, an averaged buck-boost
   converter that reads PWM duty, integrates inductor current and output
   voltage, and reports the voltage to the ADC. These are fast and
   deterministic, and enough to test control loops.
2. **ngspice co-simulation** (shared-library mode). The emulator runs up to the
   next event that matters to the analog side (PWM edge, ADC sample, DAC
   write). ngspice advances to the same time and returns node voltages.

Long settling tests on switching converters are slow at full detail. Use
averaged models for those, and the switching-level SPICE model for short tests
of ripple and transients.

## Crate layout (proposal)

```
crates/
  core/       scheduler, time, executor, nets, traits (no I/O)
  arm/        ARMv6-M / v7-M / v8-M cores, NVIC, SysTick, MPU
  avr/        later
  riscv/      later
  regs/       SVD / stm32-data → generated register blocks
  stm32/      STM32 peripheral models, grouped by IP version
  rp/         RP2040 / RP2350 peripherals
  models/     external devices and plant models
  logic/      digital logic as async processes on pins: gates, flip-flops, 74xx parts
  spice/      ngspice bridge (later)
  gdb/        GDB server (gdbstub)
  vcd/        waveform output
  py/         Python bindings (PyO3) and test API
  cli/        `microsim run firmware.elf`
tests/
  isa-diff/            differential tests against Unicorn
  timing/              programs that run on both hardware and the emulator
```

## Open questions

- Unit of time: picoseconds in a `u64`, or ticks of a per-machine base clock?
- Board description format: YAML, Rust code, or both?
- How the Python test API works with the Rust executor (asyncio integration).
- Snapshot and restore format, which is needed for replay and fast test setup.
- How much of the RCC and power model is needed before sleep modes are useful.
