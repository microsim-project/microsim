//! What every peripheral of an LPC has in common on the bus.
//!
//! A peripheral is at a Secure address and at a Non-secure one (UM11126 rev 2.8
//! section 2.1.3), and has a clock that SYSCON turns on. An access while it is
//! off is a fault, as the manual does not say what one does. So is one while
//! SYSCON holds the peripheral in reset, which the chip sees to. The secure AHB
//! controller may refuse an access before that, by its rules in
//! [`crate::security`].

use std::collections::BTreeMap;
use std::task::Waker;

use microsim_core::chip::oscillator::Unrecognised;
use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Signal, Size, WaitFor, WaitRequest,
};
use microsim_core::{ComponentId, PeripheralFault};
use microsim_desc::Chip;

use crate::power::{LowPower, Mode};
use crate::syscon::Gate;
use crate::{SECURE, Shared, security};

/// The names of a peripheral's registers, for the faults it raises. The chip
/// names the peripheral.
#[derive(Clone, Debug)]
pub(crate) struct Names {
    base: u32,
    /// By address.
    registers: BTreeMap<u32, String>,
}

impl Names {
    pub fn new(base: u32, registers: BTreeMap<u32, String>) -> Names {
        Names { base, registers }
    }

    /// The fault for an access at `addr` that has no model, naming the register
    /// there. Those of less than a word, such as the GPIO's byte pin registers,
    /// are looked for first.
    fn no_model(&self, addr: u32) -> PeripheralFault {
        let addr = addr & !SECURE;
        let register = self.registers.get(&addr).or_else(|| self.registers.get(&(addr & !3)));
        PeripheralFault::NoModel { register: register.cloned(), offset: addr - self.base }
    }
}

/// A register that a model implements. The peripheral's description has to have
/// it, checked, at the same offset.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Modelled {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the description
    /// defines. None where the model decides it, such as for one that differs
    /// from chip to chip.
    pub reset: Option<u32>,
}

/// Check that the description of the peripheral `name` of `chip` has each of a
/// model's `registers` as the model has it, and checked against the manual.
pub(crate) fn check(chip: &Chip, name: &str, registers: &[Modelled]) -> Result<(), String> {
    let peripheral = chip.peripheral(name).ok_or_else(|| format!("it has no {name}"))?;
    if !peripheral.checked {
        return Err(format!("{name} has a model, but its description is not checked"));
    }
    let base = peripheral.base.ok_or_else(|| format!("its {name} has no base"))?;
    for modelled in registers {
        let register = modelled.name;
        let described = peripheral.registers.iter().find(|other| other.name == register);
        let described = described
            .ok_or_else(|| format!("{name} has no {register}, which its model implements"))?;
        if !described.checked {
            return Err(format!("{name}.{register} has a model, but is not checked"));
        }
        let offset = described.address - base;
        if offset != modelled.offset {
            return Err(format!(
                "{name}.{register} is at offset {offset:#x}, but its model has it at {:#x}",
                modelled.offset
            ));
        }
        let reset = described.reset;
        if let Some(value) = modelled.reset
            && (value ^ reset.value) & reset.defined != 0
        {
            return Err(format!(
                "{name}.{register} resets to {:#010x}, but its model to {value:#010x}",
                reset.value
            ));
        }
    }
    Ok(())
}

/// The same for the registers of several `tables`.
pub(crate) fn check_all(chip: &Chip, name: &str, tables: &[&[Modelled]]) -> Result<(), String> {
    tables.iter().try_for_each(|registers| check(chip, name, registers))
}

/// Why a block of registers refuses an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The register has no model, or there is none at the offset.
    NoModel,
    /// The access asks for something of the peripheral that has no model.
    Unmodelled(&'static str),
    /// The hardware answers the access with a bus error.
    BusError,
    /// The component `part` of the board is `what`, which the peripheral cannot
    /// work with. See [`PeripheralFault::Circuit`].
    Circuit { part: ComponentId, what: &'static str },
}

impl From<Unrecognised> for Refused {
    fn from(Unrecognised { component, why }: Unrecognised) -> Refused {
        Refused::Circuit { part: component, what: why.what() }
    }
}

/// The model of a peripheral's registers, by their offsets, as [`Bus`] shows
/// them to it.
pub(crate) trait Block: Send + 'static {
    /// Read the word at `offset`, a multiple of 4.
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused>;

    /// Write the word at `offset`, a multiple of 4.
    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused>;

    /// Read less than a word. The manual does not say what that does, but of a
    /// few registers.
    fn narrow_read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Refused> {
        Err(Refused::Unmodelled("a read of less than a word"))
    }

    /// Write less than a word. See [`Block::narrow_read`].
    fn narrow_write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        Err(Refused::Unmodelled("a write of less than a word"))
    }

    /// Return to the state after a reset of the chip, as after `cause`.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx);

    /// Return to the state after reset, as SYSCON holds the peripheral in
    /// reset.
    ///
    /// Or say what about that has no model.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str>;

    /// The core asks for a reset. Whether the peripheral sees to it. See
    /// [`Peripheral::reset_requested`].
    fn reset_requested(&mut self, _cx: &mut BusCx) -> bool {
        false
    }

    /// Another peripheral tells it something. See [`Peripheral::signal`].
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), Refused> {
        Err(Refused::Unmodelled("a signal from another peripheral"))
    }

    /// CPU0 has gone into deep-sleep mode. See [`Peripheral::sleep`].
    fn sleep(&mut self, _: LowPower, _cx: &mut BusCx) -> Result<(), Refused> {
        Ok(())
    }

    /// CPU0 has gone into deep power-down mode, which the chip leaves by a
    /// reset.
    fn power_down(&mut self, _: LowPower, _cx: &mut BusCx) -> Result<(), Refused> {
        Ok(())
    }

    /// The chip wakes from deep-sleep mode.
    fn wake(&mut self, _cx: &mut BusCx) -> Result<(), Refused> {
        Ok(())
    }

    /// Do whatever is due at `cx.cycle`. See [`Peripheral::poll`].
    fn poll(&mut self, _cx: &mut BusCx) {}

    /// What to poll the peripheral for next, but for changes of what the
    /// peripherals share. Asked after each poll.
    fn waits(&self, _cx: &BusCx) -> Vec<WaitFor> {
        Vec::new()
    }

    /// The interrupts requested at the clock edge `cycle`. See
    /// [`Peripheral::interrupts`].
    fn interrupts(&self, _cycle: u64) -> u64 {
        0
    }
}

/// Interrupts that a peripheral requests, one bit each, from the clock edge
/// after the one at which it wants them.
#[derive(Clone, Copy, Default)]
pub(crate) struct Requests {
    before: u32,
    now: u32,
    /// The cycle that `now` was wanted at.
    since: u64,
}

impl Requests {
    /// Have those in `wanted` be requested after `cycle`, and no others.
    pub fn set(&mut self, cycle: u64, wanted: u32) {
        if cycle != self.since {
            (self.before, self.since) = (self.now, cycle);
        }
        self.now = wanted;
    }

    /// Those requested at the clock edge `cycle`.
    pub fn at(&self, cycle: u64) -> u32 {
        if cycle > self.since { self.now } else { self.before }
    }
}

/// A block that waits for a cycle further away than twice this is polled before
/// it, as the time of a cycle in some months is more than a simulation has. The
/// slowest clocks are of 32 kHz.
const FAR: u64 = 1 << 32;

/// A peripheral on the bus of an LPC: a [`Block`] with the rules that all of
/// the chip's registers follow.
#[derive(Clone)]
pub(crate) struct Bus<B> {
    pub block: B,
    pub names: Names,
    /// The peripheral's clock enable, if it has one that all of it is behind.
    pub gate: Option<Gate>,
    /// What the peripheral waits for, and what a chip wakes it with.
    waits: Vec<WaitFor>,
    waker: Option<Waker>,
}

impl<B: Block> Bus<B> {
    pub fn new(block: B, names: Names, gate: Option<Gate>) -> Bus<B> {
        Bus { block, names, gate, waits: Vec::new(), waker: None }
    }

    /// Have the chip poll the peripheral for what the block waits for. A wait
    /// is over once what it is for has come.
    fn waits_renew(&mut self, cx: &mut BusCx) {
        let mut wanted = self.block.waits(cx);
        for wait in &mut wanted {
            if let WaitFor::Cycle(cycle) = wait
                && *cycle > cx.cycle.saturating_add(2 * FAR)
            {
                *cycle = (cx.cycle / FAR + 2) * FAR;
            }
        }
        if wanted == self.waits && cx.woken() == Some(false) {
            return;
        }
        let Some(waker) = &self.waker else { return };
        for (n, on) in (0..).zip(std::mem::replace(&mut self.waits, wanted)) {
            cx.wait(WaitRequest::Cancel(n, on));
        }
        for (n, &on) in (0..).zip(&self.waits) {
            cx.wait(WaitRequest::Wait(n, on, waker.clone()));
        }
    }

    /// Check that the peripheral has its clock.
    fn clock_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match self.gate {
            Some(gate) => gate
                .check(&cx.shared::<Shared>().gates)
                .map_err(|what| PeripheralFault::Unmodelled { what }),
            None => Ok(()),
        }
    }

    /// Tell the block of a low-power mode. Without one, [`crate::rom`] refuses
    /// the sleep.
    fn sleep_tell(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let told = match (mode, cx.shared::<Shared>().low_power) {
            (Some(_), Some(low_power)) => match low_power.mode {
                Mode::DeepSleep => self.block.sleep(low_power, cx),
                Mode::DeepPowerDown => self.block.power_down(low_power, cx),
            },
            (Some(_), None) => Ok(()),
            (None, _) => self.block.wake(cx),
        };
        told.map_err(|refused| self.fault(self.names.base, refused))
    }

    fn fault(&self, addr: u32, refused: Refused) -> PeripheralFault {
        match refused {
            Refused::NoModel => self.names.no_model(addr),
            Refused::Unmodelled(what) => PeripheralFault::Unmodelled { what },
            Refused::BusError => PeripheralFault::Refused { addr },
            Refused::Circuit { part, what } => PeripheralFault::Circuit { part, what },
        }
    }
}

impl<B: Block> MemoryMapped for Bus<B> {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        security::check(addr, false, cx)?;
        self.clock_check(cx)?;
        let offset = (addr & !SECURE) - self.names.base;
        let value = match size {
            Size::Word => self.block.read(offset, cx),
            _ => self.block.narrow_read(offset, size, cx),
        };
        value.map_err(|refused| self.fault(addr, refused))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        security::check(addr, true, cx)?;
        self.clock_check(cx)?;
        let offset = (addr & !SECURE) - self.names.base;
        let done = match size {
            Size::Word => self.block.write(offset, value, cx),
            _ => self.block.narrow_write(offset, size, value, cx),
        };
        done.map_err(|refused| self.fault(addr, refused))
    }
}

impl<B: Block> Peripheral for Bus<B> {
    fn poll(&mut self, cx: &mut BusCx) {
        self.block.poll(cx);
        self.waits_renew(cx);
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.block.interrupts(cycle)
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let told = self.block.signal(signal, cx);
        told.map_err(|refused| self.fault(self.names.base, refused))
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.block.reset_requested(cx)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.sleep_tell(mode, cx)
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.waits.clear();
        self.block.reset(cause, cx);
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.waits.clear();
        self.block.reset_alone(cx).map_err(|what| PeripheralFault::Unmodelled { what })
    }
}

/// So that a block with a function that runs alongside it can be an
/// [`Async`](microsim_core::peripheral::task::Async) peripheral.
impl<B: Block> Registers for Bus<B> {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.block.interrupts(cycle)
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let told = self.block.signal(signal, cx);
        told.map_err(|refused| self.fault(self.names.base, refused))
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.block.reset_requested(cx)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.sleep_tell(mode, cx).map(|()| false)
    }

    fn reset(&mut self, _: &Self, cause: Reset, cx: &mut BusCx)
    where
        Self: Clone,
    {
        self.block.reset(cause, cx);
    }

    fn reset_alone(&mut self, _: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault>
    where
        Self: Clone,
    {
        self.block.reset_alone(cx).map_err(|what| PeripheralFault::Unmodelled { what })
    }
}

/// The registers of a peripheral without a model: touching one stops the run
/// with a fault that names it.
pub(crate) struct Unmodelled;

impl Block for Unmodelled {
    fn read(&mut self, _: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Err(Refused::NoModel)
    }

    fn write(&mut self, _: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        Err(Refused::NoModel)
    }

    fn narrow_read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Refused> {
        Err(Refused::NoModel)
    }

    fn narrow_write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        Err(Refused::NoModel)
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Ok(())
    }
}
