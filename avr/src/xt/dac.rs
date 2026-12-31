//! The digital to analog converter. DS40002204A chapter 31.
//!
//! Its output is on a net inside the chip, for the comparator of its number and
//! the ADCs, and with OUTEN on its pin, which only DAC0 has. It is DATA / 256
//! of the reference. The datasheet gives "between GND and the selected
//! reference voltage" alone (section 31.2), and a string of resistors with 256
//! steps from GND has that. The output has it at once: the datasheet says how
//! often the DAC converts, but not how long the output takes to settle.
//!
//! Until the reference has started the output is at a voltage that nobody
//! knows. In standby mode without RUNSTDBY, and in power-down mode, it is off.
// TODO: measure on an ATtiny1614 the output for DATA 0xFF, and its settling.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Rails};
use microsim_core::units::Voltage;

use super::description::ModelledRegister;
use super::slpctrl::Mode;
use super::vref::{Levels, References, Source, User};

const CTRLA: u32 = 0;
const DATA: u32 = 1;

/// The registers. Section 31.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "DATA", offset: DATA, reset: Some(0) },
];

/// The bits of CTRLA. Section 31.5.1.
const RUNSTDBY: u8 = 1 << 7;
const OUTEN: u8 = 1 << 6;
const ENABLE: u8 = 1 << 0;

/// What the DAC is connected to.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// Drives the net inside the chip.
    pub inside: DriverId,
    /// Drives its pin, if it has one.
    pub pin: Option<DriverId>,
    pub rails: Rails,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    number: usize,
    wires: Wires,
    levels: Levels,
    ctrla: u8,
    data: u8,
    /// The sleep mode that the chip is in, but for idle.
    asleep: Option<u32>,
}

pub type Dac = Async<Regs>;

/// The DAC with the number `number` at `base`.
pub fn new(base: u16, number: usize, wires: Wires, levels: Levels) -> Dac {
    let regs = Regs { base: base.into(), number, wires, levels, ctrla: 0, data: 0, asleep: None };
    Async::new(regs, behaviour)
}

/// Drive the output.
async fn behaviour(cx: Cx<Regs>) {
    let Wires { inside, pin, .. } = cx.regs(|regs| regs.wires);
    let mut driven = [None; 2];
    loop {
        let (output, ready) = cx.access(Regs::output);
        let on_pin = if cx.regs(|regs| regs.ctrla & OUTEN != 0) { output } else { Drive::HighZ };
        let drivers = [(Some(inside), output), (pin, on_pin)];
        for ((driver, drive), driven) in drivers.into_iter().zip(&mut driven) {
            if let Some(driver) = driver
                && *driven != Some(drive)
            {
                *driven = Some(drive);
                cx.drive(driver, drive);
            }
        }
        match ready {
            Some(cycle) => _ = first([cx.written(), cx.until(cycle)]).await,
            None => cx.written().await,
        }
    }
}

impl Regs {
    fn is_running(&self) -> bool {
        let is_kept = self.ctrla & RUNSTDBY != 0;
        let is_awake = match self.asleep {
            None => true,
            Some(mode) => is_kept && mode == Mode::Standby.code(),
        };
        self.ctrla & ENABLE != 0 && is_awake
    }

    /// What the output is, and at which cycle its reference has started, if it
    /// is yet to.
    fn output(&mut self, cx: &mut BusCx) -> (Drive, Option<u64>) {
        let source = Source::Dac(self.number);
        let is_running = self.is_running();
        References::request(source, User::Converter, is_running, cx);
        if !is_running {
            return (Drive::HighZ, None);
        }
        match self.levels.voltage(source, self.wires.rails, cx) {
            Ok((_, ready)) if cx.time() < ready => {
                (Drive::Unknown, Some(cx.clock.edge_at_or_after(ready)))
            }
            Ok((volts, _)) => {
                let volts = volts * f64::from(self.data) / 256.0;
                (Drive::Voltage(Voltage::from_uv((volts * 1e6).round() as i64)), None)
            }
            Err(fault) => {
                cx.fault(fault);
                (Drive::Unknown, None)
            }
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(if addr - self.base == CTRLA { self.ctrla } else { self.data }.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        if addr - self.base == DATA {
            self.data = value;
            return Ok(());
        }
        if value & OUTEN != 0 && self.wires.pin.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "the output of a DAC that has no pin (DAC.CTRLA.OUTEN)",
            });
        }
        self.ctrla = value & (RUNSTDBY | OUTEN | ENABLE);
        Ok(())
    }
}

impl Registers for Regs {
    /// Its reference is another, which the function looks at.
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = mode;
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
