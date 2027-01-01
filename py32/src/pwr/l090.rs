//! The PY32L090's PWR: PY32L090 Reference Manual (Chinese) V0.2 chapter 5,
//! cited here as RM, and PY32T090 Reference Manual V0.3 chapter 5 for what that
//! does not say.
//!
//! DBP and the voltage detector do what they do on the PY32F032 (see
//! [`crate::pwr`]), but the detector is off and its threshold the lowest after
//! reset. A system reset clears PWR_CR1 and PWR_CR2 (RM sections 5.4.1 and
//! 5.4.2).
//!
//! VCC_PORF tells a power-on, and firmware clears it in PWR_SCR. Only a
//! power-on sets it, and no reset clears it: section 5.4.5 of the PY32T090's
//! manual, which also has the reset value of PWR_SR, 0x4200. The PY32L090's
//! manual prints 0x0100, which is SBF, and has MR_RDY at 1 next to it.
//!
//! Not modelled, and a fault: the low-power modes, other voltages and modes of
//! the regulator, PWR_CR3 and PWR_CR4 with the pins that wake the chip, the
//! pulls of PWR_PUCRx and PWR_PDCRx, reserved bits and values, and byte
//! accesses.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::first;
use microsim_stm32::gate::Gate;
use microsim_stm32::rcc::lanes;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use super::pvd::Pvd;
use super::{DBP, F032_PVDO, MR_RDY, refused};
use crate::Description;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x10;
    pub const SCR: u32 = 0x14;
}

// PWR_CR1, RM section 5.4.1.
const CR1_RESET: u32 = 0x0200_0000;
const LPMS: u32 = 0b111;
const VR_MODE: u32 = 0b11 << 9;
const FLS_SLPTIME: u32 = 0b11 << 12;
const VSEL: u32 = 0b11_1111 << 16;
const WAKE_UP: u32 = FLS_SLPTIME | 1 << 24 | 1 << 25 | 0b11 << 26;
const CR1_BITS: u32 = LPMS | DBP | VR_MODE | VSEL | WAKE_UP;

// PWR_SR and PWR_SCR, RM sections 5.4.5 and 5.4.6.
const VCC_PORF: u32 = 1 << 14;
/// The flags that PWR_SCR clears, with those of Standby mode.
const SCR_BITS: u32 = 0x1FF | 0b111 << 12;

/// The registers of PWR on the PY32L090.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    // The manual's reset value is another: see above.
    ModelledRegister { name: "SR", offset: reg::SR, reset: None },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
];

#[derive(Clone)]
struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    pvd: Pvd,
    /// VCC_PORF.
    powered_on: bool,
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: CR1_RESET,
        pvd: Pvd::new(0, true, cx),
        powered_on: true,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(pwr, behaviour));
}

/// Tell the other peripherals what a reset left, and have the detector catch up
/// when a register or VCC changes, or its filter is due.
async fn behaviour(cx: Cx<Pwr>) {
    cx.access(|pwr, bus| {
        pwr.publish(bus);
        pwr.pvd.publish(bus);
    });
    loop {
        let (due, input) = cx.access(|pwr, bus| {
            let due = pwr.pvd.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            });
            (due, pwr.pvd.input())
        });
        let due = due.map(|cycle| cx.until(cycle));
        let input = input.map(|net| cx.changed(net));
        first([cx.written(), cx.clock_changed()].into_iter().chain(due).chain(input)).await;
    }
}

impl Pwr {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APBENR1");
        }
        if size == Size::Byte {
            return refused("a byte access to a PWR register");
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.pvd.cr2,
            reg::SR => {
                let flags = [(self.powered_on, VCC_PORF), (self.pvd.out, F032_PVDO)];
                flags.iter().filter(|(is_set, _)| *is_set).fold(MR_RDY, |sr, (_, bit)| sr | bit)
            }
            reg::SCR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let changed = value ^ CR1_RESET;
        if changed & !CR1_BITS != 0 {
            return refused("a reserved bit of PWR_CR1");
        }
        if changed & LPMS != 0 {
            return refused("the low-power modes (PWR_CR1 LPMS)");
        }
        if changed & (VR_MODE | VSEL) != 0 {
            return refused("another mode or voltage of the regulator (PWR_CR1 VR_MODE, MR_VSEL)");
        }
        if changed & WAKE_UP != 0 {
            return refused("another wake-up from the low-power modes (PWR_CR1)");
        }
        self.cr1 = value;
        self.publish(cx);
        Ok(())
    }

    /// Tell RCC and the RTC whether DBP lets them be written.
    fn publish(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().dbp = self.cr1 & DBP != 0;
    }
}

impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = self.register(offset & !3)? & !mask | value << shift & mask;
        match offset & !3 {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => self.pvd.cr2_write(value, cx)?,
            reg::SCR if value & !SCR_BITS != 0 => {
                return refused("a reserved bit of PWR_SCR");
            }
            reg::SCR => self.powered_on &= value & VCC_PORF == 0,
            // PWR_SR is read-only.
            _ => {}
        }
        Ok(())
    }
}

impl Registers for Pwr {
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => refused("Stop mode of the PY32L090"),
            None => Ok(true),
        }
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let powered_on = self.powered_on || cause == Reset::PowerOn;
        self.clone_from(initial);
        self.powered_on = powered_on;
        self.pvd.restart();
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.pvd.release(cx);
        let powered_on = self.powered_on;
        self.clone_from(initial);
        self.powered_on = powered_on;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
