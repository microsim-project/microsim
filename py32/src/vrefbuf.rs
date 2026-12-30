//! VREFBUF, the buffered reference voltage of the PY32F032: PY32F032 Reference
//! Manual (Chinese) V0.3 ("RM") chapter 31.
//!
//! VREFBUF_EN switches it on, and VREFBUF_OUT_SEL selects 1.024 V, 1.5 V or
//! 2.048 V. The ADC (see [`crate::adc::f032`]) and the comparators see that on
//! the signals [`SIGNALS`], and know themselves for how long it has been on.
//!
//! Not modelled, and a fault:
//!
//! - VREFBUF_OUT_SEL 11, which has no voltage, and the reserved bit 2, which
//!   the register's figure has as a part of the field
//! - stopping its clock while it is on, as no document says what that does
//! - Stop mode while it is on, for which table 6-2 of the manual has no row

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::DriverId;
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::adc::{INTERNAL, drive};

pub mod reg {
    pub const CR: u32 = 0x00;
}

/// `VREFBUF_EN`.
pub const EN: u32 = 1 << 3;
/// `VREFBUF_OUT_SEL`.
pub const OUT_SEL: u32 = 0b11;

/// The parameters with the voltages, by VREFBUF_OUT_SEL.
pub(crate) const VOLTAGES: [&str; 3] = ["VREF1024", "VREF15", "VREF20"];

/// The signals with VREFBUF_EN and with the bits of VREFBUF_OUT_SEL. The ADCs
/// of the other chips have VREFBUF, so the comparators know it by these names.
pub(crate) const SIGNALS: [&str; 3] = ["ADC_VREFBUF", "ADC_VREFBUF_SEL0", "ADC_VREFBUF_SEL1"];

/// The registers, with the reset values of section 31.1.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) }];

/// Add VREFBUF, with the signals [`SIGNALS`].
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let signals = SIGNALS.map(|signal| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, INTERNAL)
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        signals,
        cr: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, regs);
}

/// The registers.
struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What drives [`SIGNALS`].
    signals: [DriverId; 3],
    cr: u32,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// Take the value `cr` of VREFBUF_CR, and tell the others.
    fn cr_set(&mut self, cr: u32, cx: &mut BusCx) {
        self.cr = cr;
        for (driver, bit) in self.signals.into_iter().zip([EN, 1 << 0, 1 << 1]) {
            cx.drive(driver, drive(cr & bit != 0));
        }
        let hold = if cr & EN != 0 {
            Hold::Unstoppable("stopping the clock of VREFBUF while it is on")
        } else {
            Hold::Idle
        };
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
    }

    /// The register of an access, unless it is refused.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("VREFBUF with its clock disabled in RCC_APBENR2");
        }
        if size != Size::Word {
            return refused("a byte or half-word access to VREFBUF_CR");
        }
        let offset = addr - self.base;
        if offset == reg::CR { Ok(()) } else { Err(self.names.no_model(offset)) }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(addr, size, cx)?;
        Ok(self.cr)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(addr, size, cx)?;
        if value & !(EN | OUT_SEL) != 0 || value & OUT_SEL == OUT_SEL {
            return refused("a reserved bit or value of VREFBUF_CR");
        }
        self.cr_set(value, cx);
        Ok(())
    }
}

impl Peripheral for Regs {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr_set(0, cx);
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr_set(0, cx);
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if mode.is_some() && self.cr & EN != 0 {
            return refused("Stop mode with VREFBUF on");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
