//! VREFBUF, the buffered reference voltage of the PY32F032: PY32F032 Reference
//! Manual (Chinese) V0.3 ("RM") chapter 31.
//!
//! VREFBUF_EN switches it on, and VREFBUF_OUT_SEL selects 1.024 V, 1.5 V or
//! 2.048 V. The ADC (see [`crate::adc::f032`]) and the comparators see that on
//! the signals [`SIGNALS`], and know themselves for how long it has been on.
//!
//! The PY32L090's ([`l090_add`]) has 2.5 V and 0.6 V as well, and is on PA0
//! too: PY32L090 Reference Manual (Chinese) V0.2 chapter 34. That pin needs 1
//! µF to ground, without which it is a finding, and analog mode. The model has
//! the voltage on PA0 from VREFBUF_EN on. With the capacitor nobody can read it
//! there, as the nets do not solve one on a pin. No document gives the most
//! current that VREFBUF may supply.
//!
//! Not modelled, and a fault:
//!
//! - a VREFBUF_OUT_SEL without a voltage, and the reserved bits. On the
//!   PY32F032 those are 11 and bit 2, which the register's figure has as a part
//!   of the field.
//! - VREFBUF_EN on the PY32L090 with PA0 not in analog mode, with which
//!   "VREFBUF cannot be used" (section 34.1 of its manual)
//! - stopping its clock while it is on, as no document says what that does
//! - Stop mode while it is on, for which table 6-2 of the manual has no row

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level, NetId};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::{self, Gate, Hold};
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
pub const OUT_SEL: u32 = 0b111;

/// The parameters with the voltages, by VREFBUF_OUT_SEL.
pub(crate) const VOLTAGES: &[&str] = &["VREF1024", "VREF15", "VREF20"];
/// Those of the PY32L090: section 34.2.1 of its manual.
pub(crate) const L090_VOLTAGES: &[&str] = &["VREF1024", "VREF15", "VREF20", "VREF25", "VREF06"];

/// The signals with VREFBUF_EN and with the bits of VREFBUF_OUT_SEL. The ADCs
/// of the other chips have VREFBUF, so the comparators know it by these names.
pub(crate) const SIGNALS: [&str; 4] =
    ["ADC_VREFBUF", "ADC_VREFBUF_SEL0", "ADC_VREFBUF_SEL1", "ADC_VREFBUF_SEL2"];

/// What VREFBUF is on the signals [`SIGNALS`], on the nets `nets`:
/// VREFBUF_OUT_SEL, if it is on.
pub(crate) fn select_of(nets: [NetId; 4], cx: &BusCx) -> Option<usize> {
    let [on, bits @ ..] = nets.map(|net| usize::from(cx.nets.level(net) == Level::High));
    (on != 0).then_some(bits[2] << 2 | bits[1] << 1 | bits[0])
}

/// The output on PA0. No document gives its resistance or its most current.
const OUTPUT: Electrical = Electrical { low: 1.0, high: 1.0, ..Electrical::PLACEHOLDER };

const BY: &str = "VREFBUF, which needs 1 µF on PA0";

/// The registers, with the reset values of section 31.1.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) }];

/// Add VREFBUF, with the signals [`SIGNALS`].
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(VOLTAGES.len(), None, description, cx);
}

/// Add that of the PY32L090.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let net = cx.shared.inputs[&'A'].pads[0].net;
    let volts = L090_VOLTAGES.iter().map(|&symbol| cx.voltages[symbol]).collect();
    let pad = Pad { net, driver: cx.sim.driver_add(net, OUTPUT), volts };
    add_with(L090_VOLTAGES.len(), Some(pad), description, cx);
}

fn add_with(
    voltages: usize,
    pad: Option<Pad>,
    description: &PeripheralDescription,
    cx: &mut Context,
) {
    let signals = SIGNALS.map(|signal| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, INTERNAL)
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        voltages: voltages as u32,
        signals,
        pad,
        cr: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, regs);
}

/// What VREFBUF is on outside the chip: PA0.
struct Pad {
    net: NetId,
    driver: DriverId,
    /// By VREFBUF_OUT_SEL.
    volts: Vec<Voltage>,
}

/// The registers.
struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What drives [`SIGNALS`].
    signals: [DriverId; 4],
    /// How many values of VREFBUF_OUT_SEL have a voltage.
    voltages: u32,
    pad: Option<Pad>,
    cr: u32,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// Take the value `cr` of VREFBUF_CR, and tell the others.
    fn cr_set(&mut self, cr: u32, cx: &mut BusCx) {
        self.cr = cr;
        for (driver, bit) in self.signals.into_iter().zip([EN, 1 << 0, 1 << 1, 1 << 2]) {
            cx.drive(driver, drive(cr & bit != 0));
        }
        if let Some(Pad { driver, ref volts, .. }) = self.pad {
            let volts = volts[(cr & OUT_SEL) as usize];
            cx.drive(driver, if cr & EN != 0 { Drive::Voltage(volts) } else { Drive::HighZ });
        }
        let hold = if cr & EN != 0 {
            Hold::Unstoppable("stopping the clock of VREFBUF while it is on")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    /// Check what VREFBUF needs of PA0 as it is switched on.
    fn pad_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(pad) = &self.pad else { return Ok(()) };
        if cx.shared::<Shared>().inputs[&'A'].analog & 1 == 0 {
            let what = "VREFBUF_EN with PA0, VREFBUF's pin, not in analog mode (RM section 34.1)";
            return Err(PeripheralFault::Undefined { what });
        }
        let mut elements = cx.nets.elements_on(pad.net).map(|id| cx.nets.element(id));
        if !elements.any(|element| matches!(element, Element::Capacitor { .. })) {
            cx.report(Finding::load_capacitor(pad.net, cx.time(), BY));
        }
        Ok(())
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
        if value & !(EN | OUT_SEL) != 0 || value & OUT_SEL >= self.voltages {
            return refused("a reserved bit or value of VREFBUF_CR");
        }
        if value & !self.cr & EN != 0 {
            self.pad_check(cx)?;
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
