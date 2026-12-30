//! The voltage reference buffer of the STM32U5, on the STM32U545: RM0456 rev 7
//! chapter 36.
//!
//! The STM32U545's LQFP64 has VREF+ on the pin of VDDA, where the buffer "is
//! not available" and must be kept disabled (DS14216 rev 5 section 3.27). So
//! VREFBUF_CSR can be read, which gives its reset value, HIZ, and written with
//! that value. VRS, which selects the voltage, is kept.
//!
//! Not modelled, and a fault: switching the buffer on (ENVR), HIZ clear, which
//! pulls VREF+ and with it VDDA to ground (table 351), VREFBUF_CCR, whose
//! trimming code is the factory's, reserved bits, accesses with the clock
//! disabled in RCC, and those narrower than a word, of which chapter 36 says
//! nothing.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

const CSR: u32 = 0x00;
const CCR: u32 = 0x04;

// VREFBUF_CSR, section 36.5.1.
const ENVR: u32 = 1 << 0;
const HIZ: u32 = 1 << 1;
/// Read-only.
const VRR: u32 = 1 << 3;
/// VRS, but for its top bit, with which its values are reserved.
const VRS: u32 = 0b011 << 4;
const CSR_RESET: u32 = HIZ;

/// The registers, with the reset values of section 36.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(CSR_RESET) },
    ModelledRegister { name: "CCR", offset: CCR, reset: None },
];

/// The voltage reference buffer.
pub struct Vrefbuf {
    base: u32,
    names: Names,
    gate: Gate,
    csr: u32,
}

/// Add VREFBUF.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let gate = cx.gate(&description.name);
    let names = Names::new(description);
    cx.add(description, Vrefbuf { base: description.base, names, gate, csr: CSR_RESET });
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Vrefbuf {
    /// Whether an access may go ahead, which is one to VREFBUF_CSR.
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("VREFBUF with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        match offset & !3 {
            CSR if size != Size::Word => refused("an access to VREFBUF narrower than a word"),
            CSR => Ok(()),
            CCR => refused("the trimming of the voltage reference buffer (VREFBUF_CCR)"),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

impl MemoryMapped for Vrefbuf {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(addr, size, cx)?;
        Ok(self.csr)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(addr, size, cx)?;
        let value = value & !VRR;
        if value & ENVR != 0 {
            return refused(
                "the voltage reference buffer (VREFBUF_CSR ENVR), which the package does not \
                 have, as VREF+ is on the pin of VDDA",
            );
        }
        if value & HIZ == 0 {
            return refused(
                "pulling VREF+ to ground (VREFBUF_CSR HIZ clear), which is on the pin of VDDA",
            );
        }
        if value & !(HIZ | VRS) != 0 {
            return refused("setting a reserved bit of VREFBUF_CSR");
        }
        self.csr = value;
        Ok(())
    }
}

/// Nothing here changes over time.
impl Peripheral for Vrefbuf {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.csr = CSR_RESET;
        Ok(())
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.csr = CSR_RESET;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
