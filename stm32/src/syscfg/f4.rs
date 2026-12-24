//! The system configuration controller of the STM32F4: RM0383 rev 4 chapter 7,
//! as on the STM32F411xC/E.
//!
//! SYSCFG_EXTICRx selects the port of each GPIO line of EXTI: see
//! [`crate::exti::f4`]. Moving a line that EXTI watches to another port is a
//! fault, as the manual does not say whether the move is an edge.
//!
//! SYSCFG_MEMRMP has address 0 show the main flash or the SRAM (section 2.4,
//! table 3). A reset puts the main flash back there, which the chip boots from.
// TODO: the boot modes that BOOT0 and BOOT1 select.
//!
//! Not modelled, and a fault: the system memory at address 0, SYSCFG_PMC's
//! ADC1DC2, which trades noise of the ADC for speed, the I/O compensation cell
//! (SYSCFG_CMPCR), accesses narrower than a word, of which section 7.2 says
//! nothing, reserved values and setting reserved bits.
// TODO: measure on hardware how long the compensation cell takes until READY.
// Neither RM0383 nor DS10314 says.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Peripheral, Reset, Size};

use super::f3::{port_value, set_exticr};
use crate::gate::Gate;
use crate::{
    BootMemory, Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

const MEMRMP: u32 = 0x00;
const PMC: u32 = 0x04;
const EXTICR1: u32 = 0x08;
const EXTICR4: u32 = 0x14;
const CMPCR: u32 = 0x20;

/// Section 7.2.2.
const ADC1DC2: u32 = 1 << 16;
/// Section 7.2.7.
const CMP_PD: u32 = 1 << 0;

/// The registers of SYSCFG, with the reset values of section 7.2. MEM_MODE's is
/// the boot mode's, and the model boots from main flash.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "MEMRMP", offset: MEMRMP, reset: Some(0) },
    ModelledRegister { name: "PMC", offset: PMC, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: EXTICR4, reset: Some(0) },
    ModelledRegister { name: "CMPCR", offset: CMPCR, reset: Some(0) },
];

/// The system configuration controller of the STM32F4.
///
/// SYSCFG_EXTICRx and SYSCFG_MEMRMP are in [`Shared`], for EXTI and the flash.
/// The other registers can only be 0.
pub struct Syscfg {
    base: u32,
    names: Names,
    gate: Gate,
    /// Where the main flash and the SRAM are.
    flash: u32,
    sram: u32,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let gate = cx.gate(&description.name);
    let names = Names::new(description);
    let (flash, sram) = (chip.flash.0, chip.ram.0);
    cx.add(description, Syscfg { base: description.base, names, gate, flash, sram });
}

/// SYSCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The port that a port value selects, if it is not reserved: 0000 to 0100 are
/// ports A to E, and 0111 is port H. Sections 7.2.3 to 7.2.6.
pub fn port(value: u32, _line: usize) -> Option<char> {
    match value {
        0..=4 => Some(char::from(b'A' + value as u8)),
        7 => Some('H'),
        _ => None,
    }
}

impl Syscfg {
    fn check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("SYSCFG with its clock disabled in RCC_APB2ENR");
        }
        let offset = addr - self.base;
        if !REGISTERS.iter().any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to SYSCFG narrower than a word");
        }
        Ok(offset)
    }

    /// Have address 0 show `memory`.
    fn show(&self, memory: BootMemory, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().at_zero = memory;
        let addr = if memory == BootMemory::Sram { self.sram } else { self.flash };
        cx.memory(MemoryRequest::Show { at: 0, addr });
    }

    /// Write SYSCFG_MEMRMP, section 7.2.1.
    fn write_memrmp(&self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match value {
            0b00 => self.show(BootMemory::Flash, cx),
            0b11 => self.show(BootMemory::Sram, cx),
            0b01 => return refused("the system memory at address 0 (SYSCFG_MEMRMP MEM_MODE)"),
            0b10 => return refused("the reserved value 10 of SYSCFG_MEMRMP's MEM_MODE"),
            _ => return refused("setting a reserved bit of SYSCFG"),
        }
        Ok(())
    }
}

/// Set the port of each line of SYSCFG_EXTICRx `index`.
fn write_exticr(index: usize, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
    if value & !0xFFFF != 0 {
        return refused("setting a reserved bit of SYSCFG_EXTICRx");
    }
    let old = cx.shared::<Shared>().exticr;
    let mut exticr = old;
    exticr[index] = value;
    if (4 * index..4 * index + 4).any(|line| port(port_value(&exticr, line), line).is_none()) {
        return refused("a reserved value of SYSCFG_EXTICRx");
    }
    set_exticr(old, exticr, cx)
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.check(addr, size, cx)? {
            offset @ EXTICR1..=EXTICR4 => {
                cx.shared::<Shared>().exticr[((offset - EXTICR1) / 4) as usize]
            }
            MEMRMP if cx.shared::<Shared>().at_zero == BootMemory::Sram => 0b11,
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.check(addr, size, cx)? {
            offset @ EXTICR1..=EXTICR4 => {
                write_exticr(((offset - EXTICR1) / 4) as usize, value, cx)
            }
            MEMRMP => self.write_memrmp(value, cx),
            PMC if value == ADC1DC2 => refused("the ADC's accuracy option (SYSCFG_PMC ADC1DC2)"),
            CMPCR if value == CMP_PD => refused("the I/O compensation cell (SYSCFG_CMPCR CMP_PD)"),
            _ if value != 0 => refused("setting a reserved bit of SYSCFG"),
            _ => Ok(()),
        }
    }
}

/// Nothing here changes over time.
impl Peripheral for Syscfg {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The chip puts back what else is shared.
    fn reset(&mut self, _cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.show(BootMemory::Flash, cx);
        Ok(())
    }

    /// RCC's SYSCFGRST puts back the memory at address 0 and the ports of the
    /// EXTI lines, unless that moves one that EXTI watches.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.show(BootMemory::Flash, cx);
        set_exticr(cx.shared::<Shared>().exticr, [0; 4], cx)
    }
}

#[cfg(test)]
mod tests;
