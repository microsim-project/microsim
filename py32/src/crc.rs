//! The CRC calculation unit: PY32F030 Reference Manual V1.6 chapter 13.
//!
//! Each word written to CRC_DR goes into a CRC of the polynomial 0x04C1_1DB7,
//! most significant bit first, and a read of CRC_DR gives the CRC so far.
//! RESET in CRC_CR sets it to 0xFFFF_FFFF. CRC_IDR keeps a byte.
//!
//! A computation takes 4 HCLK cycles (section 13.2), and a write to CRC_DR
//! before it ends waits for it (section 13.3.1): the core stalls. So does a
//! read, in the model. An access from outside the core cannot wait, so for the
//! DMA or a debugger that is a fault.
// TODO: measure on hardware: whether a read of CRC_DR waits for a computation.
// The manual has only writes "blocked", and a read return "the result of the
// last CRC calculation". Puya's HAL reads right after the last write.
//!
//! Not modelled, and a fault: accesses narrower than a word, as the unit
//! takes "32-bit data input" (section 13.2), and reserved bits.
//!
//! The PY32F040's is the same. The PY32F040 Reference Manual V0.2 "supports
//! configuration of CRC initial values" (section 13.2), and names a register
//! CRC_INIT in the description of RESET (section 13.4.3), but it has no such
//! register in its list, so an access past CRC_CR is a fault there too.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_stm32::crc::{CRC32, RESET, crc};
use microsim_stm32::gate::Gate;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription};

use crate::Description;

pub mod reg {
    pub const DR: u32 = 0x00;
    pub const IDR: u32 = 0x04;
    pub const CR: u32 = 0x08;
}

/// The HCLK cycles of a computation (section 13.2).
const CYCLES: u64 = 4;

/// The registers of the CRC, with the reset values of section 13.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "IDR", offset: reg::IDR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
];

/// Add the CRC.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        dr: 0xFFFF_FFFF,
        idr: 0,
        ends: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Answer each access that had to wait once the computation ends.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let access = cx.deferred().await;
        let ends = cx.access(|regs, _| regs.ends);
        if cx.now() < ends {
            cx.until(ends).await;
        }
        let answer = cx.access(|regs, bus| match access.write {
            Some(value) => {
                regs.feed(value, bus.cycle);
                0
            }
            None => regs.dr,
        });
        cx.answer(access, Ok(answer));
    }
}

/// The registers, and the computation under way.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// The CRC after every computation that has started.
    dr: u32,
    idr: u32,
    /// The cycle at which the last computation ends.
    ends: u64,
}

impl Regs {
    fn feed(&mut self, word: u32, cycle: u64) {
        self.dr = crc(self.dr, word, 32, CRC32, 32);
        self.ends = cycle + CYCLES;
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "the CRC with its clock disabled in RCC_AHBENR",
            });
        }
        if size != Size::Word {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the CRC narrower than a word",
            });
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        Ok(match addr - self.base {
            reg::DR => {
                if cx.cycle < self.ends {
                    cx.defer()?;
                }
                self.dr
            }
            reg::IDR => self.idr,
            // RESET is "automatically cleared by hardware" (section 13.4.3).
            reg::CR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        match addr - self.base {
            reg::DR if cx.cycle < self.ends => cx.defer()?,
            reg::DR => self.feed(value, cx.cycle),
            reg::IDR if value > 0xFF => {
                return Err(PeripheralFault::Unmodelled { what: "a reserved bit of CRC_IDR" });
            }
            reg::IDR => self.idr = value,
            reg::CR if value & !RESET != 0 => {
                return Err(PeripheralFault::Unmodelled { what: "a reserved bit of CRC_CR" });
            }
            reg::CR => {
                if value & RESET != 0 {
                    // The computation under way is abandoned.
                    (self.dr, self.ends) = (0xFFFF_FFFF, cx.cycle);
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
