//! The hardware divider of the PY32F040: PY32F040 Reference Manual V0.2
//! chapter 18.
//!
//! A write to DIV_SOR divides DIV_DEND by it, signed or unsigned as DIV_SIGN
//! has it. DIV_END in DIV_STAT is clear for the 8 cycles of HCLK that this
//! takes, and DIV_QUOT and DIV_REMD have the results of the division before
//! until then (section 18.3.1). Division by zero ends at once with both at 0,
//! and sets DIV_ZERO, which the next division clears.
//!
//! A signed quotient is rounded towards zero, and the remainder has the sign of
//! the dividend, as in C.
// Section 18.3.1 works out an unsigned division alone, and Puya's example
// Division_signed does not say what it expects.
// TODO: measure on hardware: the rounding of a signed division, what 0x8000_0000
// divided by -1 gives, and what a write to the results does.
//!
//! "The data in the register cannot be changed while the current division is
//! not finished" (section 18.2): a write then changes nothing, which is a
//! finding.
//!
//! Not modelled, and a fault: the signed division of 0x8000_0000 by -1, whose
//! quotient has no 32 bits, writes to DIV_QUOT, DIV_REMD and DIV_STAT, and
//! accesses narrower than a word, of which the manual says nothing.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::Gate;
use microsim_stm32::{Context, Description, ModelledRegister, Names, PeripheralDescription};

pub mod reg {
    pub const DEND: u32 = 0x00;
    pub const SOR: u32 = 0x04;
    pub const QUOT: u32 = 0x08;
    pub const REMD: u32 = 0x0C;
    pub const SIGN: u32 = 0x10;
    pub const STAT: u32 = 0x14;
}

/// In DIV_SIGN, section 18.4.5.
pub const SIGN: u32 = 1 << 0;

// DIV_STAT, section 18.4.6.
pub const DIV_END: u32 = 1 << 0;
pub const DIV_ZERO: u32 = 1 << 1;

/// "8 clock cycles to complete a division operation" (section 18.2).
const CYCLES: u64 = 8;

/// The registers, with the reset values of section 18.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DEND", offset: reg::DEND, reset: Some(0) },
    ModelledRegister { name: "SOR", offset: reg::SOR, reset: Some(1) },
    ModelledRegister { name: "QUOT", offset: reg::QUOT, reset: Some(0) },
    ModelledRegister { name: "REMD", offset: reg::REMD, reset: Some(0) },
    ModelledRegister { name: "SIGN", offset: reg::SIGN, reset: Some(0) },
    ModelledRegister { name: "STAT", offset: reg::STAT, reset: Some(0) },
];

/// Add the divider.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        dividend: 0,
        divisor: 1,
        signed: false,
        before: Results::default(),
        last: Results::default(),
        ends: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Nothing happens but by accesses.
async fn behaviour(_: Cx<Regs>) {
    std::future::pending::<()>().await;
}

/// What a division gives.
#[derive(Clone, Copy, Default)]
struct Results {
    quotient: u32,
    remainder: u32,
    /// DIV_STAT.
    status: u32,
}

/// The registers, and the division under way.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    dividend: u32,
    divisor: u32,
    signed: bool,
    /// The results of the last division, and of the one before it.
    last: Results,
    before: Results,
    /// The cycle at which the last division ends.
    ends: u64,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the divider with its clock disabled in RCC_AHBENR");
        }
        if size != Size::Word {
            return refused("an access to the divider narrower than a word");
        }
        Ok(())
    }

    fn divide(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (dividend, divisor) = (self.dividend, self.divisor);
        self.before = self.last;
        if divisor == 0 {
            self.last = Results { status: DIV_END | DIV_ZERO, ..Results::default() };
            self.ends = cx.cycle;
            return Ok(());
        }
        let (quotient, remainder) = if self.signed {
            let (dividend, divisor) = (dividend.cast_signed(), divisor.cast_signed());
            let Some(quotient) = dividend.checked_div(divisor) else {
                return refused("the signed division of 0x8000_0000 by -1");
            };
            (quotient.cast_unsigned(), (dividend % divisor).cast_unsigned())
        } else {
            (dividend / divisor, dividend % divisor)
        };
        self.last = Results { quotient, remainder, status: DIV_END };
        self.ends = cx.cycle + CYCLES;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let busy = cx.cycle < self.ends;
        let results = if busy { self.before } else { self.last };
        Ok(match addr - self.base {
            reg::DEND => self.dividend,
            reg::SOR => self.divisor,
            reg::QUOT => results.quotient,
            reg::REMD => results.remainder,
            reg::SIGN => u32::from(self.signed),
            reg::STAT if busy => 0,
            reg::STAT => results.status,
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
        let offset = addr - self.base;
        match offset {
            reg::DEND | reg::SOR | reg::SIGN => {}
            reg::QUOT | reg::REMD => return refused("a write to a result of the divider"),
            reg::STAT => return refused("a write to DIV_STAT, which is read-only"),
            offset => return Err(self.names.no_model(offset)),
        }
        if offset == reg::SIGN && value & !SIGN != 0 {
            return refused("a reserved bit of DIV_SIGN");
        }
        if cx.cycle < self.ends {
            cx.report(Finding::busy(cx.time(), "the divider, which has not finished"));
            return Ok(());
        }
        match offset {
            reg::DEND => self.dividend = value,
            reg::SIGN => self.signed = value & SIGN != 0,
            _ => {
                self.divisor = value;
                self.divide(cx)?;
            }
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
