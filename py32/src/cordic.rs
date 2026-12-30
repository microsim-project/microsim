//! The coprocessor of the PY32F031 for sines, cosines, arctangents, moduli and
//! square roots: PY32F031 Reference Manual V0.6 chapter 31.
//!
//! The CORDIC takes as many cycles of HCLK as it has iterations, and the square
//! root, a unit of its own, takes 16 (section 31.2). BSY is set meanwhile for
//! the CORDIC alone, and CCFF or SCFF is set at the end.
//!
//! [`engine`] runs the iterations that the manual describes, with the 24 bits
//! that it gives the engine, so that a result is as far off as section 31.3.2
//! has it. Its lowest bits are the model's own, as no document has those of the
//! chip.
//!
//! CORDIC_MOD keeps the gain of the iterations, about 1.6468, which Puya's
//! example takes out in software. A vector that outgrows the engine by it sets
//! ACEF, and its arctangent is 0 (section 31.3.2.4).
//!
//! With START_MODE clear, a write of CORDIC_THETA starts a calculation of the
//! sine and the cosine, and the second of the writes of CORDIC_X and CORDIC_Y,
//! in either order, that of the arctangent and the modulus.
// Section 31.4.1 has a calculation start "after performing write operations to
// CORDIC_THETA, CORDIC_X, and CORDIC_Y registers", which may also mean each of
// them. Puya's HAL writes X and then Y, and would then set CCEF.
//!
//! CORDIC_INT in CORDIC_CR enables the interrupt of CCEF and of ACEF too, as
//! Puya's handler has it. The manual gives it the end of a calculation alone.
//! A set mask bit masks its flag.
//!
//! A write of an operand while BSY is set, which sets CCEF, is a finding, and
//! so is a read of CORDIC_MOD after an overflow, which gives 0.
// TODO: measure on hardware: the lowest bits of the results, what starts a
// calculation of an arctangent, whether an operand written while BSY is set
// arrives, the arctangent for an x that is not positive, CORDIC_MOD after an
// overflow, whether CORDIC_INT gates CCEF and ACEF, and the upper half of
// DSP_SQRT for a root from 0x8000 on.
//!
//! Not modelled, and a fault:
//!
//! - anything that depends on whether one of CORDIC_X and CORDIC_Y starts a
//!   calculation alone, or on an operand that was written while BSY was set
//! - an x that is not positive, as the arctangent's range has none (section
//!   31.3.2.1)
//! - reading a result before its calculation ends, one of the other function
//!   than the last calculation's, and one in another width than it was
//!   calculated for
//! - ITERATION outside 1 to 24
//! - changing the settings while a calculation runs, a square root while
//!   another runs, and Stop mode while either does
//! - accesses narrower than a word.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

pub mod engine;

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const THETA: u32 = 0x04;
    pub const SIN: u32 = 0x08;
    pub const COS: u32 = 0x0C;
    pub const X: u32 = 0x10;
    pub const Y: u32 = 0x14;
    pub const MOD: u32 = 0x18;
    pub const ARCTAN: u32 = 0x1C;
    pub const RAD: u32 = 0x20;
    pub const SQRT: u32 = 0x24;
    pub const SR: u32 = 0x28;
}

// CORDIC_CR, section 31.4.1.
pub const ITERATION: u32 = 0x1F;
pub const CORDIC_INT: u32 = 1 << 5;
pub const SQRT_INT: u32 = 1 << 6;
/// The sine and the cosine, or else the arctangent and the modulus.
pub const CORDIC_MODE: u32 = 1 << 7;
pub const START: u32 = 1 << 8;
/// START starts a calculation, or else the writes of the operands do.
pub const START_MODE: u32 = 1 << 9;
pub const VECSIZE: u32 = 1 << 20;
pub const RESSIZE: u32 = 1 << 21;
pub const ARGSIZE: u32 = 1 << 22;
pub const CORDIC_INT_MASK: u32 = 1 << 28;
pub const SQRT_INT_MASK: u32 = 1 << 29;
pub const CORDIC_ERROR_INT_MASK: u32 = 1 << 30;
pub const ARCTAN_MOD_OV_MASK: u32 = 1 << 31;
const INTERRUPTS: u32 = CORDIC_INT
    | SQRT_INT
    | CORDIC_INT_MASK
    | SQRT_INT_MASK
    | CORDIC_ERROR_INT_MASK
    | ARCTAN_MOD_OV_MASK;
/// What a calculation takes from it.
const SETTINGS: u32 = ITERATION | CORDIC_MODE | START_MODE | VECSIZE | RESSIZE | ARGSIZE;

// CORDIC_SR, section 31.4.11.
pub const CCFF: u32 = 1 << 0;
pub const SCFF: u32 = 1 << 1;
pub const CCEF: u32 = 1 << 2;
pub const ACEF: u32 = 1 << 3;
pub const BSY: u32 = 1 << 4;

/// 24 iterations.
const CR_RESET: u32 = 0x18;

/// "SQRT calculations require 16 clocks" (section 31.2).
const SQRT_CYCLES: u64 = 16;

/// The registers, with the reset values of section 31.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "THETA", offset: reg::THETA, reset: Some(0) },
    ModelledRegister { name: "SIN", offset: reg::SIN, reset: Some(0) },
    ModelledRegister { name: "COS", offset: reg::COS, reset: Some(0) },
    ModelledRegister { name: "X", offset: reg::X, reset: Some(0) },
    ModelledRegister { name: "Y", offset: reg::Y, reset: Some(0) },
    ModelledRegister { name: "MOD", offset: reg::MOD, reset: Some(0) },
    ModelledRegister { name: "ARCTAN", offset: reg::ARCTAN, reset: Some(0) },
    ModelledRegister { name: "DSP_RAD", offset: reg::RAD, reset: Some(0) },
    ModelledRegister { name: "DSP_SQRT", offset: reg::SQRT, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// Add the coprocessor.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[sqrt_irq, irq] = description.interrupts.as_slice() else {
        panic!("the coprocessor has two interrupts")
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        sqrt_irq,
        cr: CR_RESET,
        flags: 0,
        operands: [Some(0); 3],
        written: [false; 2],
        results: None,
        ends: None,
        radicand: 0,
        root: 0,
        root_ends: None,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the calculations.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let ends = cx.access(|regs, bus| {
            regs.settle(bus);
            [regs.ends, regs.root_ends]
        });
        let ends = ends.into_iter().flatten().map(|ends| cx.until(ends));
        first(ends.chain([cx.written()])).await;
    }
}

/// What the CORDIC calculates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Function {
    /// The sine and the cosine.
    Rotate,
    /// The arctangent and the modulus.
    Vector,
}

/// The width of an operand or a result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Width {
    /// q1.31.
    Word,
    /// q1.23, with the sign in the upper 8 bits (section 31.4.1).
    Vector,
    /// q1.15.
    Half,
}

impl Width {
    /// The width that `bit` of CORDIC_CR selects, ARGSIZE or RESSIZE.
    fn new(cr: u32, function: Function, bit: u32) -> Width {
        match function {
            Function::Vector if cr & VECSIZE != 0 => Width::Vector,
            _ if cr & bit != 0 => Width::Half,
            _ => Width::Word,
        }
    }

    /// The operand in the engine's bits.
    fn operand(self, value: u32) -> Result<i64, PeripheralFault> {
        let word = value.cast_signed();
        Ok(match self {
            Width::Word => i64::from(word) >> (31 - engine::FRACTION),
            Width::Vector if word << 8 >> 8 != word => {
                return refused("an operand of 24 bits without its sign in the upper 8 (VECSIZE)");
            }
            Width::Vector => i64::from(word),
            Width::Half => i64::from(word << 16 >> 16) << (engine::FRACTION - 15),
        })
    }

    /// The register that has `value`. Section 31.4.3: the upper half is the
    /// "sign bit" of a result of 16 bits.
    fn result(self, value: i64) -> u32 {
        let value = value as i32;
        let value = match self {
            Width::Word => value << (31 - engine::FRACTION),
            Width::Vector => value,
            Width::Half => value >> (engine::FRACTION - 15),
        };
        value.cast_unsigned()
    }
}

/// The results of a calculation.
#[derive(Clone, Copy, Debug)]
struct Results {
    function: Function,
    width: Width,
    /// The sine and the cosine, or the arctangent and the modulus, which has
    /// none after an overflow.
    values: [Option<i64>; 2],
}

/// The registers and the calculations under way.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    sqrt_irq: u32,
    /// CORDIC_CR without START.
    cr: u32,
    /// CORDIC_SR without BSY.
    flags: u32,
    /// CORDIC_THETA, CORDIC_X and CORDIC_Y, unless written while BSY was set.
    operands: [Option<u32>; 3],
    /// CORDIC_X and CORDIC_Y were written since the last calculation, with
    /// START_MODE clear.
    written: [bool; 2],
    /// Of the calculation under way or the last one.
    results: Option<Results>,
    /// The cycle at which the calculation under way ends.
    ends: Option<u64>,
    radicand: u32,
    root: u32,
    root_ends: Option<u64>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const X: usize = 1;
const Y: usize = 2;

impl Regs {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the CORDIC with its clock disabled in RCC_AHBENR");
        }
        if size != Size::Word {
            return refused("an access to the CORDIC narrower than a word");
        }
        Ok(())
    }

    /// Set the flags of the calculations that have ended.
    fn settle(&mut self, cx: &mut BusCx) {
        let is_over = |ends: &mut u64| *ends <= cx.cycle;
        if self.ends.take_if(is_over).is_some() {
            self.flags |= CCFF;
            let overflows = self.results.is_some_and(|results| results.values[1].is_none());
            self.flags |= if overflows { ACEF } else { 0 };
        }
        if self.root_ends.take_if(is_over).is_some() {
            self.flags |= SCFF;
        }
        self.hold(cx);
    }

    /// Have RCC refuse to stop the clock during a calculation.
    fn hold(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().gates.hold(self.gate, self.is_running());
    }

    fn is_running(&self) -> bool {
        self.ends.is_some() || self.root_ends.is_some()
    }

    fn function(&self) -> Function {
        if self.cr & CORDIC_MODE != 0 { Function::Rotate } else { Function::Vector }
    }

    /// Refuse what tells whether one of CORDIC_X and CORDIC_Y starts a
    /// calculation.
    fn starts_check(&self) -> Result<(), PeripheralFault> {
        if self.written[0] != self.written[1] {
            return refused(
                "the CORDIC after a write of one of CORDIC_X and CORDIC_Y alone, with START_MODE \
                 clear",
            );
        }
        Ok(())
    }

    fn start(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let iterations = (self.cr & ITERATION) as usize;
        if !(1..=engine::ITERATIONS).contains(&iterations) {
            return refused("a calculation with ITERATION outside 1 to 24 in CORDIC_CR");
        }
        let function = self.function();
        let width = Width::new(self.cr, function, ARGSIZE);
        let operand = |index: usize| match self.operands[index] {
            Some(value) => width.operand(value),
            None => refused("a calculation with an operand that was written while BSY was set"),
        };
        let values = match function {
            Function::Rotate => engine::sine_and_cosine(operand(0)?, iterations).map(Some),
            Function::Vector => {
                let vector = [operand(X)?, operand(Y)?];
                if vector[0] <= 0 {
                    return refused("an arctangent of the CORDIC with an x that is not positive");
                }
                match engine::arctangent_and_modulus(vector, iterations) {
                    Some(values) => values.map(Some),
                    None => [Some(0), None],
                }
            }
        };
        let width = Width::new(self.cr, function, RESSIZE);
        self.results = Some(Results { function, width, values });
        self.ends = Some(cx.cycle + iterations as u64);
        self.written = [false; 2];
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let starts = value & START != 0;
        let value = value & !START;
        if value & !(SETTINGS | INTERRUPTS) != 0 {
            return refused("a reserved bit of CORDIC_CR");
        }
        if (value ^ self.cr) & SETTINGS != 0 {
            if self.ends.is_some() {
                return refused("changing the settings in CORDIC_CR while BSY is set");
            }
            self.starts_check()?;
        }
        self.cr = value;
        // With BSY set, it has no effect.
        if !starts || self.ends.is_some() {
            return Ok(());
        }
        if value & START_MODE == 0 {
            return refused("START in CORDIC_CR with START_MODE clear");
        }
        self.start(cx)
    }

    /// Write CORDIC_THETA, CORDIC_X or CORDIC_Y.
    fn operand_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.ends.is_some() {
            cx.report(Finding::busy(cx.time(), "the CORDIC, which has not finished"));
            self.flags |= CCEF;
            self.operands[index] = None;
            return Ok(());
        }
        self.operands[index] = Some(value);
        if self.cr & START_MODE != 0 {
            return Ok(());
        }
        match (self.function(), index) {
            (Function::Rotate, 0) => self.start(cx),
            (Function::Vector, X | Y) => {
                self.written[index - X] = true;
                if self.written == [true; 2] { self.start(cx) } else { Ok(()) }
            }
            _ => refused(
                "a write of an operand of the function that CORDIC_MODE does not select, with \
                 START_MODE clear",
            ),
        }
    }

    /// A result of `function`, the first or the second.
    fn result(
        &self,
        function: Function,
        index: usize,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.starts_check()?;
        if self.ends.is_some() {
            return refused("reading a result of the CORDIC while BSY is set");
        }
        let Some(results) = self.results else { return Ok(0) };
        if results.function != function {
            return refused("reading a result of the CORDIC after one of its other function");
        }
        if results.width != Width::new(self.cr, function, RESSIZE) {
            return refused("reading a result of the CORDIC in another width than it was made for");
        }
        match results.values[index] {
            Some(value) => Ok(results.width.result(value)),
            None => {
                let what = "CORDIC_MOD after an overflow";
                cx.report(Finding::undefined_register(cx.time(), what));
                Ok(0)
            }
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.settle(cx);
        let operand = |index: usize| match self.operands[index] {
            Some(value) => Ok(value),
            None => refused("reading an operand that was written while BSY was set"),
        };
        match addr - self.base {
            // START is set until the calculation that it started ends.
            reg::CR if self.ends.is_some() && self.cr & START_MODE != 0 => Ok(self.cr | START),
            reg::CR => Ok(self.cr),
            reg::THETA => operand(0),
            reg::X => operand(X),
            reg::Y => operand(Y),
            reg::SIN => self.result(Function::Rotate, 0, cx),
            reg::COS => self.result(Function::Rotate, 1, cx),
            reg::ARCTAN => self.result(Function::Vector, 0, cx),
            reg::MOD => self.result(Function::Vector, 1, cx),
            reg::RAD => Ok(self.radicand),
            reg::SQRT if self.root_ends.is_some() => {
                refused("reading DSP_SQRT before the square root is there")
            }
            // Section 31.4.10: "symbol extension when read out".
            reg::SQRT => Ok(i32::from(self.root as i16).cast_unsigned()),
            reg::SR => {
                self.starts_check()?;
                Ok(self.flags | if self.ends.is_some() { BSY } else { 0 })
            }
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.settle(cx);
        match addr - self.base {
            reg::CR => self.cr_write(value, cx)?,
            reg::THETA => self.operand_write(0, value, cx)?,
            reg::X => self.operand_write(X, value, cx)?,
            reg::Y => self.operand_write(Y, value, cx)?,
            reg::RAD if self.root_ends.is_some() => {
                return refused("a write of DSP_RAD while the square root of another runs");
            }
            reg::RAD => {
                (self.radicand, self.root) = (value, value.isqrt());
                self.root_ends = Some(cx.cycle + SQRT_CYCLES);
            }
            reg::SR => self.flags &= value,
            reg::SIN | reg::COS | reg::MOD | reg::ARCTAN | reg::SQRT => {
                return refused("a write to a result of the CORDIC, which is read-only");
            }
            offset => return Err(self.names.no_model(offset)),
        }
        self.hold(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        let raises = |flag: u32, mask: u32| self.flags & flag != 0 && self.cr & mask == 0;
        let cordic = self.cr & CORDIC_INT != 0
            && (raises(CCFF, CORDIC_INT_MASK)
                || raises(CCEF, CORDIC_ERROR_INT_MASK)
                || raises(ACEF, ARCTAN_MOD_OV_MASK));
        let root = self.cr & SQRT_INT != 0 && raises(SCFF, SQRT_INT_MASK);
        u64::from(cordic) << self.irq | u64::from(root) << self.sqrt_irq
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let is_running =
            [self.ends, self.root_ends].into_iter().flatten().any(|ends| cx.cycle < ends);
        if mode.is_some() && is_running {
            return refused("Stop mode while the CORDIC calculates");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
