//! The CORDIC coprocessor of the STM32U5: RM0456 rev 7 chapter 25.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function answers a read that waits for a
//! calculation, and drives the DMA requests.
//!
//! The write of the last argument starts a calculation, which takes as many
//! cycles as PRECISION says, each for four iterations (table 209). A read of
//! CORDIC_RDATA before it ends stalls the core or the DMA. A debugger cannot
//! wait, so for one that is a fault. With a result still to be read, the
//! operation is pending, and starts as the last word of the result is read.
//! Another write of its arguments replaces it.
// TODO: measure on hardware: the cycle at which a calculation starts after the
// write (the model: at the write), and so how long a read right after it
// stalls.
//!
//! [`engine`] runs the iterations that the manual describes, so that a result
//! is as far off as after as many on the chip, within table 209. Its lowest
//! bits are the model's own, as no document has those of the chip.
//!
//! The function, its settings and the number of results are those of
//! CORDIC_CSR as the last argument is written.
//!
//! Not modelled, and a fault:
//!
//! - an argument outside the range of its function, a scale that the function
//!   does not have, a reserved function and a PRECISION of 0 (section 25.3.2)
//! - the phase of a vector of length 0
//! - a function of two arguments that is to use the ARG2 written for another.
//!   Section 25.3.6 has it keep its value only "as long as the function is not
//!   changed"
//! - changing the settings between two arguments or while an operation is
//!   pending, for which the manual has no word on which of them count
//! - ARGSIZE with NARGS, which "must be set to 0" then (section 25.4.2)
//! - reading CORDIC_RDATA without a new result, but for its reset value
//! - Stop mode while a calculation runs
//! - accesses narrower than a word (section 25.4).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;

use crate::dmamux::Requests;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription};

pub mod engine;

use engine::Function;

pub mod reg {
    pub const CSR: u32 = 0x00;
    pub const WDATA: u32 = 0x04;
    pub const RDATA: u32 = 0x08;
}

// CORDIC_CSR, section 25.4.1.
pub const FUNC: u32 = 0xF;
pub const PRECISION: u32 = 0xF << 4;
pub const SCALE: u32 = 0b111 << 8;
pub const IEN: u32 = 1 << 16;
pub const DMAREN: u32 = 1 << 17;
pub const DMAWEN: u32 = 1 << 18;
pub const NRES: u32 = 1 << 19;
pub const NARGS: u32 = 1 << 20;
pub const RESSIZE: u32 = 1 << 21;
pub const ARGSIZE: u32 = 1 << 22;
pub const RRDY: u32 = 1 << 31;
/// What a calculation takes from it.
const SETTINGS: u32 = FUNC | PRECISION | SCALE | NRES | NARGS | RESSIZE | ARGSIZE;

/// CORDIC_CSR's reset value.
const CSR_RESET: u32 = 0x50;

/// The registers of the CORDIC, with the reset values of section 25.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(CSR_RESET) },
    ModelledRegister { name: "WDATA", offset: reg::WDATA, reset: None },
    ModelledRegister { name: "RDATA", offset: reg::RDATA, reset: Some(0) },
];

/// Add the CORDIC.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the CORDIC has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        requests: Requests::named(&description.name, ["WRITE", "READ"], cx),
        csr: CSR_RESET,
        arg1: None,
        arg2: Some(i32::MAX),
        is_arg2_written: false,
        running: None,
        pending: None,
        has_run: false,
        is_stalled: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Drive the requests of the DMA, and answer a read that waits as the
/// calculation ends.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let now = cx.now();
        if cx.regs(|regs| regs.is_stalled && regs.is_ready(now)) {
            let access = cx.deferred().await;
            let answer = cx.access(Regs::result_read);
            cx.answer(access, answer);
        }
        cx.access(Regs::requests_drive);
        let ends = cx.regs(|regs| regs.running.map(|running| running.ends));
        let ends = ends.filter(|&ends| ends > now).map(|ends| cx.until(ends));
        first(ends.into_iter().chain([cx.written()])).await;
    }
}

/// A calculation, whose result is known as it starts.
#[derive(Clone, Copy, Debug)]
struct Calculation {
    cycles: u64,
    /// What CORDIC_RDATA reads, and at the second read with NRES.
    words: [u32; 2],
    /// How many reads are left of it.
    reads: usize,
}

/// A calculation from its start until its result is read.
#[derive(Clone, Copy, Debug)]
struct Running {
    calculation: Calculation,
    /// The cycle at which its result is there.
    ends: u64,
}

/// The registers and the calculations.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// The write and the read channel's.
    requests: Requests,
    /// CORDIC_CSR without RRDY.
    csr: u32,
    /// ARG1, until ARG2 is written with NARGS.
    arg1: Option<i32>,
    /// ARG2 in q1.31, if the manual says what it is.
    arg2: Option<i32>,
    is_arg2_written: bool,
    running: Option<Running>,
    pending: Option<Calculation>,
    /// There was a result, so that CORDIC_RDATA is not as after a reset.
    has_run: bool,
    /// A read of CORDIC_RDATA waits for the calculation.
    is_stalled: bool,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The number that a half-word has in q1.15, in q1.31.
fn from_q15(half: u32) -> i32 {
    (half << 16) as i32
}

impl Regs {
    /// Whether a result is there at `cycle`: RRDY.
    fn is_ready(&self, cycle: u64) -> bool {
        self.running.is_some_and(|running| cycle >= running.ends)
    }

    /// Request the DMA for the arguments while no operation is pending, and for
    /// the results while there are any (section 25.3.9).
    fn requests_drive(&mut self, cx: &mut BusCx) {
        let write = self.csr & DMAWEN != 0 && self.pending.is_none();
        let read = self.csr & DMAREN != 0 && self.is_ready(cx.cycle);
        for (driver, drive) in self.requests.changes([write, read]) {
            cx.drive(driver, drive);
        }
    }

    fn csr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let value = value & !RRDY;
        if value & !(SETTINGS | IEN | DMAREN | DMAWEN) != 0 {
            return refused("a reserved bit of CORDIC_CSR");
        }
        let changes = value ^ self.csr;
        if changes & SETTINGS != 0 && (self.arg1.is_some() || self.pending.is_some()) {
            return refused(
                "changing the settings in CORDIC_CSR between two arguments or while an operation \
                 is pending",
            );
        }
        if changes & FUNC != 0 && self.is_arg2_written {
            self.arg2 = None;
        }
        self.csr = value;
        Ok(())
    }

    /// Take a write of CORDIC_WDATA, and start a calculation once it has its
    /// arguments, or leave it pending.
    fn arguments_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let halves = self.csr & ARGSIZE != 0;
        // Section 25.3.6: "Any further access to CORDIC_WDATA while an
        // operation is pending cancels it and overwrites the data."
        self.pending = None;
        let arg1 = match (halves, self.csr & NARGS != 0, self.arg1.take()) {
            (true, true, _) => {
                return refused("two writes of CORDIC_WDATA for half-words (ARGSIZE with NARGS)");
            }
            (true, false, _) => {
                self.arg2_set(from_q15(value >> 16));
                from_q15(value)
            }
            (false, true, None) => {
                self.arg1 = Some(value as i32);
                return Ok(());
            }
            (false, true, Some(arg1)) => {
                self.arg2_set(value as i32);
                arg1
            }
            (false, false, _) => value as i32,
        };
        let calculation = self.calculate(arg1)?;
        if self.running.is_some() {
            self.pending = Some(calculation);
        } else {
            self.start(calculation, cx.cycle);
        }
        Ok(())
    }

    fn arg2_set(&mut self, arg2: i32) {
        (self.arg2, self.is_arg2_written) = (Some(arg2), true);
    }

    /// The calculation of the function in CORDIC_CSR.
    fn calculate(&self, arg1: i32) -> Result<Calculation, PeripheralFault> {
        let Some(function) = Function::new(self.csr & FUNC) else {
            return refused("a reserved function of the CORDIC (CORDIC_CSR FUNC)");
        };
        let precision = (self.csr & PRECISION) >> 4;
        if precision == 0 {
            return refused("a calculation with a PRECISION of 0, which is reserved");
        }
        let arg2 = match self.arg2 {
            Some(arg2) => arg2,
            None if function.takes_two() => {
                return refused(
                    "a function of the CORDIC on the ARG2 that was written for another one",
                );
            }
            None => 0,
        };
        let scale = (self.csr & SCALE) >> 8;
        let results = function.of([arg1, arg2], scale, 4 * precision)?;
        let (is_half, is_double) = (self.csr & RESSIZE != 0, self.csr & NRES != 0);
        let Some([res1, res2]) = results.words(is_half || is_double) else {
            return refused("the phase of a vector of length 0, which has none");
        };
        let words = if is_half {
            // Section 25.3.6: the data of a second read "must be discarded".
            let half = |result: engine::Fixed| u32::from(result.to_q15() as u16);
            [half(res1) | half(res2) << 16; 2]
        } else {
            [res1, res2].map(|result| result.to_q31() as u32)
        };
        Ok(Calculation { cycles: precision.into(), words, reads: 1 + usize::from(is_double) })
    }

    fn start(&mut self, calculation: Calculation, cycle: u64) {
        self.running = Some(Running { calculation, ends: cycle + calculation.cycles });
    }

    /// Read a word of the result that is there. The last one lets the pending
    /// operation start.
    fn result_read(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.is_stalled = false;
        let Some(Running { calculation, .. }) = &mut self.running else {
            if self.has_run {
                return refused("reading CORDIC_RDATA without a new result");
            }
            return Ok(0);
        };
        let word = calculation.words[0];
        calculation.words.swap(0, 1);
        calculation.reads -= 1;
        if calculation.reads == 0 {
            (self.running, self.has_run) = (None, true);
            if let Some(pending) = self.pending.take() {
                self.start(pending, cx.cycle);
            }
        }
        Ok(word)
    }
}

fn size_check(size: Size) -> Result<(), PeripheralFault> {
    if size == Size::Word {
        Ok(())
    } else {
        refused("an access to a register of the CORDIC that is not of a word")
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        size_check(size)?;
        match addr - self.base {
            reg::CSR => Ok(self.csr | if self.is_ready(cx.cycle) { RRDY } else { 0 }),
            reg::WDATA => refused("reading CORDIC_WDATA, which is write-only"),
            reg::RDATA if self.running.is_some() && !self.is_ready(cx.cycle) => {
                cx.defer()?;
                self.is_stalled = true;
                Ok(0)
            }
            reg::RDATA => {
                cx.wake();
                self.result_read(cx)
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
        size_check(size)?;
        match addr - self.base {
            reg::CSR => self.csr_write(value),
            reg::WDATA => self.arguments_write(value, cx),
            // Read-only.
            reg::RDATA => Ok(()),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Section 25.3.8: "an interrupt is generated whenever the RRDY flag is
    /// set".
    fn interrupts(&self, cycle: u64) -> u64 {
        if self.csr & IEN != 0 && self.is_ready(cycle) { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.running.is_some_and(|running| cx.cycle < running.ends) {
            return refused("Stop mode while the CORDIC calculates");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
