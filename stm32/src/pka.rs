//! The public key accelerator (PKA) of the STM32U5: RM0456 rev 7 chapter 53.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function ends the operations. An operation takes its
//! operands from the RAM as it starts, and its results are there as it ends,
//! after the time of the manual's tables. It calculates with the big integers
//! of `num-bigint`.
//!
//! A tamper resets the PKA, whose RAM then cannot be used until TAMP lets go of
//! it (see `crate::tamp::u5`).
//!
//! After a reset the PKA clears its RAM, for 667 cycles in which it has its
//! clock. INITOK rises a while after EN, once the RNG gives numbers and the
//! SAES, if it has its clock, is not busy.
//!
//! A word of the RAM that the manual does not say the content of, such as after
//! an operation was aborted, is a fault when it is read or used before it is
//! written.
// TODO: measure on hardware:
//
// - how long INITOK takes, a stand-in here, and whether it rises by itself once the RNG gives
//   numbers, as here, or needs EN to be set again
// - whether clearing EN clears the flags of PKA_SR, which the model keeps
// - which flag an access to the RAM sets while it is cleared. The model takes RAMERRF
// - what the operations leave in the RAM besides their results
//!
//! Operands that the tables rule out are faults, as the PKA "assumes their
//! correctness". So are:
//!
//! - a point that is not on its curve in a protected operation, which is an
//!   event for TAMP
//! - writes of PKA_CR during a protected operation, but for one that clears EN
//! - Stop mode during an operation
//! - offsets between the registers and the RAM
//! - accesses narrower than a word, for which "an AHB bus error is generated"
//!   (section 53.2).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;

use crate::gate::{Gate, Hold};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, tamp};

mod curve;
mod memory;
mod operation;
mod times;

use memory::{Memory, Output};
use operation::{Operation, Outcome};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const CLRFR: u32 = 0x08;
}

/// The offset of the RAM, section 53.7.4.
pub const RAM: u32 = 0x400;
const RAM_END: u32 = RAM + 4 * memory::WORDS as u32;

// PKA_CR, section 53.7.1.
pub const EN: u32 = 1 << 0;
pub const START: u32 = 1 << 1;
pub const MODE: u32 = 0x3F << 8;

// PKA_SR, section 53.7.2.
pub const INITOK: u32 = 1 << 0;
pub const BUSY: u32 = 1 << 16;
/// The flags, which PKA_CR has the enable bits of and PKA_CLRFR the clear bits,
/// at the same places.
pub const PROCENDF: u32 = 1 << 17;
pub const RAMERRF: u32 = 1 << 19;
pub const ADDRERRF: u32 = 1 << 20;
pub const OPERRF: u32 = 1 << 21;
const FLAGS: u32 = PROCENDF | RAMERRF | ADDRERRF | OPERRF;

/// The cycles that clearing the RAM takes, section 53.3.3.
const CLEARING: u64 = 667;
/// The cycles from EN to INITOK, a stand-in.
const INITIALIZATION: u64 = 256;

/// The peripheral, in the finding of its clock being off while it works.
const BY: &str = "a PKA";

/// The registers of the PKA, with the reset values of section 53.7.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CLRFR", offset: reg::CLRFR, reset: Some(0) },
];

/// Add the PKA.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the PKA has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        gate: cx.gate(&description.name),
        rng_gate: cx.gate("RNG"),
        saes_gate: cx.gate("SAES"),
        cr: 0,
        flags: 0,
        initialization: None,
        is_initialized: false,
        clearing: Some(CLEARING),
        memory: Memory::cleared(),
        losses: 0,
        running: None,
        told: Hold::Idle,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the operations.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(Regs::settle);
        let ends = cx.regs(|regs| regs.running.as_ref().map(|running| running.ends));
        first([cx.written()].into_iter().chain(ends.map(|ends| cx.until(ends)))).await;
    }
}

/// An operation, whose results are known as it starts.
#[derive(Clone, Debug)]
struct Running {
    ends: u64,
    is_protected: bool,
    outputs: Vec<Output>,
    spoilt: Option<(u32, u32)>,
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    gate: Gate,
    rng_gate: Gate,
    saes_gate: Gate,
    /// PKA_CR, but for START.
    cr: u32,
    /// The flags of PKA_SR.
    flags: u32,
    /// When INITOK may rise, once EN is set.
    initialization: Option<u64>,
    /// INITOK.
    is_initialized: bool,
    /// Until when the RAM is cleared.
    clearing: Option<u64>,
    memory: Memory,
    /// [`Shared::pka_ram_losses`] as the PKA saw it last.
    losses: u32,
    running: Option<Running>,
    /// What the gate knows of the PKA.
    told: Hold,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// Take what happened until `cx.cycle`.
    fn settle(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        if shared.u5.pka_ram_losses != self.losses {
            (self.memory, self.losses) = (Memory::unknown(), shared.u5.pka_ram_losses);
        }
        self.clearing = self.clearing.filter(|&ends| cx.cycle < ends);
        if self.initialization.is_some_and(|ready| cx.cycle >= ready) && self.has_numbers(cx) {
            (self.initialization, self.is_initialized) = (None, true);
        }
        if let Some(running) = self.running.take_if(|running| cx.cycle >= running.ends) {
            // Section 53.3.4: the secrets "are automatically erased when PKA
            // RAM is cleared at the end of the protected operations".
            if running.is_protected {
                self.memory = Memory::cleared();
            }
            if let Some((at, bits)) = running.spoilt {
                self.memory.spoil(at, bits);
            }
            running.outputs.iter().for_each(|output| self.memory.store(output));
            self.flags |= PROCENDF;
        }
        let hold = if self.running.is_some() { Hold::Working(BY) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// Section 53.7.2: "When RNG is not able to output proper random numbers or
    /// when SAES is using the RNG bus, INITOK remains at 0."
    fn has_numbers(&self, cx: &mut BusCx) -> bool {
        let is_saes_on = self.saes_gate.is_on(cx);
        let is_rng_on = self.rng_gate.is_on(cx);
        let shared = cx.shared::<Shared>();
        is_rng_on && shared.u5.rng_has_numbers && !(is_saes_on && shared.u5.saes.is_busy())
    }

    fn cr_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if value & !(FLAGS | MODE | START | EN) != 0 {
            return refused("a reserved bit of PKA_CR");
        }
        // Sections 53.4.6, 53.4.15 and 53.4.16: "Once this operation is started
        // PKA control register and PKA memory is no more available."
        if value & EN != 0 && self.running.as_ref().is_some_and(|running| running.is_protected) {
            return refused("a write of PKA_CR during a protected operation that leaves EN set");
        }
        // Section 53.3.6: "When the PKA is in the process of clearing its
        // memory, the EN bit cannot be set."
        let en = if self.clearing.is_some() { 0 } else { value & EN };
        let operation = Operation::from_mode((value & MODE) >> MODE.trailing_zeros());
        if en != 0 && operation.is_none() {
            self.flags |= OPERRF;
        }
        // Section 53.3.7: "While the flag is set, writes to the MODE[5:0]
        // bitfield are ignored."
        let mode = if self.flags & OPERRF != 0 { self.cr } else { value } & MODE;
        let was_enabled = self.cr & EN != 0;
        self.cr = value & FLAGS | mode | en;
        if en == 0 {
            self.disable(cycle);
        } else if !was_enabled {
            self.initialization = Some(cycle + INITIALIZATION);
        }
        // Section 53.7.2: without INITOK "START bit cannot be set". Section
        // 53.7.1: "START is ignored if PKA is busy." Section 53.3.7: OPERRF
        // "must be cleared before a new operation is initiated".
        let is_ready = self.is_initialized && self.running.is_none() && self.flags & OPERRF == 0;
        match operation {
            Some(operation) if value & START != 0 && is_ready => self.start(operation, cycle),
            _ => Ok(()),
        }
    }

    fn start(&mut self, operation: Operation, cycle: u64) -> Result<(), PeripheralFault> {
        let Outcome { cycles, outputs, spoilt } = operation.outcome(&self.memory)?;
        let is_protected = operation.is_protected();
        self.running = Some(Running { ends: cycle + cycles, is_protected, outputs, spoilt });
        Ok(())
    }

    /// Section 53.3.6: after an abort "the content of the PKA memory is not
    /// guaranteed", but the protected operations have it cleared.
    fn disable(&mut self, cycle: u64) {
        (self.initialization, self.is_initialized) = (None, false);
        match self.running.take() {
            Some(running) if running.is_protected => {
                (self.memory, self.clearing) = (Memory::cleared(), Some(cycle + CLEARING));
            }
            Some(_) => self.memory = Memory::unknown(),
            None => {}
        }
    }

    fn status(&self) -> u32 {
        self.flags
            | if self.is_initialized { INITOK } else { 0 }
            | if self.running.is_some() { BUSY } else { 0 }
    }

    /// Whether the word of the RAM at `offset` is accessible. If it is not, the
    /// access sets a flag.
    ///
    /// Section 53.3.7: while RAMERRF is set, "reads form the PKA RAM return 0
    /// and writes are ignored".
    fn is_ram_open(&mut self, offset: u32) -> bool {
        if offset >= RAM_END {
            self.flags |= ADDRERRF;
            return false;
        }
        if self.running.is_some() || self.clearing.is_some() {
            self.flags |= RAMERRF;
        }
        self.flags & RAMERRF == 0
    }

    /// The offset of `addr`, if `size` is a word.
    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Word {
            return refused("an access to the PKA that is not of a word");
        }
        Ok(addr - self.base)
    }

    /// Refuse what needs the RAM while TAMP blocks it: "PKA peripheral: reset,
    /// with memory use blocked (meaning PKA not usable)" (section 3.7.3).
    fn blocked_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().u5.srams.blocks_secrets(cx.cycle) {
            return refused("the use of the PKA while TAMP blocks or erases the device secrets");
        }
        Ok(())
    }

    /// Put back all but the losses of the RAM, which a reset clears.
    fn put_back(&mut self, initial: &Self, cx: &mut BusCx) {
        self.clone_from(initial);
        self.losses = cx.shared::<Shared>().u5.pka_ram_losses;
        self.clearing = Some(cx.cycle + CLEARING);
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.settle(cx);
        match offset {
            reg::CR => Ok(self.cr),
            reg::SR => Ok(self.status()),
            reg::CLRFR => Ok(0),
            RAM.. => {
                self.blocked_check(cx)?;
                if self.is_ram_open(offset) { self.memory.word(offset) } else { Ok(0) }
            }
            _ => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.settle(cx);
        match offset {
            reg::CR => {
                if value & EN != 0 {
                    self.blocked_check(cx)?;
                }
                self.cr_write(value, cx.cycle)?;
            }
            // Read-only.
            reg::SR => {}
            reg::CLRFR if value & !FLAGS != 0 => return refused("a reserved bit of PKA_CLRFR"),
            reg::CLRFR => self.flags &= !value,
            RAM.. => {
                self.blocked_check(cx)?;
                if self.is_ram_open(offset) {
                    self.memory.word_write(offset, value);
                }
            }
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 53.6, table 530.
    fn interrupts(&self, _: u64) -> u64 {
        if self.cr & self.flags != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.settle(cx);
        if mode.is_some() && self.running.is_some() {
            return refused("Stop mode during an operation of the PKA");
        }
        Ok(false)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.put_back(initial, cx);
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.put_back(initial, cx);
        Ok(())
    }

    /// TAMP erases the RAM, and resets the rest (section 3.7.3).
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        assert_eq!(signal, tamp::u5::ERASE, "only TAMP signals the PKA");
        let initial = Regs {
            cr: 0,
            flags: 0,
            initialization: None,
            is_initialized: false,
            memory: Memory::cleared(),
            running: None,
            told: Hold::Idle,
            ..self.clone()
        };
        self.reset_alone(&initial, cx)
    }
}

#[cfg(test)]
mod tests;
