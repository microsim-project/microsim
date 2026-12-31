//! The interrupt controller. DS40002204A chapter 13.
//!
//! It chooses the interrupt that the CPU takes, and keeps the levels that are
//! executing, which RETI returns from.
//!
//! Not settled: whether the compact vector table changes what LVL0PRI holds
//! under round robin scheduling, so the two together fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

use super::description::ModelledRegister;

const CTRLA: u32 = 0;
const STATUS: u32 = 1;
const LVL0PRI: u32 = 2;
const LVL1VEC: u32 = 3;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: Some(0) },
    ModelledRegister { name: "LVL0PRI", offset: LVL0PRI, reset: Some(0) },
    ModelledRegister { name: "LVL1VEC", offset: LVL1VEC, reset: Some(0) },
];

/// The bits of CTRLA. Section 13.5.1.
const IVSEL: u8 = 1 << 6;
const CVT: u8 = 1 << 5;
const LVL0RR: u8 = 1 << 0;

/// The bits of CTRLA that CCP protects. Table 13-3.
pub const PROTECTED: u8 = IVSEL | CVT;

/// The non-maskable interrupt's vector. Section 13.3.2.4.3: "IVEC1 is the NMI
/// vector".
pub const NMI: u32 = 1;

/// An interrupt's priority level, from the lowest. Table 13-2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Normal,
    High,
    NonMaskable,
}

impl Level {
    /// Its flag in STATUS: LVL0EX, LVL1EX or NMIEX. Section 13.5.2.
    fn flag(self) -> u8 {
        match self {
            Level::Normal => 1 << 0,
            Level::High => 1 << 1,
            Level::NonMaskable => 1 << 7,
        }
    }
}

/// The CPU has entered a handler: its vector and its level's flag.
const ENTERED: u32 = 0;
/// The CPU has executed RETI.
const RETURNED: u32 = 1;

/// What tells the controller that the CPU has executed RETI.
pub const RETI: Signal = Signal { number: RETURNED, data: [0; 2] };

/// An interrupt for the CPU to take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupt {
    pub vector: u32,
    pub level: Level,
}

impl Interrupt {
    /// What tells the controller that the CPU has entered its handler.
    pub fn entered(self) -> Signal {
        Signal { number: ENTERED, data: [self.vector, self.level.flag().into()] }
    }
}

/// The interrupt controller.
#[derive(Clone, Debug)]
pub struct Cpuint {
    base: u32,
    ctrla: u8,
    status: u8,
    lvl0pri: u8,
    lvl1vec: u8,
}

impl Cpuint {
    pub fn new(base: u16) -> Cpuint {
        Cpuint { base: base.into(), ctrla: 0, status: 0, lvl0pri: 0, lvl1vec: 0 }
    }

    /// CTRLA.
    pub fn control(&self) -> u8 {
        self.ctrla
    }

    /// Which of the interrupts requested on `lines`, one bit for each vector,
    /// the CPU takes next, if any is of a higher level than what is executing.
    /// Section 13.3.2.4.
    pub fn choose(&self, lines: u64) -> Option<Interrupt> {
        let requested = |vector: u32| vector < 64 && lines >> vector & 1 != 0;
        let high = u32::from(self.lvl1vec);
        let interrupt = if requested(NMI) {
            Interrupt { vector: NMI, level: Level::NonMaskable }
        } else if high != 0 && requested(high) {
            Interrupt { vector: high, level: Level::High }
        } else {
            // The vector after LVL0PRI comes first, and that itself last.
            let after = |vector: &u32| (vector + 255 - u32::from(self.lvl0pri)) % 256;
            let vector = (0..64).filter(|&vector| requested(vector)).min_by_key(after)?;
            Interrupt { vector, level: Level::Normal }
        };
        let higher = u8::MAX << interrupt.level.flag().trailing_zeros();
        (self.status & higher == 0).then_some(interrupt)
    }

    /// The word address of the vector of `interrupt`, on a chip whose
    /// application section starts at the word `application` and whose vectors
    /// take `words` each. Sections 13.3.2.5 and 13.5.1.
    pub fn vector_address(&self, interrupt: Interrupt, application: u32, words: u32) -> u32 {
        let section = if self.ctrla & IVSEL != 0 { 0 } else { application };
        let entry = match interrupt.level {
            _ if self.ctrla & CVT == 0 => interrupt.vector,
            Level::NonMaskable => 1,
            Level::High => 2,
            Level::Normal => 3,
        };
        section + entry * words
    }
}

impl MemoryMapped for Cpuint {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match addr - self.base {
            CTRLA => self.ctrla,
            STATUS => self.status,
            LVL0PRI => self.lvl0pri,
            _ => self.lvl1vec,
        };
        Ok(value.into())
    }

    /// The chip has left the protected bits of CTRLA as they were unless CCP
    /// allows the change.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        match addr - self.base {
            CTRLA if value & (CVT | LVL0RR) == CVT | LVL0RR => {
                return Err(PeripheralFault::Unmodelled {
                    what: "round robin scheduling with the compact vector table \
                           (CPUINT.CTRLA.LVL0RR and CVT)",
                });
            }
            CTRLA => self.ctrla = value & (IVSEL | CVT | LVL0RR),
            // Read-only.
            STATUS => {}
            LVL0PRI => self.lvl0pri = value,
            _ => self.lvl1vec = value,
        }
        Ok(())
    }
}

impl Peripheral for Cpuint {
    fn poll(&mut self, _: &mut BusCx) {}

    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        match signal {
            Signal { number: ENTERED, data: [vector, flag] } => {
                self.status |= flag as u8;
                // "stores the last acknowledged interrupt vector number".
                if self.ctrla & LVL0RR != 0 && flag as u8 == Level::Normal.flag() {
                    self.lvl0pri = vector as u8;
                }
            }
            // The highest level that is executing.
            _ => {
                if let Some(highest) = self.status.checked_ilog2() {
                    self.status &= !(1 << highest);
                }
            }
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Cpuint { base: self.base, ctrla: 0, status: 0, lvl0pri: 0, lvl1vec: 0 };
        Ok(())
    }
}

#[cfg(test)]
mod tests;
