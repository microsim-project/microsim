//! The control and status registers of the ESP-RISC-V CPU.
//!
//! ESP32-C3 TRM 1.4, section 1.4.

use super::counter::Counter;
use super::pmp::{self, Pmp};
use super::trigger::{TCONTROL, TDATA1, TDATA2, TSELECT, Triggers};

/// The CSR addresses. Section 1.4.1.
mod addr {
    /// Not in the manual. See [`Csrs::access`](super::Csrs::access).
    pub const USTATUS: u16 = 0x000;
    pub const MSTATUS: u16 = 0x300;
    pub const MISA: u16 = 0x301;
    pub const MTVEC: u16 = 0x305;
    pub const MSCRATCH: u16 = 0x340;
    pub const MEPC: u16 = 0x341;
    pub const MCAUSE: u16 = 0x342;
    pub const MTVAL: u16 = 0x343;
    pub const DCSR: u16 = 0x7B0;
    pub const DSCRATCH1: u16 = 0x7B3;
    pub const MPCER: u16 = 0x7E0;
    pub const MPCMR: u16 = 0x7E1;
    pub const MPCCR: u16 = 0x7E2;
    /// The performance counter for U-mode. Not in the manual.
    pub const UPCER: u16 = 0x800;
    pub const UPCMR: u16 = 0x801;
    pub const UPCCR: u16 = 0x802;
    pub const CPU_GPIO_OEN: u16 = 0x803;
    pub const CPU_GPIO_OUT: u16 = 0x805;
    pub const MVENDORID: u16 = 0xF11;
    pub const MARCHID: u16 = 0xF12;
    pub const MIMPID: u16 = 0xF13;
    pub const MHARTID: u16 = 0xF14;
}

use addr::*;

// The fields of mstatus. Register 1.5.
/// UIE, the only field of ustatus. Not in the manual. See [`Csrs::access`].
pub const MSTATUS_UIE: u32 = 1 << 0;
pub const MSTATUS_MIE: u32 = 1 << 3;
pub const MSTATUS_MPIE: u32 = 1 << 7;
/// MPP. "Only lower bit is writable. Write to the higher bit is ignored as it
/// is directly tied to the lower bit."
pub const MSTATUS_MPP: u32 = 0b11 << 11;
const MSTATUS_MPP_LOW: u32 = 1 << 11;
pub const MSTATUS_TW: u32 = 1 << 21;

/// mtvec's MODE, which is always vectored, and its BASE. Register 1.7.
const MTVEC_MODE: u32 = 1;
const MTVEC_BASE: u32 = !0xFF;

/// mcause's Interrupt Flag and Exception Code. Register 1.10.
pub const MCAUSE_INTERRUPT: u32 = 1 << 31;
const MCAUSE_CODE: u32 = 0x1F;

/// misa: RV32 with the extensions C, I, M and U. Register 1.6.
const MISA_VALUE: u32 = 0x4010_1104;

// Registers 1.1 to 1.4.
const MVENDORID_VALUE: u32 = 0x0000_0612;
const MARCHID_VALUE: u32 = 0x8000_0001;
const MIMPID_VALUE: u32 = 0x0000_0001;

/// How a CSR instruction changes a CSR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Update {
    /// It does not write.
    None,
    Write(u32),
    Set(u32),
    Clear(u32),
}

/// Why a CSR access is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The instruction is illegal.
    Illegal,
    /// It reaches something that is not modelled.
    Unmodelled(&'static str),
    /// The manual does not say what it does.
    Undefined(&'static str),
}

/// The state of the CSRs.
#[derive(Clone, Debug)]
pub struct Csrs {
    pub mstatus: u32,
    /// The base of the vector table.
    pub mtvec: u32,
    mscratch: u32,
    pub mepc: u32,
    pub mcause: u32,
    pub mtval: u32,
    pub pmp: Pmp,
    pub triggers: Triggers,
    /// The performance counter, which U-mode can access too, by the CSRs 0x800
    /// to 0x802.
    ///
    /// The manual does not list those. ESP-IDF's `rv_utils.h` calls 0x802
    /// `CSR_PCCR_USER`. Espressif's QEMU has a counter of its own for them. But
    /// the boot ROM of the ESP32-C3 turns on the one at 0x800, and ESP-IDF's
    /// boot loader waits for mpccr to count without turning it on, so they are
    /// one here. On an ESP32-C3 of revision 0.4, 0x802 reads on with what mpccr
    /// counts.
    counter: Counter,
}

impl Csrs {
    /// The CSRs after a reset at cycle `now`.
    pub fn new(now: u64) -> Csrs {
        Csrs {
            mstatus: 0,
            mtvec: 0,
            mscratch: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            pmp: Pmp::default(),
            triggers: Triggers::default(),
            counter: Counter::new(now),
        }
    }

    /// Count `n` instructions, in each of which `events` occurred.
    #[inline]
    pub fn instructions_count(&mut self, events: u32, n: u64) {
        self.counter.instructions(events, n);
    }

    /// Leave the cycles from `start` to `end`, in which the core slept, out of
    /// the counters.
    pub fn cycles_skip(&mut self, start: u64, end: u64) {
        self.counter.cycles_skip(start, end);
    }

    /// Access CSR `addr` at cycle `now`: read it, update it, and return what it
    /// read. With U-mode's privilege if `user`.
    ///
    /// The access is checked before anything changes, so that one that is
    /// refused has no effect.
    ///
    /// The manual has no ustatus, and a misa without user-level interrupts. But
    /// the ESP32-C3's boot ROM writes 0 to it as it starts and then sets its
    /// UIE. Measured on an ESP32-C3 of revision 0.4, ustatus and mstatus both
    /// read 1 in bit 0 after that, so the bit is one and the same. A write of
    /// mstatus writes it too, as in the draft of the N extension. Nothing is
    /// known of what it does. A write of another bit is undefined.
    pub fn access(
        &mut self,
        addr: u16,
        update: Update,
        user: bool,
        now: u64,
    ) -> Result<u32, Refused> {
        // Bits 9 and 8 of its address are the lowest privilege that can access
        // a CSR. RISC-V privileged architecture 20211203, section 2.1.
        if user && addr >> 8 & 0b11 != 0 {
            return Err(Refused::Illegal);
        }
        let old = self.read(addr, now)?;
        let new = match update {
            Update::None => return Ok(old),
            Update::Write(value) => value,
            Update::Set(bits) => old | bits,
            Update::Clear(bits) => old & !bits,
        };
        self.write(addr, new, now)?;
        Ok(old)
    }

    fn read(&self, addr: u16, now: u64) -> Result<u32, Refused> {
        Ok(match addr {
            USTATUS => self.mstatus & MSTATUS_UIE,
            MSTATUS => self.mstatus,
            MISA => MISA_VALUE,
            MTVEC => self.mtvec | MTVEC_MODE,
            MSCRATCH => self.mscratch,
            MEPC => self.mepc,
            MCAUSE => self.mcause,
            MTVAL => self.mtval,
            pmp::PMPCFG0..=pmp::PMPCFG3 | pmp::PMPADDR0..=pmp::PMPADDR15 => self.pmp.read(addr),
            MPCER | UPCER => self.counter.events(),
            MPCMR | UPCMR => self.counter.mode(),
            MPCCR | UPCCR => self.counter.read(now),
            MVENDORID => MVENDORID_VALUE,
            MARCHID => MARCHID_VALUE,
            MIMPID => MIMPID_VALUE,
            MHARTID => 0,
            TSELECT | TDATA1 | TDATA2 | TCONTROL => self.triggers.read(addr),
            DCSR..=DSCRATCH1 => return Err(Refused::Unmodelled("a CSR of the debug mode")),
            CPU_GPIO_OEN..=CPU_GPIO_OUT => {
                return Err(Refused::Unmodelled("a CSR of the CPU's own GPIO"));
            }
            _ => {
                return Err(Refused::Undefined(
                    "a CSR that the ESP32-C3 Technical Reference Manual does not list",
                ));
            }
        })
    }

    fn write(&mut self, addr: u16, value: u32, now: u64) -> Result<(), Refused> {
        match addr {
            MSTATUS => {
                let mpp = if value & MSTATUS_MPP_LOW != 0 { MSTATUS_MPP } else { 0 };
                let fields = MSTATUS_UIE | MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_TW;
                self.mstatus = value & fields | mpp;
            }
            USTATUS if value & !MSTATUS_UIE == 0 => {
                self.mstatus = self.mstatus & !MSTATUS_UIE | value;
            }
            USTATUS => return Err(Refused::Undefined("a write of more than UIE to ustatus")),
            // "its fields are hardwired and thus write has no effect"
            MISA => {}
            MTVEC => self.mtvec = value & MTVEC_BASE,
            MSCRATCH => self.mscratch = value,
            // An instruction is at an even address. RISC-V privileged
            // architecture 20211203, section 3.1.14.
            MEPC => self.mepc = value & !1,
            MCAUSE => self.mcause = value & (MCAUSE_INTERRUPT | MCAUSE_CODE),
            MTVAL => self.mtval = value,
            pmp::PMPCFG0..=pmp::PMPCFG3 | pmp::PMPADDR0..=pmp::PMPADDR15 => {
                self.pmp.write(addr, value).map_err(Refused::Undefined)?;
            }
            TSELECT | TDATA1 | TDATA2 | TCONTROL => self.triggers.write(addr, value),
            MPCER | UPCER => self.counter.events_set(value, now).map_err(Refused::Unmodelled)?,
            MPCMR | UPCMR => self.counter.mode_set(value, now),
            MPCCR | UPCCR => self.counter.write(value, now),
            // "if write/set/clear operation is attempted on any of the CSRs
            // which are read-only (RO) [...] the CPU will generate illegal
            // instruction exception".
            _ => return Err(Refused::Illegal),
        }
        Ok(())
    }
}
