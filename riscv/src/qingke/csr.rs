//! The control and status registers of the QingKe V2A.
//!
//! QingKeV2_Processor_Manual V1.3, chapter 7.

use super::debug::{Cause, DCSR_EBREAKM, DCSR_FIXED, DCSR_STEPIE, DCSR_WRITABLE};

/// The CSR addresses. Table 7-1.
mod addr {
    pub const MSTATUS: u16 = 0x300;
    pub const MISA: u16 = 0x301;
    pub const MTVEC: u16 = 0x305;
    pub const MSCRATCH: u16 = 0x340;
    pub const MEPC: u16 = 0x341;
    pub const MCAUSE: u16 = 0x342;
    pub const DCSR: u16 = 0x7B0;
    pub const DPC: u16 = 0x7B1;
    pub const DSCRATCH0: u16 = 0x7B2;
    pub const DSCRATCH1: u16 = 0x7B3;
    /// Only the chip's manual has it: CH32V003RM V1.9 section 18.2.1.
    pub const DBGMCU_CR: u16 = 0x7C0;
    pub const INTSYSCR: u16 = 0x804;
    pub const MARCHID: u16 = 0xF12;
    pub const MIMPID: u16 = 0xF13;
}

use addr::*;

// The fields of mstatus. Table 7-5.
pub const MSTATUS_MIE: u32 = 1 << 3;
pub const MSTATUS_MPIE: u32 = 1 << 7;
/// MPP, which holds M-mode, the only one there is.
///
/// Sections 1.3 and 7.2 say that it is always 0b11. Table 7-5 gives it a reset
/// value of 0. No test on hardware settles it yet.
const MSTATUS_MPP: u32 = 0b11 << 11;
/// Whether the return from the running handler takes registers off the stack,
/// and whether that from the handler it interrupted does.
pub const MSTATUS_MPOP: u32 = 1 << 23;
pub const MSTATUS_MPPOP: u32 = 1 << 24;
const MSTATUS_POP: u32 = MSTATUS_MPOP | MSTATUS_MPPOP;

// The fields of INTSYSCR. Section 3.2.
/// HWSTKEN: the hardware saves registers as it enters a handler.
pub const INTSYSCR_HWSTKEN: u32 = 1 << 0;
/// INESTEN: an interrupt can interrupt the handler of another.
pub const INTSYSCR_INESTEN: u32 = 1 << 1;
/// EABIEN. Only the core's manual has it. CH32V003RM V1.9, section 6.5.3.1,
/// has the bit as reserved, and neither says what it does.
const INTSYSCR_EABIEN: u32 = 1 << 2;

/// DBGMCU_CR's TIM2_STOP, TIM1_STOP, WWDG_STOP and IWDG_STOP, each of which
/// stops a counter "when the core enters the debug state", which is refused
/// then. CH32V003RM V1.9 section 18.2.1.
const DBGMCU_STOPS: u32 = 0b11 << 12 | 0b11 << 8;
/// Its STANDBY and SLEEP, which keep clocks on in those modes.
const DBGMCU_CLOCKS: u32 = 1 << 2 | 1 << 0;

/// misa: RV32, with the extensions C, E and X. Section 7.2, below table 7-7.
const MISA_VALUE: u32 = 0x4080_0014;

/// marchid: "WCH-V2A". Section 7.2, below table 7-3.
///
/// Table 7-2 gives the series code as 4, which would make it 0xDC68_D881. The
/// example for the V2A has 2 there.
const MARCHID_VALUE: u32 = 0xDC68_D841;

/// mimpid: "WCH". Table 7-4.
const MIMPID_VALUE: u32 = 0xDC68_8001;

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
#[derive(Clone, Debug, Default)]
pub struct Csrs {
    /// MIE, MPIE, MPOP and MPPOP. MPP does not change.
    pub mstatus: u32,
    pub mtvec: u32,
    mscratch: u32,
    pub mepc: u32,
    pub mcause: u32,
    pub intsyscr: u32,
    /// The stop bits of DBGMCU_CR.
    // TODO: measure on hardware whether a system reset clears them, as here.
    pub dbgmcu_cr: u32,
    /// The core is in the debug mode, which alone has the CSRs of `debug`.
    pub in_debug: bool,
    pub debug: DebugCsrs,
}

/// The CSRs of the debug mode. QingKeV2 Debug Manual V1.0, tables 3-12 and
/// 3-13.
#[derive(Clone, Debug, Default)]
pub struct DebugCsrs {
    /// But for its fixed fields.
    pub dcsr: u32,
    pub dpc: u32,
    dscratch: [u32; 2],
}

/// dcsr.CAUSE.
const DCSR_CAUSE: u32 = 0b111 << 6;

impl DebugCsrs {
    pub fn cause_set(&mut self, cause: Cause) {
        self.dcsr = self.dcsr & !DCSR_CAUSE | (cause as u32) << 6;
    }
}

impl Csrs {
    /// Whether EBREAK enters the debug mode.
    pub fn ebreak_halts(&self) -> bool {
        self.debug.dcsr & DCSR_EBREAKM != 0
    }

    /// Access CSR `addr`: read it, update it, and return what it read.
    ///
    /// The access is checked before anything changes, so that one that is
    /// refused has no effect.
    pub fn access(&mut self, addr: u16, update: Update) -> Result<u32, Refused> {
        let old = self.read(addr)?;
        let new = match update {
            Update::None => return Ok(old),
            Update::Write(value) => value,
            Update::Set(bits) => old | bits,
            Update::Clear(bits) => old & !bits,
        };
        self.write(addr, new)?;
        Ok(old)
    }

    fn read(&self, addr: u16) -> Result<u32, Refused> {
        Ok(match addr {
            MSTATUS => self.mstatus | MSTATUS_MPP,
            MISA => MISA_VALUE,
            MTVEC => self.mtvec,
            MSCRATCH => self.mscratch,
            MEPC => self.mepc,
            MCAUSE => self.mcause,
            INTSYSCR => self.intsyscr,
            DBGMCU_CR => self.dbgmcu_cr,
            MARCHID => MARCHID_VALUE,
            MIMPID => MIMPID_VALUE,
            // "These registers are only accessible from Debug Mode." RISC-V
            // External Debug Support Version 0.13.2, section 4.8.
            DCSR..=DSCRATCH1 if !self.in_debug => return Err(Refused::Illegal),
            DCSR => self.debug.dcsr | DCSR_FIXED,
            DPC => self.debug.dpc,
            DSCRATCH0 => self.debug.dscratch[0],
            DSCRATCH1 => self.debug.dscratch[1],
            _ => return Err(Refused::Undefined("a CSR that the QingKe V2 manual does not list")),
        })
    }

    fn write(&mut self, addr: u16, value: u32) -> Result<(), Refused> {
        match addr {
            MSTATUS if (value ^ self.mstatus) & MSTATUS_POP != 0 => {
                return Err(Refused::Unmodelled("a change of mstatus.MPOP or MPPOP"));
            }
            MSTATUS => {
                self.mstatus = value & (MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_POP);
            }
            // Table 7-1 has misa writable, and table 7-6 its fields read-only.
            MISA => {}
            MTVEC => {
                // "The vector table base address needs to be 1KB aligned".
                // Section 2.2.
                if value & 1 != 0 && value & 0x3FC != 0 {
                    return Err(Refused::Undefined("a vector table that is not 1 KB aligned"));
                }
                self.mtvec = value;
            }
            MSCRATCH => self.mscratch = value,
            // An instruction is at an even address. RISC-V privileged
            // architecture 20211203, section 3.1.14.
            MEPC => self.mepc = value & !1,
            MCAUSE => self.mcause = value,
            INTSYSCR if value & INTSYSCR_EABIEN != 0 => {
                return Err(Refused::Unmodelled("INTSYSCR.EABIEN"));
            }
            INTSYSCR => self.intsyscr = value & (INTSYSCR_HWSTKEN | INTSYSCR_INESTEN),
            DBGMCU_CR if value & DBGMCU_CLOCKS != 0 => {
                return Err(Refused::Unmodelled("DBGMCU_CR's STANDBY or SLEEP"));
            }
            DBGMCU_CR if value & !DBGMCU_STOPS != 0 => {
                return Err(Refused::Unmodelled("a reserved bit of DBGMCU_CR"));
            }
            DBGMCU_CR if self.in_debug && value != 0 => {
                return Err(Refused::Unmodelled("stopping a counter in the debug mode"));
            }
            DBGMCU_CR => self.dbgmcu_cr = value,
            DCSR if value & DCSR_STEPIE != 0 => {
                return Err(Refused::Unmodelled("interrupts in a single step (dcsr.STEPIE)"));
            }
            DCSR => self.debug.dcsr = self.debug.dcsr & DCSR_CAUSE | value & DCSR_WRITABLE,
            DPC => self.debug.dpc = value & !1,
            DSCRATCH0 => self.debug.dscratch[0] = value,
            DSCRATCH1 => self.debug.dscratch[1] = value,
            // A CSR whose address has its top two bits set is read-only, and
            // writing it is illegal. RISC-V privileged architecture 20211203,
            // section 2.1.
            _ => return Err(Refused::Illegal),
        }
        Ok(())
    }
}
