//! The control and status registers of the RP2350's Hazard3, and the
//! privilege the core runs with.
//!
//! RP2350 datasheet f6dffdf503a8, section 3.8.9. Where it leaves a detail
//! open, Hazard3's hdl/hazard3_csr.v at commit 86fc4e3 settles it, as the
//! RP2350 configures it (table 387).
//!
//! A CSR that Hazard3 does not have is no instruction to access, and nor
//! is a write to a read-only one, or one from U-mode to any CSR but the
//! counters that mcounteren lets it read. One for hardware the core does not
//! model yet stops the run instead.

use super::irq::{self, CONTEXT_CLEARTS, Xh3irq};
use super::pmp::{self, Pmp};

/// CSR addresses.
///
/// RP2350 datasheet f6dffdf503a8, table 388.
pub(crate) mod addr {
    pub const MSTATUS: u16 = 0x300;
    pub const MISA: u16 = 0x301;
    pub const MIE: u16 = 0x304;
    pub const MTVEC: u16 = 0x305;
    pub const MCOUNTEREN: u16 = 0x306;
    pub const MENVCFG: u16 = 0x30A;
    pub const MSTATUSH: u16 = 0x310;
    pub const MENVCFGH: u16 = 0x31A;
    pub const MCOUNTINHIBIT: u16 = 0x320;
    pub const MSCRATCH: u16 = 0x340;
    pub const MEPC: u16 = 0x341;
    pub const MCAUSE: u16 = 0x342;
    pub const MTVAL: u16 = 0x343;
    pub const MIP: u16 = 0x344;
    pub const MCYCLE: u16 = 0xB00;
    pub const MINSTRET: u16 = 0xB02;
    pub const MCYCLEH: u16 = 0xB80;
    pub const MINSTRETH: u16 = 0xB82;
    pub const MSLEEP: u16 = 0xBF0;
    pub const CYCLE: u16 = 0xC00;
    pub const INSTRET: u16 = 0xC02;
    pub const CYCLEH: u16 = 0xC80;
    pub const INSTRETH: u16 = 0xC82;
    pub const MVENDORID: u16 = 0xF11;
    pub const MARCHID: u16 = 0xF12;
    pub const MIMPID: u16 = 0xF13;
    pub const MHARTID: u16 = 0xF14;
    pub const MCONFIGPTR: u16 = 0xF15;
}

use addr::*;

/// Why a CSR access does not go ahead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The access is an illegal instruction.
    Illegal,
    /// The CSR belongs to hardware the core does not model yet, named.
    Unsupported(&'static str),
}

/// What a CSR instruction does to the CSR besides reading it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Update {
    /// Nothing: CSRRS or CSRRC with x0 or an immediate of 0.
    None,
    Write(u32),
    Set(u32),
    Clear(u32),
}

// mstatus's fields. RP2350 datasheet f6dffdf503a8, table 389.
pub(crate) const MSTATUS_MIE: u32 = 1 << 3;
pub(crate) const MSTATUS_MPIE: u32 = 1 << 7;
pub(crate) const MSTATUS_MPP: u32 = 3 << 11;
pub(crate) const MSTATUS_MPRV: u32 = 1 << 17;
pub(crate) const MSTATUS_TW: u32 = 1 << 21;

// mcountinhibit's and mcounteren's fields. RP2350 datasheet f6dffdf503a8,
// tables 395 and 399.
const COUNT_CY: u32 = 1 << 0;
const COUNT_TM: u32 = 1 << 1;
const COUNT_IR: u32 = 1 << 2;

/// misa: RV32 with I, M, A, C, U-mode and custom extensions. B reads as 0.
///
/// RP2350 datasheet f6dffdf503a8, table 390.
const MISA_VALUE: u32 = 1 << 30 | 1 << 23 | 1 << 20 | 1 << 12 | 1 << 8 | 1 << 2 | 1;

// mie's and mip's fields. RP2350 datasheet f6dffdf503a8, tables 393 and
// 405.
pub(crate) const MIP_MSIP: u32 = 1 << 3;
pub(crate) const MIP_MTIP: u32 = 1 << 7;
pub(crate) const MIP_MEIP: u32 = 1 << 11;

// msleep's fields. RP2350 datasheet f6dffdf503a8, table 433.
pub(crate) const MSLEEP_DEEPSLEEP: u32 = 1 << 0;
pub(crate) const MSLEEP_POWERDOWN: u32 = 1 << 1;
pub(crate) const MSLEEP_SLEEPONBLOCK: u32 = 1 << 2;

/// The bits of mtvec that software can write: all but bit 1, so that
/// MODE is direct or vectored.
///
/// RP2350 datasheet f6dffdf503a8, tables 387 and 394.
const MTVEC_WMASK: u32 = 0xFFFF_FFFD;

/// The CSRs of one Hazard3, and its privilege.
#[derive(Clone, Debug)]
pub(crate) struct Csrs {
    /// The core runs in U-mode, not M-mode.
    pub user: bool,
    /// mstatus, with only its implemented fields set.
    pub mstatus: u32,
    pub mtvec: u32,
    pub mscratch: u32,
    pub mepc: u32,
    /// mcause: the interrupt bit and a 4-bit code.
    pub mcause: u32,
    /// mie: MEIE, MTIE and MSIE.
    mie: u32,
    /// The timer and software interrupt lines, which mip.MTIP and mip.MSIP
    /// show.
    pub mtip: bool,
    pub msip: bool,
    pub irq: Xh3irq,
    pub msleep: u32,
    pub pmp: Pmp,
    mcounteren: u32,
    mcountinhibit: u32,
    /// The mcountinhibit that applies to the instruction running: a write
    /// to mcountinhibit applies from the next instruction.
    inhibit_in_effect: u32,
    mcycle: u64,
    minstret: u64,
    /// A half of mcycle or minstret that the instruction running writes,
    /// once it is counted: the half's shift and the value.
    mcycle_write: Option<(u32, u32)>,
    minstret_write: Option<(u32, u32)>,
    /// The cycles the CSR instruction running waited in stage 2, which
    /// mcycle has counted when it reads it at the end of stage 2.
    pub waited: u32,
    hart_id: u32,
}

impl Csrs {
    /// The CSRs after reset, with mtvec at `mtvec`, this hart's ID and
    /// `irqs` external interrupts.
    ///
    /// MPP resets to M-mode, both counters are inhibited, and every
    /// interrupt is disabled. RP2350 datasheet f6dffdf503a8, tables 389,
    /// 393, 399 and 433.
    pub fn new(mtvec: u32, hart_id: u32, irqs: u32) -> Csrs {
        Csrs {
            user: false,
            mstatus: MSTATUS_MPP,
            mtvec,
            mscratch: 0,
            mepc: 0,
            mcause: 0,
            mie: 0,
            mtip: false,
            msip: false,
            irq: Xh3irq::new(irqs),
            msleep: 0,
            pmp: Pmp::new(),
            mcounteren: 0,
            mcountinhibit: COUNT_CY | COUNT_IR,
            inhibit_in_effect: COUNT_CY | COUNT_IR,
            mcycle: 0,
            minstret: 0,
            mcycle_write: None,
            waited: 0,
            minstret_write: None,
            hart_id,
        }
    }

    /// Count an instruction that took `cycles`, and `retired` instructions
    /// that retired with it.
    ///
    /// mcycle counts cycles and minstret retired instructions, each unless
    /// mcountinhibit stops it. A half of one that the instruction wrote
    /// takes the value written, and the other half counts on: the write
    /// wins over the count, in the same cycle. A write to mcountinhibit
    /// applies from the next instruction, as the RTL counts with the
    /// register's old value in the cycle that writes it. Hazard3's
    /// hdl/hazard3_csr.v at commit 86fc4e3.
    pub fn count(&mut self, cycles: u32, retired: u32) {
        let inhibit = std::mem::replace(&mut self.inhibit_in_effect, self.mcountinhibit);
        if inhibit & COUNT_CY == 0 {
            self.mcycle = self.mcycle.wrapping_add(u64::from(cycles));
        }
        if inhibit & COUNT_IR == 0 {
            self.minstret = self.minstret.wrapping_add(u64::from(retired));
        }
        self.mcycle = with_half(self.mcycle, self.mcycle_write.take());
        self.minstret = with_half(self.minstret, self.minstret_write.take());
    }

    /// mcycle as the CSR instruction running reads it.
    fn mcycle_now(&self) -> u64 {
        match self.inhibit_in_effect & COUNT_CY {
            0 => self.mcycle.wrapping_add(u64::from(self.waited)),
            _ => self.mcycle,
        }
    }

    /// mip: MEIP from Xh3irq, and MTIP and MSIP from their lines.
    ///
    /// RP2350 datasheet f6dffdf503a8, table 405.
    pub fn mip(&self) -> u32 {
        (if self.irq.meip() { MIP_MEIP } else { 0 })
            | if self.mtip { MIP_MTIP } else { 0 }
            | if self.msip { MIP_MSIP } else { 0 }
    }

    /// The interrupts that are both pending and enabled in mie, whatever
    /// mstatus.MIE says.
    pub fn ready(&self) -> u32 {
        self.mip() & self.mie
    }

    /// Count `cycles` in which no instruction ran, as while the core sleeps.
    pub fn count_idle(&mut self, cycles: u64) {
        if self.mcountinhibit & COUNT_CY == 0 {
            self.mcycle = self.mcycle.wrapping_add(cycles);
        }
    }

    /// Count `retired` instructions, without the time they took.
    pub fn count_retired(&mut self, retired: u64) {
        if self.mcountinhibit & COUNT_IR == 0 {
            self.minstret = self.minstret.wrapping_add(retired);
        }
    }

    /// Access CSR `addr`: read it, update it, and return what it read.
    ///
    /// `reads` is whether the instruction reads the CSR: CSRRW and CSRRWI
    /// with rd x0 do not, nor have a read's side effects. RISC-V
    /// unprivileged ISA 20191213, section 9.1. The access is checked before
    /// anything changes, so that one that is refused has no effect.
    pub fn access(&mut self, addr: u16, update: Update, reads: bool) -> Result<u32, Refused> {
        if self.user && !self.user_may_read(addr, update) {
            return Err(Refused::Illegal);
        }
        // What the instruction gives, before any set or clear: Xh3irq's
        // arrays take their window's index from it.
        let raw = match update {
            Update::None => 0,
            Update::Write(value) | Update::Set(value) | Update::Clear(value) => value,
        };
        // MEICONTEXT.CLEARTS acts on a write that does not clear bits.
        // Hazard3's hdl/hazard3_irq_ctrl.v at commit 86fc4e3.
        let clearts = addr == irq::addr::MEICONTEXT
            && matches!(update, Update::Write(_) | Update::Set(_))
            && raw & CONTEXT_CLEARTS != 0;
        let old = self.read(addr, raw, clearts)?;
        let new = match update {
            Update::None => old,
            Update::Write(value) => value,
            Update::Set(bits) => old | bits,
            Update::Clear(bits) => old & !bits,
        };
        if update != Update::None {
            self.write(addr, raw, new, clearts)?;
        }
        // Reading MEINEXT clears the force bit of the interrupt it showed,
        // in the same cycle as the write: both see the state before.
        if reads && addr == irq::addr::MEINEXT {
            self.irq.clear_forced(old);
        }
        Ok(old)
    }

    /// Whether U-mode may access CSR `addr`: it may only read cycle and
    /// instret, and their high halves, and only while mcounteren lets it.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.8.9 and table 399.
    fn user_may_read(&self, addr: u16, update: Update) -> bool {
        let enable = match addr {
            CYCLE | CYCLEH => COUNT_CY,
            INSTRET | INSTRETH => COUNT_IR,
            _ => return false,
        };
        update == Update::None && self.mcounteren & enable != 0
    }

    /// Whether the core runs in U-mode.
    pub fn is_user(&self) -> bool {
        self.user
    }

    /// The privilege of loads and stores: U-mode's if the core runs in
    /// U-mode, or if mstatus.MPRV is set and mstatus.MPP holds U-mode.
    ///
    /// RP2350 datasheet f6dffdf503a8, table 389.
    pub fn data_user(&self) -> bool {
        if self.mstatus & MSTATUS_MPRV != 0 { self.mstatus & MSTATUS_MPP == 0 } else { self.user }
    }

    fn read(&self, addr: u16, raw: u32, clearts: bool) -> Result<u32, Refused> {
        if let Some(value) = self.pmp.read(addr) {
            return Ok(value);
        }
        let mie = (self.mie & MIP_MTIP != 0, self.mie & MIP_MSIP != 0);
        if let Some(value) = self.irq.read(addr, raw, clearts, mie) {
            return Ok(value);
        }
        Ok(match addr {
            MSTATUS => self.mstatus,
            MISA => MISA_VALUE,
            MTVEC => self.mtvec,
            MCOUNTEREN => self.mcounteren,
            MCOUNTINHIBIT => self.mcountinhibit,
            MSCRATCH => self.mscratch,
            MEPC => self.mepc,
            MCAUSE => self.mcause,
            MIE => self.mie,
            MIP => self.mip(),
            MSLEEP => self.msleep,
            MCYCLE | CYCLE => self.mcycle_now() as u32,
            MCYCLEH | CYCLEH => (self.mcycle_now() >> 32) as u32,
            MINSTRET | INSTRET => self.minstret as u32,
            MINSTRETH | INSTRETH => (self.minstret >> 32) as u32,
            // JEP106 bank 10, ID 0x13: Raspberry Pi Ltd. Table 439.
            MVENDORID => 0x493,
            // Hazard3. Table 440.
            MARCHID => 27,
            // Hazard3 v1.0-rc1. Table 441.
            MIMPID => 0x86FC_4E3F,
            MHARTID => self.hart_id,
            // Hardwired to zero: tables 397, 398, 400, 404 and 443, and
            // the mhpmcounters of table 388.
            #[expect(clippy::match_same_arms, reason = "the registers, and then the counters")]
            MSTATUSH | MENVCFG | MENVCFGH | MTVAL | MCONFIGPTR => 0,
            0x323..=0x33F | 0xB03..=0xB1F | 0xB83..=0xB9F => 0,
            _ => return Err(Self::not_modelled(addr)),
        })
    }

    fn write(&mut self, addr: u16, raw: u32, value: u32, clearts: bool) -> Result<(), Refused> {
        match addr {
            // Only the high bit of MPP exists: it reads as M or U-mode.
            MSTATUS => {
                let mpp = if value & 1 << 12 != 0 { MSTATUS_MPP } else { 0 };
                self.mstatus =
                    value & (MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPRV | MSTATUS_TW) | mpp;
            }
            pmp::PMPCFG0..=pmp::PMPCFG3 | pmp::PMPADDR0..=pmp::PMPADDR15 | pmp::PMPCFGM0 => {
                self.pmp.write(addr, value);
            }
            MTVEC => self.mtvec = value & MTVEC_WMASK | self.mtvec & !MTVEC_WMASK,
            MCOUNTEREN => self.mcounteren = value & (COUNT_CY | COUNT_TM | COUNT_IR),
            MCOUNTINHIBIT => self.mcountinhibit = value & (COUNT_CY | COUNT_IR),
            MSCRATCH => self.mscratch = value,
            // mepc holds halfword addresses, as the C extension needs.
            //
            // Hazard3's hdl/hazard3_csr.v at commit 86fc4e3 keeps bit 1.
            // RP2350 datasheet f6dffdf503a8, table 402, calls bits 1 and 0
            // reserved. No test on hardware settles it yet.
            MEPC => self.mepc = value & !1,
            MCAUSE => self.mcause = value & (1 << 31 | 0xF),
            MIE => self.mie = value & (MIP_MEIP | MIP_MTIP | MIP_MSIP),
            // MTIP and MSIP follow their lines, and writes are ignored.
            //
            // Hazard3's hdl/hazard3_csr.v at commit 86fc4e3 ignores them.
            // RP2350 datasheet f6dffdf503a8, table 405, calls MTIP and MSIP
            // RW. No test on hardware settles it yet.
            MIP => {}
            MSLEEP => {
                self.msleep = value & (MSLEEP_DEEPSLEEP | MSLEEP_POWERDOWN | MSLEEP_SLEEPONBLOCK);
            }
            // A MEICONTEXT write sets mie.MTIE and mie.MSIE from MTIESAVE
            // and MSIESAVE, or clears them with CLEARTS, which wins. RP2350
            // datasheet f6dffdf503a8, table 432.
            irq::addr::MEICONTEXT => {
                for (save, enable) in [(1 << 3, MIP_MTIP), (1 << 2, MIP_MSIP)] {
                    if clearts {
                        self.mie &= !enable;
                    } else if value & save != 0 {
                        self.mie |= enable;
                    }
                }
                self.irq.write(addr, raw, value);
            }
            irq::addr::MEIEA..=irq::addr::MEINEXT => self.irq.write(addr, raw, value),
            MCYCLE => self.mcycle_write = Some((0, value)),
            MCYCLEH => self.mcycle_write = Some((32, value)),
            MINSTRET => self.minstret_write = Some((0, value)),
            MINSTRETH => self.minstret_write = Some((32, value)),
            // Read-only: the U-mode counters and the IDs.
            CYCLE | CYCLEH | INSTRET | INSTRETH | MVENDORID | MARCHID | MIMPID | MHARTID
            | MCONFIGPTR => return Err(Refused::Illegal),
            // Writable, but hardwired: writes have no effect.
            _ => {}
        }
        Ok(())
    }

    /// Why the core does not access CSR `addr`, which it does not hold.
    fn not_modelled(addr: u16) -> Refused {
        match addr {
            0x7A0..=0x7A5 => Refused::Unsupported("a trigger CSR (debug)"),
            // Everything else, including medeleg and mideleg, which Hazard3
            // does not decode, and the debug CSRs outside Debug Mode.
            // Tables 388, 391 and 392, and Hazard3's hdl/hazard3_csr.v at
            // commit 86fc4e3.
            _ => Refused::Illegal,
        }
    }
}

/// A 64-bit counter with a half that an instruction wrote, if any: its shift
/// and value.
fn with_half(counter: u64, write: Option<(u32, u32)>) -> u64 {
    match write {
        Some((shift, value)) => counter & !(0xFFFF_FFFF << shift) | u64::from(value) << shift,
        None => counter,
    }
}
