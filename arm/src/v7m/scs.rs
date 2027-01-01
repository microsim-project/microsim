//! The System Control Space of an ARMv7-M core: its registers at
//! 0xE000_E000 (SysTick, the NVIC and the System Control Block) and the
//! exception state they control.
//!
//! Sources: ARMv7-M Architecture Reference Manual (DDI 0403E.e), B1.5 "Armv7-M
//! exception model", B3.2 "System Control Space (SCS)", B3.3 "The system timer,
//! SysTick" and B3.4 "Nested Vectored Interrupt Controller, NVIC"; and the
//! Cortex-M4 TRM (100166 0001-04) tables 4-1, 5-1 and 7-4.
//!
//! Registers that belong to features not modelled yet fault when touched:
//! debug (DFSR, and DEMCR but for TRCENA). So does enabling the MPU, whose
//! registers keep what is written. So do the NVIC registers past the interrupts
//! the chip has, which are reserved, and the registers of the FPU or the MPU on
//! a core without one.

use microsim_core::ComponentFault;

use super::Config;
use crate::Size;
use crate::dwt::Dwt;
pub use crate::faults::Fault;
use crate::faults::{self, Faults};
pub use crate::nvic::{MAX_IRQS, Masks, Set, exception};
use crate::nvic::{Nvic, StateBit, reg as nvic};
use crate::systick::SysTick;

/// The bits of a value of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

/// The fault for an access to a System Control Space register without a model.
const UNMODELLED: ComponentFault =
    ComponentFault::Unmodelled { what: "this System Control Space register" };

pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

use exception::*;

/// Register offsets from [`BASE`]. Those of the NVIC are in [`nvic`], and those
/// of the faults in [`faults::reg`].
mod reg {
    pub const ICTR: u32 = 0x004;
    pub const ACTLR: u32 = 0x008;
    pub const CPUID: u32 = 0xD00;
    pub const ICSR: u32 = 0xD04;
    pub const VTOR: u32 = 0xD08;
    pub const AIRCR: u32 = 0xD0C;
    pub const SCR: u32 = 0xD10;
    pub const CCR: u32 = 0xD14;
    pub const SHPR1: u32 = 0xD18;
    pub const SHPR3: u32 = 0xD20;
    pub const SHCSR: u32 = 0xD24;
    pub const AFSR: u32 = 0xD3C;
    pub const CPACR: u32 = 0xD88;
    pub const MPU_TYPE: u32 = 0xD90;
    pub const MPU_CTRL: u32 = 0xD94;
    pub const MPU_RNR: u32 = 0xD98;
    pub const MPU_RBAR: u32 = 0xD9C;
    pub const MPU_RASR_A3: u32 = 0xDB8;
    pub const DEMCR: u32 = 0xDFC;
    pub const STIR: u32 = 0xF00;
    pub const FPCCR: u32 = 0xF34;
    pub const FPCAR: u32 = 0xF38;
    pub const FPDSCR: u32 = 0xF3C;
    pub const MVFR0: u32 = 0xF40;
    pub const MVFR1: u32 = 0xF44;
}

/// CCR at reset: STKALIGN set, everything else clear (100166 0001-04 table
/// 4-1). Of the other values it can take, only the bits in [`CCR_MODELLED`]
/// are modelled.
const CCR_RESET: u32 = STKALIGN;

/// CCR.USERSETMPEND: let unprivileged code write STIR (DDI 0403E.e B3.2.8).
const USERSETMPEND: u32 = 1 << 1;
/// CCR.UNALIGN_TRP: trap unaligned word and halfword accesses (B3.2.8).
const UNALIGN_TRP: u32 = 1 << 3;
/// CCR.DIV_0_TRP: trap SDIV and UDIV by zero (B3.2.8).
const DIV_0_TRP: u32 = 1 << 4;
/// CCR.STKALIGN: align the stack frame to 8 bytes rather than 4 (B3.2.8).
/// "The processor implements bit[9] of CCR, STKALIGN, as RW" (100166
/// 0001-04 table 4-1).
const STKALIGN: u32 = 1 << 9;
/// The CCR bits that may differ from their reset value. NONBASETHRDENA and
/// BFHFNMIGN may not.
const CCR_MODELLED: u32 = USERSETMPEND | UNALIGN_TRP | DIV_0_TRP | STKALIGN;

/// The state bits of SHCSR (DDI 0403E.e B3.2.13).
const SHCSR_STATE: [StateBit; 11] = [
    (15, SVCALL, true),
    (14, BUS_FAULT, true),
    (13, MEM_MANAGE, true),
    (12, USAGE_FAULT, true),
    (11, SYSTICK, false),
    (10, PENDSV, false),
    (8, DEBUG_MONITOR, false),
    (7, SVCALL, false),
    (3, USAGE_FAULT, false),
    (1, BUS_FAULT, false),
    (0, MEM_MANAGE, false),
];

/// Whether the register at `offset` takes byte and halfword accesses, as
/// the priority registers and CFSR do. The others take words only (DDI
/// 0403E.e B3.1.1, B3.2.10 to B3.2.12, B3.2.15 and B3.4.9).
pub fn takes(offset: u32, size: Size) -> bool {
    size == Size::Word
        || matches!(offset, nvic::IPR0..=0x5EF | reg::SHPR1..=0xD23 | faults::reg::CFSR..=0xD2B)
        // "MPU_RASR is accessible using word or halfword accesses" (PM0214
        // rev 10 section 4.2.9), and so are its aliases.
        || size == Size::Half && rasr(offset & !3)
}

/// Whether `offset` is MPU_RASR or one of its aliases (DDI 0403E.e
/// B3.5.10).
fn rasr(offset: u32) -> bool {
    (reg::MPU_RBAR..=reg::MPU_RASR_A3).contains(&offset) && (offset - reg::MPU_RBAR) % 8 == 4
}

/// What MPU_TYPE reads as with the MPU: 8 regions, unified (100166 0001-04
/// table 5-1).
const MPU_TYPE: u32 = 0x0000_0800;
/// The regions of the Cortex-M4's MPU.
const MPU_REGIONS: u32 = 8;
/// MPU_CTRL's fields: PRIVDEFENA, HFNMIENA and ENABLE (DDI 0403E.e
/// B3.5.6).
const MPU_ENABLE: u32 = 1 << 0;
const HFNMIENA: u32 = 1 << 1;
const MPU_CTRL_FIELDS: u32 = 0x7;
/// MPU_RBAR.VALID (B3.5.8).
const RBAR_VALID: u32 = 1 << 4;
/// MPU_RASR's fields: XN, AP, TEX, S, C, B, SRD, SIZE and ENABLE (B3.5.9).
const RASR_FIELDS: u32 = 0x173F_FF3F;

/// The offset of FPCCR.
pub const FPCCR: u32 = reg::FPCCR;

/// CPACR's CP10 and CP11 fields, the only coprocessors the core can have
/// (DDI 0403E.e B3.2.20).
const CPACR_FPU: u32 = 0x00F0_0000;
/// The bits of FPCCR (B3.2.21). ASPEN and LSPEN reset to one, the rest to
/// zero (100166 0001-04 table 7-4).
const ASPEN: u32 = 1 << 31;
const LSPEN: u32 = 1 << 30;
const MONRDY: u32 = 1 << 8;
const BFRDY: u32 = 1 << 6;
const MMRDY: u32 = 1 << 5;
const HFRDY: u32 = 1 << 4;
const THREAD: u32 = 1 << 3;
const USER: u32 = 1 << 1;
const LSPACT: u32 = 1 << 0;
const FPCCR_FIELDS: u32 = ASPEN | LSPEN | MONRDY | BFRDY | MMRDY | HFRDY | THREAD | USER | LSPACT;
/// FPDSCR's fields: AHP, DN, FZ and RMode (B3.2.23).
const FPDSCR_FIELDS: u32 = 0x07C0_0000;
/// What MVFR0 and MVFR1 read as on the Cortex-M4 (100166 0001-04 table
/// 7-4).
const MVFR0: u32 = 0x1011_0021;
const MVFR1: u32 = 0x1100_0011;

/// MPU_CTRL as written, checked. The reserved bits are "forced by hardware
/// to 0" (PM0214 rev 10 section 4.2.6).
fn checked_mpu_ctrl(value: u32, pc: u32) -> Result<u32, ComponentFault> {
    let value = value & MPU_CTRL_FIELDS;
    if value & MPU_ENABLE != 0 {
        return Err(ComponentFault::Unmodelled { what: "the MPU (MPU_CTRL.ENABLE)" });
    }
    // "If HFNMIENA is set to 1 when ENABLE is set to 0, behavior is
    // UNPREDICTABLE" (DDI 0403E.e B3.5.6).
    if value & HFNMIENA != 0 {
        return Err(ComponentFault::Unpredictable {
            pc,
            what: "MPU_CTRL.HFNMIENA with the MPU disabled",
        });
    }
    Ok(value)
}

/// A region number for MPU_RNR, checked: "the effect of writing a value of
/// N or greater to the REGION field is UNPREDICTABLE" (DDI 0403E.e B3.5.7
/// and B3.5.8).
fn checked_region(region: u32, pc: u32) -> Result<u32, ComponentFault> {
    if region >= MPU_REGIONS {
        return Err(ComponentFault::Unpredictable {
            pc,
            what: "an MPU region number past the MPU's 8 regions",
        });
    }
    Ok(region)
}

/// What a register write asks of the core, besides changing state here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// An interrupt became pending and SEVONPEND is set: an event for WFE.
    pub event: bool,
    /// AIRCR.SYSRESETREQ was written.
    pub reset: bool,
    /// The exceptions that a write to ICSR, NVIC_ISPRn or STIR made
    /// pending.
    pub pended: Set,
}

#[derive(Clone, Debug)]
pub struct Scs {
    config: Config,
    /// DWT_CYCCNT, and DEMCR.
    pub(super) dwt: Dwt,
    /// The exceptions' states and priorities.
    pub nvic: Nvic,
    pub vtor: u32,
    pub sleep_on_exit: bool,
    pub sleep_deep: bool,
    /// CCR.UNALIGN_TRP.
    pub unalign_trp: bool,
    /// CCR.DIV_0_TRP.
    pub div_0_trp: bool,
    /// CCR.STKALIGN.
    pub stkalign: bool,
    /// CCR.USERSETMPEND.
    user_set_mpend: bool,
    faults: Faults,
    /// AFSR: the AUXFAULT inputs, latched.
    afsr: u32,
    /// CPACR's CP10 and CP11 fields, in their place. Zero at reset, as
    /// PM0214 rev 10 section 4.6.1 gives, where DDI 0403E.e table B3-4
    /// leaves CPACR unknown.
    cpacr: u32,
    fpccr: u32,
    /// FPCAR. Zero at reset, as PM0214 rev 10 section 4.6.3 gives, where
    /// DDI 0403E.e table B3-5 leaves it unknown.
    fpcar: u32,
    /// FPDSCR: the fields FPSCR takes for a new floating-point context.
    fpdscr: u32,
    /// MPU_CTRL, MPU_RNR, and MPU_RBAR and MPU_RASR of each region, with
    /// MPU_RBAR's ADDR field only. All are zero at reset, as 100166 0001-04
    /// table 5-1 and PM0214 rev 10 section 4.2 give, where DDI 0403E.e table
    /// B3-11 leaves all but MPU_CTRL unknown.
    mpu_ctrl: u32,
    mpu_rnr: u32,
    rbar: [u32; MPU_REGIONS as usize],
    rasr: [u32; MPU_REGIONS as usize],
    systick: SysTick,
}

impl Scs {
    pub fn new(config: Config) -> Scs {
        Scs {
            config,
            dwt: Dwt::new(config.dwt_ctrl),
            nvic: Nvic::new(config.irq_count, config.priority_bits),
            vtor: 0,
            sleep_on_exit: false,
            sleep_deep: false,
            unalign_trp: false,
            div_0_trp: false,
            stkalign: true,
            user_set_mpend: false,
            faults: Faults::default(),
            afsr: 0,
            cpacr: 0,
            fpccr: ASPEN | LSPEN,
            fpcar: 0,
            fpdscr: 0,
            mpu_ctrl: 0,
            mpu_rnr: 0,
            rbar: [0; MPU_REGIONS as usize],
            rasr: [0; MPU_REGIONS as usize],
            systick: SysTick::new(config.systick_divider, config.systick_calib),
        }
    }

    // ---- the floating-point extension ----

    /// CPACR.CP10, which with CP11 decides who may use the FPU.
    pub fn cp10(&self) -> u32 {
        self.cpacr >> 20 & 3
    }

    /// FPCCR.ASPEN: a floating-point instruction sets CONTROL.FPCA.
    pub fn aspen(&self) -> bool {
        self.fpccr & ASPEN != 0
    }

    /// FPDSCR's fields, in their place in FPSCR.
    pub fn fpdscr(&self) -> u32 {
        self.fpdscr
    }

    /// FPCCR.LSPEN: exception entry leaves the floating-point state to a
    /// lazy save.
    pub fn lspen(&self) -> bool {
        self.fpccr & LSPEN != 0
    }

    /// FPCCR.LSPACT: the lazy save is outstanding.
    pub fn lspact(&self) -> bool {
        self.fpccr & LSPACT != 0
    }

    pub fn lspact_set(&mut self, active: bool) {
        self.fpccr = self.fpccr & !LSPACT | if active { LSPACT } else { 0 };
    }

    /// FPCCR.USER: the lazy save is to be made as unprivileged code.
    pub fn fpccr_user(&self) -> bool {
        self.fpccr & USER != 0
    }

    /// FPCAR: where the lazy save stores S0.
    pub fn fpcar(&self) -> u32 {
        self.fpcar
    }

    /// Whether writing `value` to FPCCR would change ASPEN or LSPEN.
    pub fn changes_fpccr_mode(&self, value: u32) -> bool {
        (value ^ self.fpccr) & (ASPEN | LSPEN) != 0
    }

    /// UpdateFPCCR(): exception entry stacked a frame at `frame` with room
    /// for the floating-point state, and leaves it to a lazy save. FPCCR
    /// records whether the code was privileged and in Thread mode, and
    /// which faults could have been taken at its execution priority
    /// `priority` (DDI 0403E.e B1.5.6). MONRDY stays clear, as DEMCR.MON_EN
    /// is not modelled and resets to zero (B3.2.21).
    pub fn fpccr_update(&mut self, frame: u32, privileged: bool, thread: bool, priority: i32) {
        self.fpcar = frame.wrapping_add(0x20) & !7;
        let ready = |number| self.faults.enabled(number) && priority > self.nvic.priority(number);
        let bits = [
            (true, LSPACT),
            (!privileged, USER),
            (thread, THREAD),
            (priority > -1, HFRDY),
            (ready(BUS_FAULT), BFRDY),
            (ready(MEM_MANAGE), MMRDY),
        ];
        let state = bits.iter().filter(|&&(set, _)| set).fold(0, |state, &(_, bit)| state | bit);
        self.fpccr = self.fpccr & (ASPEN | LSPEN) | state;
    }

    // ---- faults ----

    /// Whether unprivileged code may access the register at `offset` (DDI
    /// 0403E.e B3.1.1): only STIR, and only with CCR.USERSETMPEND set.
    /// Elsewhere such an access is a BusFault.
    pub fn unprivileged_may_access(&self, offset: u32) -> bool {
        offset == reg::STIR && self.user_set_mpend
    }

    /// Record that `fault` happened, and give the exception that handles
    /// it: its own if that is enabled and preempts, or else HardFault, to
    /// which it escalates (DDI 0403E.e B1.5.4, "Priority escalation").
    pub fn raise(&mut self, fault: Fault, masks: Masks) -> u32 {
        self.faults.raise(fault, &self.nvic, masks)
    }

    /// Record an asynchronous BusFault, and make it pending if it is enabled,
    /// which is returned. It waits for its priority and does not escalate (DDI
    /// 0403E.e B1.5.4).
    pub fn bus_fault_pend(&mut self, fault: Fault) -> bool {
        self.faults.record(fault);
        let is_enabled = self.faults.enabled(BUS_FAULT);
        if is_enabled {
            self.nvic.set_pending(BUS_FAULT);
        }
        is_enabled
    }

    /// An exception that cannot be taken escalates to HardFault, and sets
    /// HFSR.FORCED (DDI 0403E.e B1.5.4).
    pub fn escalate(&mut self) -> u32 {
        self.faults.escalate()
    }

    /// Latch AUXFAULT inputs that are high into AFSR (100166 0001-04
    /// section 4.4).
    pub fn aux_fault(&mut self, inputs: u32) {
        self.afsr |= inputs;
    }

    // ---- SysTick ----

    /// Bring SysTick up to `cycle`: reaching zero sets COUNTFLAG, and pends
    /// the SysTick exception if TICKINT is set.
    pub fn sync(&mut self, cycle: u64) {
        if self.systick.pends(cycle) {
            self.nvic.set_pending(SYSTICK);
        }
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then.
    pub fn next_event(&self) -> Option<u64> {
        self.systick.next_event()
    }

    /// Stop SysTick's clocks at `cycle`, as deep sleep does.
    pub(crate) fn systick_stop(&mut self, cycle: u64) {
        self.sync(cycle);
        self.systick.stop(cycle);
    }

    /// Start SysTick's clocks again at `cycle`.
    pub(crate) fn systick_start(&mut self, cycle: u64) {
        self.systick.start(cycle);
    }

    // ---- registers ----

    /// Read `size` at `offset`, of a register that takes it: see
    /// [`takes`]. `ipsr` is the core's, for ICSR.
    pub fn read(
        &mut self,
        offset: u32,
        size: Size,
        cycle: u64,
        ipsr: u32,
    ) -> Result<u32, ComponentFault> {
        let word = self.word_read(offset & !3, cycle, ipsr)?;
        Ok(word >> (8 * (offset & 3)) & mask(size))
    }

    /// Write `size` at `offset`, of a register that takes it: see
    /// [`takes`]. A byte or halfword changes only its own fields.
    pub fn write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cycle: u64,
        pc: u32,
    ) -> Result<Requests, ComponentFault> {
        if size == Size::Word {
            return self.word_write(offset, value, cycle, pc);
        }
        let shift = 8 * (offset & 3);
        // CFSR's bits are cleared by writing ones: the other bytes are
        // written as zeros, and stay as they are.
        if offset & !3 == faults::reg::CFSR {
            return self.word_write(faults::reg::CFSR, (value & mask(size)) << shift, cycle, pc);
        }
        let old = self.word_read(offset & !3, cycle, 0)?;
        let new = old & !(mask(size) << shift) | (value & mask(size)) << shift;
        self.word_write(offset & !3, new, cycle, pc)
    }

    /// Read a register. `ipsr` is the core's, for ICSR.
    fn word_read(&mut self, offset: u32, cycle: u64, ipsr: u32) -> Result<u32, ComponentFault> {
        self.sync(cycle);
        if let Some(value) = self.systick.read(offset, cycle) {
            return Ok(value);
        }
        Ok(match offset {
            reg::ICTR => self.nvic.ictr(),
            reg::ACTLR => 0,
            nvic::ISER0..=nvic::IPR123 => self.nvic.read(offset).ok_or(UNMODELLED)?,
            reg::CPUID => self.config.cpuid,
            reg::ICSR => u32::from(self.nvic.is_active(NMI)) << 31 | self.nvic.icsr(ipsr),
            reg::VTOR => self.vtor,
            reg::AIRCR => 0xFA05_0000 | self.nvic.prigroup << 8,
            reg::SCR => {
                u32::from(self.sleep_on_exit) << 1
                    | u32::from(self.sleep_deep) << 2
                    | u32::from(self.nvic.sev_on_pend()) << 4
            }
            reg::CCR => self.ccr(),
            reg::SHPR1..=reg::SHPR3 => self.nvic.shpr_read((offset - reg::SHPR1) / 4 + 1),
            reg::SHCSR => self.faults.enables() | self.nvic.state(&SHCSR_STATE),
            faults::reg::CFSR | faults::reg::HFSR | faults::reg::MMFAR | faults::reg::BFAR => {
                self.faults.read(offset)?
            }
            reg::AFSR => self.afsr,
            // Without an FPU, CP10 and CP11 read as zero (B3.2.20).
            reg::CPACR => self.cpacr,
            reg::FPCCR if self.config.fpu => self.fpccr,
            reg::FPCAR if self.config.fpu => self.fpcar,
            reg::FPDSCR if self.config.fpu => self.fpdscr,
            reg::MVFR0 if self.config.fpu => MVFR0,
            reg::MVFR1 if self.config.fpu => MVFR1,
            reg::MPU_TYPE..=reg::MPU_RASR_A3 => self.mpu_read(offset)?,
            // STIR is write-only (DDI 0403E.e table B3-6).
            reg::STIR => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of STIR, which is write-only",
                });
            }
            reg::DEMCR => self.dwt.demcr_read().ok_or(UNMODELLED)?,
            _ => return Err(UNMODELLED),
        })
    }

    /// Write a register.
    #[expect(clippy::too_many_lines, reason = "one match over the registers")]
    fn word_write(
        &mut self,
        offset: u32,
        value: u32,
        cycle: u64,
        pc: u32,
    ) -> Result<Requests, ComponentFault> {
        self.sync(cycle);
        if self.systick.write(offset, value, cycle) {
            return Ok(Requests::default());
        }
        let mut requests = Requests::default();
        let before = self.nvic.pending();
        match offset {
            // ACTLR disables parts of the processor's pipeline and write
            // buffer (100166 0001-04 section 4.2), which the model does not
            // have.
            reg::ACTLR if value != 0 => {
                return Err(ComponentFault::Unmodelled { what: "ACTLR's disable bits" });
            }
            reg::ICTR | reg::ACTLR | reg::CPUID => {}
            reg::MPU_TYPE..=reg::MPU_RASR_A3 => self.mpu_write(offset, value, pc)?,
            nvic::ISER0..=nvic::IPR123 => {
                requests.event = self.nvic.write(offset, value).ok_or(UNMODELLED)?;
            }
            reg::ICSR => {
                if value & (1 << 31) != 0 {
                    self.nvic.set_pending(NMI);
                }
                self.nvic.icsr_write(value, &[(28, 27, PENDSV), (26, 25, SYSTICK)], pc)?;
            }
            // DDI 0403E.e B3.2.5 gives TBLOFF as bits [31:7], where "one or two
            // of the high-order bits ... can be implemented as RAZ/WI". PM0214
            // rev 10 section 4.4.4 gives bits [29:9] for ST's Cortex-M4, with
            // bits [31:30] reserved, but a revision Y STM32F303RET6 on a
            // NUCLEO-F303RE takes 0xFFFF_FF80 whole.
            reg::VTOR => {
                self.nvic.vtor_check(value, pc)?;
                self.vtor = value;
            }
            reg::AIRCR => requests.reset = self.aircr_write(value, pc)?,
            reg::SCR => {
                self.sleep_on_exit = value & 2 != 0;
                self.sleep_deep = value & 4 != 0;
                self.nvic.sev_on_pend_set(value & 16 != 0);
            }
            reg::CCR if value & !CCR_MODELLED != CCR_RESET & !CCR_MODELLED => {
                return Err(ComponentFault::Unmodelled {
                    what: "CCR other than its reset value, apart from USERSETMPEND, UNALIGN_TRP, \
                           DIV_0_TRP and STKALIGN",
                });
            }
            reg::CCR => {
                self.user_set_mpend = value & USERSETMPEND != 0;
                self.unalign_trp = value & UNALIGN_TRP != 0;
                self.div_0_trp = value & DIV_0_TRP != 0;
                self.stkalign = value & STKALIGN != 0;
            }
            reg::SHCSR => {
                self.faults.write_enables(value)?;
                self.nvic.state_set(&SHCSR_STATE, value);
            }
            faults::reg::CFSR | faults::reg::HFSR | faults::reg::MMFAR | faults::reg::BFAR => {
                self.faults.write(offset, value);
            }
            // "The bit can only be cleared by writing a one to the
            // corresponding AFSR bit" (100166 0001-04 section 4.4).
            reg::AFSR => self.afsr &= !value,
            // Without an FPU, CP10 and CP11 read back as zero, and the other
            // fields are reserved or name coprocessors no ARMv7-M core has
            // (B3.2.20).
            reg::CPACR if !self.config.fpu => {}
            reg::CPACR if value >> 20 & 3 != value >> 22 & 3 => {
                return Err(ComponentFault::Unpredictable {
                    pc,
                    what: "CPACR with CP10 and CP11 different",
                });
            }
            reg::CPACR => self.cpacr = value & CPACR_FPU,
            reg::FPCCR if self.config.fpu && value & !FPCCR_FIELDS != 0 => {
                return Err(ComponentFault::Unmodelled { what: "FPCCR's reserved bits" });
            }
            // "Software must not change the value of the ASPEN bit or LSPEN
            // bit while" CPACR permits access to the FPU (B3.2.21).
            reg::FPCCR if self.config.fpu && self.changes_fpccr_mode(value) && self.cp10() != 0 => {
                return Err(ComponentFault::Unpredictable {
                    pc,
                    what: "changing FPCCR.ASPEN or LSPEN while CPACR permits access to the FPU",
                });
            }
            reg::FPCCR if self.config.fpu => self.fpccr = value,
            // Bits [2:0] are reserved (B3.2.22).
            reg::FPCAR if self.config.fpu => self.fpcar = value & !7,
            reg::FPDSCR if self.config.fpu && value & !FPDSCR_FIELDS != 0 => {
                return Err(ComponentFault::Unmodelled { what: "FPDSCR's reserved bits" });
            }
            reg::FPDSCR if self.config.fpu => self.fpdscr = value,
            reg::MVFR0 | reg::MVFR1 if self.config.fpu => {}
            // PRI_12, DebugMonitor's priority (B3.2.12).
            reg::SHPR3 if value & 0xFF != 0 => {
                return Err(ComponentFault::Unmodelled { what: "DebugMonitor (SHPR3 PRI_12)" });
            }
            reg::SHPR1..=reg::SHPR3 => {
                self.nvic.shpr_write((offset - reg::SHPR1) / 4 + 1, value);
            }
            reg::STIR => requests.event = self.nvic.stir_write(value),
            reg::DEMCR => {
                let what = "a write to DEMCR but for TRCENA";
                let written = self.dwt.demcr_write(value, cycle);
                written.ok_or(ComponentFault::Unmodelled { what })?;
            }
            _ => return Err(UNMODELLED),
        }
        let pends = matches!(offset, reg::ICSR | reg::STIR | nvic::ISPR0..=nvic::ISPR15);
        if pends {
            requests.pended = self.nvic.pending().difference(before);
        }
        Ok(requests)
    }

    /// What CCR reads as.
    fn ccr(&self) -> u32 {
        [
            (self.user_set_mpend, USERSETMPEND),
            (self.unalign_trp, UNALIGN_TRP),
            (self.div_0_trp, DIV_0_TRP),
            (self.stkalign, STKALIGN),
        ]
        .into_iter()
        .filter(|&(set, _)| set)
        .fold(0, |ccr, (_, bit)| ccr | bit)
    }

    // ---- the MPU ----

    /// Read an MPU register. Without an MPU, MPU_TYPE reads as zero,
    /// MPU_CTRL is RAZ/WI and the other registers are reserved (DDI 0403E.e
    /// B3.5.4).
    fn mpu_read(&self, offset: u32) -> Result<u32, ComponentFault> {
        Ok(match offset {
            reg::MPU_TYPE if self.config.mpu => MPU_TYPE,
            reg::MPU_TYPE => 0,
            reg::MPU_CTRL => self.mpu_ctrl,
            _ if !self.config.mpu => return Err(UNMODELLED),
            reg::MPU_RNR => self.mpu_rnr,
            _ => self.region_read(offset)?,
        })
    }

    /// Write an MPU register. MPU_TYPE is read-only.
    fn mpu_write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        match offset {
            reg::MPU_CTRL if self.config.mpu => self.mpu_ctrl = checked_mpu_ctrl(value, pc)?,
            reg::MPU_TYPE | reg::MPU_CTRL => {}
            _ if !self.config.mpu => return Err(UNMODELLED),
            reg::MPU_RNR => self.mpu_rnr = checked_region(value & 0xFF, pc)?,
            _ => self.region_write(offset, value, pc)?,
        }
        Ok(())
    }

    /// Read MPU_RBAR or MPU_RASR of the region MPU_RNR selects, or one of
    /// their aliases (DDI 0403E.e B3.5.10).
    fn region_read(&self, offset: u32) -> Result<u32, ComponentFault> {
        let region = self.mpu_rnr as usize;
        if rasr(offset) {
            return Ok(self.rasr[region]);
        }
        // ADDR reads as written, whatever the region's size, as DDI 0403E.e
        // B3.5.8 has it to find the smallest region. PM0214 rev 10 section
        // 4.2.8 has the bits below the size "forced by hardware to 0", but a
        // revision Y STM32F303RET6 on a NUCLEO-F303RE reads them back. VALID
        // reads as zero, and REGION as MPU_RNR's low bits (B3.5.8).
        Ok(self.rbar[region] | self.mpu_rnr & 0xF)
    }

    /// Write MPU_RBAR or MPU_RASR, or one of their aliases.
    fn region_write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        if !rasr(offset) {
            if value & RBAR_VALID != 0 {
                self.mpu_rnr = checked_region(value & 0xF, pc)?;
            }
            self.rbar[self.mpu_rnr as usize] = value & !0x1F;
            return Ok(());
        }
        // The reserved bits are "forced by hardware to 0" (PM0214 rev 10
        // section 4.2.9).
        let value = value & RASR_FIELDS;
        let size = value >> 1 & 0x1F;
        // "SIZE field values less than 4 are reserved" (B3.5.9). It is
        // still written as zero, as it is at reset, to clear a region, so
        // only an enabled region with one is refused.
        if value & 1 != 0 && size < 4 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "an enabled MPU region smaller than 32 bytes",
            });
        }
        // "For region sizes of 32, 64, and 128 bytes, the effect of setting
        // one or more bits of the SRD field to 1 is UNPREDICTABLE" (B3.5.9).
        if size < 7 && value & 0xFF00 != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "MPU_RASR.SRD for a region smaller than 256 bytes",
            });
        }
        self.rasr[self.mpu_rnr as usize] = value;
        Ok(())
    }

    /// Write AIRCR. Returns whether SYSRESETREQ was written.
    fn aircr_write(&mut self, value: u32, pc: u32) -> Result<bool, ComponentFault> {
        // Without the key, the write is ignored (DDI 0403E.e B3.2.6).
        if value >> 16 != 0x05FA {
            return Ok(false);
        }
        if value & 3 != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "VECTRESET or VECTCLRACTIVE written outside debug state",
            });
        }
        self.nvic.prigroup = value >> 8 & 7;
        Ok(value & 4 != 0)
    }
}
