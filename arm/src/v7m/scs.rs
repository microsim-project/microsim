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
//! debug (DFSR, DEMCR). So does enabling the MPU, whose registers keep what
//! is written. So do the NVIC registers past the interrupts the chip has,
//! which are reserved, and the registers of the FPU or the MPU on a core
//! without one.

use microsim_core::ComponentFault;

use super::Config;
use crate::Size;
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

/// Register offsets from [`BASE`]. Those of the NVIC are in [`nvic`].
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
    pub const CFSR: u32 = 0xD28;
    pub const HFSR: u32 = 0xD2C;
    pub const MMFAR: u32 = 0xD34;
    pub const BFAR: u32 = 0xD38;
    pub const AFSR: u32 = 0xD3C;
    pub const CPACR: u32 = 0xD88;
    pub const MPU_TYPE: u32 = 0xD90;
    pub const MPU_CTRL: u32 = 0xD94;
    pub const MPU_RNR: u32 = 0xD98;
    pub const MPU_RBAR: u32 = 0xD9C;
    pub const MPU_RASR_A3: u32 = 0xDB8;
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

/// SHCSR's enable bits: MEMFAULTENA, BUSFAULTENA and USGFAULTENA (DDI
/// 0403E.e B3.2.13).
const SHCSR_ENABLES: u32 = 0x7_0000;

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

/// The bits of HFSR that the core sets: FORCED and DEBUGEVT (DDI 0403E.e
/// B3.2.16). VECTTBL needs a bus error on a vector read, which stops the
/// run.
mod hfsr {
    pub const FORCED: u32 = 1 << 30;
    pub const DEBUGEVT: u32 = 1 << 31;
}

/// The bits of CFSR (DDI 0403E.e B3.2.15).
mod cfsr {
    pub const IACCVIOL: u32 = 1 << 0;
    pub const PRECISERR: u32 = 1 << 9;
    pub const BFARVALID: u32 = 1 << 15;
    pub const MMARVALID: u32 = 1 << 7;
    pub const UNDEFINSTR: u32 = 1 << 16;
    pub const INVSTATE: u32 = 1 << 17;
    pub const INVPC: u32 = 1 << 18;
    pub const NOCP: u32 = 1 << 19;
    pub const UNALIGNED: u32 = 1 << 24;
    pub const DIVBYZERO: u32 = 1 << 25;
}

/// A fault that the core raises, of those DDI 0403E.e B1.5.14 lists.
///
/// Bus errors other than the core's own stop the run as
/// [`ComponentFault::BadDataAddress`] and the like, as on ARMv6-M, rather
/// than raise BusFaults: whether an error is precise is up to the bus
/// (B3.2.15), and the chips' models do not say. So the faults on stacking,
/// unstacking and the vector read are not here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// UNDEFINSTR: an undefined instruction.
    Undefined,
    /// INVSTATE: execution with EPSR.T clear.
    InvalidState,
    /// INVPC: an exception return that fails the integrity checks.
    InvalidPc,
    /// UNALIGNED: an unaligned load or store multiple, dual or exclusive,
    /// or any unaligned access with CCR.UNALIGN_TRP set.
    Unaligned,
    /// DIVBYZERO: SDIV or UDIV by zero with CCR.DIV_0_TRP set.
    DivideByZero,
    /// NOCP: a coprocessor that is absent or disabled.
    NoCoprocessor,
    /// PRECISERR: a precise bus error on a data access, at this address.
    PreciseBusError(u32),
    /// IACCVIOL: a fetch from an Execute Never region.
    ExecuteNever,
    /// BKPT, which escalates to a HardFault with DEBUGEVT: without a
    /// debugger, DEMCR.MON_EN is clear and DebugMonitor is disabled.
    Breakpoint,
}

impl Fault {
    /// The exception that handles the fault, unless it escalates.
    fn exception(self) -> u32 {
        match self {
            Fault::Undefined
            | Fault::InvalidState
            | Fault::InvalidPc
            | Fault::Unaligned
            | Fault::DivideByZero
            | Fault::NoCoprocessor => USAGE_FAULT,
            Fault::PreciseBusError(_) => BUS_FAULT,
            Fault::ExecuteNever => MEM_MANAGE,
            Fault::Breakpoint => DEBUG_MONITOR,
        }
    }

    /// The bit the fault sets in CFSR, or for a breakpoint in HFSR.
    fn status(self) -> u32 {
        match self {
            Fault::Undefined => cfsr::UNDEFINSTR,
            Fault::InvalidState => cfsr::INVSTATE,
            Fault::InvalidPc => cfsr::INVPC,
            Fault::Unaligned => cfsr::UNALIGNED,
            Fault::DivideByZero => cfsr::DIVBYZERO,
            Fault::NoCoprocessor => cfsr::NOCP,
            Fault::PreciseBusError(_) => cfsr::PRECISERR | cfsr::BFARVALID,
            Fault::ExecuteNever => cfsr::IACCVIOL,
            Fault::Breakpoint => hfsr::DEBUGEVT,
        }
    }
}

/// Whether the register at `offset` takes byte and halfword accesses, as
/// the priority registers and CFSR do. The others take words only (DDI
/// 0403E.e B3.1.1, B3.2.10 to B3.2.12, B3.2.15 and B3.4.9).
pub fn takes(offset: u32, size: Size) -> bool {
    size == Size::Word
        || matches!(offset, nvic::IPR0..=0x5EF | reg::SHPR1..=0xD23 | reg::CFSR..=0xD2B)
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
pub const FPDSCR_FIELDS: u32 = 0x07C0_0000;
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
    /// SHCSR's enable bits, in their place.
    fault_enables: u32,
    cfsr: u32,
    hfsr: u32,
    /// MMFAR and BFAR, which are one register on the Cortex-M4: "BFAR and
    /// MMFAR are the same physical register" (100166 0001-04 table 4-1).
    /// `None` while unknown, as at reset.
    fault_address: Option<u32>,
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
            nvic: Nvic::new(config.irq_count, config.priority_bits),
            vtor: 0,
            sleep_on_exit: false,
            sleep_deep: false,
            unalign_trp: false,
            div_0_trp: false,
            stkalign: true,
            user_set_mpend: false,
            fault_enables: 0,
            cfsr: 0,
            hfsr: 0,
            fault_address: None,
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

    pub fn set_lspact(&mut self, active: bool) {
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
    pub fn update_fpccr(&mut self, frame: u32, privileged: bool, thread: bool, priority: i32) {
        self.fpcar = frame.wrapping_add(0x20) & !7;
        let ready = |enable: u32, number: u32| {
            self.fault_enables & enable != 0 && priority > self.nvic.priority(number)
        };
        let bits = [
            (true, LSPACT),
            (!privileged, USER),
            (thread, THREAD),
            (priority > -1, HFRDY),
            (ready(1 << 17, BUS_FAULT), BFRDY),
            (ready(1 << 16, MEM_MANAGE), MMRDY),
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
    /// it: its own if that is enabled and its group priority preempts the
    /// execution priority, or else HardFault, to which it escalates with
    /// HFSR.FORCED (DDI 0403E.e B1.5.4, "Priority escalation").
    pub fn raise(&mut self, fault: Fault, masks: Masks) -> u32 {
        if fault == Fault::Breakpoint {
            self.hfsr |= fault.status();
            return HARD_FAULT;
        }
        let number = fault.exception();
        self.cfsr |= fault.status();
        if let Fault::PreciseBusError(address) = fault {
            // MMFAR and BFAR are one register, so "the BFARVALID and
            // MMFARVALID bits are mutually exclusive" (100166 0001-04 table
            // 4-1).
            self.cfsr &= !cfsr::MMARVALID;
            self.fault_address = Some(address);
        }
        if self.fault_enabled(number)
            && self.nvic.group_priority(number) < self.nvic.execution_priority(masks)
        {
            number
        } else {
            self.escalate()
        }
    }

    /// An exception that cannot be taken escalates to HardFault, and sets
    /// HFSR.FORCED (DDI 0403E.e B1.5.4).
    pub fn escalate(&mut self) -> u32 {
        self.hfsr |= hfsr::FORCED;
        HARD_FAULT
    }

    /// Whether SHCSR enables the configurable fault exception `number`.
    fn fault_enabled(&self, number: u32) -> bool {
        match number {
            MEM_MANAGE => self.fault_enables & 1 << 16 != 0,
            BUS_FAULT => self.fault_enables & 1 << 17 != 0,
            USAGE_FAULT => self.fault_enables & 1 << 18 != 0,
            _ => false,
        }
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
    pub(crate) fn stop_systick(&mut self, cycle: u64) {
        self.sync(cycle);
        self.systick.stop(cycle);
    }

    /// Start SysTick's clocks again at `cycle`.
    pub(crate) fn start_systick(&mut self, cycle: u64) {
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
        let word = self.read_word(offset & !3, cycle, ipsr)?;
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
            return self.write_word(offset, value, cycle, pc);
        }
        let shift = 8 * (offset & 3);
        // CFSR's bits are cleared by writing ones: the other bytes are
        // written as zeros, and stay as they are.
        if offset & !3 == reg::CFSR {
            return self.write_word(reg::CFSR, (value & mask(size)) << shift, cycle, pc);
        }
        let old = self.read_word(offset & !3, cycle, 0)?;
        let new = old & !(mask(size) << shift) | (value & mask(size)) << shift;
        self.write_word(offset & !3, new, cycle, pc)
    }

    /// Read a register. `ipsr` is the core's, for ICSR.
    fn read_word(&mut self, offset: u32, cycle: u64, ipsr: u32) -> Result<u32, ComponentFault> {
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
                    | u32::from(self.nvic.sev_on_pend) << 4
            }
            reg::CCR => self.ccr(),
            reg::SHPR1..=reg::SHPR3 => self.nvic.read_shpr((offset - reg::SHPR1) / 4 + 1),
            reg::SHCSR => self.fault_enables | self.nvic.state(&SHCSR_STATE),
            reg::CFSR => self.cfsr,
            reg::HFSR => self.hfsr,
            reg::MMFAR | reg::BFAR => self.fault_address.ok_or(ComponentFault::Unmodelled {
                what: "MMFAR and BFAR before a fault or a write sets them, as they are unknown \
                       at reset",
            })?,
            reg::AFSR => self.afsr,
            // Without an FPU, CP10 and CP11 read as zero (B3.2.20).
            reg::CPACR => self.cpacr,
            reg::FPCCR if self.config.fpu => self.fpccr,
            reg::FPCAR if self.config.fpu => self.fpcar,
            reg::FPDSCR if self.config.fpu => self.fpdscr,
            reg::MVFR0 if self.config.fpu => MVFR0,
            reg::MVFR1 if self.config.fpu => MVFR1,
            reg::MPU_TYPE..=reg::MPU_RASR_A3 => self.read_mpu(offset)?,
            // STIR is write-only (DDI 0403E.e table B3-6).
            reg::STIR => {
                return Err(ComponentFault::Unmodelled {
                    what: "a read of STIR, which is write-only",
                });
            }
            _ => return Err(UNMODELLED),
        })
    }

    /// Write a register.
    #[expect(clippy::too_many_lines, reason = "one match over the registers")]
    fn write_word(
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
            reg::MPU_TYPE..=reg::MPU_RASR_A3 => self.write_mpu(offset, value, pc)?,
            nvic::ISER0..=nvic::IPR123 => {
                requests.event = self.nvic.write(offset, value).ok_or(UNMODELLED)?;
            }
            reg::ICSR => {
                if value & (1 << 31) != 0 {
                    self.nvic.set_pending(NMI);
                }
                self.nvic.write_icsr(value, &[(28, 27, PENDSV), (26, 25, SYSTICK)], pc)?;
            }
            // DDI 0403E.e B3.2.5 gives TBLOFF as bits [31:7], where "one or two
            // of the high-order bits ... can be implemented as RAZ/WI". PM0214
            // rev 10 section 4.4.4 gives bits [29:9] for ST's Cortex-M4, with
            // bits [31:30] reserved, but a revision Y STM32F303RET6 on a
            // NUCLEO-F303RE takes 0xFFFF_FF80 whole.
            reg::VTOR => {
                self.nvic.check_vtor(value, pc)?;
                self.vtor = value;
            }
            reg::AIRCR => requests.reset = self.write_aircr(value, pc)?,
            reg::SCR => {
                self.sleep_on_exit = value & 2 != 0;
                self.sleep_deep = value & 4 != 0;
                self.nvic.sev_on_pend = value & 16 != 0;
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
            reg::SHCSR => self.write_shcsr(value)?,
            // Write one to clear (B3.2.15 and B3.2.16).
            reg::CFSR => self.cfsr &= !value,
            reg::HFSR => self.hfsr &= !value,
            reg::MMFAR | reg::BFAR => self.fault_address = Some(value),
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
                self.nvic.write_shpr((offset - reg::SHPR1) / 4 + 1, value);
            }
            reg::STIR => requests.event = self.nvic.write_stir(value),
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
    fn read_mpu(&self, offset: u32) -> Result<u32, ComponentFault> {
        Ok(match offset {
            reg::MPU_TYPE if self.config.mpu => MPU_TYPE,
            reg::MPU_TYPE => 0,
            reg::MPU_CTRL => self.mpu_ctrl,
            _ if !self.config.mpu => return Err(UNMODELLED),
            reg::MPU_RNR => self.mpu_rnr,
            _ => self.read_region(offset)?,
        })
    }

    /// Write an MPU register. MPU_TYPE is read-only.
    fn write_mpu(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        match offset {
            reg::MPU_CTRL if self.config.mpu => self.mpu_ctrl = checked_mpu_ctrl(value, pc)?,
            reg::MPU_TYPE | reg::MPU_CTRL => {}
            _ if !self.config.mpu => return Err(UNMODELLED),
            reg::MPU_RNR => self.mpu_rnr = checked_region(value & 0xFF, pc)?,
            _ => self.write_region(offset, value, pc)?,
        }
        Ok(())
    }

    /// Read MPU_RBAR or MPU_RASR of the region MPU_RNR selects, or one of
    /// their aliases (DDI 0403E.e B3.5.10).
    fn read_region(&self, offset: u32) -> Result<u32, ComponentFault> {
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
    fn write_region(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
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

    /// Write SHCSR: the enables, and the pending and active states of the
    /// system exceptions (DDI 0403E.e B3.2.13).
    ///
    /// A configurable fault that is pending while disabled faults as
    /// unmodelled: the architecture says what a disabled fault does when it
    /// happens, not what one that is already pending does.
    fn write_shcsr(&mut self, value: u32) -> Result<(), ComponentFault> {
        let enables = value & SHCSR_ENABLES;
        for (enable, pended) in [(16, 13), (17, 14), (18, 12)] {
            if value >> pended & 1 != 0 && enables >> enable & 1 == 0 {
                return Err(ComponentFault::Unmodelled {
                    what: "a MemManage, BusFault or UsageFault pending while disabled",
                });
            }
        }
        self.fault_enables = enables;
        self.nvic.set_state(&SHCSR_STATE, value);
        Ok(())
    }

    /// Write AIRCR. Returns whether SYSRESETREQ was written.
    fn write_aircr(&mut self, value: u32, pc: u32) -> Result<bool, ComponentFault> {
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
