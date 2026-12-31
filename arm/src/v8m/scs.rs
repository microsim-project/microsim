//! The System Control Space of the Cortex-M33: the core's own registers at
//! 0xE000_E000 (SysTick, the NVIC and the System Control Block) and the
//! exception state they control.
//!
//! The registers are those of the Security state that the core is in, which
//! without the Security Extension is the Non-secure one. Secure software also
//! sees the Non-secure state's, from 0xE002_E000.
//!
//! Any without a model faults when touched, naming the register (DDI 0553B.z
//! section D1.1): debug, and most of the identification registers. So do the
//! NVIC registers past the interrupts the chip has.

use microsim_core::ComponentFault;

use super::Config;
use super::mpu::{self, Mpu};
use super::security::{self, SecureRegisters, Security, aircr};
use crate::Size;
use crate::faults::{self, Fault, Faults};
use crate::nvic::exception::*;
use crate::nvic::{Masks, Nvic, StateBit, reg as nvic};
use crate::systick::SysTick;

/// Where the System Control Space starts and ends.
pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

/// Where the registers of the Non-secure state start for Secure software.
pub const NON_SECURE_BASE: u32 = 0xE002_E000;
pub const NON_SECURE_LAST: u32 = 0xE002_EFFF;

/// The offsets of the registers with a model, but for those of SysTick, the
/// NVIC, the MPU and the faults.
pub mod reg {
    pub const ICTR: u32 = 0x004;
    pub const ACTLR: u32 = 0x008;
    pub const CPPWR: u32 = 0x00C;
    pub const ITNS0: u32 = 0x380;
    pub const ITNS15: u32 = 0x3BC;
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
    pub const ID_PFR0: u32 = 0xD40;
    pub const ID_PFR1: u32 = 0xD44;
    pub const CPACR: u32 = 0xD88;
    pub const STIR: u32 = 0xF00;
    pub const FPCCR: u32 = 0xF34;
    pub const FPCAR: u32 = 0xF38;
    pub const FPDSCR: u32 = 0xF3C;
    pub const MVFR0: u32 = 0xF40;
    pub const MVFR1: u32 = 0xF44;
    pub const MVFR2: u32 = 0xF48;
}

/// The bits of CCR (DDI 0553B.z section D1.2.9). Bits 9 and 0 are RES1.
const USERSETMPEND: u32 = 1 << 1;
const UNALIGN_TRP: u32 = 1 << 3;
const DIV_0_TRP: u32 = 1 << 4;
const STKOFHFNMIGN: u32 = 1 << 10;
const CCR_RES1: u32 = 0x201;
/// DC, IC and BP, which enable caches and branch prediction the core does
/// not have, and are RAZ/WI (PM0264 rev 8 table 70).
const CCR_IGNORED: u32 = 7 << 16;

/// The state bits of SHCSR (D1.2.233) that software can write, other than
/// SecureFault's.
const SHCSR_STATE: [StateBit; 12] = [
    (21, HARD_FAULT, true),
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
/// NMIACT and HARDFAULTACT, which software only reads.
const SHCSR_READ_ONLY: [StateBit; 2] = [(5, NMI, false), (2, HARD_FAULT, false)];
/// SECUREFAULTENA, and SECUREFAULTPENDED and SECUREFAULTACT, which are RAZ/WI
/// from the Non-secure state.
const SECUREFAULTENA: u32 = 1 << 19;
const SECUREFAULT_STATE: u32 = 1 << 20 | 1 << 4;

/// Whether the register at `offset` takes accesses of `size`, on a core with
/// or without the Security Extension.
///
/// The priority registers and CFSR take bytes and halfwords (DDI 0553B.z
/// section D1.2). To the others, "Halfword and byte accesses are
/// UNPREDICTABLE". Those without a model fault anyway, naming them.
pub fn takes(offset: u32, size: Size, security: Security) -> bool {
    size == Size::Word
        || matches!(offset, nvic::IPR0..=0x5EF | reg::SHPR1..=0xD23 | faults::reg::CFSR..=0xD2B)
        || !(is_modelled(offset & !3)
            || security.is_present() && security::is_secure_only(offset & !3))
}

/// The bits of a value of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

/// CPACR's CP10 and CP11 fields (DDI 0553B.z section D1.2.14). Those of
/// the other coprocessors, which the core does not have, are RAZ/WI.
const CPACR_FPU: u32 = 0x00F0_0000;

/// The bits of FPCCR (D1.2.100).
const ASPEN: u32 = 1 << 31;
const LSPEN: u32 = 1 << 30;
const CLRONRET: u32 = 1 << 28;
const UFRDY: u32 = 1 << 10;
const SPLIMVIOL: u32 = 1 << 9;
const MONRDY: u32 = 1 << 8;
const BFRDY: u32 = 1 << 6;
const MMRDY: u32 = 1 << 5;
const HFRDY: u32 = 1 << 4;
const THREAD: u32 = 1 << 3;
const USER: u32 = 1 << 1;
const LSPACT: u32 = 1 << 0;
/// The bits that software controls, and those that exception entry sets.
const FPCCR_CONTROL: u32 = ASPEN | LSPEN | CLRONRET;
const FPCCR_STATE: u32 =
    UFRDY | SPLIMVIOL | MONRDY | BFRDY | MMRDY | HFRDY | THREAD | USER | LSPACT;
/// Those that are RAZ/WI from the Non-secure state. S tells whose the
/// floating-point state is, SFRDY is as BFRDY for a SecureFault, and TS has
/// Secure code's callee-saved registers cleared too.
const LSPENS: u32 = 1 << 29;
const CLRONRETS: u32 = 1 << 27;
const TS: u32 = 1 << 26;
const SFRDY: u32 = 1 << 7;
const S: u32 = 1 << 2;
const FPCCR_SECURE: u32 = LSPENS | CLRONRETS | TS | SFRDY | S;
/// FPDSCR's fields: AHP, DN, FZ and RMode (D1.2.102). FZ16 and LTPSIZE belong
/// to extensions the core does not have.
const FPDSCR_FIELDS: u32 = 0x07C0_0000;

/// What ID_PFR0 and ID_PFR1 read as (100230 0004-00 table B2-1), the latter
/// without the Security Extension, which its bits \[7:4\] tell of.
const ID_PFR0: u32 = 0x0000_0030;
const ID_PFR1: u32 = 0x0000_0200;
const ID_PFR1_SECURITY: u32 = 0x0000_0010;

/// What MVFR0 to MVFR2 read as with the FPU (100230 0004-00 table B2-1).
const MVFR0: u32 = 0x1011_0021;
const MVFR1: u32 = 0x1100_0011;
const MVFR2: u32 = 0x0000_0040;

/// The functions that name a register for a fault, by its offset.
macro_rules! names {
    ($($at:pat => $name:literal,)*) => {
        /// What the register at `offset`, a multiple of 4, is called, for a
        /// fault (DDI 0553B.z sections D1.1.8 to D1.1.19).
        fn name(offset: u32) -> &'static str {
            match offset {
                $($at => concat!("the core's ", $name),)*
                _ => "a reserved address in the System Control Space",
            }
        }

        /// As [`name`], for the Non-secure state's register as Secure software
        /// sees it (sections D1.1.20 to D1.1.30).
        fn non_secure_name(offset: u32) -> &'static str {
            match offset {
                $($at => concat!("the core's ", $name, " of the Non-secure state"),)*
                _ => "a reserved address in the Non-secure System Control Space",
            }
        }
    };
}

names! {
    0x004 => "ICTR",
    0x008 => "ACTLR",
    0x00C => "CPPWR",
    0x010 => "SYST_CSR",
    0x014 => "SYST_RVR",
    0x018 => "SYST_CVR",
    0x01C => "SYST_CALIB",
    0x100..=0x13C => "NVIC_ISERn",
    0x180..=0x1BC => "NVIC_ICERn",
    0x200..=0x23C => "NVIC_ISPRn",
    0x280..=0x2BC => "NVIC_ICPRn",
    0x300..=0x33C => "NVIC_IABRn",
    0x380..=0x3BC => "NVIC_ITNSn",
    0x400..=0x5EC => "NVIC_IPRn",
    0xCFC => "REVIDR",
    0xD04 => "ICSR",
    0xD08 => "VTOR",
    0xD0C => "AIRCR",
    0xD10 => "SCR",
    0xD14 => "CCR",
    0xD18 => "SHPR1",
    0xD1C => "SHPR2",
    0xD20 => "SHPR3",
    0xD24 => "SHCSR",
    0xD28 => "CFSR",
    0xD2C => "HFSR",
    0xD30 => "DFSR",
    0xD34 => "MMFAR",
    0xD38 => "BFAR",
    0xD3C => "AFSR",
    0xD40 | 0xD44 => "ID_PFRn",
    0xD48 => "ID_DFR0",
    0xD4C => "ID_AFR0",
    0xD50..=0xD5C => "ID_MMFRn",
    0xD60..=0xD74 => "ID_ISARn",
    0xD78 => "CLIDR",
    0xD7C => "CTR",
    0xD80 => "CCSIDR",
    0xD84 => "CSSELR",
    reg::CPACR => "CPACR",
    0xD8C => "NSACR",
    0xD90 => "MPU_TYPE",
    0xD94 => "MPU_CTRL",
    0xD98 => "MPU_RNR",
    0xD9C => "MPU_RBAR",
    0xDA0 => "MPU_RLAR",
    0xDA4 | 0xDAC | 0xDB4 => "MPU_RBAR_An",
    0xDA8 | 0xDB0 | 0xDB8 => "MPU_RLAR_An",
    0xDC0 => "MPU_MAIR0",
    0xDC4 => "MPU_MAIR1",
    0xDD0 => "SAU_CTRL",
    0xDD4 => "SAU_TYPE",
    0xDD8 => "SAU_RNR",
    0xDDC => "SAU_RBAR",
    0xDE0 => "SAU_RLAR",
    0xDE4 => "SFSR",
    0xDE8 => "SFAR",
    0xDF0 => "DHCSR",
    0xDF4 => "DCRSR",
    0xDF8 => "DCRDR",
    0xDFC => "DEMCR",
    0xE00 => "DSCEMCR",
    0xE04 => "DAUTHCTRL",
    0xE08 => "DSCSR",
    0xF00 => "STIR",
    0xF04 => "RFSR",
    0xF34 => "FPCCR",
    0xF38 => "FPCAR",
    0xF3C => "FPDSCR",
    reg::MVFR0..=reg::MVFR2 => "MVFRn",
    0xF50..=0xF78 => "cache maintenance registers",
    0xFB0 => "DLAR",
    0xFB4 => "DLSR",
    0xFB8 => "DAUTHSTATUS",
    0xFBC => "DDEVARCH",
    0xFCC => "DDEVTYPE",
    0xFD0..=0xFEC => "DPIDRn",
    0xFF0..=0xFFC => "DCIDRn",
}

/// Whether the register at `offset` has a model.
fn is_modelled(offset: u32) -> bool {
    matches!(
        offset,
        0x004..=0x01C
            | nvic::ISER0..=nvic::IPR123
            | reg::CPUID..=faults::reg::HFSR
            | faults::reg::MMFAR..=reg::ID_PFR1
            | reg::CPACR
            | mpu::reg::TYPE..=mpu::reg::RLAR_A3
            | mpu::reg::MAIR0..=mpu::reg::MAIR1
            | reg::STIR
            | reg::FPCCR..=reg::MVFR2
    )
}

/// What a register write asks of the core, besides changing state here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// An interrupt became pending and SEVONPEND is set: an event for WFE.
    pub event: bool,
    /// AIRCR.SYSRESETREQ was written.
    pub reset: bool,
}

/// The System Control Space.
#[derive(Clone, Debug)]
pub struct Scs {
    config: Config,
    /// The exceptions' states and priorities.
    pub nvic: Nvic,
    pub vtor: u32,
    pub sleep_on_exit: bool,
    pub sleep_deep: bool,
    /// CCR's bits that software can set, in their place.
    ccr: u32,
    faults: Faults,
    /// CPACR's CP10 and CP11 fields, in their place. DDI 0553B.z section
    /// D1.2.14 leaves them UNKNOWN at reset. Here they deny access, so that
    /// firmware that forgets to permit it finds out.
    cpacr: u32,
    pub(super) mpu: Mpu,
    fpccr: u32,
    /// FPCAR and FPDSCR: where a lazy save goes, and what FPSCR starts from.
    /// Both are zero at reset (100230 0004-00 table B5-1).
    fpcar: u32,
    fpdscr: u32,
    systick: SysTick,
    /// What only Secure software sees, if the core is in Secure state.
    secure: Option<SecureRegisters>,
    /// CPACR and VTOR of the Non-secure state, for a core in Secure state.
    cpacr_ns: u32,
    vtor_ns: u32,
}

impl Scs {
    pub fn new(config: Config) -> Scs {
        let secure = match config.security {
            Security::Secure { sau_regions, .. } => {
                Some(SecureRegisters::new(sau_regions, config.fpu))
            }
            Security::Absent | Security::NonSecure => None,
        };
        Scs {
            config,
            nvic: Nvic::new(config.irq_count, config.priority_bits),
            vtor: config.init_vtor,
            sleep_on_exit: false,
            sleep_deep: false,
            ccr: 0,
            faults: Faults::default(),
            cpacr: 0,
            mpu: Mpu::new(config.mpu_regions),
            fpccr: ASPEN | LSPEN | if secure.is_some() { S } else { 0 },
            fpcar: 0,
            fpdscr: 0,
            systick: SysTick::new(config.systick_divider, config.systick_calib),
            secure,
            cpacr_ns: 0,
            vtor_ns: 0,
        }
    }

    /// CPACR.CP10, which decides who may use the FPU.
    pub fn cp10(&self) -> u32 {
        self.cpacr >> 20 & 3
    }

    /// FPCCR.ASPEN: a floating-point instruction sets CONTROL.FPCA.
    pub(crate) fn aspen(&self) -> bool {
        self.fpccr & ASPEN != 0
    }

    /// FPCCR.LSPEN: exception entry leaves the floating-point state to a
    /// lazy save.
    pub(crate) fn lspen(&self) -> bool {
        self.fpccr & LSPEN != 0
    }

    /// FPCCR.CLRONRET: exception return clears the handler's floating-point
    /// registers.
    pub(crate) fn clronret(&self) -> bool {
        self.fpccr & CLRONRET != 0
    }

    /// FPCCR.LSPACT: the lazy save is outstanding.
    pub(crate) fn lspact(&self) -> bool {
        self.fpccr & LSPACT != 0
    }

    pub(crate) fn lspact_set(&mut self, active: bool) {
        self.fpccr = self.fpccr & !LSPACT | if active { LSPACT } else { 0 };
    }

    /// FPCCR.SPLIMVIOL: the lazy save would go below the stack limit.
    pub(crate) fn splimviol(&self) -> bool {
        self.fpccr & SPLIMVIOL != 0
    }

    /// FPCCR.USER: the lazy save is to be made as unprivileged code.
    pub(crate) fn fpccr_user(&self) -> bool {
        self.fpccr & USER != 0
    }

    /// FPCAR: where the lazy save stores S0.
    pub(crate) fn fpcar(&self) -> u32 {
        self.fpcar
    }

    pub(crate) fn fpdscr(&self) -> u32 {
        self.fpdscr
    }

    /// UpdateFPCCR(): exception entry leaves the floating-point state to a
    /// lazy save at `addr` (DDI 0553B.z section E2.1.418).
    ///
    /// FPCCR records whether that violates the stack limit, whether the code
    /// was privileged and in Thread mode, and which faults could have been
    /// taken at its execution priority. MONRDY stays clear, as DebugMonitor
    /// is not modelled.
    pub(crate) fn fpccr_update(
        &mut self,
        addr: u32,
        violates: bool,
        privileged: bool,
        thread: bool,
        priority: i32,
    ) {
        self.fpcar = addr & !7;
        let ready = |number| self.faults.enabled(number) && priority > self.nvic.priority(number);
        let bits = [
            (true, LSPACT),
            (violates, SPLIMVIOL),
            (!privileged, USER),
            (thread, THREAD),
            (priority > -1, HFRDY),
            (ready(BUS_FAULT), BFRDY),
            (ready(MEM_MANAGE), MMRDY),
            (ready(USAGE_FAULT), UFRDY),
            (
                self.secure.as_ref().is_some_and(|secure| {
                    let of_fault = i32::from(secure.secure_fault_priority);
                    secure.secure_fault_enabled && priority > of_fault
                }),
                SFRDY,
            ),
        ];
        let state = bits.iter().filter(|&&(set, _)| set).fold(0, |state, &(_, bit)| state | bit);
        self.fpccr = self.fpccr & !(FPCCR_STATE | SFRDY) | state;
    }

    /// FPCCR.HFRDY: a HardFault could have been taken when exception entry left
    /// the floating-point state to a lazy save.
    pub(crate) fn hfrdy(&self) -> bool {
        self.fpccr & HFRDY != 0
    }

    /// FPCCR.MMRDY: as [`Scs::hfrdy`], for a MemManage fault.
    pub(crate) fn mmrdy(&self) -> bool {
        self.fpccr & MMRDY != 0
    }

    /// CCR.UNALIGN_TRP.
    pub(crate) fn unalign_trp(&self) -> bool {
        self.ccr & UNALIGN_TRP != 0
    }

    /// CCR.DIV_0_TRP.
    pub(crate) fn div_0_trp(&self) -> bool {
        self.ccr & DIV_0_TRP != 0
    }

    /// CCR.STKOFHFNMIGN: the stack limits do not hold in the NMI and
    /// HardFault handlers, or with FAULTMASK set.
    pub(crate) fn stkofhfnmign(&self) -> bool {
        self.ccr & STKOFHFNMIGN != 0
    }

    // ---- faults ----

    /// Whether unprivileged code may access the register at `offset`: only
    /// STIR, and only with CCR.USERSETMPEND set (DDI 0553B.z section
    /// D1.2.9).
    pub(crate) fn unprivileged_may_access(&self, offset: u32) -> bool {
        offset == reg::STIR && self.ccr & USERSETMPEND != 0
    }

    /// Record that `fault` happened, and give the exception that handles
    /// it, as [`Faults::raise`] does.
    pub(crate) fn raise(&mut self, fault: Fault, masks: Masks) -> u32 {
        self.faults.raise(fault, &self.nvic, masks)
    }

    /// Whether SHCSR enables the configurable fault exception `number`.
    pub(crate) fn fault_enabled(&self, number: u32) -> bool {
        self.faults.enabled(number)
    }

    /// Record that `fault` happened, as [`Faults::record`] does.
    pub(crate) fn fault_record(&mut self, fault: Fault) {
        self.faults.record(fault);
    }

    /// Escalate to HardFault, as [`Faults::escalate`] does.
    pub(crate) fn escalate(&mut self) -> u32 {
        self.faults.escalate()
    }

    // ---- SysTick ----

    /// Bring SysTick up to `cycle`: reaching zero sets COUNTFLAG, and pends
    /// the SysTick exception if TICKINT is set.
    pub(crate) fn sync(&mut self, cycle: u64) {
        if self.systick.pends(cycle) {
            self.nvic.set_pending(SYSTICK);
        }
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then.
    pub(crate) fn next_event(&self) -> Option<u64> {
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
        let (word, shift) = (offset & !3, 8 * (offset & 3));
        let new = (value & mask(size)) << shift;
        // CFSR's bits are cleared by writing ones: the other bytes are
        // written as zeros, and stay as they are.
        let old = if word == faults::reg::CFSR { 0 } else { self.word_read(word, cycle, 0)? };
        self.word_write(word, old & !(mask(size) << shift) | new, cycle, pc)
    }

    /// Read a register. `ipsr` is the core's, for ICSR.
    fn word_read(&mut self, offset: u32, cycle: u64, ipsr: u32) -> Result<u32, ComponentFault> {
        self.sync(cycle);
        if let Some(value) = self.systick.read(offset, cycle) {
            return Ok(value);
        }
        let unmodelled = ComponentFault::Unmodelled { what: name(offset) };
        Ok(match offset {
            reg::ICTR => self.nvic.ictr(),
            // NVIC_ITNSn is RAZ/WI from the Non-secure state (D1.2.188), and in
            // Secure state all interrupts are Secure. AFSR implemented (PM0264
            // rev 8 table 59), and STIR's INTID "reads as zero" (D1.2.239).
            reg::ACTLR | reg::CPPWR | reg::ITNS0..=reg::ITNS15 | reg::AFSR | reg::STIR => 0,
            nvic::ISER0..=nvic::IPR123 => self.nvic.read(offset).ok_or(unmodelled)?,
            reg::CPUID => self.config.cpuid,
            // PENDNMISET reads as "NMI exception pending" (D1.2.126).
            reg::ICSR => u32::from(self.nvic.is_pending(NMI)) << 31 | self.nvic.icsr(ipsr),
            reg::VTOR => self.vtor,
            // VECTKEYSTAT, and BFHFNMINS, which is RAO/WI without the
            // Security Extension (D1.2.3).
            reg::AIRCR => {
                let secure = self.secure.as_ref().map(|secure| secure.aircr);
                0xFA05_0000 | self.nvic.prigroup << 8 | secure.unwrap_or(aircr::BFHFNMINS)
            }
            reg::SCR => {
                let sleep_deep_s = self.secure.as_ref().is_some_and(|secure| secure.sleep_deep_s);
                u32::from(self.sleep_on_exit) << 1
                    | u32::from(self.sleep_deep) << 2
                    | u32::from(sleep_deep_s) << 3
                    | u32::from(self.nvic.sev_on_pend) << 4
            }
            reg::CCR => CCR_RES1 | self.ccr,
            reg::SHPR1..=reg::SHPR3 => {
                // PRI_7, SecureFault's (D1.2.234).
                let secure = self.secure.as_ref().filter(|_| offset == reg::SHPR1);
                self.nvic.shpr_read((offset - reg::SHPR1) / 4 + 1)
                    | secure.map_or(0, |secure| u32::from(secure.secure_fault_priority) << 24)
            }
            reg::SHCSR => {
                let enabled =
                    self.secure.as_ref().is_some_and(|secure| secure.secure_fault_enabled);
                self.faults.enables()
                    | if enabled { SECUREFAULTENA } else { 0 }
                    | self.nvic.state(&SHCSR_STATE)
                    | self.nvic.state(&SHCSR_READ_ONLY)
            }
            faults::reg::CFSR | faults::reg::HFSR | faults::reg::MMFAR | faults::reg::BFAR => {
                self.faults.read(offset)?
            }
            reg::ID_PFR0 => ID_PFR0,
            reg::ID_PFR1 if self.config.security.is_present() => ID_PFR1 | ID_PFR1_SECURITY,
            reg::ID_PFR1 => ID_PFR1,
            reg::CPACR => self.cpacr,
            _ if self.config.security.is_present() && security::is_secure_only(offset) => {
                self.secure.as_ref().map_or(Ok(0), |secure| secure.read(offset))?
            }
            mpu::reg::TYPE..=mpu::reg::RLAR_A3 | mpu::reg::MAIR0..=mpu::reg::MAIR1 => {
                self.mpu.read(offset)
            }
            // Without the FPU, they read as zero.
            reg::FPCCR..=reg::MVFR2 if !self.config.fpu => 0,
            reg::FPCCR => self.fpccr,
            reg::FPCAR => self.fpcar,
            reg::FPDSCR => self.fpdscr,
            reg::MVFR0 => MVFR0,
            reg::MVFR1 => MVFR1,
            reg::MVFR2 => MVFR2,
            _ => return Err(unmodelled),
        })
    }

    /// Write a register, by the instruction at `pc`.
    fn word_write(
        &mut self,
        offset: u32,
        value: u32,
        cycle: u64,
        pc: u32,
    ) -> Result<Requests, ComponentFault> {
        self.sync(cycle);
        let mut requests = Requests::default();
        if self.systick.write(offset, value, cycle) {
            return Ok(requests);
        }
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        match offset {
            // They disable parts of the core that the model does not have, and
            // let the FPU lose its state while it sleeps.
            reg::ACTLR | reg::CPPWR if value != 0 => return unmodelled(name(offset)),
            reg::ITNS0..=reg::ITNS15 if self.secure.is_some() && self.has_irqs(offset, value) => {
                return unmodelled(
                    "an interrupt that NVIC_ITNSn gives to the Non-secure state, as the core stays \
                     in Secure state",
                );
            }
            // Read-only, or RAZ/WI.
            reg::ICTR
            | reg::ACTLR
            | reg::CPPWR
            | reg::ITNS0..=reg::ITNS15
            | reg::CPUID
            | reg::AFSR..=reg::ID_PFR1
            | reg::MVFR0..=reg::MVFR2 => {}
            nvic::ISER0..=nvic::IPR123 => {
                let event = self.nvic.write(offset, value);
                requests.event = event.ok_or(ComponentFault::Unmodelled { what: name(offset) })?;
            }
            // PENDNMICLR and the bits as in ARMv7-M (D1.2.126).
            reg::ICSR => {
                let bits = [(31, 30, NMI), (28, 27, PENDSV), (26, 25, SYSTICK)];
                self.nvic.icsr_write(value, &bits, pc)?;
            }
            // TBLOFF is bits [31:7] (D1.2.272).
            reg::VTOR => {
                self.nvic.vtor_check(value, pc)?;
                self.vtor = value;
            }
            reg::AIRCR => requests.reset = self.aircr_write(value, pc)?,
            // SLEEPDEEPS is RAZ/WI from the Non-secure state (D1.2.230).
            reg::SCR => {
                if let Some(secure) = &mut self.secure {
                    secure.sleep_deep_s = value & 8 != 0;
                }
                self.sleep_on_exit = value & 2 != 0;
                self.sleep_deep = value & 4 != 0;
                self.nvic.sev_on_pend = value & 16 != 0;
            }
            reg::CCR => self.ccr_write(value & !CCR_IGNORED)?,
            // PRI_12, DebugMonitor's priority (D1.2.236).
            reg::SHPR3 if value & 0xFF != 0 => return unmodelled("DebugMonitor (SHPR3 PRI_12)"),
            reg::SHPR1..=reg::SHPR3 => {
                self.nvic.shpr_write((offset - reg::SHPR1) / 4 + 1, value);
                if let Some(secure) = self.secure.as_mut().filter(|_| offset == reg::SHPR1) {
                    secure.secure_fault_priority = self.nvic.priority_bits(value >> 24);
                }
            }
            reg::SHCSR => self.shcsr_write(value)?,
            faults::reg::CFSR | faults::reg::HFSR | faults::reg::MMFAR | faults::reg::BFAR => {
                self.faults.write(offset, value);
            }
            reg::CPACR => self.cpacr = self.cpacr_check(value, pc)?,
            _ if self.config.security.is_present() && security::is_secure_only(offset) => {
                if let Some(secure) = &mut self.secure {
                    secure.write(offset, value, pc)?;
                }
            }
            mpu::reg::TYPE..=mpu::reg::RLAR_A3 | mpu::reg::MAIR0..=mpu::reg::MAIR1 => {
                self.mpu.write(offset, value, pc)?;
            }
            reg::FPCCR..=reg::FPDSCR if !self.config.fpu => {}
            reg::FPCCR => self.fpccr_write(value)?,
            // Bits [2:0] are RES0 (D1.2.99).
            reg::FPCAR => self.fpcar = value & !7,
            reg::FPDSCR if value & !FPDSCR_FIELDS != 0 => {
                return unmodelled("FPDSCR's reserved bits");
            }
            reg::FPDSCR => self.fpdscr = value,
            reg::STIR => requests.event = self.nvic.stir_write(value),
            _ => return unmodelled(name(offset)),
        }
        Ok(requests)
    }

    /// Write SHCSR.
    fn shcsr_write(&mut self, value: u32) -> Result<(), ComponentFault> {
        if let Some(secure) = &mut self.secure {
            if value & SECUREFAULT_STATE != 0 {
                let what = "SecureFault pending or active in SHCSR";
                return Err(ComponentFault::Unmodelled { what });
            }
            secure.secure_fault_enabled = value & SECUREFAULTENA != 0;
        }
        self.faults.write_enables(value)?;
        self.nvic.state_set(&SHCSR_STATE, value);
        Ok(())
    }

    /// Write FPCCR.
    fn fpccr_write(&mut self, value: u32) -> Result<(), ComponentFault> {
        let what = if value & !(FPCCR_CONTROL | FPCCR_STATE | FPCCR_SECURE) != 0 {
            "FPCCR's reserved bits"
        } else if self.secure.is_none() {
            self.fpccr = value & !FPCCR_SECURE;
            return Ok(());
        } else if value & TS != 0 {
            "FPCCR.TS"
        } else if value & S == 0 {
            "FPCCR.S clear, for floating-point state of the Non-secure state"
        } else {
            self.fpccr = value;
            return Ok(());
        };
        Err(ComponentFault::Unmodelled { what })
    }

    /// Whether NVIC_ITNSn at `offset` has a bit of `value` for an interrupt
    /// that the chip has.
    fn has_irqs(&self, offset: u32, value: u32) -> bool {
        let first = 8 * (offset - reg::ITNS0);
        match self.config.irq_count.saturating_sub(first) {
            0 => false,
            count => value << 32u32.saturating_sub(count) != 0,
        }
    }

    /// What CPACR keeps of `value`, written by the instruction at `pc`.
    fn cpacr_check(&self, value: u32, pc: u32) -> Result<u32, ComponentFault> {
        if !self.config.fpu {
            return Ok(0);
        }
        // "If the value of this field is not programmed to the same value as
        // the CP10 field, then the value is UNKNOWN" (D1.2.14, CP11).
        if value >> 20 & 3 != value >> 22 & 3 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "CPACR with CP10 and CP11 different",
            });
        }
        Ok(value & CPACR_FPU)
    }

    /// Read the Non-secure state's register at `offset`, as the other state
    /// sees it from [`NON_SECURE_BASE`]. Non-secure software reads zero from
    /// "the entire alias space" (100230 0004-00 section B2.1).
    pub(crate) fn non_secure_read(&self, offset: u32) -> Result<u32, ComponentFault> {
        match offset {
            _ if self.secure.is_none() => Ok(0),
            reg::CPACR => Ok(self.cpacr_ns),
            reg::VTOR => Ok(self.vtor_ns),
            _ => Err(ComponentFault::Unmodelled { what: non_secure_name(offset & !3) }),
        }
    }

    /// Write the Non-secure state's register at `offset`, by the instruction
    /// at `pc`. A write by Non-secure software is ignored.
    ///
    /// Those with a model only keep what Secure software writes, which changes
    /// nothing while the core stays in Secure state. The others would.
    pub(crate) fn non_secure_write(
        &mut self,
        offset: u32,
        value: u32,
        pc: u32,
    ) -> Result<(), ComponentFault> {
        match offset {
            _ if self.secure.is_none() => {}
            reg::CPACR => self.cpacr_ns = self.cpacr_check(value, pc)?,
            reg::VTOR => {
                self.nvic.vtor_check(value, pc)?;
                self.vtor_ns = value;
            }
            _ => return Err(ComponentFault::Unmodelled { what: non_secure_name(offset & !3) }),
        }
        Ok(())
    }

    /// Write CCR.
    fn ccr_write(&mut self, value: u32) -> Result<(), ComponentFault> {
        let modelled = USERSETMPEND | UNALIGN_TRP | DIV_0_TRP | STKOFHFNMIGN;
        if value & !modelled != CCR_RES1 {
            return Err(ComponentFault::Unmodelled {
                what: "CCR other than its reset value, apart from USERSETMPEND, UNALIGN_TRP, \
                       DIV_0_TRP and STKOFHFNMIGN",
            });
        }
        self.ccr = value & modelled;
        Ok(())
    }

    /// Write AIRCR. Returns whether SYSRESETREQ was written.
    ///
    /// PM0264 rev 8 table 66 has SYSRESETREQ as RAZ/WI without the Security
    /// Extension, but its table 67 and DDI 0553B.z section D1.2.3 let the
    /// Non-secure state request a reset unless SYSRESETREQS is set, which
    /// without the extension it never is.
    fn aircr_write(&mut self, value: u32, pc: u32) -> Result<bool, ComponentFault> {
        // Without the key, the write is ignored (D1.2.3).
        if value >> 16 != 0x05FA {
            return Ok(false);
        }
        if value & 2 != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "VECTCLRACTIVE written outside debug state",
            });
        }
        if let Some(secure) = &mut self.secure {
            // They would then target the Non-secure state.
            if value & aircr::BFHFNMINS != 0 {
                return Err(ComponentFault::Unmodelled {
                    what: "AIRCR.BFHFNMINS set by Secure software",
                });
            }
            secure.aircr = value & (aircr::PRIS | aircr::SYSRESETREQS);
        }
        self.nvic.prigroup = value >> 8 & 7;
        Ok(value & 4 != 0)
    }
}
