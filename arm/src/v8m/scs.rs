//! The System Control Space of the Cortex-M33: the core's own registers at
//! 0xE000_E000 (SysTick, the NVIC and the System Control Block) and the
//! exception state they control.
//!
//! The registers are those of the Security state that the core is in, which
//! without the Security Extension is the Non-secure one. Secure software also
//! sees the Non-secure state's, from 0xE002_E000. A core with both states has
//! two of most registers, and some have bits that both states share, or that
//! only one of them sees (DDI 0553B.z section D1.2).
//!
//! Any without a model faults when touched, naming the register (DDI 0553B.z
//! section D1.1): debug but for DEMCR.TRCENA, and most of the identification
//! registers. So do the NVIC registers past the interrupts the chip has.

use std::sync::Arc;

use microsim_core::chip::DomainCount;
use microsim_core::{ComponentFault, FindingKind};

use super::Config;
use super::coprocessor::Present;
use super::mpu::{self, Mpu};
use super::security::{self, NSACR_FPU, SecureRegisters, Security, aircr};
use crate::Size;
use crate::dwt::Dwt;
use crate::faults::{self, BFSR, BUSFAULTENA, Fault, Faults, SFARVALID, Violation};
use crate::nvic::exception::*;
use crate::nvic::{self as nvic_state, MAX_IRQS, Nvic, Set, StateBit, reg as nvic};
use crate::systick::SysTick;
use crate::systick::reg::SYST_CSR;
use crate::v8m::priority::Target;

/// Where the System Control Space starts and ends.
pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

/// Where the registers of the Non-secure state start for Secure software.
pub const NON_SECURE_BASE: u32 = 0xE002_E000;
pub const NON_SECURE_LAST: u32 = 0xE002_EFFF;

/// SYST_CALIB.NOREF: SysTick has no reference clock (DDI 0553B.z section
/// D1.2.240).
const NOREF: u32 = 1 << 31;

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
    pub const DEMCR: u32 = 0xDFC;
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
const SECUREFAULT_STATE: [StateBit; 2] = [(20, SECURE_FAULT, true), (4, SECURE_FAULT, false)];

/// The system exceptions of which each Security state has its own (section
/// B3.13). SysTick is one, as the core has two timers.
pub(super) const BANKED: [u32; 6] = [HARD_FAULT, MEM_MANAGE, USAGE_FAULT, SVCALL, PENDSV, SYSTICK];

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
            || offset & !3 == security::reg::NSACR
            || security.is_present() && security::is_secure_only(offset & !3))
}

/// The bits of a value of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

/// CFSR's BFARVALID.
const BFARVALID: u32 = 1 << 15;

/// ACTLR.EXTEXCLALL (100230 0004-00 section B2.2).
const EXTEXCLALL: u32 = 1 << 29;

/// CPACR's CP10 and CP11 fields (DDI 0553B.z section D1.2.14).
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
/// Those that each Security state has.
const FPCCR_BANKED: u32 = ASPEN | UFRDY | SPLIMVIOL | MMRDY | THREAD | USER | LSPACT;
/// Those that are RAZ/WI from the Non-secure state with AIRCR.BFHFNMINS clear.
const FPCCR_BUS_FAULT: u32 = BFRDY | HFRDY;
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
    reg::DEMCR => "DEMCR",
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
            | reg::DEMCR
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
    /// What the write shows that is probably a mistake.
    pub finding: Option<(FindingKind, &'static str)>,
}

/// The registers of which each Security state has its own, and those bits of
/// others that each has (section D1.2). The rest is the same in both.
#[derive(Clone, Debug)]
struct Bank {
    vtor: u32,
    sleep_on_exit: bool,
    /// CCR's bits that software can set, in their place.
    ccr: u32,
    /// What belongs to BusFault and HardFault, which the states share, is with
    /// the state that BusFault targets, and SFAR with the Secure one. The core
    /// has "two physical fault address registers" (PM0264 rev 8 section
    /// 2.6.3).
    faults: Faults,
    /// CPACR. DDI 0553B.z section D1.2.14 leaves it UNKNOWN at reset. Here they
    /// deny access, so that firmware that forgets to permit it finds out.
    cpacr: u32,
    /// ACTLR, of which only EXTEXCLALL can be set.
    actlr: u32,
    mpu: Mpu,
    /// FPCCR's bits in [`FPCCR_BANKED`].
    fpccr: u32,
    /// FPCAR and FPDSCR: where a lazy save goes, and what FPSCR starts from.
    /// Both are zero at reset (100230 0004-00 table B5-1).
    fpcar: u32,
    fpdscr: u32,
    systick: SysTick,
}

impl Bank {
    fn new(config: &Config) -> Bank {
        Bank {
            vtor: config.init_vtor,
            sleep_on_exit: false,
            ccr: 0,
            faults: Faults::default(),
            cpacr: 0,
            actlr: 0,
            mpu: Mpu::new(config.mpu_regions, config.cpuid),
            fpccr: ASPEN,
            fpcar: 0,
            fpdscr: 0,
            systick: match config.systick_divider {
                None if config.systick_calib & NOREF == 0 => {
                    SysTick::without_model(config.systick_calib)
                }
                divider => SysTick::new(divider, config.systick_calib),
            },
        }
    }
}

/// What a core with both Security states has besides.
#[derive(Clone, Debug)]
pub(super) struct Both {
    /// The registers of the state that the core is not in, and its system
    /// exceptions.
    other: Bank,
    pub(super) exceptions: nvic_state::Bank,
    pub(super) registers: SecureRegisters,
}

/// The System Control Space.
#[derive(Clone, Debug)]
pub struct Scs {
    config: Config,
    /// DWT_CYCCNT, and DEMCR.
    pub(super) dwt: Dwt,
    /// The exceptions' states and priorities. Of the system exceptions that
    /// each Security state has, they are the ones of the state that the core is
    /// in.
    pub nvic: Nvic,
    /// The registers of the state that the core is in.
    own: Bank,
    pub sleep_deep: bool,
    /// FPCCR's bits that are not in [`FPCCR_BANKED`].
    fpccr: u32,
    /// Whether the core is in Secure state.
    secure: bool,
    /// For a core with both Security states. Its registers are here as those
    /// of the state it is in, so that nothing has to ask for the state until
    /// it changes, and a core with one state pays nothing.
    pub(super) both: Option<Box<Both>>,
    /// The coprocessors that the chip adds.
    coprocessors: Present,
    /// SysTick's reference clock, if it is not a fraction of the core's. Each
    /// state's timer has the same.
    pub(super) reference: Option<Arc<DomainCount>>,
}

impl Scs {
    pub fn new(config: Config) -> Scs {
        Scs::with_coprocessors(config, Present::default())
    }

    /// As [`Scs::new`], of a core that has the coprocessors `present` besides
    /// the FPU.
    pub(super) fn with_coprocessors(config: Config, present: Present) -> Scs {
        let both = match config.security {
            Security::Secure { sau_regions, idau } => Some(Box::new(Both {
                // VTOR_NS is UNKNOWN at reset (section D1.2.272), and zero
                // here.
                other: Bank { vtor: 0, ..Bank::new(&config) },
                exceptions: nvic_state::Bank::default(),
                registers: SecureRegisters::new(
                    sau_regions,
                    idau,
                    u32::from(present.non_secure) | if config.fpu { NSACR_FPU } else { 0 },
                ),
            })),
            Security::Absent | Security::NonSecure => None,
        };
        Scs {
            config,
            dwt: Dwt::new(config.dwt_ctrl),
            nvic: Nvic::new(config.irq_count, config.priority_bits),
            own: Bank::new(&config),
            sleep_deep: false,
            fpccr: LSPEN | if both.is_some() { S } else { 0 },
            secure: both.is_some(),
            both,
            coprocessors: present,
            reference: None,
        }
    }

    // ---- the Security states ----

    /// Whether the core is in Secure state.
    #[inline]
    pub(super) fn is_secure(&self) -> bool {
        self.secure
    }

    /// Whether software sees only what belongs to the Non-secure state, of a
    /// core that has both.
    #[inline]
    pub(super) fn is_restricted(&self) -> bool {
        self.both.is_some() && !self.secure
    }

    /// Go to the other Security state, of a core that has both.
    pub(super) fn state_change(&mut self) {
        let Some(both) = &mut self.both else { return };
        std::mem::swap(&mut self.own, &mut both.other);
        self.nvic.bank_swap(&mut both.exceptions, Set::of(BANKED));
        self.secure = !self.secure;
        self.irqs_show();
    }

    /// Show the external interrupts that software in this state may see: "all
    /// others are RAZ/WI" (section D1.2.188 and those of the NVIC's registers).
    fn irqs_show(&mut self) {
        let Some(both) = &self.both else { return };
        let irqs = if self.secure { self.nvic.irqs() } else { both.registers.itns };
        self.nvic.visible_set(irqs);
    }

    /// Whether AIRCR.BFHFNMINS gives BusFault and NMI to the Non-secure state,
    /// so that its software sees what belongs to them.
    fn bfhfnmins(&self) -> bool {
        self.both.as_ref().is_none_or(|both| both.registers.bfhfnmins())
    }

    /// Whether software sees what belongs to BusFault, HardFault and NMI.
    fn shows_bus_fault(&self) -> bool {
        self.secure || self.bfhfnmins()
    }

    /// The registers of the Secure state, or of the Non-secure one.
    fn bank(&self, secure: bool) -> &Bank {
        match &self.both {
            Some(both) if secure != self.secure => &both.other,
            _ => &self.own,
        }
    }

    fn bank_mut(&mut self, secure: bool) -> &mut Bank {
        match &mut self.both {
            Some(both) if secure != self.secure => &mut both.other,
            _ => &mut self.own,
        }
    }

    /// The faults of the state that BusFault targets, with those that belong
    /// to it and HardFault.
    pub(super) fn bus_faults(&self) -> &Faults {
        &self.bank(!self.bfhfnmins()).faults
    }

    pub(super) fn bus_faults_mut(&mut self) -> &mut Faults {
        let secure = !self.bfhfnmins();
        &mut self.bank_mut(secure).faults
    }

    /// The faults of the Secure state, or of the Non-secure one.
    pub(super) fn faults(&self, secure: bool) -> &Faults {
        &self.bank(secure).faults
    }

    /// The MPU of the Secure state, or of the Non-secure one.
    pub(super) fn mpu(&self, secure: bool) -> &Mpu {
        &self.bank(secure).mpu
    }

    /// The MPU of the state that the core is in.
    #[inline]
    pub(super) fn own_mpu(&self) -> &Mpu {
        &self.own.mpu
    }

    /// VTOR of the Secure state, or of the Non-secure one.
    pub(super) fn vtor(&self, secure: bool) -> u32 {
        self.bank(secure).vtor
    }

    /// SCR.SLEEPONEXIT of the state that the core is in.
    pub(super) fn sleep_on_exit(&self) -> bool {
        self.own.sleep_on_exit
    }

    /// What the attribution units say of `addr`, for a data access of the
    /// Secure state, or of the Non-secure one. A core without the extension, or
    /// that stays in Non-secure state, does not ask.
    pub(super) fn attribution(&self, addr: u32, secure: bool) -> Option<security::Attribution> {
        Some(self.both.as_ref()?.registers.attribution(addr, secure))
    }

    /// As [`Scs::attribution`], for a fetch in the state that the core is in.
    #[inline]
    pub(super) fn fetch_attribution(&self, addr: u32) -> Option<security::Attribution> {
        Some(self.both.as_ref()?.registers.fetch_attribution(addr, self.secure))
    }

    /// Whether ACTLR has every exclusive access leave the core, for the chip's
    /// global monitor.
    pub(super) fn exclusives_leave(&self) -> bool {
        self.own.actlr & EXTEXCLALL != 0
    }

    /// The bits of ACTLR with a model: EXTEXCLALL, with a global monitor.
    fn actlr_bits(&self) -> u32 {
        if self.config.global_monitor.is_some() { EXTEXCLALL } else { 0 }
    }

    /// CPACR's field of coprocessor `number`, of the Secure state or of the
    /// Non-secure one, which decides who may use it. The FPU's is that of CP10.
    pub(super) fn cpacr_field(&self, number: u32, secure: bool) -> u32 {
        self.bank(secure).cpacr >> (2 * number) & 3
    }

    /// Whether NSACR leaves coprocessor `number` to the Non-secure state.
    pub(super) fn nsacr_permits(&self, number: u32) -> bool {
        self.both.as_ref().is_none_or(|both| both.registers.nsacr_permits(number))
    }

    /// FPCCR.S: the floating-point state is that of Secure code.
    pub(super) fn fp_is_secure(&self) -> bool {
        self.fpccr & S != 0
    }

    pub(super) fn fp_is_secure_set(&mut self, secure: bool) {
        self.fpccr = self.fpccr & !S | if secure { S } else { 0 };
    }

    /// FPCCR.ASPEN: a floating-point instruction sets CONTROL.FPCA.
    pub(crate) fn aspen(&self) -> bool {
        self.own.fpccr & ASPEN != 0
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
    ///
    /// Each state has one, and that of the floating-point state in the
    /// registers is the one of FPCCR.S.
    pub fn lspact(&self, secure: bool) -> bool {
        self.bank(secure).fpccr & LSPACT != 0
    }

    pub(super) fn lspact_clear(&mut self, secure: bool) {
        self.bank_mut(secure).fpccr &= !LSPACT;
    }

    /// FPCCR.TS: all of the floating-point registers of Secure code are treated
    /// as Secure, S16 to S31 too.
    pub(super) fn fp_all_is_secure(&self) -> bool {
        self.fpccr & TS != 0
    }

    /// FPCCR.SPLIMVIOL: the lazy save would go below the stack limit.
    pub(super) fn splimviol(&self, secure: bool) -> bool {
        self.bank(secure).fpccr & SPLIMVIOL != 0
    }

    /// FPCCR.USER: the lazy save is to be made as unprivileged code.
    pub(super) fn fpccr_user(&self, secure: bool) -> bool {
        self.bank(secure).fpccr & USER != 0
    }

    /// FPCAR: where the lazy save stores S0.
    pub(super) fn fpcar(&self, secure: bool) -> u32 {
        self.bank(secure).fpcar
    }

    pub(crate) fn fpdscr(&self) -> u32 {
        self.own.fpdscr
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
        let secure = self.secure;
        let ready = |number, secure| {
            let target = self.target(number, secure);
            self.fault_enabled(target) && priority > self.priority(target)
        };
        let shared = [
            (priority > -1, HFRDY),
            (ready(BUS_FAULT, secure), BFRDY),
            (ready(SECURE_FAULT, secure), SFRDY),
            (secure, S),
        ];
        let banked = [
            (true, LSPACT),
            (violates, SPLIMVIOL),
            (!privileged, USER),
            (thread, THREAD),
            (ready(MEM_MANAGE, secure), MMRDY),
            (ready(USAGE_FAULT, secure), UFRDY),
        ];
        let other_ufrdy = ready(USAGE_FAULT, !secure);
        let bits = |bits: &[(bool, u32)]| {
            bits.iter().filter(|&&(set, _)| set).fold(0, |state, &(_, bit)| state | bit)
        };
        self.fpccr = self.fpccr & !(FPCCR_STATE | SFRDY | S) | bits(&shared);
        self.own.fpccr = self.own.fpccr & ASPEN | bits(&banked);
        self.own.fpcar = addr & !7;
        if let Some(both) = &mut self.both {
            let other = &mut both.other.fpccr;
            *other = *other & !UFRDY | if other_ufrdy { UFRDY } else { 0 };
        }
    }

    /// FPCCR.HFRDY: a HardFault could have been taken when exception entry left
    /// the floating-point state to a lazy save.
    pub(crate) fn hfrdy(&self) -> bool {
        self.fpccr & HFRDY != 0
    }

    /// FPCCR.MMRDY: as [`Scs::hfrdy`], for a MemManage fault.
    pub(super) fn mmrdy(&self, secure: bool) -> bool {
        self.bank(secure).fpccr & MMRDY != 0
    }

    /// FPCCR.UFRDY: as [`Scs::hfrdy`], for a UsageFault.
    pub(super) fn ufrdy(&self, secure: bool) -> bool {
        self.bank(secure).fpccr & UFRDY != 0
    }

    /// FPCCR.SFRDY: as [`Scs::hfrdy`], for a SecureFault.
    pub(super) fn sfrdy(&self) -> bool {
        self.fpccr & SFRDY != 0
    }

    /// CCR.UNALIGN_TRP.
    pub(crate) fn unalign_trp(&self) -> bool {
        self.own.ccr & UNALIGN_TRP != 0
    }

    /// CCR.DIV_0_TRP.
    pub(crate) fn div_0_trp(&self) -> bool {
        self.own.ccr & DIV_0_TRP != 0
    }

    /// CCR.STKOFHFNMIGN of the Secure state, or of the Non-secure one: its
    /// stack limits do not hold in its NMI and HardFault handlers, or with its
    /// FAULTMASK set.
    pub(super) fn stkofhfnmign(&self, secure: bool) -> bool {
        self.bank(secure).ccr & STKOFHFNMIGN != 0
    }

    // ---- faults ----

    /// Whether unprivileged code may access the register at `offset`: only
    /// STIR, and only with CCR.USERSETMPEND set (DDI 0553B.z section
    /// D1.2.9).
    pub(crate) fn unprivileged_may_access(&self, offset: u32) -> bool {
        offset == reg::STIR && self.own.ccr & USERSETMPEND != 0
    }

    /// Record that `fault` happened, for the Secure state or the Non-secure one
    /// to handle.
    ///
    /// The Secure state's fault address register is SFAR too. DDI 0553B.z
    /// section E2.1.419 has a fault replace the address of one before. PM0264
    /// rev 8 section 2.6.3 has the first one stay until software clears its
    /// valid bit, which no measurement confirms.
    pub(super) fn fault_record(&mut self, fault: Fault, secure: bool) {
        let faults = &mut self.bank_mut(secure).faults;
        let address = match fault {
            Fault::Secure(violation) => {
                if let Violation::Access(addr) | Violation::LazySave(addr) = violation {
                    faults.address_record(addr);
                }
                if let Some(both) = &mut self.both {
                    both.registers.record(violation);
                }
                return;
            }
            Fault::PreciseBusError(_) | Fault::DataAccess(_) => true,
            _ => false,
        };
        faults.record(fault);
        if let Some(both) = self.both.as_mut().filter(|_| address && secure) {
            both.registers.sfsr &= !SFARVALID;
        }
    }

    // ---- SysTick ----

    /// Bring SysTick up to `cycle`: reaching zero sets COUNTFLAG, and pends
    /// the SysTick exception if TICKINT is set. Each state has a timer, and
    /// both count.
    pub(crate) fn sync(&mut self, cycle: u64) {
        if self.own.systick.pends(cycle) {
            self.nvic.set_pending(SYSTICK);
        }
        if let Some(both) = &mut self.both
            && both.other.systick.pends(cycle)
        {
            both.exceptions.set_pending(SYSTICK);
        }
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then.
    pub(crate) fn next_event(&self) -> Option<u64> {
        let other = self.both.as_ref().and_then(|both| both.other.systick.next_event());
        self.own.systick.next_event().into_iter().chain(other).min()
    }

    /// Stop SysTick's clocks at `cycle`, as deep sleep does.
    pub(crate) fn systick_stop(&mut self, cycle: u64) {
        self.sync(cycle);
        self.systicks().for_each(|systick| systick.stop(cycle));
    }

    /// Start SysTick's clocks again at `cycle`.
    pub(crate) fn systick_start(&mut self, cycle: u64) {
        self.systicks().for_each(|systick| systick.start(cycle));
    }

    /// Have the reference clock of the timers be `count`.
    pub(crate) fn reference_set(&mut self, count: Arc<DomainCount>) {
        self.systicks().for_each(|systick| systick.reference_set(count.clone()));
        self.reference = Some(count);
    }

    /// The timer of each state.
    fn systicks(&mut self) -> impl Iterator<Item = &mut SysTick> {
        let other = self.both.iter_mut().map(|both| &mut both.other.systick);
        std::iter::once(&mut self.own.systick).chain(other)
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
        if let Some(value) = self.own.systick.read(offset, cycle) {
            return Ok(value);
        }
        let unmodelled = ComponentFault::Unmodelled { what: self.name(offset) };
        Ok(match offset {
            // "RAZ/WI from Non-secure state" (section D1.2.188).
            reg::ITNS0..=reg::ITNS15 => {
                let first = IRQ0 + 8 * (offset - reg::ITNS0);
                match self.both.as_ref().filter(|_| self.secure && first < IRQ0 + MAX_IRQS) {
                    Some(both) => both.registers.itns.word(first),
                    None => 0,
                }
            }
            reg::ICTR => self.nvic.ictr(),
            // AFSR is not implemented (PM0264 rev 8 table 59), and STIR's INTID
            // "reads as zero" (D1.2.239).
            reg::CPPWR | reg::AFSR | reg::STIR => 0,
            reg::ACTLR => self.own.actlr,
            nvic::ISER0..=nvic::IPR123 => self.nvic.read(offset).ok_or(unmodelled)?,
            reg::CPUID => self.config.cpuid,
            // PENDNMISET reads as "NMI exception pending" (D1.2.126).
            reg::ICSR => {
                let nmi = self.shows_bus_fault() && self.nvic.is_pending(NMI);
                u32::from(nmi) << 31 | self.icsr(ipsr)
            }
            reg::VTOR => self.own.vtor,
            // VECTKEYSTAT, and BFHFNMINS, which is RAO/WI without the
            // Security Extension (D1.2.3).
            reg::AIRCR => {
                let of_secure = match &self.both {
                    Some(both) if self.secure => both.registers.aircr,
                    Some(both) => both.registers.aircr & aircr::BFHFNMINS,
                    None => aircr::BFHFNMINS,
                };
                0xFA05_0000 | self.nvic.prigroup << 8 | of_secure
            }
            reg::SCR => {
                let sleep_deep_s = self.sleep_deep_s();
                u32::from(self.own.sleep_on_exit) << 1
                    | u32::from(self.sleep_deep && (self.secure || !sleep_deep_s)) << 2
                    | u32::from(self.secure && sleep_deep_s) << 3
                    | u32::from(self.nvic.sev_on_pend()) << 4
            }
            reg::CCR => CCR_RES1 | self.own.ccr,
            reg::SHPR1..=reg::SHPR3 => {
                self.nvic.shpr_read((offset - reg::SHPR1) / 4 + 1) & !self.shpr_hidden(offset)
            }
            reg::SHCSR => self.shcsr_read(),
            faults::reg::CFSR => {
                let shared =
                    if self.shows_bus_fault() { self.bus_faults().read(offset)? } else { 0 };
                self.own.faults.read(offset)? & !BFSR | shared & BFSR
            }
            faults::reg::HFSR | faults::reg::BFAR if !self.shows_bus_fault() => 0,
            faults::reg::HFSR | faults::reg::BFAR => self.bus_faults().read(offset)?,
            faults::reg::MMFAR => self.own.faults.read(offset)?,
            reg::ID_PFR0 => ID_PFR0,
            reg::ID_PFR1 if self.config.security.is_present() => ID_PFR1 | ID_PFR1_SECURITY,
            reg::ID_PFR1 => ID_PFR1,
            reg::CPACR => self.own.cpacr,
            _ if self.config.security.is_present() && security::is_secure_only(offset) => {
                match self.both.as_ref().filter(|_| self.secure) {
                    Some(_) if offset == security::reg::SFAR => {
                        self.own.faults.read(faults::reg::MMFAR)?
                    }
                    Some(both) => both.registers.read(offset),
                    None => 0,
                }
            }
            security::reg::NSACR => security::NSACR_ABSENT,
            mpu::reg::TYPE..=mpu::reg::RLAR_A3 | mpu::reg::MAIR0..=mpu::reg::MAIR1 => {
                self.own.mpu.read(offset)
            }
            // Without the FPU, they read as zero.
            reg::FPCCR..=reg::MVFR2 if !self.config.fpu => 0,
            reg::FPCCR => self.own.fpccr | self.fpccr & self.fpccr_shown(),
            reg::FPCAR => self.own.fpcar,
            reg::FPDSCR => self.own.fpdscr,
            reg::MVFR0 => MVFR0,
            reg::MVFR1 => MVFR1,
            reg::MVFR2 => MVFR2,
            reg::DEMCR => self.dwt.demcr_read().ok_or(unmodelled)?,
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
        if self.own.systick.write(offset, value, cycle) {
            return self.systick_written(offset);
        }
        let mut requests = Requests::default();
        let name = self.name(offset);
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        match offset {
            // They disable parts of the core that the model does not have, and
            // let the FPU lose its state while it sleeps.
            reg::CPPWR if value != 0 => return unmodelled(name),
            reg::ACTLR if value & !self.actlr_bits() != 0 => return unmodelled(name),
            reg::ACTLR => self.own.actlr = value,
            reg::ITNS0..=reg::ITNS15 => self.itns_write(8 * (offset - reg::ITNS0), value),
            // Read-only, or RAZ/WI.
            reg::ICTR
            | reg::CPPWR
            | reg::CPUID
            | reg::AFSR..=reg::ID_PFR1
            | reg::MVFR0..=reg::MVFR2 => {}
            nvic::ISER0..=nvic::IPR123 => {
                let event = self.nvic.write(offset, value);
                requests.event = event.ok_or(ComponentFault::Unmodelled { what: name })?;
            }
            // PENDNMICLR and the bits as in ARMv7-M (D1.2.126).
            reg::ICSR => {
                let bits = [(28, 27, PENDSV), (26, 25, SYSTICK), (31, 30, NMI)];
                let shown = if self.shows_bus_fault() { 3 } else { 2 };
                self.nvic.icsr_write(value, &bits[..shown], pc)?;
            }
            // TBLOFF is bits [31:7] (D1.2.272).
            reg::VTOR => {
                self.nvic.vtor_check(value, pc)?;
                self.own.vtor = value;
            }
            reg::AIRCR => requests.reset = self.aircr_write(value, pc)?,
            reg::SCR => self.scr_write(value),
            reg::CCR => self.ccr_write(value & !CCR_IGNORED)?,
            // PRI_12, DebugMonitor's priority (D1.2.236).
            reg::SHPR3 if value & 0xFF != 0 => return unmodelled("DebugMonitor (SHPR3 PRI_12)"),
            reg::SHPR1..=reg::SHPR3 => {
                let n = (offset - reg::SHPR1) / 4 + 1;
                let hidden = self.shpr_hidden(offset);
                self.nvic.shpr_write(n, value & !hidden | self.nvic.shpr_read(n) & hidden);
                // PRI_7, which only a core with the state has.
                if self.secure && offset == reg::SHPR1 {
                    self.nvic.system_priority_set(SECURE_FAULT, value >> 24);
                }
            }
            reg::SHCSR => self.shcsr_write(value)?,
            faults::reg::CFSR => {
                self.own.faults.write(offset, value & !BFSR);
                if self.shows_bus_fault() {
                    self.bus_faults_mut().write(offset, value & BFSR);
                }
            }
            faults::reg::HFSR | faults::reg::BFAR => {
                if self.shows_bus_fault() {
                    self.bus_faults_mut().write(offset, value);
                }
            }
            faults::reg::MMFAR => self.own.faults.write(offset, value),
            reg::CPACR => self.own.cpacr = self.cpacr_fields(value),
            _ if self.config.security.is_present() && security::is_secure_only(offset) => {
                self.secure_write(offset, value, pc)?;
            }
            security::reg::NSACR => {}
            mpu::reg::TYPE..=mpu::reg::RLAR_A3 | mpu::reg::MAIR0..=mpu::reg::MAIR1 => {
                self.own.mpu.write(offset, value, pc)?;
            }
            reg::FPCCR..=reg::FPDSCR if !self.config.fpu => {}
            reg::FPCCR => self.fpccr_write(value)?,
            // Bits [2:0] are RES0 (D1.2.99).
            reg::FPCAR => self.own.fpcar = value & !7,
            reg::FPDSCR if value & !FPDSCR_FIELDS != 0 => {
                return unmodelled("FPDSCR's reserved bits");
            }
            reg::FPDSCR => self.own.fpdscr = value,
            reg::STIR => requests.event = self.nvic.stir_write(value),
            reg::DEMCR if self.dwt.demcr_write(value, cycle).is_some() => {}
            _ => return unmodelled(name),
        }
        Ok(requests)
    }

    /// What comes of a write to SysTick's register at `offset`, which has it.
    fn systick_written(&self, offset: u32) -> Result<Requests, ComponentFault> {
        if self.own.systick.is_stuck() {
            return Err(ComponentFault::Unmodelled { what: "SysTick's reference clock" });
        }
        let has_no_clock = offset == SYST_CSR && self.own.systick.has_no_clock();
        let finding = has_no_clock.then_some((FindingKind::ClockStopped, "SysTick"));
        Ok(Requests { finding, ..Requests::default() })
    }

    /// Write the register at `offset`, one of the Secure state alone, which is
    /// RAZ/WI from the other.
    fn secure_write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        let Some(both) = self.both.as_mut().filter(|_| self.secure) else { return Ok(()) };
        if offset != security::reg::SFAR {
            return both.registers.write(offset, value, pc);
        }
        self.own.faults.write(faults::reg::MMFAR, value);
        Ok(())
    }

    /// Write SCR. SLEEPDEEPS is RAZ/WI from the Non-secure state (D1.2.230).
    fn scr_write(&mut self, value: u32) {
        if let Some(both) = self.both.as_mut().filter(|_| self.secure) {
            both.registers.sleep_deep_s = value & 8 != 0;
        }
        self.own.sleep_on_exit = value & 2 != 0;
        if self.secure || !self.sleep_deep_s() {
            self.sleep_deep = value & 4 != 0;
        }
        self.events_update(value & 16 != 0);
    }

    /// What the register at `offset` is called, for a fault.
    fn name(&self, offset: u32) -> &'static str {
        if self.is_restricted() { non_secure_name(offset) } else { name(offset) }
    }

    /// What ICSR reads as, but for bit 31, NMI's.
    fn icsr(&self, ipsr: u32) -> u32 {
        const VECTPENDING_AND_RETTOBASE: u32 = 0x1FF << 12 | 1 << 11;
        if self.both.is_none() {
            return self.nvic.icsr(ipsr);
        }
        // VECTPENDING and RETTOBASE are of the exceptions of both states.
        let pending = self.most_urgent_pending().map_or(0, |target| target.number);
        self.nvic.icsr(ipsr) & !VECTPENDING_AND_RETTOBASE
            | pending << 12
            | u32::from(self.active_count() <= 1) << 11
    }

    /// SCR.SLEEPDEEPS.
    fn sleep_deep_s(&self) -> bool {
        self.both.as_ref().is_some_and(|both| both.registers.sleep_deep_s)
    }

    /// Write SCR.SEVONPEND, or keep it when the states of the interrupts
    /// change: "whether an interrupt assigned to the same Security state as the
    /// SEVONPEND bit" is an event when it becomes pending (section D1.2.230).
    fn events_update(&mut self, sev_on_pend: bool) {
        let Some(both) = &self.both else { return self.nvic.sev_on_pend_set(sev_on_pend) };
        let other = both.exceptions.sev_on_pend;
        let (secure, non_secure) =
            if self.secure { (sev_on_pend, other) } else { (other, sev_on_pend) };
        let itns = both.registers.itns;
        let nmi = Set::of([NMI]);
        let (mut of_secure, mut of_non_secure) = (self.nvic.irqs().difference(itns), itns);
        let of_nmi = if self.bfhfnmins() { &mut of_non_secure } else { &mut of_secure };
        *of_nmi = of_nmi.union(nmi);
        let chosen = |sev, events| if sev { events } else { Set::default() };
        let events = chosen(secure, of_secure).union(chosen(non_secure, of_non_secure));
        self.nvic.events_set(sev_on_pend, events);
    }

    /// Write NVIC_ITNSn, whose bit 0 is of external interrupt `first`. The bits
    /// of interrupts that the chip does not have are RES0.
    fn itns_write(&mut self, first: u32, value: u32) {
        let irqs = self.nvic.irqs();
        let Some(both) = self.both.as_mut().filter(|_| self.secure) else { return };
        let of_register = |bits| Set::from_word(IRQ0 + first, bits).intersection(irqs);
        let itns = &mut both.registers.itns;
        *itns = itns.difference(of_register(u32::MAX)).union(of_register(value));
        self.events_update(self.nvic.sev_on_pend());
    }

    /// The bits of SHPR1 to SHPR3 at `offset` that are RAZ/WI from this state:
    /// PRI_7, SecureFault's, and PRI_5, BusFault's (section D1.2.234).
    fn shpr_hidden(&self, offset: u32) -> u32 {
        let hidden = |field: u32, hidden| if hidden { 0xFF << field } else { 0 };
        match offset {
            reg::SHPR1 => hidden(24, !self.secure) | hidden(8, !self.shows_bus_fault()),
            _ => 0,
        }
    }

    /// The state bits of SHCSR that software in this state sees, of `bits`.
    fn shcsr_shown(&self, bits: &'static [StateBit]) -> impl Iterator<Item = StateBit> + use<> {
        let shown = self.shows_bus_fault();
        // HARDFAULTACT is not among those that it hides.
        let hidden = move |&(bit, _, _): &StateBit| shown || !matches!(bit, 21 | 14 | 5 | 1);
        bits.iter().copied().filter(hidden)
    }

    /// Read SHCSR.
    fn shcsr_read(&self) -> u32 {
        let own = self.own.faults.enables() & !BUSFAULTENA;
        let shared = if self.shows_bus_fault() { self.bus_faults().enables() } else { 0 };
        let of_secure = match self.both.as_ref().filter(|_| self.secure) {
            Some(both) if both.registers.secure_fault_enabled => SECUREFAULTENA,
            _ => 0,
        };
        let secure_fault: &[StateBit] = if self.secure { &SECUREFAULT_STATE } else { &[] };
        let bits = self.shcsr_shown(&SHCSR_STATE).chain(self.shcsr_shown(&SHCSR_READ_ONLY));
        let bits: Vec<StateBit> = bits.chain(secure_fault.iter().copied()).collect();
        own | shared & BUSFAULTENA | of_secure | self.nvic.state(&bits)
    }

    /// Write SHCSR.
    fn shcsr_write(&mut self, value: u32) -> Result<(), ComponentFault> {
        const BUS_FAULT_BITS: u32 = BUSFAULTENA | 1 << 14;
        let of_bus_fault = if self.shows_bus_fault() { value & BUS_FAULT_BITS } else { 0 };
        let shared = !self.bfhfnmins();
        if shared == self.secure {
            self.own.faults.write_enables(value & !BUS_FAULT_BITS | of_bus_fault)?;
        } else {
            self.own.faults.write_enables(value & !BUS_FAULT_BITS)?;
            if self.shows_bus_fault() {
                let faults = self.bus_faults_mut();
                faults.write_enables(faults.enables() & !BUSFAULTENA | of_bus_fault)?;
            }
        }
        if let Some(both) = self.both.as_mut().filter(|_| self.secure) {
            let enabled = value & SECUREFAULTENA != 0;
            if value & 1 << 20 != 0 && !enabled {
                let what = "a SecureFault pending while disabled";
                return Err(ComponentFault::Unmodelled { what });
            }
            both.registers.secure_fault_enabled = enabled;
            self.nvic.state_set(&SECUREFAULT_STATE, value);
        }
        let bits: Vec<StateBit> = self.shcsr_shown(&SHCSR_STATE).collect();
        self.nvic.state_set(&bits, value);
        Ok(())
    }

    /// The bits of FPCCR outside [`FPCCR_BANKED`] that software in this state
    /// sees.
    fn fpccr_shown(&self) -> u32 {
        !(if self.secure { 0 } else { FPCCR_SECURE }
            | if self.shows_bus_fault() { 0 } else { FPCCR_BUS_FAULT })
    }

    /// Write FPCCR.
    fn fpccr_write(&mut self, value: u32) -> Result<(), ComponentFault> {
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        if value & !(FPCCR_CONTROL | FPCCR_STATE | FPCCR_SECURE) != 0 {
            return unmodelled("FPCCR's reserved bits");
        }
        let mut writable = self.fpccr_shown() & !FPCCR_BANKED;
        if !self.secure {
            // Secure software can lock LSPEN and CLRONRET (section D1.2.100).
            for (lock, locked) in [(LSPENS, LSPEN), (CLRONRETS, CLRONRET)] {
                if self.fpccr & lock != 0 {
                    writable &= !locked;
                }
            }
        }
        self.own.fpccr = value & FPCCR_BANKED;
        self.fpccr = self.fpccr & !writable | value & writable;
        Ok(())
    }

    /// What CPACR keeps of `value`, written by the instruction at `pc`: the
    /// fields of the coprocessors that the state can have. The others are
    /// RAZ/WI.
    ///
    /// CP11 "is ignored", and CP10 decides. Where the two differ, CP11 reads
    /// UNKNOWN (D1.2.14), and here as it was written. The Pico SDK sets CP10
    /// alone.
    fn cpacr_fields(&self, value: u32) -> u32 {
        let all = self.secure || !self.config.security.is_present();
        let present = if all { self.coprocessors.secure } else { self.coprocessors.non_secure };
        let fields = (0..8).filter(|n| present >> n & 1 != 0).fold(0, |all, n| all | 3 << (2 * n));
        value & if self.config.fpu { CPACR_FPU | fields } else { fields }
    }

    /// Read `size` of the Non-secure state's register at `offset`, as Secure
    /// software sees it from [`NON_SECURE_BASE`]. Non-secure software reads
    /// zero from "the entire alias space" (100230 0004-00 section B2.1).
    pub(crate) fn non_secure_read(
        &mut self,
        offset: u32,
        size: Size,
        cycle: u64,
        ipsr: u32,
    ) -> Result<u32, ComponentFault> {
        if !self.secure {
            return Ok(0);
        }
        self.state_change();
        let value = self.read(offset, size, cycle, ipsr);
        self.state_change();
        value
    }

    /// Write `size` of the Non-secure state's register at `offset`, by the
    /// instruction at `pc`. A write by Non-secure software is ignored.
    pub(crate) fn non_secure_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cycle: u64,
        pc: u32,
    ) -> Result<Requests, ComponentFault> {
        if !self.secure {
            return Ok(Requests::default());
        }
        self.state_change();
        let requests = self.write(offset, size, value, cycle, pc);
        // Only from here can software clear NMIACT, if NMI is Non-secure, and
        // HARDFAULTACT (section D1.2.233).
        if offset == reg::SHCSR && requests.is_ok() {
            if value & 1 << 5 == 0 && self.bfhfnmins() {
                self.nvic.deactivate(NMI);
            }
            if value & 1 << 2 == 0 {
                self.nvic.deactivate(HARD_FAULT);
            }
        }
        self.state_change();
        requests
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
        self.own.ccr = value & modelled;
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
        if self.secure {
            self.aircr_secure_write(value, pc)?;
        }
        self.nvic.prigroup = value >> 8 & 7;
        let locked = self
            .both
            .as_ref()
            .is_some_and(|both| !self.secure && both.registers.aircr & aircr::SYSRESETREQS != 0);
        Ok(value & 4 != 0 && !locked)
    }

    /// Write the bits of AIRCR that belong to the Secure state.
    fn aircr_secure_write(&mut self, value: u32, pc: u32) -> Result<(), ComponentFault> {
        const BITS: u32 = aircr::PRIS | aircr::BFHFNMINS | aircr::SYSRESETREQS;
        // "The effect of setting both BFHFNMINS and PRIS to 1 is
        // UNPREDICTABLE."
        if value & aircr::PRIS != 0 && value & aircr::BFHFNMINS != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "AIRCR with both PRIS and BFHFNMINS set",
            });
        }
        let moves = self.bfhfnmins() != (value & aircr::BFHFNMINS != 0);
        // BFAR is another register from then on.
        if moves && self.bus_faults().read(faults::reg::CFSR)? & BFARVALID != 0 {
            return Err(ComponentFault::Unmodelled {
                what: "AIRCR.BFHFNMINS changed while BFAR holds an address",
            });
        }
        // Erratum 1453380 of the Cortex-M33 (SDEN-756493 v14): it might be
        // taken although it is not enabled any more.
        let non_secure_hard_fault = Target { number: HARD_FAULT, secure: false };
        if moves && self.bfhfnmins() && self.is_pending(non_secure_hard_fault) {
            return Err(ComponentFault::Unmodelled {
                what: "AIRCR.BFHFNMINS cleared with the Non-secure HardFault pending",
            });
        }
        let to_non_secure = !self.bfhfnmins();
        let Some(both) = &mut self.both else { return Ok(()) };
        if moves {
            let (secure, non_secure) = (&mut self.own.faults, &mut both.other.faults);
            match to_non_secure {
                true => secure.bus_faults_move(non_secure),
                false => non_secure.bus_faults_move(secure),
            }
        }
        both.registers.aircr = value & BITS;
        self.events_update(self.nvic.sev_on_pend());
        Ok(())
    }
}
