//! The System Control Space of the Cortex-M33: the core's own registers at
//! 0xE000_E000.
//!
//! Only CPUID, CPACR and the floating-point feature registers have a model.
//! Any other access faults, naming the register (DDI 0553B.z section D1.1).
//
// TODO: the NVIC, SysTick and the System Control Block, with the exception
// model.

use microsim_core::ComponentFault;

use super::Config;

/// Where the System Control Space starts and ends.
pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

/// The offsets of the registers with a model.
pub mod reg {
    pub const CPUID: u32 = 0xD00;
    pub const CPACR: u32 = 0xD88;
    pub const MVFR0: u32 = 0xF40;
    pub const MVFR1: u32 = 0xF44;
    pub const MVFR2: u32 = 0xF48;
}

/// CPACR's CP10 and CP11 fields (DDI 0553B.z section D1.2.14). Those of
/// the other coprocessors, which the core does not have, are RAZ/WI.
const CPACR_FPU: u32 = 0x00F0_0000;

/// What MVFR0 to MVFR2 read as with the FPU (100230 0004-00 table B2-1).
const MVFR0: u32 = 0x1011_0021;
const MVFR1: u32 = 0x1100_0011;
const MVFR2: u32 = 0x0000_0040;

/// The fault of an access to the register at an offset that `$name` has.
macro_rules! unmodelled {
    ($offset:expr, $($at:pat => $name:literal,)*) => {
        match $offset {
            $($at => concat!("the core's ", $name),)*
            _ => "a reserved address in the System Control Space",
        }
    };
}

/// What the register at `offset`, a multiple of 4, is called, for a fault
/// (DDI 0553B.z sections D1.1.8 to D1.1.19).
fn name(offset: u32) -> &'static str {
    unmodelled! { offset,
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
}

/// Whether the register at `offset` has a model.
pub fn is_modelled(offset: u32) -> bool {
    matches!(offset, reg::CPUID | reg::CPACR | reg::MVFR0 | reg::MVFR1 | reg::MVFR2)
}

/// The System Control Space.
#[derive(Clone, Debug)]
pub struct Scs {
    config: Config,
    /// CPACR's CP10 and CP11 fields, in their place. DDI 0553B.z section
    /// D1.2.14 leaves them UNKNOWN at reset. Here they deny access, so that
    /// firmware that forgets to permit it finds out.
    cpacr: u32,
}

impl Scs {
    pub fn new(config: Config) -> Scs {
        Scs { config, cpacr: 0 }
    }

    /// CPACR.CP10, which decides who may use the FPU.
    pub fn cp10(&self) -> u32 {
        self.cpacr >> 20 & 3
    }

    /// Read the word at `offset`.
    pub fn read(&self, offset: u32) -> Result<u32, ComponentFault> {
        Ok(match offset {
            reg::CPUID => self.config.cpuid,
            reg::CPACR => self.cpacr,
            // Without the FPU, they read as zero.
            reg::MVFR0..=reg::MVFR2 if !self.config.fpu => 0,
            reg::MVFR0 => MVFR0,
            reg::MVFR1 => MVFR1,
            reg::MVFR2 => MVFR2,
            _ => return Err(ComponentFault::Unmodelled { what: name(offset & !3) }),
        })
    }

    /// Write the word at `offset`, by the instruction at `pc`.
    pub fn write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        match offset {
            // Read-only.
            reg::CPUID | reg::MVFR0..=reg::MVFR2 => {}
            reg::CPACR if !self.config.fpu => {}
            // "If the value of this field is not programmed to the same value
            // as the CP10 field, then the value is UNKNOWN" (D1.2.14, CP11).
            reg::CPACR if value >> 20 & 3 != value >> 22 & 3 => {
                return Err(ComponentFault::Unpredictable {
                    pc,
                    what: "CPACR with CP10 and CP11 different",
                });
            }
            reg::CPACR => self.cpacr = value & CPACR_FPU,
            _ => return Err(ComponentFault::Unmodelled { what: name(offset & !3) }),
        }
        Ok(())
    }
}
