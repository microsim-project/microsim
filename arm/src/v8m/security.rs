//! The Security Extension of the ARMv8-M architecture, for a core that stays
//! in the Security state it starts in (DDI 0553B.z chapter B3 and section
//! D1.2).
//!
//! What would take the core to the other state, or needs that state to have
//! run, stops the run by name.

use microsim_core::ComponentFault;

/// Whether a core has the Security Extension, and the Security state it is in.
#[derive(Clone, Copy, Debug, Default)]
pub enum Security {
    /// The core does not have the extension.
    #[default]
    Absent,
    /// The core is in Non-secure state, to which Secure software has left
    /// everything: all memory (SAU_CTRL.ALLNS), all interrupts (NVIC_ITNSn),
    /// BusFault, HardFault and NMI (AIRCR.BFHFNMINS), and the FPU (NSACR).
    ///
    /// Reset enters this state too, as if that software had run already.
    NonSecure,
    /// The core is in Secure state, as after reset.
    Secure {
        /// The regions of the Security Attribution Unit: 0, 4 or 8 (100230
        /// 0004-00 section B3.1).
        sau_regions: u32,
        /// The region number that the chip's Implementation Defined
        /// Attribution Unit gives an address, if any, which TT reports.
        idau: fn(u32) -> Option<u8>,
    },
}

impl Security {
    /// Whether the core has the extension.
    pub fn is_present(self) -> bool {
        !matches!(self, Security::Absent)
    }

    /// Whether the core is in Secure state.
    #[inline]
    pub fn is_secure(self) -> bool {
        matches!(self, Security::Secure { .. })
    }
}

/// The offsets of the registers from the System Control Space's base.
pub(super) mod reg {
    pub const NSACR: u32 = 0xD8C;
    pub const SAU_CTRL: u32 = 0xDD0;
    pub const SAU_TYPE: u32 = 0xDD4;
    pub const SAU_RNR: u32 = 0xDD8;
    pub const SAU_RBAR: u32 = 0xDDC;
    pub const SAU_RLAR: u32 = 0xDE0;
    pub const SFSR: u32 = 0xDE4;
    pub const SFAR: u32 = 0xDE8;
}

/// AIRCR's bits that belong to the Secure state (section D1.2.3).
pub(super) mod aircr {
    pub const PRIS: u32 = 1 << 14;
    pub const BFHFNMINS: u32 = 1 << 13;
    pub const SYSRESETREQS: u32 = 1 << 3;
}

/// NSACR's CP10 and CP11 (section D1.2.181). The bits of the other
/// coprocessors, which the core does not have, are RAZ/WI.
const NSACR_FPU: u32 = 3 << 10;

/// SAU_CTRL's bits (section D1.2.225).
const ENABLE: u32 = 1 << 0;
const ALLNS: u32 = 1 << 1;
/// SAU_RLAR's enable bit, and the bits of it and of SAU_RBAR that are RES0
/// (sections D1.2.226 and D1.2.227).
const REGION_ENABLE: u32 = 1 << 0;
const RLAR_RES0: u32 = 0x1C;
const RBAR_RES0: u32 = 0x1F;

/// Whether the register at `offset` belongs to the Secure state alone, so
/// that it is RAZ/WI from the Non-secure one.
pub(super) fn is_secure_only(offset: u32) -> bool {
    matches!(offset, reg::NSACR | reg::SAU_CTRL..=reg::SFAR)
}

/// The registers and bits that only Secure software sees, and what it has
/// written to the Non-secure instance of those that are banked.
#[derive(Clone, Debug)]
pub(super) struct SecureRegisters {
    fpu: bool,
    /// AIRCR's PRIS and SYSRESETREQS, in their places. PRIS changes only the
    /// priorities of Non-secure exceptions.
    pub aircr: u32,
    /// SCR.SLEEPDEEPS: only Secure software may set SCR.SLEEPDEEP.
    pub sleep_deep_s: bool,
    /// SHCSR.SECUREFAULTENA, and SecureFault's priority. Nothing raises the
    /// exception here: what would stops the run.
    pub secure_fault_enabled: bool,
    pub secure_fault_priority: u8,
    /// NSACR, UNKNOWN at reset.
    nsacr: u32,
    sau_ctrl: u32,
    sau_rnr: u32,
    /// SAU_RBAR and SAU_RLAR of each region. They are UNKNOWN at reset, and
    /// read as zero here.
    sau: Vec<[u32; 2]>,
}

impl SecureRegisters {
    pub fn new(sau_regions: u32, fpu: bool) -> SecureRegisters {
        SecureRegisters {
            fpu,
            aircr: 0,
            sleep_deep_s: false,
            secure_fault_enabled: false,
            secure_fault_priority: 0,
            nsacr: 0,
            sau_ctrl: 0,
            sau_rnr: 0,
            sau: vec![[0; 2]; sau_regions as usize],
        }
    }

    /// Read the register at `offset`, for which [`is_secure_only`] holds.
    pub fn read(&self, offset: u32) -> Result<u32, ComponentFault> {
        let region = || self.sau.get(self.sau_rnr as usize).copied().unwrap_or_default();
        Ok(match offset {
            reg::NSACR => self.nsacr,
            reg::SAU_CTRL => self.sau_ctrl,
            reg::SAU_TYPE => self.sau.len() as u32,
            reg::SAU_RNR => self.sau_rnr,
            reg::SAU_RBAR => region()[0],
            reg::SAU_RLAR => region()[1],
            // No SecureFault has set a bit.
            reg::SFSR => 0,
            _ => {
                return Err(ComponentFault::Unmodelled {
                    what: "the core's SFAR before a SecureFault sets it, as it is unknown at \
                           reset",
                });
            }
        })
    }

    /// Write the register at `offset`, for which [`is_secure_only`] holds, by
    /// the instruction at `pc`.
    pub fn write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        let unpredictable = |what| Err(ComponentFault::Unpredictable { pc, what });
        let region = self.sau_rnr as usize;
        match offset {
            reg::NSACR if !self.fpu => {}
            // "Programming with a different value than that used for CP10 is
            // UNPREDICTABLE" (section D1.2.181, CP11).
            reg::NSACR if !matches!(value & NSACR_FPU, 0 | NSACR_FPU) => {
                return unpredictable("NSACR with CP10 and CP11 different");
            }
            reg::NSACR => self.nsacr = value & NSACR_FPU,
            reg::SAU_CTRL if value & !(ENABLE | ALLNS) != 0 => {
                return unmodelled("SAU_CTRL's reserved bits");
            }
            // Without regions, "SAU_CTRL.ENABLE behaves as RAZ/WI", and so do
            // the registers of the regions (section D1.2.229).
            reg::SAU_CTRL if self.sau.is_empty() => self.sau_ctrl = value & ALLNS,
            reg::SAU_CTRL => self.sau_ctrl = value,
            reg::SAU_RNR..=reg::SAU_RLAR if self.sau.is_empty() => {}
            reg::SAU_RNR if value > 0xFF => return unmodelled("SAU_RNR's reserved bits"),
            reg::SAU_RNR if value as usize >= self.sau.len() => {
                return unpredictable("an SAU region number past the SAU's regions");
            }
            reg::SAU_RNR => self.sau_rnr = value,
            reg::SAU_RBAR if value & RBAR_RES0 != 0 => {
                return unmodelled("SAU_RBAR's reserved bits");
            }
            reg::SAU_RBAR => self.sau[region][0] = value,
            reg::SAU_RLAR if value & RLAR_RES0 != 0 => {
                return unmodelled("SAU_RLAR's reserved bits");
            }
            reg::SAU_RLAR => self.sau[region][1] = value,
            reg::SFAR => return unmodelled("the core's SFAR"),
            // SAU_TYPE is read-only, and ones clear the bits of SFSR, which
            // are clear.
            _ => {}
        }
        if self.has_non_secure_memory() {
            return unmodelled(
                "memory that the SAU makes Non-secure or Non-secure callable, as the core stays \
                 in Secure state",
            );
        }
        Ok(())
    }

    /// Whether the SAU makes any memory other than Secure (section E2.1.366,
    /// SecurityCheck()).
    fn has_non_secure_memory(&self) -> bool {
        if self.sau_ctrl & ENABLE != 0 {
            self.sau.iter().any(|[_, rlar]| rlar & REGION_ENABLE != 0)
        } else {
            self.sau_ctrl & ALLNS != 0
        }
    }
}

/// The Non-secure instances of the special registers, which Secure software
/// sets up for the Non-secure one (section B3.7). The masks are not here, as
/// they would raise the priority that Secure code runs at.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct NonSecureBank {
    pub msp: u32,
    pub psp: u32,
    pub msplim: u32,
    pub psplim: u32,
    /// CONTROL_NS.nPRIV and CONTROL_NS.SPSEL. FPCA is not banked.
    pub npriv: bool,
    pub spsel: bool,
}

/// Whether the address of a data access is one that no attribution unit
/// gives a region number: the core's own registers (section E2.1.366).
pub(super) fn is_exempt(addr: u32) -> bool {
    matches!(
        addr,
        0xE000_0000..=0xE000_3FFF
            | 0xE000_5000..=0xE000_5FFF
            | 0xE000_E000..=0xE000_EFFF
            | 0xE002_E000..=0xE002_EFFF
            | 0xE004_0000..=0xE004_1FFF
            | 0xE00F_F000..=0xE00F_FFFF
    )
}
