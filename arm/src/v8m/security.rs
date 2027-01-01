//! The Security Extension of the ARMv8-M architecture (DDI 0553B.z chapter B3
//! and section D1.2): which Security states a core has, the Security
//! Attribution Unit, and what each address belongs to.

use std::cell::Cell;

use microsim_core::ComponentFault;

use crate::faults::Violation;
use crate::nvic::Set;

/// Whether a core has the Security Extension, and the Security states that it
/// can be in.
#[derive(Clone, Copy, Debug, Default)]
pub enum Security {
    /// The core does not have the extension.
    #[default]
    Absent,
    /// The core stays in Non-secure state, to which Secure software has left
    /// everything: all memory (SAU_CTRL.ALLNS), all interrupts (NVIC_ITNSn),
    /// BusFault, HardFault and NMI (AIRCR.BFHFNMINS), and the FPU (NSACR).
    ///
    /// Reset enters this state too, as if that software had run already.
    NonSecure,
    /// The core has both states, and is in Secure state after reset.
    Secure {
        /// The regions of the Security Attribution Unit: 0, 4 or 8 (100230
        /// 0004-00 section B3.1).
        sau_regions: u32,
        /// What the chip's Implementation Defined Attribution Unit says of an
        /// address, which is a multiple of 32, for a fetch or for data.
        idau: fn(u32, Purpose) -> Idau,
    },
}

/// What an access is for, as an Implementation Defined Attribution Unit may
/// answer a fetch in another way than a load or store.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// A fetch of an instruction.
    Fetch,
    /// A load or store, or TT.
    Data,
}

impl Security {
    /// Whether the core has the extension.
    pub fn is_present(self) -> bool {
        !matches!(self, Security::Absent)
    }
}

/// What an Implementation Defined Attribution Unit says of an address (DDI
/// 0553B.z section E2.1.222, IDAUCheck()).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Idau {
    pub attribute: Attribute,
    /// The number of the region that the address is in, if any, which TT
    /// reports.
    pub region: Option<u8>,
}

/// The security attribute of an address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Attribute {
    /// Secure memory.
    Secure,
    /// Secure memory that Non-secure code may enter at an SG instruction.
    NonSecureCallable,
    NonSecure,
    /// Neither: an access has the attribute of the state that the core is in.
    Exempt,
}

/// What the SAU and the IDAU together say of an address (section E2.1.361,
/// SAttributes).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Attribution {
    pub non_secure: bool,
    /// Whether Non-secure code may enter it.
    pub callable: bool,
    /// The region of the SAU and that of the IDAU, if any.
    pub sau_region: Option<u8>,
    pub idau_region: Option<u8>,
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

/// NSACR's CP10 and CP11 (section D1.2.181).
pub(super) const NSACR_FPU: u32 = 3 << 10;
/// "If the Security Extension is not implemented this register returns a value
/// of 0x00000CFF."
pub(super) const NSACR_ABSENT: u32 = 0xCFF;

/// SAU_CTRL's bits (section D1.2.225).
const ENABLE: u32 = 1 << 0;
const ALLNS: u32 = 1 << 1;
/// SAU_RLAR's enable bit, and the bits of it and of SAU_RBAR that are RES0
/// (sections D1.2.226 and D1.2.227).
const REGION_ENABLE: u32 = 1 << 0;
const REGION_CALLABLE: u32 = 1 << 1;
const RLAR_RES0: u32 = 0x1C;
const RBAR_RES0: u32 = 0x1F;

/// Whether the register at `offset` belongs to the Secure state alone, so
/// that it is RAZ/WI from the Non-secure one.
pub(super) fn is_secure_only(offset: u32) -> bool {
    matches!(offset, reg::NSACR | reg::SAU_CTRL..=reg::SFAR)
}

/// The registers and bits that belong to the Secure state alone.
#[derive(Clone, Debug)]
pub(super) struct SecureRegisters {
    idau: fn(u32, Purpose) -> Idau,
    /// AIRCR's PRIS, BFHFNMINS and SYSRESETREQS, in their places.
    pub aircr: u32,
    /// SCR.SLEEPDEEPS: only Secure software may set SCR.SLEEPDEEP.
    pub sleep_deep_s: bool,
    /// SHCSR.SECUREFAULTENA.
    pub secure_fault_enabled: bool,
    /// NVIC_ITNSn: the external interrupts of the Non-secure state, by
    /// exception number.
    pub itns: Set,
    /// NSACR, UNKNOWN at reset.
    nsacr: u32,
    /// NSACR's bits that are not RAZ/WI: those of the coprocessors that the
    /// Non-secure state can have, with the FPU.
    nsacr_bits: u32,
    sau_ctrl: u32,
    sau_rnr: u32,
    /// SAU_RBAR and SAU_RLAR of each region. They are UNKNOWN at reset, and
    /// read as zero here.
    sau: Vec<[u32; 2]>,
    /// SFSR. SFAR is where the Secure state's MMFAR is.
    pub sfsr: u32,
    /// The 32 bytes that the last fetch was from, by their number, for the
    /// Secure state or not, and what that fetch found. Every halfword is
    /// fetched, and to look each up anew takes an eighth more of the
    /// simulator's instructions.
    fetched: Cell<Option<(u32, bool, Attribution)>>,
}

impl SecureRegisters {
    pub fn new(
        sau_regions: u32,
        idau: fn(u32, Purpose) -> Idau,
        nsacr_bits: u32,
    ) -> SecureRegisters {
        SecureRegisters {
            idau,
            aircr: 0,
            sleep_deep_s: false,
            secure_fault_enabled: false,
            itns: Set::default(),
            nsacr: 0,
            nsacr_bits,
            sau_ctrl: 0,
            sau_rnr: 0,
            sau: vec![[0; 2]; sau_regions as usize],
            sfsr: 0,
            fetched: Cell::new(None),
        }
    }

    /// AIRCR.PRIS: Non-secure exceptions have the lower half of the priorities.
    pub fn pris(&self) -> bool {
        self.aircr & aircr::PRIS != 0
    }

    /// AIRCR.BFHFNMINS: BusFault and NMI are Non-secure, and so may HardFault
    /// be.
    pub fn bfhfnmins(&self) -> bool {
        self.aircr & aircr::BFHFNMINS != 0
    }

    /// NSACR: Non-secure software may use coprocessor `number`, if its CPACR
    /// permits that too. The FPU is CP10.
    pub fn nsacr_permits(&self, number: u32) -> bool {
        self.nsacr >> number & 1 != 0
    }

    /// Record in SFSR that `violation` happened.
    pub fn record(&mut self, violation: Violation) {
        self.sfsr |= violation.status();
    }

    /// Whom the address of a data access belongs to, made in Secure state or
    /// not (section E2.1.366, SecurityCheck()).
    pub fn attribution(&self, addr: u32, secure: bool) -> Attribution {
        if is_exempt(addr) {
            return Attribution { non_secure: !secure, ..Attribution::default() };
        }
        self.attribution_of(addr, secure, Purpose::Data)
    }

    /// What the SAU and the IDAU say of an address.
    fn attribution_of(&self, addr: u32, secure: bool, purpose: Purpose) -> Attribution {
        let idau = (self.idau)(addr & !0x1F, purpose);
        if idau.attribute == Attribute::Exempt {
            return Attribution { non_secure: !secure, ..Attribution::default() };
        }
        let sau = self.sau_attribution(addr);
        let (non_secure, callable) = match idau.attribute {
            Attribute::NonSecure | Attribute::Exempt => (sau.non_secure, sau.callable),
            // It "reports more restrictive attributes" than the SAU.
            Attribute::NonSecureCallable => (false, sau.non_secure || sau.callable),
            Attribute::Secure => (false, false),
        };
        Attribution { non_secure, callable, idau_region: idau.region, ..sau }
    }

    /// As [`SecureRegisters::attribution`], for a fetch. "The 0xF0000000 ->
    /// 0xFFFFFFFF is always Secure for instruction fetches", and what is
    /// below it belongs to the state that the core is in.
    #[inline]
    pub fn fetch_attribution(&self, addr: u32, secure: bool) -> Attribution {
        match self.fetched.get() {
            Some((line, state, found)) if (line, state) == (addr >> 5, secure) => found,
            _ => self.fetch_attribution_find(addr, secure),
        }
    }

    #[inline(never)]
    fn fetch_attribution_find(&self, addr: u32, secure: bool) -> Attribution {
        let found = match addr >> 28 {
            0xF => Attribution::default(),
            0xE => Attribution { non_secure: !secure, ..Attribution::default() },
            _ => self.attribution_of(addr, secure, Purpose::Fetch),
        };
        self.fetched.set(Some((addr >> 5, secure, found)));
        found
    }

    /// What the SAU says of `addr`: an address in no region is Secure, and one
    /// in several is Secure and in none.
    fn sau_attribution(&self, addr: u32) -> Attribution {
        let all = Attribution::default();
        if self.sau_ctrl & ENABLE == 0 {
            return Attribution { non_secure: self.sau_ctrl & ALLNS != 0, ..all };
        }
        let mut hits = (0..).zip(&self.sau).filter(|(_, [rbar, rlar])| {
            rlar & REGION_ENABLE != 0 && (rbar & !0x1F..=rlar | 0x1F).contains(&addr)
        });
        let (Some((number, [_, rlar])), None) = (hits.next(), hits.next()) else { return all };
        let callable = rlar & REGION_CALLABLE != 0;
        Attribution { non_secure: !callable, callable, sau_region: Some(number), idau_region: None }
    }

    /// Read the register at `offset`, for which [`is_secure_only`] holds, but
    /// for SFAR.
    pub fn read(&self, offset: u32) -> u32 {
        let region = || self.sau.get(self.sau_rnr as usize).copied().unwrap_or_default();
        match offset {
            reg::NSACR => self.nsacr,
            reg::SAU_CTRL => self.sau_ctrl,
            reg::SAU_TYPE => self.sau.len() as u32,
            reg::SAU_RNR => self.sau_rnr,
            reg::SAU_RBAR => region()[0],
            reg::SAU_RLAR => region()[1],
            reg::SFSR => self.sfsr,
            _ => unreachable!("SFAR is with the faults"),
        }
    }

    /// Write the register at `offset`, for which [`is_secure_only`] holds, but
    /// for SFAR, by the instruction at `pc`.
    pub fn write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        let unpredictable = |what| Err(ComponentFault::Unpredictable { pc, what });
        let region = self.sau_rnr as usize;
        self.fetched.set(None);
        match offset {
            // "Programming with a different value than that used for CP10 is
            // UNPREDICTABLE" (section D1.2.181, CP11).
            reg::NSACR if !matches!(value & self.nsacr_bits & NSACR_FPU, 0 | NSACR_FPU) => {
                return unpredictable("NSACR with CP10 and CP11 different");
            }
            reg::NSACR => self.nsacr = value & self.nsacr_bits,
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
            // A bit that is RES0 may keep what is written (the Glossary, RES0).
            // The Cortex-M33's here are "hardwired to 0": the boot ROM of the
            // RP2350 writes them, and stops unless they read as 0.
            reg::SAU_RBAR => self.sau[region][0] = value & !RBAR_RES0,
            reg::SAU_RLAR if value & RLAR_RES0 != 0 => {
                return unmodelled("SAU_RLAR's reserved bits");
            }
            reg::SAU_RLAR => self.sau[region][1] = value,
            // "Write-one-to-clear".
            reg::SFSR => self.sfsr &= !value,
            // SAU_TYPE is read-only.
            _ => {}
        }
        Ok(())
    }
}

/// The special registers of the Security state that the core is not in (section
/// B3.7).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct SpecialRegisters {
    pub msp: u32,
    pub psp: u32,
    pub msplim: u32,
    pub psplim: u32,
    pub primask: bool,
    pub basepri: u8,
    pub faultmask: bool,
    /// CONTROL.nPRIV and CONTROL.SPSEL. FPCA is not banked.
    pub npriv: bool,
    pub spsel: bool,
}

/// Whether the address of a data access is one that no attribution unit
/// gives a region number: the core's own registers (section E2.1.366).
fn is_exempt(addr: u32) -> bool {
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
