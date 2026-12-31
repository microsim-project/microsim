//! The Security states of the core: what each may access, the instructions of
//! the Security Extension, and what others do because of it (DDI 0553B.z
//! chapter B3).
//!
//! An exception that would change the state stops the run by name.
//
// TODO: exceptions from one state to the other.

use super::protection::{R, RW};
use super::{BELOW_LIMIT, Cpu, Exec, FNC_RETURN, Fault, SG, Trap, Violation, cycles, sysm};
use crate::ComponentFault;
use crate::thumb2::Thumb2;

/// TT_RESP's fields that only Secure software sees: SRVALID, NSR, NSRW, S and
/// IRVALID, and where SREGION and IREGION start (section D1.2.269).
const SRVALID: u32 = 1 << 17;
const NSR: u32 = 1 << 20;
const NSRW: u32 = 1 << 21;
const S: u32 = 1 << 22;
const IRVALID: u32 = 1 << 23;
const SREGION: u32 = 8;
const IREGION: u32 = 24;

/// The fault of Non-secure code that enters Secure memory where it may not.
fn invalid_entry(why: &'static str) -> Trap {
    Trap::Raise(Fault::Secure(Violation::InvalidEntry), why)
}

impl Cpu {
    /// Whether the core is in Secure state.
    #[inline]
    pub(crate) fn is_secure(&self) -> bool {
        self.scs.is_secure()
    }

    /// Go to the other Security state, of a core that has both.
    pub(in crate::v8m) fn security_state_change(&mut self) {
        let other = &mut self.other;
        std::mem::swap(&mut self.msp, &mut other.msp);
        std::mem::swap(&mut self.psp, &mut other.psp);
        std::mem::swap(&mut self.msplim, &mut other.msplim);
        std::mem::swap(&mut self.psplim, &mut other.psplim);
        std::mem::swap(&mut self.primask, &mut other.primask);
        std::mem::swap(&mut self.basepri, &mut other.basepri);
        std::mem::swap(&mut self.faultmask, &mut other.faultmask);
        std::mem::swap(&mut self.npriv, &mut other.npriv);
        std::mem::swap(&mut self.spsel, &mut other.spsel);
        self.scs.state_change();
    }

    /// An access of Non-secure code to Secure memory at `addr` raises an AUVIOL
    /// SecureFault (section E2.1.419, ValidateAddress()). Secure code may
    /// access all memory.
    pub(super) fn security_check(&self, addr: u32) -> Result<(), Trap> {
        match self.scs.attribution(addr, self.is_secure()) {
            Some(attribution) if !attribution.non_secure && !self.is_secure() => Err(Trap::Raise(
                Fault::Secure(Violation::Access(addr)),
                "an access to Secure memory from the Non-secure state",
            )),
            _ => Ok(()),
        }
    }

    /// Check a fetch, of a core with both states. One from memory of the other
    /// state raises a SecureFault: INVTRAN from Non-secure memory in Secure
    /// state, and INVEP from Secure memory in Non-secure state, unless that may
    /// be called (section E2.1.419, ValidateAddress()). Then it is an entry to
    /// the Secure state, which returns true.
    ///
    /// An instruction must have both halfwords from the same state (section
    /// E2.1.137, FetchInstr()).
    #[inline]
    pub(super) fn security_fetch_check(&self, addr: u32) -> Result<bool, Trap> {
        let Some(found) = self.scs.fetch_attribution(addr) else { return Ok(false) };
        match (self.is_secure(), found.non_secure) {
            (true, true) => Err(Trap::Raise(
                Fault::Secure(Violation::InvalidTransition),
                "a fetch from Non-secure memory in Secure state",
            )),
            (false, non_secure) if addr != self.at && non_secure == self.is_entry() => {
                Err(invalid_entry("a fetch of an instruction half in Secure memory"))
            }
            (true, false) | (false, true) => Ok(false),
            (false, false) if found.callable => Ok(true),
            (false, false) => Err(invalid_entry("a fetch from Secure memory in Non-secure state")),
        }
    }

    /// Whether the instruction being executed is one of Non-secure code in
    /// Secure memory.
    pub(super) fn is_entry(&self) -> bool {
        self.scs.is_restricted()
            && self.scs.fetch_attribution(self.at).is_some_and(|found| !found.non_secure)
    }

    /// Non-secure code may enter Secure memory only at an SG (section E2.1.137,
    /// FetchInstr()).
    ///
    /// "It is CONSTRAINED UNPREDICTABLE whether otherwise valid sequential
    /// instruction fetches that cross from Non-secure to Secure memory generate
    /// a INVEP SecureFault, or transition normally."
    pub(super) fn entry_check(&self, op: u16, op2: Option<u16>) -> Result<(), Trap> {
        if !self.is_entry() {
            return Ok(());
        }
        if (op, op2) != (SG.0, Some(SG.1)) {
            return Err(invalid_entry("a branch from Non-secure code to one that is not SG"));
        }
        if matches!(self.at.wrapping_sub(self.last), 2 | 4) {
            return Err(self.unpredictable("Non-secure code that runs on into Secure memory"));
        }
        Ok(())
    }

    /// The fault of the instruction being executed, with EPSR.T clear. For
    /// Non-secure code in Secure memory that is an INVEP SecureFault (section
    /// E2.1.137, FetchInstr()).
    pub(super) fn invalid_state(&self) -> Trap {
        const WHY: &str = "execution without the Thumb bit";
        match self.is_entry() {
            true => invalid_entry(WHY),
            false => Trap::Raise(Fault::InvalidState, WHY),
        }
    }

    /// Whether a branch to `addr` with BX, or with a load, returns from an
    /// exception, in Handler mode, or from a function that Secure code called
    /// in Non-secure state (section E2.1.263, IsReturn()).
    #[cold]
    pub(super) fn is_return(&self, addr: u32) -> bool {
        self.ipsr != 0 && addr >> 24 == 0xFF
            || self.config.security.is_present() && addr | 1 == FNC_RETURN
    }

    /// Check that `exc_return`, a value for which [`Cpu::is_return`] holds, is
    /// one with which the core stays in its Security state.
    ///
    /// Without the extension, S and ES set or DCRS clear are UNPREDICTABLE, as
    /// the caller finds.
    pub(super) fn return_check(&self, exc_return: u32) -> Result<(), ComponentFault> {
        let what = if exc_return | 1 == FNC_RETURN {
            "a function return to the Secure state, on a core without one"
        } else if self.config.security.is_present()
            && (exc_return ^ self.exc_return_state()) & 0x61 != 0
        {
            "an exception return with an EXC_RETURN of the other Security state"
        } else {
            return Ok(());
        };
        Err(ComponentFault::Unsupported { pc: self.at, what })
    }

    /// EXC_RETURN's S, DCRS and ES, bits 6, 5 and 0, for an exception taken
    /// from and to the state the core is in (section D1.2.96).
    pub(super) fn exc_return_state(&self) -> u32 {
        if self.is_secure() { 0x61 } else { 0x20 }
    }

    /// The fields of TT_RESP for `addr` that tell of its security, for any
    /// Secure software, where the other fields are `response` (section
    /// E2.1.408, TTResp()).
    pub(super) fn tt_security(&self, addr: u32, response: u32) -> u32 {
        let Some(found) = self.scs.attribution(addr, true).filter(|_| self.is_secure()) else {
            return 0;
        };
        let region = |region: Option<u8>, valid, first| {
            region.map_or(0, |region| valid | u32::from(region) << first)
        };
        let of_non_secure = |permitted, bit| if response & permitted != 0 { bit } else { 0 };
        region(found.sau_region, SRVALID, SREGION)
            | region(found.idau_region, IRVALID, IREGION)
            | match found.non_secure {
                true => of_non_secure(R, NSR) | of_non_secure(RW, NSRW),
                false => S,
            }
    }

    /// VLSTM and VLLDM, which save and restore Secure floating-point state
    /// around a call to Non-secure code (sections C2.4.367 and C2.4.368).
    /// They do nothing while CONTROL.SFPA is clear, as it is without an FPU.
    pub(super) fn lazy_state_call(&self, op1: u32, op2: u32) -> Exec {
        if !self.is_secure() {
            return Err(self.undefined());
        }
        if op1 & 0xF == 0xF {
            return Err(self.unpredictable("VLSTM or VLLDM through PC"));
        }
        if op1 & 0x40 != 0 || op2 & 0xF0FF != 0 {
            return Err(self.unpredictable("VLSTM or VLLDM with a (0) bit set"));
        }
        if !self.sfpa {
            return Ok(cycles::PLAIN);
        }
        self.fp_enabled_check()?;
        Err(self.unsupported("VLSTM or VLLDM with CONTROL.SFPA set, for a call to Non-secure code"))
    }

    /// Read `sysm`, a register of the Non-secure state, with MRS (section
    /// C2.4.125). From that state itself they are "RAZ/WI".
    pub(super) fn non_secure_register(&self, sysm: u32) -> Result<u32, Trap> {
        self.non_secure_register_check(sysm)?;
        let other = &self.other;
        Ok(match sysm {
            _ if !self.is_secure() => 0,
            sysm::CONTROL_NS => {
                u32::from(other.npriv) | u32::from(other.spsel) << 1 | u32::from(self.fpca) << 2
            }
            sysm::SP_NS if self.uses_psp_ns() => other.psp,
            sysm::SP_NS => other.msp,
            _ if !self.privileged() => 0,
            sysm::MSP_NS => other.msp,
            sysm::PSP_NS => other.psp,
            sysm::MSPLIM_NS => other.msplim,
            sysm::PSPLIM_NS => other.psplim,
            sysm::PRIMASK_NS => u32::from(other.primask),
            sysm::BASEPRI_NS => u32::from(other.basepri),
            _ => u32::from(other.faultmask),
        })
    }

    /// Write `sysm`, a register of the Non-secure state, with MSR (section
    /// C2.4.126).
    ///
    /// SP_NS is subject to the check of its limit, and the STKOF UsageFault is
    /// the Non-secure state's.
    pub(super) fn non_secure_register_write(&mut self, sysm: u32, value: u32) -> Result<(), Trap> {
        self.non_secure_register_check(sysm)?;
        if !self.is_secure() {
            return Ok(());
        }
        let privileged = self.privileged();
        match sysm {
            sysm::SP_NS => {
                let on_psp = self.uses_psp_ns();
                let limit = if on_psp { self.other.psplim } else { self.other.msplim };
                if self.limit_violated(value, limit, false) {
                    let (secure, fault) = (false, Fault::StackOverflow);
                    return Err(Trap::RaiseIn { secure, fault, why: BELOW_LIMIT });
                }
                *(if on_psp { &mut self.other.psp } else { &mut self.other.msp }) = value & !3;
            }
            _ if !privileged => {}
            sysm::MSP_NS => self.other.msp = value & !3,
            sysm::PSP_NS => self.other.psp = value & !3,
            sysm::MSPLIM_NS => self.other.msplim = value & !7,
            sysm::PSPLIM_NS => self.other.psplim = value & !7,
            sysm::PRIMASK_NS => self.other.primask = value & 1 != 0,
            sysm::BASEPRI_NS => self.other.basepri = self.scs.nvic.priority_bits(value),
            sysm::FAULTMASK_NS => {
                if self.faultmask_permits(value & 1 != 0) {
                    self.other.faultmask = value & 1 != 0;
                }
            }
            _ => {
                self.other.npriv = value & 1 != 0;
                self.other.spsel = value & 2 != 0;
                self.fpca = self.config.fpu && value & 4 != 0;
            }
        }
        Ok(())
    }

    /// Whether the Non-secure state's stack pointer would be PSP_NS, in the
    /// mode that the core is in.
    fn uses_psp_ns(&self) -> bool {
        self.other.spsel && self.ipsr == 0
    }

    /// Whether MRS and MSR know `sysm`, which has bit 7 set.
    fn non_secure_register_check(&self, sysm: u32) -> Result<(), Trap> {
        match sysm {
            // They are UNPREDICTABLE without the extension.
            _ if !self.config.security.is_present() => {
                Err(self
                    .unsupported("a register of the Non-secure state, of the Security Extension"))
            }
            sysm::MSP_NS..=sysm::PSPLIM_NS
            | sysm::PRIMASK_NS
            | sysm::BASEPRI_NS
            | sysm::FAULTMASK_NS
            | sysm::CONTROL_NS
            | sysm::SP_NS => Ok(()),
            _ => Err(self.unpredictable("MRS or MSR of an unknown register")),
        }
    }

    /// Whether the core clears S0 to S15 and FPSCR on a return from a handler
    /// that is not active, although that faults.
    ///
    /// Erratum 937163 of the Cortex-M33 up to r0p3 with the Security Extension
    /// (SDEN-756493 v14): that happens if the return would have unstacked
    /// them.
    pub(super) fn clears_fp_on_failed_return(&self, exc_return: u32) -> bool {
        let (variant, revision) = (self.config.cpuid >> 20 & 0xF, self.config.cpuid & 0xF);
        self.config.security.is_present()
            && variant == 0
            && revision < 4
            && matches!(self.fp_to_unstack(exc_return), Ok(true))
    }
}
