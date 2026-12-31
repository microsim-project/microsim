//! The instructions of the Security Extension, and what others do because of
//! it, on a core that stays in its Security state (DDI 0553B.z chapter B3).
//!
//! What would change the state stops the run by name.

use super::super::security::{Security, is_exempt};
use super::{Cpu, Exec, Trap, cycles, sysm};
use crate::ComponentFault;
use crate::thumb2::Thumb2;

/// TT_RESP's fields that only Secure software sees: IRVALID, S, and where
/// IREGION starts (section D1.2.269).
const IRVALID: u32 = 1 << 23;
const S: u32 = 1 << 22;
const IREGION: u32 = 24;

/// The payload that LR gets in a call from Secure to Non-secure code, with
/// bit 0 set (section D1.2.98).
const FNC_RETURN: u32 = 0xFEFF_FFFF;

impl Cpu {
    /// Whether the core is in Secure state.
    #[inline]
    pub(super) fn is_secure(&self) -> bool {
        self.config.security.is_secure()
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
            "a function return from the Non-secure to the Secure state"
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

    /// Check BXNS and BLXNS to `target`. With bit 0 of it clear, they go to
    /// Non-secure state. Otherwise they are BX and BLX (sections C2.4.27 and
    /// C2.4.29).
    pub(super) fn non_secure_branch_check(&self, target: u32) -> Result<(), Trap> {
        if target & 1 == 0 {
            return Err(self.unsupported("a branch from the Secure to the Non-secure state"));
        }
        Ok(())
    }

    /// The fields of TT_RESP for `addr` that tell of its security, for any
    /// Secure software (section E2.1.408, TTResp()).
    ///
    /// All memory is Secure, and so in no region of the SAU that is enabled.
    pub(super) fn tt_security(&self, addr: u32) -> u32 {
        let Security::Secure { idau, .. } = self.config.security else { return 0 };
        let region = if is_exempt(addr) { None } else { idau(addr & !0x1F) };
        S | region.map_or(0, |region| IRVALID | u32::from(region) << IREGION)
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
        let bank = &self.non_secure;
        Ok(match sysm {
            _ if !self.is_secure() => 0,
            sysm::CONTROL_NS => {
                u32::from(bank.npriv) | u32::from(bank.spsel) << 1 | u32::from(self.fpca) << 2
            }
            sysm::SP_NS if self.uses_psp_ns() => bank.psp,
            sysm::SP_NS => bank.msp,
            _ if !self.privileged() => 0,
            sysm::MSP_NS => bank.msp,
            sysm::PSP_NS => bank.psp,
            sysm::MSPLIM_NS => bank.msplim,
            sysm::PSPLIM_NS => bank.psplim,
            // The masks, which cannot be set.
            _ => 0,
        })
    }

    /// Write `sysm`, a register of the Non-secure state, with MSR (section
    /// C2.4.126).
    pub(super) fn non_secure_register_write(&mut self, sysm: u32, value: u32) -> Result<(), Trap> {
        self.non_secure_register_check(sysm)?;
        if !self.is_secure() {
            return Ok(());
        }
        let (on_psp, privileged) = (self.uses_psp_ns(), self.privileged());
        let bank = &mut self.non_secure;
        match sysm {
            sysm::SP_NS => {
                let (sp, limit) = if on_psp {
                    (&mut bank.psp, bank.psplim)
                } else {
                    (&mut bank.msp, bank.msplim)
                };
                if value & !3 < limit {
                    return Err(self.unsupported("SP_NS written with a value below its limit"));
                }
                *sp = value & !3;
            }
            _ if !privileged => {}
            sysm::MSP_NS => bank.msp = value & !3,
            sysm::PSP_NS => bank.psp = value & !3,
            sysm::MSPLIM_NS => bank.msplim = value & !7,
            sysm::PSPLIM_NS => bank.psplim = value & !7,
            sysm::CONTROL_NS => {
                bank.npriv = value & 1 != 0;
                bank.spsel = value & 2 != 0;
                self.fpca = self.config.fpu && value & 4 != 0;
            }
            // They raise the priority of Secure code too (section E2.1.128,
            // ExecutionPriority()).
            sysm::BASEPRI_NS if self.scs.nvic.priority_bits(value) == 0 => {}
            sysm::PRIMASK_NS | sysm::FAULTMASK_NS if value & 1 == 0 => {}
            _ => {
                return Err(
                    self.unsupported("PRIMASK_NS, BASEPRI_NS or FAULTMASK_NS set by Secure code")
                );
            }
        }
        Ok(())
    }

    /// Whether the Non-secure state's stack pointer would be PSP_NS, in the
    /// mode that the core is in.
    fn uses_psp_ns(&self) -> bool {
        self.non_secure.spsel && self.ipsr == 0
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
