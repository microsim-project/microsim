//! The floating-point state across exceptions: who may use the FPU, and the
//! lazy save of its registers (DDI 0553B.z sections B3.19 and E2.1.331).

use super::{Cpu, PPB_FIRST, PPB_LAST, Thumb2, Trap, cycles};
use crate::ComponentFault;
use crate::faults::Fault;
use crate::thumb2::memory::Access;

/// Whether code may use the FPU (section E2.1.242, IsCPEnabled()).
#[derive(Clone, Copy, PartialEq, Eq)]
enum FpAccess {
    Permitted,
    /// It raises a NOCP UsageFault, in the Secure state or not.
    Denied {
        secure: bool,
    },
    /// CPACR has its reserved value.
    Reserved,
}

impl Cpu {
    /// Whether CPACR and NSACR let code of the Secure state, or of the
    /// Non-secure one, use the FPU, `privileged` or not.
    fn fp_access(&self, privileged: bool, secure: bool) -> FpAccess {
        let permitted = match self.scs.cp10(secure) {
            0b11 => true,
            0b10 => return FpAccess::Reserved,
            0b01 => privileged,
            _ => false,
        };
        match permitted {
            false => FpAccess::Denied { secure },
            true if !secure && !self.scs.permits_non_secure_fpu() => {
                FpAccess::Denied { secure: true }
            }
            true => FpAccess::Permitted,
        }
    }

    /// An instruction of the FPU raises a NOCP UsageFault where CPACR does
    /// not permit it, and in Non-secure state where NSACR does not, for the
    /// Secure state to handle.
    pub(super) fn fp_enabled_check(&self) -> Result<(), Trap> {
        let (fault, why) = match self.fp_access(self.privileged(), self.is_secure()) {
            FpAccess::Permitted => return Ok(()),
            FpAccess::Denied { secure } if secure == self.is_secure() => {
                let why = "a floating-point instruction while CPACR denies access";
                return Err(Trap::Raise(Fault::NoCoprocessor, why));
            }
            FpAccess::Denied { .. } => {
                (Fault::NoCoprocessor, "a floating-point instruction while NSACR denies access")
            }
            FpAccess::Reserved => {
                let what = "a floating-point instruction with CPACR reserved";
                return Err(self.unpredictable(what));
            }
        };
        Err(Trap::RaiseIn { secure: true, fault, why })
    }

    /// Exception entry and return move the floating-point state only where
    /// CPACR and NSACR permit the code that it belongs to, `privileged` or not,
    /// to use the FPU. Otherwise they raise a NOCP UsageFault, which has no
    /// model.
    pub(super) fn fp_context_check(
        &self,
        privileged: bool,
        secure: bool,
    ) -> Result<(), ComponentFault> {
        if self.fp_access(privileged, secure) == FpAccess::Permitted {
            return Ok(());
        }
        Err(ComponentFault::Unsupported {
            pc: self.at,
            what: "saving or restoring the floating-point state while CPACR or NSACR denies \
                   access, which raises a NOCP UsageFault",
        })
    }

    /// The rest of ExecuteFPCheck(), once a floating-point instruction is
    /// known to run (section E2.1.127).
    ///
    /// With FPCCR.LSPACT set, the state of the code before is saved first.
    /// With FPCCR.ASPEN, the first instruction of a context sets CONTROL.FPCA
    /// and loads FPSCR from FPDSCR: all of it, and not only FPDSCR's fields as
    /// ARMv7-M does. In Secure state it is also the first if CONTROL.SFPA is
    /// clear, which it sets.
    pub(super) fn begin_fp(&mut self) -> Result<(), Trap> {
        let (owner, secure) = (self.scs.fp_is_secure(), self.is_secure());
        if self.scs.lspact(owner) {
            self.fp_context_check(!self.scs.fpccr_user(owner), owner)?;
            // The frame went below the stack limit: "Only perform the memory
            // accesses if the stack limit has not been violated".
            if !self.scs.splimviol(owner) {
                self.fp_state_preserve(owner)?;
            }
            self.fp_state_preserved();
        }
        if owner != secure {
            self.scs.fp_is_secure_set(secure);
        }
        if self.scs.aspen() && (!self.fpca || secure && !self.sfpa) {
            self.fpscr = self.scs.fpdscr();
            self.fpca = true;
            self.sfpa = secure;
        }
        Ok(())
    }

    /// PreserveFPState(): store S0 to S15 and FPSCR where FPCAR says, as
    /// unprivileged code if FPCCR.USER, and clear FPCCR.LSPACT. The state is
    /// that of Secure code, or of Non-secure code, whatever runs now.
    ///
    /// The save is a step of its own, after which the instruction that needed
    /// it runs again. A bus error during it stops the run, as any does.
    /// Returns without one if it is not permitted, and the instruction carries
    /// on nevertheless.
    fn fp_state_preserve(&mut self, secure: bool) -> Result<(), Trap> {
        let (addr, user) = (self.scs.fpcar(secure), self.scs.fpccr_user(secure));
        let ppb = PPB_FIRST..=PPB_LAST;
        if ppb.contains(&addr) || ppb.contains(&addr.wrapping_add(0x40)) {
            return Err(self.unsupported("a lazy save of the floating-point state to the PPB"));
        }
        if let Some(fault) = self.frame_check(Fault::LazySave, addr, 17, !user, secure)? {
            return self.lazy_save_fault(fault, secure);
        }
        self.pc = self.at;
        self.access = Some(Access::Preserve { addr, done: 0, user });
        Err(Trap::Restart(cycles::PRESERVE))
    }

    /// The floating-point state is saved, or lost.
    ///
    /// Its registers are UNKNOWN then (section E2.1.331, PreserveFPState()).
    /// Those of Secure code are cleared here, as section C2.4.368 has it of a
    /// state that VLSTM saves, and the others stay as they are.
    pub(super) fn fp_state_preserved(&mut self) {
        let secure = self.scs.fp_is_secure();
        if secure {
            self.s[..16].fill(0);
            self.fpscr = 0;
        }
        self.scs.lspact_clear(secure);
    }
}
