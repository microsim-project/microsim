//! The floating-point state across exceptions: who may use the FPU, and the
//! lazy save of its registers (DDI 0553B.z sections B3.19 and E2.1.331).

use super::{Cpu, PPB_FIRST, PPB_LAST, Thumb2, Trap, cycles};
use crate::ComponentFault;
use crate::faults::Fault;
use crate::thumb2::memory::Access;

impl Cpu {
    /// Whether CPACR lets code use the FPU, `privileged` or not (section
    /// E2.1.242, IsCPEnabled()). `None` for the reserved value.
    fn fp_permitted(&self, privileged: bool) -> Option<bool> {
        match self.scs.cp10() {
            0b11 => Some(true),
            0b10 => None,
            0b01 => Some(privileged),
            _ => Some(false),
        }
    }

    /// An instruction of the FPU raises a NOCP UsageFault where CPACR does
    /// not permit it.
    pub(super) fn fp_enabled_check(&self) -> Result<(), Trap> {
        match self.fp_permitted(self.privileged()) {
            Some(true) => Ok(()),
            Some(false) => Err(Trap::Raise(
                Fault::NoCoprocessor,
                "a floating-point instruction while CPACR denies access",
            )),
            None => Err(self.unpredictable("a floating-point instruction with CPACR reserved")),
        }
    }

    /// Exception entry and return move the floating-point state only where
    /// CPACR permits code, `privileged` or not, to use the FPU. Otherwise
    /// they raise a NOCP UsageFault, which has no model.
    pub(super) fn fp_context_check(&self, privileged: bool) -> Result<(), ComponentFault> {
        if self.fp_permitted(privileged) == Some(true) {
            return Ok(());
        }
        Err(ComponentFault::Unsupported {
            pc: self.at,
            what: "saving or restoring the floating-point state while CPACR denies access, which \
                   raises a NOCP UsageFault",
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
        if self.scs.lspact() {
            self.fp_context_check(!self.scs.fpccr_user())?;
            // The frame went below the stack limit: "Only perform the memory
            // accesses if the stack limit has not been violated".
            if !self.scs.splimviol() {
                self.fp_state_preserve()?;
            }
            self.scs.lspact_set(false);
        }
        if self.scs.aspen() && (!self.fpca || self.is_secure() && !self.sfpa) {
            self.fpscr = self.scs.fpdscr();
            self.fpca = true;
            self.sfpa = self.is_secure();
        }
        Ok(())
    }

    /// PreserveFPState(): store S0 to S15 and FPSCR where FPCAR says, as
    /// unprivileged code if FPCCR.USER, and clear FPCCR.LSPACT.
    ///
    /// The save is a step of its own, after which the instruction that needed
    /// it runs again. A bus error during it stops the run, as any does.
    /// Returns without one if the MPU does not permit it, and the instruction
    /// carries on nevertheless.
    fn fp_state_preserve(&mut self) -> Result<(), Trap> {
        let addr = self.scs.fpcar();
        let ppb = PPB_FIRST..=PPB_LAST;
        if ppb.contains(&addr) || ppb.contains(&addr.wrapping_add(0x40)) {
            return Err(self.unsupported("a lazy save of the floating-point state to the PPB"));
        }
        if !self.mpu_permits_frame(Fault::LazySave, addr, 17, !self.scs.fpccr_user())? {
            return self.lazy_save_fault();
        }
        self.pc = self.at;
        self.access = Some(Access::Preserve { addr, done: 0, user: self.scs.fpccr_user() });
        Err(Trap::Restart(cycles::PRESERVE))
    }
}
