//! The floating-point state across exceptions: who may use the FPU, and the
//! lazy save of its registers (DDI 0553B.z sections B3.19 and E2.1.331).

use super::entry::{FP_RESERVED, FP_WORDS};
use super::exceptions::Derived;
use super::{Cpu, Exec, PPB_FIRST, PPB_LAST, Thumb2, Transition, Trap, Violation, cycles};
use crate::faults::Fault;
use crate::step::Cx;
use crate::thumb2::memory::Access;
use crate::{ComponentFault, Cycles, Rights};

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

    /// The NOCP UsageFault that exception entry and return raise where they
    /// would move the floating-point state, and CPACR and NSACR do not permit
    /// the code that it belongs to, `privileged` or not, to use the FPU.
    pub(super) fn fp_context_fault(
        &self,
        privileged: bool,
        secure: bool,
        why: &'static str,
    ) -> Result<Option<Derived>, ComponentFault> {
        match self.fp_access(privileged, secure) {
            FpAccess::Permitted => Ok(None),
            FpAccess::Denied { secure } => {
                Ok(Some(Derived { fault: Fault::NoCoprocessor, secure, why }))
            }
            FpAccess::Reserved => {
                Err(self.unpredictable_fault("the floating-point state with CPACR reserved"))
            }
        }
    }

    /// The LSERR SecureFault. A core that stays in Non-secure state has no
    /// model of it.
    pub(super) fn lazy_state_error(&self, why: &'static str) -> Result<Derived, ComponentFault> {
        if self.scs.both.is_none() {
            return Err(ComponentFault::Unsupported { pc: self.at, what: why });
        }
        Ok(Derived { fault: Fault::Secure(Violation::LazyState), secure: true, why })
    }

    // ---- the state in memory ----

    /// Whether S16 to S31 of the code of the Secure state, or of the Non-secure
    /// one, are part of the state that is saved and cleared.
    pub(super) fn fp_treats_all_as_secure(&self, secure: bool) -> bool {
        secure && self.scs.fp_all_is_secure()
    }

    /// The floating-point state as memory has it, and how many words of it
    /// there are for code of the Secure state, or of the Non-secure one.
    pub(super) fn fp_words(&self, secure: bool) -> ([u32; FP_WORDS], usize) {
        let mut words = [0; FP_WORDS];
        words[..16].copy_from_slice(&self.s[..16]);
        words[16] = self.fpscr;
        words[FP_RESERVED + 1..].copy_from_slice(&self.s[16..]);
        (words, if self.fp_treats_all_as_secure(secure) { FP_WORDS } else { FP_RESERVED })
    }

    /// Load the floating-point state that [`Cpu::fp_words`] gave.
    pub(super) fn fp_words_set(&mut self, words: &[u32; FP_WORDS], secure: bool) {
        self.s[..16].copy_from_slice(&words[..16]);
        self.fpscr = words[16];
        if self.fp_treats_all_as_secure(secure) {
            self.s[16..].copy_from_slice(&words[FP_RESERVED + 1..]);
        }
    }

    /// Clear S0 to S15 and FPSCR, and for code of the Secure state with
    /// FPCCR.TS S16 to S31 (section E2.1.235, InvalidateFPRegs()).
    pub(super) fn fp_registers_clear(&mut self, secure: bool) {
        self.s[..16].fill(0);
        self.fpscr = 0;
        if self.fp_treats_all_as_secure(secure) {
            self.s[16..].fill(0);
        }
    }

    // ---- lazy saves ----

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
            match self.fp_access(!self.scs.fpccr_user(owner), owner) {
                // The frame went below the stack limit: "Only perform the
                // memory accesses if the stack limit has not been violated".
                FpAccess::Permitted if self.scs.splimviol(owner) => {}
                FpAccess::Permitted => self.fp_state_preserve(owner)?,
                FpAccess::Denied { secure } => {
                    self.lazy_save_fault(Fault::NoCoprocessor, secure)?;
                }
                FpAccess::Reserved => {
                    return Err(self.unpredictable("a lazy save with CPACR reserved"));
                }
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
        let words = self.fp_words(secure).1 as u32;
        if let Some(fault) = self.frame_check(Fault::LazySave, addr, words, !user, secure)? {
            return self.lazy_save_fault(fault, secure);
        }
        self.pc = self.at;
        self.access = Some(Access::Preserve {
            addr,
            done: 0,
            user,
            all: self.fp_treats_all_as_secure(secure),
        });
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
            self.fp_registers_clear(secure);
        }
        self.scs.lspact_clear(secure);
    }

    // ---- VLSTM and VLLDM ----

    /// VLSTM and VLLDM, which save and restore Secure floating-point state
    /// around a call to Non-secure code (sections C2.4.367 and C2.4.368).
    /// They do nothing while CONTROL.SFPA is clear, as it is without an FPU.
    pub(super) fn lazy_state_call(&mut self, op1: u32, op2: u32) -> Exec {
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
        let (load, addr) = (op1 & 1 << 4 != 0, self.reg((op1 & 0xF) as usize));
        let lazy = self.scs.lspact(if load { true } else { self.scs.fp_is_secure() });
        if load && lazy {
            // "state in floating-point is still valid".
            self.scs.lspact_clear(true);
            self.fpca = true;
            return Ok(cycles::PLAIN);
        }
        if lazy {
            let fault = Fault::Secure(Violation::LazyState);
            return Err(Trap::Raise(fault, "VLSTM while FPCCR.LSPACT is set"));
        }
        if !addr.is_multiple_of(8) {
            return Err(Trap::Raise(Fault::Unaligned, "VLSTM or VLLDM to an unaligned address"));
        }
        if !load && self.scs.lspen() {
            let priority = self.scs.execution_priority(self.masks());
            let (privileged, thread) = (self.privileged(), self.ipsr == 0);
            self.scs.fpccr_update(addr, false, privileged, thread, priority);
            self.fpca = false;
            return Ok(cycles::PLAIN);
        }
        let words = self.fp_words(true).1 as u32;
        self.words_check(addr, words, load)?;
        self.transition =
            Some(if load { Transition::FpLoad(addr) } else { Transition::FpStore(addr) });
        Ok(cycles::MULTIPLE + words)
    }
}

impl<Io> Cx<Cpu, Io> {
    /// Read the floating-point state of the Security state that the core is in
    /// from `addr`, as `code`, from the cycle `cycle` of the instruction on.
    pub(super) async fn fp_read(
        &self,
        addr: u32,
        code: Rights,
        cycle: Cycles,
    ) -> Result<[u32; FP_WORDS], ComponentFault> {
        let (_, len) = self.with(|cpu, _| cpu.fp_words(cpu.is_secure()));
        let mut words = [0; FP_WORDS];
        for (i, word) in (0..).zip(&mut words[..len]).filter(|(i, _)| *i != FP_RESERVED as u32) {
            *word = self.word_read(addr + 4 * i, code, cycle + i).await?;
        }
        Ok(words)
    }

    /// The rest of VLSTM without lazy saves: store the state at `addr`, and
    /// clear the registers. The architecture leaves them UNKNOWN with FPCCR.TS
    /// clear.
    pub(super) async fn fp_store(&self, addr: u32) -> Result<(), Trap> {
        let ((words, len), code) = self.with(|cpu, _| (cpu.fp_words(true), cpu.own_rights(false)));
        for (i, word) in (0..).zip(words).take(len).filter(|&(i, _)| i != FP_RESERVED as u32) {
            self.word_write(addr + 4 * i, word, code, 1 + i).await?;
        }
        self.with(|cpu, _| {
            cpu.fp_registers_clear(true);
            cpu.fpca = false;
        });
        Ok(())
    }

    /// The rest of VLLDM: load the state from `addr`.
    ///
    /// The model does all of the loads or none, so that erratum 2219175 of the
    /// Cortex-M33 (SDEN-756493 v14) does not show: the hardware can leave the
    /// registers of a VLLDM that an interrupt or a fault cuts short to a
    /// Non-secure handler.
    pub(super) async fn fp_load(&self, addr: u32) -> Result<(), Trap> {
        let code = self.with(|cpu, _| cpu.own_rights(false));
        let words = self.fp_read(addr, code, 1).await?;
        self.with(|cpu, _| {
            cpu.fp_words_set(&words, true);
            cpu.fpca = true;
        });
        Ok(())
    }
}
