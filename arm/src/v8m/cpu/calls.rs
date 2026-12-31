//! Calls between the Security states (DDI 0553B.z chapter B3).
//!
//! Secure code calls a Non-secure function with BLXNS, which leaves the return
//! address on the Secure stack and gives FNC_RETURN to the function in its
//! place. Non-secure code calls a Secure function by a branch to an SG
//! instruction, and that function returns with BXNS.

use super::exceptions::SFPA;
use super::{BELOW_LIMIT, Cpu, Exec, FNC_RETURN, Fault, Thumb2, Transition, Trap, cycles};
use crate::step::Cx;
use crate::thumb2::it::ItState;
use crate::{Cycles, Size};

/// The bytes that a call puts on the Secure stack: the return address, and
/// IPSR and CONTROL.SFPA as xPSR has them.
const FRAME_SIZE: u32 = 8;

/// The IPSR of Non-secure code that a Secure handler calls: "To prevent
/// revealing which Secure handler is calling Non-secure code, IPSR is set to an
/// invalid but nonzero value" (section C2.4.27).
const HIDDEN_IPSR: u32 = 1;

/// What the two words of a call's frame add to its instruction's cycles.
const FRAME_CYCLES: Cycles = cycles::MULTIPLE + 2;

impl<Io> Cx<Cpu, Io> {
    /// The rest of BLXNS, after [`Cpu::non_secure_call`] found that it can be
    /// done: call the Non-secure function at `target`.
    pub(super) async fn non_secure_call(&self, target: u32) -> Result<(), Trap> {
        let (frame, words) = self.with(|cpu, _| {
            let sfpa = if cpu.sfpa { SFPA } else { 0 };
            (cpu.sp().wrapping_sub(FRAME_SIZE), [cpu.pc | 1, cpu.ipsr | sfpa])
        });
        for (i, word) in (0..).zip(words) {
            self.write(frame + 4 * i, Size::Word, word, 1 + i).await?;
        }
        self.with(|cpu, _| {
            cpu.set_sp(frame);
            cpu.lr = FNC_RETURN;
            if cpu.ipsr != 0 {
                cpu.ipsr = HIDDEN_IPSR;
            }
            cpu.itstate = ItState::default();
            cpu.non_secure_enter(target);
        });
        Ok(())
    }

    /// Return to the Secure code that called a Non-secure function (section
    /// E2.1.183, FunctionReturn()), after an instruction that took `cycles`.
    ///
    /// "Any faults raised during a FNC_RETURN unstacking are raised
    /// synchronously with the instruction that triggered the unstacking"
    /// (section E2.1.34, BranchReturn()), in the Secure state.
    pub(super) async fn function_return(&self, cycles: Cycles) -> Exec {
        let secure = true;
        let frame = self.with(|cpu, _| cpu.function_frame())?;
        let mut words = [0; 2];
        for (i, word) in (0..).zip(&mut words) {
            *word = self.read(frame + 4 * i, Size::Word, 1 + i).await?;
        }
        let [pc, xpsr] = words;
        self.with(|cpu, _| {
            let ipsr = xpsr & 0x1FF;
            let matches = match cpu.ipsr {
                0 => ipsr == 0,
                HIDDEN_IPSR => ipsr != 0,
                _ => false,
            };
            if !matches {
                let why = "a function return whose stacked IPSR does not match the mode";
                return Err(Trap::RaiseIn { secure, fault: Fault::InvalidPc, why });
            }
            // "The IPSR value is set as UNKNOWN if the IPSR value is not
            // supported by the PE."
            if !cpu.has_exception(ipsr) {
                return Err(cpu.unpredictable(
                    "a function return to the handler of an exception the core does not have",
                ));
            }
            if !cpu.is_secure() {
                cpu.security_state_change();
            }
            // While IPSR still tells which stack the frame is on.
            cpu.set_sp(frame.wrapping_add(FRAME_SIZE));
            cpu.ipsr = ipsr;
            cpu.sfpa = cpu.config.fpu && xpsr & SFPA != 0;
            cpu.itstate = ItState::default();
            cpu.thumb = pc & 1 != 0;
            cpu.branch_to(pc);
            Ok(cycles + FRAME_CYCLES)
        })
    }
}

impl Cpu {
    /// BLXNS to `target`, a Non-secure function (section C2.4.27): check that
    /// its frame can be stacked, and leave the rest to the slow part.
    pub(super) fn non_secure_call(&mut self, target: u32) -> Exec {
        let sp = self.sp();
        if !sp.is_multiple_of(8) {
            return Err(self.unpredictable("BLXNS with SP not a multiple of 8"));
        }
        let frame = sp.wrapping_sub(FRAME_SIZE);
        if self.below_limit(frame) {
            return Err(Trap::Raise(Fault::StackOverflow, BELOW_LIMIT));
        }
        let words = FRAME_SIZE / 4;
        if let Some(fault) =
            self.frame_check(Fault::Stacking, frame, words, self.privileged(), true)?
        {
            return Err(Trap::Raise(fault, "BLXNS with a stack that the MPU does not permit"));
        }
        self.transition = Some(Transition::Call(target));
        Ok(cycles::PLAIN + cycles::REFILL + FRAME_CYCLES)
    }

    /// Go from the Secure to the Non-secure state, to the code at `target`
    /// (section E2.1.33, BranchCall()).
    pub(super) fn non_secure_enter(&mut self, target: u32) {
        self.sfpa = false;
        self.security_state_change();
        self.branch_to(target);
    }

    /// SG (section C2.4.180): in Non-secure state and Secure memory, go to the
    /// Secure state. Bit 0 of LR tells the Secure function to return with BXNS.
    /// Elsewhere it does nothing.
    pub(super) fn secure_gateway(&mut self) {
        if !self.is_entry() {
            return;
        }
        self.lr &= !1;
        self.security_state_change();
        self.sfpa = false;
        self.itstate = ItState::default();
    }

    /// Where the frame is that a function return unstacks, if it can be.
    fn function_frame(&self) -> Result<u32, Trap> {
        let secure = true;
        let frame = self.sp_of(secure);
        if !frame.is_multiple_of(8) {
            return Err(self.unpredictable("a function return with SP not a multiple of 8"));
        }
        let (words, privileged) = (FRAME_SIZE / 4, self.privileged_in(secure));
        match self.frame_check(Fault::Unstacking, frame, words, privileged, secure)? {
            None => Ok(frame),
            Some(fault) => {
                let why = "a function return from a stack that the MPU does not permit";
                Err(Trap::RaiseIn { secure, fault, why })
            }
        }
    }

    /// The stack pointer that the Secure state, or the Non-secure one, uses in
    /// the mode that the core is in.
    fn sp_of(&self, secure: bool) -> u32 {
        match (secure == self.is_secure(), self.other.spsel && self.ipsr == 0) {
            (true, _) => self.sp(),
            (false, true) => self.other.psp,
            (false, false) => self.other.msp,
        }
    }
}
