//! Exception return (DDI 0553B.z chapter B3): what an EXC_RETURN value must be,
//! and what is unstacked.

use super::entry::{CALLEE_SIZE, FP_CALLEE_SIZE, FP_SIZE, FP_WORDS, FRAME_SIZE, SIGNATURE};
use super::exceptions::{Derived, SFPA, exc_return};
use super::{Cpu, Fault, NZCVQ, Sleep, Target, Violation, cycles};
use crate::nvic::exception;
use crate::step::{Cx, Finished};
use crate::thumb2::it::ItState;
use crate::thumb2::{Thumb2, dsp};
use crate::{ComponentFault, Cycles, Rights};

/// ITSTATE of a stacked xPSR.
fn itstate(xpsr: u32) -> u8 {
    (xpsr >> 25 & 3 | (xpsr >> 10 & 0x3F) << 2) as u8
}

/// What an exception return does after it leaves the handler.
enum Return {
    /// Go straight to the handler of this exception.
    Chain(Target),
    /// Unstack the registers, for this EXC_RETURN value.
    Unstack(u32),
    /// The return fails a check: raise this, with the frame left on the stack.
    Invalid(Derived),
}

/// The registers that an exception return unstacks.
struct Unstacked {
    /// r0 to r3, r12, LR, PC and xPSR.
    words: [u32; 8],
    /// r4 to r11, if a Non-secure handler had them stacked.
    callee: Option<[u32; 8]>,
    /// The floating-point state, unless its lazy save never happened.
    fp: Option<[u32; FP_WORDS]>,
}

/// Whether EXC_RETURN tells that r4 to r11 are on the stack: they are for a
/// return to Secure code from a Non-secure handler, or from a Secure one that
/// followed one.
fn has_callee_frame(value: u32) -> bool {
    const NOT_STACKED: u32 = exc_return::ES | exc_return::DCRS;
    value & exc_return::S != 0 && value & NOT_STACKED != NOT_STACKED
}

impl<Io> Cx<Cpu, Io> {
    /// Return from the handler being run to what it interrupted, or go
    /// straight to the next handler if one is waiting (section E2.1.121,
    /// ExceptionReturn()).
    pub(super) async fn exception_return(&self, exc_return: u32) -> Finished {
        let derived = match self.with(|cpu, _| cpu.handler_leave(exc_return))? {
            Return::Chain(next) => {
                let more = self.handler_enter(next, true, false).await?;
                return Ok(cycles::TAIL_CHAIN + more);
            }
            Return::Unstack(value) => match self.unstack(value).await? {
                Ok(cycles) => return Ok(cycles),
                Err(derived) => derived,
            },
            Return::Invalid(derived) => derived,
        };
        // The frame stays on the stack, and the fault's handler is entered "as
        // if it were a tail-chain" (section E2.1.196,
        // HandleExceptionTransitions()), unless one more urgent is waiting.
        let target = self.with(|cpu, _| {
            let Derived { fault, secure, why } = derived;
            let target = cpu.fault_handler_in(fault, secure, why)?;
            cpu.scs.set_pending(target);
            Ok::<_, ComponentFault>(cpu.scs.to_take(cpu.masks()).unwrap_or(target))
        })?;
        let more = self.handler_enter(target, true, false).await?;
        Ok(cycles::TAIL_CHAIN + more)
    }

    /// Unstack the registers as the EXC_RETURN value `value` tells, and carry
    /// on with them (section E2.1.330, PopStack()). Returns the cycles, or the
    /// fault that this raises instead.
    async fn unstack(&self, value: u32) -> Result<Result<Cycles, Derived>, ComponentFault> {
        let mut frame = self.with(|cpu, _| cpu.frame_to_unstack())?;
        let code = self.with(|cpu, _| cpu.returned_to());
        let mut callee = None;
        if has_callee_frame(value) {
            if let Some(denied) = self.with(|cpu, _| cpu.unstack_check(frame, CALLEE_SIZE / 4))? {
                return Ok(Err(denied));
            }
            let signature = self.word_read(frame, code, 1).await?;
            if signature != SIGNATURE | u32::from(value & exc_return::STANDARD_FRAME != 0) {
                return Ok(Err(Derived {
                    fault: Fault::Secure(Violation::InvalidSignature),
                    secure: true,
                    why: "an exception return to a stack without the integrity signature",
                }));
            }
            let mut registers = [0; 8];
            for (i, register) in (2..).zip(&mut registers) {
                *register = self.word_read(frame + 4 * i, code, i).await?;
            }
            callee = Some(registers);
            frame += CALLEE_SIZE;
        }
        if let Some(denied) = self.with(|cpu, _| cpu.unstack_check(frame, 8))? {
            return Ok(Err(denied));
        }
        let mut words = [0; 8];
        for (i, word) in (0..).zip(&mut words) {
            *word = self.word_read(frame + 4 * i, code, 1 + i).await?;
        }
        if let Some(invalid) = self.with(|cpu, _| cpu.check_unstack(words, value))? {
            return Ok(Err(invalid));
        }
        let mut fp = None;
        match self.with(|cpu, _| cpu.fp_to_unstack(value))? {
            Err(derived) => return Ok(Err(derived)),
            Ok(false) => {}
            Ok(true) => {
                let frame = frame + FRAME_SIZE;
                if let Some(denied) = self.with(|cpu, _| cpu.fp_unstack_check(frame))? {
                    return Ok(Err(denied));
                }
                fp = Some(self.fp_read(frame, code, 9).await?);
            }
        }
        let cycles = if fp.is_some() { cycles::FP_RETURN } else { cycles::RETURN };
        let more = if callee.is_some() { cycles::CALLEE } else { 0 };
        self.with(|cpu, _| cpu.unstacked(&Unstacked { words, callee, fp }, value))?;
        Ok(Ok(cycles + more))
    }
}

impl Cpu {
    /// The first part of an exception return: check `value`, the EXC_RETURN,
    /// and leave the handler (DDI 0553B.z sections E2.1.420,
    /// ValidateExceptionReturn(), and E2.1.121). LR gets the value, for the
    /// handler that may follow, and the core goes to the Security state that is
    /// returned to if none does.
    ///
    /// Unlike in ARMv7-M, a return to Thread mode may leave other
    /// exceptions active.
    fn handler_leave(&mut self, mut value: u32) -> Result<Return, ComponentFault> {
        let states = self.scs.both.is_some();
        if !states {
            self.return_check(value)?;
        }
        let expected = exc_return::PREFIX | exc_return::DCRS;
        let checked = match states {
            true => exc_return::CHECKED,
            false => exc_return::CHECKED | exc_return::S | exc_return::DCRS | exc_return::ES,
        };
        if (value ^ expected) & checked != 0 {
            return Err(self.unpredictable_fault(
                "an EXC_RETURN with a bit of [23:7] clear or bit 1 set, or without the Security \
                 Extension with bit 5 clear, or bit 6 or 0 set",
            ));
        }
        if value & exc_return::STANDARD_FRAME == 0 && !self.config.fpu {
            return Err(self.unpredictable_fault("an EXC_RETURN with bit 4 clear without an FPU"));
        }
        let own = self.is_secure();
        let forged = value & exc_return::ES != 0 && !own;
        if forged {
            value &= !exc_return::ES;
        }
        let secure = value & exc_return::ES != 0;
        let returning = Target { number: self.ipsr, secure };
        let invalid = if forged || !secure && value & exc_return::DCRS == 0 {
            let why = "an exception return with an EXC_RETURN that is not of a Non-secure handler";
            Some(Derived { fault: Fault::Secure(Violation::InvalidReturn), secure: true, why })
        } else if !self.scs.is_active(returning) {
            if self.clears_fp_on_failed_return(value) {
                self.fp_registers_clear(false);
            }
            let why = "an exception return from an inactive handler";
            Some(Derived { fault: Fault::InvalidPc, secure: own, why })
        } else {
            None
        };
        self.spsel_set_in(secure, value & exc_return::SPSEL != 0);
        self.deactivate(returning);
        self.lr = value;
        if let Some(invalid) = invalid {
            return Ok(Return::Invalid(invalid));
        }
        // "clear the scratch floating-point values left in the Floating-point
        // context".
        if self.scs.clronret() && self.fpca {
            // Only software that writes CONTROL.FPCA gets here with the
            // registers still holding another context's state.
            if self.scs.lspact(states) {
                let why = "an exception return with FPCCR.CLRONRET, FPCCR.LSPACT and \
                           CONTROL.FPCA set";
                return Ok(Return::Invalid(self.lazy_state_error(why)?));
            }
            self.fp_registers_clear(false);
        }
        // A line still high makes its interrupt pending again as the
        // handler returns.
        self.event |= self.scs.nvic.latch();
        if let Some(next) = self.scs.to_take(self.masks()) {
            return Ok(Return::Chain(next));
        }
        if own != (value & exc_return::S != 0) {
            self.security_state_change();
        }
        Ok(Return::Unstack(value))
    }

    /// Where the frame is that an exception return unstacks: on the stack that
    /// EXC_RETURN tells of, in LR.
    fn frame_to_unstack(&self) -> Result<u32, ComponentFault> {
        let frame = self.sp_in(self.is_secure(), self.returns_to_thread());
        if !frame.is_multiple_of(8) {
            return Err(self.unpredictable_fault("an exception return with SP not a multiple of 8"));
        }
        Ok(frame)
    }

    /// The state and the privilege of the code that is returned to, which
    /// unstacks the frame.
    fn returned_to(&self) -> Rights {
        let secure = self.is_secure();
        Rights { secure, privileged: self.privileged_as(secure, self.returns_to_thread()) }
    }

    /// Whether the EXC_RETURN value in LR returns to Thread mode.
    fn returns_to_thread(&self) -> bool {
        self.lr & exc_return::THREAD != 0
    }

    /// The handler of `returning` is no longer active.
    ///
    /// At a negative priority that is HardFault or NMI whatever IPSR says,
    /// and FAULTMASK stays as it is (section E2.1.91, DeActivate()).
    fn deactivate(&mut self, returning: Target) {
        let handler = |number| self.scs.target(number, false);
        let returning = match self.scs.raw_execution_priority() {
            -1 => handler(exception::HARD_FAULT),
            -2 => handler(exception::NMI),
            -3 => Target { number: exception::HARD_FAULT, secure: true },
            _ => {
                match returning.secure == self.is_secure() {
                    true => self.faultmask = false,
                    false => self.other.faultmask = false,
                }
                returning
            }
        };
        self.scs.deactivate(returning);
    }

    /// The fault of unstacking `words` words from `addr`, as the code returned
    /// to, if that is not permitted.
    fn unstack_check(&self, addr: u32, words: u32) -> Result<Option<Derived>, ComponentFault> {
        let Rights { secure, privileged } = self.returned_to();
        let fault = self.frame_check(Fault::Unstacking, addr, words, privileged, secure)?;
        let why = "an exception return from a stack that is not permitted";
        Ok(fault.map(|fault| Derived { fault, secure, why }))
    }

    /// As [`Cpu::unstack_check`], for the floating-point state at `addr`. If
    /// the core abandons that, "it must clear any Floating-point registers that
    /// would have been unstacked", with the Security Extension (section
    /// E2.1.330).
    fn fp_unstack_check(&mut self, addr: u32) -> Result<Option<Derived>, ComponentFault> {
        let secure = self.is_secure();
        let denied = self.unstack_check(addr, self.fp_words(secure).1 as u32)?;
        if denied.is_some() && self.config.security.is_present() {
            self.fp_registers_clear(secure);
        }
        Ok(denied)
    }

    /// Whether a return with the EXC_RETURN value `value` can carry on with the
    /// registers unstacked, `words` (section E2.1.330, PopStack()): why it
    /// raises an INVPC UsageFault, if it does.
    fn check_unstack(
        &self,
        words: [u32; 8],
        value: u32,
    ) -> Result<Option<Derived>, ComponentFault> {
        let xpsr = words[7];
        let ipsr = xpsr & 0x1FF;
        let thread = value & exc_return::THREAD != 0;
        if thread != (ipsr == 0) {
            let why = "an exception return whose stacked IPSR does not match EXC_RETURN";
            return Ok(Some(Derived { fault: Fault::InvalidPc, secure: self.is_secure(), why }));
        }
        // "The IPSR value is set as UNKNOWN if the unstacked IPSR value is not
        // supported by the PE."
        if !self.has_exception(ipsr) {
            return Err(self.unpredictable_fault(
                "an exception return to the handler of an exception the core does not have",
            ));
        }
        let itstate = itstate(xpsr);
        // ICI bits, as an interrupted LDM or STM leaves them, read as IT bits
        // with IT[3:0] clear and IT[7:4] not. The model never interrupts LDM or
        // STM, so only a frame that software made has them.
        if itstate & 0xF == 0 && itstate != 0 {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception return to an interrupted LDM or STM",
            });
        }
        Ok(None)
    }

    /// Whether an exception return with the EXC_RETURN value `value` is to
    /// unstack the floating-point state: not if its lazy save never happened,
    /// as then it is still in the registers. Or else the fault that this
    /// raises.
    pub(super) fn fp_to_unstack(
        &self,
        value: u32,
    ) -> Result<Result<bool, Derived>, ComponentFault> {
        if value & exc_return::STANDARD_FRAME != 0 {
            return Ok(Ok(false));
        }
        let secure = value & exc_return::S != 0;
        // "Raise a fault and skip Floating-point operations if requested to
        // expose Secure Floating-point state to the Non-secure code."
        if !secure && self.scs.both.is_some() && self.scs.lspact(true) {
            let why = "an exception return to Non-secure code that has a floating-point state, \
                       while that of Secure code is in the registers";
            return Ok(Err(self.lazy_state_error(why)?));
        }
        if self.scs.lspact(secure) {
            return Ok(Ok(false));
        }
        let privileged = self.privileged_as(secure, value & exc_return::THREAD != 0);
        let why = "an exception return that is denied the floating-point state";
        Ok(self.fp_context_fault(privileged, secure, why)?.map_or(Ok(true), Err))
    }

    /// The last part of an exception return: carry on with the registers
    /// unstacked.
    fn unstacked(&mut self, unstacked: &Unstacked, value: u32) -> Result<(), ComponentFault> {
        let Unstacked { words: [r0, r1, r2, r3, r12, lr, pc, xpsr], callee, fp } = *unstacked;
        let (secure, thread) = (self.is_secure(), self.returns_to_thread());
        let mut size = FRAME_SIZE;
        if let Some(registers) = callee {
            self.r[4..12].copy_from_slice(&registers);
            size += CALLEE_SIZE;
        }
        let extended = value & exc_return::STANDARD_FRAME == 0;
        if extended {
            size += FP_SIZE;
            if self.fp_treats_all_as_secure(secure) {
                size += FP_CALLEE_SIZE;
            }
            match fp {
                Some(state) => self.fp_words_set(&state, secure),
                None => self.scs.lspact_clear(secure),
            }
        }
        self.fpca = extended;
        self.sfpa = secure && xpsr & SFPA != 0;
        self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
        self.r[12] = r12;
        self.lr = lr;
        self.branch_to(pc);
        self.apsr = xpsr & if self.config.dsp { NZCVQ | dsp::GE } else { NZCVQ };
        self.thumb = xpsr >> 24 & 1 != 0;
        self.itstate = ItState(itstate(xpsr));
        // SPREALIGN: take back the word of padding.
        let sp = self.sp_in(secure, thread).wrapping_add(size) | (xpsr >> 9 & 1) << 2;
        self.set_sp_in(secure, thread, sp);
        self.ipsr = xpsr & 0x1FF;
        self.exclusive = None;
        self.event = true;
        if self.ipsr == 0 && self.scs.sleep_on_exit() && self.scs.active_count() == 0 {
            self.go_to_sleep(Sleep::Interrupt)?;
        }
        Ok(())
    }
}
