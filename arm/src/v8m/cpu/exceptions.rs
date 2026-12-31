//! Exception entry and return, faults and lockup (DDI 0553B.z chapter B3),
//! within one Security state.
//!
//! Exception entry leaves r0 to r3, r12 and APSR UNKNOWN (section E2.1.122,
//! ExceptionTaken()). The model leaves them as they were, as an ARMv7-M core
//! does. Entry to Non-secure state, of a core with the Security Extension,
//! clears them.

use super::{
    BELOW_LIMIT, Cpu, Exec, Masks, NZCVQ, Sleep, Slow, StateMasks, Target, Transition, Trap, cycles,
};
use crate::deep_sleep::{DEEP_SLEEP, DeepSleep, UNMODELLED};
use crate::faults::Fault;
use crate::nvic::exception;
use crate::step::{Cx, Finished};
use crate::thumb2::it::ItState;
use crate::thumb2::{Thumb2, dsp, fetch, memory};
use crate::{ComponentFault, Cycles, Size};

/// The bits of an EXC_RETURN value (DDI 0553B.z section D1.2.96), but for
/// those that [`Cpu::exc_return_state`] gives.
mod exc_return {
    /// PREFIX, bits \[23:7\], which are RES1, and FType, which is set for a
    /// frame without the floating-point state.
    pub const FIXED: u32 = 0xFFFF_FF90;
    /// The bits that must be as entry sets them: all but Mode, SPSEL and
    /// FType, and bits \[31:24\], which made it an EXC_RETURN value.
    pub const CHECKED: u32 = 0x00FF_FFE3;
    /// FType.
    pub const STANDARD_FRAME: u32 = 1 << 4;
    /// Mode: returns to Thread mode.
    pub const THREAD: u32 = 1 << 3;
    /// SPSEL: what CONTROL.SPSEL was.
    pub const SPSEL: u32 = 1 << 2;
}

/// SFPA in the stacked xPSR: what CONTROL.SFPA was (section D1.2.221).
pub(super) const SFPA: u32 = 1 << 20;

/// The bytes of a frame without the floating-point state, and with it.
const FRAME_SIZE: u32 = 0x20;
const EXTENDED_FRAME_SIZE: u32 = 0x68;

/// What exception entry stacks at `addr`: the first `len` of `words`. That
/// is the basic frame, and with CONTROL.FPCA set and lazy stacking off, S0 to
/// S15 and FPSCR after it.
struct Frame {
    addr: u32,
    words: [u32; 25],
    len: usize,
}

/// ITSTATE of a stacked xPSR.
fn itstate(xpsr: u32) -> u8 {
    (xpsr >> 25 & 3 | (xpsr >> 10 & 0x3F) << 2) as u8
}

/// What an exception return does after it leaves the handler.
enum Return {
    /// Go straight to the handler of this exception.
    Chain(Target),
    /// Unstack the registers from here.
    Unstack(u32),
    /// The return fails an integrity check: raise an INVPC UsageFault, with
    /// the frame left on the stack.
    Invalid(&'static str),
}

/// The slow part of a step: what [`Cpu::begin`] could not finish.
impl<Io> Cx<Cpu, Io> {
    pub(super) async fn finish(self) -> Finished {
        let slow = self.with(|cpu, _| cpu.slow.take().expect("begin left something to finish"));
        let cycles = match slow {
            Slow::Exception(target) => {
                let pc = self.with(|cpu, _| {
                    cpu.at = cpu.pc;
                    cpu.pc
                });
                self.exception_take(target, pc).await?
            }
            Slow::Fetch => {
                let result = self.fetched().await;
                self.complete(result).await?
            }
            Slow::Finish(result) => self.complete(result).await?,
        };
        self.with(|cpu, _| cpu.now += u64::from(cycles));
        Ok(cycles)
    }

    /// Fetch the instruction, waiting where the bus leaves a halfword to
    /// whoever runs the core, and run it.
    async fn fetched(&self) -> Exec {
        let (op, op2) = fetch::slowly(self).await?;
        self.with(|cpu, bus| cpu.execute(bus, op, op2))
    }

    /// Do the access that an instruction left, if it left one, and deal
    /// with its outcome: an exception return, a fault, an SVC, or just its
    /// cycles.
    async fn complete(&self, result: Exec) -> Finished {
        let access = self.with(|cpu, _| cpu.access.take());
        let result = match (result, access) {
            (Ok(cycles) | Err(Trap::Restart(cycles)), Some(access)) => {
                match memory::perform(self, access).await {
                    Ok(()) => self.with(|cpu, _| cpu.check_loaded_sp()).map(|()| cycles),
                    Err(trap) => Err(trap),
                }
            }
            (result, _) => result,
        };
        let result = match (result, self.with(|cpu, _| cpu.transition.take())) {
            (Ok(_), Some(Transition::ExceptionReturn(exc_return))) => {
                return self.exception_return(exc_return).await;
            }
            (Ok(cycles), Some(Transition::FunctionReturn)) => self.function_return(cycles).await,
            (Ok(cycles), Some(Transition::Call(target))) => {
                self.non_secure_call(target).await.map(|()| cycles)
            }
            (result, _) => result,
        };
        match result {
            Ok(cycles) | Err(Trap::Restart(cycles)) => Ok(cycles),
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::RaiseIn { secure, fault, why }) => {
                let (target, at) = self
                    .with(|cpu, _| cpu.fault_handler_in(fault, secure, why).map(|t| (t, cpu.at)))?;
                self.exception_take(target, at).await
            }
            Err(Trap::Raise(fault, why)) => {
                let (target, at) =
                    self.with(|cpu, _| cpu.fault_handler(fault, why).map(|t| (t, cpu.at)))?;
                self.exception_take(target, at).await
            }
            Err(Trap::Svc) => {
                let (target, pc) =
                    self.with(|cpu, _| cpu.supervisor_call().map(|t| (t, cpu.pc)))?;
                self.exception_take(target, pc).await
            }
            Err(Trap::Take(target)) => {
                let at = self.with(|cpu, _| cpu.at);
                self.exception_take(target, at).await
            }
        }
    }

    /// Stack the registers, and enter the handler for exception `target`
    /// (DDI 0553B.z section E2.1.119, ExceptionEntry()). `return_address` is
    /// where the interrupted code carries on.
    async fn exception_take(&self, target: Target, return_address: u32) -> Finished {
        self.with(|cpu, _| cpu.target_check(target))?;
        let Frame { addr, words, len } = self.with(|cpu, _| cpu.exception_frame(return_address))?;
        let target = match self.with(|cpu, _| cpu.frame_fault(addr, len as u32))? {
            Some((fault, why)) => {
                self.with(|cpu, _| cpu.fault_on_entry(target, addr, fault, why))?
            }
            None => {
                for (i, &word) in (0..).zip(&words[..len]) {
                    self.write(addr + 4 * i, Size::Word, word, 1 + i).await?;
                }
                self.with(|cpu, _| cpu.stacked(addr, addr));
                target
            }
        };
        self.handler_enter(target).await?;
        Ok(if len > 8 { cycles::FP_ENTRY } else { cycles::ENTRY })
    }

    /// Switch to Handler mode and branch to the vector (section E2.1.122,
    /// ExceptionTaken()). The registers are already stacked, and LR is the
    /// EXC_RETURN value.
    async fn handler_enter(&self, target: Target) -> Result<(), ComponentFault> {
        self.with(|cpu, _| cpu.target_check(target))?;
        let vector = self.with(|cpu, _| cpu.activate(target));
        let vector = self.read(vector, Size::Word, 9).await?;
        self.with(|cpu, _| {
            // A vector without bit 0 makes the handler's first instruction
            // raise an INVSTATE UsageFault.
            cpu.thumb = vector & 1 != 0;
            cpu.branch_to(vector);
        });
        Ok(())
    }

    /// Return from the handler being run to what it interrupted, or go
    /// straight to the next handler if one is waiting (section E2.1.121,
    /// ExceptionReturn()).
    async fn exception_return(&self, exc_return: u32) -> Finished {
        let (fault, why) = match self.with(|cpu, _| cpu.handler_leave(exc_return))? {
            Return::Chain(next) => {
                self.with(|cpu, _| cpu.lr = exc_return);
                self.handler_enter(next).await?;
                return Ok(cycles::TAIL_CHAIN);
            }
            Return::Unstack(frame) => match self.unstack(frame, exc_return).await? {
                Ok(cycles) => return Ok(cycles),
                Err(failed) => failed,
            },
            Return::Invalid(why) => (Fault::InvalidPc, why),
        };
        // The frame stays on the stack, and the fault's handler is entered "as
        // if it were a tail-chain" (section E2.1.196,
        // HandleExceptionTransitions()).
        let target = self.with(|cpu, _| {
            let target = cpu.fault_handler(fault, why)?;
            cpu.lr = exc_return;
            Ok::<_, ComponentFault>(target)
        })?;
        self.handler_enter(target).await?;
        Ok(cycles::TAIL_CHAIN)
    }

    /// Unstack the registers from `frame`, and carry on with them (section
    /// E2.1.330, PopStack()). Returns the cycles, or the fault that this raises
    /// instead and why.
    async fn unstack(
        &self,
        frame: u32,
        exc_return: u32,
    ) -> Result<Result<Cycles, (Fault, &'static str)>, ComponentFault> {
        const DENIED: &str = "an exception return from a stack that is not permitted";
        if let Some(fault) = self.with(|cpu, _| cpu.unstack_check(frame, 8, exc_return))? {
            return Ok(Err((fault, DENIED)));
        }
        let mut words = [0; 8];
        for (i, word) in (0..).zip(&mut words) {
            *word = self.read(frame + 4 * i, Size::Word, 1 + i).await?;
        }
        if let Some(why) = self.with(|cpu, _| cpu.check_unstack(words, exc_return))? {
            return Ok(Err((Fault::InvalidPc, why)));
        }
        // S0 to S15 and FPSCR, unless their lazy save never happened.
        let mut fp = None;
        if self.with(|cpu, _| cpu.fp_to_unstack(exc_return))? {
            let frame = frame + FRAME_SIZE;
            if let Some(fault) = self.with(|cpu, _| cpu.unstack_check(frame, 17, exc_return))? {
                return Ok(Err((fault, DENIED)));
            }
            let mut state = [0; 17];
            for (i, word) in (0..).zip(&mut state) {
                *word = self.read(frame + 4 * i, Size::Word, 9 + i).await?;
            }
            fp = Some(state);
        }
        self.with(|cpu, _| cpu.unstacked(words, fp, exc_return))?;
        Ok(Ok(if fp.is_some() { cycles::FP_RETURN } else { cycles::RETURN }))
    }
}

impl Cpu {
    // ---- entry ----

    /// What exception entry stacks, and where (DDI 0553B.z section E2.1.335,
    /// PushStack()).
    fn exception_frame(&self, return_address: u32) -> Result<Frame, ComponentFault> {
        let sp = self.sp();
        // With CONTROL.FPCA set, the frame has room for the floating-point
        // state.
        let size = if self.fpca { EXTENDED_FRAME_SIZE } else { FRAME_SIZE };
        // The frame is aligned to 8 bytes. SPREALIGN, bit 9 of the stacked
        // xPSR, says whether that took a word of padding.
        let padded = sp & 4 != 0;
        let [r0, r1, r2, r3, ..] = self.r;
        let xpsr = self.xpsr() | u32::from(padded) << 9 | if self.sfpa { SFPA } else { 0 };
        let mut words = [0; 25];
        words[..8].copy_from_slice(&[r0, r1, r2, r3, self.r[12], self.lr, return_address, xpsr]);
        let addr = sp.wrapping_sub(size) & !4;
        // Only software that writes CONTROL gets here with a lazy save
        // outstanding. Without the extension that is no fault.
        if self.fpca && self.scs.lspact(self.is_secure()) && self.config.security.is_present() {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception entry with CONTROL.FPCA and FPCCR.LSPACT set, which raises an \
                       LSERR SecureFault",
            });
        }
        // With lazy stacking, the state is saved later, if anything uses the
        // FPU.
        if !self.fpca || self.scs.lspen() {
            return Ok(Frame { addr, words, len: 8 });
        }
        self.fp_context_check(self.privileged(), self.is_secure())?;
        words[8..24].copy_from_slice(&self.s[..16]);
        words[24] = self.fpscr;
        Ok(Frame { addr, words, len: 25 })
    }

    /// The registers are stacked at `frame`: point the stack at `sp`, which
    /// is where they are unless the stack limit forbade that, and set LR to
    /// the EXC_RETURN value that returns to the interrupted code.
    fn stacked(&mut self, frame: u32, sp: u32) {
        if self.fpca && self.scs.lspen() {
            let addr = frame.wrapping_add(FRAME_SIZE);
            let priority = self.scs.execution_priority(self.masks());
            let (privileged, thread) = (self.privileged(), self.ipsr == 0);
            let violates = self.below_limit(addr);
            self.scs.fpccr_update(addr, violates, privileged, thread, priority);
        }
        self.set_sp(sp);
        let frame_type = if self.fpca { exc_return::STANDARD_FRAME } else { 0 };
        self.lr = (exc_return::FIXED & !frame_type)
            | self.exc_return_state()
            | if self.ipsr == 0 { exc_return::THREAD } else { 0 }
            | if self.spsel { exc_return::SPSEL } else { 0 };
    }

    /// Why the `words` words of a frame at `addr` cannot be stacked, if they
    /// cannot: the frame goes below the stack limit (section B3.21, R_ZLZG), or
    /// the MPU does not permit it.
    fn frame_fault(
        &self,
        addr: u32,
        words: u32,
    ) -> Result<Option<(Fault, &'static str)>, ComponentFault> {
        if self.below_limit(addr) {
            return Ok(Some((Fault::StackOverflow, BELOW_LIMIT)));
        }
        let (secure, privileged) = (self.is_secure(), self.privileged());
        let fault = self.frame_check(Fault::Stacking, addr, words, privileged, secure)?;
        Ok(fault.map(|fault| (fault, "an exception entry to a stack that is not permitted")))
    }

    /// `frame`, that of an entry to the handler of exception `original`, raises
    /// `fault`, for the reason `why`.
    ///
    /// Nothing is stacked, and SP goes to the frame, or to the stack limit if
    /// the frame is below it: the architecture leaves it open whether what is
    /// above the limit would be stacked. The more urgent of the two exceptions
    /// is taken now, and the other left pending (section E2.1.103,
    /// DerivedLateArrival()). Returns that one.
    fn fault_on_entry(
        &mut self,
        original: Target,
        frame: u32,
        fault: Fault,
        why: &'static str,
    ) -> Result<Target, ComponentFault> {
        // Whether it escalates depends on the priority before the entry.
        let derived = self.fault_handler(fault, why)?;
        let sp = match fault {
            Fault::StackOverflow if self.uses_psp() => self.psplim,
            Fault::StackOverflow => self.msplim,
            _ => frame,
        };
        self.stacked(frame, sp);
        self.scs.set_pending(original);
        self.scs.set_pending(derived);
        let urgency = |&target: &Target| self.scs.urgency(target);
        Ok([original, derived].into_iter().min_by_key(urgency).expect("there are two"))
    }

    /// Switch to Handler mode for exception `target` (section E2.1.16,
    /// ActivateException()). Returns the address of its vector.
    fn activate(&mut self, target: Target) -> u32 {
        let Target { number, secure } = target;
        self.exclusive = None;
        self.ipsr = number;
        self.spsel = false;
        self.fpca = false;
        self.sfpa = false;
        self.itstate = ItState::default();
        // "Zero if the exception being [taken] does not target the Secure
        // state" (section B3.20, R_MRDS).
        if self.config.security.is_present() && !secure {
            self.r[..4].fill(0);
            self.r[12] = 0;
            self.apsr = 0;
        }
        self.scs.nvic.activate(number);
        self.event = true;
        self.sleep = None;
        self.scs.vtor(secure).wrapping_add(4 * number)
    }

    // ---- return ----

    /// The first part of an exception return: check `exc_return`, and leave
    /// the handler (DDI 0553B.z sections E2.1.420, ValidateExceptionReturn(),
    /// and E2.1.121).
    ///
    /// Unlike in ARMv7-M, a return to Thread mode may leave other
    /// exceptions active.
    fn handler_leave(&mut self, exc_return: u32) -> Result<Return, ComponentFault> {
        self.return_check(exc_return)?;
        let expected = exc_return::FIXED | self.exc_return_state();
        if (exc_return ^ expected) & exc_return::CHECKED != 0 {
            return Err(self.unpredictable_fault(
                "an EXC_RETURN with a bit of [23:7] clear or bit 1 set, or without the Security \
                 Extension with bit 5 clear, or bit 6 or 0 set",
            ));
        }
        if exc_return & exc_return::STANDARD_FRAME == 0 && !self.config.fpu {
            return Err(self.unpredictable_fault("an EXC_RETURN with bit 4 clear without an FPU"));
        }
        let inactive = !self.scs.is_active(self.scs.target(self.ipsr, self.is_secure()));
        self.spsel = exc_return & exc_return::SPSEL != 0;
        self.deactivate();
        if inactive {
            if self.clears_fp_on_failed_return(exc_return) {
                self.s[..16].fill(0);
                self.fpscr = 0;
            }
            return Ok(Return::Invalid("an exception return from an inactive handler"));
        }
        // "clear the scratch floating-point values left in the Floating-point
        // context".
        if self.scs.clronret() && self.fpca {
            // Only software that writes CONTROL.FPCA gets here with the
            // registers still holding another context's state.
            if self.scs.lspact(self.is_secure()) {
                return Err(ComponentFault::Unsupported {
                    pc: self.at,
                    what: "an exception return with FPCCR.CLRONRET, FPCCR.LSPACT and CONTROL.FPCA \
                           set",
                });
            }
            self.s[..16].fill(0);
            self.fpscr = 0;
        }
        // A line still high makes its interrupt pending again as the
        // handler returns.
        self.event |= self.scs.nvic.latch();
        if let Some(next) = self.scs.to_take(self.masks()) {
            return Ok(Return::Chain(next));
        }
        let frame =
            if exc_return & exc_return::THREAD != 0 && self.spsel { self.psp } else { self.msp };
        if !frame.is_multiple_of(8) {
            return Err(self.unpredictable_fault("an exception return with SP not a multiple of 8"));
        }
        Ok(Return::Unstack(frame))
    }

    /// The handler's exception is no longer active.
    ///
    /// At a negative priority that is HardFault or NMI whatever IPSR says,
    /// and FAULTMASK stays as it is (section E2.1.91, DeActivate()).
    fn deactivate(&mut self) {
        match self.scs.raw_execution_priority() {
            -1 | -3 => self.scs.nvic.deactivate(exception::HARD_FAULT),
            -2 => self.scs.nvic.deactivate(exception::NMI),
            _ => {
                self.scs.nvic.deactivate(self.ipsr);
                self.faultmask = false;
            }
        }
    }

    /// The fault of unstacking `words` words from `addr`, as the code returned
    /// to, if that is not permitted.
    fn unstack_check(
        &self,
        addr: u32,
        words: u32,
        exc_return: u32,
    ) -> Result<Option<Fault>, ComponentFault> {
        let privileged = exc_return & exc_return::THREAD == 0 || !self.npriv;
        self.frame_check(Fault::Unstacking, addr, words, privileged, self.is_secure())
    }

    /// Whether a return can carry on with the registers unstacked, `words`
    /// (section E2.1.330, PopStack()): why it raises an INVPC UsageFault, if
    /// it does.
    fn check_unstack(
        &self,
        words: [u32; 8],
        exc_return: u32,
    ) -> Result<Option<&'static str>, ComponentFault> {
        let xpsr = words[7];
        let ipsr = xpsr & 0x1FF;
        let thread = exc_return & exc_return::THREAD != 0;
        if thread != (ipsr == 0) {
            return Ok(Some("an exception return whose stacked IPSR does not match EXC_RETURN"));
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

    /// Whether an exception return is to unstack the floating-point state:
    /// not if its lazy save never happened, as then it is still in the
    /// registers.
    pub(super) fn fp_to_unstack(&self, exc_return: u32) -> Result<bool, ComponentFault> {
        if exc_return & exc_return::STANDARD_FRAME != 0 || self.scs.lspact(self.is_secure()) {
            return Ok(false);
        }
        let privileged = exc_return & exc_return::THREAD == 0 || !self.npriv;
        self.fp_context_check(privileged, self.is_secure())?;
        Ok(true)
    }

    /// The last part of an exception return: carry on with the registers
    /// unstacked, `words`, and the floating-point state if `fp`.
    fn unstacked(
        &mut self,
        words: [u32; 8],
        fp: Option<[u32; 17]>,
        exc_return: u32,
    ) -> Result<(), ComponentFault> {
        let [r0, r1, r2, r3, r12, lr, pc, xpsr] = words;
        let extended = exc_return & exc_return::STANDARD_FRAME == 0;
        match fp {
            Some(state) => {
                self.s[..16].copy_from_slice(&state[..16]);
                self.fpscr = state[16];
            }
            None if extended => self.scs.lspact_clear(self.is_secure()),
            None => {}
        }
        self.fpca = extended;
        self.sfpa = self.is_secure() && words[7] & SFPA != 0;
        self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
        self.r[12] = r12;
        self.lr = lr;
        self.branch_to(pc);
        self.apsr = xpsr & if self.config.dsp { NZCVQ | dsp::GE } else { NZCVQ };
        self.thumb = xpsr >> 24 & 1 != 0;
        self.itstate = ItState(itstate(xpsr));
        self.ipsr = xpsr & 0x1FF;
        // SPREALIGN: take back the word of padding.
        let size = if extended { EXTENDED_FRAME_SIZE } else { FRAME_SIZE };
        self.set_sp(self.sp().wrapping_add(size) | (xpsr >> 9 & 1) << 2);
        self.exclusive = None;
        self.event = true;
        if self.ipsr == 0 && self.scs.sleep_on_exit() && self.scs.active_count() == 0 {
            self.go_to_sleep(Sleep::Interrupt)?;
        }
        Ok(())
    }

    /// Whether `number` is Thread mode's or that of an exception the core
    /// has.
    pub(super) fn has_exception(&self, number: u32) -> bool {
        match number {
            exception::SECURE_FAULT => self.scs.both.is_some(),
            // The reserved ones.
            8..=10 | 13 => false,
            _ => number < exception::IRQ0 + self.config.irq_count,
        }
    }

    // ---- faults and SVC ----

    /// The exception that handles `fault` (DDI 0553B.z section E2.1.78,
    /// CreateException()). Stops the run where that is a HardFault that
    /// cannot be taken.
    fn fault_handler(&mut self, fault: Fault, why: &'static str) -> Result<Target, ComponentFault> {
        self.fault_handler_in(fault, self.is_secure(), why)
    }

    /// As [`Cpu::fault_handler`], for a fault of the Secure state or of the
    /// Non-secure one.
    pub(super) fn fault_handler_in(
        &mut self,
        fault: Fault,
        secure: bool,
        why: &'static str,
    ) -> Result<Target, ComponentFault> {
        let target = self.scs.raise(fault, secure, self.masks());
        if target.number == exception::HARD_FAULT {
            self.can_take_hard_fault(target, why)?;
        }
        Ok(target)
    }

    /// The exception that an SVC raises: SVCall, or HardFault where that
    /// cannot preempt what runs now.
    fn supervisor_call(&mut self) -> Result<Target, ComponentFault> {
        let secure = self.is_secure();
        let target = self.scs.target(exception::SVCALL, secure);
        if self.scs.group_priority(target) < self.scs.execution_priority(self.masks()) {
            return Ok(target);
        }
        let target = self.scs.escalate(secure);
        self.can_take_hard_fault(target, "SVC where its priority cannot preempt")?;
        Ok(target)
    }

    /// Whether `target`, a HardFault for the instruction at `self.at`, can be
    /// taken. If not, the run stops.
    fn can_take_hard_fault(&self, target: Target, why: &'static str) -> Result<(), ComponentFault> {
        if self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why });
        }
        // Where the HardFault is not more urgent than what runs, as in its own
        // handler, NMI's or with FAULTMASK set, no handler can run: lockup
        // (section B3.33).
        if self.scs.execution_priority(self.masks()) <= self.scs.group_priority(target) {
            return Err(ComponentFault::Lockup { pc: self.at, why });
        }
        Ok(())
    }

    /// The priority masks, as the System Control Space takes them.
    pub(in crate::v8m) fn masks(&self) -> StateMasks {
        let other = &self.other;
        StateMasks {
            own: Masks { primask: self.primask, basepri: self.basepri, faultmask: self.faultmask },
            other: Masks {
                primask: other.primask,
                basepri: other.basepri,
                faultmask: other.faultmask,
            },
        }
    }

    /// Whether FAULTMASK can be `set`, or cleared. It cannot be set at a
    /// priority of -1 or less, where it is left as it is (sections C2.4.43 and
    /// C2.4.126).
    pub(super) fn faultmask_permits(&self, set: bool) -> bool {
        !set || self.scs.execution_priority(self.masks()) > -1
    }

    /// Whether the exception `target` is taken to the state that the core is
    /// in.
    // TODO: exceptions of the other state.
    fn target_check(&self, target: Target) -> Result<(), ComponentFault> {
        if target.secure == self.is_secure() {
            return Ok(());
        }
        Err(ComponentFault::Unsupported {
            pc: self.at,
            what: "an exception that the other Security state handles",
        })
    }

    /// Set or clear FAULTMASK, as CPS and MSR do once they find the core
    /// privileged.
    pub(super) fn faultmask_set(&mut self, set: bool) {
        if self.faultmask_permits(set) {
            self.faultmask = set;
        }
    }

    // ---- interrupts and sleep ----

    /// Set the interrupt request lines from the chip: bit n of word i for
    /// IRQ 64i + n, and at [`NMI_LINE`](crate::nvic::NMI_LINE) the NMI's. A
    /// line that is high keeps its interrupt pending.
    pub fn irq_lines_set(&mut self, lines: &[u64]) {
        self.event |= self.scs.nvic.lines_set(lines);
    }

    /// Set the event register, as an event from outside the core does.
    pub fn event_receive(&mut self) {
        self.event = true;
    }

    /// Whether WFI or WFE has stopped the core.
    pub fn sleeping(&self) -> bool {
        self.sleep.is_some()
    }

    /// The next cycle at which the core itself will have something to do
    /// while it sleeps: SysTick reaching zero.
    pub fn next_event(&self) -> Option<u64> {
        self.scs.next_event()
    }

    /// Whether the core would do anything at the current cycle: take an
    /// exception, or wake up. Changes nothing the program can see.
    pub fn has_work(&mut self) -> bool {
        self.scs.sync(self.now);
        self.event |= self.scs.nvic.latch();
        match self.sleep {
            None => self.scs.to_take(self.masks()).is_some(),
            Some(_) => self.wakes(),
        }
    }

    /// Whether something wakes the sleeping core. WFI ignores PRIMASK, and
    /// WFE wakes on an event too.
    pub(super) fn wakes(&self) -> bool {
        match self.sleep {
            None => true,
            Some(Sleep::Interrupt) => {
                let mut masks = self.masks();
                (masks.own.primask, masks.other.primask) = (false, false);
                self.scs.to_take(masks).is_some()
            }
            Some(Sleep::Event) => self.event || self.scs.to_take(self.masks()).is_some(),
        }
    }

    /// Sleep, deeply if SCR.SLEEPDEEP selects that. It is a fault if the
    /// chip does not model it. WFI, WFE and sleep-on-exit all come here.
    pub(super) fn go_to_sleep(&mut self, sleep: Sleep) -> Result<(), ComponentFault> {
        if self.scs.sleep_deep {
            if !self.config.deep_sleep {
                return Err(UNMODELLED);
            }
            self.deep_sleep = Some(DeepSleep::Entering(DEEP_SLEEP));
        }
        self.sleep = Some(sleep);
        Ok(())
    }

    /// The fault for UNPREDICTABLE behaviour of the instruction at
    /// `self.at`, outside an instruction's own checks.
    pub(super) fn unpredictable_fault(&self, what: &'static str) -> ComponentFault {
        ComponentFault::Unpredictable { pc: self.at, what }
    }
}
