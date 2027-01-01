//! Exception entry (DDI 0553B.z chapter B3): what is stacked, and the faults
//! that this raises, which the architecture calls derived exceptions.
//!
//! Entry to Secure state leaves r0 to r3, r12 and APSR UNKNOWN (section
//! E2.1.122, ExceptionTaken()), as does a core without the Security Extension.
//! The model leaves them as they were, as an ARMv7-M core does. Entry to
//! Non-secure state clears them, and r4 to r11 too if it is from Secure code,
//! once they are stacked.

use super::exceptions::{Derived, SFPA, exc_return};
use super::{BELOW_LIMIT, Cpu, FPU, Fault, Target, cycles};
use crate::step::{Cx, Finished};
use crate::thumb2::Thumb2;
use crate::thumb2::it::ItState;
use crate::{ComponentFault, Rights};

/// The bytes of a frame without the floating-point state, of what S0 to S15 and
/// FPSCR add, and of what S16 to S31 add to those.
pub(super) const FRAME_SIZE: u32 = 0x20;
pub(super) const FP_SIZE: u32 = 0x48;
pub(super) const FP_CALLEE_SIZE: u32 = 0x40;
/// The bytes of the frame of r4 to r11, which Secure code gets below its other
/// one when a Non-secure handler interrupts it.
pub(super) const CALLEE_SIZE: u32 = 0x28;

/// The words of the floating-point state in memory: S0 to S15, FPSCR, a
/// reserved one, and S16 to S31 if they are treated as Secure.
pub(super) const FP_WORDS: usize = 34;
/// The reserved one, VPR with MVE.
pub(super) const FP_RESERVED: usize = 17;

/// The integrity signature of the frame of r4 to r11, but for bit 0, which is
/// EXC_RETURN.FType (section E2.1.334, PushCalleeStack()).
pub(super) const SIGNATURE: u32 = 0xFEFA_125A;

/// What exception entry stacks at `addr`: the first `len` of `words`. That is
/// the basic frame, and with CONTROL.FPCA set and lazy stacking off, the
/// floating-point state after it.
struct Frame {
    addr: u32,
    words: [u32; 8 + FP_WORDS],
    len: usize,
    /// The floating-point state is left to a lazy save.
    lazy: bool,
    /// The fault of the floating-point state, which is then not stacked. It
    /// replaces a fault of the stack.
    raises: Option<Derived>,
    /// As `raises`, if CPACR is why. A fault of the stack replaces it.
    no_access: Option<Derived>,
}

impl<Io> Cx<Cpu, Io> {
    /// Stack the registers, and enter the handler for exception `target`
    /// (DDI 0553B.z section E2.1.119, ExceptionEntry()). `return_address` is
    /// where the interrupted code carries on.
    pub(super) async fn exception_take(&self, target: Target, return_address: u32) -> Finished {
        let frame = self.with(|cpu, _| cpu.exception_frame(return_address))?;
        let denied =
            self.with(|cpu, _| cpu.stacking_fault(frame.addr, frame.len as u32, cpu.ipsr == 0))?;
        if denied.is_none() {
            let words = (0..).zip(&frame.words[..frame.len]);
            let code = self.with(|cpu, _| cpu.own_rights(false));
            for (i, &word) in words.filter(|&(i, _)| i != 8 + FP_RESERVED as u32) {
                self.word_write(frame.addr + 4 * i, word, code, 1 + i).await?;
            }
        }
        let (target, failed) = self.with(|cpu, _| {
            let derived = cpu.stacked(&frame, denied);
            let target = match derived {
                Some(derived) => cpu.derived_arrives(target, derived)?,
                None => target,
            };
            Ok::<_, ComponentFault>((target, derived.is_some()))
        })?;
        let more = self.handler_enter(target, false, failed).await?;
        Ok(more + if frame.len > 8 { cycles::FP_ENTRY } else { cycles::ENTRY })
    }

    /// Switch to Handler mode and branch to the vector (section E2.1.122,
    /// ExceptionTaken()). The registers are stacked already, but for r4 to r11,
    /// and LR is the EXC_RETURN value so far. Returns the cycles that r4 to r11
    /// add.
    ///
    /// It is `chained` if it follows another handler or a failed entry, whose
    /// frame it takes over. A fault of stacking r4 to r11 is lost if an entry
    /// has `failed` before.
    pub(super) async fn handler_enter(
        &self,
        mut target: Target,
        mut chained: bool,
        failed: bool,
    ) -> Finished {
        // The vector is read before the entry or the tail-chain ends.
        let vector_cycle = if chained { cycles::TAIL_CHAIN - 1 } else { 9 };
        let mut cycles = 0;
        loop {
            let mut derived = None;
            if let Some(frame) = self.with(|cpu, _| cpu.callee_frame(target, chained)) {
                derived = self.with(|cpu, _| cpu.callee_frame_fault(frame))?;
                if derived.is_none() {
                    let words = self.with(|cpu, _| cpu.callee_words());
                    let code = self.with(|cpu, _| {
                        let thread = cpu.lr & exc_return::THREAD != 0;
                        Rights { secure: true, privileged: cpu.privileged_as(true, thread) }
                    });
                    for (i, word) in words {
                        self.word_write(frame + 4 * i, word, code, 1 + i).await?;
                    }
                    cycles += cycles::CALLEE;
                }
                self.with(|cpu, _| cpu.callee_stacked(frame, derived));
                if failed && let Some(derived) = derived.take() {
                    self.with(|cpu, _| cpu.scs.fault_record(derived.fault, derived.secure));
                }
            }
            self.with(|cpu, _| cpu.handler_prepare(target, chained));
            let Some(derived) = derived.or_else(|| self.with(|cpu, _| cpu.vector_fault(target)))
            else {
                break;
            };
            target = self.with(|cpu, _| cpu.derived_arrives(target, derived))?;
            chained = true;
        }
        let vector = self.with(|cpu, _| cpu.activate(target));
        // As the handler, whose state the core is in.
        let handler = self.with(|cpu, _| cpu.own_rights(false));
        let vector = self.word_read(vector, handler, vector_cycle + cycles).await?;
        self.with(|cpu, _| {
            // A vector without bit 0 makes the handler's first instruction
            // raise an INVSTATE UsageFault.
            cpu.thumb = vector & 1 != 0;
            cpu.branch_to(vector);
        });
        Ok(cycles)
    }
}

impl Cpu {
    /// What exception entry stacks, and where (section E2.1.335, PushStack()).
    fn exception_frame(&self, return_address: u32) -> Result<Frame, ComponentFault> {
        let (sp, secure) = (self.sp(), self.is_secure());
        let denied = !secure && !self.scs.nsacr_permits(FPU);
        // With CONTROL.FPCA set, the frame has room for the floating-point
        // state. "In the case where a NOCP usage fault is generated,
        // floating-point stack space is not allocated."
        let fp_size = match self.fpca && !denied {
            true if self.fp_treats_all_as_secure(secure) => FP_SIZE + FP_CALLEE_SIZE,
            true => FP_SIZE,
            false => 0,
        };
        // The frame is aligned to 8 bytes. SPREALIGN, bit 9 of the stacked
        // xPSR, says whether that took a word of padding.
        let padded = sp & 4 != 0;
        let [r0, r1, r2, r3, ..] = self.r;
        let xpsr = self.xpsr() | u32::from(padded) << 9 | if self.sfpa { SFPA } else { 0 };
        let mut words = [0; 8 + FP_WORDS];
        words[..8].copy_from_slice(&[r0, r1, r2, r3, self.r[12], self.lr, return_address, xpsr]);
        let addr = sp.wrapping_sub(FRAME_SIZE + fp_size) & !4;
        let mut frame = Frame { addr, words, len: 8, lazy: false, raises: None, no_access: None };
        if !self.fpca {
            return Ok(frame);
        }
        // Only software that writes CONTROL gets here with a lazy save
        // outstanding. Without the extension that is no fault.
        if self.config.security.is_present() && self.scs.lspact(self.scs.fp_is_secure()) {
            let why = "an exception entry with CONTROL.FPCA and FPCCR.LSPACT set";
            frame.raises = Some(self.lazy_state_error(why)?);
        } else if self.scs.lspen() && !denied {
            // The state is saved later, if anything uses the FPU.
            frame.lazy = true;
        } else {
            let why = "an exception entry that is denied the floating-point state";
            let fault = self.fp_context_fault(self.privileged(), secure, why)?;
            if denied {
                frame.raises = fault;
            } else if fault.is_some() {
                frame.no_access = fault;
            } else {
                let (state, len) = self.fp_words(secure);
                frame.words[8..].copy_from_slice(&state);
                frame.len += len;
            }
        }
        Ok(frame)
    }

    /// Why the `words` words of a frame at `addr` cannot be stacked, if they
    /// cannot: the frame goes below the stack limit (section B3.21, R_ZLZG), or
    /// the MPU does not permit it. The stack is that of Thread mode or of
    /// Handler mode, in the state that the core is in.
    fn stacking_fault(
        &self,
        addr: u32,
        words: u32,
        thread: bool,
    ) -> Result<Option<Derived>, ComponentFault> {
        let secure = self.is_secure();
        if self.limit_violated(addr, self.splim_in(secure, thread), secure) {
            return Ok(Some(Derived { fault: Fault::StackOverflow, secure, why: BELOW_LIMIT }));
        }
        let privileged = self.privileged_as(secure, thread);
        let fault = self.frame_check(Fault::Stacking, addr, words, privileged, secure)?;
        let why = "an exception entry to a stack that is not permitted";
        Ok(fault.map(|fault| Derived { fault, secure, why }))
    }

    /// `frame` is stacked, unless that is `denied`: point the stack at it, and
    /// set LR to the EXC_RETURN value that returns to the interrupted code, as
    /// far as it is known before the handler's state. Returns the fault that
    /// this raises.
    ///
    /// If it is denied, nothing is stacked, and SP goes to the frame, or to the
    /// stack limit if the frame is below it: the architecture leaves it open
    /// whether what is above the limit would be stacked. "It is
    /// IMPLEMENTATION_DEFINED whether to drop the earlier MemFault" if the
    /// floating-point state raises a fault too, and here only its status bit is
    /// left.
    fn stacked(&mut self, frame: &Frame, denied: Option<Derived>) -> Option<Derived> {
        let secure = self.is_secure();
        if frame.lazy {
            let addr = frame.addr.wrapping_add(FRAME_SIZE);
            let priority = self.scs.execution_priority(self.masks());
            let (privileged, thread) = (self.privileged(), self.ipsr == 0);
            let violates = self.below_limit(addr);
            self.scs.fpccr_update(addr, violates, privileged, thread, priority);
        } else if frame.len > 8 && secure {
            // Even if it is lost, as the handler may be a Non-secure one.
            self.fp_registers_clear(secure);
        }
        self.set_sp(self.sp_of_frame(frame.addr, denied, secure, self.ipsr == 0));
        self.lr = exc_return::PREFIX
            | exc_return::DCRS
            | if secure { exc_return::S } else { 0 }
            | if self.fpca { 0 } else { exc_return::STANDARD_FRAME }
            | if self.ipsr == 0 { exc_return::THREAD } else { 0 };
        if let (Some(_), Some(denied)) = (frame.raises, denied) {
            self.scs.fault_record(denied.fault, denied.secure);
        }
        frame.raises.or(denied).or(frame.no_access)
    }

    /// Where SP goes for a frame at `addr`: there, unless the stack limit is
    /// why it is `denied`.
    fn sp_of_frame(&self, addr: u32, denied: Option<Derived>, secure: bool, thread: bool) -> u32 {
        match denied {
            Some(Derived { fault: Fault::StackOverflow, .. }) => self.splim_in(secure, thread),
            _ => addr,
        }
    }

    /// Entry to the handler of exception `original` raises `derived`.
    ///
    /// The more urgent of the two exceptions is taken now, and the other left
    /// pending (section E2.1.103, DerivedLateArrival()). Returns that one.
    ///
    /// The fault of a vector is "terminal", as the other exception cannot be
    /// taken. It is also always the more urgent, as it is the Secure HardFault
    /// that prevents a Non-secure exception.
    fn derived_arrives(
        &mut self,
        original: Target,
        derived: Derived,
    ) -> Result<Target, ComponentFault> {
        let Derived { fault, secure, why } = derived;
        // Whether it escalates depends on the priority before the entry.
        let target = self.fault_handler_in(fault, secure, why)?;
        self.scs.set_pending(original);
        self.scs.set_pending(target);
        let urgency = |&target: &Target| self.scs.urgency(target);
        Ok([original, target].into_iter().min_by_key(urgency).expect("there are two"))
    }

    /// Where r4 to r11 are to be stacked before the handler of `target` is
    /// entered: if it is Non-secure and interrupts Secure code, unless they are
    /// on the stack already.
    fn callee_frame(&self, target: Target, chained: bool) -> Option<u32> {
        let has = |bits| self.lr & bits == bits;
        let stacked = !has(exc_return::DCRS) || chained && !has(exc_return::ES);
        (!target.secure && has(exc_return::S) && !stacked)
            .then(|| self.sp_in(true, has(exc_return::THREAD)).wrapping_sub(CALLEE_SIZE))
    }

    /// Why r4 to r11 cannot be stacked at `frame`, if they cannot. The core is
    /// still in Secure state then.
    fn callee_frame_fault(&self, frame: u32) -> Result<Option<Derived>, ComponentFault> {
        let thread = self.lr & exc_return::THREAD != 0;
        self.stacking_fault(frame, CALLEE_SIZE / 4, thread)
    }

    /// What is stacked with r4 to r11, each with its place in words (section
    /// E2.1.334, PushCalleeStack()).
    fn callee_words(&self) -> [(u32, u32); 9] {
        let signature = SIGNATURE | u32::from(self.lr & exc_return::STANDARD_FRAME != 0);
        std::array::from_fn(|i| match i {
            0 => (0, signature),
            _ => (1 + i as u32, self.r[3 + i]),
        })
    }

    /// r4 to r11 are stacked at `frame`, unless that is `denied`.
    fn callee_stacked(&mut self, frame: u32, denied: Option<Derived>) {
        let thread = self.lr & exc_return::THREAD != 0;
        let sp = self.sp_of_frame(frame, denied, true, thread);
        self.set_sp_in(true, thread, sp);
    }

    /// Complete the EXC_RETURN value in LR for the handler of `target`, and
    /// clear the registers that it may not see (section E2.1.122).
    fn handler_prepare(&mut self, target: Target, chained: bool) {
        let mut value = self.lr;
        let from_secure = value & exc_return::S != 0;
        if !target.secure {
            value |= exc_return::DCRS;
        } else if from_secure && chained && value & exc_return::ES == 0 {
            // r4 to r11 are on the stack already.
            value &= !exc_return::DCRS;
        }
        value &= !(exc_return::SPSEL | exc_return::ES);
        if self.spsel_in(target.secure) {
            value |= exc_return::SPSEL;
        }
        if target.secure {
            value |= exc_return::ES;
        }
        self.lr = value;
        if self.config.security.is_present() && !target.secure {
            self.r[..4].fill(0);
            self.r[12] = 0;
            self.apsr = 0;
            if from_secure {
                self.r[4..12].fill(0);
            }
        }
    }

    /// The fault of reading the vector of `target`, for a Non-secure exception
    /// whose vector is in Secure memory: "because this fault is caused by an
    /// SAU or IDAU violation it always targets the Secure state" (section
    /// E2.1.419, ValidateAddress()).
    fn vector_fault(&self, target: Target) -> Option<Derived> {
        let addr = self.vector_address(target);
        let found = self.scs.attribution(addr, target.secure)?;
        (!target.secure && !found.non_secure).then_some(Derived {
            fault: Fault::VectorTable,
            secure: true,
            why: "a Non-secure exception whose vector is in Secure memory",
        })
    }

    fn vector_address(&self, target: Target) -> u32 {
        self.scs.vtor(target.secure).wrapping_add(4 * target.number)
    }

    /// Switch to Handler mode for exception `target`, in its Security state
    /// (section E2.1.16, ActivateException()). Returns the address of its
    /// vector.
    fn activate(&mut self, target: Target) -> u32 {
        if target.secure != self.is_secure() {
            self.security_state_change();
        }
        self.exclusive = None;
        self.ipsr = target.number;
        self.spsel = false;
        self.fpca = false;
        self.sfpa = false;
        self.itstate = ItState::default();
        self.scs.nvic.activate(target.number);
        self.event = true;
        self.sleep = None;
        self.vector_address(target)
    }
}
