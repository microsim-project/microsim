//! Exception entry and return, faults and lockup (DDI 0553B.z chapter B3),
//! without the Security Extension.
//!
//! Exception entry leaves r0 to r3, r12 and APSR UNKNOWN (section E2.1.122,
//! ExceptionTaken()). The model leaves them as they were, as an ARMv7-M core
//! does.

use super::{BELOW_LIMIT, Cpu, Exec, NZCVQ, Sleep, Slow, Trap, cycles};
use crate::faults::Fault;
use crate::nvic::{Masks, exception};
use crate::step::{Cx, Finished};
use crate::thumb2::it::ItState;
use crate::thumb2::{Thumb2, dsp, fetch, memory};
use crate::{ComponentFault, Size, deep_sleep};

/// The bits of an EXC_RETURN value, of those that change without the
/// Security Extension (DDI 0553B.z section D1.2.96).
mod exc_return {
    /// PREFIX, bits \[23:7\], which are RES1, DCRS, and FType, which is set
    /// for a frame without the floating-point state.
    pub const FIXED: u32 = 0xFFFF_FFB0;
    /// The bits that must be as in [`FIXED`]: all but Mode, SPSEL and FType,
    /// and bits \[31:24\], which made it an EXC_RETURN value.
    pub const CHECKED: u32 = 0x00FF_FFE3;
    /// FType.
    pub const STANDARD_FRAME: u32 = 1 << 4;
    /// Mode: returns to Thread mode.
    pub const THREAD: u32 = 1 << 3;
    /// SPSEL: what CONTROL.SPSEL was.
    pub const SPSEL: u32 = 1 << 2;
}

/// The bytes of a frame without the floating-point state.
const FRAME_SIZE: u32 = 0x20;

/// What an exception return does after it leaves the handler.
enum Return {
    /// Go straight to the handler of this exception.
    Chain(u32),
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
            Slow::Exception(number) => {
                let pc = self.with(|cpu, _| {
                    cpu.at = cpu.pc;
                    cpu.pc
                });
                self.take_exception(number, pc).await?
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
            (Ok(cycles), Some(access)) => match memory::perform(self, access).await {
                Ok(()) => self.with(|cpu, _| cpu.check_loaded_sp()).map(|()| cycles),
                Err(trap) => Err(trap),
            },
            (result, _) => result,
        };
        match result {
            Ok(cycles) => match self.with(|cpu, _| cpu.exc_return.take()) {
                Some(exc_return) => self.exception_return(exc_return).await,
                None => Ok(cycles),
            },
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::Raise(fault, why)) => {
                let (number, at) =
                    self.with(|cpu, _| cpu.fault_handler(fault, why).map(|n| (n, cpu.at)))?;
                self.take_exception(number, at).await
            }
            Err(Trap::Svc) => {
                let (number, pc) =
                    self.with(|cpu, _| cpu.supervisor_call().map(|n| (n, cpu.pc)))?;
                self.take_exception(number, pc).await
            }
        }
    }

    /// Stack the registers, and enter the handler for exception `number`
    /// (DDI 0553B.z section E2.1.119, ExceptionEntry()). `return_address` is
    /// where the interrupted code carries on.
    async fn take_exception(&self, number: u32, return_address: u32) -> Finished {
        let (frame, words) = self.with(|cpu, _| cpu.exception_frame(return_address))?;
        let number = if self.with(|cpu, _| cpu.below_limit(frame)) {
            self.with(|cpu, _| cpu.overflow_on_entry(number))?
        } else {
            for (i, word) in (0..).zip(words) {
                self.write(frame + 4 * i, Size::Word, word, 1 + i).await?;
            }
            self.with(|cpu, _| cpu.stacked(frame));
            number
        };
        self.enter_handler(number).await?;
        Ok(cycles::ENTRY)
    }

    /// Switch to Handler mode and branch to the vector (section E2.1.122,
    /// ExceptionTaken()). The registers are already stacked, and LR is the
    /// EXC_RETURN value.
    async fn enter_handler(&self, number: u32) -> Result<(), ComponentFault> {
        let vector = self.with(|cpu, _| cpu.activate(number));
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
        let why = match self.with(|cpu, _| cpu.leave_handler(exc_return))? {
            Return::Chain(next) => {
                self.with(|cpu, _| cpu.lr = exc_return);
                self.enter_handler(next).await?;
                return Ok(cycles::TAIL_CHAIN);
            }
            Return::Unstack(frame) => {
                let mut words = [0; 8];
                for (i, word) in (0..).zip(&mut words) {
                    *word = self.read(frame + 4 * i, Size::Word, 1 + i).await?;
                }
                match self.with(|cpu, _| cpu.unstacked(words, exc_return))? {
                    None => return Ok(cycles::RETURN),
                    Some(why) => why,
                }
            }
            Return::Invalid(why) => why,
        };
        // The frame stays on the stack, and the fault's handler is entered "as
        // if it were a tail-chain" (section E2.1.196,
        // HandleExceptionTransitions()).
        let number = self.with(|cpu, _| {
            let number = cpu.fault_handler(Fault::InvalidPc, why)?;
            cpu.lr = exc_return;
            Ok::<_, ComponentFault>(number)
        })?;
        self.enter_handler(number).await?;
        Ok(cycles::TAIL_CHAIN)
    }
}

impl Cpu {
    // ---- entry ----

    /// What exception entry stacks, and where (DDI 0553B.z section E2.1.335,
    /// PushStack()).
    fn exception_frame(&self, return_address: u32) -> Result<(u32, [u32; 8]), ComponentFault> {
        if self.fpca {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception entry with floating-point state to save, which is not \
                       modelled yet",
            });
        }
        let sp = self.sp();
        // The frame is aligned to 8 bytes. SPREALIGN, bit 9 of the stacked
        // xPSR, says whether that took a word of padding.
        let padded = sp & 4 != 0;
        let [r0, r1, r2, r3, ..] = self.r;
        let xpsr = self.xpsr() | u32::from(padded) << 9;
        let words = [r0, r1, r2, r3, self.r[12], self.lr, return_address, xpsr];
        Ok((sp.wrapping_sub(FRAME_SIZE) & !4, words))
    }

    /// The registers are stacked at `frame`: point the stack at them, and
    /// set LR to the EXC_RETURN value that returns to the interrupted code.
    fn stacked(&mut self, frame: u32) {
        self.set_sp(frame);
        self.lr = exc_return::FIXED
            | if self.ipsr == 0 { exc_return::THREAD } else { 0 }
            | if self.spsel { exc_return::SPSEL } else { 0 };
    }

    /// The frame of an entry to the handler of exception `original` would go
    /// below the stack limit (section B3.21, R_ZLZG).
    ///
    /// SP goes to the limit, and nothing is stacked: the architecture leaves
    /// it open whether what is above the limit would be. That raises an STKOF
    /// UsageFault. The more urgent of the two exceptions is taken now, and
    /// the other left pending (section E2.1.103, DerivedLateArrival()).
    /// Returns its number.
    fn overflow_on_entry(&mut self, original: u32) -> Result<u32, ComponentFault> {
        // Whether it escalates depends on the priority before the entry.
        let derived = self.fault_handler(Fault::StackOverflow, BELOW_LIMIT)?;
        self.stacked(if self.uses_psp() { self.psplim } else { self.msplim });
        let nvic = &mut self.scs.nvic;
        nvic.set_pending(original);
        nvic.set_pending(derived);
        let urgency = |&number: &u32| (nvic.priority(number), number);
        Ok([original, derived].into_iter().min_by_key(urgency).expect("there are two"))
    }

    /// Switch to Handler mode for exception `number` (section E2.1.16,
    /// ActivateException()). Returns the address of its vector.
    fn activate(&mut self, number: u32) -> u32 {
        self.exclusive = None;
        self.ipsr = number;
        self.spsel = false;
        self.itstate = ItState::default();
        self.scs.nvic.activate(number);
        self.event = true;
        self.sleep = None;
        self.scs.vtor.wrapping_add(4 * number)
    }

    // ---- return ----

    /// The first part of an exception return: check `exc_return`, and leave
    /// the handler (DDI 0553B.z sections E2.1.420, ValidateExceptionReturn(),
    /// and E2.1.121).
    ///
    /// Unlike in ARMv7-M, a return to Thread mode may leave other
    /// exceptions active.
    fn leave_handler(&mut self, exc_return: u32) -> Result<Return, ComponentFault> {
        if exc_return & exc_return::CHECKED != exc_return::FIXED & exc_return::CHECKED {
            return Err(self.unpredictable_fault(
                "an EXC_RETURN with a bit of [23:7] or bit 5 clear, or bit 6, 1 or 0 set",
            ));
        }
        if exc_return & exc_return::STANDARD_FRAME == 0 {
            if !self.config.fpu {
                return Err(
                    self.unpredictable_fault("an EXC_RETURN with bit 4 clear without an FPU")
                );
            }
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception return with floating-point state to restore, which is not \
                       modelled yet",
            });
        }
        let inactive = !self.scs.nvic.is_active(self.ipsr);
        self.spsel = exc_return & exc_return::SPSEL != 0;
        self.deactivate();
        if inactive {
            return Ok(Return::Invalid("an exception return from an inactive handler"));
        }
        // A line still high makes its interrupt pending again as the
        // handler returns.
        self.event |= self.scs.nvic.latch();
        if let Some(next) = self.scs.nvic.to_take(self.masks()) {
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
        match self.scs.nvic.execution_priority(Masks::default()) {
            -1 => self.scs.nvic.deactivate(exception::HARD_FAULT),
            -2 => self.scs.nvic.deactivate(exception::NMI),
            _ => {
                self.scs.nvic.deactivate(self.ipsr);
                self.faultmask = false;
            }
        }
    }

    /// The last part of an exception return: carry on with the registers
    /// unstacked, `words` (section E2.1.330, PopStack()). Returns why the
    /// return raises an INVPC UsageFault, if it does.
    fn unstacked(
        &mut self,
        words: [u32; 8],
        exc_return: u32,
    ) -> Result<Option<&'static str>, ComponentFault> {
        let [r0, r1, r2, r3, r12, lr, pc, xpsr] = words;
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
        let itstate = (xpsr >> 25 & 3 | (xpsr >> 10 & 0x3F) << 2) as u8;
        // ICI bits, as an interrupted LDM or STM leaves them, read as IT bits
        // with IT[3:0] clear and IT[7:4] not. The model never interrupts LDM or
        // STM, so only a frame that software made has them.
        if itstate & 0xF == 0 && itstate != 0 {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception return to an interrupted LDM or STM",
            });
        }
        self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
        self.r[12] = r12;
        self.lr = lr;
        self.branch_to(pc);
        self.apsr = xpsr & if self.config.dsp { NZCVQ | dsp::GE } else { NZCVQ };
        self.thumb = xpsr >> 24 & 1 != 0;
        self.itstate = ItState(itstate);
        self.ipsr = ipsr;
        // SPREALIGN: take back the word of padding.
        self.set_sp(self.sp().wrapping_add(FRAME_SIZE) | (xpsr >> 9 & 1) << 2);
        self.exclusive = None;
        self.event = true;
        if thread && self.scs.sleep_on_exit && self.scs.nvic.active_count() == 0 {
            self.go_to_sleep(Sleep::Interrupt)?;
        }
        Ok(None)
    }

    /// Whether `number` is Thread mode's or that of an exception the core
    /// has.
    fn has_exception(&self, number: u32) -> bool {
        match number {
            // SecureFault, and the reserved ones.
            7..=10 | 13 => false,
            _ => number < exception::IRQ0 + self.config.irq_count,
        }
    }

    // ---- faults and SVC ----

    /// The exception that handles `fault` (DDI 0553B.z section E2.1.78,
    /// CreateException()). Stops the run where that is a HardFault that
    /// cannot be taken.
    fn fault_handler(&mut self, fault: Fault, why: &'static str) -> Result<u32, ComponentFault> {
        let number = self.scs.raise(fault, self.masks());
        if number == exception::HARD_FAULT {
            self.can_take_hard_fault(why)?;
        }
        Ok(number)
    }

    /// The exception that an SVC raises: SVCall, or HardFault where that
    /// cannot preempt what runs now.
    fn supervisor_call(&mut self) -> Result<u32, ComponentFault> {
        let masks = self.masks();
        let nvic = &self.scs.nvic;
        if nvic.group_priority(exception::SVCALL) < nvic.execution_priority(masks) {
            return Ok(exception::SVCALL);
        }
        self.can_take_hard_fault("SVC where its priority cannot preempt")?;
        Ok(self.scs.escalate())
    }

    /// Whether a HardFault for the instruction at `self.at` can be taken.
    /// If not, the run stops.
    fn can_take_hard_fault(&self, why: &'static str) -> Result<(), ComponentFault> {
        if self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why });
        }
        // At priority -1 or higher, in the HardFault or NMI handler or with
        // FAULTMASK set, no handler can run: lockup (section B3.33).
        if self.scs.nvic.execution_priority(self.masks()) <= -1 {
            return Err(ComponentFault::Lockup { pc: self.at, why });
        }
        Ok(())
    }

    /// The priority masks, as the System Control Space takes them.
    pub(crate) fn masks(&self) -> Masks {
        Masks { primask: self.primask, basepri: self.basepri, faultmask: self.faultmask }
    }

    /// Set or clear FAULTMASK, as CPS and MSR do once they find the core
    /// privileged. It cannot be set at priority -1 or -2, where it is left
    /// as it is (sections C2.4.43 and C2.4.126).
    pub(super) fn set_faultmask(&mut self, set: bool) {
        if !set || self.scs.nvic.execution_priority(self.masks()) > -1 {
            self.faultmask = set;
        }
    }

    // ---- interrupts and sleep ----

    /// Set the interrupt request lines from the chip: bit n of word i for
    /// IRQ 64i + n. A line that is high keeps its interrupt pending.
    pub fn set_irq_lines(&mut self, lines: &[u64]) {
        self.event |= self.scs.nvic.set_lines(lines);
    }

    /// Set the event register, as an event from outside the core does.
    pub fn receive_event(&mut self) {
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
            None => self.scs.nvic.to_take(self.masks()).is_some(),
            Some(_) => self.wakes(),
        }
    }

    /// Whether something wakes the sleeping core. WFI ignores PRIMASK, and
    /// WFE wakes on an event too.
    pub(super) fn wakes(&self) -> bool {
        match self.sleep {
            None => true,
            Some(Sleep::Interrupt) => {
                self.scs.nvic.to_take(Masks { primask: false, ..self.masks() }).is_some()
            }
            Some(Sleep::Event) => self.event || self.scs.nvic.to_take(self.masks()).is_some(),
        }
    }

    /// Sleep, deeply if SCR.SLEEPDEEP selects that. It is a fault if the
    /// chip does not model it. WFI, WFE and sleep-on-exit all come here.
    pub(super) fn go_to_sleep(&mut self, sleep: Sleep) -> Result<(), ComponentFault> {
        if self.scs.sleep_deep {
            if !self.config.deep_sleep {
                return Err(deep_sleep::UNMODELLED);
            }
            self.deep_sleep = Some(deep_sleep::DeepSleep::Entering);
        }
        self.sleep = Some(sleep);
        Ok(())
    }

    /// The fault for UNPREDICTABLE behaviour of the instruction at
    /// `self.at`, outside an instruction's own checks.
    fn unpredictable_fault(&self, what: &'static str) -> ComponentFault {
        ComponentFault::Unpredictable { pc: self.at, what }
    }
}
