//! The Cortex-M0+ core: ARMv6-M, the Thumb instruction set, and its
//! exception model.
//!
//! Instruction semantics follow the ARMv6-M Architecture Reference Manual
//! (DDI 0419E). Cycle counts follow the Cortex-M0+ Technical Reference
//! Manual (DDI 0484C), which has no wait states. [`Config::wait_states`] adds
//! those of the chip's bus to loads and stores.
//!
//! What the architecture calls UNPREDICTABLE is a fault here, not a guess.
//! What it turns into a HardFault (an unaligned access, an undefined
//! instruction, a branch without the Thumb bit) runs the HardFault handler,
//! unless the core is configured to stop instead.
//
// TODO: measure on hardware: in which cycle of a multi-cycle instruction
// each data access happens. The model puts the access of a 2-cycle load or
// store in its second cycle, and the n-th access of LDM, STM, PUSH and POP
// in cycle n.
//
// TODO: late arrival. A more urgent interrupt that becomes pending while
// the core stacks for another one should get the vector instead. The
// model decides at the instruction boundary, so the more urgent interrupt
// preempts the other's handler before its first instruction instead: the
// same handlers in the same order, but one more stack frame and more
// cycles.

use std::convert::Infallible;

use super::{Answer, Bus, ComponentFault, Size, all};
pub use crate::Cycles;
pub use crate::alu::flag;
use crate::alu::{add_with_carry, sign_extend};
use crate::deep_sleep::{self, DeepSleep};
use crate::mcu::Pause;
use crate::scs::{self, Scs, exception};
use crate::step::{self, Cx, Finished, Slowly, Stepping, Waiting};

/// From the last instruction boundary to the first instruction of the
/// handler. Cortex-M0+ TRM, with no wait states.
const ENTRY_CYCLES: Cycles = 15;
/// The cycles of its entry that are over once the store that requested an
/// exception is, in NVIC_ISPR or ICSR.
///
/// On an RP2040 B1 the handler of an interrupt set pending in NVIC_ISPR starts
/// a cycle earlier than `ENTRY_CYCLES` after the store. The model takes a store
/// to ICSR to do the same.
const STORE_OVERLAP: Cycles = 1;
/// The instruction that returns from an exception, including unstacking.
// TODO: measure on hardware. 13 is from Microchip's SAM D21 documentation,
// not from ARM; so is 6 for tail-chaining.
const RETURN_CYCLES: Cycles = 13;
/// From the returning instruction to the first instruction of the next
/// handler, when the core goes straight there.
const TAIL_CHAIN_CYCLES: Cycles = 6;

/// Options a chip vendor chooses when it builds a Cortex-M0+, and how the
/// emulator should treat it.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Cycles for MULS: 1 with the fast multiplier, 32 with the small one.
    pub multiply_cycles: Cycles,
    /// External interrupts, at most 32.
    pub irq_count: u32,
    /// Implemented bits of each priority: 2 on the Cortex-M0+.
    pub priority_bits: u32,
    /// Whether VTOR exists. Without it, the vector table is at 0.
    pub vtor: bool,
    pub cpuid: u32,
    /// SysTick's reference clock, as a divider of the core clock. `None`
    /// if the chip has none, so SysTick always counts the core clock.
    pub systick_divider: Option<u32>,
    /// What SYST_CALIB reads as.
    pub systick_calib: u32,
    /// Stop the run with [`ComponentFault::HardFault`] instead of running the
    /// HardFault handler. For machines without a vector table, and for
    /// finding the cause of a HardFault.
    pub stop_on_hard_fault: bool,
    /// Whether the chip around the core models deep sleep, which stops the
    /// core's clock: see [`crate::deep_sleep`]. Without it, going into deep
    /// sleep is a fault, as it has to be on a core with no chip around it.
    pub deep_sleep: bool,
    /// Whether the chip treats sleep that is not deep as deep sleep, so that
    /// its peripherals hear of both, and keeps SysTick's clock in both: see
    /// [`crate::deep_sleep`]. It needs `deep_sleep`.
    pub sleeps_alike: bool,
    /// The first and the last address of the single-cycle I/O port, if the
    /// core has it: a load or store there takes one cycle and not two, and
    /// the core cannot run code from there.
    pub io_port: Option<(u32, u32)>,
    /// How many wait states the chip's bus gives a data access to an address,
    /// and whether it is a write. The access happens after them, and its
    /// instruction takes as many cycles more. Without it there are none.
    ///
    /// The accesses of LDM, STM, PUSH and POP have those of the first address
    /// each.
    pub wait_states: Option<fn(addr: u32, write: bool) -> Cycles>,
    /// The cycles from what wakes the core to its next instruction, if it takes
    /// no exception. One that it takes starts as if the core were awake.
    pub wake_cycles: Cycles,
}

impl Config {
    /// A Cortex-M0+ r0p1 with every option at its most common setting:
    /// the fast multiplier, 32 interrupts, VTOR, no SysTick reference
    /// clock.
    pub fn cortex_m0plus() -> Config {
        Config {
            multiply_cycles: 1,
            irq_count: 32,
            priority_bits: 2,
            vtor: true,
            cpuid: 0x410C_C601,
            systick_divider: None,
            // NOREF: no reference clock. SKEW: no exact 10 ms value.
            systick_calib: 0xC000_0000,
            stop_on_hard_fault: false,
            deep_sleep: false,
            sleeps_alike: false,
            io_port: None,
            wait_states: None,
            wake_cycles: 0,
        }
    }
}

/// System registers for MRS and MSR.
mod sysm {
    pub const APSR: u32 = 0;
    pub const IAPSR: u32 = 1;
    pub const EAPSR: u32 = 2;
    pub const XPSR: u32 = 3;
    pub const IPSR: u32 = 5;
    pub const EPSR: u32 = 6;
    pub const IEPSR: u32 = 7;
    pub const MSP: u32 = 8;
    pub const PSP: u32 = 9;
    pub const PRIMASK: u32 = 16;
    pub const CONTROL: u32 = 20;
}

/// Register numbers with a special meaning.
const SP: usize = 13;
const LR: usize = 14;
const PC: usize = 15;

/// The private peripheral bus: the core's own address range, which the
/// chip's bus never sees.
const PPB_FIRST: u32 = 0xE000_0000;
const PPB_LAST: u32 = 0xE00F_FFFF;

/// Why an instruction did not finish normally.
#[derive(Clone, Debug)]
enum Trap {
    /// Stop the run.
    Fault(ComponentFault),
    /// The architecture raises a HardFault.
    HardFault(&'static str),
    /// SVC: a supervisor call.
    Svc,
}

impl From<ComponentFault> for Trap {
    fn from(fault: ComponentFault) -> Trap {
        Trap::Fault(fault)
    }
}

type Exec = Result<Cycles, Trap>;

/// How the core sleeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sleep {
    /// WFI, or sleep-on-exit: until an exception would preempt, with
    /// PRIMASK ignored.
    Interrupt,
    /// WFE: until an event, or an exception that preempts.
    Event,
}

#[derive(Debug)]
pub struct Cpu {
    /// r0 to r12.
    pub r: [u32; 13],
    pub lr: u32,
    /// The address of the next instruction.
    pub pc: u32,
    msp: u32,
    psp: u32,
    /// The condition flags, in bits 31 to 28; everything else is zero.
    pub apsr: u32,
    /// The number of the exception being handled; 0 in Thread mode.
    pub ipsr: u32,
    /// EPSR.T: clear after a branch to an address without bit 0, which
    /// makes the next instruction raise a HardFault.
    thumb: bool,
    pub primask: bool,
    /// CONTROL.SPSEL: Thread mode uses the process stack.
    spsel: bool,
    /// CONTROL.nPRIV: Thread mode is unprivileged.
    npriv: bool,
    sleep: Option<Sleep>,
    /// Where the core stands in deep sleep, if it sleeps that way.
    pub(crate) deep_sleep: Option<DeepSleep>,
    /// The event register of WFE and SEV.
    event: bool,
    /// An interrupt became pending with SEVONPEND while the core slept in WFE,
    /// which ends that.
    pend_event: bool,
    /// The exceptions that the last store to NVIC_ISPR or ICSR made pending, a
    /// bit for each, and the cycle it was over: see [`STORE_OVERLAP`].
    requested: (u64, u64),
    /// SEV was executed since the chip last asked: its other core is to get the
    /// event too.
    pub(crate) event_sent: bool,
    /// The access before which the instruction in progress lets the chip's
    /// other core go first.
    pub(crate) paused: Option<Pause>,
    /// AIRCR.SYSRESETREQ was written: the chip is to be asked for a reset
    /// after the instruction. A reset clears it, as the bit (DDI 0419E
    /// table B3-8).
    pub(crate) reset_requested: bool,
    /// The System Control Space: NVIC, SysTick, System Control Block.
    pub scs: Scs,
    pub(crate) config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// An instruction branched to an EXC_RETURN value.
    exc_return: Option<u32>,
    /// The instruction being executed, or the exception being taken, branched.
    branched: bool,
    /// What is left of the memory access of the instruction being
    /// executed, starting with one the bus could not do at once: the only
    /// part of an instruction that may suspend.
    access: Option<Access>,
    /// What the slow part of a step has to do, when [`Cpu::begin`] could
    /// not finish it.
    slow: Option<Slow>,
    /// The slow part of a step, while it waits for an access.
    waiting: Option<Waiting>,
    /// Tells the slow parts of different cores' steps apart. See [`Cx`].
    id: u64,
}

impl Stepping for Cpu {
    fn id(&self) -> u64 {
        self.id
    }

    fn waiting(&mut self) -> &mut Option<Waiting> {
        &mut self.waiting
    }
}

/// Whether `op` is the first halfword of a 32-bit instruction.
fn wide(op: u16) -> bool {
    op >> 11 >= 0b11101
}

/// The memory access of an instruction, or what is left of it.
#[derive(Clone, Copy, Debug)]
enum Access {
    /// LDR and its byte and halfword forms, sign-extended from `sign` bits
    /// if given.
    Load {
        reg: usize,
        addr: u32,
        size: Size,
        sign: Option<u32>,
    },
    Store {
        addr: u32,
        size: Size,
        value: u32,
    },
    /// LDM, STM, PUSH and POP: the registers in `list`, as words from
    /// `addr` up, the first in cycle `cycle` and each after `waits` wait
    /// states. A POP into the PC branches.
    /// As words are moved, they leave `list`.
    Multiple {
        load: bool,
        list: u32,
        addr: u32,
        cycle: Cycles,
        waits: Cycles,
        then: Then,
    },
}

/// What a [`Access::Multiple`] does once its words are moved.
#[derive(Clone, Copy, Debug)]
enum Then {
    Nothing,
    SetReg(usize, u32),
    SetSp(u32),
}

/// What is left of a step that [`Cpu::begin`] could not finish.
#[derive(Clone, Debug)]
enum Slow {
    /// Take this exception.
    Exception(u32),
    /// The bus left the instruction's fetch to whoever runs the core:
    /// fetch it and run it.
    Fetch,
    /// The instruction ran, with this result: do its access, if it left
    /// one, and deal with its outcome.
    Finish(Exec),
}

/// What an exception return does after it leaves the handler.
enum Return {
    /// Go straight to the handler of this exception.
    Chain(u32),
    /// Unstack the registers from `frame`.
    Unstack { frame: u32, to_handler: bool, use_psp: bool },
}

/// The slow part of a step: what [`Cpu::begin`] could not finish.
impl<Io> Cx<Cpu, Io> {
    /// The slow part of a step: what [`Cpu::begin`] left.
    async fn finish(self) -> Finished {
        let slow = self.with(|cpu, _| cpu.slow.take().expect("begin left something to finish"));
        let cycles = match slow {
            Slow::Exception(number) => {
                let pc = self.with(|cpu, _| {
                    (cpu.at, cpu.branched) = (cpu.pc, false);
                    cpu.pc
                });
                let over = self.with(|cpu, _| cpu.overlap(number));
                self.exception_take(number, pc).await?;
                ENTRY_CYCLES - over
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

    /// Do the access that an instruction left, if it left one, and deal
    /// with its outcome.
    async fn complete(&self, result: Exec) -> Result<Cycles, ComponentFault> {
        let access = self.with(|cpu, _| cpu.access.take());
        let result = match (result, access) {
            (Ok(cycles), Some(access)) => self.perform(access).await.map(|()| cycles),
            (result, _) => result,
        };
        self.outcome(result).await
    }

    /// Fetch the instruction, waiting where the bus leaves a halfword to
    /// whoever runs the core, and run it.
    async fn fetched(&self) -> Exec {
        let at = self.with(|cpu, _| cpu.at);
        let op = self.fetch(at).await?;
        let op2 = match wide(op) {
            true => Some(self.fetch(at.wrapping_add(2)).await?),
            false => None,
        };
        self.with(|cpu, bus| cpu.execute(bus, op, op2))
    }

    /// Do what is left of an instruction's memory access, waiting where
    /// the bus leaves a word to whoever runs the core.
    async fn perform(&self, mut access: Access) -> Result<(), Trap> {
        loop {
            let value = match self.with(|cpu, bus| cpu.attempt(bus, &access))? {
                Answer::Now(value) => value,
                Answer::Io(io) => self.ask(io).await?,
            };
            match self.with(|cpu, _| cpu.completed(access, value)) {
                Some(rest) => access = rest,
                None => return Ok(()),
            }
        }
    }

    /// What an instruction's result comes to: an exception return, a
    /// HardFault, an SVC, or just its cycles.
    async fn outcome(&self, result: Exec) -> Result<Cycles, ComponentFault> {
        match result {
            Ok(cycles) => match self.with(|cpu, _| cpu.exc_return.take()) {
                Some(exc_return) => self.exception_return(exc_return, cycles).await,
                None => Ok(cycles),
            },
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::HardFault(why)) => self.hard_fault(why).await,
            Err(Trap::Svc) => {
                // SVC must preempt at once; if it cannot, it escalates.
                // TODO: check which return address an escalated SVC
                // stacks. The model uses the SVC's own address, as for
                // other faults.
                let (preempts, pc) = self.with(|cpu, _| (cpu.svc_preempts(), cpu.pc));
                if preempts {
                    self.exception_take(exception::SVCALL, pc).await?;
                    Ok(ENTRY_CYCLES)
                } else {
                    self.hard_fault("SVC where its priority cannot preempt").await
                }
            }
        }
    }

    /// Stack the registers, and enter the handler for exception `number`.
    /// `return_address` is where the interrupted code carries on.
    async fn exception_take(&self, number: u32, return_address: u32) -> Result<(), ComponentFault> {
        let (frame, words) = self.with(|cpu, _| cpu.exception_frame(return_address));
        self.with(|_, bus| bus.run_note(frame, words.len() as u32, true));
        for (i, word) in words.into_iter().enumerate() {
            self.write(frame + 4 * i as u32, Size::Word, word, 1 + i as Cycles).await?;
        }
        self.with(|cpu, _| cpu.stacked(frame));
        self.handler_enter(number, 9).await
    }

    /// Switch to Handler mode and branch to the vector, which is read in cycle
    /// `cycle`. The registers are already stacked.
    async fn handler_enter(&self, number: u32, cycle: Cycles) -> Result<(), ComponentFault> {
        let vector = self.with(|cpu, _| cpu.activate(number));
        self.with(|_, bus| bus.run_note(vector, 1, false));
        let vector = self.read(vector, Size::Word, cycle).await?;
        self.with(|cpu, _| cpu.vectored(vector));
        Ok(())
    }

    /// Return from the handler being run to what it interrupted, or go
    /// straight to the next handler if one is waiting. The instruction that
    /// returns takes `cycles` by itself.
    async fn exception_return(
        &self,
        exc_return: u32,
        cycles: Cycles,
    ) -> Result<Cycles, ComponentFault> {
        match self.with(|cpu, _| cpu.handler_leave(exc_return))? {
            Return::Chain(next) => {
                // The vector is read in the last cycle, and not before a POP
                // has read its last word, which is 3 cycles before its end.
                let vector = (TAIL_CHAIN_CYCLES - 1).max(cycles.saturating_sub(3));
                self.handler_enter(next, vector).await?;
                Ok(vector + 1)
            }
            Return::Unstack { frame, to_handler, use_psp } => {
                let mut words = [0; 8];
                self.with(|_, bus| bus.run_note(frame, words.len() as u32, false));
                for (i, word) in words.iter_mut().enumerate() {
                    *word = self.read(frame + 4 * i as u32, Size::Word, 1 + i as Cycles).await?;
                }
                self.with(|cpu, _| cpu.unstacked(words, frame, to_handler, use_psp))
            }
        }
    }

    /// Raise a HardFault for the instruction at `self.at`, or stop.
    async fn hard_fault(&self, why: &'static str) -> Result<Cycles, ComponentFault> {
        let at = self.with(|cpu, _| cpu.can_take_hard_fault(why).map(|()| cpu.at))?;
        self.exception_take(exception::HARD_FAULT, at).await?;
        Ok(ENTRY_CYCLES)
    }
}

impl Cpu {
    /// A core whose registers are all zero. On hardware, everything but
    /// the stack pointer, PC and the special registers is unknown at reset.
    pub fn new(config: Config) -> Cpu {
        Cpu {
            r: [0; 13],
            lr: 0,
            pc: 0,
            msp: 0,
            psp: 0,
            apsr: 0,
            ipsr: 0,
            thumb: true,
            primask: false,
            spsel: false,
            npriv: false,
            sleep: None,
            deep_sleep: None,
            event: false,
            pend_event: false,
            requested: (0, 0),
            event_sent: false,
            paused: None,
            reset_requested: false,
            scs: Scs::new(config),
            config,
            now: 0,
            at: 0,
            exc_return: None,
            branched: false,
            access: None,
            slow: None,
            waiting: None,
            id: step::next_id(),
        }
    }

    /// Reset: take the main stack pointer and the entry point from the
    /// vector table at address 0.
    pub fn reset(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<(), ComponentFault> {
        let (now, id) = (self.now, self.id);
        *self = Cpu { now, id, ..Cpu::new(self.config) };
        // SysTick starts out disabled, counting from here.
        self.scs.sync(now);
        let read =
            |bus: &mut dyn Bus<Io = Infallible>, addr| match bus.read(addr, Size::Word, &all, 0)? {
                Answer::Now(value) => Ok(value),
                Answer::Io(never) => match never {},
            };
        self.msp = read(bus, 0)? & !3;
        let entry = read(bus, 4)?;
        // Without bit 0, the first instruction raises a HardFault.
        self.thumb = entry & 1 != 0;
        self.pc = entry & !1;
        Ok(())
    }

    /// Cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    // ---- registers ----

    /// The stack pointer in use.
    pub fn sp(&self) -> u32 {
        if self.uses_psp() { self.psp } else { self.msp }
    }

    pub fn msp(&self) -> u32 {
        self.msp
    }

    pub fn psp(&self) -> u32 {
        self.psp
    }

    /// CONTROL: bit 0 nPRIV, bit 1 SPSEL.
    pub fn control(&self) -> u32 {
        u32::from(self.npriv) | u32::from(self.spsel) << 1
    }

    /// xPSR as it is stacked: the flags, the exception number and the T
    /// bit.
    pub fn xpsr(&self) -> u32 {
        self.apsr | self.ipsr | u32::from(self.thumb) << 24
    }

    fn uses_psp(&self) -> bool {
        self.spsel && self.ipsr == 0
    }

    pub(crate) fn set_sp(&mut self, value: u32) {
        // The low two bits of SP are always zero on ARMv6-M.
        if self.uses_psp() {
            self.psp = value & !3;
        } else {
            self.msp = value & !3;
        }
    }

    fn privileged(&self) -> bool {
        self.ipsr != 0 || !self.npriv
    }

    /// A register as an instruction reads it: PC reads as the address of
    /// the instruction plus 4.
    pub fn reg(&self, n: usize) -> u32 {
        match n {
            0..=12 => self.r[n],
            SP => self.sp(),
            LR => self.lr,
            _ => self.at.wrapping_add(4),
        }
    }

    /// Write r0 to r14. PC is written by the branch functions.
    fn reg_set(&mut self, n: usize, value: u32) {
        match n {
            0..=12 => self.r[n] = value,
            SP => self.set_sp(value),
            LR => self.lr = value,
            _ => unreachable!("PC is written by branches"),
        }
    }

    pub fn flag(&self, bit: u32) -> bool {
        self.apsr >> bit & 1 != 0
    }

    fn flag_set(&mut self, bit: u32, value: bool) {
        self.apsr = (self.apsr & !(1 << bit)) | u32::from(value) << bit;
    }

    fn set_nz(&mut self, result: u32) {
        self.flag_set(flag::N, result >> 31 != 0);
        self.flag_set(flag::Z, result == 0);
    }

    fn nzcv_set(&mut self, result: u32, carry: bool, overflow: bool) {
        self.set_nz(result);
        self.flag_set(flag::C, carry);
        self.flag_set(flag::V, overflow);
    }

    fn condition(&self, cond: u32) -> bool {
        crate::alu::condition(self.apsr, cond)
    }

    // ---- branches ----

    fn branch_to(&mut self, addr: u32) {
        self.pc = addr & !1;
        self.branched = true;
    }

    /// The halfwords of the last instruction, and where it branched to, if it
    /// did.
    pub(crate) fn went_on(&self) -> (u8, Option<u32>) {
        // Of the 32-bit instructions only BL branches, and leaves the address
        // after it in LR.
        let after = self.at.wrapping_add(4);
        let long = if self.branched { self.lr == after | 1 } else { self.pc == after };
        let halves = if long { 2 } else { 1 };
        (halves, self.branched.then_some(self.pc))
    }

    /// BX, BLX and POP into PC. In Handler mode, an address starting with
    /// 0xF returns from the exception. Bit 0 becomes the T bit: without it
    /// the next instruction raises a HardFault.
    fn bx_write_pc(&mut self, addr: u32) {
        if self.ipsr != 0 && addr >> 28 == 0xF {
            self.exc_return = Some(addr);
            return;
        }
        self.thumb = addr & 1 != 0;
        self.branch_to(addr);
    }

    // ---- memory ----

    fn alignment_check(addr: u32, size: Size) -> Result<(), Trap> {
        if !addr.is_multiple_of(size.bytes()) {
            return Err(Trap::HardFault("an unaligned access"));
        }
        Ok(())
    }

    /// Check an access to the core's own registers. Returns the offset
    /// into the System Control Space.
    fn ppb_access(&self, addr: u32, size: Size) -> Result<u32, Trap> {
        if !self.privileged() {
            return Err(Trap::HardFault("an unprivileged access to the System Control Space"));
        }
        if !(scs::BASE..=scs::LAST).contains(&addr) {
            return Err(ComponentFault::Unmodelled {
                what: "the private peripheral bus outside the System Control Space",
            }
            .into());
        }
        if size != Size::Word {
            return Err(ComponentFault::Unpredictable {
                pc: self.at,
                what: "a byte or halfword access to the System Control Space",
            }
            .into());
        }
        Ok(addr - scs::BASE)
    }

    /// A data read by an instruction: from the core's own registers, or
    /// through the bus.
    fn load<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, B::Io>, Trap> {
        Self::alignment_check(addr, size)?;
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            let offset = self.ppb_access(addr, size)?;
            let value = self.scs.read(offset, self.now + u64::from(cycle), self.ipsr)?;
            return Ok(Answer::Now(value));
        }
        Ok(bus.read(addr, size, &all, cycle)?)
    }

    /// A data write by an instruction: to the core's own registers, or
    /// through the bus.
    fn store<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), B::Io>, Trap> {
        Self::alignment_check(addr, size)?;
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            let offset = self.ppb_access(addr, size)?;
            let requests = self.scs.write(offset, value, self.now + u64::from(cycle), self.at)?;
            self.event |= requests.event;
            if requests.pended != 0 {
                // A store takes two cycles.
                self.requested = (requests.pended, self.now + 2);
            }
            // The instruction completes, and the chip is asked for the reset
            // before the next one.
            //
            // DDI 0419E section B1.5.16: "Setting the SYSRESETREQ bit to 1
            // does not guarantee that the reset takes place immediately."
            self.reset_requested |= requests.reset;
            return Ok(Answer::Now(()));
        }
        Ok(bus.write(addr, size, value, &all, cycle)?)
    }

    // ---- exceptions ----

    /// Where exception entry stacks the registers, and the words it
    /// stacks. `return_address` is where the interrupted code carries on.
    /// ARMv6-M ARM B1.5.6, "Exception entry behavior".
    fn exception_frame(&self, return_address: u32) -> (u32, [u32; 8]) {
        // The frame is 8-byte aligned; bit 9 of the stacked xPSR says
        // whether a padding word was added. B1.5.7.
        let sp = self.sp();
        let padded = sp & 4 != 0;
        let frame = sp.wrapping_sub(0x20) & !7;
        let xpsr = self.xpsr() | u32::from(padded) << 9;
        let words =
            [self.r[0], self.r[1], self.r[2], self.r[3], self.r[12], self.lr, return_address, xpsr];
        (frame, words)
    }

    /// The registers are stacked at `frame`: point SP at them, and set LR
    /// to the EXC_RETURN value that returns to the interrupted code.
    fn stacked(&mut self, frame: u32) {
        self.set_sp(frame);
        self.lr = match (self.ipsr != 0, self.spsel) {
            (true, _) => 0xFFFF_FFF1,
            (false, false) => 0xFFFF_FFF9,
            (false, true) => 0xFFFF_FFFD,
        };
    }

    /// Switch to Handler mode for exception `number`. Returns the address
    /// of its vector, to branch to with [`Cpu::vectored`].
    fn activate(&mut self, number: u32) -> u32 {
        self.ipsr = number;
        self.spsel = false;
        self.scs.activate(number);
        self.event = true;
        self.sleep = None;
        self.scs.vtor.wrapping_add(4 * number)
    }

    /// Branch to the handler at `vector`.
    fn vectored(&mut self, vector: u32) {
        // A vector without bit 0 makes the handler's first instruction
        // raise a HardFault.
        self.thumb = vector & 1 != 0;
        self.branch_to(vector);
    }

    /// The first part of an exception return: check EXC_RETURN, and leave
    /// the handler. Then the next handler runs at once, or the frame is
    /// unstacked. ARMv6-M ARM B1.5.8, "Exception return behavior".
    fn handler_leave(&mut self, exc_return: u32) -> Result<Return, ComponentFault> {
        let (to_handler, use_psp) = match exc_return {
            0xFFFF_FFF1 => (true, false),
            0xFFFF_FFF9 => (false, false),
            0xFFFF_FFFD => (false, true),
            _ => {
                return Err(
                    self.unpredictable_return("an exception return with an invalid EXC_RETURN")
                );
            }
        };
        let returning = self.ipsr;
        let last = self.scs.active_count() == 1;
        if to_handler == last {
            return Err(self.unpredictable_return(
                "an exception return whose EXC_RETURN does not match the active exceptions",
            ));
        }

        // A line still high makes its interrupt pending again as the
        // handler returns.
        self.scs.deactivate(returning);
        let requests = self.scs.latch();
        self.pend_event_note(requests);

        // Tail-chaining: the frame stays on the stack for the next handler.
        if let Some(next) = self.scs.to_take(self.primask) {
            self.lr = exc_return;
            return Ok(Return::Chain(next));
        }
        let frame = if use_psp { self.psp } else { self.msp };
        Ok(Return::Unstack { frame, to_handler, use_psp })
    }

    /// The last part of an exception return: carry on with the registers
    /// unstacked from `frame`.
    fn unstacked(
        &mut self,
        words: [u32; 8],
        frame: u32,
        to_handler: bool,
        use_psp: bool,
    ) -> Result<Cycles, ComponentFault> {
        let [r0, r1, r2, r3, r12, lr, pc, xpsr] = words;
        if pc & 1 != 0 {
            return Err(self.unpredictable_return("an exception return to an odd address"));
        }
        let ipsr = xpsr & 0x3F;
        if to_handler != (ipsr != 0) {
            return Err(self.unpredictable_return(
                "an exception return whose stacked IPSR does not match EXC_RETURN",
            ));
        }
        self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
        self.r[12] = r12;
        self.lr = lr;
        self.branch_to(pc);
        self.apsr = xpsr & 0xF000_0000;
        self.thumb = xpsr >> 24 & 1 != 0;
        self.ipsr = ipsr;
        let top = frame.wrapping_add(0x20 + (xpsr >> 9 & 1) * 4);
        if use_psp {
            self.psp = top;
        } else {
            self.msp = top;
        }
        self.spsel = use_psp;
        self.event = true;
        if !to_handler && self.scs.sleep_on_exit {
            self.go_to_sleep(Sleep::Interrupt)?;
        }
        Ok(RETURN_CYCLES)
    }

    /// Sleep, deeply if SCR.SLEEPDEEP selects that. It is a fault if the
    /// chip does not model it. WFI, WFE and sleep-on-exit all come here.
    fn go_to_sleep(&mut self, sleep: Sleep) -> Result<(), ComponentFault> {
        if self.scs.sleep_deep {
            if !self.config.deep_sleep {
                return Err(deep_sleep::UNMODELLED);
            }
            self.deep_sleep = Some(DeepSleep::Entering(deep_sleep::DEEP_SLEEP));
        } else if self.config.sleeps_alike {
            self.deep_sleep = Some(DeepSleep::Entering(deep_sleep::SLEEP));
        }
        self.sleep = Some(sleep);
        Ok(())
    }

    fn unpredictable_return(&self, what: &'static str) -> ComponentFault {
        ComponentFault::Unpredictable { pc: self.at, what }
    }

    /// Whether a HardFault for the instruction at `self.at` can be taken.
    /// If not, the run stops.
    fn can_take_hard_fault(&self, why: &'static str) -> Result<(), ComponentFault> {
        if self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why });
        }
        // In the HardFault or NMI handler, no handler can run.
        if self.scs.execution_priority(self.primask) <= self.scs.priority(exception::HARD_FAULT) {
            return Err(ComponentFault::Lockup { pc: self.at, why });
        }
        Ok(())
    }

    /// Whether an SVC can preempt what runs now. If not, it escalates.
    fn svc_preempts(&self) -> bool {
        self.scs.priority(exception::SVCALL) < self.scs.execution_priority(self.primask)
    }

    // ---- interrupts and sleep ----

    /// Set the interrupt request lines from the chip, bit n for IRQ n. A
    /// line that is high keeps its interrupt pending.
    pub fn irq_lines_set(&mut self, lines: u32) {
        let requests = self.scs.lines_set(lines);
        self.pend_event_note(requests);
    }

    /// Set the NMI's line from the chip. While it is high, the NMI is pending
    /// whenever it is not active.
    pub fn nmi_line_set(&mut self, line: bool) {
        self.scs.nmi_line_set(line);
    }

    /// An interrupt may have become pending with SEVONPEND: an event for WFE.
    ///
    /// DDI 0419E section B1.5.18: "Any WFE wakeup event [...] sets the Event
    /// Register". On an RP2040 B1 one that ends a WFE does not, and the next
    /// WFE sleeps. After an event from outside, such as the other core's SEV,
    /// the next one does not sleep.
    fn pend_event_note(&mut self, requests: scs::Requests) {
        if requests.event {
            match self.sleep {
                Some(Sleep::Event) => self.pend_event = true,
                _ => self.event = true,
            }
        }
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

    /// Let time pass until `cycle` without executing anything. Only right
    /// while the core sleeps, or goes round a loop that changes nothing
    /// and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// Whether the core would do anything at the current cycle: take an
    /// exception, or wake up. Changes nothing the program can see.
    pub fn has_work(&mut self) -> bool {
        self.scs.sync(self.now);
        let requests = self.scs.latch();
        self.pend_event_note(requests);
        match self.sleep {
            None => self.scs.to_take(self.primask).is_some(),
            Some(Sleep::Interrupt) => self.scs.to_take(false).is_some(),
            Some(Sleep::Event) => {
                self.event || self.pend_event || self.scs.to_take(self.primask).is_some()
            }
        }
    }

    /// The cycles that the entry of exception `number` has saved by now, as the
    /// instruction before requested it.
    fn overlap(&self, number: u32) -> Cycles {
        let (numbers, cycle) = self.requested;
        if cycle == self.now && numbers >> number & 1 != 0 { STORE_OVERLAP } else { 0 }
    }

    // ---- execution ----

    fn unpredictable(&self, what: &'static str) -> Trap {
        Trap::Fault(ComponentFault::Unpredictable { pc: self.at, what })
    }

    /// Run until the next instruction boundary: take an exception, or
    /// execute one instruction. Returns the cycles that took, or 0 if the
    /// core is asleep and nothing wakes it: then let time pass with
    /// [`Cpu::skip_until`].
    pub fn step(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<Cycles, ComponentFault> {
        match self.begin(bus) {
            Some(cycles) => Ok(cycles),
            None => self.finish_at_once(bus),
        }
    }

    /// The slow part of a step, on a bus that never leaves an access to
    /// anyone else. Apart from [`Cpu::step`], so that its future does not
    /// weigh on every step.
    #[cold]
    #[inline(never)]
    fn finish_at_once(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Finished {
        step::finish_at_once(self, bus, Cx::finish)
    }

    /// The slow part of a step that [`Cpu::begin`] could not finish. It
    /// may wait for an access that the bus leaves to whoever runs the
    /// core: then it keeps the step until [`Cpu::resume`].
    pub(crate) fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        step::finish(self, bus, Cx::finish)
    }

    /// Carry on with the step that waits, now that its access came to
    /// `answer`.
    pub(crate) fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u32, ComponentFault>,
    ) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        step::resume(self, bus, answer)
    }

    /// The part of a step that cannot suspend. Most steps finish here,
    /// and return their cycles. `None` if the rest is for [`Cpu::finish`]:
    /// a fetch or an access the bus could not do at once, an exception,
    /// or a fault.
    pub(crate) fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        self.scs.sync(self.now);
        let requests = self.scs.latch();
        self.pend_event_note(requests);
        if self.sleep.is_some() {
            if !self.has_work() {
                return Some(0);
            }
            // An event that woke the core from WFE stays in its register, for
            // the next WFE.
            (self.sleep, self.pend_event) = (None, false);
            if self.config.wake_cycles > 0 && self.scs.to_take(self.primask).is_none() {
                self.now += u64::from(self.config.wake_cycles);
                return Some(self.config.wake_cycles);
            }
        }
        if let Some(number) = self.scs.to_take(self.primask) {
            self.slow = Some(Slow::Exception(number));
            return None;
        }
        (self.at, self.branched) = (self.pc, false);
        let result = if self.thumb {
            match self.decode(bus) {
                Some(result) => result,
                None => {
                    self.slow = Some(Slow::Fetch);
                    return None;
                }
            }
        } else {
            Err(Trap::HardFault("execution without the Thumb bit"))
        };
        match result {
            Ok(cycles) if self.access.is_none() && self.exc_return.is_none() => {
                self.now += u64::from(cycles);
                Some(cycles)
            }
            result => {
                self.slow = Some(Slow::Finish(result));
                None
            }
        }
    }

    /// Start `access`, or its next word: the value read, 0 for a write, or
    /// the bus's request for [`Bus::perform`].
    fn attempt<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        access: &Access,
    ) -> Result<Answer<u32, B::Io>, Trap> {
        let written = |answer: Answer<(), B::Io>| match answer {
            Answer::Now(()) => Answer::Now(0),
            Answer::Io(io) => Answer::Io(io),
        };
        match *access {
            Access::Load { addr, size, .. } => {
                self.load(bus, addr, size, self.data_cycle(addr, false))
            }
            Access::Store { addr, size, value } => {
                self.store(bus, addr, size, value, self.data_cycle(addr, true)).map(written)
            }
            Access::Multiple { load: true, addr, cycle, .. } => {
                self.load(bus, addr, Size::Word, cycle)
            }
            Access::Multiple { load: false, list, addr, cycle, .. } => {
                let value = self.reg(list.trailing_zeros() as usize);
                self.store(bus, addr, Size::Word, value, cycle).map(written)
            }
        }
    }

    /// Finish what [`Cpu::attempt`] started, with the value read, or 0 for
    /// a write. Returns what is left of `access`, if anything.
    fn completed(&mut self, access: Access, value: u32) -> Option<Access> {
        match access {
            Access::Load { reg, sign, .. } => {
                self.r[reg] = sign.map_or(value, |bits| sign_extend(value, bits));
                None
            }
            Access::Store { .. } => None,
            Access::Multiple { load, list, addr, cycle, waits, then } => {
                let reg = list.trailing_zeros() as usize;
                let list = list & (list - 1);
                // The PC is the last register of a list.
                let new_pc = (load && reg == PC).then_some(value);
                if load && reg != PC {
                    self.r[reg] = value;
                }
                if list == 0 {
                    self.then(then, new_pc);
                    return None;
                }
                Some(Access::Multiple {
                    load,
                    list,
                    addr: addr.wrapping_add(4),
                    cycle: cycle + 1 + waits,
                    waits,
                    then,
                })
            }
        }
    }

    /// Do as much of `access` as the bus can at once. Returns what is left,
    /// starting with a word for [`Bus::perform`].
    fn proceed(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        mut access: Access,
    ) -> Result<Option<Access>, Trap> {
        loop {
            match self.attempt(bus, &access)? {
                Answer::Now(value) => match self.completed(access, value) {
                    Some(rest) => access = rest,
                    None => return Ok(None),
                },
                Answer::Io(_) => return Ok(Some(access)),
            }
        }
    }

    /// What a multiple access does once its words are moved.
    fn then(&mut self, then: Then, new_pc: Option<u32>) {
        match then {
            Then::Nothing => {}
            Then::SetReg(reg, value) => self.r[reg] = value,
            Then::SetSp(value) => self.set_sp(value),
        }
        if let Some(target) = new_pc {
            self.bx_write_pc(target);
        }
    }

    /// Fetch the instruction and run it.
    ///
    /// `None` if the bus leaves a halfword of it to whoever runs the
    /// core. Nothing has happened then.
    fn decode(&mut self, bus: &mut impl Bus) -> Option<Exec> {
        // DDI 0484C section 2.2.2: "You cannot execute code from the I/O port."
        if self.on_io_port(self.at) {
            return Some(Err(ComponentFault::BadProgramAddress { word_addr: self.at }.into()));
        }
        let fetch = |bus: &mut _, addr| match Bus::fetch(bus, addr, &all) {
            Ok(Answer::Now(half)) => Some(Ok(half)),
            Ok(Answer::Io(_)) => None,
            Err(fault) => Some(Err(fault)),
        };
        let op = match fetch(bus, self.at)? {
            Ok(op) => op,
            Err(fault) => return Some(Err(fault.into())),
        };
        let op2 = match wide(op) {
            true => match fetch(bus, self.at.wrapping_add(2))? {
                Ok(op2) => Some(op2),
                Err(fault) => return Some(Err(fault.into())),
            },
            false => None,
        };
        Some(self.execute(bus, op, op2))
    }

    /// Run the instruction `op`, with its second halfword if it has one.
    fn execute(&mut self, bus: &mut (impl Bus + ?Sized), op: u16, op2: Option<u16>) -> Exec {
        match op2 {
            Some(op2) => {
                self.pc = self.at.wrapping_add(4);
                self.execute32(op, op2)
            }
            None => {
                self.pc = self.at.wrapping_add(2);
                self.execute16(bus, op)
            }
        }
    }

    /// An UNDEFINED encoding raises a HardFault.
    fn undefined(&self) -> Trap {
        Trap::HardFault("an undefined instruction")
    }

    /// Do an instruction's memory access as far as the bus can at once,
    /// and leave the rest to [`Cpu::finish`]. The instruction takes
    /// `cycles`.
    fn leave(&mut self, bus: &mut (impl Bus + ?Sized), access: Access, cycles: Cycles) -> Exec {
        self.access = self.proceed(bus, access)?;
        Ok(cycles)
    }

    /// Leave the only access of an instruction, at `addr`, to the bus, as
    /// [`Cpu::leave`] does.
    fn leave_single(&mut self, bus: &mut (impl Bus + ?Sized), access: Access, addr: u32) -> Exec {
        let write = matches!(access, Access::Store { .. });
        if !self.on_io_port(addr) && !(PPB_FIRST..=PPB_LAST).contains(&addr) {
            bus.run_note(addr, 1, write);
        }
        self.leave(bus, access, self.data_cycle(addr, write) + 1)
    }

    /// Leave the accesses of LDM, STM, PUSH or POP to the bus, as
    /// [`Cpu::leave`] does. They go to the registers in `list`, as words from
    /// `addr` up. The instruction takes `cycles` with no wait states.
    fn leave_multiple(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        (load, list, addr): (bool, u32, u32),
        then: Then,
        cycles: Cycles,
    ) -> Exec {
        let waits = self.waits(addr, !load);
        bus.run_note(addr, list.count_ones(), !load);
        let cycles = cycles + waits * list.count_ones();
        self.leave(
            bus,
            Access::Multiple { load, list, addr, cycle: 1 + waits, waits, then },
            cycles,
        )
    }

    /// The cycle of its instruction in which a single load or store reaches
    /// `addr`, which is the instruction's last.
    ///
    /// DDI 0484C table 3-1: an instruction takes "2 if to AHB interface or
    /// SCS, 1 if to single-cycle I/O port".
    fn data_cycle(&self, addr: u32, write: bool) -> Cycles {
        if self.on_io_port(addr) { 0 } else { 1 + self.waits(addr, write) }
    }

    /// The wait states of an access to `addr`.
    fn waits(&self, addr: u32, write: bool) -> Cycles {
        self.config.wait_states.map_or(0, |wait_states| wait_states(addr, write))
    }

    /// Whether `addr` is on the single-cycle I/O port.
    fn on_io_port(&self, addr: u32) -> bool {
        self.config.io_port.is_some_and(|(first, last)| (first..=last).contains(&addr))
    }

    #[expect(clippy::too_many_lines, reason = "one match over the 16-bit Thumb encodings")]
    fn execute16(&mut self, bus: &mut (impl Bus + ?Sized), op: u16) -> Exec {
        let op = u32::from(op);
        let low = |shift: u32| (op >> shift & 7) as usize;
        let (rd, rn) = (low(0), low(3));
        match op >> 11 {
            // LSLS, LSRS and ASRS by an immediate. LSLS #0 is MOVS.
            0b00000..=0b00010 => {
                let value = self.r[rn];
                let imm = op >> 6 & 0x1F;
                let (result, carry) = match op >> 11 {
                    0 if imm == 0 => (value, self.flag(flag::C)),
                    0 => (value << imm, value >> (32 - imm) & 1 != 0),
                    1 => {
                        let n = if imm == 0 { 32 } else { imm };
                        (if n == 32 { 0 } else { value >> n }, value >> (n - 1) & 1 != 0)
                    }
                    _ => {
                        let n = if imm == 0 { 32 } else { imm };
                        (((value as i32) >> n.min(31)) as u32, ((value as i32) >> (n - 1)) & 1 != 0)
                    }
                };
                self.r[rd] = result;
                self.set_nz(result);
                self.flag_set(flag::C, carry);
                Ok(1)
            }
            // ADDS and SUBS with a register or a 3-bit immediate.
            0b00011 => {
                let x = self.r[rn];
                let y = if op & (1 << 10) != 0 { op >> 6 & 7 } else { self.r[low(6)] };
                let (result, c, v) = if op & (1 << 9) == 0 {
                    add_with_carry(x, y, false)
                } else {
                    add_with_carry(x, !y, true)
                };
                self.r[rd] = result;
                self.nzcv_set(result, c, v);
                Ok(1)
            }
            // MOVS, CMP, ADDS and SUBS with an 8-bit immediate.
            0b00100..=0b00111 => {
                let d = low(8);
                let imm = op & 0xFF;
                match op >> 11 & 3 {
                    0 => {
                        self.r[d] = imm;
                        self.set_nz(imm);
                    }
                    1 => {
                        let (result, c, v) = add_with_carry(self.r[d], !imm, true);
                        self.nzcv_set(result, c, v);
                    }
                    2 => {
                        let (result, c, v) = add_with_carry(self.r[d], imm, false);
                        self.r[d] = result;
                        self.nzcv_set(result, c, v);
                    }
                    _ => {
                        let (result, c, v) = add_with_carry(self.r[d], !imm, true);
                        self.r[d] = result;
                        self.nzcv_set(result, c, v);
                    }
                }
                Ok(1)
            }
            0b01000 if op & (1 << 10) == 0 => self.data_processing(op, rd, rn),
            0b01000 => self.special_data(op),
            // LDR (literal).
            0b01001 => {
                let addr = (self.reg(PC) & !3).wrapping_add((op & 0xFF) * 4);
                let access = Access::Load { reg: low(8), addr, size: Size::Word, sign: None };
                self.leave_single(bus, access, addr)
            }
            // Loads and stores with a register offset.
            0b01010 | 0b01011 => {
                let addr = self.r[rn].wrapping_add(self.r[low(6)]);
                let value = self.r[rd];
                let load = |size, sign| Access::Load { reg: rd, addr, size, sign };
                let access = match op >> 9 & 7 {
                    0 => Access::Store { addr, size: Size::Word, value },
                    1 => Access::Store { addr, size: Size::Half, value },
                    2 => Access::Store { addr, size: Size::Byte, value },
                    3 => load(Size::Byte, Some(8)),
                    4 => load(Size::Word, None),
                    5 => load(Size::Half, None),
                    6 => load(Size::Byte, None),
                    _ => load(Size::Half, Some(16)),
                };
                self.leave_single(bus, access, addr)
            }
            // Loads and stores with an immediate offset.
            0b01100..=0b10001 => {
                let imm = op >> 6 & 0x1F;
                let (size, scale) = match op >> 11 {
                    0b01100 | 0b01101 => (Size::Word, 4),
                    0b01110 | 0b01111 => (Size::Byte, 1),
                    _ => (Size::Half, 2),
                };
                let addr = self.r[rn].wrapping_add(imm * scale);
                let access = if op & (1 << 11) != 0 {
                    Access::Load { reg: rd, addr, size, sign: None }
                } else {
                    Access::Store { addr, size, value: self.r[rd] }
                };
                self.leave_single(bus, access, addr)
            }
            // LDR and STR relative to SP.
            0b10010 | 0b10011 => {
                let t = low(8);
                let addr = self.sp().wrapping_add((op & 0xFF) * 4);
                let access = if op & (1 << 11) != 0 {
                    Access::Load { reg: t, addr, size: Size::Word, sign: None }
                } else {
                    Access::Store { addr, size: Size::Word, value: self.r[t] }
                };
                self.leave_single(bus, access, addr)
            }
            // ADR, and ADD Rd, SP, #imm.
            0b10100 => {
                self.r[low(8)] = (self.reg(PC) & !3).wrapping_add((op & 0xFF) * 4);
                Ok(1)
            }
            0b10101 => {
                self.r[low(8)] = self.sp().wrapping_add((op & 0xFF) * 4);
                Ok(1)
            }
            0b10110 | 0b10111 => self.miscellaneous(bus, op),
            // STM and LDM, always incrementing after.
            0b11000 | 0b11001 => {
                let n = low(8);
                let list = op & 0xFF;
                if list == 0 {
                    return Err(self.unpredictable("LDM or STM with no registers"));
                }
                let count = list.count_ones();
                let base = self.r[n];
                let load = op & (1 << 11) != 0;
                if !load && list & (1 << n) != 0 && list & ((1 << n) - 1) != 0 {
                    return Err(
                        self.unpredictable("STM that stores its base register, not as the lowest")
                    );
                }
                let then = if !load || list & (1 << n) == 0 {
                    Then::SetReg(n, base.wrapping_add(4 * count))
                } else {
                    Then::Nothing
                };
                self.leave_multiple(bus, (load, list, base), then, 1 + count)
            }
            // Conditional branch, UDF and SVC.
            0b11010 | 0b11011 => match op >> 8 & 0xF {
                0b1110 => Err(self.undefined()),
                0b1111 => Err(Trap::Svc),
                cond => {
                    if self.condition(cond) {
                        self.branch_to(self.reg(PC).wrapping_add(sign_extend(op & 0xFF, 8) << 1));
                        Ok(2)
                    } else {
                        Ok(1)
                    }
                }
            },
            // B.
            0b11100 => {
                self.branch_to(self.reg(PC).wrapping_add(sign_extend(op & 0x7FF, 11) << 1));
                Ok(2)
            }
            _ => unreachable!("32-bit instructions are decoded elsewhere"),
        }
    }

    /// The sixteen operations of the form `OPS Rdn, Rm`.
    fn data_processing(&mut self, op: u32, d: usize, m: usize) -> Exec {
        let (x, y) = (self.r[d], self.r[m]);
        let carry_in = self.flag(flag::C);
        let mut cycles = 1;
        // Shifts by a register use its bottom byte.
        let amount = y & 0xFF;
        let shift = |result: u32, carry: bool, cpu: &mut Cpu| {
            cpu.r[d] = result;
            cpu.set_nz(result);
            cpu.flag_set(flag::C, carry);
        };
        match op >> 6 & 0xF {
            0x0 | 0x1 | 0xC | 0xE | 0xF => {
                let result = match op >> 6 & 0xF {
                    0x0 => x & y,
                    0x1 => x ^ y,
                    0xC => x | y,
                    0xE => x & !y,
                    _ => !y,
                };
                self.r[d] = result;
                self.set_nz(result);
            }
            0x2 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(x << amount, x >> (32 - amount) & 1 != 0, self),
                32 => shift(0, x & 1 != 0, self),
                _ => shift(0, false, self),
            },
            0x3 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(x >> amount, x >> (amount - 1) & 1 != 0, self),
                32 => shift(0, x >> 31 != 0, self),
                _ => shift(0, false, self),
            },
            0x4 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(
                    ((x as i32) >> amount) as u32,
                    ((x as i32) >> (amount - 1)) & 1 != 0,
                    self,
                ),
                _ => shift(((x as i32) >> 31) as u32, x >> 31 != 0, self),
            },
            0x7 => {
                if amount == 0 {
                    shift(x, carry_in, self);
                } else {
                    let result = x.rotate_right(amount % 32);
                    shift(result, result >> 31 != 0, self);
                }
            }
            0x5 | 0x6 | 0x9 | 0xA | 0xB => {
                let (a, b, c) = match op >> 6 & 0xF {
                    0x5 => (x, y, carry_in),
                    0x6 => (x, !y, carry_in),
                    0x9 => (!y, 0, true), // RSBS Rd, Rn, #0, with Rn in the Rm field
                    0xA => (x, !y, true),
                    _ => (x, y, false),
                };
                let (result, c, v) = add_with_carry(a, b, c);
                if !matches!(op >> 6 & 0xF, 0xA | 0xB) {
                    self.r[d] = result;
                }
                self.nzcv_set(result, c, v);
            }
            0x8 => self.set_nz(x & y),
            _ => {
                // MULS Rdm, Rn, Rdm: C and V are left as they are.
                let result = x.wrapping_mul(y);
                self.r[d] = result;
                self.set_nz(result);
                cycles = self.config.multiply_cycles;
            }
        }
        Ok(cycles)
    }

    /// ADD, CMP and MOV with high registers, BX and BLX.
    fn special_data(&mut self, op: u32) -> Exec {
        let dn = ((op >> 4 & 8) | (op & 7)) as usize;
        let m = (op >> 3 & 0xF) as usize;
        match op >> 8 & 3 {
            0 => {
                if dn == PC && m == PC {
                    return Err(self.unpredictable("ADD PC, PC"));
                }
                let result = self.reg(dn).wrapping_add(self.reg(m));
                if dn == PC {
                    self.branch_to(result);
                    return Ok(2);
                }
                self.reg_set(dn, result);
                Ok(1)
            }
            1 => {
                if (dn < 8 && m < 8) || dn == PC || m == PC {
                    return Err(self.unpredictable("CMP with two low registers, or with PC"));
                }
                let (result, c, v) = add_with_carry(self.reg(dn), !self.reg(m), true);
                self.nzcv_set(result, c, v);
                Ok(1)
            }
            2 => {
                let value = self.reg(m);
                if dn == PC {
                    self.branch_to(value);
                    return Ok(2);
                }
                self.reg_set(dn, value);
                Ok(1)
            }
            _ => {
                if op & 7 != 0 {
                    return Err(self.unpredictable("BX or BLX with nonzero low bits"));
                }
                let target = self.reg(m);
                if op & (1 << 7) != 0 {
                    if m == PC {
                        return Err(self.unpredictable("BLX PC"));
                    }
                    self.lr = self.at.wrapping_add(2) | 1;
                }
                self.bx_write_pc(target);
                Ok(2)
            }
        }
    }

    #[expect(
        clippy::too_many_lines,
        reason = "one match over the miscellaneous 16-bit Thumb encodings"
    )]
    fn miscellaneous(&mut self, bus: &mut (impl Bus + ?Sized), op: u32) -> Exec {
        let (d, m) = ((op & 7) as usize, (op >> 3 & 7) as usize);
        match op >> 8 & 0xF {
            // ADD SP, SP, #imm and SUB SP, SP, #imm.
            0b0000 => {
                let imm = (op & 0x7F) * 4;
                let sp = if op & 0x80 == 0 {
                    self.sp().wrapping_add(imm)
                } else {
                    self.sp().wrapping_sub(imm)
                };
                self.set_sp(sp);
                Ok(1)
            }
            // SXTH, SXTB, UXTH, UXTB.
            0b0010 => {
                let value = self.r[m];
                self.r[d] = match op >> 6 & 3 {
                    0 => sign_extend(value & 0xFFFF, 16),
                    1 => sign_extend(value & 0xFF, 8),
                    2 => value & 0xFFFF,
                    _ => value & 0xFF,
                };
                Ok(1)
            }
            // PUSH.
            0b0100 | 0b0101 => {
                let list = (op & 0xFF) | (op >> 8 & 1) << LR;
                if list == 0 {
                    return Err(self.unpredictable("PUSH with no registers"));
                }
                let count = list.count_ones();
                let start = self.sp().wrapping_sub(4 * count);
                let then = Then::SetSp(start);
                self.leave_multiple(bus, (false, list, start), then, 1 + count)
            }
            // CPSIE i and CPSID i.
            0b0110 if op & 0xEF == 0x62 => {
                if self.privileged() {
                    self.primask = op & 0x10 != 0;
                }
                Ok(1)
            }
            // REV, REV16, REVSH.
            0b1010 if op >> 6 & 3 != 2 => {
                let value = self.r[m];
                self.r[d] = match op >> 6 & 3 {
                    0 => value.swap_bytes(),
                    1 => (value & 0xFF00_FF00) >> 8 | (value & 0x00FF_00FF) << 8,
                    _ => sign_extend((value & 0xFF) << 8 | (value >> 8 & 0xFF), 16),
                };
                Ok(1)
            }
            // POP.
            0b1100 | 0b1101 => {
                let list = (op & 0xFF) | (op >> 8 & 1) << PC;
                if list == 0 {
                    return Err(self.unpredictable("POP with no registers"));
                }
                let count = list.count_ones();
                let addr = self.sp();
                let then = Then::SetSp(addr.wrapping_add(4 * count));
                let cycles = if list & (1 << PC) != 0 { 3 + count } else { 1 + count };
                self.leave_multiple(bus, (true, list, addr), then, cycles)
            }
            // Without a debugger attached, BKPT raises a HardFault.
            0b1110 => Err(Trap::HardFault("BKPT without a debugger")),
            // Hints.
            0b1111 if op & 0xF == 0 => match op >> 4 & 0xF {
                0 | 1 => Ok(1), // NOP, YIELD
                2 => {
                    // WFE: sleep unless an event is pending.
                    if !std::mem::take(&mut self.event) {
                        self.go_to_sleep(Sleep::Event)?;
                    }
                    Ok(2)
                }
                3 => {
                    // WFI: sleep unless an exception is pending that wakes it.
                    if self.scs.to_take(false).is_none() {
                        self.go_to_sleep(Sleep::Interrupt)?;
                    }
                    Ok(2)
                }
                4 => {
                    self.event = true;
                    self.event_sent = true;
                    Ok(1)
                }
                _ => {
                    Err(ComponentFault::Unsupported { pc: self.at, what: "an unallocated hint" }
                        .into())
                }
            },
            _ => Err(self.undefined()),
        }
    }

    /// The 32-bit instructions: BL and the system instructions, none of
    /// which touch memory.
    fn execute32(&mut self, op1: u16, op2: u16) -> Exec {
        let (op1, op2) = (u32::from(op1), u32::from(op2));
        // BL.
        if op1 & 0xF800 == 0xF000 && op2 & 0xD000 == 0xD000 {
            let s = op1 >> 10 & 1;
            let i1 = !(op2 >> 13 ^ s) & 1;
            let i2 = !(op2 >> 11 ^ s) & 1;
            let imm = s << 24 | i1 << 23 | i2 << 22 | (op1 & 0x3FF) << 12 | (op2 & 0x7FF) << 1;
            self.lr = self.pc | 1;
            self.branch_to(self.pc.wrapping_add(sign_extend(imm, 25)));
            return Ok(3);
        }
        // MSR.
        if op1 & 0xFFF0 == 0xF380 && op2 & 0xFF00 == 0x8800 {
            let n = (op1 & 0xF) as usize;
            let sysm = op2 & 0xFF;
            if n == SP || n == PC || !Self::valid_sysm(sysm) {
                return Err(self.unpredictable("MSR with SP, PC or an unknown register"));
            }
            self.msr(sysm, self.reg(n));
            return Ok(3);
        }
        // MRS.
        if op1 == 0xF3EF && op2 & 0xF000 == 0x8000 {
            let d = (op2 >> 8 & 0xF) as usize;
            let sysm = op2 & 0xFF;
            if d == SP || d == PC || !Self::valid_sysm(sysm) {
                return Err(self.unpredictable("MRS into SP or PC, or from an unknown register"));
            }
            let value = self.mrs(sysm);
            self.reg_set(d, value);
            return Ok(3);
        }
        // DSB, DMB, ISB: with one core and no caches there is nothing to wait
        // for.
        if op1 == 0xF3BF && matches!(op2 & 0xFFF0, 0x8F40 | 0x8F50 | 0x8F60) {
            return Ok(3);
        }
        Err(self.undefined())
    }

    fn valid_sysm(sysm: u32) -> bool {
        use sysm::*;
        matches!(
            sysm,
            APSR | IAPSR | EAPSR | XPSR | IPSR | EPSR | IEPSR | MSP | PSP | PRIMASK | CONTROL
        )
    }

    fn mrs(&self, sysm: u32) -> u32 {
        match sysm {
            sysm::MSP if self.privileged() => self.msp,
            sysm::PSP if self.privileged() => self.psp,
            sysm::MSP | sysm::PSP => 0,
            sysm::PRIMASK => u32::from(self.primask),
            sysm::CONTROL => self.control(),
            _ => {
                // The PSR views: bit 0 of SYSm adds IPSR, bit 2 leaves out
                // APSR. EPSR reads as zero.
                let mut value = 0;
                if sysm & 1 != 0 {
                    value |= self.ipsr & 0x3F;
                }
                if sysm & 4 == 0 {
                    value |= self.apsr;
                }
                value
            }
        }
    }

    fn msr(&mut self, sysm: u32, value: u32) {
        match sysm {
            // Only the views that include APSR write it.
            sysm::APSR | sysm::IAPSR | sysm::EAPSR | sysm::XPSR => self.apsr = value & 0xF000_0000,
            sysm::MSP if self.privileged() => self.msp = value & !3,
            sysm::PSP if self.privileged() => self.psp = value & !3,
            sysm::PRIMASK if self.privileged() => self.primask = value & 1 != 0,
            sysm::CONTROL if self.privileged() => {
                self.npriv = value & 1 != 0;
                if self.ipsr == 0 {
                    self.spsel = value & 2 != 0;
                }
            }
            // IPSR and EPSR cannot be written; unprivileged writes are
            // ignored.
            _ => {}
        }
    }
}
