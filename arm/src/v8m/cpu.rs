//! An ARMv8-M core with the Main Extension, as the Cortex-M33 implements
//! it, without the Security Extension: in Thread mode, with no exception
//! model yet.
//!
//! With the DSP extension, and the registers, loads, stores and transfers
//! of the floating-point extension, FPv5-SP.
//!
//! Instruction semantics follow the ARMv8-M Architecture Reference Manual
//! (DDI 0553B.z), and what it leaves to the implementation the Cortex-M33
//! Technical Reference Manual (100230 0004-00).
//!
//! What the architecture calls UNPREDICTABLE is a fault here, not a guess.
//! So is every instruction and feature not modelled yet: it faults, naming
//! what it is. A fault that the architecture raises stops the run, as
//! [`ComponentFault::HardFault`].
//!
//! Cycle counts are provisional. 100230 0004-00 gives none, and none are
//! measured: see [`cycles`].
//
// TODO:
// - Exceptions: the NVIC, SysTick, SVC, and the handlers of faults.
// - The stack limits, and the floating-point data processing.
// - The Security Extension.

use std::convert::Infallible;

use super::scs::{self, Scs};
use crate::deep_sleep::DeepSleep;
use crate::step::{self, Cx, Finished, Stepping, Waiting};
use crate::thumb2::it::ItState;
use crate::thumb2::memory::{Access, Split};
use crate::thumb2::{
    Effect, LR, PC, Raised, SP, Thumb2, basic, dsp, fetch, float, integer, it, load_store, memory,
};
use crate::{Answer, Bus, ComponentFault, Cycles, Size};

/// How long instructions take, with no wait states.
///
/// Provisional: these are the counts of the Cortex-M4 (100166 0001-04 table
/// 3-1), without its effects between neighbouring instructions. The
/// Cortex-M33's manual gives none.
// TODO: measure on hardware.
pub mod cycles {
    use crate::Cycles;

    /// Any instruction without a count of its own.
    pub const PLAIN: Cycles = 1;
    /// What a branch that is taken adds: the refill of the pipeline.
    pub const REFILL: Cycles = 1;
    /// A single load or store.
    pub const SINGLE: Cycles = 2;
    /// A load or store of more than one word, besides one for each.
    pub const MULTIPLE: Cycles = 1;
    /// What each part past the first of an unaligned access adds.
    pub const PART: Cycles = 1;
    /// SDIV and UDIV, at their slowest.
    pub const DIVIDE: Cycles = 12;
}

/// Options a chip vendor chooses when it builds an ARMv8-M core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub cpuid: u32,
    /// Implemented bits of each priority, 3 to 8 (100230 0004-00 section
    /// A1.3).
    pub priority_bits: u32,
    /// The address of the vector table after reset, which the chip gives the
    /// core on its INITNSVTOR input (PM0264 rev 8, "Vector table").
    pub init_vtor: u32,
    /// Whether the core has the DSP extension.
    pub dsp: bool,
    /// Whether the core has the floating-point extension, FPv5-SP.
    pub fpu: bool,
}

impl Config {
    /// A Cortex-M33 r0p4, as ST builds it into the STM32U5: CPUID
    /// 0x410F_D214 (100230 0004-00 table B2-1), 4 priority bits (RM0456 rev
    /// 7 section 22.1), the DSP extension and the FPU. Its
    /// vector table is at address 0 until the chip says otherwise.
    pub fn cortex_m33() -> Config {
        Config { cpuid: 0x410F_D214, priority_bits: 4, init_vtor: 0, dsp: true, fpu: true }
    }
}

/// System registers for MRS and MSR (DDI 0553B.z sections C2.4.125 and
/// C2.4.126).
mod sysm {
    pub const APSR: u32 = 0;
    pub const XPSR: u32 = 3;
    pub const IPSR: u32 = 5;
    pub const IEPSR: u32 = 7;
    pub const MSP: u32 = 8;
    pub const PSP: u32 = 9;
    pub const MSPLIM: u32 = 10;
    pub const PSPLIM: u32 = 11;
    pub const PRIMASK: u32 = 16;
    pub const BASEPRI: u32 = 17;
    pub const BASEPRI_MAX: u32 = 18;
    pub const FAULTMASK: u32 = 19;
    pub const CONTROL: u32 = 20;
    /// The registers of the Non-secure state, as the Secure one sees them.
    pub const NON_SECURE: u32 = 0x80;
}

/// The N, Z, C, V and Q bits of APSR.
const NZCVQ: u32 = 0xF800_0000;

/// The private peripheral bus: the core's own address range, which the
/// chip's bus never sees.
const PPB_FIRST: u32 = 0xE000_0000;
const PPB_LAST: u32 = 0xE00F_FFFF;

/// The secure gateway instruction, SG (DDI 0553B.z section C2.4.180).
const SG: (u32, u32) = (0xE97F, 0xE97F);

/// TT_RESP's R and RW, "Readable" and "Read and writable" (DDI 0553B.z
/// section D1.2.269).
const TT_RESP_R: u32 = 1 << 18;
const TT_RESP_RW: u32 = 1 << 19;

type Exec = Result<Cycles, ComponentFault>;

/// How the core sleeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sleep {
    /// WFI: until an exception would preempt.
    Interrupt,
    /// WFE: until an event.
    Event,
}

/// What is left of a step that [`Cpu::begin`] could not finish.
#[derive(Clone, Debug)]
enum Slow {
    /// The bus left the instruction's fetch to whoever runs the core:
    /// fetch it and run it.
    Fetch,
    /// The instruction ran, with this result: do its access, if it left
    /// one.
    Finish(Exec),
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
    /// The condition flags in bits 31 to 28, Q in bit 27, and with the DSP
    /// extension GE in bits 19 to 16. Everything else is zero.
    pub apsr: u32,
    /// EPSR.T: clear after a branch to an address without bit 0, which
    /// makes the next instruction raise an INVSTATE UsageFault.
    thumb: bool,
    /// The IT block being run.
    itstate: ItState,
    pub primask: bool,
    /// BASEPRI, with its unimplemented low bits clear.
    basepri: u8,
    faultmask: bool,
    /// The local exclusive monitor: the size of the last LDREX while it is
    /// in its Exclusive Access state. It "does not hold any physical
    /// address" (100230 0004-00 section B1.5).
    exclusive: Option<Size>,
    /// CONTROL.SPSEL: Thread mode uses the process stack.
    spsel: bool,
    /// CONTROL.nPRIV: Thread mode is unprivileged.
    npriv: bool,
    /// CONTROL.FPCA: the floating-point state belongs to the code running.
    fpca: bool,
    /// S0 to S31, the registers of the floating-point extension. D0 to D15
    /// are pairs of them: `S<2n>` is the low half of `D<n>`.
    pub s: [u32; 32],
    /// FPSCR, the floating-point status and control register.
    pub fpscr: u32,
    sleep: Option<Sleep>,
    /// Never set, as SCR has no model.
    pub(crate) deep_sleep: Option<DeepSleep>,
    /// The event register of WFE and SEV.
    event: bool,
    /// The System Control Space.
    pub scs: Scs,
    config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// What is left of the memory access of the instruction being
    /// executed, starting with one the bus could not do at once.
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

/// Whether `addr` is Device memory in the default memory map: the
/// Peripheral, Device and System regions (DDI 0553B.z section B8.1). The
/// MPU could change that, but it has no model.
fn device(addr: u32) -> bool {
    matches!(addr >> 29, 2 | 5 | 6 | 7)
}

/// The slow part of a step: what [`Cpu::begin`] could not finish.
impl<Io> Cx<Cpu, Io> {
    async fn finish(self) -> Finished {
        let slow = self.with(|cpu, _| cpu.slow.take().expect("begin left something to finish"));
        let result = match slow {
            Slow::Fetch => {
                let (op, op2) = fetch::slowly(&self).await?;
                self.with(|cpu, bus| cpu.execute(bus, op, op2))
            }
            Slow::Finish(result) => result,
        };
        let cycles = result?;
        if let Some(access) = self.with(|cpu, _| cpu.access.take()) {
            memory::perform(&self, access).await?;
        }
        self.with(|cpu, _| cpu.now += u64::from(cycles));
        Ok(cycles)
    }
}

impl Cpu {
    /// A core whose registers are all zero, apart from LR. On hardware,
    /// everything but LR, the stack pointer, PC and the special registers is
    /// UNKNOWN at reset (DDI 0553B.z, TakeReset()).
    pub fn new(config: Config) -> Cpu {
        Cpu {
            r: [0; 13],
            lr: 0xFFFF_FFFF,
            pc: 0,
            msp: 0,
            psp: 0,
            apsr: 0,
            thumb: true,
            itstate: ItState::default(),
            primask: false,
            basepri: 0,
            faultmask: false,
            exclusive: None,
            spsel: false,
            npriv: false,
            fpca: false,
            s: [0; 32],
            fpscr: 0,
            sleep: None,
            deep_sleep: None,
            event: false,
            scs: Scs::new(config),
            config,
            now: 0,
            at: 0,
            access: None,
            slow: None,
            waiting: None,
            id: step::next_id(),
        }
    }

    /// Reset: take the main stack pointer and the entry point from the
    /// vector table at [`Config::init_vtor`] (DDI 0553B.z, TakeReset()).
    pub fn reset(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<(), ComponentFault> {
        let (now, id) = (self.now, self.id);
        *self = Cpu { now, id, ..Cpu::new(self.config) };
        let read = |bus: &mut dyn Bus<Io = Infallible>, addr| match bus.read(addr, Size::Word, 0)? {
            Answer::Now(value) => Ok(value),
            Answer::Io(never) => match never {},
        };
        let table = self.config.init_vtor;
        self.msp = read(bus, table)? & !3;
        let entry = read(bus, table.wrapping_add(4))?;
        // Without bit 0, the first instruction raises an INVSTATE UsageFault.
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
        if self.spsel { self.psp } else { self.msp }
    }

    pub fn msp(&self) -> u32 {
        self.msp
    }

    pub fn psp(&self) -> u32 {
        self.psp
    }

    /// CONTROL: bit 0 nPRIV, bit 1 SPSEL, bit 2 FPCA.
    pub fn control(&self) -> u32 {
        u32::from(self.npriv) | u32::from(self.spsel) << 1 | u32::from(self.fpca) << 2
    }

    /// xPSR: the flags, the T bit, and ITSTATE in EPSR's IT bits.
    pub fn xpsr(&self) -> u32 {
        self.apsr | u32::from(self.thumb) << 24 | self.itstate.epsr()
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

    pub fn flag(&self, bit: u32) -> bool {
        self.apsr >> bit & 1 != 0
    }

    // ---- memory ----

    /// The rules for where an instruction may access memory in the default
    /// memory map.
    ///
    /// "An unaligned or multi-word access that crosses a 0.5GB memory region
    /// boundary is UNPREDICTABLE" (DDI 0553B.z R_DNBD), and "Any unaligned
    /// access to Device memory generates an UNALIGNED UsageFault"
    /// (R_CSKG).
    fn check_access(&self, access: &Access) -> Result<(), ComponentFault> {
        let (first, last) = access.range();
        if first >> 29 != last >> 29 {
            return Err(self.unpredictable("an access across a region boundary"));
        }
        match access.single() {
            Some((addr, size)) if !addr.is_multiple_of(size.bytes()) && device(addr) => {
                Err(self.raise(Raised::Unaligned, "an unaligned access to Device memory"))
            }
            _ => Ok(()),
        }
    }

    /// Check an access to the core's own registers. Returns the offset
    /// into the System Control Space. `user` for an access made as
    /// unprivileged code makes it.
    fn ppb_access(&self, addr: u32, size: Size, user: bool) -> Result<u32, ComponentFault> {
        if !(scs::BASE..=scs::LAST).contains(&addr) {
            return Err(ComponentFault::Unmodelled {
                what: "the private peripheral bus outside the System Control Space",
            });
        }
        // CPACR, for one: "Privileged access permitted only. Unprivileged
        // accesses generate a fault" (DDI 0553B.z section D1.2.14).
        if user || self.npriv {
            return Err(self.fault("an unprivileged access to the System Control Space"));
        }
        let offset = addr - scs::BASE;
        // "Halfword and byte accesses are UNPREDICTABLE" (D1.2.14), to all
        // the registers with a model. The others fault, naming them.
        if size != Size::Word && scs::is_modelled(offset & !3) {
            return Err(self.unpredictable(
                "an access to a System Control Space register of a size it does not take",
            ));
        }
        Ok(offset)
    }

    // ---- interrupts and sleep ----

    /// Set the event register, as an event from outside the core does.
    pub fn receive_event(&mut self) {
        self.event = true;
    }

    /// Whether WFI or WFE has stopped the core.
    pub fn sleeping(&self) -> bool {
        self.sleep.is_some()
    }

    /// The next cycle at which the core itself will have something to do
    /// while it sleeps: never, as SysTick has no model.
    pub fn next_event(&self) -> Option<u64> {
        None
    }

    /// Let time pass until `cycle` without executing anything. Only right
    /// while the core sleeps, or goes round a loop that changes nothing
    /// and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// Whether something would wake the sleeping core: an event wakes WFE.
    /// Nothing wakes WFI, as no interrupt can be enabled.
    pub fn has_work(&self) -> bool {
        self.sleep == Some(Sleep::Event) && self.event
    }

    // ---- execution ----

    /// The HardFault that a fault of the instruction at `self.at` comes to.
    fn fault(&self, why: &'static str) -> ComponentFault {
        ComponentFault::HardFault { pc: self.at, why }
    }

    /// Execute one instruction. Returns the cycles that took. It is 0 if the
    /// core is asleep and nothing wakes it, as [`Cpu::sleeping`] tells: then
    /// let time pass with [`Cpu::skip_until`].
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
    pub(crate) fn finish<B: Bus>(&mut self, bus: &mut B) -> step::Slowly<B::Io>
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
    ) -> step::Slowly<B::Io>
    where
        B::Io: 'static,
    {
        step::resume(self, bus, answer)
    }

    /// The part of a step that cannot suspend. Most steps finish here,
    /// and return their cycles. `None` if the rest is for the slow part:
    /// a fetch or an access the bus could not do at once, or a fault.
    pub(crate) fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        if self.sleep.is_some() {
            if !self.has_work() {
                return Some(0);
            }
            self.event = false;
            self.sleep = None;
        }
        self.at = self.pc;
        let result = if self.thumb {
            match fetch::at_once(self, bus) {
                Some(fetched) => fetched.and_then(|(op, op2)| self.execute(bus, op, op2)),
                None => {
                    self.slow = Some(Slow::Fetch);
                    return None;
                }
            }
        } else {
            // An INVSTATE UsageFault.
            Err(self.fault("execution without the Thumb bit"))
        };
        match result {
            Ok(cycles) if self.access.is_none() => {
                self.now += u64::from(cycles);
                Some(cycles)
            }
            result => {
                self.slow = Some(Slow::Finish(result));
                None
            }
        }
    }

    /// Run the instruction `op`, with its second halfword if it has one,
    /// under the condition of the IT block it is in, if any.
    fn execute(&mut self, bus: &mut (impl Bus + ?Sized), op: u16, op2: Option<u16>) -> Exec {
        self.pc = self.at.wrapping_add(if op2.is_some() { 4 } else { 2 });
        let run = |cpu: &mut Cpu, bus| match op2 {
            Some(op2) => cpu.execute32(bus, u32::from(op), u32::from(op2)),
            None => cpu.execute16(bus, u32::from(op)),
        };
        if !self.itstate.in_block() {
            return run(self, bus);
        }
        it::check(self, self.itstate, op, op2)?;
        // BKPT is unconditional (DDI 0553B.z section C2.4.25).
        let bkpt = op2.is_none() && op >> 8 == 0xBE;
        let cycles = if !bkpt && !crate::alu::condition(self.apsr, self.itstate.condition()) {
            cycles::PLAIN
        } else {
            let apsr = self.apsr;
            let cycles = run(self, bus)?;
            // 16-bit data processing does not set the flags in an IT block,
            // apart from CMP, CMN and TST.
            if op2.is_none() && it::sets_flags_outside_it_blocks(op) {
                self.apsr = apsr;
            }
            cycles
        };
        self.itstate.advance();
        Ok(cycles)
    }

    /// The cycles of what an instruction left to do, which is done or
    /// started here.
    fn effect(&mut self, bus: &mut (impl Bus + ?Sized), effect: Effect) -> Exec {
        match effect {
            Effect::Done => Ok(cycles::PLAIN),
            Effect::Branched => Ok(cycles::PLAIN + cycles::REFILL),
            Effect::Access(access) => self.leave(bus, access),
        }
    }

    /// Do an instruction's memory access as far as the bus can at once,
    /// and leave the rest to the slow part. Returns the instruction's
    /// cycles.
    fn leave(&mut self, bus: &mut (impl Bus + ?Sized), access: Access) -> Exec {
        self.check_access(&access)?;
        let into_pc = match access {
            Access::Load { reg, .. } => reg == PC,
            Access::Table { .. } => true,
            Access::Multiple { load, list, .. } => load && list >> PC != 0,
            _ => false,
        };
        let access_cycles = match access.single() {
            Some((addr, size)) => cycles::SINGLE + (Split::count(addr, size) - 1) * cycles::PART,
            None => {
                let (first, last) = access.range();
                cycles::MULTIPLE + (last - first + 1) / 4
            }
        };
        self.access = memory::proceed(self, bus, access)?;
        Ok(access_cycles + if into_pc { cycles::REFILL } else { 0 })
    }

    /// The 16-bit instructions (DDI 0553B.z section C2.2.1).
    fn execute16(&mut self, bus: &mut (impl Bus + ?Sized), op: u32) -> Exec {
        match op >> 8 {
            0x47 => self.branch_exchange(op),
            0xB6 => self.change_state(op),
            // Without a debugger attached, BKPT escalates to a HardFault.
            0xBE => Err(self.fault("BKPT without a debugger")),
            0xBF if op & 0xF == 0 => self.hint(op >> 4 & 0xF),
            0xBF => {
                let Some(state) = ItState::start(op) else {
                    return Err(self.unpredictable("IT with an invalid condition"));
                };
                self.itstate = state;
                Ok(cycles::PLAIN)
            }
            0xDF => Err(self.unsupported("SVC, as exceptions are not modelled yet")),
            _ => basic::execute(self, op, |cpu, effect| cpu.effect(bus, effect)),
        }
    }

    /// BX and BLX (DDI 0553B.z sections C2.4.27 and C2.4.29).
    fn branch_exchange(&mut self, op: u32) -> Exec {
        let m = (op >> 3 & 0xF) as usize;
        if op & 4 != 0 {
            // BXNS and BLXNS: "UNDEFINED if executed in Non-secure state, or
            // if the Security Extension is not implemented".
            return Err(self.undefined());
        }
        if op & 3 != 0 {
            return Err(self.unpredictable("BX or BLX with a (0) bit set"));
        }
        if m == SP || m == PC {
            return Err(self.unpredictable("BX or BLX through SP or PC"));
        }
        let target = self.reg(m);
        if op & (1 << 7) != 0 {
            self.lr = self.pc | 1;
        }
        self.bx_write_pc(target);
        Ok(cycles::PLAIN + cycles::REFILL)
    }

    /// CPS (DDI 0553B.z section C2.4.43). Unprivileged, it does nothing.
    fn change_state(&mut self, op: u32) -> Exec {
        if op & 0xEC != 0x60 || op & 3 == 0 {
            return Err(self.undefined());
        }
        if !self.npriv {
            let disable = op & 0x10 != 0;
            // Thread mode runs at a priority that FAULTMASK can be set at.
            if op & 1 != 0 {
                self.faultmask = disable;
            }
            if op & 2 != 0 {
                self.primask = disable;
            }
        }
        Ok(cycles::PLAIN)
    }

    /// The hint numbered `number`, of the 16-bit hints or the 32-bit ones.
    /// The reserved ones "behave as NOP" (DDI 0553B.z sections C2.2.9.4 and
    /// C2.3.4.1).
    fn hint(&mut self, number: u32) -> Exec {
        match number {
            // WFE: sleep unless an event is pending.
            2 => {
                if !std::mem::take(&mut self.event) {
                    self.sleep = Some(Sleep::Event);
                }
            }
            3 => self.sleep = Some(Sleep::Interrupt),
            4 => self.event = true,
            _ => {}
        }
        Ok(cycles::PLAIN)
    }

    /// The 32-bit instructions (DDI 0553B.z section C2.3).
    fn execute32(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let class = op1 >> 4 & 0x7F;
        let plain = |()| cycles::PLAIN;
        match op1 >> 11 & 3 {
            // Without the Security Extension, SG does nothing (C2.4.180).
            0b01 if (op1, op2) == SG => Ok(cycles::PLAIN),
            0b01 if class >> 5 == 0b01 => integer::shifted_register(self, op1, op2).map(plain),
            0b01 if class & 0b110_0100 == 0 => {
                let access = load_store::multiple(self, op1, op2)?;
                self.leave(bus, access)
            }
            0b01 if class >> 5 == 0 => self.dual_or_exclusive(bus, op1, op2),
            0b01 => self.coprocessor(bus, op1, op2),
            0b10 if op2 & 0x8000 != 0 => self.branch_or_control(op1, op2),
            0b10 if class & 0b10_0000 == 0 => {
                integer::modified_immediate(self, op1, op2).map(plain)
            }
            0b10 => integer::plain_immediate(self, op1, op2).map(plain),
            _ => match class {
                0b001_0000..=0b001_1111 if class & 1 == 0 => Err(self.undefined()),
                0b000_0000..=0b001_1111 if class & 0b111 == 0b111 => Err(self.undefined()),
                0b000_0000..=0b001_1111 => {
                    let effect = load_store::single(self, op1, op2)?;
                    self.effect(bus, effect)
                }
                0b010_0000..=0b010_1111 => integer::register(self, op1, op2).map(plain),
                0b011_0000..=0b011_0111 => integer::multiply(self, op1, op2).map(plain),
                0b011_1000..=0b011_1111 => {
                    integer::long_multiply_or_divide(self, op1, op2)?;
                    let divide = op1 & 0x10 != 0 && op2 >> 4 & 0xF == 0xF;
                    Ok(if divide { cycles::DIVIDE } else { cycles::PLAIN })
                }
                _ => self.coprocessor(bus, op1, op2),
            },
        }
    }

    /// Load and store dual, exclusive, load-acquire and store-release, TT
    /// and the table branches (DDI 0553B.z section C2.3.2).
    fn dual_or_exclusive(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let load = op1 & 0x10 != 0;
        let access = match (op1 >> 7 & 3, op1 >> 5 & 1, op2 >> 4 & 0xF) {
            // STREX with Rt 1111.
            (0b00, 0, _) if !load && op2 >> 12 == 0xF => {
                return self.test_target(op1, op2);
            }
            (0b00, 0, _) | (0b01, 0, 0b0100 | 0b0101) => return self.exclusive(bus, op1, op2),
            (0b01, 0, 0b0000 | 0b0001) if load => load_store::table_branch(self, op1, op2)?,
            (0b01, 0, 0b1000..=0b1010 | 0b1100..=0b1110) => {
                return self.acquire_or_release(bus, op1, op2);
            }
            (0b01, 0, _) => return Err(self.undefined()),
            _ => load_store::dual(self, op1, op2)?,
        };
        self.leave(bus, access)
    }

    /// LDREX, STREX and their byte and halfword forms (DDI 0553B.z section
    /// B9.2).
    fn exclusive(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let exclusive = load_store::exclusive(self, op1, op2)?;
        self.run_exclusive(bus, exclusive)
    }

    /// Do an exclusive access as far as the local monitor allows it.
    fn run_exclusive(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        exclusive: load_store::Exclusive,
    ) -> Exec {
        // Those to the private peripheral bus "do not update the internal
        // local exclusive monitor", and a store always succeeds (100230
        // 0004-00 section C.9).
        let ppb = (PPB_FIRST..=PPB_LAST).contains(&exclusive.addr);
        let mut tagged = if ppb { Some(exclusive.size) } else { self.exclusive };
        let effect = exclusive.run(self, &mut tagged);
        if !ppb {
            self.exclusive = tagged;
        }
        let effect = effect?;
        self.effect(bus, effect)
    }

    /// LDA, STL, LDAEX, STLEX and their byte and halfword forms (DDI 0553B.z
    /// sections C2.4.68 to C2.4.73 and C2.4.216 to C2.4.221).
    ///
    /// They also order the accesses around them. The model does every access
    /// in program order, so there is nothing to add.
    fn acquire_or_release(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let load = op1 & 0x10 != 0;
        let exclusive = op2 & 0x40 != 0;
        let (n, t, d) = ((op1 & 0xF) as usize, (op2 >> 12) as usize, (op2 & 0xF) as usize);
        let size = match op2 >> 4 & 3 {
            0b00 => Size::Byte,
            0b01 => Size::Half,
            _ => Size::Word,
        };
        // Only a store-release exclusive has a register in bits 3 to 0.
        let ones = if exclusive && !load { 0xF00 } else { 0xF0F };
        if op2 & ones != ones {
            return Err(self.unpredictable("a load-acquire or store-release with a (1) bit clear"));
        }
        if exclusive {
            let exclusive = load_store::Exclusive::new(self, load, size, n, 0, t, d)?;
            return self.run_exclusive(bus, exclusive);
        }
        if t == SP || t == PC || n == PC {
            return Err(self.unpredictable("a load-acquire or store-release with SP or PC"));
        }
        let addr = self.reg(n);
        // MemO[] asks for an aligned address (section E2.1.297).
        if !addr.is_multiple_of(size.bytes()) {
            return Err(self.raise(Raised::Unaligned, "an unaligned load-acquire or store-release"));
        }
        let access = if load {
            Access::load(t, addr, size, None)
        } else {
            Access::store(addr, size, self.reg(t))
        };
        self.leave(bus, access)
    }

    /// TT and TTT: what the MPU permits at an address, as TT_RESP (DDI
    /// 0553B.z sections C2.4.254 and D1.2.269).
    ///
    /// TTA and TTAT are UNDEFINED outside Secure state, and the fields about
    /// the Security Extension are zero.
    fn test_target(&mut self, op1: u32, op2: u32) -> Exec {
        let (n, d) = ((op1 & 0xF) as usize, (op2 >> 8 & 0xF) as usize);
        if op2 & 0x80 != 0 {
            return Err(self.undefined());
        }
        if op2 & 0x3F != 0 {
            return Err(self.unpredictable("TT or TTT with a (0) bit set"));
        }
        if d == SP || d == PC || n == PC {
            return Err(self.unpredictable("TT or TTT into SP or PC, or of PC"));
        }
        // The MPU has no model, so it is off. Then every address can be read
        // and written, with privilege or without, and is in no region
        // (sections E2.1.102, DefaultPermissions(), and E2.1.306,
        // MPUCheck()). Unprivileged code is told nothing (section E2.1.408,
        // TTResp()).
        let response = if self.npriv { 0 } else { TT_RESP_RW | TT_RESP_R };
        self.set_reg(d, response);
        Ok(cycles::PLAIN)
    }

    /// Branches and miscellaneous control (DDI 0553B.z section C2.3.4).
    fn branch_or_control(&mut self, op1: u32, op2: u32) -> Exec {
        let op = op1 >> 4 & 0x7F;
        let branched = |taken| Ok(cycles::PLAIN + if taken { cycles::REFILL } else { 0 });
        match op2 >> 12 & 0b101 {
            // BL.
            0b101 => {
                integer::branch_with_link(self, op1, op2);
                branched(true)
            }
            0b001 => branched(integer::wide_branch(self, op1, op2)),
            // UDF.W.
            _ if op2 >> 12 & 0b111 == 0b010 && op == 0b111_1111 => Err(self.undefined()),
            0b000 if op & 0b011_1000 != 0b011_1000 => {
                branched(integer::wide_branch(self, op1, op2))
            }
            0b000 => match op {
                0b011_1000 | 0b011_1001 => self.msr(op1, op2),
                0b011_1010 => self.hint32(op1, op2),
                0b011_1011 => self.misc_control(op2),
                0b011_1110 | 0b011_1111 => self.mrs(op2),
                _ => Err(self.undefined()),
            },
            _ => Err(self.undefined()),
        }
    }

    /// The 32-bit hints (DDI 0553B.z section C2.3.4.1).
    fn hint32(&mut self, op1: u32, op2: u32) -> Exec {
        if op2 >> 8 & 7 != 0 {
            return Err(self.undefined());
        }
        if op1 & 0xF != 0xF || op2 & 0x2000 != 0 {
            return Err(self.unpredictable("a 32-bit hint with a (1) bit clear or a (0) bit set"));
        }
        self.hint(op2 & 0xFF)
    }

    /// The barriers and CLREX (DDI 0553B.z section C2.3.4.2).
    fn misc_control(&mut self, op2: u32) -> Exec {
        match op2 >> 4 & 0xF {
            // DSB, SSBB and PSSBB, and DMB: with one core and no caches
            // there is nothing to wait for.
            0b0100 | 0b0101 => Ok(cycles::PLAIN),
            // ISB.
            0b0110 => Ok(cycles::PLAIN + cycles::REFILL),
            0b0010 => {
                self.exclusive = None;
                Ok(cycles::PLAIN)
            }
            _ => Err(self.undefined()),
        }
    }

    /// `value` with only the bits that a priority implements.
    fn priority_bits(&self, value: u32) -> u8 {
        value as u8 & !(0xFFu32 >> self.config.priority_bits) as u8
    }

    /// MSR (DDI 0553B.z section C2.4.126).
    fn msr(&mut self, op1: u32, op2: u32) -> Exec {
        let n = (op1 & 0xF) as usize;
        let sysm = op2 & 0xFF;
        let mask = op2 >> 10 & 3;
        if n == SP || n == PC || mask == 0 || op2 & 0x2300 != 0 || op1 & 0x10 != 0 {
            return Err(self.unpredictable("MSR with SP, PC, or a reserved field"));
        }
        let value = self.reg(n);
        match sysm {
            // Only the views that include APSR write it: N, Z, C, V and Q
            // with bit 1 of the mask, the GE bits with bit 0, which needs the
            // DSP extension.
            sysm::APSR..=sysm::XPSR => {
                if mask & 1 != 0 && !self.config.dsp {
                    return Err(self.unpredictable("MSR of the GE bits without the DSP extension"));
                }
                let bits =
                    if mask & 2 != 0 { NZCVQ } else { 0 } | if mask & 1 != 0 { dsp::GE } else { 0 };
                self.apsr = self.apsr & !bits | value & bits;
            }
            _ if mask != 0b10 => {
                return Err(self.unpredictable("MSR with a mask for another register"));
            }
            // IPSR and EPSR cannot be written.
            sysm::IPSR..=sysm::IEPSR => {}
            _ => {
                self.check_special_register(sysm)?;
                // Unprivileged writes are ignored.
                if !self.npriv {
                    self.write_special_register(sysm, value);
                }
            }
        }
        Ok(cycles::PLAIN)
    }

    /// Write MSP, PSP, CONTROL or a mask register, as privileged code.
    fn write_special_register(&mut self, sysm: u32, value: u32) {
        match sysm {
            sysm::MSP => self.msp = value & !3,
            sysm::PSP => self.psp = value & !3,
            sysm::PRIMASK => self.primask = value & 1 != 0,
            sysm::BASEPRI => self.basepri = self.priority_bits(value),
            // BASEPRI_MAX only raises the priority it masks to.
            sysm::BASEPRI_MAX => {
                let new = self.priority_bits(value);
                if new != 0 && (new < self.basepri || self.basepri == 0) {
                    self.basepri = new;
                }
            }
            sysm::FAULTMASK => self.faultmask = value & 1 != 0,
            _ => {
                self.npriv = value & 1 != 0;
                self.spsel = value & 2 != 0;
                self.fpca = self.config.fpu && value & 4 != 0;
            }
        }
    }

    /// Whether MRS and MSR know the special register `sysm`, other than the
    /// views of xPSR.
    fn check_special_register(&self, sysm: u32) -> Result<(), ComponentFault> {
        match sysm {
            sysm::MSP | sysm::PSP | sysm::PRIMASK..=sysm::CONTROL => Ok(()),
            sysm::MSPLIM | sysm::PSPLIM => Err(self.unsupported("MSPLIM and PSPLIM")),
            _ if sysm & sysm::NON_SECURE != 0 => {
                Err(self
                    .unsupported("a register of the Non-secure state, of the Security Extension"))
            }
            _ => Err(self.unpredictable("MRS or MSR of an unknown register")),
        }
    }

    /// MRS (DDI 0553B.z section C2.4.125).
    fn mrs(&mut self, op2: u32) -> Exec {
        let d = (op2 >> 8 & 0xF) as usize;
        let sysm = op2 & 0xFF;
        if d == SP || d == PC || op2 & 0x2000 != 0 {
            return Err(self.unpredictable("MRS into SP or PC, or with a (0) bit set"));
        }
        let value = match sysm {
            // The views of xPSR: bit 2 of SYSm leaves out APSR. EPSR reads as
            // zero, and IPSR is zero in Thread mode.
            sysm::APSR..=sysm::XPSR => self.apsr,
            sysm::IPSR..=sysm::IEPSR => 0,
            _ => {
                self.check_special_register(sysm)?;
                match sysm {
                    sysm::CONTROL => self.control(),
                    // An unprivileged read of a stack pointer or a mask
                    // returns 0.
                    _ if self.npriv => 0,
                    sysm::MSP => self.msp,
                    sysm::PSP => self.psp,
                    sysm::PRIMASK => u32::from(self.primask),
                    sysm::FAULTMASK => u32::from(self.faultmask),
                    // BASEPRI and BASEPRI_MAX.
                    _ => u32::from(self.basepri),
                }
            }
        };
        self.set_reg(d, value);
        Ok(cycles::PLAIN)
    }

    // ---- the floating-point extension ----

    /// An instruction in the coprocessor space, `op1` and `op2` its
    /// halfwords (DDI 0553B.z sections C2.3.1 and C2.3.7). The model has no
    /// coprocessor but the FPU, as CP10 and CP11: the instructions of any
    /// other raise a NOCP UsageFault, and so do the FPU's while CPACR denies
    /// access to it.
    fn coprocessor(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let op = op1 >> 4 & 0x3F;
        if matches!(op, 0b00_0000 | 0b00_0001 | 0b11_0000..=0b11_1111) {
            return Err(self.undefined());
        }
        // VLSTM and VLLDM are UNDEFINED outside Secure state, which comes
        // before a NOCP UsageFault (I_GGMG).
        if op1 & 0xFFA0 == 0xEC20 && op2 >> 8 & 0xF == 0b1010 {
            return Err(self.undefined());
        }
        if !self.config.fpu || op2 >> 9 & 7 != 0b101 {
            return Err(self.fault("an instruction for a coprocessor the core does not have"));
        }
        match self.scs.cp10() {
            0b11 => {}
            0b01 if !self.npriv => {}
            0b10 => {
                return Err(self.unpredictable("a floating-point instruction with CPACR reserved"));
            }
            _ => return Err(self.fault("a floating-point instruction while CPACR denies access")),
        }
        match op {
            0b10_0000..=0b10_1111 if op2 & 0x10 == 0 => {
                Err(self.unsupported("floating-point data processing, which is not modelled yet"))
            }
            // Bit 12, T, selects only data processing.
            _ if op1 & 0x1000 != 0 => Err(self.undefined()),
            0b00_0100 | 0b00_0101 => {
                float::transfer64(self, op1, op2)?;
                Ok(cycles::PLAIN)
            }
            0b00_0010..=0b01_1111 => {
                let access = float::load_or_store(self, op1, op2)?;
                self.leave(bus, access)
            }
            _ => {
                float::transfer32(self, op1, op2)?;
                Ok(cycles::PLAIN)
            }
        }
    }
}

impl Thumb2 for Cpu {
    type Trap = ComponentFault;

    fn reg(&self, n: usize) -> u32 {
        Cpu::reg(self, n)
    }

    fn set_reg(&mut self, n: usize, value: u32) {
        match n {
            0..=12 => self.r[n] = value,
            // Bits [1:0] of SP are RES0.
            SP if self.spsel => self.psp = value & !3,
            SP => self.msp = value & !3,
            LR => self.lr = value,
            _ => unreachable!("PC is written by branches"),
        }
    }

    fn at(&self) -> u32 {
        self.at
    }

    fn pc(&self) -> u32 {
        self.pc
    }

    fn apsr(&self) -> u32 {
        self.apsr
    }

    fn apsr_mut(&mut self) -> &mut u32 {
        &mut self.apsr
    }

    fn s(&mut self) -> &mut [u32; 32] {
        &mut self.s
    }

    fn fpscr(&mut self) -> &mut u32 {
        &mut self.fpscr
    }

    fn has_dsp(&self) -> bool {
        self.config.dsp
    }

    /// CCR has no model, and resets to zero but for STKALIGN.
    fn div_0_trp(&self) -> bool {
        false
    }

    /// Any fault stops the run, whatever it is.
    fn raise(&self, _: Raised, why: &'static str) -> ComponentFault {
        self.fault(why)
    }

    /// The first floating-point instruction of a context sets CONTROL.FPCA,
    /// and loads FPSCR from FPDSCR (DDI 0553B.z section E2.1.127,
    /// ExecuteFPCheck()), all of it and not only FPDSCR's fields, as ARMv7-M
    /// does. FPDSCR resets to zero, and FPCCR.ASPEN, which asks for this, to
    /// 1. Neither register can be written, as they have no model.
    fn fp_begin(&mut self) -> Result<(), ComponentFault> {
        if !self.fpca {
            self.fpscr = 0;
            self.fpca = true;
        }
        Ok(())
    }

    fn branch_to(&mut self, addr: u32) {
        self.pc = addr & !1;
    }

    /// Bit 0 becomes the T bit: without it the next instruction raises an
    /// INVSTATE UsageFault. An EXC_RETURN value returns from an exception in
    /// Handler mode only (DDI 0553B.z, BXWritePC()).
    fn bx_write_pc(&mut self, addr: u32) {
        self.thumb = addr & 1 != 0;
        self.branch_to(addr);
    }

    /// Device memory is Execute Never. A fetch from it raises an IACCVIOL
    /// MemManage fault (DDI 0553B.z section B8.1).
    fn check_fetch(&self, addr: u32) -> Result<(), ComponentFault> {
        if device(addr) {
            return Err(self.fault("a fetch from an Execute Never region"));
        }
        Ok(())
    }

    fn load<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<u32, B::Io>, ComponentFault> {
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            let offset = self.ppb_access(addr, size, user)?;
            return self.scs.read(offset).map(Answer::Now);
        }
        bus.read(addr, size, cycle)
    }

    fn store<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, ComponentFault> {
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            let offset = self.ppb_access(addr, size, user)?;
            return self.scs.write(offset, value, self.at).map(Answer::Now);
        }
        bus.write(addr, size, value, cycle)
    }

    fn preserved(&mut self) {
        unreachable!("no exception leaves the floating-point state to be saved");
    }
}
