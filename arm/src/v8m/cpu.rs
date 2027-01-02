//! An ARMv8-M core with the Main Extension, as the Cortex-M33 implements
//! it: the Thumb-2 instruction set and the ARMv8-M exception model.
//!
//! With the DSP extension, the floating-point extension, FPv5-SP, the
//! Security Extension, which [`Security`] describes, and the coprocessors that
//! a chip adds: see [`Coprocessor`](super::Coprocessor).
//!
//! Instruction semantics follow the ARMv8-M Architecture Reference Manual
//! (DDI 0553B.z), and what it leaves to the implementation the Cortex-M33
//! Technical Reference Manual (100230 0004-00).
//!
//! What the architecture calls UNPREDICTABLE is a fault here, not a guess.
//! So is every instruction and feature not modelled yet: it faults, naming
//! what it is. A fault that the architecture raises is raised as a UsageFault,
//! BusFault or MemManage fault, or escalates to a HardFault.
//!
//! Cycle counts are provisional. 100230 0004-00 gives none, and none are
//! measured: see [`cycles`].

use std::convert::Infallible;

mod calls;
mod coprocessor;
mod entry;
mod exceptions;
mod exit;
mod fp;
mod protection;
mod security;

use microsim_core::FindingKind;

use super::coprocessor::{Port, Present};
use super::monitor::{GlobalMonitor, Reservation, Stored};
use super::mpu::is_device;
use super::priority::{StateMasks, Target};
use super::scs::{self, Scs};
use super::security::{Security, SpecialRegisters};
use crate::deep_sleep::DeepSleep;
use crate::dwt::{self, Dwt};
use crate::faults::{Fault, Violation};
use crate::fp_flags::FpOutput;
use crate::mcu::Pause;
use crate::nvic::Masks;
use crate::step::{self, Cx, Finished, Stepping, Waiting};
use crate::thumb2::float::Timing;
use crate::thumb2::it::ItState;
use crate::thumb2::memory::{Access, Split, Then};
use crate::thumb2::{
    Effect, LR, PC, Raised, SP, Thumb2, basic, dsp, fetch, float, integer, it, load_store, memory,
};
use crate::{Answer, Bus, ComponentFault, Cycles, Rights, Size, all};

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
    /// From the request of an exception to the first instruction of its
    /// handler (100166 0001-04 section 3.9.2, as for the other exceptions).
    pub const ENTRY: Cycles = 12;
    /// The instruction that returns from an exception, with unstacking.
    pub const RETURN: Cycles = 10;
    /// From an instruction that returns from an exception to the first
    /// instruction of the next handler, when the core goes straight there.
    pub const TAIL_CHAIN: Cycles = 6;
    /// A floating-point multiply that accumulates, fused or not (100166
    /// 0001-04 table 7-1, as for VDIV and VSQRT).
    pub const FP_ACCUMULATE: Cycles = 3;
    /// VDIV and VSQRT.
    pub const FP_DIVIDE: Cycles = 14;
    /// Exception entry that stacks the floating-point state too, with lazy
    /// stacking off.
    pub const FP_ENTRY: Cycles = 29;
    /// The return that unstacks the floating-point state too.
    pub const FP_RETURN: Cycles = 27;
    /// What stacking r4 to r11 adds to an exception entry, and unstacking them
    /// to a return: one for each word.
    pub const CALLEE: Cycles = 9;
    /// The lazy save of the floating-point state, as the STM32F303RET6's
    /// Cortex-M4 takes.
    pub const PRESERVE: Cycles = 19;
}

/// What CPUID reads as (100230 0003-00 and 0004-00, both table B2-1, and for
/// r1p0 the RP2350's datasheet table 206).
///
/// The revisions differ in their errata: r0p3 clears the floating-point state
/// on a return from an inactive handler (SDEN-756493 v14, erratum 937163), if
/// it has the Security Extension.
pub mod cpuid {
    pub const CORTEX_M33_R0P3: u32 = 0x410F_D213;
    pub const CORTEX_M33_R0P4: u32 = 0x410F_D214;
    pub const CORTEX_M33_R1P0: u32 = 0x411F_D210;
}

/// Options a chip vendor chooses when it builds an ARMv8-M core, and how
/// the emulator should treat it.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// External interrupts, 1 to [`MAX_IRQS`](crate::nvic::MAX_IRQS).
    pub irq_count: u32,
    /// What CPUID reads as, which also selects the core's errata: see
    /// [`cpuid`].
    pub cpuid: u32,
    /// Implemented bits of each priority, 3 to 8 (100230 0004-00 section
    /// A1.3).
    pub priority_bits: u32,
    /// The address of the vector table after reset, which the chip gives the
    /// core on its INITNSVTOR input (PM0264 rev 8, "Vector table"), or
    /// INITSVTOR for the Secure state.
    pub init_vtor: u32,
    /// SysTick's reference clock, as a divider of the core clock. `None`
    /// if the chip has none, so SysTick always counts the core clock, or if
    /// [`Config::systick_calib`] has NOREF clear and so says that there is one,
    /// which has no model then: counting it stops the run. One that is not such
    /// a fraction is a clock domain that the chip gives the core with
    /// [`Chip::core_count`](microsim_core::chip::Chip::core_count), and
    /// counts in its place.
    pub systick_divider: Option<u32>,
    /// What SYST_CALIB reads as.
    pub systick_calib: u32,
    /// What DWT_CTRL resets to, of which bits 31 to 24 say what the Data
    /// Watchpoint and Trace unit has. `None` has the unit, and DEMCR, stop the
    /// run.
    pub dwt_ctrl: Option<u32>,
    /// Whether the core has the DSP extension.
    pub dsp: bool,
    /// Whether the core has the floating-point extension, FPv5-SP.
    pub fpu: bool,
    /// The regions of the MPU, of which each Security state has one: 0, 4, 8,
    /// 12 or 16, where 0 is no MPU (100230 0004-00 section B3.1).
    pub mpu_regions: u32,
    /// The Security Extension, and the states that the core has.
    pub security: Security,
    /// Makes the coprocessors that the chip adds to the core, CP0 to CP7.
    /// `Vec::new` for none. See also [`Cpu::with_coprocessors`].
    pub coprocessors: fn() -> Vec<Port>,
    /// The chip's global exclusive monitor, for exclusive accesses to shareable
    /// memory, and for all with ACTLR.EXTEXCLALL set. Without one both stop the
    /// run.
    pub global_monitor: Option<GlobalMonitor>,
    /// Stop the run with [`ComponentFault::HardFault`] instead of running the
    /// HardFault handler, including for a fault that escalates to it. For
    /// machines without a vector table, and for finding the cause of a
    /// HardFault.
    pub stop_on_hard_fault: bool,
    /// Whether the chip around the core models deep sleep, which stops the
    /// core's clock: see [`crate::deep_sleep`]. Without it, going into deep
    /// sleep is a fault, as it has to be on a core with no chip around it.
    pub deep_sleep: bool,
    /// Whether the peripherals hear of sleep that is not deep too, in which
    /// SysTick counts on: see [`crate::deep_sleep`]. It needs `deep_sleep`.
    pub hears_sleep: bool,
}

impl Config {
    /// A Cortex-M33 r0p4, as ST builds it into the STM32U5: CPUID
    /// 0x410F_D214 (100230 0004-00 table B2-1), 4 priority bits (RM0456 rev
    /// 7 section 22.1), the DSP extension, the FPU
    /// and an MPU of 8 regions (section 3.7.1). It is without the Security
    /// Extension and coprocessors. Its vector table is at address
    /// 0, and it has 32 interrupts and no SysTick reference clock, until the
    /// chip says otherwise.
    pub fn cortex_m33() -> Config {
        Config {
            irq_count: 32,
            cpuid: cpuid::CORTEX_M33_R0P4,
            priority_bits: 4,
            init_vtor: 0,
            systick_divider: None,
            // NOREF: no reference clock. SKEW: no exact 10 ms value.
            systick_calib: 0xC000_0000,
            // Four comparators, with trace.
            dwt_ctrl: Some(0x4000_0000),
            dsp: true,
            fpu: true,
            mpu_regions: 8,
            security: Security::Absent,
            coprocessors: Vec::new,
            global_monitor: None,
            stop_on_hard_fault: false,
            deep_sleep: false,
            hears_sleep: false,
        }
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
    /// The registers of the Non-secure state, as the Secure one sees them,
    /// have this bit set.
    pub const NON_SECURE: u32 = 0x80;
    pub const MSP_NS: u32 = NON_SECURE | MSP;
    pub const PSP_NS: u32 = NON_SECURE | PSP;
    pub const MSPLIM_NS: u32 = NON_SECURE | MSPLIM;
    pub const PSPLIM_NS: u32 = NON_SECURE | PSPLIM;
    pub const PRIMASK_NS: u32 = NON_SECURE | PRIMASK;
    pub const BASEPRI_NS: u32 = NON_SECURE | BASEPRI;
    pub const FAULTMASK_NS: u32 = NON_SECURE | FAULTMASK;
    pub const CONTROL_NS: u32 = NON_SECURE | CONTROL;
    pub const SP_NS: u32 = 0x98;
}

/// The N, Z, C, V and Q bits of APSR.
const NZCVQ: u32 = 0xF800_0000;

/// The private peripheral bus: the core's own address range, which the
/// chip's bus never sees.
const PPB_FIRST: u32 = 0xE000_0000;
const PPB_LAST: u32 = 0xE00F_FFFF;

/// Where the part of the private peripheral bus starts that is outside the
/// core, and so the chip's: accesses there "Appear as APB transactions on the
/// EPPB interface of the processor" (100230 0004-00 section B1.4). ST's DBGMCU
/// is there.
const EXTERNAL_PPB_FIRST: u32 = 0xE004_4000;

/// The fault of an access to the private peripheral bus that nothing answers.
const NOTHING_ON_THE_PPB: ComponentFault = ComponentFault::Unmodelled {
    what: "the private peripheral bus outside the System Control Space",
};

/// What an access to the external private peripheral bus gave: where the chip
/// has nothing, the fault says what the address is.
fn external_answer<T>(answer: Result<T, ComponentFault>) -> Result<T, Trap> {
    Ok(answer.map_err(|fault| match fault {
        ComponentFault::BadDataAddress { .. } => NOTHING_ON_THE_PPB,
        fault => fault,
    })?)
}

/// The payload that LR gets in a call from Secure to Non-secure code, with
/// bit 0 set (DDI 0553B.z section D1.2.98).
const FNC_RETURN: u32 = 0xFEFF_FFFF;

/// Why an instruction or an exception entry raises an STKOF UsageFault.
const BELOW_LIMIT: &str = "SP below its limit";

/// Why an unaligned access to Device memory raises an UNALIGNED UsageFault.
const UNALIGNED_DEVICE: &str = "an unaligned access to Device memory";

/// The FPU's number as a coprocessor.
const FPU: u32 = 10;

/// The secure gateway instruction, SG (DDI 0553B.z section C2.4.180). It is
/// where Non-secure code may enter Secure memory.
const SG: (u16, u16) = (0xE97F, 0xE97F);

/// Why an instruction did not finish normally.
#[derive(Clone, Debug)]
pub(crate) enum Trap {
    /// Stop the run.
    Fault(ComponentFault),
    /// The architecture raises a fault, for the reason given.
    Raise(Fault, &'static str),
    /// As [`Trap::Raise`], for the Secure state to handle or for the Non-secure
    /// one, whichever the core is in.
    RaiseIn { secure: bool, fault: Fault, why: &'static str },
    /// SVC: a supervisor call.
    Svc,
    /// Take this exception, for a fault that is recorded already.
    Take(Target),
    /// Run the instruction again, after the access it left, which takes
    /// these cycles: the lazy save of the floating-point state.
    Restart(Cycles),
}

impl From<ComponentFault> for Trap {
    fn from(fault: ComponentFault) -> Trap {
        Trap::Fault(fault)
    }
}

type Exec = Result<Cycles, Trap>;

/// What an instruction leaves for after it: a change of the mode or of the
/// Security state, or accesses that go with one.
#[derive(Clone, Copy, Debug)]
enum Transition {
    /// It branched to this EXC_RETURN value.
    ExceptionReturn(u32),
    /// It branched to FNC_RETURN: return to the Secure code that called.
    FunctionReturn,
    /// BLXNS: call the Non-secure function at this address.
    Call(u32),
    /// VLSTM and VLLDM: store or load the floating-point state here.
    FpStore(u32),
    FpLoad(u32),
    /// A coprocessor of the chip accesses the bus.
    Coprocessor(coprocessor::Accesses),
}

/// How the core sleeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sleep {
    /// WFI, or sleep-on-exit: until an exception would preempt, with
    /// PRIMASK ignored.
    Interrupt,
    /// WFE: until an event, or an exception that preempts.
    Event,
    /// The coprocessor on this port stalls an instruction: until this cycle,
    /// or an exception that preempts. Without a cycle, only the latter ends it.
    Stall { until: Option<u64>, port: usize },
}

/// What is left of a step that [`Cpu::begin`] could not finish.
#[derive(Clone, Debug)]
enum Slow {
    /// Take this exception.
    Exception(Target),
    /// The bus left the instruction's fetch to whoever runs the core:
    /// fetch it and run it.
    Fetch,
    /// The instruction ran, with this result: do its access, if it left
    /// one, and deal with its outcome.
    Finish(Exec),
}

#[derive(Debug)]
pub struct Cpu {
    /// r0 to r12.
    pub r: [u32; 13],
    pub lr: u32,
    /// The address of the next instruction.
    pub pc: u32,
    pub(super) msp: u32,
    pub(super) psp: u32,
    /// MSPLIM and PSPLIM: how low each stack pointer may go.
    pub(super) msplim: u32,
    pub(super) psplim: u32,
    /// The instruction being executed wrote a value below the limit to SP,
    /// which did not happen.
    overflowed: bool,
    /// The condition flags in bits 31 to 28, Q in bit 27, and with the DSP
    /// extension GE in bits 19 to 16. Everything else is zero.
    pub apsr: u32,
    /// The number of the exception being handled; 0 in Thread mode.
    pub ipsr: u32,
    /// EPSR.T: clear after a branch to an address without bit 0, which
    /// makes the next instruction raise an INVSTATE UsageFault.
    pub(super) thumb: bool,
    /// The IT block being run.
    pub(super) itstate: ItState,
    pub primask: bool,
    /// BASEPRI, with its unimplemented low bits clear.
    basepri: u8,
    pub(super) faultmask: bool,
    /// The local exclusive monitor: the size of the last LDREX while it is
    /// in its Exclusive Access state. It "does not hold any physical
    /// address" (100230 0004-00 section B1.5).
    exclusive: Option<Size>,
    /// What the chip's global exclusive monitor tracks for the core. Neither
    /// CLREX nor an exception changes it.
    reservation: Option<Reservation>,
    /// CONTROL.SPSEL: Thread mode uses the process stack.
    pub(super) spsel: bool,
    /// CONTROL.nPRIV: Thread mode is unprivileged.
    pub(super) npriv: bool,
    /// CONTROL.FPCA: the floating-point state belongs to the code running.
    pub(super) fpca: bool,
    /// CONTROL.SFPA: the floating-point state is that of Secure code. Clear
    /// unless the core is in Secure state.
    pub(super) sfpa: bool,
    /// The special registers of the Security state that the core is not in.
    pub(super) other: SpecialRegisters,
    /// S0 to S31, the registers of the floating-point extension. D0 to D15
    /// are pairs of them: `S<2n>` is the low half of `D<n>`.
    pub s: [u32; 32],
    /// The peripheral that hears FPSCR's flags, which the chip sets up: see
    /// [`crate::fp_flags`].
    pub(crate) fp_output: Option<FpOutput>,
    /// FPSCR, the floating-point status and control register.
    pub fpscr: u32,
    sleep: Option<Sleep>,
    /// The coprocessors that the chip adds.
    coprocessors: Vec<Port>,
    /// One of them has requested the NMI.
    nmi: bool,
    /// What one of them has found, which the chip is to be told after the
    /// instruction.
    pub(crate) finding: Option<(FindingKind, &'static str)>,
    /// The chip is being told, and the core waits for that.
    pub(crate) reporting: bool,
    /// Where the core stands in deep sleep, if it sleeps that way.
    pub(crate) deep_sleep: Option<DeepSleep>,
    /// The event register of WFE and SEV.
    event: bool,
    /// SEV was executed since the chip last asked: its other core is to get the
    /// event too.
    pub(crate) event_sent: bool,
    /// The access before which the instruction in progress lets the chip's
    /// other core go first.
    pub(crate) paused: Option<Pause>,
    /// AIRCR.SYSRESETREQ was written: the chip is to be asked for a reset
    /// after the instruction.
    pub(crate) reset_requested: bool,
    /// The System Control Space.
    pub scs: Scs,
    pub(crate) config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// What the instruction being executed does past its own work.
    transition: Option<Transition>,
    /// The address of the instruction before it.
    last: u32,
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

impl Cpu {
    /// A core whose registers are all zero, apart from LR. On hardware,
    /// everything but LR, the stack pointer, PC and the special registers is
    /// UNKNOWN at reset (DDI 0553B.z, TakeReset()).
    ///
    /// Panics if two of the coprocessors have the same number, or one has a
    /// number past 7.
    pub fn new(config: Config) -> Cpu {
        Cpu::with_coprocessors(config, (config.coprocessors)())
    }

    /// A core as [`Cpu::new`] makes it, with `coprocessors` in place of those
    /// of its [`Config`], for a chip whose coprocessors share something with
    /// the rest of it. It panics for the same.
    pub fn with_coprocessors(config: Config, coprocessors: Vec<Port>) -> Cpu {
        let present = Present::new(&coprocessors);
        Cpu {
            r: [0; 13],
            lr: 0xFFFF_FFFF,
            pc: 0,
            msp: 0,
            psp: 0,
            msplim: 0,
            psplim: 0,
            overflowed: false,
            apsr: 0,
            ipsr: 0,
            thumb: true,
            itstate: ItState::default(),
            primask: false,
            basepri: 0,
            faultmask: false,
            exclusive: None,
            reservation: None,
            spsel: false,
            npriv: false,
            fpca: false,
            sfpa: false,
            other: SpecialRegisters::default(),
            s: [0; 32],
            fpscr: 0,
            fp_output: None,
            sleep: None,
            coprocessors,
            nmi: false,
            finding: None,
            reporting: false,
            deep_sleep: None,
            event: false,
            event_sent: false,
            paused: None,
            reset_requested: false,
            scs: Scs::with_coprocessors(config, present),
            config,
            now: 0,
            at: 0,
            transition: None,
            last: 0,
            access: None,
            slow: None,
            waiting: None,
            id: step::next_id(),
        }
    }

    /// Reset: take the main stack pointer and the entry point from the
    /// vector table at [`Config::init_vtor`] (DDI 0553B.z, TakeReset()).
    pub fn reset(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<(), ComponentFault> {
        let (now, id, fp_output) = (self.now, self.id, self.fp_output);
        let (dwt, reference) = (self.scs.dwt, self.scs.reference.take());
        let mut coprocessors = std::mem::take(&mut self.coprocessors);
        for port in &mut coprocessors {
            port.coprocessor.reset();
        }
        let new = Cpu::with_coprocessors(self.config, coprocessors);
        *self = Cpu { now, id, fp_output, ..new };
        // The debug logic has its reset at power-on alone.
        self.scs.dwt = dwt;
        if let Some(reference) = reference {
            self.scs.reference_set(reference);
        }
        // SysTick starts out disabled, counting from here.
        self.scs.sync(now);
        let read =
            |bus: &mut dyn Bus<Io = Infallible>, addr| match bus.read(addr, Size::Word, &all, 0)? {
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

    /// Put back what only a power-on reset does, before [`Cpu::reset`].
    pub(crate) fn power_on(&mut self) {
        self.scs.dwt = Dwt::new(self.config.dwt_ctrl);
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

    /// Thread mode can use the process stack. Handler mode uses the main one.
    fn uses_psp(&self) -> bool {
        self.spsel && self.ipsr == 0
    }

    /// Point the stack in use at `value`. Bits \[1:0\] of SP are RES0.
    pub(crate) fn set_sp(&mut self, value: u32) {
        if self.uses_psp() {
            self.psp = value & !3;
        } else {
            self.msp = value & !3;
        }
    }

    /// Whether `sp` is below the limit of the stack in use (DDI 0553B.z
    /// section E2.1.432, ViolatesSPLim()).
    fn below_limit(&self, sp: u32) -> bool {
        let limit = if self.uses_psp() { self.psplim } else { self.msplim };
        self.limit_violated(sp, limit, self.is_secure())
    }

    /// CONTROL.SPSEL of the Secure state, or of the Non-secure one.
    fn spsel_in(&self, secure: bool) -> bool {
        if secure == self.is_secure() { self.spsel } else { self.other.spsel }
    }

    fn spsel_set_in(&mut self, secure: bool, spsel: bool) {
        *(if secure == self.is_secure() { &mut self.spsel } else { &mut self.other.spsel }) = spsel;
    }

    /// The stack pointer that the Secure state, or the Non-secure one, uses in
    /// Thread mode or in Handler mode (section E2.1.281,
    /// LookUpSP_with_security_mode()).
    fn sp_in(&self, secure: bool, thread: bool) -> u32 {
        match (secure == self.is_secure(), thread && self.spsel_in(secure)) {
            (true, true) => self.psp,
            (true, false) => self.msp,
            (false, true) => self.other.psp,
            (false, false) => self.other.msp,
        }
    }

    fn set_sp_in(&mut self, secure: bool, thread: bool, value: u32) {
        let sp = match (secure == self.is_secure(), thread && self.spsel_in(secure)) {
            (true, true) => &mut self.psp,
            (true, false) => &mut self.msp,
            (false, true) => &mut self.other.psp,
            (false, false) => &mut self.other.msp,
        };
        *sp = value & !3;
    }

    /// The limit of that stack pointer.
    fn splim_in(&self, secure: bool, thread: bool) -> u32 {
        match (secure == self.is_secure(), thread && self.spsel_in(secure)) {
            (true, true) => self.psplim,
            (true, false) => self.msplim,
            (false, true) => self.other.psplim,
            (false, false) => self.other.msplim,
        }
    }

    /// Whether `sp` is below `limit`, that of a stack pointer of the Secure
    /// state or the Non-secure one.
    fn limit_violated(&self, sp: u32, limit: u32, secure: bool) -> bool {
        sp < limit && !(self.scs.stkofhfnmign(secure) && self.asks_negative_priority(secure))
    }

    fn privileged(&self) -> bool {
        self.ipsr != 0 || !self.npriv
    }

    /// Whether the Secure state, or the Non-secure one, is privileged in the
    /// mode that the core is in: each has its own CONTROL.nPRIV.
    fn privileged_in(&self, secure: bool) -> bool {
        self.privileged_as(secure, self.ipsr == 0)
    }

    /// As [`Cpu::privileged_in`], in Thread mode or in Handler mode.
    fn privileged_as(&self, secure: bool, thread: bool) -> bool {
        let npriv = if secure == self.is_secure() { self.npriv } else { self.other.npriv };
        !thread || !npriv
    }

    pub fn msp(&self) -> u32 {
        self.msp
    }

    pub fn psp(&self) -> u32 {
        self.psp
    }

    /// CONTROL: bit 0 nPRIV, bit 1 SPSEL, bit 2 FPCA, and in Secure state
    /// bit 3 SFPA.
    pub fn control(&self) -> u32 {
        u32::from(self.npriv)
            | u32::from(self.spsel) << 1
            | u32::from(self.fpca) << 2
            | u32::from(self.sfpa) << 3
    }

    /// xPSR: the flags, the exception number, the T bit, and ITSTATE in
    /// EPSR's IT bits.
    pub fn xpsr(&self) -> u32 {
        self.apsr | self.ipsr | u32::from(self.thumb) << 24 | self.itstate.epsr()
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

    /// The rules for where an instruction may access memory, but for what the
    /// MPU and the attribution units permit a store, which has each of its
    /// words checked.
    ///
    /// "An unaligned or multi-word access that crosses a 0.5GB memory region
    /// boundary is UNPREDICTABLE" (DDI 0553B.z R_DNBD), and "Any unaligned
    /// access to Device memory generates an UNALIGNED UsageFault"
    /// (R_CSKG). With CCR.UNALIGN_TRP set, so does any other (D1.2.9).
    fn access_check(&self, access: &Access) -> Result<(), Trap> {
        let (first, last) = access.range();
        if first >> 29 != last >> 29 {
            return Err(self.unpredictable("an access across a region boundary"));
        }
        let unaligned =
            access.single().is_some_and(|(addr, size)| !addr.is_multiple_of(size.bytes()));
        if unaligned && self.scs.unalign_trp() {
            let why = "an unaligned access with CCR.UNALIGN_TRP set";
            return Err(self.raise(Raised::Unaligned, why));
        }
        if self.mpu_is_on() {
            return self.mpu_access_check(access, unaligned);
        }
        if unaligned && is_device(first) {
            return Err(self.raise(Raised::Unaligned, UNALIGNED_DEVICE));
        }
        if self.scs.is_restricted() && access.is_load() {
            return protection::granules(first, last)
                .try_for_each(|addr| self.security_check(addr));
        }
        Ok(())
    }

    /// Check an access to the core's own registers. Returns the offset
    /// into the System Control Space, and whether it is to the registers of
    /// the Non-secure state, from [`scs::NON_SECURE_BASE`]. `user` for an
    /// access made as unprivileged code makes it.
    fn ppb_access(&self, addr: u32, size: Size, user: bool) -> Result<(u32, bool), Trap> {
        let non_secure = self.config.security.is_present()
            && (scs::NON_SECURE_BASE..=scs::NON_SECURE_LAST).contains(&addr);
        if !non_secure && !(scs::BASE..=scs::LAST).contains(&addr) {
            return Err(NOTHING_ON_THE_PPB.into());
        }
        let offset = addr & 0xFFF;
        // CPACR, for one: "Privileged access permitted only. Unprivileged
        // accesses generate a fault" (DDI 0553B.z section D1.2.14). It is a
        // BusFault (section B8.2, R_NDML).
        let may_access = !non_secure && self.scs.unprivileged_may_access(offset);
        if (user || !self.privileged()) && !may_access {
            return Err(Trap::Raise(
                Fault::PreciseBusError(addr),
                "an unprivileged access to the System Control Space",
            ));
        }
        if !scs::takes(offset, size, self.config.security) {
            return Err(self.unpredictable(
                "an access to a System Control Space register of a size it does not take",
            ));
        }
        Ok((offset, non_secure))
    }

    /// Check an access to the Data Watchpoint and Trace unit, and return the
    /// offset into it, if `addr` is there. `user` as [`Cpu::ppb_access`] takes
    /// it.
    fn dwt_access(&self, addr: u32, size: Size, user: bool) -> Result<Option<u32>, Trap> {
        if !(dwt::BASE..=dwt::LAST).contains(&addr) {
            return Ok(None);
        }
        self.external_ppb_access(addr, user)?;
        if size != Size::Word {
            return Err(self.unpredictable("an access to the DWT that is not of a word"));
        }
        Ok(Some(addr - dwt::BASE))
    }

    /// Check an access to the external private peripheral bus, at `addr`:
    /// "The PPB space is privileged access only" (100230 0004-00
    /// section B1.4). `user` as [`Cpu::ppb_access`] takes it.
    fn external_ppb_access(&self, addr: u32, user: bool) -> Result<(), Trap> {
        if user || !self.privileged() {
            return Err(Trap::Raise(
                Fault::PreciseBusError(addr),
                "an unprivileged access to the private peripheral bus",
            ));
        }
        Ok(())
    }

    // ---- execution ----

    /// Let time pass until `cycle` without executing anything. Only right
    /// while the core sleeps, or goes round a loop that changes nothing
    /// and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        if self.sleeping() {
            self.scs.dwt.sleep(cycle.saturating_sub(self.now));
        }
        self.now = self.now.max(cycle);
    }

    /// Run until the next instruction boundary: take an exception, or
    /// execute one instruction. Returns the cycles that took. It is 0 if the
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
    /// a fetch or an access the bus could not do at once, an exception,
    /// or a fault.
    pub(crate) fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        self.scs.sync(self.now);
        self.event |= self.scs.nvic.latch();
        let sleep = self.sleep;
        if let Some(sleep) = sleep {
            if !self.wakes() {
                return Some(0);
            }
            if sleep == Sleep::Event {
                self.event = false;
            }
            self.sleep = None;
        }
        // Most steps have nothing pending, and to ask that first saves a tenth
        // of the simulator's instructions.
        if self.scs.has_pending()
            && let Some(target) = self.scs.to_take(self.masks())
        {
            if let Some(Sleep::Stall { port, .. }) = sleep {
                self.cp_abandon(port);
            }
            self.slow = Some(Slow::Exception(target));
            return None;
        }
        self.last = std::mem::replace(&mut self.at, self.pc);
        let result = if self.thumb {
            match fetch::at_once(self, bus) {
                Some(fetched) => fetched.and_then(|(op, op2)| self.execute(bus, op, op2)),
                None => {
                    self.slow = Some(Slow::Fetch);
                    return None;
                }
            }
        } else {
            Err(self.invalid_state())
        };
        match result {
            Ok(cycles) if self.access.is_none() && self.transition.is_none() => {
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
        if self.scs.is_restricted() {
            self.entry_check(op, op2)?;
        }
        self.pc = self.at.wrapping_add(if op2.is_some() { 4 } else { 2 });
        let run = |cpu: &mut Cpu, bus| {
            let apsr = cpu.apsr;
            let result = match op2 {
                Some(op2) => cpu.execute32(bus, u32::from(op), u32::from(op2)),
                None => cpu.execute16(bus, u32::from(op)),
            };
            if std::mem::take(&mut cpu.overflowed) {
                cpu.apsr = apsr;
                return Err(Trap::Raise(Fault::StackOverflow, BELOW_LIMIT));
            }
            result
        };
        if !self.itstate.in_block() {
            return run(self, bus);
        }
        it::check(self, self.itstate, op, op2)?;
        // BKPT and SG are unconditional (DDI 0553B.z sections C2.4.25 and
        // C2.4.180).
        let bkpt = op2.is_none() && op >> 8 == 0xBE;
        let sg = op == SG.0 && op2 == Some(SG.1);
        let result = if !bkpt && !sg && !crate::alu::condition(self.apsr, self.itstate.condition())
        {
            Ok(cycles::PLAIN)
        } else {
            let apsr = self.apsr;
            let result = run(self, bus);
            // 16-bit data processing does not set the flags in an IT block,
            // apart from CMP, CMN and TST.
            if op2.is_none() && it::sets_flags_outside_it_blocks(op) {
                self.apsr = apsr;
            }
            result
        };
        // An instruction that completes, or SVC, moves the block on. One that
        // faults is returned to with ITSTATE as it was.
        // So does one whose transition faults, and otherwise that sets ITSTATE.
        if matches!(result, Ok(_) | Err(Trap::Svc)) && self.transition.is_none() {
            self.itstate.advance();
        }
        result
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
        self.access_check(&access)?;
        self.writeback_check(&access)?;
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
        self.check_loaded_sp()?;
        Ok(access_cycles + if into_pc { cycles::REFILL } else { 0 })
    }

    /// An instruction that would write a value below the limit back to SP
    /// raises an STKOF UsageFault. "No accesses below the stack limit will be
    /// performed" (DDI 0553B.z section B3.21, R_BRCX), and whether those
    /// above it are is IMPLEMENTATION DEFINED: here they are not.
    fn writeback_check(&self, access: &Access) -> Result<(), Trap> {
        let (Access::Load { then, .. }
        | Access::Store { then, .. }
        | Access::Double { then, .. }
        | Access::Multiple { then, .. }
        | Access::Float { then, .. }) = *access
        else {
            return Ok(());
        };
        let Then::SetReg(SP, sp) = then else { return Ok(()) };
        if self.below_limit(sp) {
            return Err(Trap::Raise(Fault::StackOverflow, BELOW_LIMIT));
        }
        // It does not load what is below the limit, and "it is
        // IMPLEMENTATION_DEFINED whether a SPLIM exception is raised"
        // (section C2.4.76).
        if matches!(access, Access::Multiple { load: true, .. }) && self.below_limit(self.sp()) {
            return Err(self.unsupported("a POP that starts below the stack limit"));
        }
        Ok(())
    }

    /// "It is IMPLEMENTATION DEFINED whether stack limit checking is
    /// performed if the SP is the destination register for a load
    /// instruction" (DDI 0553B.z section B3.21, R_BRLT).
    fn check_loaded_sp(&mut self) -> Result<(), Trap> {
        if std::mem::take(&mut self.overflowed) {
            return Err(self.unsupported("a load of an address below the stack limit into SP"));
        }
        Ok(())
    }

    /// The 16-bit instructions (DDI 0553B.z section C2.2.1).
    fn execute16(&mut self, bus: &mut (impl Bus + ?Sized), op: u32) -> Exec {
        match op >> 8 {
            0x47 => self.branch_exchange(op),
            0xB6 => self.state_change(op),
            // Without a debugger attached, BKPT escalates to a HardFault.
            0xBE => Err(Trap::Raise(Fault::Breakpoint, "BKPT without a debugger")),
            0xBF if op & 0xF == 0 => self.hint(op >> 4 & 0xF),
            0xBF => {
                let Some(state) = ItState::start(op) else {
                    return Err(self.unpredictable("IT with an invalid condition"));
                };
                self.itstate = state;
                Ok(cycles::PLAIN)
            }
            0xDF => Err(Trap::Svc),
            _ => basic::execute(self, op, |cpu, effect| cpu.effect(bus, effect)),
        }
    }

    /// BX and BLX (DDI 0553B.z sections C2.4.27 and C2.4.29).
    fn branch_exchange(&mut self, op: u32) -> Exec {
        let m = (op >> 3 & 0xF) as usize;
        // BXNS and BLXNS: "UNDEFINED if executed in Non-secure state, or if
        // the Security Extension is not implemented".
        let non_secure = op & 4 != 0;
        if non_secure && !self.is_secure() {
            return Err(self.undefined());
        }
        if op & 3 != 0 {
            return Err(self.unpredictable("BX or BLX with a (0) bit set"));
        }
        if m == SP || m == PC {
            return Err(self.unpredictable("BX or BLX through SP or PC"));
        }
        let target = self.reg(m);
        // Bit 0 of the target says which state BXNS and BLXNS go to.
        let non_secure = non_secure && target & 1 == 0;
        // Only BX returns (section E2.1.33, BranchCall()).
        match op & (1 << 7) != 0 {
            true if non_secure => return self.non_secure_call(target),
            true => {
                self.lr = self.pc | 1;
                self.thumb = target & 1 != 0;
                self.branch_to(target);
            }
            false if non_secure && !self.is_return(target) => self.non_secure_enter(target),
            false => self.bx_write_pc(target),
        }
        Ok(cycles::PLAIN + cycles::REFILL)
    }

    /// CPS (DDI 0553B.z section C2.4.43). Unprivileged, it does nothing.
    fn state_change(&mut self, op: u32) -> Exec {
        if op & 0xEC != 0x60 || op & 3 == 0 {
            return Err(self.undefined());
        }
        if self.privileged() {
            let disable = op & 0x10 != 0;
            if op & 1 != 0 {
                self.faultmask_set(disable);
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
                    self.go_to_sleep(Sleep::Event)?;
                }
            }
            3 => self.go_to_sleep(Sleep::Interrupt)?,
            // SEV.
            4 => (self.event, self.event_sent) = (true, true),
            _ => {}
        }
        Ok(cycles::PLAIN)
    }

    /// The 32-bit instructions (DDI 0553B.z section C2.3).
    fn execute32(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let class = op1 >> 4 & 0x7F;
        let plain = |()| cycles::PLAIN;
        match op1 >> 11 & 3 {
            0b01 if (op1, op2) == (SG.0.into(), SG.1.into()) => {
                self.secure_gateway();
                Ok(cycles::PLAIN)
            }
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
        self.exclusive_run(bus, exclusive)
    }

    /// Do an exclusive access as far as the local monitor allows it.
    fn exclusive_run(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        exclusive: load_store::Exclusive,
    ) -> Exec {
        // Those to the private peripheral bus "do not update the internal
        // local exclusive monitor", and a store always succeeds (100230
        // 0004-00 section C.9).
        let ppb = (PPB_FIRST..=PPB_LAST).contains(&exclusive.addr);
        let mut tagged = if ppb { Some(exclusive.size) } else { self.exclusive };
        let monitor = self.exclusive_monitor(exclusive.addr)?.filter(|_| !ppb);
        let rights = Rights { secure: self.is_secure(), privileged: self.privileged() };
        let load_store::Exclusive { load, addr, size, status, .. } = exclusive;
        let effect = exclusive.run(self, &mut tagged);
        if !ppb {
            self.exclusive = tagged;
        }
        let mut effect = effect?;
        if let Some(monitor) = monitor {
            let reservation = monitor.reservation(addr, size, rights);
            if load {
                self.reservation = reservation;
                bus.reservation_set(reservation.map(|reserved| reserved.addresses(&monitor)));
            } else if let Effect::Access(Access::Store { then, .. }) = &mut effect {
                self.reservation.take_if(|_| !bus.has_reservation());
                bus.reservation_set(None);
                match GlobalMonitor::store(reservation, &mut self.reservation) {
                    Stored::Succeeds => {}
                    Stored::Unsupported => *then = Then::SetReg(status, 1),
                    Stored::ShotDown => {
                        self.reg_set(status, 1);
                        effect = Effect::Done;
                    }
                }
            }
        }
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
            return self.exclusive_run(bus, exclusive);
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
    /// TTA and TTAT ask the Non-secure state's MPU. They are UNDEFINED outside
    /// Secure state.
    fn test_target(&mut self, op1: u32, op2: u32) -> Exec {
        let (n, d) = ((op1 & 0xF) as usize, (op2 >> 8 & 0xF) as usize);
        let alternate = op2 & 0x80 != 0;
        if alternate && !self.is_secure() {
            return Err(self.undefined());
        }
        if op2 & 0x3F != 0 {
            return Err(self.unpredictable("TT or TTT with a (0) bit set"));
        }
        if d == SP || d == PC || n == PC {
            return Err(self.unpredictable("TT or TTT into SP or PC, or of PC"));
        }
        let addr = self.reg(n);
        let response = self.tt_response(addr, op2 & 0x40 != 0, alternate)?;
        self.reg_set(d, response | self.tt_security(addr, response));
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
            // DSB, SSBB and PSSBB, and DMB: accesses happen in program order,
            // in the sight of another core too, so there is nothing to wait
            // for.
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
            _ if sysm & sysm::NON_SECURE != 0 => self.non_secure_register_write(sysm, value)?,
            _ => {
                self.special_register_check(sysm)?;
                // Unprivileged writes are ignored, but for SFPA.
                if self.privileged() {
                    self.special_register_write(sysm, value);
                }
                if sysm == sysm::CONTROL {
                    self.sfpa = self.is_secure() && self.config.fpu && value & 8 != 0;
                }
            }
        }
        Ok(cycles::PLAIN)
    }

    /// Write MSP, PSP, their limits, CONTROL or a mask register, as
    /// privileged code. The limits do not hold for MSP and PSP here.
    pub(crate) fn special_register_write(&mut self, sysm: u32, value: u32) {
        match sysm {
            sysm::MSP => self.msp = value & !3,
            sysm::PSP => self.psp = value & !3,
            // Bits [2:0] are RES0.
            sysm::MSPLIM => self.msplim = value & !7,
            sysm::PSPLIM => self.psplim = value & !7,
            sysm::PRIMASK => self.primask = value & 1 != 0,
            sysm::BASEPRI => self.basepri = self.scs.nvic.priority_bits(value),
            // BASEPRI_MAX only raises the priority it masks to.
            sysm::BASEPRI_MAX => {
                let new = self.scs.nvic.priority_bits(value);
                if new != 0 && (new < self.basepri || self.basepri == 0) {
                    self.basepri = new;
                }
            }
            sysm::FAULTMASK => self.faultmask_set(value & 1 != 0),
            _ => {
                self.npriv = value & 1 != 0;
                self.spsel = value & 2 != 0;
                // "HaveMveOrFPExt() && (IsSecure() || NSACR.CP10 == '1')".
                if self.config.fpu && (self.is_secure() || self.scs.nsacr_permits(FPU)) {
                    self.fpca = value & 4 != 0;
                }
            }
        }
    }

    /// Whether MRS and MSR know the special register `sysm`, other than the
    /// views of xPSR.
    fn special_register_check(&self, sysm: u32) -> Result<(), Trap> {
        match sysm {
            sysm::MSP..=sysm::PSPLIM | sysm::PRIMASK..=sysm::CONTROL => Ok(()),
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
            // The views of xPSR: bit 0 of SYSm adds IPSR, bit 2 leaves out
            // APSR. EPSR reads as zero.
            sysm::APSR..=sysm::XPSR | sysm::IPSR..=sysm::IEPSR => {
                let ipsr = if sysm & 1 != 0 { self.ipsr } else { 0 };
                let apsr = if sysm & 4 == 0 { self.apsr } else { 0 };
                apsr | ipsr
            }
            _ if sysm & sysm::NON_SECURE != 0 => self.non_secure_register(sysm)?,
            _ => {
                self.special_register_check(sysm)?;
                match sysm {
                    sysm::CONTROL => self.control(),
                    // An unprivileged read of a stack pointer, a limit or a
                    // mask returns 0.
                    _ if !self.privileged() => 0,
                    sysm::MSP => self.msp,
                    sysm::PSP => self.psp,
                    sysm::MSPLIM => self.msplim,
                    sysm::PSPLIM => self.psplim,
                    sysm::PRIMASK => u32::from(self.primask),
                    sysm::FAULTMASK => u32::from(self.faultmask),
                    // BASEPRI and BASEPRI_MAX.
                    _ => u32::from(self.basepri),
                }
            }
        };
        self.reg_set(d, value);
        Ok(cycles::PLAIN)
    }

    // ---- the coprocessors and the floating-point extension ----

    /// An instruction in the coprocessor space, `op1` and `op2` its
    /// halfwords (DDI 0553B.z sections C2.3.1 and C2.3.7): one of the FPU, as
    /// CP10 and CP11, or of a coprocessor that the chip adds. The instructions
    /// of any other raise a NOCP UsageFault, and so do theirs while CPACR
    /// denies access.
    fn coprocessor(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let op = op1 >> 4 & 0x3F;
        if matches!(op, 0b00_0000 | 0b00_0001 | 0b11_0000..=0b11_1111) {
            return Err(self.undefined());
        }
        // Whether VLSTM and VLLDM are UNDEFINED comes before a NOCP UsageFault
        // (I_GGMG).
        if op1 & 0xFFA0 == 0xEC20 && op2 >> 8 & 0xF == 0b1010 {
            return self.lazy_state_call(op1, op2);
        }
        if !self.config.fpu || op2 >> 9 & 7 != 0b101 {
            return self.chip_coprocessor(op2 >> 8 & 0xF, op1, op2);
        }
        self.fp_enabled_check()?;
        match op {
            // The instructions that only run outside an IT block are
            // UNPREDICTABLE in one. The Cortex-M33 runs them as conditional
            // ones (100230 0004-00 section C.7).
            0b10_0000..=0b10_1111 if op2 & 0x10 == 0 => {
                Ok(match float::v5_data_processing(self, op1, op2)? {
                    Timing::Single => cycles::PLAIN,
                    Timing::Accumulate => cycles::FP_ACCUMULATE,
                    Timing::DivideOrRoot => cycles::FP_DIVIDE,
                })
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
    type Trap = Trap;

    fn reg(&self, n: usize) -> u32 {
        Cpu::reg(self, n)
    }

    fn reg_set(&mut self, n: usize, value: u32) {
        match n {
            0..=12 => self.r[n] = value,
            SP if self.below_limit(value & !3) => self.overflowed = true,
            SP => self.set_sp(value),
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

    fn div_0_trp(&self) -> bool {
        self.scs.div_0_trp()
    }

    fn raise(&self, fault: Raised, why: &'static str) -> Trap {
        let fault = match fault {
            Raised::Undefined => Fault::Undefined,
            Raised::Unaligned => Fault::Unaligned,
            Raised::DivideByZero => Fault::DivideByZero,
        };
        Trap::Raise(fault, why)
    }

    fn fp_begin(&mut self) -> Result<(), Trap> {
        self.begin_fp()
    }

    fn branch_to(&mut self, addr: u32) {
        self.pc = addr & !1;
    }

    /// In Handler mode, an address starting with 0xFF returns from the
    /// exception, and in both modes FNC_RETURN from a function (DDI 0553B.z
    /// section E2.1.263, IsReturn()). Otherwise, bit 0
    /// becomes the T bit: without it the next instruction raises an INVSTATE
    /// UsageFault.
    fn bx_write_pc(&mut self, addr: u32) {
        // Those that may be returns start with 0xFE or 0xFF.
        if addr >> 25 == 0x7F && self.is_return(addr) {
            self.transition = Some(match addr | 1 {
                FNC_RETURN if self.scs.both.is_some() => Transition::FunctionReturn,
                _ => Transition::ExceptionReturn(addr),
            });
            return;
        }
        self.thumb = addr & 1 != 0;
        self.branch_to(addr);
    }

    /// Device memory is Execute Never in the system address map. A fetch from
    /// it, or one that the MPU does not permit, raises an IACCVIOL MemManage
    /// fault (DDI 0553B.z sections B8.1 and E2.1.48, CheckPermission()).
    fn check_fetch(&self, addr: u32) -> Result<(), Trap> {
        if self.scs.both.is_some() && self.security_fetch_check(addr)? {
            return self.mpu_entry_check(addr);
        }
        if self.mpu_is_on() {
            return self.mpu_fetch_check(addr, self.is_secure());
        }
        if is_device(addr) {
            return Err(Trap::Raise(Fault::ExecuteNever, "a fetch from an Execute Never region"));
        }
        Ok(())
    }

    fn fetch_rights(&self, addr: u32) -> Rights {
        let found = self.scs.fetch_attribution(addr);
        let secure = found.map_or(self.is_secure(), |found| !found.non_secure);
        Rights { secure, privileged: self.privileged() }
    }

    fn load<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<u32, B::Io>, Trap> {
        let cpu = &*self;
        let rights = || cpu.access_rights(addr, cpu.own_rights(user));
        if (EXTERNAL_PPB_FIRST..=PPB_LAST).contains(&addr) {
            self.external_ppb_access(addr, user)?;
            return external_answer(bus.read(addr, size, &rights, cycle));
        }
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            if let Some(offset) = self.dwt_access(addr, size, user)? {
                return Ok(Answer::Now(self.scs.dwt.read(offset, self.now + u64::from(cycle))?));
            }
            let (offset, non_secure) = self.ppb_access(addr, size, user)?;
            let value = match non_secure {
                false => self.scs.read(offset, size, self.now + u64::from(cycle), self.ipsr)?,
                true => {
                    let cycle = self.now + u64::from(cycle);
                    self.scs.non_secure_read(offset, size, cycle, self.ipsr)?
                }
            };
            return Ok(Answer::Now(value));
        }
        Ok(bus.read(addr, size, &rights, cycle)?)
    }

    fn store<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, Trap> {
        let cpu = &*self;
        let rights = || cpu.access_rights(addr, cpu.own_rights(user));
        if self.scs.is_restricted() {
            self.security_check(addr)?;
        }
        if self.mpu_is_on() {
            self.mpu_store_check(addr, user)?;
        }
        if (EXTERNAL_PPB_FIRST..=PPB_LAST).contains(&addr) {
            self.external_ppb_access(addr, user)?;
            return external_answer(bus.write(addr, size, value, &rights, cycle));
        }
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            if let Some(offset) = self.dwt_access(addr, size, user)? {
                self.scs.dwt.write(offset, value, self.now + u64::from(cycle))?;
                return Ok(Answer::Now(()));
            }
            let (offset, non_secure) = self.ppb_access(addr, size, user)?;
            let now = self.now + u64::from(cycle);
            let requests = match non_secure {
                false => self.scs.write(offset, size, value, now, self.at)?,
                true => self.scs.non_secure_write(offset, size, value, now, self.at)?,
            };
            self.event |= requests.event;
            self.reset_requested |= requests.reset;
            self.finding = self.finding.or(requests.finding);
            return Ok(Answer::Now(()));
        }
        Ok(bus.write(addr, size, value, &rights, cycle)?)
    }

    /// What permits it is checked before it starts, for the code that the state
    /// belongs to, and it is not to the private peripheral bus.
    fn preserve<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, Trap> {
        let owner = Rights { secure: self.scs.fp_is_secure(), privileged: !user };
        let rights = || self.access_rights(addr, owner);
        Ok(bus.write(addr, Size::Word, value, &rights, cycle)?)
    }

    fn preserved(&mut self) {
        self.fp_state_preserved();
    }
}
