//! An ARMv7-M core, as the Cortex-M4 implements it: the Thumb-2
//! instruction set and the ARMv7-M exception model.
//!
//! With the DSP extension, and the registers, loads, stores and transfers
//! of the floating-point extension, FPv4-SP.
//!
//! Instruction semantics follow the ARMv7-M Architecture Reference Manual
//! (DDI 0403E.e). Cycle counts follow the Cortex-M4 Technical Reference
//! Manual (100166 0001-04) table 3-1, with no wait states: the bus adds
//! those, once it can.
//!
//! What the architecture calls UNPREDICTABLE is a fault here, not a guess.
//! So is every instruction and feature not modelled yet: it faults, naming
//! what it is, rather than running as if it were something else. A fault
//! that the architecture raises is raised as a UsageFault, BusFault or
//! MemManage fault, or escalates to a HardFault (DDI 0403E.e B1.5.4).
//
// P, the cycles of a pipeline refill, is 1 to 3, "depending on the
// alignment and width of the target instruction, and whether the processor
// manages to speculate the address early" (100166 0001-04 table 3-1). On a
// revision Y STM32F303RET6 it is 1 after B, BL and a taken B<cond>, and 2
// after a taken CBZ or CBNZ, and after BX, BLX and MOV PC through a
// register. Through LR it is 1, unless the instruction before wrote LR
// and did not branch.
// After a load into PC it is 3, which section 3.3.3 gives for LDR PC. A
// 32-bit instruction at a halfword address that a branch lands on takes a
// cycle more.
//
// TODO: late arrival, as on the ARMv6-M core. DDI 0403E.e B1.5.11 leaves
// "what conditions, if any, cause late arrival preemption" IMPLEMENTATION
// DEFINED, and 100166 0001-04 section 3.9.2 does not say up to which cycle
// of the entry the Cortex-M4 takes one. Interrupts from the chip reach the
// core between instructions only, so only SysTick could arrive late. So
// could an interrupt during a divide, which the Cortex-M4 abandons, or an
// LDM or STM, which it interrupts (section 3.9.2).

use std::convert::Infallible;

mod bit_band;
mod fetch_unit;
mod fp;
mod load_store;
pub(super) mod pipeline;

use microsim_core::PeripheralFault;

use self::fetch_unit::{Asked, Executed, FetchUnit};
use self::pipeline::{Pipeline, Port};
use super::scs::{self, Fault, Masks, Scs, exception};
use crate::deep_sleep::{self, DeepSleep};
use crate::dwt::{self, Dwt};
use crate::fp_flags::FpOutput;
use crate::step::{self, Cx, Finished, Stepping, Waiting};
use crate::thumb2::it::ItState;
use crate::thumb2::memory::{Access, Split};
use crate::thumb2::{Effect, LR, PC, Raised, SP, Thumb2, basic, dsp, fetch, integer, it, memory};
use crate::{Answer, Bus, ComponentFault, Cycles, Size, all};

/// From the request to the first instruction of the handler, with no wait
/// states (100166 0001-04 section 3.9.2). A request the model sees only at
/// an instruction boundary counts from there.
const ENTRY_CYCLES: Cycles = 12;
/// The cycles after a request in which the core runs on.
///
/// On a revision Y STM32F303RET6, the core goes on running for 3 cycles
/// after a store to ICSR, NVIC_ISPRn or STIR requests an exception. It
/// finishes the instructions that end within them and abandons one that
/// would end later, such as a load or a division, to run it again after
/// the return. The handler still starts 12 cycles after the request.
//
// TODO: run on. The model takes the exception at the boundary after the
// store, with the entry shortened by the cycles since the request, so the
// handler starts when it does on the chip. The instructions the chip runs
// in those cycles run after the return instead.
const RUN_ON_CYCLES: u64 = 3;
/// The instruction that returns from an exception, including unstacking
/// (section 3.9.2).
const RETURN_CYCLES: Cycles = 10;
/// From the returning instruction to the first instruction of the next
/// handler, when the core goes straight there (section 3.9.2).
const TAIL_CHAIN_CYCLES: Cycles = 6;
/// Exception entry that stacks the floating-point state as well, with lazy
/// stacking off (section 3.9.2).
const FP_ENTRY_CYCLES: Cycles = 29;
/// The return that unstacks the floating-point state as well (section
/// 3.9.2).
const FP_RETURN_CYCLES: Cycles = 27;
/// The lazy save of the floating-point state, before the instruction that
/// needs it runs.
///
/// 100166 0001-04 does not give its cycles. A revision Y STM32F303RET6
/// takes 19, 2 more than the 17 words it saves.
const PRESERVE_CYCLES: Cycles = 19;

/// P, the cycles of a pipeline refill after B, BL and B<cond>. See above.
const REFILL: Cycles = 1;
/// P after CBZ and CBNZ, and after a branch through a register that the
/// core does not speculate. See above.
const LATE_REFILL: Cycles = 2;
/// The pipeline refill after a load into PC: "three cycles for the
/// pipeline reload" (100166 0001-04 section 3.3.3).
const LOAD_REFILL: Cycles = 3;

/// Options a chip vendor chooses when it builds an ARMv7-M core, and how
/// the emulator should treat it.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// External interrupts, 1 to [`scs::MAX_IRQS`].
    pub irq_count: u32,
    /// Implemented bits of each priority, 3 to 8 (DDI 0403E.e B1.5.4).
    pub priority_bits: u32,
    pub cpuid: u32,
    /// SysTick's reference clock, as a divider of the core clock. `None`
    /// if the chip has none, so SysTick always counts the core clock.
    pub systick_divider: Option<u32>,
    /// What SYST_CALIB reads as.
    pub systick_calib: u32,
    /// What DWT_CTRL resets to, of which bits 31 to 24 say what the Data
    /// Watchpoint and Trace unit has. `None` has the unit, and DEMCR, stop the
    /// run.
    pub dwt_ctrl: Option<u32>,
    /// Whether the core has the DSP extension, as ARMv7E-M cores such as
    /// the Cortex-M4 do: its instructions and the GE bits of APSR.
    pub dsp: bool,
    /// Whether the core has the floating-point extension, FPv4-SP, as the
    /// Cortex-M4F does: S0 to S31, FPSCR, CONTROL.FPCA, and CP10 and CP11.
    pub fpu: bool,
    /// Whether the core has the Cortex-M4's MPU, with 8 regions.
    pub mpu: bool,
    /// Whether the core has the bit-band aliases, an option of the Cortex-M4
    /// (100166 0001-04 section 3.7).
    pub bit_band: bool,
    /// Stop the run with [`ComponentFault::HardFault`] instead of running the
    /// HardFault handler, including for a fault that escalates to it. For
    /// machines without a vector table, and for finding the cause of a
    /// HardFault.
    pub stop_on_hard_fault: bool,
    /// Whether the chip around the core models deep sleep, which stops the
    /// core's clock: see [`crate::deep_sleep`]. Without it, going into deep
    /// sleep is a fault, as it has to be on a core with no chip around it.
    pub deep_sleep: bool,
    /// Whether the chip stops the core's clock in sleep that is not deep too,
    /// with SysTick on it, and tells the peripherals of it: see
    /// [`crate::deep_sleep`]. Without it, SysTick counts on in sleep.
    pub hears_sleep: bool,
}

impl Config {
    /// A Cortex-M4 with FPU, r0p1, as ST builds it into the STM32F303:
    /// CPUID 0x410F_C241 (PM0214 rev 10 section 4.4.2) and 4 priority bits
    /// (RM0316 rev 10 section 14.1.1). 32 interrupts and no SysTick
    /// reference clock until a chip says otherwise.
    ///
    /// With the DSP extension, the FPU and the MPU, which the STM32F303xD/E
    /// has (DocID026415 rev 5 section 3.2), and the bit-band aliases (PM0214
    /// section 2.2.5).
    pub fn cortex_m4f() -> Config {
        Config {
            irq_count: 32,
            priority_bits: 4,
            cpuid: 0x410F_C241,
            systick_divider: None,
            // NOREF: no reference clock. SKEW: no exact 10 ms value.
            systick_calib: 0xC000_0000,
            // Four comparators, with trace.
            dwt_ctrl: Some(0x4000_0000),
            dsp: true,
            fpu: true,
            mpu: true,
            bit_band: true,
            stop_on_hard_fault: false,
            deep_sleep: false,
            hears_sleep: false,
        }
    }
}

/// System registers for MRS and MSR (DDI 0403E.e B5.1.1 table B5-1).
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
    pub const BASEPRI: u32 = 17;
    pub const BASEPRI_MAX: u32 = 18;
    pub const FAULTMASK: u32 = 19;
    pub const CONTROL: u32 = 20;
}

/// The N, Z, C, V and Q bits of APSR (DDI 0403E.e A2.3.2). With the DSP
/// extension, APSR has the GE bits too: [`dsp::GE`].
const NZCVQ: u32 = 0xF800_0000;

/// The private peripheral bus: the core's own address range, of which the
/// chip's bus sees only [`VENDOR_FIRST`] to [`VENDOR_LAST`].
const PPB_FIRST: u32 = 0xE000_0000;
const PPB_LAST: u32 = 0xE00F_FFFF;

/// The part of the external PPB for "vendor specific peripherals" (100166
/// 0001-04, Private Peripheral Bus), such as ST's DBGMCU: DDI 0403E.e table
/// C1-1 has 0xE004_2000 to 0xE00F_EFFF as IMPLEMENTATION DEFINED.
const VENDOR_FIRST: u32 = 0xE004_2000;
const VENDOR_LAST: u32 = 0xE00F_EFFF;

/// Whether `addr` is on the private peripheral bus, and the chip's bus has what
/// is there.
fn is_vendor(addr: u32) -> bool {
    (VENDOR_FIRST..=VENDOR_LAST).contains(&addr)
}

/// The fault of an access to the private peripheral bus that nothing answers.
fn nothing_on_the_ppb() -> ComponentFault {
    ComponentFault::Unmodelled {
        what: "the private peripheral bus outside the System Control Space",
    }
}

/// What an access to the vendor's part of the PPB gave: where the chip has
/// nothing, the fault says what the address is.
fn vendor_answer<T>(answer: Result<T, ComponentFault>) -> Result<T, Trap> {
    Ok(answer.map_err(|fault| match fault {
        ComponentFault::BadDataAddress { .. } => nothing_on_the_ppb(),
        fault => fault,
    })?)
}

/// Why an instruction did not finish normally.
#[derive(Clone, Debug)]
pub(crate) enum Trap {
    /// Stop the run.
    Fault(ComponentFault),
    /// The architecture raises a fault, for the reason given.
    Raise(Fault, &'static str),
    /// SVC: a supervisor call.
    Svc,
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
    /// The condition flags in bits 31 to 28, and Q, the sticky saturation
    /// flag, in bit 27 (DDI 0403E.e A2.3.2). Everything else is zero.
    pub apsr: u32,
    /// The number of the exception being handled; 0 in Thread mode.
    pub ipsr: u32,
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
    /// in its Exclusive Access state. It holds no address (100166 0001-04
    /// section 3.6).
    exclusive: Option<Size>,
    /// CONTROL.SPSEL: Thread mode uses the process stack.
    spsel: bool,
    /// CONTROL.nPRIV: Thread mode is unprivileged.
    npriv: bool,
    /// CONTROL.FPCA: the floating-point state belongs to the code running,
    /// and an exception entry has to stack it (DDI 0403E.e B1.4.4).
    fpca: bool,
    /// S0 to S31, the registers of the floating-point extension. D0 to D15
    /// are pairs of them: `S<2n>` is the low half of `D<n>` (A2.5.2).
    pub s: [u32; 32],
    /// FPSCR, the floating-point status and control register (A2.5.3).
    pub fpscr: u32,
    sleep: Option<Sleep>,
    /// Where the core stands in deep sleep, if it sleeps that way.
    pub(crate) deep_sleep: Option<DeepSleep>,
    /// The peripheral that hears FPSCR's flags, if one does.
    pub(crate) fp_output: Option<FpOutput>,
    /// The event register of WFE and SEV.
    event: bool,
    /// AIRCR.SYSRESETREQ was written: the chip is to be asked for a reset
    /// after the instruction.
    pub(crate) reset_requested: bool,
    /// The exceptions that the last store to ICSR, NVIC_ISPRn or STIR made
    /// pending, and the cycle that store started in: see
    /// [`RUN_ON_CYCLES`].
    requested: (scs::Set, u64),
    /// The System Control Space: NVIC, SysTick, System Control Block.
    pub scs: Scs,
    pub(crate) config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// An instruction branched to an EXC_RETURN value.
    exc_return: Option<u32>,
    /// What is left of the memory access of the instruction being
    /// executed, starting with one the bus could not do at once.
    access: Option<Access>,
    /// What the instruction being executed leaves for the next one's
    /// timing, and the core registers it wrote, as a bit each.
    pipeline: Pipeline,
    written: u16,
    /// The core registers that the instruction before wrote.
    wrote_before: u16,
    /// The bus that the single load or store being executed went out on.
    port: Option<Port>,
    /// The single store being executed did not go through the write
    /// buffer, and leaves what a load does.
    unbuffered: bool,
    /// Where the last load or store wrote, if it was a store: its first
    /// address.
    stored: Option<u32>,
    /// The load being executed is from a memory that has it wait if the store
    /// was right before.
    store_delays: bool,
    /// The instruction being executed is a NOP that overlaps with the load or
    /// store before it.
    overlapped: bool,
    /// The cycles by which the instruction being executed overlapped with the
    /// one before, negative, or waited for it.
    shift: i64,
    /// What the instruction being executed loads from a memory with wait
    /// states.
    loads: Option<Access>,
    /// The fetch unit, for code in a memory with wait states.
    fetch_unit: FetchUnit,
    /// A branch emptied the pipeline, so that the instruction it lands on
    /// is fetched anew.
    refilled: bool,
    /// The instruction being executed is one a branch landed on.
    landed: bool,
    /// The last instruction is one that IT folds onto.
    folds: bool,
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

/// Whether IT folds onto the 16-bit instruction `op` before it, and takes
/// no cycle (100166 0001-04 table 3-1). On a revision Y STM32F303RET6 it
/// folds onto the shifts, adds, subtracts, moves and compares by immediate,
/// the data processing other than MULS, ADD, CMP and MOV of high registers
/// other than into SP or PC, ADD Rd, SP, the extends, the reverses, NOP and
/// YIELD, outside an IT block. Not onto loads, stores, MULS, ADD SP, CPS or
/// branches. The others are not measured, and the model folds onto none. On an
/// STM32F411RET6, it does not fold onto a NOP that overlaps with a load.
fn folds_onto(op: u16) -> bool {
    let rd = (op >> 4 & 8) | (op & 7);
    match op >> 10 {
        0b00_0000..=0b00_1111 => true,
        0b01_0000 => op >> 6 & 0xF != 0b1101,
        0b01_0001 => op >> 8 & 3 != 3 && rd != SP as u16 && rd != PC as u16,
        _ => {
            op >> 11 == 0b10101
                || op & 0xFF00 == 0xB200
                || matches!(op & 0xFFC0, 0xBA00 | 0xBA40 | 0xBAC0)
                || matches!(op, 0xBF00 | 0xBF10)
        }
    }
}

/// Whether `addr` is Device or Strongly-ordered memory in the default
/// memory map (DDI 0403E.e table B3-1): the Peripheral, Device and System
/// regions. The MPU could change that, but enabling it is not modelled.
fn device(addr: u32) -> bool {
    matches!(addr >> 29, 2 | 5 | 6 | 7)
}

/// Whether `addr` is Execute Never in the default memory map (DDI 0403E.e
/// table B3-1): the same regions as [`device`]. A fetch from one is a
/// MemManage fault (B3.1).
fn execute_never(addr: u32) -> bool {
    device(addr)
}

/// A halfword of an instruction may be fetched from `addr` unless that is
/// Execute Never, which raises an IACCVIOL MemManage fault (DDI 0403E.e
/// B1.5.14). The fault comes only once the instruction would run, so only
/// for the halfwords it has.
fn check_fetch(addr: u32) -> Result<(), Trap> {
    if execute_never(addr) {
        return Err(Trap::Raise(Fault::ExecuteNever, "a fetch from an Execute Never region"));
    }
    Ok(())
}

/// What exception entry stacks at `addr`: the first `len` of `words`. That
/// is the basic frame, and with CONTROL.FPCA set and lazy stacking off,
/// S0 to S15 and FPSCR after it (DDI 0403E.e B1.5.7 figure B1-4).
struct Frame {
    addr: u32,
    words: [u32; 25],
    len: usize,
}

/// The cycles of SDIV and UDIV: "2 to 12", and the division "terminate[s]
/// when the divide calculation completes, with the number of cycles required
/// dependent on the values of the input operands" (100166 0001-04 table
/// 3-1).
///
/// On a revision Y STM32F303RET6, 2 if either operand is 0. Otherwise the
/// quotient has at most `bits` = clz(divisor) - clz(dividend) + 1 bits, up to
/// 32, and the division takes 3 if that is 0 or less, else 4 and a cycle for
/// each 4 bits. SDIV sizes the magnitude of the dividend, but the ones'
/// complement of a negative divisor.
fn divide_cycles(signed: bool, dividend: u32, divisor: u32) -> Cycles {
    if dividend == 0 || divisor == 0 {
        return 2;
    }
    let (dividend, divisor) = match signed {
        true if (divisor as i32) < 0 => ((dividend as i32).unsigned_abs(), !divisor),
        true => ((dividend as i32).unsigned_abs(), divisor),
        false => (dividend, divisor),
    };
    let bits = (divisor.leading_zeros() as i32 - dividend.leading_zeros() as i32 + 1).min(32);
    if bits <= 0 { 3 } else { 4 + (bits as Cycles).div_ceil(4) }
}

/// The cycles of an instruction that moves the words of `access`, all
/// aligned, following 100166 0001-04 table 3-1 and section 3.3.3, and table
/// 7-1 for the floating-point registers. A load takes 2, a dual access 1+N
/// and a multiple one 1+N, and a load into the PC the refill more.
///
/// A store takes 2 too, but 1 if `immediate`, one with an immediate offset.
/// Table 3-1 gives 2 for these, but section 3.3.3 says "STR Rx,[Ry,#imm] is
/// always one cycle", as the data goes out while the next instruction runs.
/// A revision Y STM32F303RET6 takes 1, for STR and VSTR of a word.
///
/// Table 3-1 gives 2+P for TBB and TBH, 5 cycles, but section 3.3.3 says "at
/// least two cycles for the load, one cycle for the add, and three cycles
/// for the pipeline reload. This means at least six cycles". A revision Y
/// STM32F303RET6 takes 6.
fn access_cycles(access: &Access, immediate: bool) -> Cycles {
    let refill = |into_pc| if into_pc { LOAD_REFILL } else { 0 };
    match *access {
        Access::Load { reg, .. } => 2 + refill(reg == PC),
        Access::Store { .. } => 2 - Cycles::from(immediate),
        // They are counted as what they were decoded as.
        Access::Bit { .. } | Access::Bits { .. } => 2,
        Access::Double { .. } => 3,
        Access::Table { .. } => 3 + LOAD_REFILL,
        Access::Multiple { load, list, .. } => {
            1 + list.count_ones() + refill(load && list >> PC != 0)
        }
        Access::Float { load, list, .. } => match list.count_ones() {
            1 if immediate && !load => 1,
            words => 1 + words,
        },
        Access::Preserve { .. } => PRESERVE_CYCLES,
    }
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
    /// Unstack the registers from `frame`, which has room for the
    /// floating-point state if `extended`.
    Unstack { frame: u32, to_handler: bool, use_psp: bool, extended: bool },
    /// The return fails an integrity check: raise an INVPC UsageFault,
    /// with the frame left on the stack.
    Invalid(&'static str),
}

/// How an exception return ends once the frame is unstacked.
enum Unstacked {
    /// Carry on, after these cycles.
    Done(Cycles),
    /// The unstacked IPSR does not match the mode returned to: stack the
    /// registers again on the stack named, and raise an INVPC UsageFault.
    Inconsistent { use_psp: bool, why: &'static str },
}

/// The slow part of a step: what [`Cpu::begin`] could not finish.
impl<Io> Cx<Cpu, Io> {
    async fn finish(self) -> Finished {
        let slow = self.with(|cpu, _| cpu.slow.take().expect("begin left something to finish"));
        let cycles = match slow {
            Slow::Exception(number) => {
                let (pc, since) = self.with(|cpu, _| {
                    cpu.at = cpu.pc;
                    (cpu.pc, cpu.since_request(number))
                });
                self.exception_take(number, pc).await? - since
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
    async fn complete(&self, result: Exec) -> Finished {
        let access = self.with(|cpu, _| cpu.access.take());
        let result = match (result, access) {
            (Ok(cycles) | Err(Trap::Restart(cycles)), Some(mut access)) => {
                match memory::perform(self, &mut access).await {
                    Err(Trap::Fault(fault)) => {
                        self.with(|cpu, _| cpu.bus_error(fault, access)).map(|()| cycles)
                    }
                    result => result.map(|()| cycles),
                }
            }
            (result, _) => result,
        };
        self.outcome(result).await
    }

    /// Fetch the instruction, waiting where the bus leaves a halfword to
    /// whoever runs the core, and run it.
    async fn fetched(&self) -> Exec {
        let (op, op2) = fetch::slowly(self).await?;
        self.with(|cpu, bus| cpu.execute(bus, op, op2))
    }

    /// What an instruction's result comes to: an exception return, a
    /// fault, an SVC, or just its cycles.
    async fn outcome(&self, result: Exec) -> Finished {
        match result {
            Ok(cycles) => match self.with(|cpu, _| cpu.exc_return.take()) {
                Some(exc_return) => self.exception_return(exc_return).await,
                None => Ok(cycles),
            },
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::Raise(fault, why)) => self.raise(Some(fault), why).await,
            Err(Trap::Svc) => {
                // SVC must preempt at once; if it cannot, it escalates
                // (DDI 0403E.e B1.5.4).
                let (preempts, pc) = self.with(|cpu, _| (cpu.svc_preempts(), cpu.pc));
                if preempts {
                    Ok(self.exception_take(exception::SVCALL, pc).await?)
                } else {
                    self.raise(None, "SVC where its priority cannot preempt").await
                }
            }
            Err(Trap::Restart(cycles)) => Ok(cycles),
        }
    }

    /// Stack the registers, and enter the handler for exception `number`.
    /// `return_address` is where the interrupted code carries on. Returns
    /// the cycles that took.
    async fn exception_take(
        &self,
        number: u32,
        return_address: u32,
    ) -> Result<Cycles, ComponentFault> {
        let use_psp = self.with(|cpu, _| cpu.uses_psp());
        let cycles = self.stack_push(return_address, use_psp).await?;
        self.handler_enter(number).await?;
        Ok(cycles)
    }

    /// Stack the registers on the process stack if `use_psp`, else on the
    /// main stack. `return_address` is where the interrupted code carries
    /// on. Returns the cycles of the exception entry.
    async fn stack_push(
        &self,
        return_address: u32,
        use_psp: bool,
    ) -> Result<Cycles, ComponentFault> {
        let frame = self.with(|cpu, _| cpu.exception_frame(return_address, use_psp))?;
        for (i, &word) in frame.words[..frame.len].iter().enumerate() {
            self.write(frame.addr + 4 * i as u32, Size::Word, word, 1 + i as Cycles).await?;
        }
        self.with(|cpu, _| cpu.stacked(frame.addr, use_psp));
        Ok(if frame.len > 8 { FP_ENTRY_CYCLES } else { ENTRY_CYCLES })
    }

    /// Switch to Handler mode and branch to the vector. The registers are
    /// already stacked.
    async fn handler_enter(&self, number: u32) -> Result<(), ComponentFault> {
        let vector = self.with(|cpu, _| cpu.activate(number));
        let vector = self.read(vector, Size::Word, 9).await?;
        self.with(|cpu, _| cpu.vectored(vector));
        Ok(())
    }

    /// Return from the handler being run to what it interrupted, or go
    /// straight to the next handler if one is waiting.
    async fn exception_return(&self, exc_return: u32) -> Finished {
        match self.with(|cpu, _| cpu.handler_leave(exc_return))? {
            Return::Chain(next) => {
                self.handler_enter(next).await?;
                Ok(TAIL_CHAIN_CYCLES)
            }
            Return::Unstack { frame, to_handler, use_psp, extended } => {
                let mut words = [0; 8];
                for (i, word) in words.iter_mut().enumerate() {
                    *word = self.read(frame + 4 * i as u32, Size::Word, 1 + i as Cycles).await?;
                }
                // S0 to S15 and FPSCR, unless their lazy save never happened
                // (PopStack()).
                let mut fp = None;
                if extended && self.with(|cpu, _| cpu.fp_to_unstack())? {
                    let mut state = [0; 17];
                    for (i, word) in state.iter_mut().enumerate() {
                        let addr = frame + 0x20 + 4 * i as u32;
                        *word = self.read(addr, Size::Word, 9 + i as Cycles).await?;
                    }
                    fp = Some(state);
                }
                let unstacked = self.with(|cpu, _| {
                    cpu.unstacked(words, fp, frame, (to_handler, use_psp, extended))
                })?;
                match unstacked {
                    Unstacked::Done(cycles) => Ok(cycles),
                    Unstacked::Inconsistent { use_psp, why } => {
                        // PushStack "to negate PopStack()" (DDI 0403E.e
                        // B1.5.8, ExceptionReturn()).
                        let pc = self.with(|cpu, _| cpu.pc);
                        let entry = self.stack_push(pc, use_psp).await?;
                        self.invalid_return(exc_return, why).await?;
                        Ok(RETURN_CYCLES + entry)
                    }
                }
            }
            Return::Invalid(why) => {
                self.invalid_return(exc_return, why).await?;
                Ok(TAIL_CHAIN_CYCLES)
            }
        }
    }

    /// An exception return that fails an integrity check raises an INVPC
    /// UsageFault, with LR set to the EXC_RETURN value and the frame on the
    /// stack (DDI 0403E.e B1.5.8, ExceptionReturn()).
    async fn invalid_return(
        &self,
        exc_return: u32,
        why: &'static str,
    ) -> Result<(), ComponentFault> {
        let number = self.with(|cpu, _| {
            let number = cpu.fault_handler(Some(Fault::InvalidPc), why)?;
            cpu.lr = exc_return;
            Ok::<_, ComponentFault>(number)
        })?;
        self.handler_enter(number).await
    }

    /// Raise `fault` for the instruction at `self.at`, or with `None`
    /// escalate an SVC. Stops the run where the HardFault cannot be taken.
    async fn raise(&self, fault: Option<Fault>, why: &'static str) -> Finished {
        let (number, at) =
            self.with(|cpu, _| cpu.fault_handler(fault, why).map(|n| (n, cpu.at)))?;
        self.exception_take(number, at).await
    }
}

impl Cpu {
    /// A core whose registers are all zero. On hardware, everything but
    /// the stack pointer, PC and the special registers is unknown at reset,
    /// and so are S0 to S31. FPSCR is zero, as PM0214 rev 10 section 4.6.4
    /// gives, where DDI 0403E.e A2.5.3 leaves it unknown.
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
            fp_output: None,
            event: false,
            reset_requested: false,
            requested: (scs::Set::default(), 0),
            scs: Scs::new(config),
            config,
            now: 0,
            at: 0,
            exc_return: None,
            access: None,
            pipeline: Pipeline::Empty,
            written: 0,
            wrote_before: 0,
            port: None,
            unbuffered: false,
            stored: None,
            store_delays: false,
            overlapped: false,
            shift: 0,
            loads: None,
            fetch_unit: FetchUnit::default(),
            refilled: false,
            landed: false,
            folds: false,
            slow: None,
            waiting: None,
            id: step::next_id(),
        }
    }

    /// Reset: take the main stack pointer and the entry point from the
    /// vector table at address 0 (DDI 0403E.e B1.5.5, TakeReset()).
    pub fn reset(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<(), ComponentFault> {
        let (now, id, fp_output) = (self.now, self.id, self.fp_output);
        let dwt = self.scs.dwt;
        *self = Cpu { now, id, fp_output, ..Cpu::new(self.config) };
        // The debug logic has its reset at power-on alone.
        self.scs.dwt = dwt;
        // SysTick starts out disabled, counting from here.
        self.scs.sync(now);
        let read =
            |bus: &mut dyn Bus<Io = Infallible>, addr| match bus.read(addr, Size::Word, &all, 0)? {
                Answer::Now(value) => Ok(value),
                Answer::Io(never) => match never {},
            };
        self.msp = read(bus, 0)? & !3;
        let entry = read(bus, 4)?;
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

    /// xPSR as it is stacked: the flags, the exception number, the T bit,
    /// and ITSTATE in EPSR's IT bits (DDI 0403E.e B1.4.2 table B1-2).
    pub fn xpsr(&self) -> u32 {
        self.apsr | self.ipsr | u32::from(self.thumb) << 24 | self.itstate.epsr()
    }

    /// The bits of APSR the core has: N, Z, C, V and Q, and with the DSP
    /// extension GE (DDI 0403E.e A2.3.2).
    fn apsr_bits(&self) -> u32 {
        if self.config.dsp { NZCVQ | dsp::GE } else { NZCVQ }
    }

    fn uses_psp(&self) -> bool {
        self.spsel && self.ipsr == 0
    }

    pub(crate) fn set_sp(&mut self, value: u32) {
        self.written |= 1 << SP;
        // Bits [1:0] of SP are RAZ/WI (DDI 0403E.e B1.4.1).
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

    pub fn flag(&self, bit: u32) -> bool {
        self.apsr >> bit & 1 != 0
    }

    // ---- memory ----

    /// The rules for an unaligned single load or store, of LDR, LDRH, STR,
    /// STRH, their T forms and TBH. It traps with CCR.UNALIGN_TRP set, as
    /// an UNALIGNED UsageFault (DDI 0403E.e A3.2.1). To
    /// Device or Strongly-ordered memory, or across a boundary between
    /// regions, it is UNPREDICTABLE (A3.5.7 and 100166 0001-04 section
    /// 3.4.3).
    fn check_unaligned(&self, addr: u32, size: Size) -> Result<(), Trap> {
        if addr.is_multiple_of(size.bytes()) {
            return Ok(());
        }
        if self.scs.unalign_trp {
            return Err(Trap::Raise(
                Fault::Unaligned,
                "an unaligned access with CCR.UNALIGN_TRP set",
            ));
        }
        let last = addr.wrapping_add(size.bytes() - 1);
        if device(addr) || device(last) {
            return Err(
                self.unpredictable("an unaligned access to Device or Strongly-ordered memory")
            );
        }
        if addr >> 29 != last >> 29 || bit_band::alias(addr) != bit_band::alias(last) {
            return Err(self.unpredictable("an unaligned access across a region boundary"));
        }
        Ok(())
    }

    /// Check an access to the core's own registers. Returns the offset
    /// into the System Control Space.
    /// `user` for an access made as unprivileged code makes it.
    fn ppb_access(&self, addr: u32, size: Size, user: bool) -> Result<u32, Trap> {
        if !(scs::BASE..=scs::LAST).contains(&addr) {
            return Err(nothing_on_the_ppb().into());
        }
        let offset = addr - scs::BASE;
        // "Unprivileged access to the PPB causes BusFault errors unless
        // otherwise stated" (DDI 0403E.e B3.1.1).
        if (user || !self.privileged()) && !self.scs.unprivileged_may_access(offset) {
            return Err(Trap::Raise(
                Fault::PreciseBusError(addr),
                "an unprivileged access to the System Control Space",
            ));
        }
        if !scs::takes(offset, size) {
            return Err(self.unpredictable(
                "an access to a System Control Space register of a size it does not take",
            ));
        }
        Ok(offset)
    }

    /// Check an access to the Data Watchpoint and Trace unit, and return the
    /// offset into it, if `addr` is there. `user` as [`Cpu::ppb_access`] takes
    /// it.
    fn dwt_access(&self, addr: u32, size: Size, user: bool) -> Result<Option<u32>, Trap> {
        if !(dwt::BASE..=dwt::LAST).contains(&addr) {
            return Ok(None);
        }
        self.vendor_access(addr, user)?;
        if size != Size::Word {
            return Err(self.unpredictable("an access to the DWT that is not of a word"));
        }
        Ok(Some(addr - dwt::BASE))
    }

    /// Check an access to the vendor's part of the private peripheral bus, at
    /// `addr`. "It is accessible in privileged mode only" (100166 0001-04,
    /// Private Peripheral Bus). `user` as [`Cpu::ppb_access`] takes it.
    fn vendor_access(&self, addr: u32, user: bool) -> Result<(), Trap> {
        if user || !self.privileged() {
            return Err(Trap::Raise(
                Fault::PreciseBusError(addr),
                "an unprivileged access to the private peripheral bus",
            ));
        }
        Ok(())
    }

    // ---- exceptions ----

    /// What exception entry stacks, and where: on the process stack if
    /// `use_psp`. `return_address` is where the interrupted code carries
    /// on. DDI 0403E.e B1.5.6, PushStack().
    fn exception_frame(&self, return_address: u32, use_psp: bool) -> Result<Frame, ComponentFault> {
        // With CONTROL.FPCA set, the frame has room for the floating-point
        // state, and is 8-byte aligned whatever CCR.STKALIGN says. Else it is
        // with CCR.STKALIGN set. Bit 9 of the stacked xPSR says whether a
        // padding word was added (B1.5.7).
        let (size, align) = if self.fpca { (0x68, true) } else { (0x20, self.scs.stkalign) };
        let sp = if use_psp { self.psp } else { self.msp };
        let padded = align && sp & 4 != 0;
        let addr = sp.wrapping_sub(size) & if align { !7 } else { !3 };
        let xpsr = self.xpsr() | u32::from(padded) << 9;
        let mut words = [0; 25];
        words[..8].copy_from_slice(&[
            self.r[0],
            self.r[1],
            self.r[2],
            self.r[3],
            self.r[12],
            self.lr,
            return_address,
            xpsr,
        ]);
        // Without lazy stacking, S0 to S15 and FPSCR follow, if CPACR
        // permits it (CheckVFPEnabled()).
        if !self.fpca || self.scs.lspen() {
            return Ok(Frame { addr, words, len: 8 });
        }
        if !self.fp_permitted() {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception entry that stacks the floating-point state while CPACR \
                       denies access, which raises a NOCP UsageFault as it stacks",
            });
        }
        words[8..24].copy_from_slice(&self.s[..16]);
        words[24] = self.fpscr;
        Ok(Frame { addr, words, len: 25 })
    }

    /// The registers are stacked at `frame`, on the process stack if
    /// `use_psp`: point that stack at them, and set LR to the EXC_RETURN
    /// value that returns to the interrupted code, with bit 4 clear for a
    /// frame with room for the floating-point state (B1.5.8 table B1-9).
    fn stacked(&mut self, frame: u32, use_psp: bool) {
        // Bits [1:0] of SP are RAZ/WI (B1.4.1).
        if use_psp {
            self.psp = frame & !3;
        } else {
            self.msp = frame & !3;
        }
        // UpdateFPCCR(): with lazy stacking, the floating-point state is saved
        // later, into the room left for it (B1.5.6).
        if self.fpca && self.scs.lspen() {
            let priority = self.scs.nvic.execution_priority(self.masks());
            self.scs.fpccr_update(frame, self.privileged(), self.ipsr == 0, priority);
        }
        let exc_return = match (use_psp, self.ipsr != 0) {
            (true, _) => 0xFFFF_FFFD,
            (false, true) => 0xFFFF_FFF1,
            (false, false) => 0xFFFF_FFF9,
        };
        self.lr = if self.fpca { exc_return & !0x10 } else { exc_return };
    }

    /// Switch to Handler mode for exception `number`. Returns the address
    /// of its vector, to branch to with [`Cpu::vectored`].
    fn activate(&mut self, number: u32) -> u32 {
        // Exception entry clears the local monitor (DDI 0403E.e B1.5.6).
        self.exclusive = None;
        self.ipsr = number;
        self.spsel = false;
        // ExceptionTaken(): "Mark Floating-point inactive".
        self.fpca = false;
        self.itstate = ItState::default();
        self.scs.nvic.activate(number);
        self.event = true;
        self.sleep = None;
        self.scs.vtor.wrapping_add(4 * number)
    }

    /// Branch to the handler at `vector`.
    fn vectored(&mut self, vector: u32) {
        // A vector without bit 0 makes the handler's first instruction
        // fault (100166 0001-04 section 3.9.1).
        self.thumb = vector & 1 != 0;
        self.branch_to(vector);
        // The cycles of the entry count to the handler's first instruction
        // (section 3.9.2). How its width and alignment change them is not
        // measured.
        self.refilled = false;
    }

    /// The first part of an exception return: check EXC_RETURN, and leave
    /// the handler. Then the next handler runs at once, the frame is
    /// unstacked, or the return raises an INVPC UsageFault. DDI 0403E.e
    /// B1.5.8, "Exception return behavior" and ExceptionReturn().
    fn handler_leave(&mut self, exc_return: u32) -> Result<Return, ComponentFault> {
        // With the FP extension, bits [27:5] must be ones (ExceptionReturn()).
        if exc_return & 0x0FFF_FFE0 != 0x0FFF_FFE0 {
            return Err(self.unpredictable_fault("an EXC_RETURN with a bit of [27:5] clear"));
        }
        // Bit 4 clear: the frame has room for the floating-point state, which
        // only a core with the FP extension stacks.
        let extended = exc_return & 0x10 == 0;
        if extended && !self.config.fpu {
            return Err(self.unpredictable_fault("an EXC_RETURN with bit 4 clear without an FPU"));
        }
        let returning = self.ipsr;
        let inactive = !self.scs.nvic.is_active(returning);
        let nested = self.scs.nvic.active_count();
        // Exception return clears the local monitor, and DeActivate() clears
        // FAULTMASK unless it returns from NMI.
        self.exclusive = None;
        self.scs.nvic.deactivate(returning);
        if returning != exception::NMI {
            self.faultmask = false;
        }
        // CCR.NONBASETHRDENA stays clear: Thread mode may not be returned
        // to with other exceptions active.
        let target = match exc_return & 0xF {
            0b0001 => Ok((true, false)),
            0b1001 if nested == 1 => Ok((false, false)),
            0b1101 if nested == 1 => Ok((false, true)),
            0b1001 | 0b1101 => {
                Err("an exception return to Thread mode with other exceptions active")
            }
            _ => Err("an exception return with a reserved EXC_RETURN"),
        };
        let (to_handler, use_psp) = match (inactive, target) {
            (true, _) => {
                return Ok(Return::Invalid("an exception return from an inactive handler"));
            }
            (false, Err(why)) => return Ok(Return::Invalid(why)),
            (false, Ok(target)) => target,
        };

        // A line still high makes its interrupt pending again as the
        // handler returns.
        self.event |= self.scs.nvic.latch();

        // Tail-chaining: the frame stays on the stack for the next handler.
        if let Some(next) = self.scs.nvic.to_take(self.masks()) {
            self.lr = exc_return;
            return Ok(Return::Chain(next));
        }
        let frame = if use_psp { self.psp } else { self.msp };
        Ok(Return::Unstack { frame, to_handler, use_psp, extended })
    }

    /// Whether an exception return to a frame with room for the
    /// floating-point state is to unstack it: not if its lazy save never
    /// happened. Unstacking it checks that CPACR permits it (DDI 0403E.e
    /// B1.5.8, PopStack()).
    fn fp_to_unstack(&self) -> Result<bool, ComponentFault> {
        if self.scs.lspact() {
            return Ok(false);
        }
        if !self.fp_permitted() {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception return that unstacks the floating-point state while CPACR \
                       denies access, which raises a NOCP UsageFault as it unstacks",
            });
        }
        Ok(true)
    }

    /// The last part of an exception return: carry on with the registers
    /// unstacked from `frame`, and the floating-point state if `fp`. The
    /// return is to Handler mode if `to_handler`, using the process stack
    /// if `use_psp`, from a frame with room for the floating-point state if
    /// `extended`.
    fn unstacked(
        &mut self,
        words: [u32; 8],
        fp: Option<[u32; 17]>,
        frame: u32,
        (to_handler, use_psp, extended): (bool, bool, bool),
    ) -> Result<Unstacked, ComponentFault> {
        let [r0, r1, r2, r3, r12, lr, pc, xpsr] = words;
        // PopStack(): "UNPREDICTABLE if the new PC not halfword aligned".
        if pc & 1 != 0 {
            return Err(self.unpredictable_fault("an exception return to an odd address"));
        }
        let ipsr = xpsr & 0x1FF;
        let itstate = (xpsr >> 25 & 3 | (xpsr >> 10 & 0x3F) << 2) as u8;
        // ICI bits, as an interrupted LDM or STM leaves them, read as IT bits
        // with IT[3:0] clear and IT[7:4] not (B1.4.2 table B1-2). The model
        // never interrupts LDM or STM, so only a frame that software made
        // has them.
        if itstate & 0xF == 0 && itstate != 0 {
            return Err(ComponentFault::Unsupported {
                pc: self.at,
                what: "an exception return to an interrupted LDM or STM",
            });
        }
        self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
        self.r[12] = r12;
        self.lr = lr;
        self.pc = pc;
        self.apsr = xpsr & self.apsr_bits();
        self.thumb = xpsr >> 24 & 1 != 0;
        self.itstate = ItState(itstate);
        self.ipsr = ipsr;
        if extended {
            match fp {
                Some(state) => {
                    self.s[..16].copy_from_slice(&state[..16]);
                    self.fpscr = state[16];
                }
                // The state is still in the registers.
                None => self.scs.lspact_set(false),
            }
        }
        // PopStack(): the padding word is taken back only where the frame was
        // aligned to 8 bytes, by setting bit 2.
        let padded = (self.scs.stkalign || extended) && xpsr >> 9 & 1 != 0;
        let size = if extended { 0x68 } else { 0x20 };
        let top = frame.wrapping_add(size) | u32::from(padded) << 2;
        if use_psp {
            self.psp = top;
        } else {
            self.msp = top;
        }
        self.spsel = use_psp;
        // CONTROL.FPCA = NOT(EXC_RETURN<4>) (PopStack()).
        self.fpca = extended;
        if to_handler != (ipsr != 0) {
            return Ok(Unstacked::Inconsistent {
                use_psp,
                why: "an exception return whose stacked IPSR does not match EXC_RETURN",
            });
        }
        self.event = true;
        if !to_handler && self.scs.sleep_on_exit {
            self.go_to_sleep(Sleep::Interrupt)?;
        }
        Ok(Unstacked::Done(if fp.is_some() { FP_RETURN_CYCLES } else { RETURN_CYCLES }))
    }

    /// Sleep, deeply if SCR.SLEEPDEEP selects that. It is a fault if the
    /// chip does not model it. WFI, WFE and sleep-on-exit all come here.
    fn go_to_sleep(&mut self, sleep: Sleep) -> Result<(), ComponentFault> {
        if self.scs.sleep_deep {
            if !self.config.deep_sleep {
                return Err(deep_sleep::UNMODELLED);
            }
            self.deep_sleep = Some(DeepSleep::Entering(deep_sleep::DEEP_SLEEP));
        } else if self.config.hears_sleep {
            self.deep_sleep = Some(DeepSleep::Entering(deep_sleep::SLEEP));
        }
        self.sleep = Some(sleep);
        Ok(())
    }

    /// The fault for UNPREDICTABLE behaviour of the instruction at
    /// `self.at`, outside an instruction's own checks.
    fn unpredictable_fault(&self, what: &'static str) -> ComponentFault {
        ComponentFault::Unpredictable { pc: self.at, what }
    }

    /// The exception that handles `fault`, or with `None` an SVC that
    /// cannot preempt, which escalates. Stops the run where that is a
    /// HardFault that cannot be taken.
    fn fault_handler(
        &mut self,
        fault: Option<Fault>,
        why: &'static str,
    ) -> Result<u32, ComponentFault> {
        let masks = self.masks();
        let number = match fault {
            Some(fault) => self.scs.raise(fault, masks),
            None => self.scs.escalate(),
        };
        if number == exception::HARD_FAULT {
            self.can_take_hard_fault(why)?;
        }
        Ok(number)
    }

    /// What `fault` comes to, which the chip answered an instruction's `access`
    /// with. One that the hardware refuses with a bus error raises a BusFault
    /// if it is of a single load or store, and any other stops the run.
    ///
    /// A load has PRECISERR, with its address in BFAR. A store is buffered, so
    /// that the core goes on, and has IMPRECISERR. DDI 0403E.e has that fault
    /// "set to the Pending state", and treated as a HardFault if it is disabled
    /// (section B1.5.4). By PM0214 rev 10 "the return address in the stack
    /// frame is not related to the instruction that caused the error" (section
    /// 4.4.12). Here it is that of the next instruction. On an nRF52840-QIAA-D
    /// it was a few after that.
    fn bus_error(&mut self, fault: ComponentFault, access: Access) -> Result<(), Trap> {
        let ComponentFault::Peripheral { fault: PeripheralFault::Refused { addr }, .. } = fault
        else {
            return Err(fault.into());
        };
        match access {
            Access::Load { .. } => Err(Trap::Raise(Fault::PreciseBusError(addr), "a bus error")),
            // Nothing is left of it but the writeback of its base.
            Access::Store { .. } if memory::completed(self, access, 0).is_none() => {
                if self.scs.bus_fault_pend(Fault::ImpreciseBusError) {
                    return Ok(());
                }
                // "This fault does not cause a lockup" (section B1.5.15).
                if self.scs.nvic.execution_priority(self.masks()) < 0 {
                    let what = "a bus error of a store at the priority of a HardFault or above";
                    return Err(ComponentFault::Unsupported { pc: self.at, what }.into());
                }
                self.at = self.pc;
                Err(Trap::Raise(Fault::ImpreciseBusError, "a bus error of a store"))
            }
            _ => Err(fault.into()),
        }
    }

    /// Whether a HardFault for the instruction at `self.at` can be taken.
    /// If not, the run stops.
    fn can_take_hard_fault(&self, why: &'static str) -> Result<(), ComponentFault> {
        if self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why });
        }
        // At priority -1 or higher, in the HardFault or NMI handler or with
        // FAULTMASK set, no handler can run: lockup (DDI 0403E.e B1.5.15).
        if self.scs.nvic.execution_priority(self.masks())
            <= self.scs.nvic.priority(exception::HARD_FAULT)
        {
            return Err(ComponentFault::Lockup { pc: self.at, why });
        }
        Ok(())
    }

    /// Whether an SVC can preempt what runs now. If not, it escalates.
    fn svc_preempts(&self) -> bool {
        self.scs.nvic.group_priority(exception::SVCALL)
            < self.scs.nvic.execution_priority(self.masks())
    }

    /// The priority masks, as the System Control Space takes them.
    fn masks(&self) -> Masks {
        Masks { primask: self.primask, basepri: self.basepri, faultmask: self.faultmask }
    }

    // ---- interrupts and sleep ----

    /// Set the interrupt request lines from the chip: bit n of word i for
    /// IRQ 64i + n, and at [`NMI_LINE`](crate::nvic::NMI_LINE) the NMI's. A
    /// line that is high keeps its interrupt pending.
    pub fn irq_lines_set(&mut self, lines: &[u64]) {
        self.event |= self.scs.nvic.lines_set(lines);
    }

    /// Latch the AUXFAULT inputs that are high into AFSR (100166 0001-04
    /// section 4.4). They raise no exception.
    pub fn aux_fault(&mut self, inputs: u32) {
        self.scs.aux_fault(inputs);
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
        let skipped = cycle.saturating_sub(self.now);
        self.now += skipped;
        if self.sleeping() {
            self.scs.dwt.sleep(skipped);
        } else {
            self.fetch_unit.skip(skipped as i64);
        }
    }

    /// Whether an instruction that branches to itself takes as long each time.
    /// With wait states, the first few may not.
    pub(crate) fn is_steady(&self) -> bool {
        self.fetch_unit.is_steady().unwrap_or(true)
    }

    /// Whether the core would do anything at the current cycle: take an
    /// exception, or wake up. Changes nothing the program can see.
    pub fn has_work(&mut self) -> bool {
        self.scs.sync(self.now);
        self.event |= self.scs.nvic.latch();
        match self.sleep {
            None => self.scs.nvic.to_take(self.masks()).is_some(),
            Some(Sleep::Interrupt) => {
                self.scs.nvic.to_take(Masks { primask: false, ..self.masks() }).is_some()
            }
            Some(Sleep::Event) => self.event || self.scs.nvic.to_take(self.masks()).is_some(),
        }
    }

    /// Whether something wakes the sleeping core.
    fn wakes(&mut self) -> bool {
        match self.sleep {
            None => true,
            Some(Sleep::Interrupt) => {
                self.scs.nvic.to_take(Masks { primask: false, ..self.masks() }).is_some()
            }
            // The event stays in its register, for the next WFE.
            Some(Sleep::Event) => self.event || self.scs.nvic.to_take(self.masks()).is_some(),
        }
    }

    // ---- execution ----

    /// The cycles since a store requested exception `number`, if it did
    /// so within the cycles the core runs on for: those count towards the
    /// entry. See [`RUN_ON_CYCLES`].
    fn since_request(&self, number: u32) -> Cycles {
        let (numbers, cycle) = self.requested;
        match self.now - cycle {
            since if numbers.contains(number) && since <= RUN_ON_CYCLES => since as Cycles,
            _ => 0,
        }
    }

    /// Run until the next instruction boundary: take an exception, or
    /// execute one instruction. Returns the cycles that took, which can be
    /// 0 for an instruction that pipelines or folds. It is 0 too if the core
    /// is asleep and nothing wakes it, as [`Cpu::sleeping`] tells: then let
    /// time pass with [`Cpu::skip_until`].
    pub fn step(&mut self, bus: &mut impl Bus<Io = Infallible>) -> Result<Cycles, ComponentFault> {
        let start = self.now;
        if self.begin(bus).is_none() {
            self.finish_at_once(bus)?;
        }
        Ok((self.now - start) as Cycles)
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
        if self.sleep.is_some() {
            if !self.wakes() {
                return Some(0);
            }
            self.sleep = None;
        }
        if let Some(number) = self.scs.nvic.to_take(self.masks()) {
            self.slow = Some(Slow::Exception(number));
            return None;
        }
        self.at = self.pc;
        let result = if self.thumb {
            match self.decode(bus) {
                Some(result) => result,
                None => {
                    self.slow = Some(Slow::Fetch);
                    return None;
                }
            }
        } else {
            // An INVSTATE UsageFault (DDI 0403E.e A3.2).
            Err(Trap::Raise(Fault::InvalidState, "execution without the Thumb bit"))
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

    /// Fetch the instruction and run it.
    ///
    /// `None` if the bus leaves a halfword of it to whoever runs the
    /// core. Nothing has happened then.
    fn decode(&mut self, bus: &mut impl Bus) -> Option<Exec> {
        Some(match fetch::at_once(self, bus)? {
            Ok((op, op2)) => self.execute(bus, op, op2),
            Err(trap) => Err(trap),
        })
    }

    /// Run the instruction `op`, with its second halfword if it has one.
    ///
    /// On a revision Y STM32F303RET6, a 32-bit instruction at a halfword
    /// address that a branch lands on takes a cycle more, as its halfwords
    /// come in two fetches.
    fn execute(&mut self, bus: &mut (impl Bus + ?Sized), op: u16, op2: Option<u16>) -> Exec {
        self.landed = std::mem::take(&mut self.refilled);
        if bus.wait_states().is_some() {
            return self.execute_waiting(bus, op, op2);
        }
        let split = self.landed && op2.is_some() && self.at & 2 != 0;
        self.run(bus, op, op2).map(|cycles| cycles + Cycles::from(split))
    }

    /// Run the instruction `op` as [`Cpu::execute`] does, on a bus that has a
    /// memory with wait states. The instruction may be in it, or read it.
    ///
    /// Apart from that, so that a chip without one does not pay for it.
    #[inline(never)]
    fn execute_waiting(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        op: u16,
        op2: Option<u16>,
    ) -> Exec {
        let len = if op2.is_some() { 4 } else { 2 };
        let fetched = self.fetch_unit.follows(self.at) || bus.has_wait_states(self.at);
        let mut split = false;
        let after_store = matches!(self.pipeline, Pipeline::Store(_));
        let start = self.now as i64;
        if fetched {
            let waits = bus.wait_states().expect("the bus has wait states");
            let wait = self.fetch_unit.get(self.at, len, start, self.landed, waits);
            // What comes late finds the pipeline empty.
            if wait > 0 {
                self.pipeline = Pipeline::Empty;
                self.written = 0;
                self.now += u64::from(wait);
                bus.delay(wait);
            }
            self.folds &= self.fetch_unit.can_fold();
            if !self.fetch_unit.is_in_time()
                && matches!(self.pipeline, Pipeline::Load(_) | Pipeline::Stored)
            {
                self.pipeline = Pipeline::Empty;
            }
        } else {
            self.fetch_unit.stop();
            split = self.landed && op2.is_some() && self.at & 2 != 0;
        }
        self.shift = 0;
        self.loads = None;
        let now = self.now as i64;
        let result = self.run(bus, op, op2);
        let overlapped = self.shift < 0 && pipeline::is_nop(op, op2);
        let Ok(cycles) = result else {
            self.fetch_unit.stop();
            return result;
        };
        let end = self.at.wrapping_add(len);
        let at = now + self.shift;
        if fetched {
            let nop_after_store = after_store && pipeline::is_nop(op, op2);
            self.fetch_unit.execute(&Executed { at, end, overlapped, nop_after_store });
        }
        let mut cycles = cycles + Cycles::from(split);
        if let Some(access) = self.loads.take() {
            let waits = bus.wait_states().expect("the bus has wait states");
            let mut asked = at;
            for addr in access.parts() {
                let came = self.fetch_unit.read(addr, asked, waits);
                cycles += (came - asked - 1) as Cycles;
                asked = came;
            }
        }
        if !fetched {
            return Ok(cycles);
        }
        let target = pipeline::conditional_target(self.at, op, op2);
        let refill = now + i64::from(cycles) - fetch_unit::REFILL;
        if self.refilled && !bus.has_wait_states(self.pc) {
            self.fetch_unit.stop();
            return Ok(cycles);
        }
        let waits = bus.wait_states().expect("the bus has wait states");
        if self.refilled {
            let asked = match target {
                Some(_) if waits.keeps_address() && op >> 12 == 0b1011 => Asked::At(at),
                Some(_) => Asked::DecodeConditional,
                None if pipeline::is_immediate_branch(op, op2) => Asked::Decode,
                None => Asked::At(refill),
            };
            self.fetch_unit.branch(self.pc, asked, waits);
        } else if let Some(target) = target {
            self.fetch_unit.branch_not_taken(target, waits);
        }
        self.fetch_unit.took(self.at, now + i64::from(cycles) - start);
        Ok(cycles)
    }

    /// Run the instruction `op`, with its second halfword if it has one, once
    /// it is there.
    #[inline(always)]
    fn run(&mut self, bus: &mut (impl Bus + ?Sized), op: u16, op2: Option<u16>) -> Exec {
        let in_block = self.itstate.in_block();
        let result = self.conditional(bus, op, op2);
        let overlapped = std::mem::take(&mut self.overlapped);
        self.folds = !in_block && op2.is_none() && folds_onto(op) && !overlapped;
        result
    }

    /// Run the instruction `op`, with its second halfword if it has one,
    /// under the condition of the IT block it is in, if any.
    fn conditional(&mut self, bus: &mut (impl Bus + ?Sized), op: u16, op2: Option<u16>) -> Exec {
        self.pc = self.at.wrapping_add(if op2.is_some() { 4 } else { 2 });
        let before = (std::mem::take(&mut self.pipeline), std::mem::take(&mut self.written));
        self.wrote_before = before.1;
        self.pipeline = Pipeline::Wrote;
        if !self.itstate.in_block() {
            let result = match op2 {
                Some(op2) => self.execute32(bus, op, op2),
                None => self.execute16(bus, op),
            };
            return self.timed(before, op, op2, result);
        }
        it::check(self, self.itstate, op, op2)?;
        let cond = self.itstate.condition();
        // BKPT "executes as such both inside and outside an IT instruction
        // block" (DDI 0403E.e A7.7.17).
        let bkpt = op2.is_none() && op >> 8 == 0xBE;
        let result = if !bkpt && !crate::alu::condition(self.apsr, cond) {
            // An instruction that fails its condition does nothing, even an
            // undefined one (A7.3.2). 100166 0001-04 does not give its
            // cycles. On a revision Y STM32F303RET6 it takes 1, a load, a
            // store and a division too.
            Ok(1)
        } else {
            let result = match op2 {
                Some(op2) => self.execute32(bus, op, op2),
                None => {
                    // 16-bit data processing does not set the flags in an IT
                    // block, apart from CMP, CMN and TST (A7.7.38).
                    let apsr = self.apsr;
                    let result = self.execute16(bus, op);
                    if it::sets_flags_outside_it_blocks(op) {
                        self.apsr = apsr;
                    }
                    result
                }
            };
            self.timed(before, op, op2, result)
        };
        // An instruction that completes, or SVC, moves the block on. One that
        // faults is returned to with ITSTATE as it was (B1.5.6).
        if matches!(result, Ok(_) | Err(Trap::Svc)) {
            self.itstate.advance();
        }
        result
    }

    /// The cycles of an instruction that ran, given what the one before
    /// left: `before`. Records what it leaves for the next.
    fn timed(&mut self, before: (Pipeline, u16), op: u16, op2: Option<u16>, result: Exec) -> Exec {
        let address = pipeline::address_use(op, op2);
        let (port, unbuffered) = (self.port.take(), std::mem::take(&mut self.unbuffered));
        // A branch has emptied the pipeline already.
        if self.pipeline == Pipeline::Wrote
            && let Some(address) = address
        {
            let leaves = if unbuffered { pipeline::Leaves::Load } else { address.leaves };
            self.pipeline = leaves.on(port);
        }
        let mut cycles = result?;
        let alone = cycles;
        match address {
            Some(address) => {
                cycles = pipeline::pipelined(before.0, before.1, address, port, cycles);
                // After an unaligned store, which leaves what a load does, the
                // wait takes back what the pipelining gained.
                if std::mem::take(&mut self.store_delays)
                    && (before.0 == Pipeline::Store(Port::System) || cycles < alone)
                {
                    cycles += 1;
                }
                if self.pipeline == Pipeline::Stored
                    && cycles == 1
                    && let Some(port) = port
                {
                    self.pipeline = Pipeline::Store(port);
                }
            }
            None if matches!(before.0, Pipeline::Load(_) | Pipeline::Stored)
                && pipeline::is_nop(op, op2)
                && !self.itstate.in_block() =>
            {
                cycles = 0;
                self.overlapped = true;
            }
            None => {}
        }
        if cycles != alone {
            self.shift = i64::from(cycles) - i64::from(alone);
        }
        Ok(cycles)
    }

    /// Do an instruction's memory access as far as the bus can at once,
    /// and leave the rest to the slow part. The instruction takes
    /// `cycles`, and a cycle more for each part past the first of an
    /// unaligned access (100166 0001-04 section 3.3.3).
    ///
    /// Section 3.3.3 also says "A STR or STRH cannot delay the processor
    /// because of the write buffer", which the PPB has none of (section
    /// 3.5). On a revision Y STM32F303RET6, a store that does not go through
    /// the buffer, being unaligned or to the PPB, takes as long as a load: 2
    /// cycles, and 1 a part past the first. It leaves what a load does for
    /// the next access.
    fn leave(&mut self, bus: &mut (impl Bus + ?Sized), access: Access, cycles: Cycles) -> Exec {
        self.port = match access {
            Access::Load { addr, .. } | Access::Store { addr, .. } | Access::Float { addr, .. } => {
                Some(Port::of(addr))
            }
            _ => None,
        };
        let extra = match access.single() {
            Some((addr, size)) => {
                self.check_unaligned(addr, size)?;
                let parts = Split::count(addr, size);
                self.unbuffered = matches!(access, Access::Store { .. })
                    && (parts > 1 || self.port == Some(Port::Ppb));
                parts - 1 + Cycles::from(self.unbuffered)
            }
            None => 0,
        };
        if access.is_load() {
            self.store_delays = match self.stored.take() {
                Some(store) => bus.store_delays_load(store, access.range().0),
                None => false,
            };
            if bus.wait_states().is_some() {
                self.loads = Some(access).filter(|access| bus.has_wait_states(access.range().0));
            }
        } else {
            self.stored = Some(access.range().0);
        }
        let access = if self.config.bit_band { self.bit_banded(access)? } else { access };
        self.access = memory::proceed(self, bus, access)?;
        Ok(cycles + extra)
    }

    /// The cycles of what an instruction left to do, which is done or
    /// started here. `refill` is the P of the branch, if it is one, and
    /// `immediate` as [`access_cycles`] takes it.
    #[inline]
    fn effect(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        effect: Effect,
        refill: impl FnOnce(&Cpu) -> Cycles,
        immediate: bool,
    ) -> Exec {
        match effect {
            Effect::Done => Ok(1),
            Effect::Branched => Ok(1 + refill(self)),
            Effect::Access(access) => {
                let cycles = access_cycles(&access, immediate);
                self.leave(bus, access, cycles)
            }
        }
    }

    /// The 16-bit Thumb instructions (DDI 0403E.e A5.2).
    fn execute16(&mut self, bus: &mut (impl Bus + ?Sized), op: u16) -> Exec {
        let op = u32::from(op);
        match op >> 8 {
            0x47 => self.branch_exchange(op),
            0xB6 => self.state_change(op),
            // Without a debugger attached, BKPT escalates to a HardFault
            // (DDI 0403E.e B1.5.14 and C1.4).
            0xBE => Err(Trap::Raise(Fault::Breakpoint, "BKPT without a debugger")),
            0xBF => self.it_or_hint(op),
            0xDF => Err(Trap::Svc),
            _ => {
                let refill = |cpu: &Cpu| match op >> 8 {
                    // MOV PC, Rm.
                    0x46 => cpu.register_refill((op >> 3 & 0xF) as usize),
                    // CBZ and CBNZ: 1 cycle, or 1+P taken (100166 0001-04
                    // table 3-1).
                    0xB0..=0xBF => LATE_REFILL,
                    _ => REFILL,
                };
                // The loads and stores with a register offset are 0101.
                let immediate = op >> 12 != 0b0101;
                basic::execute(self, op, |cpu, effect| cpu.effect(bus, effect, refill, immediate))
            }
        }
    }

    /// BX and BLX (DDI 0403E.e A5.2.3).
    fn branch_exchange(&mut self, op: u32) -> Exec {
        let m = (op >> 3 & 0xF) as usize;
        if op & 7 != 0 {
            return Err(self.unpredictable("BX or BLX with nonzero low bits"));
        }
        let target = self.reg(m);
        if op & (1 << 7) != 0 {
            if m == PC {
                return Err(self.unpredictable("BLX PC"));
            }
            self.reg_set(LR, self.at.wrapping_add(2) | 1);
        }
        self.bx_write_pc(target);
        Ok(1 + self.register_refill(m))
    }

    /// CPS (DDI 0403E.e B5.2.1). Unprivileged, it does nothing.
    fn state_change(&mut self, op: u32) -> Exec {
        if op & 0xEC != 0x60 || op & 3 == 0 {
            return Err(self.undefined());
        }
        if !self.privileged() {
            return Ok(1);
        }
        let (disable, before) = (op & 0x10 != 0, self.masks());
        if op & 1 != 0 {
            self.faultmask_set(disable);
        }
        if op & 2 != 0 {
            self.primask = disable;
        }
        Ok(self.mask_cycles(before))
    }

    /// IT, and the 16-bit hints (DDI 0403E.e table A5-7). IT takes one
    /// cycle, unless it folds onto the instruction before (100166 0001-04
    /// table 3-1), as [`folds_onto`] says.
    fn it_or_hint(&mut self, op: u32) -> Exec {
        if op & 0xF == 0 {
            return self.hint(op >> 4 & 0xF);
        }
        let Some(state) = ItState::start(op) else {
            return Err(self.unpredictable("IT with an invalid condition"));
        };
        self.itstate = state;
        if self.folds {
            self.shift = -1;
            return Ok(0);
        }
        Ok(1)
    }

    /// The hint numbered `number`, of the 16-bit hints (DDI 0403E.e table
    /// A5-7) or the 32-bit ones (table A5-14). Each takes 1 cycle, but for a
    /// NOP after a load: see [`pipeline`].
    fn hint(&mut self, number: u32) -> Exec {
        match number {
            // NOP, YIELD, CSDB, which has no speculation to stop here, and
            // DBG, a hint to a debugger, of which there is none.
            0 | 1 | 0x14 | 0xF0..=0xFF => Ok(1),
            2 => {
                // WFE: sleep unless an event is pending.
                if !std::mem::take(&mut self.event) {
                    self.go_to_sleep(Sleep::Event)?;
                }
                Ok(1)
            }
            3 => {
                self.go_to_sleep(Sleep::Interrupt)?;
                Ok(1)
            }
            4 => {
                self.event = true;
                Ok(1)
            }
            _ => Err(self.unsupported("an unallocated hint")),
        }
    }

    /// Set or clear FAULTMASK, as CPS and MSR do once they find the core
    /// privileged. It cannot be set at priority -1 or -2, where it is left
    /// as it is (DDI 0403E.e B5.2.1 and B5.2.3).
    fn faultmask_set(&mut self, set: bool) {
        if !set || self.scs.nvic.execution_priority(self.masks()) > -1 {
            self.faultmask = set;
        }
    }

    /// The cycles of CPS or MSR, which changed the masks from `before`.
    /// Table 3-1 of 100166 0001-04 gives "1 or 2". On a revision Y
    /// STM32F303RET6 it is 2 where PRIMASK, FAULTMASK or BASEPRI masks more
    /// than it did, whatever the others mask, and 1 otherwise.
    fn mask_cycles(&self, before: Masks) -> Cycles {
        let after = self.masks();
        let basepri = after.basepri != 0 && (before.basepri == 0 || after.basepri < before.basepri);
        let raised = after.primask && !before.primask || after.faultmask && !before.faultmask;
        if raised || basepri { 2 } else { 1 }
    }

    /// P after BX, BLX or MOV PC through register `m`: on a revision Y
    /// STM32F303RET6, the core speculates the target in LR, unless the
    /// instruction before wrote LR and did not branch, as BL does, and no
    /// other.
    fn register_refill(&self, m: usize) -> Cycles {
        let late = self.wrote_before & (1 << LR) != 0 && !self.landed;
        if m == LR && !late { REFILL } else { LATE_REFILL }
    }

    /// The 32-bit instructions (DDI 0403E.e A5.3). Each class of table A5-9
    /// that is not modelled yet faults, naming it.
    fn execute32(&mut self, bus: &mut (impl Bus + ?Sized), op1: u16, op2: u16) -> Exec {
        let (op1, op2) = (u32::from(op1), u32::from(op2));
        let class = op1 >> 4 & 0x7F;
        match op1 >> 11 & 3 {
            0b01 if class >> 5 == 0b01 => integer::shifted_register(self, op1, op2).map(|()| 1),
            0b01 if class & 0b110_0100 == 0 => {
                let access = load_store::multiple(self, op1, op2)?;
                self.leave(bus, access, access_cycles(&access, false))
            }
            0b01 if class >> 5 == 0 => self.dual_or_table(bus, op1, op2),
            0b01 => self.coprocessor(bus, op1, op2),
            0b10 if op2 & 0x8000 != 0 => self.branch_or_control(op1, op2),
            0b10 if class & 0b10_0000 == 0 => {
                integer::modified_immediate(self, op1, op2).map(|()| 1)
            }
            0b10 => integer::plain_immediate(self, op1, op2).map(|()| 1),
            _ => match class {
                // Unallocated, or UNDEFINED.
                0b001_0000..=0b001_1111 if class & 1 == 0 => Err(self.undefined()),
                0b000_0000..=0b001_1111 if class & 0b111 == 0b111 => Err(self.undefined()),
                0b000_0000..=0b001_1111 => self.single(bus, op1, op2),
                0b010_0000..=0b010_1111 => integer::register(self, op1, op2).map(|()| 1),
                0b011_0000..=0b011_0111 => integer::multiply(self, op1, op2).map(|()| 1),
                0b011_1000..=0b011_1111 => {
                    let cycles = self.long_cycles(op1, op2);
                    integer::long_multiply_or_divide(self, op1, op2).map(|()| cycles)
                }
                _ => self.coprocessor(bus, op1, op2),
            },
        }
    }

    /// The cycles of the long multiply or division about to run: 1, or
    /// [`divide_cycles`] for the values it divides.
    fn long_cycles(&self, op1: u32, op2: u32) -> Cycles {
        let op = op1 >> 4 & 7;
        if op2 >> 4 & 0xF != 0xF || op & 1 == 0 {
            return 1;
        }
        divide_cycles(op == 1, self.reg((op1 & 0xF) as usize), self.reg((op2 & 0xF) as usize))
    }

    /// Branches and miscellaneous control (DDI 0403E.e A5.3.4 table A5-13).
    fn branch_or_control(&mut self, op1: u32, op2: u32) -> Exec {
        let op = op1 >> 4 & 0x7F;
        match op2 >> 12 & 0b101 {
            0b101 => {
                integer::branch_with_link(self, op1, op2);
                Ok(1 + REFILL)
            }
            0b001 => Ok(1 + if integer::wide_branch(self, op1, op2) { REFILL } else { 0 }),
            // UDF.W.
            _ if op2 >> 12 & 0b111 == 0b010 && op == 0b111_1111 => Err(self.undefined()),
            0b000 if op & 0b011_1000 != 0b011_1000 => {
                Ok(1 + if integer::wide_branch(self, op1, op2) { REFILL } else { 0 })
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

    /// The 32-bit hints (DDI 0403E.e A5.3.4 table A5-14). Their op1 field
    /// makes CPS on other profiles, and is UNDEFINED here.
    fn hint32(&mut self, op1: u32, op2: u32) -> Exec {
        if op2 >> 8 & 7 != 0 {
            return Err(self.undefined());
        }
        if op1 & 0xF != 0xF || op2 & 0x2000 != 0 {
            return Err(self.unpredictable("a 32-bit hint with a (1) bit clear or a (0) bit set"));
        }
        self.hint(op2 & 0xFF)
    }

    /// Miscellaneous control instructions (DDI 0403E.e A5.3.4 table A5-15).
    fn misc_control(&mut self, op2: u32) -> Exec {
        match op2 >> 4 & 0xF {
            // DSB, SSBB and PSSBB, and DMB: with one core and no caches
            // there is nothing to wait for, so B is 0 (100166 0001-04 table
            // 3-1).
            0b0100 | 0b0101 => Ok(1),
            // ISB: "the minimum number of cycles is equivalent to the number
            // required for a pipeline refill" (table 3-1). On an
            // STM32F411RET6 it takes 3, as it goes to the next instruction
            // like a branch that the core does not speculate.
            0b0110 => {
                self.branch_to(self.pc);
                Ok(1 + LATE_REFILL)
            }
            // CLREX.
            0b0010 => {
                self.exclusive = None;
                Ok(1)
            }
            _ => Err(self.undefined()),
        }
    }

    /// MSR (DDI 0403E.e A7.7.83, B5.2.3).
    fn msr(&mut self, op1: u32, op2: u32) -> Exec {
        let n = (op1 & 0xF) as usize;
        let sysm = op2 & 0xFF;
        let mask = op2 >> 10 & 3;
        if n == SP || n == PC || mask == 0 || op2 & 0x0300 != 0 || op1 & 0x10 != 0 {
            return Err(self.unpredictable("MSR with SP, PC, or a reserved field"));
        }
        let (value, before) = (self.reg(n), self.masks());
        match sysm {
            // Only the views that include APSR write it: N, Z, C, V and Q
            // with bit 1 of the mask, the GE bits with bit 0, which needs the
            // DSP extension (B5.2.3).
            sysm::APSR | sysm::IAPSR | sysm::EAPSR | sysm::XPSR => {
                if mask & 1 != 0 && !self.config.dsp {
                    return Err(self.unpredictable("MSR of the GE bits without the DSP extension"));
                }
                let bits =
                    if mask & 2 != 0 { NZCVQ } else { 0 } | if mask & 1 != 0 { dsp::GE } else { 0 };
                self.apsr = self.apsr & !bits | value & bits;
                Ok(1)
            }
            _ if mask != 0b10 => Err(self.unpredictable("MSR with a mask for another register")),
            // IPSR and EPSR cannot be written.
            sysm::IPSR | sysm::EPSR | sysm::IEPSR => Ok(1),
            // Unprivileged writes are ignored (B5.2.3).
            _ if !self.privileged() && matches!(sysm, sysm::MSP..=sysm::CONTROL) => Ok(1),
            sysm::MSP => {
                self.msp = value & !3;
                Ok(1)
            }
            sysm::PSP => {
                self.psp = value & !3;
                Ok(1)
            }
            sysm::PRIMASK => {
                self.primask = value & 1 != 0;
                Ok(self.mask_cycles(before))
            }
            // Its low bits are those of a priority that the NVIC does not
            // implement (DDI 0403E.e B1.4.3).
            sysm::BASEPRI => {
                self.basepri = self.scs.nvic.priority_bits(value);
                Ok(self.mask_cycles(before))
            }
            // BASEPRI_MAX only raises the priority it masks to.
            sysm::BASEPRI_MAX => {
                let new = self.scs.nvic.priority_bits(value);
                if new != 0 && (new < self.basepri || self.basepri == 0) {
                    self.basepri = new;
                }
                Ok(self.mask_cycles(before))
            }
            sysm::FAULTMASK => {
                self.faultmask_set(value & 1 != 0);
                Ok(self.mask_cycles(before))
            }
            sysm::CONTROL => {
                self.npriv = value & 1 != 0;
                if self.ipsr == 0 {
                    self.spsel = value & 2 != 0;
                }
                if self.config.fpu {
                    self.fpca = value & 4 != 0;
                }
                Ok(1)
            }
            _ => Err(self.unpredictable("MSR of an unknown register")),
        }
    }

    /// MRS (DDI 0403E.e A7.7.82, B5.2.2).
    fn mrs(&mut self, op2: u32) -> Exec {
        let d = (op2 >> 8 & 0xF) as usize;
        let sysm = op2 & 0xFF;
        if d == SP || d == PC {
            return Err(self.unpredictable("MRS into SP or PC"));
        }
        let value = match sysm {
            sysm::APSR..=sysm::XPSR | sysm::IPSR..=sysm::IEPSR => {
                // The PSR views: bit 0 of SYSm adds IPSR, bit 2 leaves out
                // APSR. EPSR reads as zero.
                let mut value = 0;
                if sysm & 1 != 0 {
                    value |= self.ipsr & 0x1FF;
                }
                if sysm & 4 == 0 {
                    value |= self.apsr;
                }
                value
            }
            // An unprivileged read of a stack pointer or a mask returns 0
            // (B5.2.2).
            sysm::MSP..=sysm::FAULTMASK if !self.privileged() => 0,
            sysm::MSP => self.msp,
            sysm::PSP => self.psp,
            sysm::PRIMASK => u32::from(self.primask),
            sysm::BASEPRI | sysm::BASEPRI_MAX => u32::from(self.basepri),
            sysm::FAULTMASK => u32::from(self.faultmask),
            sysm::CONTROL => self.control(),
            _ => return Err(self.unpredictable("MRS of an unknown register")),
        };
        self.reg_set(d, value);
        Ok(1)
    }
}

impl Thumb2 for Cpu {
    type Trap = Trap;

    fn reg(&self, n: usize) -> u32 {
        Cpu::reg(self, n)
    }

    fn reg_set(&mut self, n: usize, value: u32) {
        self.written |= 1 << n;
        match n {
            0..=12 => self.r[n] = value,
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
        self.scs.div_0_trp
    }

    /// A UsageFault (DDI 0403E.e B1.5.14).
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
        self.pipeline = Pipeline::Empty;
        self.refilled = true;
        self.folds = false;
    }

    /// BX, BLX and POP into PC. In Handler mode, an address starting with
    /// 0xF returns from the exception. Bit 0 becomes the T bit: without it
    /// the next instruction raises an INVSTATE UsageFault.
    fn bx_write_pc(&mut self, addr: u32) {
        if self.ipsr != 0 && addr >> 28 == 0xF {
            self.exc_return = Some(addr);
            return;
        }
        self.thumb = addr & 1 != 0;
        self.branch_to(addr);
    }

    fn check_fetch(&self, addr: u32) -> Result<(), Trap> {
        check_fetch(addr)
    }

    /// A data read by an instruction: from the core's own registers, or
    /// through the bus. `user` if made as unprivileged code makes it.
    fn load<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<u32, B::Io>, Trap> {
        debug_assert!(addr.is_multiple_of(size.bytes()), "accesses are split into aligned parts");
        if is_vendor(addr) {
            self.vendor_access(addr, user)?;
            return vendor_answer(bus.read(addr, size, &all, cycle));
        }
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            if let Some(offset) = self.dwt_access(addr, size, user)? {
                self.scs.dwt.traced_check()?;
                return Ok(Answer::Now(self.scs.dwt.read(offset, self.now + u64::from(cycle))?));
            }
            let offset = self.ppb_access(addr, size, user)?;
            let value = self.scs.read(offset, size, self.now + u64::from(cycle), self.ipsr)?;
            return Ok(Answer::Now(value));
        }
        Ok(bus.read(addr, size, &all, cycle)?)
    }

    /// A data write by an instruction: to the core's own registers, or
    /// through the bus. `user` if made as unprivileged code makes it.
    fn store<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, Trap> {
        debug_assert!(addr.is_multiple_of(size.bytes()), "accesses are split into aligned parts");
        if is_vendor(addr) {
            self.vendor_access(addr, user)?;
            return vendor_answer(bus.write(addr, size, value, &all, cycle));
        }
        if (PPB_FIRST..=PPB_LAST).contains(&addr) {
            if let Some(offset) = self.dwt_access(addr, size, user)? {
                self.scs.dwt.traced_check()?;
                self.scs.dwt.write(offset, value, self.now + u64::from(cycle))?;
                return Ok(Answer::Now(()));
            }
            let offset = self.ppb_access(addr, size, user)?;
            // "Software must not change the value of the ASPEN bit or LSPEN
            // bit while" CONTROL.FPCA is set (DDI 0403E.e B3.2.21).
            if offset == scs::FPCCR
                && self.config.fpu
                && self.fpca
                && self.scs.changes_fpccr_mode(value)
            {
                return Err(
                    self.unpredictable("changing FPCCR.ASPEN or LSPEN with CONTROL.FPCA set")
                );
            }
            let requests =
                self.scs.write(offset, size, value, self.now + u64::from(cycle), self.at)?;
            self.event |= requests.event;
            // The instruction completes, and the chip is asked for the reset
            // before the next one. DDI 0403E.e B3.2.6: SYSRESETREQ "does not
            // guarantee that the reset takes place immediately".
            self.reset_requested |= requests.reset;
            // The request comes in the cycle the store starts, a cycle
            // before its data.
            if !requests.pended.is_empty() {
                self.requested = (requests.pended, self.now + u64::from(cycle) - 1);
            }
            return Ok(Answer::Now(()));
        }
        Ok(bus.write(addr, size, value, &all, cycle)?)
    }

    fn preserved(&mut self) {
        self.scs.lspact_set(false);
    }
}
