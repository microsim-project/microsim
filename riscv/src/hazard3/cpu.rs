//! The Hazard3 core as the RP2350 has it: RV32IMAC with Zba, Zbb, Zbs,
//! Zbkb, Zcb, Zcmp, Xh3bextm and Xh3power so far.
//!
//! Instruction semantics follow the RISC-V unprivileged ISA, version
//! 20191213. Cycle counts follow the RP2350 datasheet f6dffdf503a8, section
//! 3.8.7, with no bus stalls: the bus adds those, once it can. Where the
//! datasheet leaves them open, they follow Hazard3's source at commit
//! 86fc4e3, which the datasheet's section 3.8.1.1 points to.
//!
//! The core runs in M-mode and U-mode, with the PMP and Xh3pmpm checking
//! fetches, loads and stores, as sections 3.8.1.3 and 3.8.3 say. It takes
//! exceptions and interrupts as traps, as section 3.8.4 says, with Xh3irq
//! for the external interrupts. An illegal instruction traps too, but the
//! core reports it, as firmware that runs one has almost always gone
//! astray. An instruction or CSR for hardware the core does not model
//! stops the run with a [`ComponentFault`] that names it. So does an AMO the
//! PMP refuses, which locks Hazard3 up.
//!
//! An access the bus fails with [`ComponentFault::BadDataAddress`] or
//! [`ComponentFault::BadProgramAddress`] is a bus error, and raises an access
//! fault exception. So is one that a peripheral refuses with
//! [`PeripheralFault::BadDataAddress`]. With any other fault it stops the run.

use std::convert::Infallible;

use microsim_core::{ComponentFault, PeripheralFault};

use super::compressed::{self, NoExpansion, STACK_REGS, Zcmp};
use super::csr::{
    Csrs, MIP_MEIP, MIP_MSIP, MIP_MTIP, MSLEEP_DEEPSLEEP, MSLEEP_POWERDOWN, MSLEEP_SLEEPONBLOCK,
    MSTATUS_MIE, MSTATUS_MPIE, MSTATUS_MPP, MSTATUS_MPRV, MSTATUS_TW, Refused, Update,
};
use super::frontend::{Btb, Frontend, Inputs};
use super::{Bus, Exclusive, bitmanip};
use crate::encoding::{funct3, funct7, imm_b, imm_i, imm_j, imm_s, imm_u, opcode, rd, rs1, rs2};
use crate::{Answer, Cycles, Progress, Size, alu};

/// Whether an access that failed with `fault` got an error from the bus or from
/// the peripheral, as on the chip. Any other fault is of the simulation.
fn is_bus_error(fault: &ComponentFault) -> bool {
    matches!(
        fault,
        ComponentFault::BadDataAddress { .. }
            | ComponentFault::BadProgramAddress { .. }
            | ComponentFault::Peripheral { fault: PeripheralFault::BadDataAddress { .. }, .. }
    )
}

/// What differs between chips that have a Hazard3.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
    /// mtvec after reset, where traps go until firmware sets it.
    pub mtvec_reset: u32,
    /// The hart's ID, which mhartid reads.
    pub hart_id: u32,
    /// The number of external interrupts, which Xh3irq takes: 64 at most.
    pub irqs: u32,
    /// How many cycles the chip takes to give back the power that the core
    /// released to sleep with msleep.POWERDOWN, from the cycle after the core
    /// wakes. Without it that sleep stops the run.
    pub power_up: Option<Cycles>,
}

/// An exception that an instruction raises, other than the
/// illegal-instruction exception.
///
/// The causes are those of RP2350 datasheet f6dffdf503a8, table 378.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Exception {
    /// Cause 1: the PMP does not let the instruction execute, or the bus
    /// failed its fetch.
    InstructionFault,
    /// Cause 3: EBREAK.
    Breakpoint,
    /// Cause 4: a load from an address that is not a multiple of its size.
    LoadAlignment,
    /// Cause 6: a store or AMO at an address that is not a multiple of its
    /// size.
    StoreAlignment,
    /// Cause 5: a load the PMP does not allow, or the bus failed.
    LoadFault,
    /// Cause 7: a store or AMO that the PMP or the global monitor does not
    /// allow, or the bus failed.
    StoreFault,
    /// Cause 8: ECALL in U-mode.
    UserCall,
    /// Cause 11: ECALL in M-mode.
    MachineCall,
}

impl Exception {
    fn cause(self) -> u32 {
        match self {
            Exception::InstructionFault => 1,
            Exception::Breakpoint => 3,
            Exception::LoadAlignment => 4,
            Exception::LoadFault => 5,
            Exception::StoreAlignment => 6,
            Exception::StoreFault => 7,
            Exception::UserCall => 8,
            Exception::MachineCall => 11,
        }
    }
}

/// The cause of the illegal-instruction exception.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
const ILLEGAL_INSTRUCTION: u32 = 2;

/// The bit of mcause that marks an interrupt.
const INTERRUPT: u32 = 1 << 31;

/// Why an instruction did not finish.
enum Trap {
    /// Stop the run.
    Fault(ComponentFault),
    /// The instruction raises an exception.
    Exception(Exception),
    /// The instruction raises an exception this many cycles later than
    /// others do.
    LateException(Exception, Cycles),
    /// The bus failed a load or store, which had left stage 2 by then.
    BusError(BusError),
    /// The instruction is an illegal one, with these 16 or 32 bits.
    Illegal(u32),
}

impl From<ComponentFault> for Trap {
    fn from(fault: ComponentFault) -> Trap {
        Trap::Fault(fault)
    }
}

/// A load or store that the bus failed.
#[derive(Clone, Copy, Debug)]
struct BusError {
    exception: Exception,
    /// The cycles the instruction, or the micro-op of a Zcmp instruction,
    /// had been in stage 2 when it left.
    busy: Cycles,
    /// It counts as retired, as a whole instruction does and a micro-op does
    /// not.
    retired: bool,
}

/// What the load or store before it holds an instruction up with in stage 2.
#[derive(Clone, Copy, Debug, Default)]
struct Hazard {
    /// The register it loads.
    loaded: Option<usize>,
    /// It is an LR.W or SC.W.
    exclusive: bool,
    /// The instruction is a division, and has started behind the load or
    /// store.
    divides: bool,
}

/// The state a trap or MRET changes as it enters from stage 3, as the
/// instruction then in stage 2 still sees it: the change takes effect at
/// the end of that cycle.
#[derive(Clone, Copy, Debug, Default)]
struct Found {
    /// The core was in U-mode.
    user: bool,
    mstatus: u32,
    /// The local monitor held a reservation.
    reserved: bool,
}

/// When an instruction jumps, counting the cycles it stays in stage 2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum When {
    /// In its last cycle there, as jumps and branches do.
    Last,
    /// In the cycle before its last, keeping the instruction in the current
    /// instruction register, as cm.popret does: it adjusts sp while the
    /// target is fetched.
    BeforeLast,
    /// From stage 3, in the cycle after its last in stage 2, as a trap
    /// enters and MRET returns. The next instruction is in stage 2 then, and
    /// is thrown away.
    Stage3,
    /// From stage 3, a cycle later than [`When::Stage3`], as the trap of a
    /// load or store that the bus failed enters. The error response takes
    /// two cycles.
    AfterBusError,
}

/// A jump the frontend makes for an instruction.
#[derive(Clone, Copy, Debug)]
struct Jump {
    target: u32,
    when: When,
}

/// How the instruction being executed steers the frontend.
#[derive(Clone, Copy, Debug, Default)]
struct Flow {
    jump: Option<Jump>,
    /// Set the branch target buffer with the jump.
    btb_set: Option<Btb>,
    /// Clear the branch target buffer with the jump.
    btb_clear: bool,
}

/// The access of a load or store that the bus left to whoever runs the
/// core, and the cycles the instruction stays in stage 2.
#[derive(Clone, Copy, Debug)]
enum Pending {
    Load {
        rd: usize,
        size: Size,
        signed: bool,
        cycles: Cycles,
    },
    /// SC.W sets register `rd` to `result`. A plain store has x0.
    Store {
        rd: usize,
        result: u32,
        cycles: Cycles,
    },
    /// The load or store of the micro-op `uop` of a Zcmp instruction.
    Zcmp {
        zcmp: Zcmp,
        uop: usize,
        cycles: Cycles,
    },
    /// LR.W, SC.W or an AMO, `op`, whose first access waits for its turn.
    Atomic {
        op: u32,
        cycles: Cycles,
    },
    /// A later access of an AMO waits for its turn.
    Amo(Amo),
    /// The read of an AMO that the global monitor granted no reservation.
    AmoRefused {
        start: Cycles,
    },
    /// The fetch of the word that has the instruction's halfword at `addr`.
    Fetch {
        addr: u32,
    },
}

/// An AMO in progress.
#[derive(Clone, Copy, Debug)]
struct Amo {
    rd: usize,
    addr: u32,
    value: u32,
    operation: fn(u32, u32) -> u32,
    /// The cycles up to its first access.
    cycles: Cycles,
    /// The cycles of the tries before this one.
    start: Cycles,
    /// What this try has read, once it has.
    old: Option<u32>,
}

/// h3.block and h3.unblock, Xh3power's hints, which are no-ops on other
/// cores.
///
/// They are `slt x0, x0, x0` and `slt x0, x0, x1`. RP2350 datasheet
/// f6dffdf503a8, section 3.8.6.3.
const H3_BLOCK: u32 = 0x0000_2033;
const H3_UNBLOCK: u32 = 0x0010_2033;

/// The registers an instruction reads in stage 2 of the pipeline, where
/// it waits a cycle for a load just before it.
///
/// A store's data is not among them: it is used in stage 3, as is a load's
/// result, so it does not wait. RP2350 datasheet f6dffdf503a8, section
/// 3.8.7.9, footnote 2.
///
/// SC.W's data and an AMO's operand in rs2 are among them, though the
/// datasheet does not say. So is the register a CSR instruction's
/// immediate names, as though it were rs1. That is Hazard3's RTL at commit
/// 86fc4e3, which the differential tests run.
fn read_in_stage_2(op: u32) -> [Option<usize>; 2] {
    match op & 0x7F {
        opcode::OP | opcode::BRANCH | opcode::AMO => [Some(rs1(op)), Some(rs2(op))],
        opcode::CUSTOM_0 if funct3(op) == 0b000 => [Some(rs1(op)), Some(rs2(op))],
        opcode::SYSTEM if funct3(op) & 3 != 0 => [Some(rs1(op)), None],
        opcode::OP_IMM | opcode::LOAD | opcode::STORE | opcode::JALR | opcode::CUSTOM_0 => {
            [Some(rs1(op)), None]
        }
        _ => [None, None],
    }
}

/// The register the first step of a Zcmp instruction reads in stage 2:
/// sp for the address of the first load or store, or the source of the
/// first move.
///
/// Hazard3 runs a Zcmp instruction as a sequence of base instructions,
/// in hdl/hazard3_instr_decompress.v at commit 86fc4e3.
fn zcmp_reads_in_stage_2(zcmp: Zcmp) -> [Option<usize>; 2] {
    match zcmp {
        Zcmp::Push { .. } | Zcmp::Pop { .. } => [Some(2), None],
        Zcmp::Mvsa01 { .. } => [Some(10), None],
        Zcmp::Mva01s { r1, .. } => [Some(r1), None],
    }
}

/// A Hazard3 core.
#[derive(Clone, Debug)]
pub struct Cpu {
    /// x0 to x31. x0 stays zero: writes to it go nowhere.
    x: [u32; 32],
    /// The address of the next instruction.
    pub pc: u32,
    config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// The register the last instruction loaded, if it was a load, LR.W or
    /// SC.W. The next instruction waits a cycle if it reads it in stage 2.
    loaded: Option<usize>,
    /// The last instruction was LR.W or SC.W.
    exclusive: bool,
    /// The cycles the instruction being executed waited before it ran, for
    /// a load, an exclusive access or a sleep before it.
    stalled: Cycles,
    /// A WFI or h3.block released the pipeline, which it stalls from stage
    /// 3. What comes next waits a cycle for it.
    released: bool,
    /// The cycles the instruction being executed waited in stage 2 for a
    /// WFI or h3.block. A jump goes out in the first of them.
    held: Cycles,
    /// The local monitor: the core holds a reservation from an LR.W.
    reserved: bool,
    /// The frontend, which fetches instructions, once the core has run.
    frontend: Option<Frontend>,
    /// The address the frontend fetches the next instruction from. When pc
    /// is set to another one, the frontend starts again there.
    fetching: u32,
    /// The address and data of the last word that the core had to wait for,
    /// while it goes on from there without a jump. None as its data if the bus
    /// failed the fetch.
    arrived: Option<(u32, Option<u32>)>,
    /// How the instruction being executed steers the frontend.
    flow: Flow,
    /// The instruction being executed is marked as a branch predicted
    /// taken.
    predicted: bool,
    /// The halfwords of the instruction being executed.
    used: u8,
    /// A trap entered while the instruction after the one that raised it
    /// was leaving stage 2, which counts it as retired.
    squashed: bool,
    /// For a Zcmp instruction whose micro-op raised an exception: whether
    /// the micro-op after it is the last, which then leaves stage 2 as the
    /// trap enters.
    next_uop_last: Option<bool>,
    /// For a cm.popret whose last load the bus failed: where it returns to,
    /// if its return goes out before the trap enters.
    next_uop_jump: Option<u32>,
    /// What holds up the instruction behind a load or store that the bus
    /// failed.
    hazard: Hazard,
    /// What the instruction being executed found, which the instruction
    /// after it sees in stage 2 when a trap or MRET enters from stage 3.
    found: Found,
    /// The core runs the instruction a trap squashes in stage 2, only to see
    /// whether it counts as retired.
    squashing: bool,
    /// The access of an instruction that waits for it.
    pending: Option<Pending>,
    /// WFI or h3.block put the core to sleep.
    asleep: bool,
    /// How many cycles later than from a plain stall it will wake.
    powering_up: Cycles,
    /// The bits of msleep that the sleep is with: 0 for a plain stall.
    depth: u32,
    /// The core sleeps on h3.block, which an unblock signal also wakes.
    blocked: bool,
    /// An unblock signal came since the last h3.block that slept or fell
    /// through.
    unblocked: bool,
    /// The core ran h3.unblock, whose signal whoever runs the core has not
    /// taken yet.
    unblocking: bool,
    csrs: Csrs,
}

impl Cpu {
    /// A core as it comes out of reset.
    pub fn new(config: Config) -> Cpu {
        Cpu {
            // RESET_REGFILE is 1: reset clears the registers. RP2350
            // datasheet f6dffdf503a8, table 387.
            x: [0; 32],
            pc: config.reset_vector,
            config,
            now: 0,
            at: 0,
            loaded: None,
            exclusive: false,
            stalled: 0,
            released: false,
            held: 0,
            reserved: false,
            frontend: None,
            fetching: config.reset_vector,
            arrived: None,
            flow: Flow::default(),
            predicted: false,
            used: 0,
            squashed: false,
            next_uop_last: None,
            next_uop_jump: None,
            hazard: Hazard::default(),
            found: Found::default(),
            squashing: false,
            pending: None,
            asleep: false,
            powering_up: 0,
            depth: 0,
            blocked: false,
            unblocked: false,
            unblocking: false,
            csrs: Csrs::new(config.mtvec_reset, config.hart_id, config.irqs),
        }
    }

    /// Reset: clear the registers and start at the reset vector.
    pub fn reset(&mut self) {
        *self = Cpu { now: self.now, ..Cpu::new(self.config) };
    }

    /// Cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Register xn.
    pub fn x(&self, n: usize) -> u32 {
        self.x[n]
    }

    /// Set register xn. Setting x0 does nothing.
    pub fn set_x(&mut self, n: usize, value: u32) {
        if n != 0 {
            self.x[n] = value;
        }
    }

    // ---- interrupts and sleep ----

    /// Set the external interrupt lines, bit n for IRQ n. An interrupt is
    /// pending while its line is high.
    pub fn irq_lines_set(&mut self, lines: u64) {
        self.csrs.irq.lines_set(lines);
    }

    /// Set the timer interrupt line, which mip.MTIP shows.
    pub fn timer_interrupt_set(&mut self, high: bool) {
        self.csrs.mtip = high;
    }

    /// Set the software interrupt line, which mip.MSIP shows.
    pub fn software_interrupt_set(&mut self, high: bool) {
        self.csrs.msip = high;
    }

    /// Whether WFI or h3.block put the core to sleep.
    pub fn sleeping(&self) -> bool {
        self.asleep
    }

    /// Post an unblock signal to the core, as another core's h3.unblock
    /// does.
    ///
    /// The signal is sticky: it wakes an h3.block that sleeps, or makes the
    /// next h3.block fall through. RP2350 datasheet f6dffdf503a8, sections
    /// 3.4 and 3.8.6.3.1.
    pub fn unblock(&mut self) {
        self.unblocked = true;
    }

    /// Whether the core ran h3.unblock since the last call: the unblock
    /// signal it sends.
    ///
    /// On the RP2350 each core's signal goes to the other core and back to
    /// itself. RP2350 datasheet f6dffdf503a8, section 3.4.
    pub fn unblock_take(&mut self) -> bool {
        std::mem::take(&mut self.unblocking)
    }

    /// Whether the core, which sleeps, has released its external power request,
    /// with msleep.POWERDOWN.
    pub(super) fn has_released_power(&self) -> bool {
        self.depth & MSLEEP_POWERDOWN != 0
    }

    /// Whether the next step takes an interrupt, rather than run an
    /// instruction.
    pub fn interrupt_pending(&self) -> bool {
        !self.asleep && self.interrupt().is_some()
    }

    /// Let time pass until cycle `cycle` without executing anything, as
    /// while the core sleeps.
    ///
    /// mcycle counts on: a WFI stalls the pipeline, and the clock runs. It does
    /// not in a sleep with msleep.DEEPSLEEP, which has most of the core without
    /// its clock. RP2350 datasheet f6dffdf503a8, section 3.8.6.3 and table 433.
    pub fn skip_until(&mut self, cycle: u64) {
        if let Some(cycles) = cycle.checked_sub(self.now).filter(|&cycles| cycles > 0) {
            self.now = cycle;
            if !(self.asleep && self.depth & MSLEEP_DEEPSLEEP != 0) {
                self.csrs.count_idle(cycles);
            }
        }
    }

    /// Let time pass until cycle `cycle` while the core goes round a jump to
    /// itself, which takes `period` cycles and retires each time.
    ///
    /// Panics unless the time is a multiple of `period`.
    pub(super) fn spin_until(&mut self, cycle: u64, period: Cycles) {
        let cycles = cycle.saturating_sub(self.now);
        let turns = cycles / u64::from(period);
        assert_eq!(turns * u64::from(period), cycles, "a jump to itself ends as it is taken");
        self.skip_until(cycle);
        self.csrs.count_retired(turns);
    }

    /// Whether the core has something to do though it sleeps or goes round a
    /// jump to itself: an interrupt to take or to wake on, or an unblock signal
    /// that wakes it.
    pub(super) fn has_work(&self) -> bool {
        match self.asleep {
            true => self.csrs.ready() != 0 || self.blocked && self.unblocked,
            false => self.interrupt().is_some(),
        }
    }

    /// Whether the core runs in U-mode.
    pub(super) fn is_user(&self) -> bool {
        self.csrs.is_user()
    }

    /// Whether loads and stores have U-mode's privilege.
    pub(super) fn is_data_user(&self) -> bool {
        self.csrs.data_user()
    }

    /// The interrupt the core takes now, if any: its cause.
    ///
    /// One is taken when it is pending in mip, enabled in mie and
    /// mstatus.MIE is set. External interrupts go first, then software, then
    /// timer. RP2350 datasheet f6dffdf503a8, section 3.8.4.2.
    ///
    /// mstatus.MIE must be set in U-mode too: erratum RP2350-E7, RP2350
    /// datasheet f6dffdf503a8, appendix D.6.3. The RISC-V privileged
    /// architecture 20211203, section 3.1.6.1, has M-mode's interrupts always
    /// enabled while the core runs in U-mode.
    fn interrupt(&self) -> Option<u32> {
        if self.csrs.mstatus & MSTATUS_MIE == 0 {
            return None;
        }
        let ready = self.csrs.ready();
        [(MIP_MEIP, 11), (MIP_MSIP, 3), (MIP_MTIP, 7)]
            .into_iter()
            .find(|&(bit, _)| ready & bit != 0)
            .map(|(_, code)| INTERRUPT | code)
    }

    // ---- execution ----

    /// Execute one instruction on a bus that does every access at once.
    pub fn step(
        &mut self,
        bus: &mut impl Bus<Io = Infallible>,
    ) -> Result<Progress<Infallible>, ComponentFault> {
        self.begin(bus)
    }

    /// Execute one instruction, up to an access the bus leaves to whoever
    /// runs the core.
    ///
    /// [`Cpu::resume`] then finishes it. Panics while an instruction
    /// waits.
    pub fn begin<B: Bus>(&mut self, bus: &mut B) -> Result<Progress<B::Io>, ComponentFault> {
        assert!(self.pending.is_none(), "an instruction waits for its access");
        self.at = self.pc;
        // WFI sleeps until an interrupt is pending and enabled in mie,
        // whatever mstatus.MIE says. RP2350 datasheet f6dffdf503a8, section
        // 3.8.1.23. The frontend fetches on meanwhile.
        if self.asleep {
            let ready = self.csrs.ready() != 0;
            if !ready && !(self.blocked && self.unblocked) {
                return Ok(Progress::Asleep);
            }
            if self.blocked {
                // An unblock signal wakes h3.block a cycle later than an
                // interrupt does, as the core latches it first. Hazard3's
                // hdl/hazard3_power_ctrl.v at commit 86fc4e3. The
                // differential tests, with one core, cannot send it to a
                // core that sleeps.
                if !ready {
                    self.skip_until(self.now + 1);
                }
                self.blocked = false;
                self.unblocked = false;
            }
            self.asleep = false;
            let power_up = std::mem::take(&mut self.powering_up);
            self.skip_until(self.now + u64::from(power_up));
            self.frontend.as_mut().expect("the frontend has started").idle(bus, u64::MAX);
        }
        self.start_fetching(bus);
        self.flow = Flow::default();
        self.predicted = false;
        self.used = 0;
        // An interrupt is taken between instructions: mepc is the next one.
        // Its trap enters in the first cycle, and the instruction then in
        // stage 2, if it is there, counts as retired as after an exception.
        //
        // That is Hazard3's hdl/hazard3_core.v and hdl/hazard3_csr.v at
        // commit 86fc4e3, which the differential tests run. RP2350 datasheet
        // f6dffdf503a8, section 3.8.4.2, does not give the cycles.
        if let Some(cause) = self.interrupt() {
            self.found = self.found_now();
            self.squashed = self.squashed_retires();
            self.trap_take(cause);
            self.flow.jump = self.flow.jump.map(|jump| Jump { when: When::Last, ..jump });
            // After a WFI or h3.block, the trap enters once the pipeline is
            // released. Hazard3's hdl/hazard3_core.v at commit 86fc4e3 calls
            // it "m_delay_irq_entry".
            let released = Cycles::from(std::mem::take(&mut self.released));
            let cycles = self.advance(bus, 1 + released);
            return Ok(Progress::Done(self.finish(cycles, false)));
        }
        self.fetched_execute(bus)
    }

    /// Execute the instruction in the current instruction register, once it is
    /// there: if a halfword of it is missing, that has to be fetched first.
    ///
    /// The core waits for the fetch before the instruction's first cycle.
    fn fetched_execute<B: Bus>(&mut self, bus: &mut B) -> Result<Progress<B::Io>, ComponentFault> {
        while let Some(place) = self.frontend().missing() {
            let addr = self.at.wrapping_add(2 * place);
            let half = |word: u32| (word >> (8 * (addr & 2))) as u16;
            let data = match self.arrived {
                Some((word, data)) if word == addr & !3 => data.map(half),
                _ => match bus.fetch(addr) {
                    Ok(Answer::Now(half)) => Some(half),
                    Ok(Answer::Io(io)) => {
                        self.pending = Some(Pending::Fetch { addr });
                        return Ok(Progress::Waiting(io));
                    }
                    Err(ComponentFault::BadProgramAddress { .. }) => None,
                    Err(fault) => return Err(fault),
                },
            };
            let frontend = self.frontend.as_mut().expect("the frontend has started");
            frontend.fill(place, data);
            // The rest of a 32-bit instruction may not be there yet.
            let mut cycles = 0;
            while !frontend.ready() {
                frontend.cycle(bus, Inputs::default());
                cycles += 1;
            }
            self.skip_until(self.now + cycles);
        }
        let result = self.execute(bus);
        self.conclude(bus, result)
    }

    /// End the instruction that came to `result`, unless it waits.
    fn conclude<B: Bus>(
        &mut self,
        bus: &mut B,
        result: Result<Progress<B::Io>, Trap>,
    ) -> Result<Progress<B::Io>, ComponentFault> {
        // An instruction marked as a predicted branch goes on at the
        // prediction's target, which the frontend fetches from, unless it
        // jumps. A jump clears the prediction.
        //
        // That is any instruction, not only the branch the prediction was
        // made for, as in Hazard3's hdl/hazard3_decode.v at commit 86fc4e3.
        if self.predicted && matches!(result, Ok(Progress::Done(_))) {
            match self.flow.jump {
                None => {
                    self.pc = self.frontend().btb_target();
                    self.arrived = None;
                }
                Some(_) => self.flow.btb_clear = true,
            }
        }
        match result {
            Ok(Progress::Done(busy)) => {
                let cycles = self.advance(bus, busy);
                Ok(Progress::Done(self.finish(cycles, true)))
            }
            Ok(progress) => Ok(progress),
            Err(Trap::Fault(fault)) => Err(fault),
            // ECALL and EBREAK count as retired in minstret.
            //
            // That is Hazard3's RTL at commit 86fc4e3, which the
            // differential tests run: hdl/hazard3_core.v counts them as
            // "x_except_counts_as_retire". RISC-V privileged architecture
            // 20211203, section 3.3.1, says they "are not considered to
            // retire, and should not increment the minstret CSR". No test on
            // hardware settles it yet.
            Err(Trap::Exception(exception)) => {
                self.trap_take(exception.cause());
                let cycles = self.advance(bus, 1 + self.stalled);
                let retired = matches!(
                    exception,
                    Exception::MachineCall | Exception::UserCall | Exception::Breakpoint
                );
                Ok(Progress::Done(self.finish(cycles, retired)))
            }
            Err(Trap::LateException(exception, later)) => {
                self.trap_take(exception.cause());
                let cycles = self.advance(bus, 1 + self.stalled + later);
                Ok(Progress::Done(self.finish(cycles, false)))
            }
            Err(Trap::BusError(error)) => Ok(Progress::Done(self.bus_error(bus, error))),
            Err(Trap::Illegal(opcode)) => {
                self.trap_take(ILLEGAL_INSTRUCTION);
                let cycles = self.advance(bus, 1 + self.held);
                let cycles = self.finish(cycles, false);
                Ok(Progress::Illegal { pc: self.at, opcode, cycles })
            }
        }
    }

    /// Have the frontend fetch from pc, starting again if pc was set to
    /// another address than the one it fetches from.
    fn start_fetching<B: Bus>(&mut self, bus: &mut B) {
        match &mut self.frontend {
            Some(_) if self.fetching == self.pc => {}
            Some(frontend) => {
                self.arrived = None;
                frontend.restart(bus, self.pc);
            }
            None => self.frontend = Some(Frontend::new(bus, self.pc)),
        }
        self.fetching = self.pc;
    }

    fn frontend(&self) -> &Frontend {
        self.frontend.as_ref().expect("the frontend has started")
    }

    /// What an instruction starting now finds.
    fn found_now(&self) -> Found {
        Found { user: self.csrs.user, mstatus: self.csrs.mstatus, reserved: self.reserved }
    }

    /// Run the frontend through the instruction being executed, and on
    /// until the next one is in the current instruction register, and
    /// return the cycles from the instruction's first cycle in stage 2 to
    /// the next one's.
    ///
    /// An instruction that enables an interrupt that is pending ends
    /// instead where the interrupt's trap enters: in the cycle after the
    /// one it changes the CSR in, which is its last in stage 2, or for
    /// MRET, in stage 3. That is Hazard3's hdl/hazard3_csr.v at commit
    /// 86fc4e3, which the differential tests run.
    ///
    /// The instruction stays `busy` cycles in stage 2, and takes its
    /// halfwords from the register in the last. A jump starts the fetch
    /// again at its target: the bus returns the target's word a cycle later,
    /// so a jump in the last cycle costs one more, and two for a 32-bit
    /// target that is not 32-bit aligned, which takes two words. RP2350
    /// datasheet f6dffdf503a8, section 3.8.7.9 and its footnote 1.
    fn advance<B: Bus>(&mut self, bus: &mut B, mut busy: Cycles) -> Cycles {
        let flow = std::mem::take(&mut self.flow);
        if flow.jump.is_some() {
            self.arrived = None;
        }
        let held = std::mem::take(&mut self.held);
        let mut jump_at = flow.jump.map(|jump| match jump.when {
            When::Last => busy - held,
            When::BeforeLast => busy - 1 - held,
            When::Stage3 => busy + 1,
            When::AfterBusError => busy + 2,
        });
        let interrupted = self.interrupt().is_some();
        let mut cycle = 0;
        loop {
            cycle += 1;
            let mut jump = flow.jump.filter(|_| jump_at == Some(cycle));
            if let Some(waiting) = jump
                && !self.frontend().takes_jump()
            {
                // The jump waits for the bus to take an address phase that a
                // failed fetch holds up, and so does its instruction if it is
                // still in stage 2.
                jump = None;
                jump_at = Some(cycle + 1);
                busy = match waiting.when {
                    When::Last => busy.max(cycle + 1),
                    When::BeforeLast => busy.max(cycle + 2),
                    When::Stage3 | When::AfterBusError => busy,
                };
            }
            let enters =
                jump.is_some_and(|jump| matches!(jump.when, When::Stage3 | When::AfterBusError));
            if enters && self.used != 0 {
                self.squashed = match self.next_uop_last.take() {
                    Some(last) => last,
                    None => self.squashed_retires(),
                };
            }
            if cycle == busy + 1
                && flow.jump.is_some_and(|jump| jump.when == When::AfterBusError)
                && let Some(target) = self.squashed_jump()
            {
                let inputs = Inputs { jump: Some(target), flush_behind: true, ..Inputs::default() };
                self.frontend.as_mut().expect("the frontend has started").cycle(bus, inputs);
                continue;
            }
            let used = if cycle == busy { self.used } else { 0 };
            let frontend = self.frontend.as_mut().expect("the frontend has started");
            frontend.cycle(
                bus,
                Inputs {
                    jump: jump.map(|jump| jump.target),
                    // A jump before the instruction's last cycle keeps it.
                    flush_behind: jump.is_some() && cycle < busy,
                    used,
                    btb_set: flow.btb_set.filter(|_| jump.is_some()),
                    btb_clear: flow.btb_clear && jump.is_some(),
                },
            );
            if interrupted && cycle == jump_at.map_or(busy, |at| at.max(busy)) {
                return cycle;
            }
            if cycle >= busy && jump_at.is_none_or(|at| cycle >= at) && frontend.ready() {
                return cycle;
            }
        }
    }

    /// Whether the instruction in stage 2 when a trap enters from stage 3
    /// counts as retired, though the trap throws it away.
    ///
    /// It counts if it leaves stage 2 in that cycle without an exception of
    /// its own: if it is there, and not a Zcmp instruction, which stays
    /// longer. A division leaves too, as the trap keeps the divider from
    /// starting, unless it started in the first cycle of an error response.
    /// After a Zcmp instruction's micro-op, the next of its micro-ops is
    /// there, and counts if it is the last. That is Hazard3's
    /// hdl/hazard3_core.v at commit 86fc4e3, whose "x_instr_ret" does not look
    /// at the trap. The RISC-V privileged architecture 20211203, section 3.3.1,
    /// counts only instructions that retire. No test on hardware settles it
    /// yet.
    fn squashed_retires(&self) -> bool {
        let frontend = self.frontend();
        if !frontend.ready() || frontend.missing().is_some() {
            return false;
        }
        let (low, _) = frontend.instruction();
        let zcmp = low & 3 != 3 && matches!(compressed::expand(low), Err(NoExpansion::Zcmp(_)));
        if zcmp || self.hazard.divides {
            return false;
        }
        let (trial, result) = self.squashed_try();
        match result {
            // It waits in stage 2 for the load or store that failed.
            _ if trial.stalled > 0 => false,
            Ok(_) => true,
            Err(Trap::Exception(exception)) => matches!(
                exception,
                Exception::MachineCall | Exception::UserCall | Exception::Breakpoint
            ),
            Err(_) => false,
        }
    }

    /// Where the frontend goes on after the instruction being executed, unless
    /// it jumps.
    fn next_in_sequence(&self) -> u32 {
        match self.predicted {
            true => self.frontend().btb_target(),
            false => self.at.wrapping_add(2 * u32::from(self.used)),
        }
    }

    /// Where the instruction behind a load or store that the bus failed jumps
    /// to, if it is in stage 2 in the first cycle of the error response.
    ///
    /// Its jump goes out then, though it waits in stage 2 for the load or
    /// store, and the trap enters in the next cycle. That is Hazard3's
    /// hdl/hazard3_core.v at commit 86fc4e3, whose "x_jump_req" does not look
    /// at stage 3.
    fn squashed_jump(&mut self) -> Option<u32> {
        let frontend = self.frontend();
        if !frontend.takes_jump() {
            return None;
        }
        if self.next_uop_last.is_some() {
            return self.next_uop_jump.take();
        }
        if !frontend.ready() || frontend.missing().is_some() {
            return None;
        }
        let (low, high) = frontend.instruction();
        let op = u32::from(high) << 16 | u32::from(low);
        let (trial, result) = self.squashed_try();
        let jumps = result.is_ok() && trial.stalled == 0;
        self.hazard.divides = jumps && low & 3 == 3 && op & 0xFE00_407F == 0x0200_4033;
        let jump = trial.flow.jump.filter(|jump| jumps && jump.when == When::Last);
        jump.map(|jump| jump.target)
    }

    /// Try out the instruction that a trap squashes in stage 2, as it finds
    /// the core there.
    fn squashed_try(&self) -> (Cpu, Result<Progress<Infallible>, Trap>) {
        let mut trial = self.clone();
        trial.csrs.user = self.found.user;
        trial.csrs.mstatus = self.found.mstatus;
        trial.reserved = self.found.reserved;
        trial.squashing = true;
        trial.at = self.next_in_sequence();
        trial.flow = Flow::default();
        trial.released = false;
        trial.loaded = self.hazard.loaded;
        trial.exclusive = self.hazard.exclusive;
        let result = trial.execute(&mut TrialBus);
        (trial, result)
    }

    /// Take the trap of a load or store that the bus failed, and return the
    /// cycles it took.
    ///
    /// AHB's error response takes two cycles. The load or store left stage 2
    /// before it, and counts as retired. The trap enters from stage 3 in the
    /// second cycle, one later than for a load or store that the PMP refuses.
    /// That is Hazard3's hdl/hazard3_core.v at commit 86fc4e3, which the
    /// differential tests run. RP2350 datasheet f6dffdf503a8, section 3.8.4,
    /// does not give the cycles.
    fn bus_error<B: Bus>(&mut self, bus: &mut B, error: BusError) -> Cycles {
        self.hazard = Hazard { loaded: self.loaded, exclusive: self.exclusive, divides: false };
        self.trap_take(error.exception.cause());
        if let Some(jump) = &mut self.flow.jump {
            jump.when = When::AfterBusError;
        }
        let cycles = self.advance(bus, error.busy);
        self.hazard = Hazard::default();
        self.next_uop_jump = None;
        self.finish(cycles, error.retired)
    }

    /// What the bus failing the access of the instruction being executed
    /// with `fault` comes to: `exception` if it is a bus error, or the end of
    /// the run.
    fn access_failed(fault: ComponentFault, exception: Exception, busy: Cycles) -> Trap {
        match is_bus_error(&fault) {
            true => Trap::BusError(BusError { exception, busy, retired: true }),
            false => Trap::Fault(fault),
        }
    }

    /// Count an instruction that took `cycles`, and retired if `retired`,
    /// and return its cycles.
    ///
    /// One that raises an exception does not retire, but for ECALL and
    /// EBREAK.
    fn finish(&mut self, cycles: Cycles, retired: bool) -> Cycles {
        self.now += u64::from(cycles);
        let retired = u32::from(retired) + u32::from(std::mem::take(&mut self.squashed));
        self.csrs.count(cycles, retired);
        self.fetching = self.pc;
        cycles
    }

    /// Take a trap with cause `cause`: save the instruction's address in
    /// mepc, the cause in mcause and the interrupt enable in mstatus.MPIE,
    /// disable interrupts, and go to mtvec.
    ///
    /// The core goes to M-mode, and mstatus.MPP saves the mode it was in.
    /// Exceptions go to mtvec's base even when it is vectored, and
    /// interrupts to 4 times their cause past it. The trap ends the local
    /// monitor's reservation. Xh3irq saves its priority stack on the
    /// external interrupt. RP2350 datasheet f6dffdf503a8, sections 3.8.1.13,
    /// 3.8.4 and 3.8.6.1.5.
    ///
    /// The vector is ORed into the base, as in Hazard3's hdl/hazard3_csr.v
    /// at commit 86fc4e3. Section 3.8.4.2 adds it, which is the same for
    /// the 64-byte-aligned base it asks for.
    ///
    /// mepc is wrong for an exception of an instruction marked as a predicted
    /// branch, as one stored over the branch is until FENCE.I: it is the
    /// prediction's target less the instruction's length. That is Hazard3's
    /// hdl/hazard3_core.v at commit 86fc4e3, which walks the address of the
    /// next instruction back, and which the differential tests run. No test
    /// on hardware settles it yet.
    fn trap_take(&mut self, cause: u32) {
        let mepc = self.next_in_sequence().wrapping_sub(2 * u32::from(self.used));
        let csrs = &mut self.csrs;
        csrs.mepc = mepc;
        csrs.mcause = cause;
        let mpie = if csrs.mstatus & MSTATUS_MIE != 0 { MSTATUS_MPIE } else { 0 };
        let mpp = if csrs.user { 0 } else { MSTATUS_MPP };
        csrs.mstatus = csrs.mstatus & !(MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPP) | mpie | mpp;
        csrs.user = false;
        csrs.irq.trap_enter(cause == INTERRUPT | 11);
        let vectored = cause & INTERRUPT != 0 && csrs.mtvec & 1 != 0;
        let vector = if vectored { (cause & 0xF) << 2 } else { 0 };
        let target = csrs.mtvec & !3 | vector;
        self.flow = Flow {
            jump: Some(Jump { target, when: When::Stage3 }),
            btb_set: None,
            btb_clear: true,
        };
        self.pc = target;
        self.reserved = false;
        self.exclusive = false;
        self.loaded = None;
    }

    /// MRET: return from a trap to mepc, with the interrupt enable from
    /// mstatus.MPIE.
    ///
    /// The core goes to the mode in MPP. MPIE becomes 1, and MPP U-mode. A
    /// return to U-mode clears MPRV. Xh3irq restores its priority stack if
    /// MEICONTEXT.MRETEIRQ says to. RP2350 datasheet f6dffdf503a8, sections
    /// 3.8.4 and 3.8.6.1.5, and RISC-V privileged architecture 20211203,
    /// section 3.1.6.1.
    ///
    /// The return ends the local monitor's reservation, as a trap does.
    /// RP2350 datasheet f6dffdf503a8, section 3.8.1.13, names only
    /// interrupts and exceptions. Hazard3's hdl/hazard3_core.v at commit
    /// 86fc4e3 clears the local monitor on "trap entry/exit". No test on
    /// hardware settles it yet.
    fn mret(&mut self) {
        let mstatus = self.csrs.mstatus;
        let user = mstatus & MSTATUS_MPP == 0;
        let mie = if mstatus & MSTATUS_MPIE != 0 { MSTATUS_MIE } else { 0 };
        let mprv = if user { MSTATUS_MPRV } else { 0 };
        self.csrs.mstatus = mstatus & !(MSTATUS_MIE | MSTATUS_MPP | mprv) | MSTATUS_MPIE | mie;
        self.csrs.user = user;
        self.csrs.irq.mret();
        // MRET returns as a trap enters, from stage 3, and clears the branch
        // target buffer too. Hazard3's hdl/hazard3_csr.v at commit 86fc4e3.
        self.pc = self.csrs.mepc;
        self.flow = Flow {
            jump: Some(Jump { target: self.pc, when: When::Stage3 }),
            btb_set: None,
            btb_clear: true,
        };
        self.reserved = false;
        self.exclusive = false;
    }

    /// WFI: sleep until an interrupt is pending and enabled in mie, or fall
    /// through at once if one is.
    ///
    /// It takes a cycle, and what comes next a stall cycle more, after the
    /// sleep if it sleeps. RP2350 datasheet f6dffdf503a8, sections 3.8.1.23 and
    /// 3.8.6.3, and table 384. See [`Cpu::power_up`] for msleep.
    fn wfi(&mut self) -> Result<(), Trap> {
        let power_up = self.power_up("WFI with msleep.POWERDOWN")?;
        self.asleep = self.csrs.ready() == 0;
        self.depth = self.csrs.msleep;
        self.powering_up = if self.asleep { power_up } else { 0 };
        self.released = true;
        Ok(())
    }

    /// How many cycles later the core wakes than from a plain stall, for the
    /// sleep state that msleep selects.
    ///
    /// With msleep.POWERDOWN the core asks the chip for power as it wakes, and
    /// goes on the cycle after it has that: [`Config::power_up`]. Hazard3's
    /// hdl/hazard3_power_ctrl.v at commit 86fc4e3. What wakes it in the first
    /// three cycles, in which it gives up the power, does so later still, which
    /// the model leaves out. On a chip that does not say how long it takes,
    /// POWERDOWN stops the run with `what`.
    ///
    /// msleep.DEEPSLEEP, which gates the core's clock, "adds one cycle to the
    /// wakeup latency" (RP2350 datasheet f6dffdf503a8, table 433). It is the
    /// cycle that POWERDOWN takes too.
    fn power_up(&self, what: &'static str) -> Result<Cycles, Trap> {
        match (self.csrs.msleep & (MSLEEP_DEEPSLEEP | MSLEEP_POWERDOWN), self.config.power_up) {
            (0, _) => Ok(0),
            (MSLEEP_DEEPSLEEP, _) => Ok(1),
            (_, Some(cycles)) => Ok(1 + cycles),
            _ => Err(self.unsupported(what)),
        }
    }

    /// h3.block: sleep as WFI does, until an interrupt would end a WFI or
    /// an unblock signal comes, or fall through at once if one has.
    ///
    /// Either way it takes the unblock signal. With msleep.SLEEPONBLOCK
    /// clear it is a plain stall, whatever the deeper sleep states say. See
    /// [`Cpu::power_up`] for those. RP2350 datasheet f6dffdf503a8, sections 3.4
    /// and 3.8.6.3.1, and table 433.
    fn block(&mut self) -> Result<(), Trap> {
        let power_up = match self.csrs.msleep & MSLEEP_SLEEPONBLOCK {
            0 => 0,
            _ => self.power_up("h3.block with msleep.SLEEPONBLOCK and msleep.POWERDOWN")?,
        };
        if self.unblocked || self.csrs.ready() != 0 {
            self.unblocked = false;
        } else {
            self.asleep = true;
            self.blocked = true;
            self.powering_up = power_up;
            self.depth = if power_up == 0 { 0 } else { self.csrs.msleep };
        }
        self.released = true;
        Ok(())
    }

    /// A CSR instruction: access CSR `csr` and set rd to what it read.
    ///
    /// CSRRW and CSRRWI write. CSRRS, CSRRC and their immediate forms set or
    /// clear bits, but write nothing with x0 or an immediate of 0, so they
    /// may read a read-only CSR. RP2350 datasheet f6dffdf503a8, section
    /// 3.8.1.22.
    fn csr_instruction(&mut self, op: u32) -> Result<(), Trap> {
        // A CSR instruction that a trap squashes accesses nothing, and so
        // cannot be illegal for its CSR.
        //
        // Hazard3's hdl/hazard3_core.v at commit 86fc4e3 turns its CSR
        // access off while a trap enters, and hdl/hazard3_csr.v raises an
        // illegal access only for one that is on.
        if self.squashing {
            return Ok(());
        }
        let source = rs1(op);
        let operand = if funct3(op) & 4 != 0 { source as u32 } else { self.x[source] };
        let update = match (funct3(op) & 3, source) {
            (0b01, _) => Update::Write(operand),
            (_, 0) => Update::None,
            (0b10, _) => Update::Set(operand),
            _ => Update::Clear(operand),
        };
        let reads = !(funct3(op) & 3 == 0b01 && rd(op) == 0);
        self.csrs.waited = self.stalled;
        let old =
            self.csrs.access((op >> 20) as u16, update, reads).map_err(
                |refused| match refused {
                    Refused::Illegal => self.invalid(op),
                    Refused::Unsupported(what) => self.unsupported(what),
                },
            )?;
        self.set_x(rd(op), old);
        Ok(())
    }

    /// Go on with the instruction that waits, up to its end or its next access
    /// that the bus leaves to whoever runs the core.
    ///
    /// `answer` is what its access came to: the value read, or anything for
    /// a write. A bus error raises an access fault exception, as when the bus
    /// fails an access at once. Panics if no instruction waits.
    pub fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u32, ComponentFault>,
    ) -> Result<Progress<B::Io>, ComponentFault> {
        let pending = self.pending.take().expect("an instruction waits for its access");
        let result = match (pending, answer) {
            (Pending::Load { rd, size, signed, cycles }, Ok(value)) => {
                self.set_x(rd, alu::load_extend(value, size, signed));
                Ok(Progress::Done(cycles))
            }
            (Pending::Store { rd, result, cycles }, Ok(_)) => {
                self.set_x(rd, result);
                Ok(Progress::Done(cycles))
            }
            (Pending::Load { cycles, .. }, Err(fault)) => {
                Err(Self::access_failed(fault, Exception::LoadFault, cycles))
            }
            (Pending::Store { cycles, .. }, Err(fault)) => {
                Err(Self::access_failed(fault, Exception::StoreFault, cycles))
            }
            (Pending::Zcmp { zcmp, uop, cycles }, answer) => {
                let result = self.zcmp(bus, zcmp, cycles, uop, Some(answer));
                // As in execute.
                self.predicted &= result.is_ok();
                result
            }
            (Pending::Fetch { addr }, answer) => {
                let data = match answer {
                    Ok(word) => Some(word),
                    Err(ref fault) if is_bus_error(fault) => None,
                    Err(fault) => return Err(fault),
                };
                self.arrived = Some((addr & !3, data));
                return self.fetched_execute(bus);
            }
            (Pending::Atomic { op, cycles }, _) => self.atomic(bus, op, cycles),
            (Pending::Amo(amo), _) => self.amo_run(bus, amo),
            (Pending::AmoRefused { start }, answer) => {
                Err(Self::amo_refused(answer.map(|_| ()), start))
            }
        };
        self.conclude(bus, result)
    }

    fn unsupported(&self, what: &'static str) -> Trap {
        Trap::Fault(ComponentFault::Unsupported { pc: self.at, what })
    }

    fn invalid(&self, op: u32) -> Trap {
        Trap::Illegal(op)
    }

    fn execute<B: Bus>(&mut self, bus: &mut B) -> Result<Progress<B::Io>, Trap> {
        // The instruction is what the frontend fetched, which a store since
        // may have changed: FENCE.I fetches anew.
        //
        // RP2350 datasheet f6dffdf503a8, section 3.8.1.21.
        // After a WFI or h3.block, the instruction waits a cycle in stage 2
        // while the stall in stage 3 is released. A jump goes out in that
        // cycle, as the frontend fetches on meanwhile.
        //
        // That is Hazard3's hdl/hazard3_core.v and
        // hdl/hazard3_power_ctrl.v at commit 86fc4e3, which the
        // differential tests run. RP2350 datasheet f6dffdf503a8, table 384,
        // gives WFI two cycles.
        self.held = Cycles::from(std::mem::take(&mut self.released));
        self.stalled = self.held;
        self.next_uop_last = None;
        self.found = self.found_now();
        let frontend = self.frontend();
        let (low, high) = frontend.instruction();
        let (low_failed, high_failed) = frontend.errors();
        let (predicted_low, predicted_high) = frontend.predicted();
        let wide = low & 3 == 3;
        self.used = if wide { 2 } else { 1 };
        self.predicted = predicted_low;
        if !self.csrs.pmp.allows_fetch(self.at, wide, self.csrs.user) {
            return Err(Trap::Exception(Exception::InstructionFault));
        }
        // A fetch that failed raises its exception only here, as the frontend
        // fetches ahead, and may stray to where nothing is. RP2350 datasheet
        // f6dffdf503a8, table 378.
        let failed = match (low_failed, wide && high_failed) {
            (true, _) => Some(self.at),
            (false, true) => Some(self.at.wrapping_add(2)),
            _ => None,
        };
        if let Some(addr) = failed {
            return Err(match bus.fetch(addr) {
                Ok(_) | Err(ComponentFault::BadProgramAddress { .. }) => {
                    Trap::Exception(Exception::InstructionFault)
                }
                Err(fault) => Trap::Fault(fault),
            });
        }
        // A 32-bit instruction with only one halfword marked as a predicted
        // branch was fetched with another alignment than the branch's. It
        // does nothing but jump to itself, to fetch it anew, and counts as
        // retired. Hazard3's hdl/hazard3_decode.v at commit 86fc4e3 calls it
        // a "partial_predicted_branch".
        if wide && predicted_low != predicted_high {
            self.predicted = false;
            self.flow.btb_clear = predicted_low;
            self.jump(self.at);
            return Ok(Progress::Done(1 + self.held));
        }

        // A 16-bit instruction runs as the 32-bit one it stands for, with
        // the next instruction two bytes on. One of Zcmp stands for a
        // sequence of them.
        let (decoded, len) = if wide {
            (Ok(u32::from(high) << 16 | u32::from(low)), 4)
        } else {
            match compressed::expand(low) {
                Ok(op) => (Ok(op), 2),
                Err(NoExpansion::Zcmp(zcmp)) => (Err(zcmp), 2),
                Err(NoExpansion::Invalid) => return Err(self.invalid(u32::from(low))),
            }
        };
        self.pc = self.at.wrapping_add(len);

        let mut cycles = 1 + self.held;
        // An instruction that reads in stage 2 what a load just before it
        // loads waits a cycle for it. So does one with an exclusive access
        // just after LR.W or SC.W, as the bus does not pipeline them.
        //
        // RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnotes 2 and 4.
        // Table 383 points to footnote 3 for the latter, which is the one on
        // AMOs.
        let reads = match decoded {
            Ok(op) => read_in_stage_2(op),
            Err(zcmp) => zcmp_reads_in_stage_2(zcmp),
        };
        let dependent = self.loaded.take().is_some_and(|reg| reads.contains(&Some(reg)));
        let exclusive_after_exclusive =
            std::mem::take(&mut self.exclusive) && decoded.is_ok_and(|op| op & 0x7F == opcode::AMO);
        if dependent || exclusive_after_exclusive {
            self.stalled += 1;
            cycles += 1;
        }
        let op = match decoded {
            Ok(op) => op,
            Err(zcmp) => {
                let result = self.zcmp(bus, zcmp, cycles, 0, None);
                // The micro-ops of a Zcmp instruction are all at its address,
                // so the one that raises an exception saves it in mepc.
                self.predicted &= result.is_ok();
                return result;
            }
        };

        self.run(bus, op, cycles)
    }

    /// Run the 32-bit instruction `op`, which has taken `cycles` so far.
    #[expect(clippy::too_many_lines, reason = "one match over the RV32 opcodes")]
    fn run<B: Bus>(
        &mut self,
        bus: &mut B,
        op: u32,
        mut cycles: Cycles,
    ) -> Result<Progress<B::Io>, Trap> {
        let (rd, rs1, rs2) = (rd(op), self.x[rs1(op)], self.x[rs2(op)]);
        match op & 0x7F {
            opcode::LUI => self.set_x(rd, imm_u(op)),
            opcode::AUIPC => self.set_x(rd, self.at.wrapping_add(imm_u(op))),
            opcode::JAL => {
                self.set_x(rd, self.pc);
                self.jump(self.at.wrapping_add(imm_j(op)));
            }
            opcode::JALR if funct3(op) == 0 => {
                // The target comes from rs1 before rd is written.
                //
                // They may be the same register.
                let target = rs1.wrapping_add(imm_i(op)) & !1;
                self.set_x(rd, self.pc);
                self.jump(target);
            }
            opcode::BRANCH => {
                let taken = alu::branch_taken(op, rs1, rs2).ok_or_else(|| self.invalid(op))?;
                self.branch(op, taken);
            }
            opcode::LOAD => {
                let (size, signed) = alu::load_size(op).ok_or_else(|| self.invalid(op))?;
                let addr = rs1.wrapping_add(imm_i(op));
                if addr % size.bytes() != 0 {
                    return Err(Trap::Exception(Exception::LoadAlignment));
                }
                self.data_check(addr, false, Exception::LoadFault)?;
                // A load into x0 still reads, for the access's side effects.
                //
                // RISC-V unprivileged ISA 20191213, section 2.6. It loads no
                // register that a later instruction can wait for: the
                // datasheet does not say, and the differential tests against
                // Hazard3 check it.
                self.loaded = (rd != 0).then_some(rd);
                let answer = bus.read(addr, size, cycles - 1);
                match answer.map_err(|e| Self::access_failed(e, Exception::LoadFault, cycles))? {
                    Answer::Now(value) => self.set_x(rd, alu::load_extend(value, size, signed)),
                    Answer::Io(io) => {
                        self.pending = Some(Pending::Load { rd, size, signed, cycles });
                        return Ok(Progress::Waiting(io));
                    }
                }
            }
            opcode::STORE => {
                let size = alu::store_size(op).ok_or_else(|| self.invalid(op))?;
                let addr = rs1.wrapping_add(imm_s(op));
                if addr % size.bytes() != 0 {
                    return Err(Trap::Exception(Exception::StoreAlignment));
                }
                self.data_check(addr, true, Exception::StoreFault)?;
                let answer = bus
                    .write(addr, size, rs2, cycles - 1)
                    .map_err(|fault| Self::access_failed(fault, Exception::StoreFault, cycles))?;
                if let Answer::Io(io) = answer {
                    self.pending = Some(Pending::Store { rd: 0, result: 0, cycles });
                    return Ok(Progress::Waiting(io));
                }
            }
            opcode::OP_IMM => {
                let result = alu::op_imm(op, rs1).or_else(|| bitmanip::op_imm(op, rs1));
                let result = result.ok_or_else(|| self.invalid(op))?;
                self.set_x(rd, result);
            }
            opcode::OP => {
                // h3.block and h3.unblock are illegal in U-mode with
                // mstatus.TW set, as WFI is. Hazard3's hdl/hazard3_decode.v
                // at commit 86fc4e3. RP2350 datasheet f6dffdf503a8, section
                // 3.8.6.3.
                if op == H3_BLOCK || op == H3_UNBLOCK {
                    if self.csrs.user && self.csrs.mstatus & MSTATUS_TW != 0 {
                        return Err(self.invalid(op));
                    }
                    if op == H3_BLOCK {
                        self.block()?;
                    } else {
                        self.unblocking = true;
                    }
                    return Ok(Progress::Done(cycles));
                }
                let result = if funct7(op) == 0b000_0001 {
                    cycles += Self::muldiv_cycles(funct3(op), rs1);
                    alu::muldiv(funct3(op), rs1, rs2)
                } else {
                    let result = alu::op(op, rs1, rs2).or_else(|| bitmanip::op(op, rs1, rs2));
                    result.ok_or_else(|| self.invalid(op))?
                };
                self.set_x(rd, result);
            }
            // FENCE and FENCE.TSO are no-ops, as Hazard3 has no store buffer.
            //
            // RP2350 datasheet f6dffdf503a8, section 3.8.1.21. Table 381
            // does not give their cycles. They take the one of a no-op here,
            // which the differential tests against Hazard3 check.
            //
            // One with rs1 or rd other than x0 is illegal, and so is a
            // FENCE.I with any field but its opcode and funct3 set. That is
            // Hazard3's RTL at commit 86fc4e3, which the differential tests
            // run: hdl/rv_opcodes.vh. RISC-V unprivileged ISA 20191213,
            // section 2.7 and chapter 3, reserves those fields, and has base
            // implementations ignore them. No test on hardware settles it
            // yet.
            opcode::MISC_MEM if op & 0x000F_8F80 != 0 => return Err(self.invalid(op)),
            opcode::MISC_MEM if funct3(op) == 0b001 && op >> 20 != 0 => {
                return Err(self.invalid(op));
            }
            opcode::MISC_MEM if funct3(op) == 0b000 => {}
            // FENCE.I jumps to the next instruction, to fetch it anew. The
            // frontend clears the branch target buffer while it holds it.
            //
            // RP2350 datasheet f6dffdf503a8, section 3.8.1.21. Table 384 does
            // not give its cycles. It takes a jump's here, which the
            // differential tests against Hazard3 check.
            opcode::MISC_MEM if funct3(op) == 0b001 => self.jump(self.pc),
            // MRET takes three cycles, and one more to a misaligned 32-bit
            // instruction. It returns from stage 3, as a trap enters.
            //
            // That is Hazard3's RTL at commit 86fc4e3, which the
            // differential tests run. RP2350 datasheet f6dffdf503a8, table
            // 384, gives "21": 2 with the marker of footnote 1, a cycle
            // less. No test on hardware settles it yet.
            opcode::SYSTEM => match (op, funct3(op)) {
                (0x0000_0073, _) if self.csrs.user => {
                    return Err(Trap::Exception(Exception::UserCall));
                }
                (0x0000_0073, _) => return Err(Trap::Exception(Exception::MachineCall)),
                (0x0010_0073, _) => return Err(Trap::Exception(Exception::Breakpoint)),
                // MRET is illegal in U-mode, and so is WFI with mstatus.TW
                // set. RP2350 datasheet f6dffdf503a8, table 389, and RISC-V
                // privileged architecture 20211203, sections 3.1.6.5 and
                // 3.3.2.
                (0x3020_0073, _) if self.csrs.user => return Err(self.invalid(op)),
                (0x3020_0073, _) => self.mret(),
                (0x1050_0073, _) if self.csrs.user && self.csrs.mstatus & MSTATUS_TW != 0 => {
                    return Err(self.invalid(op));
                }
                (0x1050_0073, _) => self.wfi()?,
                (_, 0b000 | 0b100) => return Err(self.invalid(op)),
                _ => self.csr_instruction(op)?,
            },
            opcode::AMO => {
                if let Some(io) = bus.turn_wait(cycles - 1) {
                    self.pending = Some(Pending::Atomic { op, cycles });
                    return Ok(Progress::Waiting(io));
                }
                return self.atomic(bus, op, cycles);
            }
            opcode::CUSTOM_0 => {
                let result = bitmanip::custom_0(op, rs1, rs2).ok_or_else(|| self.invalid(op))?;
                self.set_x(rd, result);
            }
            _ => return Err(self.invalid(op)),
        }
        Ok(Progress::Done(cycles))
    }

    /// Execute LR.W, SC.W or an AMO, which has taken `cycles` so far.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.8.1.13. The aq and rl bits
    /// make no difference, as Hazard3 is sequentially consistent (section
    /// 3.8.1.21).
    fn atomic<B: Bus>(
        &mut self,
        bus: &mut B,
        op: u32,
        cycles: Cycles,
    ) -> Result<Progress<B::Io>, Trap> {
        let (rd, addr, value) = (rd(op), self.x[rs1(op)], self.x[rs2(op)]);
        let funct5 = op >> 27;
        if funct3(op) != 0b010 || funct5 == 0b0_0010 && rs2(op) != 0 {
            return Err(self.invalid(op));
        }
        let operation: fn(u32, u32) -> u32 = match funct5 {
            0b0_0010 => return self.load_reserved(bus, rd, addr, cycles),
            0b0_0011 => return self.store_conditional(bus, rd, addr, value, cycles),
            0b0_0001 => |_, b| b,
            0b0_0000 => u32::wrapping_add,
            0b0_0100 => |a, b| a ^ b,
            0b0_1100 => |a, b| a & b,
            0b0_1000 => |a, b| a | b,
            0b1_0000 => |a, b| (a as i32).min(b as i32) as u32,
            0b1_0100 => |a, b| (a as i32).max(b as i32) as u32,
            0b1_1000 => u32::min,
            0b1_1100 => u32::max,
            _ => return Err(self.invalid(op)),
        };
        self.amo(bus, rd, addr, value, operation, cycles)
    }

    /// LR.W: reserve the word at `addr` with the global monitor, and load
    /// it.
    ///
    /// The local monitor holds a reservation if the global one granted it.
    /// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
    fn load_reserved<B: Bus>(
        &mut self,
        bus: &mut B,
        rd: usize,
        addr: u32,
        cycles: Cycles,
    ) -> Result<Progress<B::Io>, Trap> {
        if !addr.is_multiple_of(4) {
            return Err(Trap::Exception(Exception::LoadAlignment));
        }
        self.data_check(addr, false, Exception::LoadFault)?;
        self.reserved = bus.reserve(addr);
        self.exclusive = true;
        self.loaded = (rd != 0).then_some(rd);
        let answer = bus.read(addr, Size::Word, cycles - 1);
        match answer.map_err(|e| Self::access_failed(e, Exception::LoadFault, cycles))? {
            Answer::Now(value) => self.set_x(rd, value),
            Answer::Io(io) => {
                self.pending = Some(Pending::Load { rd, size: Size::Word, signed: false, cycles });
                return Ok(Progress::Waiting(io));
            }
        }
        Ok(Progress::Done(cycles))
    }

    /// SC.W: store `value` to the word at `addr` if the local and global
    /// monitors let it, and set rd to 0 if it succeeded and 1 if not.
    ///
    /// Either way, the local monitor no longer holds a reservation. Without
    /// one, the core does not ask the bus. RP2350 datasheet f6dffdf503a8,
    /// section 3.8.1.13.
    fn store_conditional<B: Bus>(
        &mut self,
        bus: &mut B,
        rd: usize,
        addr: u32,
        value: u32,
        cycles: Cycles,
    ) -> Result<Progress<B::Io>, Trap> {
        if !addr.is_multiple_of(4) {
            return Err(Trap::Exception(Exception::StoreAlignment));
        }
        // Without a reservation, the core makes no access to check.
        if self.reserved {
            self.data_check(addr, true, Exception::StoreFault)?;
        }
        self.exclusive = true;
        self.loaded = (rd != 0).then_some(rd);
        let (writes, succeeds) =
            match std::mem::take(&mut self.reserved).then(|| bus.exclusive_write(addr)) {
                Some(Exclusive::Succeeds) => (true, true),
                Some(Exclusive::Unsupported) => (true, false),
                Some(Exclusive::ShotDown) | None => (false, false),
            };
        let result = u32::from(!succeeds);
        if writes {
            let answer = bus.write(addr, Size::Word, value, cycles - 1);
            let answer =
                answer.map_err(|e| Self::access_failed(e, Exception::StoreFault, cycles))?;
            if let Answer::Io(io) = answer {
                self.pending = Some(Pending::Store { rd, result, cycles });
                return Ok(Progress::Waiting(io));
            }
        }
        self.set_x(rd, result);
        Ok(Progress::Done(cycles))
    }

    /// An AMO: replace the word at `addr` with `operation` of it and
    /// `value`, and load what it was.
    ///
    /// Hazard3 does this as an exclusive read and an exclusive write, and
    /// tries again while the global monitor shoots the write down. A read
    /// the monitor grants no reservation raises the store/AMO-fault
    /// exception instead, as the write could never succeed. Each try takes
    /// four cycles: two for each access. The local monitor no longer holds
    /// a reservation after it. RP2350 datasheet f6dffdf503a8, section
    /// 3.8.1.13, and section 3.8.7.9, footnote 3.
    ///
    /// A read the bus fails raises that exception too, a cycle later, as the
    /// error response takes two.
    fn amo<B: Bus>(
        &mut self,
        bus: &mut B,
        rd: usize,
        addr: u32,
        value: u32,
        operation: fn(u32, u32) -> u32,
        cycles: Cycles,
    ) -> Result<Progress<B::Io>, Trap> {
        self.reserved = false;
        // A misaligned AMO raises its exception a cycle later than a load
        // or store does, and one the global monitor refuses after its read,
        // two cycles later.
        //
        // That is Hazard3's RTL at commit 86fc4e3, which the differential
        // tests run. RP2350 datasheet f6dffdf503a8 does not give them.
        if !addr.is_multiple_of(4) {
            return Err(Trap::LateException(Exception::StoreAlignment, 1));
        }
        if !self.allows_data(addr, false) {
            return Err(self.amo_lockup());
        }
        self.amo_run(bus, Amo { rd, addr, value, operation, cycles, start: 0, old: None })
    }

    /// Carry on with `amo`, whose next access is at its turn or has to wait for
    /// it.
    fn amo_run<B: Bus>(&mut self, bus: &mut B, mut amo: Amo) -> Result<Progress<B::Io>, Trap> {
        let Amo { rd, addr, value, operation, cycles, .. } = amo;
        loop {
            let start = amo.start;
            let cycle = cycles - 1 + start + if amo.old.is_some() { 2 } else { 0 };
            if let Some(io) = bus.turn_wait(cycle) {
                self.pending = Some(Pending::Amo(amo));
                return Ok(Progress::Waiting(io));
            }
            let Some(old) = amo.old else {
                amo.old = match self.amo_read(bus, addr, cycle, start)? {
                    Answer::Now(old) => Some(old),
                    Answer::Io(io) => return Ok(Progress::Waiting(io)),
                };
                continue;
            };
            let exclusive = bus.exclusive_write(addr);
            if exclusive != Exclusive::ShotDown {
                let new = operation(old, value);
                if let Answer::Io(_) = bus.write(addr, Size::Word, new, cycle)? {
                    return Err(self.unsupported("an AMO the bus does not answer at once"));
                }
            }
            amo = Amo { start: start + 4, old: None, ..amo };
            if exclusive == Exclusive::Succeeds {
                self.set_x(rd, old);
                return Ok(Progress::Done(cycles - 1 + amo.start));
            }
        }
    }

    /// The read of a try of an AMO, in the instruction's cycle `cycle`. It has
    /// tried for `start` cycles before.
    fn amo_read<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        cycle: Cycles,
        start: Cycles,
    ) -> Result<Answer<u32, B::Io>, Trap> {
        let reserved = bus.reserve(addr);
        let old = match bus.read(addr, Size::Word, cycle) {
            Ok(Answer::Now(old)) => old,
            Ok(Answer::Io(io)) if !reserved => {
                self.pending = Some(Pending::AmoRefused { start });
                return Ok(Answer::Io(io));
            }
            Ok(Answer::Io(_)) => {
                return Err(self.unsupported("an AMO the bus does not answer at once"));
            }
            Err(fault) => return Err(Self::amo_refused(Err(fault), start)),
        };
        if !reserved {
            return Err(Self::amo_refused(Ok(()), start));
        }
        if !self.allows_data(addr, true) {
            return Err(self.amo_lockup());
        }
        Ok(Answer::Now(old))
    }

    /// The exception of an AMO that the global monitor granted no reservation,
    /// or whose read the bus failed, as `read` says. It has tried for `start`
    /// cycles before.
    fn amo_refused(read: Result<(), ComponentFault>, start: Cycles) -> Trap {
        match read {
            Ok(()) => Trap::LateException(Exception::StoreFault, 2 + start),
            Err(fault) if is_bus_error(&fault) => {
                Trap::LateException(Exception::StoreFault, 3 + start)
            }
            Err(fault) => Trap::Fault(fault),
        }
    }

    /// Whether the PMP lets a load, or with `write` a store, access `addr`
    /// at the privilege that loads and stores have.
    fn allows_data(&self, addr: u32, write: bool) -> bool {
        self.csrs.pmp.allows_data(addr, write, self.csrs.data_user())
    }

    /// Raise `fault` if the PMP refuses a load, or with `write` a store, at
    /// `addr`.
    fn data_check(&self, addr: u32, write: bool, fault: Exception) -> Result<(), Trap> {
        match self.allows_data(addr, write) {
            true => Ok(()),
            false => Err(Trap::Exception(fault)),
        }
    }

    /// `exception`, raised `later` cycles after an instruction's first.
    fn late(exception: Exception, later: Cycles) -> Trap {
        match later {
            0 => Trap::Exception(exception),
            _ => Trap::LateException(exception, later),
        }
    }

    /// The lockup of an AMO whose read or write the PMP refuses.
    ///
    /// RP2350 datasheet f6dffdf503a8, sections 3.8.3.2 and 3.8.4.1, has it
    /// raise the store/AMO access fault exception. In Hazard3's
    /// hdl/hazard3_core.v at commit 86fc4e3, which the differential tests
    /// run, the refused access never goes out on the bus, and the AMO waits
    /// for it for ever. Hazard3 fixed that in commit 7c0c401, after the
    /// RP2350's. No test on hardware settles it yet.
    fn amo_lockup(&self) -> Trap {
        let why = "an AMO the PMP refuses waits for ever, in Hazard3 at commit 86fc4e3";
        Trap::Fault(ComponentFault::Lockup { pc: self.at, why })
    }

    /// Run a Zcmp instruction, which took `cycles` up to its first micro-op.
    ///
    /// It starts at the micro-op `uop`: at the first, or at the one that
    /// waited for its access, with the access's `answer`.
    ///
    /// Hazard3 runs it as a sequence of base instructions. For a push or
    /// pop, they are the stores or loads, in the order of their addresses,
    /// then for cm.popretz the clearing of a0, for cm.popret and cm.popretz
    /// the return through ra, and last the adjustment of sp. A move is one
    /// for each register. A fault midway leaves sp as it was, but may leave
    /// some registers loaded or stored, as Zc v1.0.3-1, sections 3.3 and 3.4,
    /// allow. Hazard3's hdl/hazard3_instr_decompress.v at commit 86fc4e3.
    ///
    /// cm.push and cm.pop take one cycle and one more for each register.
    /// cm.popret takes two cycles, cm.popretz three, and one more for each
    /// register, but at least two more: with a single register, the return
    /// waits for ra to load. The moves take two cycles. RP2350 datasheet
    /// f6dffdf503a8, table 386 and section 3.8.7.9, footnote 5.
    #[expect(clippy::too_many_lines, reason = "one match over the Zcmp instructions")]
    fn zcmp<B: Bus>(
        &mut self,
        bus: &mut B,
        zcmp: Zcmp,
        mut cycles: Cycles,
        uop: usize,
        mut answer: Option<Result<u32, ComponentFault>>,
    ) -> Result<Progress<B::Io>, Trap> {
        let sp = self.x[2];
        match zcmp {
            Zcmp::Push { regs, stack_adj } => {
                if !sp.is_multiple_of(4) {
                    return Err(Trap::Exception(Exception::StoreAlignment));
                }
                let base = sp.wrapping_sub(4 * regs as u32);
                for (i, &reg) in STACK_REGS[..regs].iter().enumerate().skip(uop) {
                    let addr = base.wrapping_add(4 * i as u32);
                    let answer = match answer.take() {
                        Some(answer) => answer.map(|_| Answer::Now(())),
                        None if !self.allows_data(addr, true) => {
                            self.next_uop_last = Some(i + 1 == regs);
                            return Err(Self::late(Exception::StoreFault, i as Cycles));
                        }
                        None => bus.write(addr, Size::Word, self.x[reg], cycles - 1 + i as Cycles),
                    };
                    let answer = answer.map_err(|fault| {
                        self.next_uop_last = Some(i + 1 == regs);
                        Self::uop_failed(fault, Exception::StoreFault, cycles + i as Cycles)
                    })?;
                    if let Answer::Io(io) = answer {
                        self.pending = Some(Pending::Zcmp { zcmp, uop: i, cycles });
                        return Ok(Progress::Waiting(io));
                    }
                }
                self.set_x(2, sp.wrapping_sub(stack_adj));
                cycles += regs as Cycles;
            }
            Zcmp::Pop { regs, stack_adj, ret, zero } => {
                if !sp.is_multiple_of(4) {
                    return Err(Trap::Exception(Exception::LoadAlignment));
                }
                let base = sp.wrapping_add(stack_adj).wrapping_sub(4 * regs as u32);
                for (i, &reg) in STACK_REGS[..regs].iter().enumerate().skip(uop) {
                    let addr = base.wrapping_add(4 * i as u32);
                    let answer = match answer.take() {
                        Some(answer) => answer.map(Answer::Now),
                        None if !self.allows_data(addr, false) => {
                            // cm.popret and cm.popretz return, and cm.popretz
                            // clears a0, before the last micro-op adjusts sp.
                            self.next_uop_last = Some(i + 1 == regs && !ret && !zero);
                            return Err(Self::late(Exception::LoadFault, i as Cycles));
                        }
                        None => bus.read(addr, Size::Word, cycles - 1 + i as Cycles),
                    };
                    let answer = answer.map_err(|fault| {
                        let last = i + 1 == regs;
                        self.next_uop_last = Some(last && !ret && !zero);
                        // With a single register, the return waits for ra.
                        self.next_uop_jump =
                            (last && ret && !zero && regs > 1).then_some(self.x[1] & !1);
                        Self::uop_failed(fault, Exception::LoadFault, cycles + i as Cycles)
                    })?;
                    match answer {
                        Answer::Now(value) => self.set_x(reg, value),
                        Answer::Io(io) => {
                            self.pending = Some(Pending::Zcmp { zcmp, uop: i, cycles });
                            return Ok(Progress::Waiting(io));
                        }
                    }
                }
                if zero {
                    self.set_x(10, 0);
                }
                if ret {
                    self.jump(self.x[1] & !1);
                    if let Some(jump) = &mut self.flow.jump {
                        jump.when = When::BeforeLast;
                    }
                }
                self.set_x(2, sp.wrapping_add(stack_adj));
                cycles += match (ret, zero) {
                    (false, _) => regs as Cycles,
                    (true, false) => 1 + regs.max(2) as Cycles,
                    (true, true) => 2 + regs.max(2) as Cycles,
                };
            }
            Zcmp::Mvsa01 { r1, r2 } => {
                // With r1 = r2 the encoding is reserved, but Hazard3 runs it,
                // and the register ends up with a1.
                //
                // Zc v1.0.3-1, section 3.11, and Hazard3's
                // hdl/hazard3_instr_decompress.v at commit 86fc4e3. No test on
                // hardware settles it yet.
                let (a0, a1) = (self.x[10], self.x[11]);
                self.set_x(r1, a0);
                self.set_x(r2, a1);
                cycles += 1;
            }
            Zcmp::Mva01s { r1, r2 } => {
                let (s1, s2) = (self.x[r1], self.x[r2]);
                self.set_x(10, s1);
                self.set_x(11, s2);
                cycles += 1;
            }
        }
        Ok(Progress::Done(cycles))
    }

    /// As [`Cpu::access_failed`], for a micro-op of a Zcmp instruction.
    fn uop_failed(fault: ComponentFault, exception: Exception, busy: Cycles) -> Trap {
        match Self::access_failed(fault, exception, busy) {
            Trap::BusError(error) => Trap::BusError(BusError { retired: false, ..error }),
            trap => trap,
        }
    }

    /// Continue at `target`, fetched from there rather than as the next
    /// instruction in sequence, from the instruction's last cycle in stage 2.
    fn jump(&mut self, target: u32) {
        self.pc = target;
        self.flow.jump = Some(Jump { target, when: When::Last });
    }

    /// Branch or not, as the frontend predicted or not.
    ///
    /// The branch target buffer holds the last taken backward branch, and
    /// the frontend fetches from its target after fetching it again: it
    /// predicts it taken. Every other branch is predicted not taken. A
    /// branch that goes against its prediction jumps, and a predicted one
    /// that is not taken clears the buffer. RP2350 datasheet f6dffdf503a8,
    /// section 3.8.7.10.
    ///
    /// A backward branch is one with a negative offset. The datasheet does
    /// not say whether a branch to itself is one. Here it is not, as in
    /// Hazard3's hdl/hazard3_core.v at commit 86fc4e3, which the
    /// differential tests run.
    fn branch(&mut self, op: u32, taken: bool) {
        let offset = imm_b(op);
        let target = self.at.wrapping_add(offset);
        match (taken, self.predicted) {
            (true, true) | (false, false) => {}
            (true, false) => {
                if (offset as i32) < 0 {
                    let wide = self.pc.wrapping_sub(self.at) == 4;
                    self.flow.btb_set = Some(Btb { src: self.at, wide, target });
                }
                self.jump(target);
            }
            (false, true) => self.jump(self.pc),
        }
    }

    /// The cycles the M extension's instruction `funct3` takes beyond one,
    /// with `a` as its dividend.
    ///
    /// Multiplies take one cycle, with the result ready for the next
    /// instruction, as MUL_FAST, MULH_FAST and MUL_FASTER are 1 (RP2350
    /// datasheet f6dffdf503a8, tables 382 and 387). Divides take 19 cycles,
    /// and DIV and REM 20 for a negative dividend.
    ///
    /// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
    /// run. The datasheet's table 382 and Hazard3's manual, section A.2,
    /// give a cycle less: 18 for DIVU and REMU, and 18 or 19 for DIV and REM
    /// "depending on sign correction". No test on hardware settles it yet.
    fn muldiv_cycles(funct3: u32, a: u32) -> Cycles {
        match funct3 {
            0b000..=0b011 => 0,
            0b100 | 0b110 if (a as i32) < 0 => 19,
            _ => 18,
        }
    }
}

/// A bus for trying an instruction out: reads give 0, writes go nowhere,
/// exclusive accesses succeed and fetches fail.
struct TrialBus;

impl Bus for TrialBus {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Infallible>, ComponentFault> {
        Err(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        _: u32,
        _: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        Ok(Answer::Now(0))
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        _: u32,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        Ok(Answer::Now(()))
    }

    fn reserve(&mut self, _: u32) -> bool {
        true
    }

    fn exclusive_write(&mut self, _: u32) -> Exclusive {
        Exclusive::Succeeds
    }
}
