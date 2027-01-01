//! The core's debug mode, in which it runs nothing but what a debug module has
//! it do.
//!
//! QingKeV2 Debug Manual V1.0 chapter 3. It follows the RISC-V External Debug
//! Support Version 0.13.2 ("the specification"), which has what the manual
//! leaves out.
//!
//! The debug module is a peripheral of the chip. It tells the core what to do
//! with the signals of [`to_core`], and hears from it with those of
//! [`from_core`]. A chip names it with [`Layout::hears_core`].
//!
//! The core enters the mode between two instructions for a request to halt, for
//! EBREAK if dcsr.EBREAKM is set, and after an instruction if dcsr.STEP is set.
//! It takes no interrupt in it.
//!
//! The program buffer is not in the core's memory, as no document has an
//! address for it. Branches and jumps within it work, which the specification
//! leaves open and ch32fun's minichlink relies on. What needs an address, as
//! AUIPC and a jump that links do, is a fault, and so is a jump out of it.
//!
//! Not modelled, and a fault: dcsr.STEPIE, which has interrupts come during a
//! single step, and halting with a stop bit of DBGMCU_CR set.
//!
//! [`Layout::hears_core`]: super::mcu::Layout::hears_core
// TODO: measure on hardware how long entering the mode, a transfer and an
// instruction of the program buffer take. Here a transfer takes a cycle and an
// instruction what it takes outside the mode.

use std::collections::VecDeque;

use microsim_core::peripheral::{PeripheralId, Signal};
use microsim_core::{ComponentFault, chip};

use super::Bus;
use super::compressed::expand;
use super::cpu::{BASE, Cpu, DeepSleep, Exception, Trap, WFI, registers_exist};
use super::csr::Update;
use crate::Progress;
use crate::encoding::{opcode, rd};

/// The numbers of the [`Signal`]s that the debug module gives the core.
pub mod to_core {
    /// Whether the core is to halt, as long as the first word is not 0.
    pub const HALT: u32 = 0;
    /// Leave the debug mode. Nothing happens if the core is not in it.
    pub const RESUME: u32 = 1;
    /// Run the abstract command in the first word, with data0 in the second.
    /// The core has to be in the debug mode, and done with the last. The
    /// command is one that accesses a register: see [`super::command`].
    pub const COMMAND: u32 = 2;
    /// The word of the program buffer with the number in the first word is the
    /// second.
    pub const PROGRAM: u32 = 3;
    /// Whether the core does nothing at all, as in a reset, as long as the
    /// first word is not 0.
    pub const HOLD: u32 = 4;
}

/// The numbers of the [`Signal`]s that the core gives the debug module.
pub mod from_core {
    /// The core is in the debug mode.
    pub const HALTED: u32 = 0;
    /// It runs again.
    pub const RESUMED: u32 = 1;
    /// A command has read the first word, for data0.
    pub const READ: u32 = 2;
    /// The command is over, with the first word for abstractcs.CMDERR.
    pub const DONE: u32 = 3;
}

/// The bits of an abstract command that accesses a register. Debug Manual table
/// 3-8.
pub mod command {
    pub const POSTEXEC: u32 = 1 << 18;
    pub const TRANSFER: u32 = 1 << 17;
    pub const WRITE: u32 = 1 << 16;
    pub const REGNO: u32 = 0xFFFF;
}

/// "Execution of abstract command with exception". Debug Manual table 3-7.
const ERROR_EXCEPTION: u32 = 3;

/// The words of the program buffer. Debug Manual section 3.1.
pub const PROGRAM_WORDS: usize = 8;
const PROGRAM_BYTES: u32 = 4 * PROGRAM_WORDS as u32;

// The fields of dcsr. Debug Manual table 3-12.
pub(super) const DCSR_EBREAKM: u32 = 1 << 15;
const DCSR_EBREAKU: u32 = 1 << 12;
pub(super) const DCSR_STEPIE: u32 = 1 << 11;
const DCSR_STOPTIME: u32 = 1 << 9;
const DCSR_STEP: u32 = 1 << 2;
/// Those that can be written. PRV can too, but M-mode is the only mode.
pub(super) const DCSR_WRITABLE: u32 =
    DCSR_EBREAKM | DCSR_EBREAKU | DCSR_STEPIE | DCSR_STOPTIME | DCSR_STEP;
/// XDEBUGVER, "support standard external debugging", and PRV, M-mode.
pub(super) const DCSR_FIXED: u32 = 4 << 28 | 0b11;

/// Why the core entered the mode: dcsr.CAUSE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Cause {
    Ebreak = 1,
    Halt = 3,
    Step = 4,
    Reset = 5,
}

/// What the core does in the debug mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Work {
    /// Nothing, until the debug module has something for it.
    None,
    /// This command, with data0.
    Command(u32, u32),
    /// The program buffer, from the PC as an offset into it.
    Program,
}

/// A single step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    None,
    /// The next instruction is the one.
    Due,
    /// That has run.
    Done,
}

/// The state of the core's debug mode.
#[derive(Clone, Debug)]
pub(super) struct Debug {
    /// The debug module, if the chip has one.
    module: Option<PeripheralId>,
    /// The core has to look at the rest before its next instruction.
    pub(super) active: bool,
    /// The core has come out of a reset and run nothing.
    fresh: bool,
    held: bool,
    halt: bool,
    resume: bool,
    /// What the core does in the mode, if it is in it.
    work: Option<Work>,
    step: Step,
    program: [u32; PROGRAM_WORDS],
    /// What the module has yet to hear.
    told: VecDeque<Signal>,
    /// The module is being told, and the core waits for that.
    telling: bool,
    /// The cycle at which SysTick stopped for the mode, while it does.
    stopped: Option<u64>,
}

impl Debug {
    /// The state after a reset, of a core whose debug module is `module`.
    pub(super) fn new(module: Option<PeripheralId>) -> Debug {
        Debug {
            module,
            active: module.is_some(),
            fresh: true,
            held: false,
            halt: false,
            resume: false,
            work: None,
            step: Step::None,
            program: [0; PROGRAM_WORDS],
            told: VecDeque::new(),
            telling: false,
            stopped: None,
        }
    }

    /// The debug module.
    pub(super) fn module(&self) -> Option<PeripheralId> {
        self.module
    }

    /// The cycle at which SysTick stopped for the mode, while it does.
    pub(super) fn stopped(&self) -> Option<u64> {
        self.stopped
    }

    fn tell(&mut self, number: u32, value: u32) {
        self.told.push_back(Signal { number, data: [value, 0] });
    }

    /// The instruction at the offset `at` into the program buffer, and its
    /// length in bytes: a 16-bit one in the low half. After the end of the
    /// buffer "the debug module automatically adds an "ebreak" instruction".
    fn fetch(&self, at: u32) -> Result<(u32, u32), ComponentFault> {
        const C_EBREAK: u32 = 0x9002;
        if at == PROGRAM_BYTES {
            return Ok((C_EBREAK, 2));
        }
        let half = |at: u32| {
            let word = self.program.get((at / 4) as usize)?;
            Some(word >> (at % 4 * 8) & 0xFFFF)
        };
        let instruction = match half(at) {
            Some(low) if low & 3 == 3 => half(at + 2).map(|high| (high << 16 | low, 4)),
            low => low.map(|low| (low, 2)),
        };
        instruction.map_or_else(|| refused("leaving the program buffer"), Ok)
    }
}

fn refused<T>(what: &'static str) -> Result<T, ComponentFault> {
    Err(ComponentFault::Unmodelled { what })
}

/// Why `op` cannot run from the program buffer, if it cannot.
fn program_refusal(op: u32) -> Option<&'static str> {
    match op & 0x7F {
        opcode::AUIPC | opcode::JALR => Some("AUIPC or JALR in the program buffer"),
        opcode::JAL if rd(op) != 0 => Some("a jump that links in the program buffer"),
        // ECALL and MRET. By section 4.1 of the specification they "have
        // undefined behavior".
        opcode::SYSTEM if matches!(op, 0x0000_0073 | 0x3020_0073) => {
            Some("ECALL or MRET in the program buffer")
        }
        _ => None,
    }
}

impl Cpu {
    /// Name the chip's debug module, which hears of the debug mode.
    pub(super) fn debug_module_set(&mut self, module: PeripheralId) {
        self.debug = Debug::new(Some(module));
    }

    /// Whether the core is in the debug mode. Its PC is that of the next
    /// instruction after it, except while the core runs the program buffer.
    pub fn halted(&self) -> bool {
        self.debug.work.is_some()
    }

    /// Take a signal of the debug module: see [`to_core`].
    ///
    /// # Panics
    ///
    /// If there is none with that number, or for a command that the core is
    /// not ready for.
    pub(super) fn debug_signal(&mut self, signal: Signal) {
        let debug = &mut self.debug;
        let Signal { number, data: [first, second] } = signal;
        match number {
            to_core::HALT => debug.halt = first != 0,
            to_core::RESUME => debug.resume = true,
            to_core::COMMAND => {
                assert_eq!(debug.work, Some(Work::None), "the core is ready for a command");
                debug.work = Some(Work::Command(first, second));
            }
            to_core::PROGRAM => debug.program[first as usize] = second,
            to_core::HOLD => debug.held = first != 0,
            _ => panic!("the debug module has no signal {number}"),
        }
        debug.active = true;
    }

    /// Whether the debug mode has something for the core to do, if the mode
    /// decides it: in the mode, and for a request.
    pub(super) fn debug_has_work(&self) -> Option<bool> {
        let debug = &self.debug;
        if !debug.told.is_empty() {
            return Some(true);
        }
        if debug.held {
            return Some(false);
        }
        match debug.work {
            Some(work) => Some(work != Work::None || debug.resume),
            None => (debug.halt || debug.step != Step::None).then_some(true),
        }
    }

    /// Do what the debug mode has for the core before its next instruction.
    /// `None` if that is the next thing.
    pub(super) fn debug_advance<B: Bus>(
        &mut self,
        bus: &mut B,
    ) -> Result<Option<DebugStep<B::Io>>, ComponentFault> {
        if let Some(signal) = self.debug.told.pop_front() {
            let Some(to) = self.debug.module else { return Ok(Some(DebugStep::Running)) };
            self.debug.telling = true;
            return Ok(Some(DebugStep::Tell(chip::Request::Signal(to, signal))));
        }
        if self.debug.held {
            return Ok(Some(DebugStep::Idle));
        }
        let resumes = std::mem::take(&mut self.debug.resume);
        match self.debug.work {
            Some(Work::None) if resumes => self.debug_leave(),
            Some(Work::None) => return Ok(Some(DebugStep::Idle)),
            Some(Work::Command(command, data)) => self.command_run(command, data)?,
            Some(Work::Program) => return self.program_advance(bus).map(Some),
            // By the priorities of table 3-12 a request goes before a step.
            None if self.debug.halt => {
                let cause = if self.debug.fresh { Cause::Reset } else { Cause::Halt };
                self.debug_enter(cause)?;
            }
            None if self.debug.step == Step::Done => self.debug_enter(Cause::Step)?,
            None => {
                self.debug.fresh = false;
                if self.debug.step == Step::None {
                    self.debug.active = false;
                    return Ok(None);
                }
                self.debug.step = Step::Done;
                return match self.instruction(bus)? {
                    Progress::Waiting(io) => Ok(Some(DebugStep::Waiting(io))),
                    Progress::Illegal { pc, opcode, .. } => {
                        Err(ComponentFault::InvalidOpcode { pc, opcode })
                    }
                    Progress::Done(_) | Progress::Asleep => Ok(Some(DebugStep::Running)),
                };
            }
        }
        Ok(Some(DebugStep::Running))
    }

    /// Whether the answer that the core waits for is that of a signal to the
    /// debug module.
    pub(super) fn debug_told(&mut self) -> bool {
        std::mem::take(&mut self.debug.telling)
    }

    /// The instruction waits for a fetch, and starts again after it.
    pub(super) fn debug_fetch_waits(&mut self) {
        if self.debug.step == Step::Done {
            self.debug.step = Step::Due;
        }
    }

    /// Enter the debug mode for `cause`, with the PC at the next instruction to
    /// be executed, which for EBREAK is EBREAK itself: Debug Manual table 3-14.
    pub(super) fn debug_enter(&mut self, cause: Cause) -> Result<(), ComponentFault> {
        if self.csrs.dbgmcu_cr != 0 {
            return refused("stopping a counter in the debug mode (DBGMCU_CR)");
        }
        if !matches!(self.deep_sleep(), None | Some(DeepSleep::Entering)) {
            return refused("halting a core in deep sleep");
        }
        // The specification, section 4.3: a halt completes WFI. Section 4.4:
        // WFI is a NOP in a single step.
        self.sleep_end();
        self.csrs.debug.dpc = self.pc;
        self.csrs.debug.cause_set(cause);
        self.csrs.in_debug = true;
        self.debug.step = Step::None;
        self.debug.work = Some(Work::None);
        self.debug.active = true;
        // A resume request is for a halted core, and this has just halted.
        self.debug.resume = false;
        self.debug_time_follow();
        self.debug.tell(from_core::HALTED, 0);
        Ok(())
    }

    /// Leave the debug mode.
    fn debug_leave(&mut self) {
        self.pc = self.csrs.debug.dpc;
        self.csrs.in_debug = false;
        self.debug.work = None;
        let steps = self.csrs.debug.dcsr & DCSR_STEP != 0;
        self.debug.step = if steps { Step::Due } else { Step::None };
        if self.debug.stopped.take().is_some() {
            self.systick.start(self.now());
        }
        self.debug.tell(from_core::RESUMED, 0);
    }

    /// Stop SysTick in the debug mode, or let it go on, as dcsr.STOPTIME says.
    fn debug_time_follow(&mut self) {
        let stops = self.csrs.debug.dcsr & DCSR_STOPTIME != 0;
        match self.debug.stopped {
            None if stops => {
                self.systick.stop(self.now());
                self.debug.stopped = Some(self.now());
            }
            Some(_) if !stops => {
                self.systick.start(self.now());
                self.debug.stopped = None;
            }
            _ => {}
        }
    }

    /// The command is over.
    fn command_end(&mut self, error: u32) {
        self.debug.work = Some(Work::None);
        self.pc = self.csrs.debug.dpc;
        self.debug_time_follow();
        self.debug.tell(from_core::DONE, error);
    }

    /// Run `command`, with `data` in data0, up to the program buffer. The order
    /// is that of section 3.6.1.1 of the specification.
    fn command_run(&mut self, command: u32, data: u32) -> Result<(), ComponentFault> {
        if command & command::TRANSFER != 0 {
            self.finish(BASE);
            let write = (command & command::WRITE != 0).then_some(data);
            match self.register_transfer((command & command::REGNO) as u16, write)? {
                None => {
                    self.command_end(ERROR_EXCEPTION);
                    return Ok(());
                }
                Some(value) if write.is_none() => self.debug.tell(from_core::READ, value),
                Some(_) => {}
            }
        }
        if command & command::POSTEXEC == 0 {
            self.command_end(0);
            return Ok(());
        }
        self.debug.work = Some(Work::Program);
        self.pc = 0;
        Ok(())
    }

    /// Read the register `number` of table 3-8, or write it. `None` if that
    /// raises an exception.
    fn register_transfer(
        &mut self,
        number: u16,
        write: Option<u32>,
    ) -> Result<Option<u32>, ComponentFault> {
        match number {
            0x0000..=0x0FFF => {
                let update = write.map_or(Update::None, Update::Write);
                match self.csr_access(number, update) {
                    Ok(value) => Ok(Some(value)),
                    Err(Trap::Exception(_)) => Ok(None),
                    Err(Trap::Fault(fault)) => Err(fault),
                }
            }
            0x1000..=0x100F => {
                let n = usize::from(number & 0xF);
                if let Some(value) = write {
                    self.set_x(n, value);
                }
                Ok(Some(self.x(n)))
            }
            _ => refused("an abstract command for a register that the core does not have"),
        }
    }

    /// Run the next instruction of the program buffer.
    fn program_advance<B: Bus>(&mut self, bus: &mut B) -> Result<DebugStep<B::Io>, ComponentFault> {
        let at = self.pc;
        let (op, len) = self.debug.fetch(at)?;
        let op = if len == 2 { expand(op as u16) } else { Some(op) };
        let result = match op.filter(|&op| registers_exist(op)) {
            // By section 4.1 of the specification it "acts as a nop".
            Some(WFI) => {
                self.pc = at + len;
                Ok(Progress::Done(BASE))
            }
            Some(op) => {
                if let Some(what) = program_refusal(op) {
                    return refused(what);
                }
                self.instruction_run(bus, op, at, len)
            }
            None => Err(Trap::Exception(Exception::IllegalInstruction)),
        };
        match result {
            Ok(Progress::Waiting(io)) => return Ok(DebugStep::Waiting(io)),
            Ok(Progress::Done(cycles)) => {
                self.finish(cycles);
            }
            Ok(Progress::Asleep | Progress::Illegal { .. }) => {
                unreachable!("an instruction does not end so")
            }
            Err(Trap::Fault(fault)) => return Err(fault),
            Err(Trap::Exception(exception)) => {
                self.finish(BASE);
                // By section 4.1 of the specification exceptions "don't update
                // any registers", and "end execution of the Program Buffer".
                let ends_well = exception == Exception::Breakpoint;
                self.command_end(if ends_well { 0 } else { ERROR_EXCEPTION });
            }
        }
        Ok(DebugStep::Running)
    }
}

/// What the debug mode had the core do.
pub(super) enum DebugStep<Io> {
    Running,
    Idle,
    /// An instruction waits for its access.
    Waiting(Io),
    /// The core waits for the debug module to hear something.
    Tell(chip::Request),
}
