//! The ESP-RISC-V CPU of the ESP32-C3: RV32IMC, with M-mode and U-mode.
//!
//! ESP32-C3 TRM 1.4 chapter 1. The instructions follow the RISC-V unprivileged
//! ISA, version 20191213. The core has no atomic instructions: they are
//! illegal.
//!
//! It takes exceptions and interrupts as traps, always through a vector table.
//! An illegal instruction traps too, but the core reports it, as firmware that
//! runs one has almost always gone astray. An access the PMP refuses traps. One
//! the bus fails stops the run, and so does a CSR of what is not modelled: the
//! debug mode and the CPU's own GPIO.
//!
//! The trigger units raise a breakpoint exception before the instruction that
//! they match. No debugger can use them.
//!
//! The chip's interrupt controller, whose registers are among its peripherals,
//! chooses the interrupt by priority and threshold, and requests it on the line
//! with its ID. See [`Cpu::lines_set`]. An interrupt is taken between two
//! instructions.
//!
//! A load or store may be misaligned. One that crosses a boundary between two
//! words is two accesses. See [`Cpu`] for the erratum about them.
//!
//! # Cycles
//!
//! The manual says that the pipeline has 4 stages and that memory has no wait
//! cycles (section 1.2), and gives no cycles for the instructions. They are
//! measured with mpccr, the CPU's cycle counter, on an ESP32-C3 of revision
//! 0.4 that ran from its SRAM at 160 MHz:
//!
//! | Instruction | Cycles |
//! |---|---|
//! | Loads and stores | 1, or 2 if they cross a boundary between words |
//! | JAL and JALR | 2 |
//! | A branch that is taken | 3 |
//! | MULH, MULHSU, MULHU | 5 |
//! | DIV, DIVU, REM, REMU | 3, and 1 for each leading zero of the divisor's magnitude |
//! | FENCE, FENCE.I | 4 |
//! | MRET, and entering a handler | 5 |
//! | WFI, without the time asleep | 6 |
//! | All others | 1 |
//!
//! One more passes before an instruction that uses what the one before it
//! loaded, before a JALR to an address that the one before it computed, and
//! before one that is jumped to if it has 32 bits and crosses a boundary
//! between words. After a load or store on the instruction bus two more pass,
//! if no other comes right after it, as the next instructions are fetched over
//! that bus. Eight in a row took four cycles more than that on the chip, for
//! which there is no rule here.
//!
//! A load or store leaves the core for its memory stage, which keeps it for as
//! long as the [`Bus`] says: see [`Bus::occupancy`]. The next instruction can
//! run meanwhile, unless it uses what is loaded. The one after that waits for
//! the stage to be free. This is how the cycles came out on the chip with the
//! peripherals, of which [`mcu::Config::waits`](super::mcu::Config::waits) has
//! the times.
//!
//! An access has its effect as its instruction runs here, and not as its time
//! on the bus ends.

use std::convert::Infallible;

use microsim_core::ComponentFault;

use super::csr::{
    Csrs, MCAUSE_INTERRUPT, MSTATUS_MIE, MSTATUS_MPIE, MSTATUS_MPP, MSTATUS_TW, MSTATUS_UIE,
    Refused, Update,
};
use super::pmp::Access;
use super::{Bus, Occupancy, counter};
use crate::compressed::expand;
use crate::encoding::{funct3, funct7, imm_b, imm_i, imm_j, imm_s, imm_u, opcode, rd, rs1, rs2};
use crate::{Answer, Cycles, Progress, Size, alu};

/// What differs between chips that have the core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
    /// The first and last address of the instruction bus, if data on it takes
    /// other cycles. See the module.
    ///
    /// The ESP32-C3 has it from 0x4000_0000 to 0x4FFF_FFFF (TRM 1.4, section
    /// 3.3.1). The manual has the CPU access data there "only in 4-byte aligned
    /// manner". On a chip of revision 0.4 loads and stores of each size work in
    /// its SRAM at each address, and loads of a byte and a halfword in the
    /// flash, so the core takes them.
    pub instruction_bus: Option<(u32, u32)>,
}

impl Config {
    /// A core that starts at `reset_vector` and accesses data the same way at
    /// every address.
    pub fn new(reset_vector: u32) -> Config {
        Config { reset_vector, instruction_bus: None }
    }
}

/// An exception that an instruction raises, with what mtval gets.
///
/// Registers 1.10 and 1.11.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Exception {
    /// With the address of the instruction.
    Fetch(u32),
    /// With its opcode.
    Illegal(u32),
    /// With its opcode.
    Breakpoint(u32),
    /// With the address of the data.
    Load(u32),
    Store(u32),
    UserCall,
    MachineCall,
}

/// The opcode of ECALL.
const ECALL: u32 = 0x0000_0073;

impl Exception {
    fn code(self) -> u32 {
        match self {
            Exception::Fetch(_) => 1,
            Exception::Illegal(_) => 2,
            Exception::Breakpoint(_) => 3,
            Exception::Load(_) => 5,
            Exception::Store(_) => 7,
            Exception::UserCall => 8,
            Exception::MachineCall => 11,
        }
    }

    /// The value for mtval. "The value of this register is not valid for other
    /// exception IDs and interrupts" than those with an address or an illegal
    /// instruction. On an ESP32-C3 of revision 0.4 it is the opcode then.
    fn value(self) -> u32 {
        match self {
            Exception::Fetch(value)
            | Exception::Illegal(value)
            | Exception::Breakpoint(value)
            | Exception::Load(value)
            | Exception::Store(value) => value,
            Exception::UserCall | Exception::MachineCall => ECALL,
        }
    }
}

/// Why an instruction did not finish.
enum Trap {
    /// Stop the run.
    Fault(ComponentFault),
    /// The instruction raises an exception.
    Exception(Exception),
}

impl From<ComponentFault> for Trap {
    fn from(fault: ComponentFault) -> Trap {
        Trap::Fault(fault)
    }
}

/// A load that is not done yet.
#[derive(Clone, Copy, Debug)]
struct Load {
    rd: usize,
    addr: u32,
    size: Size,
    signed: bool,
    /// The lower of the two words that it is from, if that was read.
    low: Option<u32>,
}

impl Load {
    /// Whether it takes the words at two addresses.
    fn is_split(&self) -> bool {
        is_split(self.addr, self.size)
    }
}

/// The access that the bus left to whoever runs the core.
#[derive(Clone, Copy, Debug)]
enum Pending {
    Load(Load),
    Store,
    /// Of code. The instruction starts again after it.
    Fetch,
}

/// What the last instruction leaves for the next to wait for.
#[derive(Clone, Copy, Debug)]
enum Before {
    Nothing,
    /// It loaded this register.
    Load(usize),
    /// It loaded this register on the instruction bus, or x0 if it stored.
    InstructionBus(usize),
    /// It jumped.
    Jump,
}

// The cycles of the instructions: see the module.

/// The cycles of most instructions, and of a load or store.
const BASE: Cycles = 1;
/// The cycles of JAL, and of JALR.
const JUMP: Cycles = 2;
/// The cycles of a branch that is taken.
const BRANCH: Cycles = 3;
const MULH: Cycles = 5;
const FENCE: Cycles = 4;
/// The cycles of WFI without the time asleep, which mpccr does not count. Which
/// of them are before the sleep and which after it is not known: all are before
/// it here.
const WFI: Cycles = 6;
/// The cycles of entering a handler, and of MRET. Measured as
/// the entry, and as a round trip of an ECALL less the rest.
const TRAP: Cycles = 5;
const MRET: Cycles = 5;

/// The cycles of a division by `divisor`.
fn divide_cycles(funct3: u32, divisor: u32) -> Cycles {
    let is_signed = funct3 & 1 == 0;
    let magnitude = if is_signed { (divisor as i32).unsigned_abs() } else { divisor };
    3 + magnitude.leading_zeros()
}

/// The ESP-RISC-V CPU of the ESP32-C3.
///
/// By the erratum CPU-863 (ESP32-C3 Series SoC Errata v1.4, section 3.1), a
/// misaligned load that is split in two can raise a load access fault if a
/// store comes right after it. Its second access is checked against the
/// permissions of the store then. Firmware for which that is so works by luck,
/// so the run stops at the store.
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
    /// The opcode of the instruction being executed.
    opcode: u32,
    /// The access of an instruction that waits for it.
    pending: Option<Pending>,
    /// The cycle at which the core went to sleep in WFI, if it sleeps.
    asleep: Option<u64>,
    /// The core runs in U-mode.
    is_user: bool,
    /// What the next instruction can have to wait for.
    before: Before,
    /// The register that the last instruction computed, or x0.
    computed: usize,
    /// The cycle at which the memory stage is free of the last instruction, and
    /// of the one before that, for which the next one waits.
    free: u64,
    free_before: u64,
    /// The cycle at which the last store ends on its bus.
    store_end: u64,
    /// How long the access of the instruction being executed takes.
    occupancy: Occupancy,
    /// The cycles that the instruction being executed waited.
    waited: Cycles,
    /// The address of the second access of a load that was split, if that was
    /// the last instruction.
    split_load: Option<u32>,
    /// The last instruction was one of 16 bits.
    is_compressed: bool,
    csrs: Csrs,
    lines: u32,
}

impl Cpu {
    /// A core as it comes out of reset.
    ///
    /// The registers are zero. The manual does not say what they hold.
    pub fn new(config: Config) -> Cpu {
        Cpu {
            x: [0; 32],
            pc: config.reset_vector,
            config,
            now: 0,
            at: config.reset_vector,
            opcode: 0,
            pending: None,
            asleep: None,
            is_user: false,
            before: Before::Nothing,
            computed: 0,
            free: 0,
            free_before: 0,
            store_end: 0,
            occupancy: Occupancy::ONE,
            waited: 0,
            split_load: None,
            is_compressed: false,
            csrs: Csrs::new(0),
            lines: 0,
        }
    }

    /// Reset: start at the reset vector, with everything as after power-on.
    pub fn reset(&mut self) {
        let now = self.now;
        *self = Cpu { now, csrs: Csrs::new(now), ..Cpu::new(self.config) };
    }

    /// CPU cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Register `n`, 0 to 31.
    pub fn x(&self, n: usize) -> u32 {
        self.x[n]
    }

    /// Set register `n`, 0 to 31. x0 stays zero.
    pub fn set_x(&mut self, n: usize, value: u32) {
        if n != 0 {
            self.x[n] = value;
        }
    }

    /// The cycle at which the store that the core ran last ends on its bus.
    pub(super) fn store_end(&self) -> u64 {
        self.store_end
    }

    /// Whether the core sleeps in WFI.
    pub fn sleeping(&self) -> bool {
        self.asleep.is_some()
    }

    /// Whether the core runs in U-mode.
    pub fn is_user(&self) -> bool {
        self.is_user
    }

    /// Set the interrupts that the interrupt controller requests, bit n for the
    /// one with ID n, 1 to 31. The controller requests one at a time, which has
    /// passed its priority and threshold. Of more than one the core takes the
    /// lowest. There is no ID 0.
    pub fn lines_set(&mut self, lines: u32) {
        self.lines = lines & !1;
    }

    /// Whether the core takes an interrupt next, and does not execute an
    /// instruction.
    pub fn interrupt_is_next(&self) -> bool {
        self.lines != 0 && self.takes_interrupts()
    }

    /// Whether the core would do anything at the current cycle but go on: take
    /// an interrupt, or wake up.
    pub fn has_work(&self) -> bool {
        self.lines != 0 && (self.sleeping() || self.takes_interrupts())
    }

    /// Let time pass up to `cycle` without executing anything. Only right
    /// while the core sleeps, waits for an access, or goes round a loop that
    /// changes nothing and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// The cycles that the jump to itself which was just executed takes each
    /// time.
    pub(super) fn spin_period(&self) -> Cycles {
        JUMP + Cycles::from(self.crosses_words())
    }

    /// Go round a jump to itself, of `period` cycles each time, until `cycle`.
    pub(super) fn spin_until(&mut self, cycle: u64, period: Cycles) {
        let rounds = cycle.saturating_sub(self.now) / u64::from(period);
        let events = self.jump_events();
        self.csrs.instructions_count(events, rounds);
        self.skip_until(cycle);
    }

    /// Take an interrupt, or execute one instruction, on a bus that does every
    /// access at once.
    pub fn step(
        &mut self,
        bus: &mut impl Bus<Io = Infallible>,
    ) -> Result<Progress<Infallible>, ComponentFault> {
        self.begin(bus)
    }

    /// Take an interrupt, or execute one instruction, up to an access the bus
    /// leaves to whoever runs the core.
    ///
    /// [`Cpu::resume`] then goes on with it. Panics while an instruction waits.
    pub fn begin<B: Bus>(&mut self, bus: &mut B) -> Result<Progress<B::Io>, ComponentFault> {
        assert!(self.pending.is_none(), "an instruction waits for its access");
        if let Some(since) = self.asleep {
            // mstatus.MIE does not matter: WFI "must be unaffected by the
            // global interrupt bits in mstatus". RISC-V privileged architecture
            // 20211203, section 3.3.3.
            // TODO: check on hardware.
            if self.lines == 0 {
                return Ok(Progress::Asleep);
            }
            self.csrs.cycles_skip(since, self.now);
            self.asleep = None;
        }
        if self.interrupt_is_next() {
            let id = self.lines.trailing_zeros();
            // The chip has the opcode at mepc in mtval. The manual calls it not
            // valid, and it would take a fetch.
            self.trap_enter(id, MCAUSE_INTERRUPT | id, 0, self.pc);
            return Ok(Progress::Done(self.pass(TRAP)));
        }
        self.at = self.pc;
        let result = match self.fetch(bus) {
            Ok(Answer::Now(op)) => self.run(bus, op),
            Ok(Answer::Io(io)) => {
                self.pending = Some(Pending::Fetch);
                return Ok(Progress::Waiting(io));
            }
            // A trigger comes before a refused fetch too.
            Err(trap @ Trap::Exception(_)) => {
                self.opcode = 0;
                Err(self.trigger_check(self.at, 1, Access::Fetch).err().unwrap_or(trap))
            }
            Err(trap) => Err(trap),
        };
        match result {
            Ok(progress) => Ok(progress),
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::Exception(exception)) => {
                self.trap_enter(0, exception.code(), exception.value(), self.at);
                let cycles = self.pass(TRAP);
                Ok(match exception {
                    Exception::Illegal(opcode) => Progress::Illegal { pc: self.at, opcode, cycles },
                    _ => Progress::Done(cycles),
                })
            }
        }
    }

    /// Go on with the instruction that waits, with the result of its access:
    /// the value of a load, or anything for a store or a fetch.
    ///
    /// The instruction can wait again. After a fetch this is done, in no
    /// cycles, and the next step starts the instruction again. Panics if no
    /// instruction waits.
    pub fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u32, ComponentFault>,
    ) -> Result<Progress<B::Io>, ComponentFault> {
        let pending = self.pending.take().expect("an instruction waits for its access");
        let value = answer?;
        match pending {
            Pending::Load(load) => self.load_read(bus, load, value),
            Pending::Store => Ok(self.finish_access(BASE, counter::STORE)),
            Pending::Fetch => Ok(Progress::Done(0)),
        }
    }

    /// Fetch the instruction at the PC, as 32 bits if it has as many, and
    /// point the PC behind it.
    fn fetch<B: Bus>(&mut self, bus: &mut B) -> Result<Answer<u32, B::Io>, Trap> {
        self.fetch_check(self.at)?;
        let low = match bus.fetch(self.at)? {
            Answer::Now(low) => u32::from(low),
            Answer::Io(io) => return Ok(Answer::Io(io)),
        };
        if low & 3 != 3 {
            self.pc = self.at.wrapping_add(2);
            return Ok(Answer::Now(low));
        }
        let next = self.at.wrapping_add(2);
        self.fetch_check(next)?;
        let high = match bus.fetch(next)? {
            Answer::Now(high) => u32::from(high),
            Answer::Io(io) => return Ok(Answer::Io(io)),
        };
        self.pc = self.at.wrapping_add(4);
        Ok(Answer::Now(high << 16 | low))
    }

    fn fetch_check(&self, addr: u32) -> Result<(), Trap> {
        if self.csrs.pmp.allows(addr, Access::Fetch, self.is_user) {
            return Ok(());
        }
        // TODO: measure on hardware whether mtval is the address of the
        // instruction, as here, or that of its second half if that is refused.
        Err(Trap::Exception(Exception::Fetch(self.at)))
    }

    /// Let the cycles of something pass.
    fn pass(&mut self, cycles: Cycles) -> Cycles {
        self.now += u64::from(cycles);
        cycles
    }

    /// Finish an instruction in which `events` occurred.
    fn finish<Io>(&mut self, cycles: Cycles, events: u32) -> Progress<Io> {
        self.count(events);
        let waited = std::mem::take(&mut self.waited);
        Progress::Done(self.pass(waited + cycles))
    }

    /// Finish a load or store, which the memory stage then has.
    fn finish_access<Io>(&mut self, cycles: Cycles, event: u32) -> Progress<Io> {
        let progress = self.finish(cycles, event);
        let Occupancy { cycles, grid } = self.occupancy;
        let end = self.free.max(self.now) + u64::from(cycles);
        self.free = if grid == 1 { end } else { end.next_multiple_of(grid.into()) };
        if event == counter::STORE {
            self.store_end = self.free;
        }
        progress
    }

    /// Finish an instruction that jumps.
    fn finish_jump<Io>(&mut self, cycles: Cycles, events: u32) -> Progress<Io> {
        self.before = Before::Jump;
        self.finish(cycles, events)
    }

    /// Whether the instruction being executed is in two words.
    fn crosses_words(&self) -> bool {
        !self.is_compressed && !self.at.is_multiple_of(4)
    }

    /// The cycles that the instruction `op` waits for those before it.
    fn wait_of(&self, before: Before, op: u32) -> Cycles {
        let until = |cycle: u64| cycle.saturating_sub(self.now) as Cycles;
        let uses = |rd| rd != 0 && sources(op).contains(&rd);
        let wait = match before {
            Before::Load(rd) if uses(rd) => until(self.free),
            Before::Nothing | Before::Load(_) => 0,
            Before::InstructionBus(rd) => {
                let addr = match op & 0x7F {
                    opcode::LOAD => Some(imm_i(op)),
                    opcode::STORE => Some(imm_s(op)),
                    _ => None,
                };
                let addr = addr.map(|offset| self.x[rs1(op)].wrapping_add(offset));
                if uses(rd) || !addr.is_some_and(|addr| self.is_on_instruction_bus(addr)) {
                    2
                } else {
                    0
                }
            }
            Before::Jump => self.crosses_words().into(),
        };
        wait.max(until(self.free_before))
    }

    fn is_on_instruction_bus(&self, addr: u32) -> bool {
        self.config.instruction_bus.is_some_and(|(first, last)| (first..=last).contains(&addr))
    }

    /// What a load of `rd`, or a store with 0 for it, at `addr` leaves for the
    /// next instruction.
    fn access_leaves(&mut self, addr: u32, rd: usize) {
        self.before = if self.is_on_instruction_bus(addr) {
            Before::InstructionBus(rd)
        } else {
            Before::Load(rd)
        };
    }

    /// Count the instruction, in which `events` occurred.
    fn count(&mut self, events: u32) {
        let events = events | self.length_events();
        self.csrs.instructions_count(events, 1);
    }

    fn length_events(&self) -> u32 {
        counter::INST | if self.is_compressed { counter::INST_COMP } else { 0 }
    }

    /// The events of the jump to itself at the PC that was just executed.
    fn jump_events(&self) -> u32 {
        self.length_events() | counter::JMP_UNCOND
    }

    /// Run the instruction `fetched`, of 16 or 32 bits.
    fn run<B: Bus>(&mut self, bus: &mut B, fetched: u32) -> Result<Progress<B::Io>, Trap> {
        // A trigger fires before the instruction's other exceptions. RISC-V
        // privileged architecture 20211203, table 3.7.
        self.opcode = fetched;
        self.trigger_check(self.at, 1, Access::Fetch)?;
        let illegal = Trap::Exception(Exception::Illegal(fetched));
        let split_load = self.split_load.take();
        self.is_compressed = fetched & 3 != 3;
        let op = if self.is_compressed {
            // A 16-bit instruction runs as the 32-bit one it stands for.
            let Some(op) = expand(fetched as u16) else { return Err(illegal) };
            op
        } else {
            fetched
        };
        let before = std::mem::replace(&mut self.before, Before::Nothing);
        let computed = std::mem::take(&mut self.computed);
        self.waited = self.wait_of(before, op);
        self.free_before = self.free;
        let base = rs1(op);
        let (rd, rs1, rs2) = (rd(op), self.x[rs1(op)], self.x[rs2(op)]);
        let result = match op & 0x7F {
            opcode::LUI => imm_u(op),
            opcode::AUIPC => self.at.wrapping_add(imm_u(op)),
            opcode::JAL => {
                self.set_x(rd, self.pc);
                self.pc = self.at.wrapping_add(imm_j(op));
                return Ok(self.finish_jump(JUMP, counter::JMP_UNCOND));
            }
            opcode::JALR if funct3(op) == 0 => {
                let waits = base != 0 && base == computed;
                self.set_x(rd, self.pc);
                self.pc = rs1.wrapping_add(imm_i(op)) & !1;
                let cycles = JUMP + Cycles::from(waits);
                return Ok(self.finish_jump(cycles, counter::JMP_UNCOND));
            }
            opcode::BRANCH => {
                let Some(is_taken) = alu::branch_taken(op, rs1, rs2) else { return Err(illegal) };
                if is_taken {
                    self.pc = self.at.wrapping_add(imm_b(op));
                    let events = counter::BRANCH | counter::BRANCH_TAKEN;
                    return Ok(self.finish_jump(BRANCH, events));
                }
                return Ok(self.finish(BASE, counter::BRANCH));
            }
            opcode::LOAD => {
                let Some((size, signed)) = alu::load_size(op) else { return Err(illegal) };
                let addr = rs1.wrapping_add(imm_i(op));
                return self.load(bus, Load { rd, addr, size, signed, low: None });
            }
            opcode::STORE => {
                let Some(size) = alu::store_size(op) else { return Err(illegal) };
                self.split_load_check(split_load)?;
                return self.store(bus, rs1.wrapping_add(imm_s(op)), size, rs2);
            }
            opcode::OP_IMM => alu::op_imm(op, rs1).ok_or(illegal)?,
            opcode::OP if funct7(op) == 0b000_0001 => {
                self.set_x(rd, alu::muldiv(funct3(op), rs1, rs2));
                let cycles = match funct3(op) {
                    0 => BASE,
                    1..=3 => MULH,
                    funct3 => divide_cycles(funct3, rs2),
                };
                return Ok(self.finish(cycles, 0));
            }
            opcode::OP => alu::op(op, rs1, rs2).ok_or(illegal)?,
            // FENCE and FENCE.I: the core makes its accesses in order, and
            // fetches each instruction as it runs it. RISC-V unprivileged ISA
            // 20191213, section 2.7 and chapter 3, has implementations ignore
            // the fields that are not used.
            opcode::MISC_MEM if funct3(op) <= 1 => return Ok(self.finish(FENCE, 0)),
            opcode::SYSTEM => {
                return self.system(op, rd, rs1).map_err(|trap| trap.unwrap_or(illegal));
            }
            _ => return Err(illegal),
        };
        self.set_x(rd, result);
        self.computed = rd;
        Ok(self.finish(BASE, 0))
    }

    /// Run an instruction with the major opcode SYSTEM. `Err(None)` if it is
    /// illegal.
    fn system<Io>(&mut self, op: u32, rd: usize, value: u32) -> Result<Progress<Io>, Option<Trap>> {
        match op {
            ECALL => {
                let user = self.is_user;
                let call = if user { Exception::UserCall } else { Exception::MachineCall };
                return Err(Some(Trap::Exception(call)));
            }
            0x0010_0073 => return Err(Some(Trap::Exception(Exception::Breakpoint(self.opcode)))),
            0x3020_0073 if !self.is_user => {
                self.trap_return();
                return Ok(self.finish_jump(MRET, 0));
            }
            // WFI. Register 1.5, TW.
            0x1050_0073 if !self.is_user || self.csrs.mstatus & MSTATUS_TW == 0 => {
                let progress = self.finish(WFI, 0);
                self.asleep = Some(self.now);
                return Ok(progress);
            }
            _ => {}
        }
        // The immediate forms take the number of rs1 as the value. CSRRS and
        // CSRRC do not write if it is zero, or if rs1 is x0. RISC-V
        // unprivileged ISA 20191213, section 9.1.
        let from = rs1(op) as u32;
        let value = if funct3(op) & 0b100 != 0 { from } else { value };
        let update = match funct3(op) & 0b011 {
            0b01 => Update::Write(value),
            0b10 | 0b11 if from == 0 => Update::None,
            0b10 => Update::Set(value),
            0b11 => Update::Clear(value),
            _ => return Err(None),
        };
        let addr = (op >> 20) as u16;
        let old = self.csrs.access(addr, update, self.is_user, self.now + u64::from(self.waited));
        let old = old.map_err(|refused| match refused {
            Refused::Illegal => None,
            Refused::Unmodelled(what) => {
                Some(Trap::Fault(ComponentFault::Unsupported { pc: self.at, what }))
            }
            Refused::Undefined(what) => {
                Some(Trap::Fault(ComponentFault::Unpredictable { pc: self.at, what }))
            }
        })?;
        self.set_x(rd, old);
        Ok(self.finish(BASE, 0))
    }

    // ---- loads and stores ----

    /// Start a load. A misaligned one reads the word it is in, or both words.
    fn load<B: Bus>(&mut self, bus: &mut B, load: Load) -> Result<Progress<B::Io>, Trap> {
        self.trigger_check(load.addr, load.size.bytes(), Access::Load)?;
        self.data_check(load.addr, load.size, Access::Load)
            .map_err(|addr| Trap::Exception(Exception::Load(addr)))?;
        if load.is_split() {
            self.split_load = Some((load.addr & !3) + 4);
        }
        self.occupancy = bus.occupancy(load.addr, false);
        let read = if load.addr.is_multiple_of(load.size.bytes()) {
            bus.read(load.addr, load.size, self.waited)?
        } else {
            bus.read(load.addr & !3, Size::Word, self.waited)?
        };
        match read {
            Answer::Now(value) => Ok(self.load_read(bus, load, value)?),
            Answer::Io(io) => {
                self.pending = Some(Pending::Load(load));
                Ok(Progress::Waiting(io))
            }
        }
    }

    /// Go on with a load, one of whose accesses read `value`.
    fn load_read<B: Bus>(
        &mut self,
        bus: &mut B,
        mut load: Load,
        value: u32,
    ) -> Result<Progress<B::Io>, ComponentFault> {
        let Load { rd, addr, size, signed, low } = load;
        if addr.is_multiple_of(size.bytes()) {
            self.set_x(rd, alu::load_extend(value, size, signed));
            self.access_leaves(addr, rd);
            return Ok(self.finish_access(BASE, counter::LOAD));
        }
        let (low, high) = match low {
            Some(low) => (low, value),
            None if !load.is_split() => (value, 0),
            None => {
                load.low = Some(value);
                match bus.read((addr & !3).wrapping_add(4), Size::Word, self.waited + 1)? {
                    Answer::Now(high) => (value, high),
                    Answer::Io(io) => {
                        self.pending = Some(Pending::Load(load));
                        return Ok(Progress::Waiting(io));
                    }
                }
            }
        };
        let both = u64::from(high) << 32 | u64::from(low);
        let value = (both >> (8 * (addr & 3))) as u32;
        let value = if size == Size::Half { value & 0xFFFF } else { value };
        self.set_x(rd, alu::load_extend(value, size, signed));
        let cycles = BASE + Cycles::from(load.is_split());
        self.access_leaves(addr, rd);
        Ok(self.finish_access(cycles, counter::LOAD))
    }

    /// Run a store. A misaligned one writes its bytes.
    fn store<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Result<Progress<B::Io>, Trap> {
        self.trigger_check(addr, size.bytes(), Access::Store)?;
        self.data_check(addr, size, Access::Store)
            .map_err(|addr| Trap::Exception(Exception::Store(addr)))?;
        self.access_leaves(addr, 0);
        self.occupancy = bus.occupancy(addr, true);
        if addr.is_multiple_of(size.bytes()) {
            if let Answer::Io(io) = bus.write(addr, size, value, self.waited)? {
                self.pending = Some(Pending::Store);
                return Ok(Progress::Waiting(io));
            }
            return Ok(self.finish_access(BASE, counter::STORE));
        }
        let is_split = is_split(addr, size);
        for i in 0..size.bytes() {
            let byte = value >> (8 * i) & 0xFF;
            let at = addr.wrapping_add(i);
            let cycle = self.waited + Cycles::from(is_split && at & !3 != addr & !3);
            if let Answer::Io(_) = bus.write(at, Size::Byte, byte, cycle)? {
                let what = "a misaligned store to a peripheral";
                return Err(ComponentFault::Unsupported { pc: self.at, what }.into());
            }
        }
        Ok(self.finish_access(BASE + Cycles::from(is_split), counter::STORE))
    }

    /// Raise a breakpoint exception if a trigger matches an access.
    fn trigger_check(&mut self, addr: u32, len: u32, access: Access) -> Result<(), Trap> {
        if self.csrs.triggers.fires(access, addr, len, self.is_user) {
            return Err(Trap::Exception(Exception::Breakpoint(self.opcode)));
        }
        Ok(())
    }

    /// Check a load or store with the PMP. An error is the address that it
    /// refuses.
    ///
    /// A region holds whole words, so each word that the access is to is
    /// checked.
    // TODO: measure on hardware whether mtval is the second word's address, as
    // here, if only that is refused.
    fn data_check(&self, addr: u32, size: Size, access: Access) -> Result<(), u32> {
        let pmp = &self.csrs.pmp;
        if !pmp.allows(addr, access, self.is_user) {
            return Err(addr);
        }
        let second = (addr & !3).wrapping_add(4);
        if is_split(addr, size) && !pmp.allows(second, access, self.is_user) {
            return Err(second);
        }
        Ok(())
    }

    /// Stop at a store right after a load that was split, if the load's second
    /// access, to `second`, has other permissions than the store needs. See
    /// [`Cpu`].
    fn split_load_check(&self, second: Option<u32>) -> Result<(), ComponentFault> {
        let allows = |addr| self.csrs.pmp.allows(addr, Access::Store, self.is_user);
        if second.is_none_or(allows) {
            return Ok(());
        }
        let what = "a store right after a misaligned load from memory that the PMP has read-only, \
                    which can fault by the erratum CPU-863";
        Err(ComponentFault::Unpredictable { pc: self.at, what })
    }

    // ---- traps ----

    /// Whether an interrupt that is requested is taken: with mstatus.MIE set,
    /// and in U-mode. RISC-V privileged architecture 20211203, section 3.1.6.1.
    // TODO: check on hardware that one is taken in U-mode with MIE clear.
    fn takes_interrupts(&self) -> bool {
        self.is_user || self.csrs.mstatus & MSTATUS_MIE != 0
    }

    /// Enter the handler at entry `id` of the vector table, 0 for an exception,
    /// to return to `mepc`. Section 1.5.2, and table 1.5-1.
    fn trap_enter(&mut self, id: u32, mcause: u32, mtval: u32, mepc: u32) {
        let old = self.csrs.mstatus;
        let previous = if old & MSTATUS_MIE != 0 { MSTATUS_MPIE } else { 0 };
        let privilege = if self.is_user { 0 } else { MSTATUS_MPP };
        self.csrs.mstatus = old & (MSTATUS_UIE | MSTATUS_TW) | previous | privilege;
        self.csrs.mepc = mepc;
        self.csrs.mcause = mcause;
        self.csrs.mtval = mtval;
        self.csrs.triggers.trap_enter();
        self.is_user = false;
        self.split_load = None;
        self.before = Before::Jump;
        self.computed = 0;
        self.waited = 0;
        self.pc = self.csrs.mtvec + 4 * id;
    }

    /// Return from a handler, as MRET does: it "copies the state of MPIE back
    /// into MIE, and subsequently clears MPIE" (section 1.5.2), where RISC-V
    /// has it set MPIE. MPP becomes U-mode, by the RISC-V privileged
    /// architecture 20211203, section 3.1.6.1, as the manual does not say.
    fn trap_return(&mut self) {
        let old = self.csrs.mstatus;
        let enabled = if old & MSTATUS_MPIE != 0 { MSTATUS_MIE } else { 0 };
        self.csrs.mstatus = old & (MSTATUS_UIE | MSTATUS_TW) | enabled;
        self.csrs.triggers.trap_return();
        self.is_user = old & MSTATUS_MPP == 0;
        self.pc = self.csrs.mepc;
    }
}

/// The registers that `op` reads, with x0 for one that it does not.
fn sources(op: u32) -> [usize; 2] {
    match op & 0x7F {
        opcode::BRANCH | opcode::STORE | opcode::OP => [rs1(op), rs2(op)],
        opcode::JALR | opcode::LOAD | opcode::OP_IMM => [rs1(op), 0],
        // The immediate forms have a number there.
        opcode::SYSTEM if funct3(op) & 0b100 == 0 => [rs1(op), 0],
        _ => [0, 0],
    }
}

/// Whether an access of `size` at `addr` crosses a boundary between words.
fn is_split(addr: u32, size: Size) -> bool {
    addr % 4 + size.bytes() > 4
}
