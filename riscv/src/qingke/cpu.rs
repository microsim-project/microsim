//! The QingKe V2A core: RV32EC and WCH's XW.
//!
//! QingKeV2_Processor_Manual V1.3. The instructions follow the RISC-V
//! unprivileged ISA, version 20191213. The manual refers to version 2.2, which
//! has FENCE.I and the CSR instructions in the base ISA. The core runs them. XW
//! adds 16-bit loads and stores of bytes and halfwords.
//!
//! The core is always in M-mode and has no PMP (section 1.3). It takes
//! exceptions as traps (chapter 2). An illegal instruction traps too, but the
//! core reports it, as firmware that runs one has almost always gone astray.
//! An access the bus fails stops the run, and so does what is not modelled yet:
//! the interrupt controller, the interrupts of SysTick, the hardware's saving
//! of registers and the debug mode.
//!
//! **The cycle counts are provisional.** The manual only says that the pipeline
//! has 2 stages and static branch prediction (table 1-1), and gives no cycles.
//! Here an instruction takes one, one more for an access to data, and one more
//! if it jumps. No test on hardware settles them yet.

use std::convert::Infallible;
use std::ops::RangeInclusive;

use microsim_core::ComponentFault;

use super::Bus;
use super::compressed::expand;
use super::csr::{Csrs, MSTATUS_MIE, MSTATUS_MPIE, Refused, Update};
use super::systick::SysTick;
use crate::encoding::{funct3, imm_b, imm_i, imm_j, imm_s, imm_u, opcode, rd, rs1, rs2};
use crate::{Answer, Cycles, Progress, Size, alu};

/// What differs between chips that have a QingKe V2A.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
}

/// An exception that an instruction raises. The causes are those of table 2-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Exception {
    IllegalInstruction = 2,
    Breakpoint = 3,
    LoadAlignment = 4,
    StoreAlignment = 6,
    MachineCall = 11,
}

/// The number of the exceptions' entry in the vector table, which they share.
/// Table 3-1.
const EXCEPTION_VECTOR: u32 = 3;

/// The addresses of the PFIC's registers and of SysTick's, which are in the
/// core. Tables 3-2 and 4-1.
const PFIC: RangeInclusive<u32> = 0xE000_E000..=0xE000_EFFF;
const SYSTICK: RangeInclusive<u32> = 0xE000_F000..=0xE000_FFFF;

const PFIC_UNMODELLED: ComponentFault = ComponentFault::Unmodelled { what: "the PFIC" };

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

const ILLEGAL: Trap = Trap::Exception(Exception::IllegalInstruction);

/// The access of a load or store that the bus left to whoever runs the core.
#[derive(Clone, Copy, Debug)]
enum Pending {
    Load { rd: usize, size: Size, signed: bool },
    Store,
}

/// The cycles of an instruction that neither accesses data nor jumps.
const BASE: Cycles = 1;
/// The cycles of a load or store. The access is in the last.
const ACCESS: Cycles = 2;
/// The cycles of an instruction that jumps.
const JUMP: Cycles = 2;

/// A QingKe V2A core.
#[derive(Clone, Debug)]
pub struct Cpu {
    /// x0 to x15. x0 stays zero: writes to it go nowhere.
    x: [u32; 16],
    /// The address of the next instruction.
    pub pc: u32,
    config: Config,
    /// Cycles since power-on. Reset keeps it: time does not go back.
    now: u64,
    /// The address of the instruction being executed.
    at: u32,
    /// The access of an instruction that waits for it.
    pending: Option<Pending>,
    /// WFI put the core to sleep.
    asleep: bool,
    csrs: Csrs,
    systick: SysTick,
}

impl Cpu {
    /// A core as it comes out of reset.
    ///
    /// The registers are zero. The manual does not say what they hold.
    pub fn new(config: Config) -> Cpu {
        Cpu {
            x: [0; 16],
            pc: config.reset_vector,
            config,
            now: 0,
            at: config.reset_vector,
            pending: None,
            asleep: false,
            csrs: Csrs::default(),
            systick: SysTick::default(),
        }
    }

    /// Reset: start at the reset vector, with everything as after power-on.
    pub fn reset(&mut self) {
        *self = Cpu { now: self.now, ..Cpu::new(self.config) };
    }

    /// CPU cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Register `n`, 0 to 15.
    pub fn x(&self, n: usize) -> u32 {
        self.x[n]
    }

    /// Set register `n`, 0 to 15. x0 stays zero.
    pub fn set_x(&mut self, n: usize, value: u32) {
        if n != 0 {
            self.x[n] = value;
        }
    }

    /// Whether the core sleeps in WFI.
    pub fn sleeping(&self) -> bool {
        self.asleep
    }

    /// Let time pass up to `cycle` without executing anything. Only right
    /// while the core sleeps, waits for an access, or goes round a loop that
    /// changes nothing and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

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
        if self.asleep {
            return Ok(Progress::Asleep);
        }
        self.at = self.pc;
        let low = bus.fetch(self.at)?;
        // A 16-bit instruction runs as the 32-bit one it stands for, with the
        // next instruction two bytes on.
        let (opcode, op, len) = if low & 3 == 3 {
            let op = u32::from(bus.fetch(self.at.wrapping_add(2))?) << 16 | u32::from(low);
            (op, Some(op), 4)
        } else {
            (u32::from(low), expand(low), 2)
        };
        self.pc = self.at.wrapping_add(len);
        let result = match op {
            Some(op) if registers_exist(op) => self.run(bus, op),
            _ => Err(ILLEGAL),
        };
        match result {
            Ok(Progress::Done(cycles)) => Ok(Progress::Done(self.finish(cycles))),
            Ok(progress) => Ok(progress),
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::Exception(exception)) => {
                self.trap_take(bus, exception)?;
                let cycles = self.finish(JUMP);
                Ok(match exception {
                    Exception::IllegalInstruction => {
                        Progress::Illegal { pc: self.at, opcode, cycles }
                    }
                    _ => Progress::Done(cycles),
                })
            }
        }
    }

    /// Finish the instruction that waits, with the result of its access: the
    /// value of a load, or anything for a store.
    ///
    /// Panics if no instruction waits.
    pub fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
    ) -> Result<Cycles, ComponentFault> {
        let pending = self.pending.take().expect("an instruction waits for its access");
        let value = answer?;
        if let Pending::Load { rd, size, signed } = pending {
            self.set_x(rd, alu::load_extend(value, size, signed));
        }
        Ok(self.finish(ACCESS))
    }

    fn finish(&mut self, cycles: Cycles) -> Cycles {
        self.now += u64::from(cycles);
        cycles
    }

    /// Run the 32-bit instruction `op`, whose registers exist.
    fn run<B: Bus>(&mut self, bus: &mut B, op: u32) -> Result<Progress<B::Io>, Trap> {
        let source = |n: usize| self.x[n & 0xF];
        let (rd, rs1, rs2) = (rd(op), source(rs1(op)), source(rs2(op)));
        match op & 0x7F {
            opcode::LUI => self.set_x(rd, imm_u(op)),
            opcode::AUIPC => self.set_x(rd, self.at.wrapping_add(imm_u(op))),
            opcode::JAL => {
                self.set_x(rd, self.pc);
                self.pc = self.at.wrapping_add(imm_j(op));
                return Ok(Progress::Done(JUMP));
            }
            opcode::JALR if funct3(op) == 0 => {
                self.set_x(rd, self.pc);
                self.pc = rs1.wrapping_add(imm_i(op)) & !1;
                return Ok(Progress::Done(JUMP));
            }
            opcode::BRANCH => {
                if alu::branch_taken(op, rs1, rs2).ok_or(ILLEGAL)? {
                    self.pc = self.at.wrapping_add(imm_b(op));
                    return Ok(Progress::Done(JUMP));
                }
            }
            opcode::LOAD => {
                let (size, signed) = alu::load_size(op).ok_or(ILLEGAL)?;
                let addr = rs1.wrapping_add(imm_i(op));
                if !addr.is_multiple_of(size.bytes()) {
                    return Err(Trap::Exception(Exception::LoadAlignment));
                }
                if let Some(value) = self.own_read(addr, size)? {
                    self.set_x(rd, alu::load_extend(value, size, signed));
                    return Ok(Progress::Done(ACCESS));
                }
                match bus.read(addr, size, ACCESS - 1)? {
                    Answer::Now(value) => self.set_x(rd, alu::load_extend(value, size, signed)),
                    Answer::Io(io) => {
                        self.pending = Some(Pending::Load { rd, size, signed });
                        return Ok(Progress::Waiting(io));
                    }
                }
                return Ok(Progress::Done(ACCESS));
            }
            opcode::STORE => {
                let size = alu::store_size(op).ok_or(ILLEGAL)?;
                let addr = rs1.wrapping_add(imm_s(op));
                if !addr.is_multiple_of(size.bytes()) {
                    return Err(Trap::Exception(Exception::StoreAlignment));
                }
                if self.own_write(addr, size, rs2)? {
                    return Ok(Progress::Done(ACCESS));
                }
                if let Answer::Io(io) = bus.write(addr, size, rs2, ACCESS - 1)? {
                    self.pending = Some(Pending::Store);
                    return Ok(Progress::Waiting(io));
                }
                return Ok(Progress::Done(ACCESS));
            }
            opcode::OP_IMM => self.set_x(rd, alu::op_imm(op, rs1).ok_or(ILLEGAL)?),
            opcode::OP => self.set_x(rd, alu::op(op, rs1, rs2).ok_or(ILLEGAL)?),
            // FENCE and FENCE.I: the core makes its accesses in order, and
            // fetches each instruction as it runs it. RISC-V unprivileged ISA
            // 20191213, section 2.7 and chapter 3, has implementations ignore
            // the fields that are not used.
            opcode::MISC_MEM if funct3(op) <= 1 => {}
            opcode::SYSTEM => return self.system(op, rd, rs1),
            _ => return Err(ILLEGAL),
        }
        Ok(Progress::Done(BASE))
    }

    /// Run an instruction with the major opcode SYSTEM.
    fn system<Io>(&mut self, op: u32, rd: usize, value: u32) -> Result<Progress<Io>, Trap> {
        match op {
            0x0000_0073 => return Err(Trap::Exception(Exception::MachineCall)),
            0x0010_0073 => return Err(Trap::Exception(Exception::Breakpoint)),
            // MRET. "MIE is restored to MPIE" (section 2.4). The manual does
            // not say what MPIE becomes: 1, by the RISC-V privileged
            // architecture 20211203, section 3.1.6.1.
            0x3020_0073 => {
                let enabled = self.csrs.mstatus & MSTATUS_MPIE != 0;
                self.csrs.mstatus = MSTATUS_MPIE | if enabled { MSTATUS_MIE } else { 0 };
                self.pc = self.csrs.mepc;
                return Ok(Progress::Done(JUMP));
            }
            // WFI. Section 5.1.
            0x1050_0073 => {
                self.asleep = true;
                return Ok(Progress::Done(BASE));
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
            _ => return Err(ILLEGAL),
        };
        let old = self.csrs.access((op >> 20) as u16, update).map_err(|refused| match refused {
            Refused::Illegal => ILLEGAL,
            Refused::Unmodelled(what) => {
                Trap::Fault(ComponentFault::Unsupported { pc: self.at, what })
            }
            Refused::Undefined(what) => {
                Trap::Fault(ComponentFault::Unpredictable { pc: self.at, what })
            }
        })?;
        self.set_x(rd, old);
        Ok(Progress::Done(BASE))
    }

    /// Read a register of the core's own, in the last cycle of a load. `None`
    /// if the address is not one of the core's.
    fn own_read(&mut self, addr: u32, size: Size) -> Result<Option<u32>, ComponentFault> {
        if SYSTICK.contains(&addr) {
            word_check(size)?;
            let cycle = self.now + u64::from(ACCESS) - 1;
            return self.systick.read(addr, cycle).map(Some);
        }
        if PFIC.contains(&addr) {
            return Err(PFIC_UNMODELLED);
        }
        Ok(None)
    }

    /// Write a register of the core's own, at the end of the store's last
    /// cycle. `false` if the address is not one of the core's.
    fn own_write(&mut self, addr: u32, size: Size, value: u32) -> Result<bool, ComponentFault> {
        if SYSTICK.contains(&addr) {
            word_check(size)?;
            self.systick.write(addr, value, self.now + u64::from(ACCESS))?;
            return Ok(true);
        }
        if PFIC.contains(&addr) {
            return Err(PFIC_UNMODELLED);
        }
        Ok(false)
    }

    /// Enter the handler of `exception`, which the instruction at `at` raised.
    ///
    /// Section 2.2. "The MIE will not be cleared before entering the last
    /// level": nesting is not modelled, so every level is the last.
    fn trap_take<B: Bus>(
        &mut self,
        bus: &mut B,
        exception: Exception,
    ) -> Result<(), ComponentFault> {
        let mtvec = self.csrs.mtvec;
        // MODE0 offsets the entry by the vector's number.
        let entry = (mtvec & !3) + if mtvec & 1 != 0 { 4 * EXCEPTION_VECTOR } else { 0 };
        // MODE1 has the handler's address at the entry, not an instruction.
        let handler = if mtvec & 2 == 0 {
            entry
        } else {
            match bus.read(entry, Size::Word, 0)? {
                Answer::Now(handler) => handler & !1,
                Answer::Io(_) => {
                    let what = "a vector table that is not in memory";
                    return Err(ComponentFault::Unmodelled { what });
                }
            }
        };
        let enabled = self.csrs.mstatus & MSTATUS_MIE != 0;
        self.csrs.mstatus = if enabled { MSTATUS_MPIE } else { 0 };
        self.csrs.mepc = self.at;
        self.csrs.mcause = exception as u32;
        self.pc = handler;
        Ok(())
    }
}

/// Whether the registers that `op` names are among the 16 there are.
///
/// RISC-V unprivileged ISA 20191213, section 4.2, reserves the encodings that
/// name another. The core takes them as illegal instructions. No test on
/// hardware settles it yet.
fn registers_exist(op: u32) -> bool {
    let [has_rd, has_rs1, has_rs2] = match op & 0x7F {
        opcode::LUI | opcode::AUIPC | opcode::JAL => [true, false, false],
        opcode::JALR | opcode::LOAD | opcode::OP_IMM => [true, true, false],
        opcode::BRANCH | opcode::STORE => [false, true, true],
        opcode::OP => [true, true, true],
        // The immediate forms of the CSR instructions have a number for rs1.
        opcode::SYSTEM => [true, funct3(op) & 0b100 == 0, false],
        _ => [false; 3],
    };
    !(has_rd && rd(op) > 15 || has_rs1 && rs1(op) > 15 || has_rs2 && rs2(op) > 15)
}

/// Refuse an access to SysTick of less than a word. The manual does not say
/// what it does.
fn word_check(size: Size) -> Result<(), ComponentFault> {
    if size == Size::Word {
        return Ok(());
    }
    Err(ComponentFault::Unmodelled { what: "an access to SysTick of less than a word" })
}
