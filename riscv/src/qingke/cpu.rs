//! The QingKe V2A core: RV32EC and WCH's XW.
//!
//! QingKeV2_Processor_Manual V1.3. The instructions follow the RISC-V
//! unprivileged ISA, version 20191213. The manual refers to version 2.2, which
//! has FENCE.I and the CSR instructions in the base ISA. The core runs them. XW
//! adds 16-bit loads and stores of bytes and halfwords.
//!
//! The core is always in M-mode and has no PMP (section 1.3). It takes
//! exceptions and interrupts as traps (chapters 2 and 3), with up to 2 levels
//! of handlers. An illegal instruction traps too, but the core reports it, as
//! firmware that runs one has almost always gone astray. An access the bus
//! fails stops the run, and so does deep sleep unless the chip models it: see
//! [`Config::deep_sleep`]. A chip's debug module puts the core in its debug
//! mode: see [`debug`].
//!
//! An interrupt is taken between two instructions. A handler that returns with
//! another interrupt pending is followed by that one's handler, before the
//! interrupted program goes on. The hardware then leaves out the restoring and
//! saving of registers in between (section 3.6). Here it takes its cycles.
//!
//! **The cycle counts are provisional.** The manual only says that the pipeline
//! has 2 stages and static branch prediction (table 1-1), and gives no cycles.
//! Here an instruction takes one, one more for an access to data, and one more
//! if it jumps. Entering a handler takes as long as a jump, and saving or
//! restoring registers one more for each. No test on hardware settles them yet.

use std::convert::Infallible;
use std::ops::RangeInclusive;

use microsim_core::ComponentFault;

use super::Bus;
use super::compressed::expand;
use super::csr::{
    Csrs, INTSYSCR_HWSTKEN, INTSYSCR_INESTEN, MSTATUS_MIE, MSTATUS_MPIE, MSTATUS_MPOP,
    MSTATUS_MPPOP, Refused, Update,
};
use super::debug::{self, Debug};
use super::pfic::{self, Pfic};
use super::systick::SysTick;
use crate::encoding::{funct3, imm_b, imm_i, imm_j, imm_s, imm_u, opcode, rd, rs1, rs2};
use crate::{Answer, Cycles, Progress, Size, alu};

/// What differs between chips that have a QingKe V2A.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// The address of the first instruction after reset.
    pub reset_vector: u32,
    /// The number of entries in the vector table: 16 for the core's own, and
    /// one for each interrupt from outside it. At most 64.
    pub vectors: u32,
    /// The chip's peripherals stop its clocks in deep sleep. They hear of it
    /// with [`Request::Sleep`] and [`DEEP_SLEEP`]. Without this, going into
    /// deep sleep is a fault.
    ///
    /// [`Request::Sleep`]: microsim_core::chip::Request::Sleep
    pub deep_sleep: bool,
}

/// Deep sleep, as the chip tells the peripherals.
pub const DEEP_SLEEP: u32 = 0;

/// An exception that an instruction raises. The causes are those of table 2-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Exception {
    IllegalInstruction = 2,
    Breakpoint = 3,
    LoadAlignment = 4,
    StoreAlignment = 6,
    MachineCall = 11,
}

/// The bit of mcause that tells an interrupt from an exception. Section 2.2.
const INTERRUPT: u32 = 1 << 31;

/// The addresses of the PFIC's registers and of SysTick's, which are in the
/// core. Tables 3-2 and 4-1.
const PFIC: RangeInclusive<u32> = 0xE000_E000..=0xE000_EFFF;
const SYSTICK: RangeInclusive<u32> = 0xE000_F000..=0xE000_FFFF;

/// The registers that the hardware saves as it enters a handler, from the top
/// of the stack down, and by how much the stack pointer moves. Table 3-3.
const SAVED: [usize; 10] = [1, 5, 6, 7, 10, 11, 12, 13, 14, 15];
const SAVED_BYTES: u32 = 48;
const SP: usize = 2;

const STACK_ELSEWHERE: ComponentFault =
    ComponentFault::Unmodelled { what: "a stack for the hardware's saving that is not in memory" };

/// Why an instruction did not finish.
pub(super) enum Trap {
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

pub(super) const WFI: u32 = 0x1050_0073;

const ILLEGAL: Trap = Trap::Exception(Exception::IllegalInstruction);

/// The access that the bus left to whoever runs the core.
#[derive(Clone, Copy, Debug)]
enum Pending {
    Load {
        rd: usize,
        size: Size,
        signed: bool,
    },
    Store,
    /// Of code or of the vector table, before the instruction or the interrupt.
    Fetch,
}

/// The cycles of an instruction that neither accesses data nor jumps.
pub(super) const BASE: Cycles = 1;
/// The cycles of a load or store. The access is in the last.
const ACCESS: Cycles = 2;
/// The cycles of an instruction that jumps.
const JUMP: Cycles = 2;

/// What a sleeping core waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sleep {
    /// WFI: an interrupt.
    Interrupt,
    /// WFI with PFIC_SCTLR.WFITOWFE set: an event, or an interrupt.
    Event,
}

/// Where the core stands in deep sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum DeepSleep {
    /// It has gone to sleep, and the peripherals have not heard of it.
    Entering,
    /// The peripherals were told that it sleeps.
    Asleep,
    /// The peripherals were told that it wakes. It runs from its next step.
    Waking,
}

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
    /// The core sleeps.
    sleep: Option<Sleep>,
    /// That sleep is deep.
    deep: Option<DeepSleep>,
    pub(super) csrs: Csrs,
    pub(super) systick: SysTick,
    pfic: Pfic,
    pub(super) debug: Debug,
    /// The request lines of the interrupts from outside the core.
    lines: u64,
    /// The program asked for a system reset.
    reset_requested: bool,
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
            sleep: None,
            deep: None,
            csrs: Csrs::default(),
            systick: SysTick::default(),
            pfic: Pfic::new(config.vectors),
            debug: Debug::new(None),
            lines: 0,
            reset_requested: false,
        }
    }

    /// Reset: start at the reset vector, with everything as after power-on.
    pub fn reset(&mut self) {
        let debug = Debug::new(self.debug.module());
        *self = Cpu { now: self.now, debug, ..Cpu::new(self.config) };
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
        self.sleep.is_some()
    }

    /// How many handlers are active: 0 to 2.
    pub fn nesting(&self) -> usize {
        self.pfic.depth()
    }

    /// Set the interrupt request lines from outside the core, bit n for the
    /// interrupt with number n in the vector table. A line that is high keeps
    /// its interrupt pending.
    pub fn lines_set(&mut self, lines: u64) {
        self.lines = lines;
    }

    /// Set the event that a wait for one takes, as an event from outside the
    /// core does.
    pub fn event_receive(&mut self) {
        self.pfic.event_set();
    }

    /// Whether the program asked for a system reset since this was last asked,
    /// with PFIC_CFGR or PFIC_SCTLR.
    pub fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    /// The next cycle at which the core itself has something to do while it
    /// sleeps: SysTick coming to its comparison value.
    pub fn next_event(&self) -> Option<u64> {
        self.systick.next_event().filter(|&cycle| cycle > self.now)
    }

    /// Whether the core would do anything at the current cycle but go on: take
    /// an interrupt, or wake up. Changes nothing the program can see.
    pub fn has_work(&mut self) -> bool {
        if self.debug.active
            && let Some(has_work) = self.debug_has_work()
        {
            return has_work;
        }
        self.requests_sync();
        // A fault is for the next step to report.
        match self.sleep {
            None => self.interrupt_to_take().map_or(true, |number| number.is_some()),
            Some(sleep) => self.wakes(sleep).unwrap_or(true),
        }
    }

    /// Let time pass up to `cycle` without executing anything. Only right
    /// while the core sleeps, waits for an access, or goes round a loop that
    /// changes nothing and `cycle` is where an iteration would have ended.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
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
    /// [`Cpu::resume`] then finishes it. After a fetch that takes no cycle, and
    /// this starts the instruction again, with the fetch, unless an interrupt
    /// came meanwhile. Panics while an instruction waits.
    pub fn begin<B: Bus>(&mut self, bus: &mut B) -> Result<Progress<B::Io>, ComponentFault> {
        assert!(self.pending.is_none(), "an instruction waits for its access");
        self.requests_sync();
        if let Some(sleep) = self.sleep {
            if !self.wakes(sleep)? {
                return Ok(Progress::Asleep);
            }
            if sleep == Sleep::Event {
                self.pfic.event_take();
            }
            self.sleep = None;
        }
        if let Some(number) = self.interrupt_to_take()? {
            let handler = match self.handler(bus, number)? {
                Answer::Now(handler) => handler,
                Answer::Io(io) => return Ok(self.fetch_wait(io)),
            };
            let cycles = self.trap_enter(bus, number, handler, INTERRUPT | number, self.pc)?;
            return Ok(Progress::Done(self.finish(cycles)));
        }
        self.instruction(bus)
    }

    /// Execute one instruction, as [`Cpu::begin`] does.
    pub(super) fn instruction<B: Bus>(
        &mut self,
        bus: &mut B,
    ) -> Result<Progress<B::Io>, ComponentFault> {
        self.at = self.pc;
        let low = match bus.fetch(self.at)? {
            Answer::Now(low) => low,
            Answer::Io(io) => return Ok(self.fetch_wait(io)),
        };
        // A 16-bit instruction runs as the 32-bit one it stands for, with the
        // next instruction two bytes on.
        let (opcode, op, len) = if low & 3 == 3 {
            let high = match bus.fetch(self.at.wrapping_add(2))? {
                Answer::Now(high) => high,
                Answer::Io(io) => return Ok(self.fetch_wait(io)),
            };
            let op = u32::from(high) << 16 | u32::from(low);
            (op, Some(op), 4)
        } else {
            (u32::from(low), expand(low), 2)
        };
        let result = match op {
            Some(op) if registers_exist(op) => self.instruction_run(bus, op, self.at, len),
            _ => Err(ILLEGAL),
        };
        match result {
            Ok(Progress::Done(cycles)) => Ok(Progress::Done(self.finish(cycles))),
            Ok(progress) => Ok(progress),
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::Exception(Exception::Breakpoint)) if self.csrs.ebreak_halts() => {
                self.pc = self.at;
                let cycles = self.finish(BASE);
                self.debug_enter(debug::Cause::Ebreak)?;
                Ok(Progress::Done(cycles))
            }
            Err(Trap::Exception(exception)) => {
                let number = pfic::EXCEPTION;
                let Answer::Now(handler) = self.handler(bus, number)? else {
                    let what = "an exception whose vector table is not in memory";
                    return Err(ComponentFault::Unmodelled { what });
                };
                let cycles = self.trap_enter(bus, number, handler, exception as u32, self.at)?;
                let cycles = self.finish(cycles);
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
    /// value of a load, or anything for a store or a fetch.
    ///
    /// Panics if no instruction waits.
    pub fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
    ) -> Result<Cycles, ComponentFault> {
        let pending = self.pending.take().expect("an instruction waits for its access");
        let value = answer?;
        match pending {
            Pending::Load { rd, size, signed } => {
                self.set_x(rd, alu::load_extend(value, size, signed));
            }
            Pending::Store => {}
            Pending::Fetch => return Ok(0),
        }
        Ok(self.finish(ACCESS))
    }

    /// Wait for a memory to open, before the instruction or the interrupt.
    #[cold]
    fn fetch_wait<Io>(&mut self, io: Io) -> Progress<Io> {
        self.debug_fetch_waits();
        self.pending = Some(Pending::Fetch);
        Progress::Waiting(io)
    }

    pub(super) fn finish(&mut self, cycles: Cycles) -> Cycles {
        self.now += u64::from(cycles);
        cycles
    }

    /// Run `op`, whose registers exist, as the instruction at `at` with `len`
    /// bytes.
    #[inline]
    pub(super) fn instruction_run<B: Bus>(
        &mut self,
        bus: &mut B,
        op: u32,
        at: u32,
        len: u32,
    ) -> Result<Progress<B::Io>, Trap> {
        self.at = at;
        self.pc = at.wrapping_add(len);
        self.run(bus, op)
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
            opcode::SYSTEM => return self.system(bus, op, rd, rs1),
            _ => return Err(ILLEGAL),
        }
        Ok(Progress::Done(BASE))
    }

    /// Run an instruction with the major opcode SYSTEM.
    fn system<B: Bus>(
        &mut self,
        bus: &mut B,
        op: u32,
        rd: usize,
        value: u32,
    ) -> Result<Progress<B::Io>, Trap> {
        match op {
            0x0000_0073 => return Err(Trap::Exception(Exception::MachineCall)),
            0x0010_0073 => return Err(Trap::Exception(Exception::Breakpoint)),
            0x3020_0073 => return Ok(Progress::Done(self.trap_return(bus)?)),
            // Section 5.1.
            WFI => {
                self.sleep_enter()?;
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
        let old = self.csr_access((op >> 20) as u16, update)?;
        self.set_x(rd, old);
        Ok(Progress::Done(BASE))
    }

    /// Access CSR `addr`, and return what it read.
    pub(super) fn csr_access(&mut self, addr: u16, update: Update) -> Result<u32, Trap> {
        self.csrs.access(addr, update).map_err(|refused| match refused {
            Refused::Illegal => ILLEGAL,
            Refused::Unmodelled(what) => {
                Trap::Fault(ComponentFault::Unsupported { pc: self.at, what })
            }
            Refused::Undefined(what) => {
                Trap::Fault(ComponentFault::Unpredictable { pc: self.at, what })
            }
        })
    }

    /// Read a register of the core's own, in the last cycle of a load. `None`
    /// if the address is not one of the core's.
    fn own_read(&mut self, addr: u32, size: Size) -> Result<Option<u32>, ComponentFault> {
        if SYSTICK.contains(&addr) {
            word_check(size)?;
            let now = self.now + u64::from(ACCESS) - 1;
            let cycle = self.debug.stopped().unwrap_or(now);
            return self.systick.read(addr, cycle).map(Some);
        }
        if PFIC.contains(&addr) {
            return self.pfic.read(addr, size).map(Some);
        }
        Ok(None)
    }

    /// Write a register of the core's own, at the end of the store's last
    /// cycle. `false` if the address is not one of the core's.
    fn own_write(&mut self, addr: u32, size: Size, value: u32) -> Result<bool, ComponentFault> {
        if SYSTICK.contains(&addr) {
            word_check(size)?;
            match self.debug.stopped() {
                None => self.systick.write(addr, value, self.now + u64::from(ACCESS))?,
                Some(cycle) => {
                    self.systick.write(addr, value, cycle)?;
                    self.systick.stop(cycle);
                }
            }
            return Ok(true);
        }
        if PFIC.contains(&addr) {
            // The instruction completes, and the chip is asked for the reset
            // before the next one.
            self.reset_requested |= self.pfic.write(addr, size, value)?;
            return Ok(true);
        }
        Ok(false)
    }

    // ---- interrupts and sleep ----

    /// Bring the requests for interrupts up to the current cycle.
    fn requests_sync(&mut self) {
        self.pfic.lines_set(self.lines | self.systick.requests(self.now));
    }

    fn nests(&self) -> bool {
        self.csrs.intsyscr & INTSYSCR_INESTEN != 0
    }

    fn interrupt_to_take(&self) -> Result<Option<u32>, ComponentFault> {
        self.pfic.to_take(self.csrs.mstatus & MSTATUS_MIE != 0, self.nests())
    }

    /// Whether something ends `sleep`.
    ///
    /// Section 5.2 has WFI end with "the interrupt source responded by the
    /// interrupt controller", and does not say what mstatus.MIE does to that.
    /// By the RISC-V privileged architecture 20211203, section 3.3.3, WFI "must
    /// be unaffected by the global interrupt bits in mstatus".
    // TODO: check on hardware that WFI ends with mstatus.MIE clear.
    fn wakes(&self, sleep: Sleep) -> Result<bool, ComponentFault> {
        Ok(match sleep {
            Sleep::Interrupt => self.pfic.to_take(true, self.nests())?.is_some(),
            Sleep::Event => self.pfic.has_event() || self.interrupt_to_take()?.is_some(),
        })
    }

    /// Go to sleep, as WFI does, unless an event has come already that ends it.
    /// Section 5.1, and CH32V003RM V1.9, section 6.5.2.22.
    fn sleep_enter(&mut self) -> Result<(), ComponentFault> {
        let deep = self.pfic.sleeps_deeply();
        if deep && !self.config.deep_sleep {
            let what = "deep sleep (PFIC_SCTLR.SLEEPDEEP)";
            return Err(ComponentFault::Unmodelled { what });
        }
        if self.pfic.waits_for_event() {
            self.sleep = (!self.pfic.event_take()).then_some(Sleep::Event);
            self.deep = self.sleep.filter(|_| deep).map(|_| DeepSleep::Entering);
            return Ok(());
        }
        if self.pfic.depth() > usize::from(self.nests()) {
            // Neither document says whether an interrupt ends it that cannot
            // interrupt the handler.
            let what = "WFI in a handler that no interrupt can interrupt";
            return Err(ComponentFault::Unmodelled { what });
        }
        self.sleep = Some(Sleep::Interrupt);
        self.deep = deep.then_some(DeepSleep::Entering);
        Ok(())
    }

    /// End any sleep that the peripherals have not heard of.
    pub(super) fn sleep_end(&mut self) {
        (self.sleep, self.deep) = (None, None);
    }

    /// Take a core that is in deep sleep a step further, to what this returns
    /// then, or `None` if it is not in deep sleep.
    ///
    /// It goes into deep sleep unless something wakes it already. SysTick
    /// stops then: in deep sleep "all cell clocks are allowed to be turned
    /// off", but in Sleep mode not that of SysTick (section 5.1). It counts on
    /// when the core runs again, once the chip has woken.
    pub(super) fn deep_sleep_advance(&mut self) -> Result<Option<DeepSleep>, ComponentFault> {
        let (Some(sleep), Some(deep)) = (self.sleep, self.deep) else { return Ok(None) };
        self.requests_sync();
        let wakes = self.wakes(sleep)?;
        self.deep = match deep {
            DeepSleep::Entering if !wakes => {
                self.systick.stop(self.now);
                Some(DeepSleep::Asleep)
            }
            DeepSleep::Asleep if wakes => Some(DeepSleep::Waking),
            DeepSleep::Asleep => Some(DeepSleep::Asleep),
            DeepSleep::Entering => None,
            DeepSleep::Waking => {
                self.systick.start(self.now);
                None
            }
        };
        Ok(self.deep)
    }

    /// Where the core stands in deep sleep.
    pub(super) fn deep_sleep(&self) -> Option<DeepSleep> {
        self.deep
    }

    /// Enter `handler`, that of the exception or interrupt with `number` in the
    /// vector table, to return to `mepc`. Returns the cycles that takes.
    fn trap_enter<B: Bus>(
        &mut self,
        bus: &mut B,
        number: u32,
        handler: u32,
        mcause: u32,
        mepc: u32,
    ) -> Result<Cycles, ComponentFault> {
        let stacks = self.csrs.intsyscr & INTSYSCR_HWSTKEN != 0;
        self.pfic.enter(number, stacks)?;
        let mut cycles = JUMP;
        if stacks {
            self.registers_save(bus)?;
            cycles += SAVED.len() as Cycles;
        }
        self.pc = handler;
        let old = self.csrs.mstatus;
        // "The MIE will not be cleared before entering the last level of
        // exceptions and interrupts". Section 2.2.
        let last = self.pfic.depth() > usize::from(self.nests());
        let kept = if last { 0 } else { old & MSTATUS_MIE };
        let previous = if old & MSTATUS_MIE != 0 { MSTATUS_MPIE } else { 0 };
        self.csrs.mstatus = kept | previous | self.stacked_flags();
        self.csrs.mepc = mepc;
        self.csrs.mcause = mcause;
        Ok(cycles)
    }

    /// Return from a handler, as MRET does. Returns the cycles that takes.
    ///
    /// "MIE is restored to MPIE" (section 2.4). The manual does not say what
    /// MPIE becomes: 1, by the RISC-V privileged architecture 20211203, section
    /// 3.1.6.1. Outside a handler, as firmware that starts its main program
    /// with MRET does, there is nothing to restore.
    fn trap_return<B: Bus>(&mut self, bus: &mut B) -> Result<Cycles, ComponentFault> {
        let enabled = self.csrs.mstatus & MSTATUS_MPIE != 0;
        let left = self.pfic.leave();
        self.csrs.mstatus =
            MSTATUS_MPIE | if enabled { MSTATUS_MIE } else { 0 } | self.stacked_flags();
        self.pc = self.csrs.mepc;
        let mut cycles = JUMP;
        if left == Some(true) {
            self.registers_restore(bus)?;
            cycles += SAVED.len() as Cycles;
        }
        if left.is_some() && self.pfic.depth() == 0 && self.pfic.sleeps_on_exit() {
            if self.pfic.waits_for_event() {
                let what = "PFIC_SCTLR's SLEEPONEXIT together with WFITOWFE";
                return Err(ComponentFault::Unmodelled { what });
            }
            self.sleep_enter()?;
        }
        Ok(cycles)
    }

    /// MPOP and MPPOP for the handlers that are active.
    ///
    /// The manual does not say what MPPOP is with fewer than two handlers. Here
    /// it is 0 then. Section 7.2, below table 7-5.
    fn stacked_flags(&self) -> u32 {
        let (running, interrupted) = self.pfic.stacked();
        let flag = |set, bit| if set { bit } else { 0 };
        flag(running, MSTATUS_MPOP) | flag(interrupted, MSTATUS_MPPOP)
    }

    /// The address of the handler for `number`. Sections 2.2 and 3.5.
    fn handler<B: Bus>(
        &self,
        bus: &mut B,
        number: u32,
    ) -> Result<Answer<u32, B::Io>, ComponentFault> {
        if let Some(handler) = self.pfic.vtf(number) {
            if number != pfic::EXCEPTION {
                return Ok(Answer::Now(handler));
            }
            // Section 3.5 has them for interrupts only.
            let what = "a VTF channel for the exceptions";
            return Err(ComponentFault::Unmodelled { what });
        }
        let mtvec = self.csrs.mtvec;
        // MODE0 offsets the entry by the vector's number.
        let entry = (mtvec & !3) + if mtvec & 1 != 0 { 4 * number } else { 0 };
        if mtvec & 2 == 0 {
            return Ok(Answer::Now(entry));
        }
        // MODE1 has the handler's address at the entry, not an instruction.
        Ok(match bus.read(entry, Size::Word, 0)? {
            Answer::Now(handler) => Answer::Now(handler & !1),
            Answer::Io(io) => Answer::Io(io),
        })
    }

    /// Save registers on the stack, as the hardware does. Section 3.4 and table
    /// 3-3.
    fn registers_save<B: Bus>(&mut self, bus: &mut B) -> Result<(), ComponentFault> {
        let top = self.stack_pointer()?;
        for (i, n) in SAVED.into_iter().enumerate() {
            let addr = top.wrapping_sub(4 * (i as u32 + 1));
            if let Answer::Io(_) = bus.write(addr, Size::Word, self.x[n], 0)? {
                return Err(STACK_ELSEWHERE);
            }
        }
        self.x[SP] = top.wrapping_sub(SAVED_BYTES);
        Ok(())
    }

    /// Take the registers that [`Cpu::registers_save`] saved off the stack.
    fn registers_restore<B: Bus>(&mut self, bus: &mut B) -> Result<(), ComponentFault> {
        let top = self.stack_pointer()?.wrapping_add(SAVED_BYTES);
        for (i, n) in SAVED.into_iter().enumerate() {
            let addr = top.wrapping_sub(4 * (i as u32 + 1));
            let Answer::Now(value) = bus.read(addr, Size::Word, 0)? else {
                return Err(STACK_ELSEWHERE);
            };
            self.x[n] = value;
        }
        self.x[SP] = top;
        Ok(())
    }

    /// The stack pointer, for the hardware's saving of registers.
    fn stack_pointer(&self) -> Result<u32, ComponentFault> {
        let sp = self.x[SP];
        if sp.is_multiple_of(4) {
            return Ok(sp);
        }
        let what = "a stack pointer that is not a multiple of 4, with HWSTKEN set";
        Err(ComponentFault::Unpredictable { pc: self.at, what })
    }
}

/// Whether the registers that `op` names are among the 16 there are.
///
/// RISC-V unprivileged ISA 20191213, section 4.2, reserves the encodings that
/// name another. The core takes them as illegal instructions. No test on
/// hardware settles it yet.
pub(super) fn registers_exist(op: u32) -> bool {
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
