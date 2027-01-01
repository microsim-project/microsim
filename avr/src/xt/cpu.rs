//! The AVRxt CPU core.
//!
//! # Cycles
//!
//! An instruction takes the cycles that its section of DS40002198B chapter 6
//! gives for AVRxt with a 16-bit program counter. Those of loads and stores
//! "assume internal RAM access" (section 6.66 and others). The core adds, as
//! Microchip's simulator does:
//!
//! - One cycle for an access to flash, EEPROM, the user row, the fuses, the
//!   signature row or NVMCTRL. DS40002198B: "A minimum of one extra cycle must
//!   be added when accessing NVM".
//! - One cycle for ST, STD and STS to 0x00 to 0x3F, the addresses that OUT
//!   reaches too, which no document says.
//! - One cycle for a write of SREG that changes I. DS40002204A section 8.7.3.
//!
//! A load reads in its last cycle. A store to an address of its own writes in
//! its first, and one with an added cycle in its last. The documents do not
//! say when. Between loads and stores of TCA0's counter, the simulator has the
//! distances that follow.
//!
//! # Waiting for the bus
//!
//! A [`Bus`] can leave a data access to whoever runs the core, as for the
//! register of a peripheral. The core then returns [`Step::Waiting`], and
//! [`Cpu::resume`] carries on with the answer. An instruction has one such
//! access at most, as the stack has to be in SRAM.
//!
//! # Interrupts
//!
//! The chip's interrupt controller chooses the interrupt and calls
//! [`Cpu::interrupt`] between two steps, if [`Cpu::can_interrupt`] allows it.
//! The core pushes the program counter, and leaves I as it is, as RETI does:
//! the controller keeps the levels. DS40002204A section 8.7.3.
//!
//! An interrupt waits for one more instruction after SEI, after RETI, and
//! after the four instructions that a write of CCP or SPL holds it off for. No
//! document says so, but Microchip's simulator does it.

use microsim_core::ComponentFault;

use super::description::ModelledRegister;
use crate::alu::{
    Alu, X, Y, Z, is_two_word, operand_bit, operand_d, operand_q, operand_r, sign_extend,
    undefined_load, undefined_store,
};
pub use crate::alu::{Cycles, flag};

/// Data-space addresses of the registers that live inside the core.
/// DS40002204A section 8.7, with the CPU's registers from 0x30.
pub const CCP: u16 = 0x34;
pub const SPL: u16 = 0x3D;
pub const SPH: u16 = 0x3E;
pub const SREG: u16 = 0x3F;

/// The registers that the core has, by their offsets from 0x30. DS40002204A
/// section 8.7. SP starts at the end of SRAM.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CCP", offset: 0x4, reset: Some(0) },
    ModelledRegister { name: "SP", offset: 0xD, reset: None },
    ModelledRegister { name: "SREG", offset: 0xF, reset: Some(0) },
];

/// The addresses that IN and OUT reach. DS40002204A section 6.4.
const IO_LOW: u16 = 0x40;
/// The end of the I/O registers. DS40002204A figure 6-1.
const IO_END: u16 = 0x1100;

const RETI: u16 = 0x9518;

/// How many instructions after a write of CCP the change is enabled for, and
/// after one of SPL interrupts wait. DS40002204A sections 8.7.1 and 8.7.2.
const WINDOW: u8 = 4;

/// Per-chip parameters of the core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Mask applied to the program counter: the flash's size in words, minus
    /// one.
    pub pc_mask: u32,
    /// The first address of SRAM, where the stack has to be.
    pub ram_start: u16,
    /// The last address of SRAM, where SP is after reset.
    pub ram_end: u16,
    /// The address of SLPCTRL.CTRLA, if the silicon loses a write of ST or STD
    /// to it or to an address below 64 right after a store to another.
    pub lost_writes: Option<u16>,
    /// Whether the core has JMP and CALL. Without them their encodings are not
    /// instructions.
    pub long_jumps: bool,
}

/// What [`Bus::read`] and [`Bus::write`] come to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T> {
    /// The access is done.
    Now(T),
    /// Whoever runs the core has to do it.
    Io,
}

/// What the core needs of the memories around it.
pub trait Bus {
    /// Read one word of program memory.
    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault>;

    /// Read the byte of program memory at a byte address, for LPM.
    fn lpm(&mut self, byte_addr: u32) -> Result<u8, ComponentFault> {
        let word = self.fetch(byte_addr >> 1)?;
        Ok(word.to_le_bytes()[(byte_addr & 1) as usize])
    }

    /// Read one byte of the data space.
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault>;

    /// Write one byte of the data space.
    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault>;

    /// Whether `addr` is in a non-volatile memory or a register of its
    /// controller.
    fn is_nvm(&self, addr: u16) -> bool;
}

/// What the core leaves to whoever runs it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// The answer is the value read.
    Read(u16),
    Write(u16, u8),
    /// Change one bit of a register, as SBI and CBI do. DS40002204A section
    /// 6.4: they "will only operate on the specified bit and can be used on
    /// registers containing such interrupt flags".
    WriteBit(u16, u8, bool),
    /// SLEEP. The answer is whether the core sleeps, 1 or 0.
    Sleep,
    /// WDR.
    WatchdogRestart,
    /// A write that the silicon loses, by [`Config::lost_writes`]. The answer
    /// does not matter.
    Lost,
}

/// What a step of the core came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// An instruction took this many cycles.
    Ran(Cycles),
    /// The instruction waits for `access`, in this cycle of it, counted from
    /// zero. [`Cpu::resume`] carries on with its result. A write takes effect
    /// at the edge that ends the cycle.
    Waiting { cycle: Cycles, access: Access },
}

/// What a write of CCP has enabled for the instruction in progress.
/// DS40002204A section 8.7.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protection {
    /// Nothing: a write to a protected register leaves it unchanged.
    Closed,
    /// Protected I/O registers can be written.
    IoRegisters,
    /// Commands can be written to NVMCTRL.
    SelfProgramming,
    /// It depends on whom to believe: a write to SRAM came after the
    /// signature.
    ///
    /// DS40002204A section 8.5.7.1: "The protected change is immediately
    /// disabled if the CPU performs write operations to the I/O register or
    /// data memory". Microchip's simulator leaves it enabled.
    // TODO: test on an ATtiny1614 whether a write to SRAM ends the window.
    Doubtful,
}

/// The time after a write of CCP in which protected changes are enabled.
#[derive(Clone, Copy, Debug, Default)]
struct Window {
    /// The instructions it is still open for, with the one in progress.
    left: u8,
    /// The signature was that of self-programming.
    spm: bool,
    /// The program wrote to SRAM in it.
    stored: bool,
}

/// What the instruction in progress does, as it ends, to the times in which
/// interrupts wait.
#[derive(Clone, Copy, Debug, Default)]
struct Marks {
    /// It is an access that ends the window of CCP.
    ends_window: bool,
    /// It writes to an I/O register, which ends the time after a write of SPL.
    ends_stack_change: bool,
    /// It writes a signature to CCP: that of self-programming, or not.
    signature: Option<bool>,
    /// It writes SPL.
    stack_change: bool,
}

/// What is left to do of an instruction once its access is done.
#[derive(Clone, Copy, Debug)]
enum Pending {
    /// Nothing but to count the cycles.
    Done(Cycles),
    /// Load r`d`.
    Load { d: usize, cycles: Cycles },
    /// Skip the next instruction if the bits of `mask` are set, or if not.
    Skip { mask: u8, set: bool },
    /// Sleep if the answer says so.
    Sleep,
}

/// The AVRxt core.
#[derive(Clone, Debug)]
pub struct Cpu {
    /// General-purpose registers r0 to r31.
    pub r: [u8; 32],
    pub sreg: u8,
    pub sp: u16,
    /// Program counter, as a word address.
    pub pc: u32,
    /// Set by SLEEP. The chip decides what wakes the CPU.
    pub sleeping: bool,
    /// Clock cycles since power-on. Reset keeps it.
    pub cycles: u64,
    config: Config,
    window: Window,
    /// The instructions for which a write of SPL still keeps interrupts off,
    /// with the one in progress.
    stack_change: u8,
    marks: Marks,
    /// There is more to do as the instruction in progress ends than to count
    /// its cycles.
    attention: bool,
    /// The cycle in which the last store to 0x40 or above ended.
    stored: u64,
    /// I was set when the instruction in progress began.
    enabled: bool,
    /// Nothing but I keeps an interrupt from being taken now.
    ready: bool,
    /// Where the instruction in progress is, and its opcode.
    at: u32,
    op: u16,
    pending: Option<Pending>,
}

#[cfg(test)]
mod tests;

/// What an instruction comes to: its cycles, or that it waits.
type Outcome = Result<Step, ComponentFault>;

impl Cpu {
    pub fn new(config: Config) -> Cpu {
        Cpu {
            r: [0; 32],
            sreg: 0,
            sp: config.ram_end,
            pc: 0,
            sleeping: false,
            cycles: 0,
            config,
            window: Window::default(),
            stack_change: 0,
            marks: Marks::default(),
            attention: false,
            stored: u64::MAX,
            enabled: false,
            ready: true,
            at: 0,
            op: 0,
            pending: None,
        }
    }

    /// Reset the core: it starts again from address 0, and r0 to r31 keep what
    /// they hold.
    ///
    /// DS40002204A section 8.7 gives the CPU's registers their values after a
    /// reset, and says nothing of r0 to r31.
    pub fn reset(&mut self) {
        *self = Cpu { cycles: self.cycles, r: self.r, ..Cpu::new(self.config) };
    }

    /// Start as at power-on, with r0 to r31 as a new core has them. The cycles
    /// go on counting.
    pub fn power_on(&mut self) {
        *self = Cpu { cycles: self.cycles, ..Cpu::new(self.config) };
    }

    pub fn flag(&self, mask: u8) -> bool {
        self.sreg & mask != 0
    }

    /// The word at a register pair, by its low register.
    pub fn reg16(&self, low: usize) -> u16 {
        u16::from_le_bytes([self.r[low], self.r[low + 1]])
    }

    pub fn reg16_set(&mut self, low: usize, value: u16) {
        [self.r[low], self.r[low + 1]] = value.to_le_bytes();
    }

    /// Whether a maskable interrupt may be taken before the next instruction.
    pub fn can_interrupt(&self) -> bool {
        self.enabled && self.flag(flag::I) && self.ready
    }

    /// Whether a non-maskable interrupt may be taken before the next
    /// instruction. It "will be executed regardless of the setting of the I
    /// bit" (DS40002204A section 13.3.2.4.1), but not while CCP enables a
    /// change (section 8.5.7.2).
    pub fn can_interrupt_non_maskable(&self) -> bool {
        self.ready
    }

    /// What a write of CCP has enabled for the instruction in progress.
    pub fn protection(&self) -> Protection {
        match self.window {
            Window { left: 0, .. } => Protection::Closed,
            Window { stored: true, .. } => Protection::Doubtful,
            Window { spm: true, .. } => Protection::SelfProgramming,
            Window { .. } => Protection::IoRegisters,
        }
    }

    /// The word address of the instruction in progress, or of the last one.
    pub fn at(&self) -> u32 {
        self.at
    }

    /// Whether the last instruction was RETI.
    pub fn returned(&self) -> bool {
        self.op == RETI
    }

    /// Whether no time after a write of CCP or SPL, or after RETI or SEI, is
    /// running out, so that repeating the last instruction changes nothing but
    /// what that does.
    pub(crate) fn is_settled(&self) -> bool {
        self.ready && !self.attention && self.enabled == self.flag(flag::I)
    }

    /// Enter an interrupt's handler: push the program counter and go to the
    /// vector at the word address `vector`. Returns the cycles taken.
    ///
    /// DS40002204A table 13-1: "Store PC to stack: Two cycles". The jump at
    /// the vector then runs as an instruction.
    pub fn interrupt<B: Bus>(
        &mut self,
        bus: &mut B,
        vector: u32,
    ) -> Result<Cycles, ComponentFault> {
        assert!(self.pending.is_none(), "an interrupt in the middle of a step");
        self.pc_push(bus)?;
        self.pc = vector & self.config.pc_mask;
        self.sleeping = false;
        self.cycles += 2;
        Ok(2)
    }

    /// Execute one instruction.
    ///
    /// On a fault the program counter is left pointing at the faulting
    /// instruction. Other state may be partly updated.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        debug_assert!(self.pending.is_none(), "a step while another waits for its access");
        self.at = self.pc;
        self.op = bus.fetch(self.at)?;
        self.pc = (self.at + 1) & self.config.pc_mask;
        self.enabled = self.flag(flag::I);
        let outcome = self.execute(bus);
        self.settle(outcome)
    }

    /// Carry on with the instruction that waits, now that its access came to
    /// `answer`: the value read, or what [`Access`] says.
    pub fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u8, ComponentFault>) -> Outcome {
        let pending = self.pending.take().expect("a step waits");
        let outcome = answer.and_then(|value| match pending {
            Pending::Done(cycles) => Ok(Step::Ran(cycles)),
            Pending::Load { d, cycles } => {
                self.r[d] = value;
                Ok(Step::Ran(cycles))
            }
            Pending::Skip { mask, set } => self.skip_if(bus, (value & mask != 0) == set),
            Pending::Sleep => {
                self.sleeping = value != 0;
                Ok(Step::Ran(1))
            }
        });
        self.settle(outcome)
    }

    /// End the instruction in progress, unless it waits.
    #[inline(always)]
    fn settle(&mut self, outcome: Outcome) -> Outcome {
        match outcome {
            Ok(Step::Ran(cycles)) => {
                self.cycles += u64::from(cycles);
                self.ready = true;
                if self.attention || self.op == RETI {
                    self.windows_settle();
                }
            }
            Ok(Step::Waiting { .. }) => {}
            Err(_) => {
                self.pc = self.at;
                self.pending = None;
                self.marks = Marks::default();
            }
        }
        outcome
    }

    /// Count the instruction that ends in the times that it is in, and end or
    /// start them as it does.
    ///
    /// One that the instruction itself ends holds interrupts off no more. One
    /// that runs out does until the end of the next instruction.
    fn windows_settle(&mut self) {
        let marks = std::mem::take(&mut self.marks);
        if marks.ends_window {
            self.window.left = 0;
        }
        if marks.ends_stack_change {
            self.stack_change = 0;
        }
        self.ready = self.window.left == 0 && self.stack_change == 0 && self.op != RETI;
        self.window.left = self.window.left.saturating_sub(1);
        self.stack_change = self.stack_change.saturating_sub(1);
        if let Some(spm) = marks.signature {
            self.window = Window { left: WINDOW, spm, stored: false };
            self.ready = false;
        }
        if marks.stack_change {
            self.stack_change = WINDOW;
            self.ready = false;
        }
        self.attention = self.window.left > 0 || self.stack_change > 0;
    }

    /// Mark the instruction as an access to non-volatile memory, or SLEEP.
    fn window_end(&mut self) {
        self.marks.ends_window = true;
        self.attention = true;
    }

    /// Mark the instruction as a write to an I/O register.
    fn io_written(&mut self) {
        self.marks.ends_stack_change = true;
        self.window_end();
    }

    #[inline(always)]
    fn alu(&mut self) -> Alu<'_> {
        Alu { r: &mut self.r, sreg: &mut self.sreg }
    }

    fn invalid(&self) -> ComponentFault {
        ComponentFault::InvalidOpcode { pc: self.at, opcode: u32::from(self.op) }
    }

    #[inline(always)]
    fn execute<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        let op = self.op;
        let ran = |cycles| Ok(Step::Ran(cycles));
        match op >> 12 {
            0x0 => match (op >> 8) & 0xF {
                0x0 if op == 0 => ran(1), // NOP
                0x0 => Err(self.invalid()),
                0x2 | 0x3 => ran(self.alu().multiply_signed(op)),
                _ => ran(self.alu().nibble_0(op).expect("the others are above")),
            },
            0x1 if op & 0x0C00 == 0 => {
                // CPSE
                self.skip_if(bus, self.r[operand_d(op)] == self.r[operand_r(op)])
            }
            0x1 => ran(self.alu().nibble_1(op)),
            0x2 => ran(self.alu().nibble_2(op)),
            0x3..=0x7 | 0xE => ran(self.alu().immediate(op)),
            0x8 | 0xA => {
                // LDD and STD with displacement. With q = 0, LD and ST through
                // Y or Z.
                let base = if op & 0x08 != 0 { Y } else { Z };
                let addr = self.reg16(base).wrapping_add(operand_q(op));
                if op & 0x0200 != 0 {
                    self.store(bus, addr, self.r[operand_d(op)], 1)
                } else {
                    self.load(bus, addr, 2)
                }
            }
            0x9 => self.execute_9(bus),
            0xB => {
                let addr = ((op >> 5) & 0x30) | (op & 0x0F);
                if op & 0x0800 != 0 {
                    self.out(bus, addr, self.r[operand_d(op)])
                } else {
                    self.load(bus, addr, 1) // IN
                }
            }
            0xC => {
                // RJMP
                self.pc = self.relative(sign_extend(op & 0x0FFF, 12));
                ran(2)
            }
            0xD => {
                // RCALL
                self.pc_push(bus)?;
                self.pc = self.relative(sign_extend(op & 0x0FFF, 12));
                ran(2)
            }
            _ => {
                let bit = operand_bit(op);
                match (op >> 9) & 7 {
                    0..=3 => {
                        // BRBS, with bit 10 clear, and BRBC
                        if self.flag(bit) == (op & 0x0400 == 0) {
                            self.pc = self.relative(sign_extend((op >> 3) & 0x7F, 7));
                            ran(2)
                        } else {
                            ran(1)
                        }
                    }
                    _ if op & 0x08 != 0 => Err(self.invalid()),
                    4 => ran(self.alu().bit_load(op)),
                    5 => ran(self.alu().bit_store(op)),
                    6 => self.skip_if(bus, self.r[operand_d(op)] & bit == 0), // SBRC
                    _ => self.skip_if(bus, self.r[operand_d(op)] & bit != 0), // SBRS
                }
            }
        }
    }

    /// Instructions whose top nibble is 9.
    fn execute_9<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        let op = self.op;
        let ran = |cycles| Ok(Step::Ran(cycles));
        match (op >> 8) & 0xF {
            0x0 | 0x1 => self.load_indirect(bus),
            0x2 | 0x3 => self.store_indirect(bus),
            0x4 | 0x5 => match op & 0xF {
                0x8 if op & 0x0100 != 0 => self.execute_95x8(bus),
                0x9 => match op {
                    0x9409 => {
                        // IJMP
                        self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                        ran(2)
                    }
                    0x9509 => {
                        // ICALL
                        self.pc_push(bus)?;
                        self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                        ran(2)
                    }
                    _ => Err(self.invalid()),
                },
                0xC..=0xF if self.config.long_jumps => {
                    // JMP and CALL. The bits of the address above the second
                    // word are above the flash.
                    let target = u32::from(self.operand_fetch(bus)?);
                    if op & 0x02 != 0 {
                        self.pc_push(bus)?;
                    }
                    self.pc = target & self.config.pc_mask;
                    ran(3)
                }
                _ => self.alu().one_operand(op).map_or_else(|| Err(self.invalid()), ran),
            },
            0x6 | 0x7 => ran(self.alu().word_immediate(op)),
            0x8..=0xB => {
                let addr = (op >> 3) & 0x1F;
                let mask = operand_bit(op);
                match (op >> 8) & 3 {
                    which @ (0 | 2) => {
                        // CBI and SBI
                        self.io_written();
                        let access = Access::WriteBit(addr, (op & 7) as u8, which == 2);
                        self.wait(0, access, Pending::Done(1))
                    }
                    which => {
                        // SBIC and SBIS
                        let set = which == 3;
                        match bus.read(addr)? {
                            Answer::Now(value) => self.skip_if(bus, (value & mask != 0) == set),
                            Answer::Io => {
                                self.wait(0, Access::Read(addr), Pending::Skip { mask, set })
                            }
                        }
                    }
                }
            }
            _ => ran(self.alu().multiply(op)),
        }
    }

    /// The instructions of 0x95x8: returns, LPM to r0, and those that concern
    /// the chip.
    fn execute_95x8<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        match self.op {
            0x9508 | RETI => {
                // RETI leaves I as it is: DS40002198B section 6.89 note 1.
                self.pc = self.pc_pop(bus)?;
                Ok(Step::Ran(4))
            }
            0x95C8 => {
                // LPM, to r0
                self.r[0] = self.program_byte(bus)?;
                Ok(Step::Ran(3))
            }
            0x95A8 => self.wait(0, Access::WatchdogRestart, Pending::Done(1)),
            0x9588 => {
                // SLEEP takes 1 cycle in DS40002198B section 6.108, and 2 in
                // Microchip's simulator, if it does not sleep.
                // TODO: measure it on an ATtiny1614.
                self.window_end();
                self.wait(0, Access::Sleep, Pending::Sleep)
            }
            0x9598 => Err(ComponentFault::Unsupported { pc: self.at, what: "BREAK" }),
            // DS40002198B appendix A: the tinyAVR 1-series has no SPM. It
            // programs its flash with stores and NVMCTRL.
            _ => Err(self.invalid()),
        }
    }

    /// LD, LDS, LPM and POP, whose top seven bits are 0x90.
    fn load_indirect<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        let (op, d) = (self.op, operand_d(self.op));
        if let Some(what) = undefined_load(op & 0xF, d) {
            return Err(ComponentFault::Unpredictable { pc: self.at, what });
        }
        let (pointer, change) = match op & 0xF {
            0x0 => {
                // LDS
                let addr = self.operand_fetch(bus)?;
                return self.load(bus, addr, 3);
            }
            0x4 | 0x5 => {
                // LPM Rd, Z and LPM Rd, Z+
                self.r[d] = self.program_byte(bus)?;
                if op & 1 != 0 {
                    self.reg16_set(Z, self.reg16(Z).wrapping_add(1));
                }
                return Ok(Step::Ran(3));
            }
            0xF => {
                // POP
                let addr = self.sp.wrapping_add(1);
                self.stack_check(addr, addr)?;
                self.sp = addr;
                return self.load(bus, addr, 2);
            }
            0x1 => (Z, 1),
            0x2 => (Z, -1),
            0x9 => (Y, 1),
            0xA => (Y, -1),
            0xC => (X, 0),
            0xD => (X, 1),
            0xE => (X, -1),
            _ => return Err(self.invalid()),
        };
        let addr = self.pointer_use(pointer, change);
        self.load(bus, addr, 2)
    }

    /// ST, STS and PUSH, whose top seven bits are 0x92.
    fn store_indirect<B: Bus>(&mut self, bus: &mut B) -> Outcome {
        let (op, d) = (self.op, operand_d(self.op));
        if let Some(what) = undefined_store(op & 0xF, d) {
            return Err(ComponentFault::Unpredictable { pc: self.at, what });
        }
        let value = self.r[d];
        let (pointer, change) = match op & 0xF {
            0x0 => {
                // STS
                let addr = self.operand_fetch(bus)?;
                return self.store(bus, addr, value, 2);
            }
            0xF => {
                // PUSH
                self.stack_check(self.sp, self.sp)?;
                self.push(bus, value)?;
                return Ok(Step::Ran(1));
            }
            0x1 => (Z, 1),
            0x2 => (Z, -1),
            0x9 => (Y, 1),
            0xA => (Y, -1),
            0xC => (X, 0),
            0xD => (X, 1),
            0xE => (X, -1),
            _ => return Err(self.invalid()),
        };
        let addr = self.pointer_use(pointer, change);
        self.store(bus, addr, value, 1)
    }

    // ---- data accesses ----

    /// The address a pointer gives an access that also changes it by `change`:
    /// before it if it decrements, after it if it increments.
    fn pointer_use(&mut self, pointer: usize, change: i16) -> u16 {
        let before = self.reg16(pointer);
        let after = before.wrapping_add_signed(change);
        if change != 0 {
            self.reg16_set(pointer, after);
        }
        if change < 0 { after } else { before }
    }

    /// Load the instruction's Rd from `addr`, in `cycles` from SRAM.
    #[inline(always)]
    fn load<B: Bus>(&mut self, bus: &mut B, addr: u16, cycles: Cycles) -> Outcome {
        let d = operand_d(self.op);
        if (self.config.ram_start..=self.config.ram_end).contains(&addr) {
            return match bus.read(addr)? {
                Answer::Now(value) => {
                    self.r[d] = value;
                    Ok(Step::Ran(cycles))
                }
                Answer::Io => {
                    self.wait(cycles - 1, Access::Read(addr), Pending::Load { d, cycles })
                }
            };
        }
        if let Some(value) = self.own_read(addr) {
            self.r[d] = value;
            return Ok(Step::Ran(cycles));
        }
        let mut cycles = cycles;
        if bus.is_nvm(addr) {
            cycles += 1;
            self.window_end();
        }
        match bus.read(addr)? {
            Answer::Now(value) => {
                self.r[d] = value;
                Ok(Step::Ran(cycles))
            }
            Answer::Io => self.wait(cycles - 1, Access::Read(addr), Pending::Load { d, cycles }),
        }
    }

    /// Store `value` at `addr`, in `cycles` to SRAM.
    #[inline(always)]
    fn store<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8, cycles: Cycles) -> Outcome {
        if (self.config.ram_start..=self.config.ram_end).contains(&addr) {
            self.window.stored = true;
            self.stored = self.cycles + u64::from(cycles);
            return self.memory_write(bus, addr, value, 0, cycles);
        }
        let added = addr < IO_LOW || bus.is_nvm(addr);
        let cycles = cycles + Cycles::from(added);
        if let Some(sleep_control) = self.config.lost_writes {
            // STS has the cycle that the work-around adds.
            let is_sts = self.op & 0xFE0F == 0x9200;
            let is_exposed = (addr < IO_LOW || addr == sleep_control) && !is_sts;
            if is_exposed && self.stored == self.cycles {
                return self.wait(0, Access::Lost, Pending::Done(cycles));
            }
            if addr >= IO_LOW {
                self.stored = self.cycles + u64::from(cycles);
            }
        }
        // It writes in its first cycle, or in its last with the one added.
        self.io_write(bus, addr, value, if added { cycles - 1 } else { 0 }, cycles)
    }

    /// OUT.
    ///
    /// It takes 1 cycle in DS40002198B section 6.84, and one more where it
    /// changes I. In Microchip's simulator it takes 2 to SPL and SPH too.
    // TODO: measure OUT to SPL and SPH on an ATtiny1614.
    fn out<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8) -> Outcome {
        self.io_write(bus, addr, value, 0, 1)
    }

    /// Write to an address outside SRAM, in `cycle` of an instruction of
    /// `cycles`.
    fn io_write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u16,
        value: u8,
        cycle: Cycles,
        cycles: Cycles,
    ) -> Outcome {
        match addr {
            CCP => {
                self.io_written();
                self.marks.signature = match value {
                    0x9D => Some(true),
                    0xD8 => Some(false),
                    _ => None,
                };
                Ok(Step::Ran(cycles))
            }
            SPL => {
                self.io_written();
                self.sp = (self.sp & 0xFF00) | u16::from(value);
                self.marks.stack_change = true;
                Ok(Step::Ran(cycles))
            }
            SPH => {
                self.io_written();
                let bits = self.sp_bits() >> 8;
                self.sp = (self.sp & 0x00FF) | (u16::from(value) & bits) << 8;
                Ok(Step::Ran(cycles))
            }
            SREG => {
                self.io_written();
                let changed = (self.sreg ^ value) & flag::I != 0;
                self.sreg = value;
                // The Wait state is as good as the instruction that an
                // interrupt waits for after SEI.
                self.enabled = value & flag::I != 0;
                Ok(Step::Ran(cycles + Cycles::from(changed)))
            }
            _ => {
                if addr < IO_END {
                    self.io_written();
                } else if bus.is_nvm(addr) {
                    self.window_end();
                }
                self.memory_write(bus, addr, value, cycle, cycles)
            }
        }
    }

    #[inline(always)]
    fn memory_write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u16,
        value: u8,
        cycle: Cycles,
        cycles: Cycles,
    ) -> Outcome {
        match bus.write(addr, value)? {
            Answer::Now(()) => Ok(Step::Ran(cycles)),
            Answer::Io => self.wait(cycle, Access::Write(addr, value), Pending::Done(cycles)),
        }
    }

    fn wait(&mut self, cycle: Cycles, access: Access, pending: Pending) -> Outcome {
        self.pending = Some(pending);
        Ok(Step::Waiting { cycle, access })
    }

    /// The register of the core at `addr`, if there is one.
    fn own_read(&self, addr: u16) -> Option<u8> {
        Some(match addr {
            // DS40002204A section 8.7.1: CCP[0] or CCP[1] "will read as '1' as
            // long as the CCP feature is enabled".
            CCP if self.window.left == 0 => 0,
            CCP => 1 << u8::from(self.window.spm),
            SPL => self.sp as u8,
            SPH => (self.sp >> 8) as u8,
            SREG => self.sreg,
            _ => return None,
        })
    }

    /// The bits of SP that exist: those it takes to address SRAM. DS40002204A
    /// section 8.7.2.
    fn sp_bits(&self) -> u16 {
        self.config.ram_end.next_power_of_two().wrapping_sub(1) | self.config.ram_end
    }

    // ---- the stack ----

    /// Refuse an access to the stack from `first` to `last` outside SRAM,
    /// where SP "must be set to point above the SRAM start address"
    /// (DS40002204A section 8.5.4).
    fn stack_check(&self, first: u16, last: u16) -> Result<(), ComponentFault> {
        if first < self.config.ram_start || last > self.config.ram_end || last < first {
            return Err(ComponentFault::Unmodelled { what: "a stack outside SRAM" });
        }
        Ok(())
    }

    fn push<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), ComponentFault> {
        self.window.stored = true;
        match bus.write(self.sp, value)? {
            Answer::Now(()) => {}
            Answer::Io => unreachable!("SRAM takes writes at once"),
        }
        self.sp = self.sp.wrapping_sub(1);
        Ok(())
    }

    /// Push the program counter, the return address, low byte first.
    fn pc_push<B: Bus>(&mut self, bus: &mut B) -> Result<(), ComponentFault> {
        self.stack_check(self.sp.wrapping_sub(1), self.sp)?;
        let [low, high, ..] = self.pc.to_le_bytes();
        self.push(bus, low)?;
        self.push(bus, high)
    }

    /// Pop the return address that [`Cpu::pc_push`] pushed.
    fn pc_pop<B: Bus>(&mut self, bus: &mut B) -> Result<u32, ComponentFault> {
        self.stack_check(self.sp.wrapping_add(1), self.sp.wrapping_add(2))?;
        let mut pc = 0;
        for _ in 0..2 {
            self.sp += 1;
            let Answer::Now(byte) = bus.read(self.sp)? else {
                return Err(ComponentFault::Undefined {
                    what: "a return to an address from SRAM that nothing has written",
                });
            };
            pc = pc << 8 | u32::from(byte);
        }
        Ok(pc & self.config.pc_mask)
    }

    // ---- program memory and control flow ----

    /// The byte of program memory that Z points to, as LPM reads it.
    fn program_byte<B: Bus>(&mut self, bus: &mut B) -> Result<u8, ComponentFault> {
        self.window_end();
        bus.lpm(u32::from(self.reg16(Z)))
    }

    /// Fetch the second word of a two-word instruction.
    fn operand_fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u16, ComponentFault> {
        let word = bus.fetch(self.pc)?;
        self.pc = (self.pc + 1) & self.config.pc_mask;
        Ok(word)
    }

    /// Target of a relative jump, measured from the following instruction.
    fn relative(&self, offset: i32) -> u32 {
        self.pc.wrapping_add_signed(offset) & self.config.pc_mask
    }

    /// Skip the next instruction, of one or two words, if `skip`.
    #[inline(always)]
    fn skip_if<B: Bus>(&mut self, bus: &mut B, skip: bool) -> Outcome {
        if !skip {
            return Ok(Step::Ran(1));
        }
        let next = bus.fetch(self.pc)?;
        let words = if is_two_word(next) { 2 } else { 1 };
        self.pc = (self.pc + words) & self.config.pc_mask;
        Ok(Step::Ran(1 + words as Cycles))
    }
}
