//! The STM8 core: its registers, the bus it runs on, and how it steps.
//!
//! # Cycles
//!
//! An instruction takes the cycles PM0044 rev 3 gives it in section 7.4,
//! and a jump one more when it is taken. Those are the cycles of the
//! convention of section 5.4, which counts one cycle for decoding and the
//! rest for executing. The pipeline adds stalls of its own: a fetch that
//! has to wait for the 32-bit prefetch buffer, as for an instruction that
//! crosses a 32-bit boundary or runs from RAM, and a decode that waits for
//! the execution of the instruction before it to free the data bus.
//! Section 5 gives examples of them but not their rules, so the core does
//! not count them.
//!
//! Those are cycles of fCPU, the CPU's clock, which is the chip's clock
//! divided by CLK_CKDIVR's CPUDIV, RM0016 rev 14 section 9.4. The chip
//! gives the core the divider with [`Cpu::divider_set`], and the core
//! counts its time, [`Cpu::now`], in the chip's cycles.
//!
//! DIV and DIVW take "2 to 17" cycles, which depend on the operands as
//! measured on an STM8S103F3.
//!
//! # Waiting for the bus mid-instruction
//!
//! A [`Bus`] can leave a data access to whoever runs the core, as for the
//! register of a peripheral that has to catch up first. The core then
//! returns [`Step::Waiting`] with the access and its cycle, and
//! [`Cpu::resume`] carries on with the answer.
//!
//! To carry on, the core replays: it goes back to the registers as they
//! were when the instruction started, and runs the instruction again from
//! its start. The accesses before the one that waited are not done again:
//! each takes what it came to the first time, which the core keeps for
//! the instruction in progress. Fetches have no side effects, so a replay
//! fetches again. Instructions are then plain code, and only the
//! instruction that waits pays for it.
//!
//! The decode stage reads data and the execution stage writes it, PM0044
//! rev 3, section 5.1. So a read happens in an instruction's first cycle
//! and a write in its last.
//!
//! An instruction that accesses a word in memory takes its low byte
//! first, at the higher address: LDW "reads the LS byte first", and writes
//! it first, RM0016 rev 14, sections 17.3.1 and 17.3.2. On an STM8S103F3
//! LDW X, LDW Y and CPW read the low byte first. That matters to the 16-bit
//! registers of a timer, which want the high byte first.
//!
//! # Reset and the vectors
//!
//! Reset goes to the reset vector at the start of the vector table,
//! 0x8000, RM0016 rev 14, section 6.1. Each vector is an INT instruction,
//! 0x82 and a 24-bit address, PM0044 rev 3, section 4.1. The core runs the
//! INT there, which takes 2 cycles: section 7.4 gives INT its cycles, and
//! says it is "used only in the interrupt vector table".
//!
//! # Illegal opcodes
//!
//! "Any illegal op-code read from the program space triggers a MCU reset",
//! PM0044 rev 3, section 4.1. The core reports one with
//! [`Step::Illegal`], and the chip resets.
//!
//! # Interrupts
//!
//! The chip gives the core its interrupt requests with
//! [`Cpu::requests_set`]: which IRQs are pending, and the software priority
//! of each from the ITC_SPRx registers. IRQ n has vector n + 2, and IRQ 0
//! is TLI. Between two instructions the core takes the pending interrupt
//! with the highest software priority, if that is higher than the level
//! in CC, and of those the one with the lowest IRQ number. TLI cannot be
//! masked. RM0016 rev 14, sections 6.2 and 6.2.1, and table 10.
//!
//! Taking one pushes PCL, PCH, PCE, Y, X, A and CC in 9 cycles, sets I1
//! and I0 to the interrupt's priority, or level 3 for TLI, and goes to the
//! vector. PM0044 rev 3, section 3.2, and RM0016 rev 14, section 6.2. The
//! INT at the vector then runs as an instruction. [`Step::Entered`] tells
//! the chip, for the peripherals that clear their request then.
//!
//! DIV and DIVW are interruptible, with a latency of 1 cycle, PM0044 rev
//! 3, section 7.4: the interrupt is taken, and the division runs again
//! after IRET. The core takes the interrupt after the division instead.
//! Its result is the same, and only the timing differs.
//!
//! # Wait and Halt
//!
//! WFI and HALT set level 0, save the context on the stack "in advance",
//! and stop the core, PM0044 rev 3, sections 3.2 and 7.4. The core is then
//! asleep, which [`Cpu::sleeping`] tells. While it is, a step does
//! nothing until there is an interrupt to take, and taking it pushes
//! nothing. What wakes the core from Halt, which stops the oscillator, is
//! the chip's: it gives the core only those requests while it halts.
//!
//! IRET from the interrupt that woke the core goes back to sleep without
//! popping the context when the AL bit of CFG_GCR is set, and returns
//! after the WFI or HALT when it is clear, RM0016 rev 14, sections 1.3.3
//! and 6.4. The chip gives the core AL with [`Cpu::al_set`]. Neither
//! document says what IRET does with AL set from any other interrupt, so
//! that is a fault.
//!
//! # Undefined registers
//!
//! After DIVW by zero, "the quotient and remainder values are
//! indeterminate", PM0044 rev 3, section 7.4. X and Y are then undefined
//! until the firmware loads them, and using one is a
//! [`ComponentFault::Undefined`].

// TODO: measure the pipeline's stalls on an STM8S, and count them.
// TODO: measure how many cycles waking from WFI and HALT takes.

use microsim_core::{ComponentFault, PeripheralFault};

use crate::decode::Index;
use crate::{Answer, Bus};

/// The bits of the condition code register CC.
///
/// PM0044 rev 3, section 3.2, figure 1.
pub mod flag {
    /// Overflow.
    pub const V: u8 = 0x80;
    /// Interrupt mask level 1.
    pub const I1: u8 = 0x20;
    /// Half carry.
    pub const H: u8 = 0x10;
    /// Interrupt mask level 0.
    pub const I0: u8 = 0x08;
    /// Negative.
    pub const N: u8 = 0x04;
    /// Zero.
    pub const Z: u8 = 0x02;
    /// Carry.
    pub const C: u8 = 0x01;
}

/// What differs between chips with an STM8 core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// SP after reset: the end of RAM, where the stack starts.
    ///
    /// DS7147 rev 10, section 6.2.3, table 10, gives 0x03FF for the
    /// STM8S003F3.
    pub sp_reset: u16,
    /// The address of the vector table, whose first vector is reset's.
    ///
    /// 0x8000 on the STM8, PM0044 rev 3, section 4.1.
    pub vectors: u32,
}

/// How the core sleeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sleep {
    /// After WFI: the CPU's clock stops, and the peripherals run on.
    Wait,
    /// After HALT: the oscillator stops too.
    Halt,
}

/// The interrupt requests, as the interrupt controller gives them to the
/// core.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requests {
    /// Bit n is IRQ n, whose vector is n + 2. IRQ 0 is TLI. Bits from 30
    /// up are ignored.
    pub pending: u32,
    /// ITC_SPR1 to ITC_SPR8: two bits for each IRQ, IRQ 0 in bits 1:0 of
    /// ITC_SPR1, with the meaning of I1 and I0 in CC. RM0016 rev 14,
    /// section 6.9.2.
    pub priorities: [u8; 8],
}

impl Default for Requests {
    /// None pending, and every priority at level 3, as ITC_SPRx are after
    /// reset. RM0016 rev 14, section 6.9.2.
    fn default() -> Requests {
        Requests { pending: 0, priorities: [0xFF; 8] }
    }
}

impl Requests {
    /// The I1 and I0 bits of the priority of `irq`.
    fn priority(&self, irq: u32) -> u8 {
        self.priorities[irq as usize / 4] >> (2 * (irq % 4)) & 0b11
    }
}

/// The IRQs there are: 0 to 29. RM0016 rev 14, table 10.
const IRQS: u32 = 30;

/// The software priority level, 0 to 3, of the I1 and I0 bits, I1 in bit
/// 1. RM0016 rev 14, table 8.
fn level(bits: u8) -> u8 {
    match bits & 0b11 {
        0b10 => 0,
        0b01 => 1,
        0b00 => 2,
        _ => 3,
    }
}

/// The I1 and I0 bits of level 0, the main program's.
pub(crate) const MAIN_LEVEL: u8 = 0b10;
/// The I1 and I0 bits of level 3, which masks every maskable interrupt.
pub(crate) const TOP_LEVEL: u8 = 0b11;

/// The registers, as a debugger or a test sees them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registers {
    pub a: u8,
    pub x: u16,
    pub y: u16,
    pub sp: u16,
    /// The program counter: 24 bits.
    pub pc: u32,
    pub cc: u8,
}

/// A data access that the core leaves to whoever runs it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Read(u32),
    Write(u32, u8),
}

/// What a step of the core came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// An instruction took this many cycles of the core's.
    Ran(u32),
    /// The instruction at `pc` has an illegal opcode: the opcode with its
    /// prefix, if any, in the byte above it. On hardware the MCU resets.
    /// The core is as it was before the instruction.
    Illegal { pc: u32, opcode: u32 },
    /// The step waits for `access`, at `cycle`. [`Cpu::resume`] carries on
    /// with its result.
    Waiting { cycle: u64, access: Access },
    /// The core took the interrupt of `irq`, in this many cycles of the
    /// core's, and is at its vector.
    Entered { irq: u32, cycles: u32 },
    /// The core sleeps, and there is no interrupt to wake it.
    Asleep,
}

/// Which bytes of X and Y hold a defined value, as bits.
pub(crate) mod known {
    pub const XH: u8 = 0x1;
    pub const XL: u8 = 0x2;
    pub const YH: u8 = 0x4;
    pub const YL: u8 = 0x8;
    pub const ALL: u8 = 0xF;
}

/// Everything an instruction may change in the core, to go back to when
/// it waits.
#[derive(Clone, Copy, Debug)]
pub(crate) struct State {
    pub a: u8,
    pub x: u16,
    pub y: u16,
    pub sp: u16,
    pub pc: u32,
    pub cc: u8,
    /// Which bytes of X and Y are defined: see [`known`].
    pub known: u8,
    /// How the core sleeps, if it does.
    pub sleep: Option<Sleep>,
    /// SP as the interrupt that woke the core started, and how it slept:
    /// the IRET of that interrupt sees SP there again.
    pub woken: Option<(u16, Sleep)>,
}

/// Why an instruction stopped before its end.
pub(crate) enum Stop {
    /// It waits for whoever runs the core to do this access.
    Io(Access),
    Fault(ComponentFault),
    /// The opcode, with its prefix in the byte above it, is illegal.
    Illegal(u32),
}

impl From<ComponentFault> for Stop {
    fn from(fault: ComponentFault) -> Stop {
        Stop::Fault(fault)
    }
}

/// The STM8 core.
#[derive(Clone, Debug)]
pub struct Cpu {
    pub(crate) st: State,
    /// The state as the instruction in progress started.
    start: State,
    config: Config,
    /// The chip's cycles since power-on. Reset keeps counting.
    now: u64,
    /// The chip's cycles in a cycle of the core's: fCPU's divider.
    divider: u64,
    /// The cycles of the instruction in progress, as far as it is known.
    pub(crate) cycles: u32,
    /// What each data access of the instruction in progress came to: the
    /// value read, or 0 for a write. A replay takes them from here.
    journal: Vec<u8>,
    /// The data access of the instruction in progress that is next.
    access: usize,
    /// A step waits for [`Cpu::resume`].
    waiting: bool,
    /// What the step waits for is a read whose value the instruction drops.
    unused: bool,
    requests: Requests,
    /// The AL bit of CFG_GCR.
    al: bool,
    /// The IRQ that the step in progress takes, instead of an instruction.
    entering: Option<u32>,
}

impl Cpu {
    /// A core as it comes out of reset, about to run the reset vector.
    ///
    /// A, X and Y are 0, SP is the end of RAM, and CC is 0x28: I1 and I0
    /// set, so that no maskable interrupt is taken. DS7147 rev 10, section
    /// 6.2.3, table 10, and RM0016 rev 14, section 6.2.2.
    pub fn new(config: Config) -> Cpu {
        let st = State {
            a: 0,
            x: 0,
            y: 0,
            sp: config.sp_reset,
            pc: config.vectors,
            cc: flag::I1 | flag::I0,
            known: known::ALL,
            sleep: None,
            woken: None,
        };
        Cpu {
            st,
            start: st,
            config,
            now: 0,
            divider: 1,
            cycles: 0,
            journal: Vec::new(),
            access: 0,
            waiting: false,
            unused: false,
            requests: Requests::default(),
            al: false,
            entering: None,
        }
    }

    /// Reset the core. Time keeps counting. The requests and AL go back to
    /// none and 0, which the chip has to give again as its registers are. A
    /// step that waits for its access is abandoned, as one is whose write
    /// resets the chip.
    pub fn reset(&mut self) {
        *self = Cpu { now: self.now, divider: self.divider, ..Cpu::new(self.config) };
    }

    /// The registers. Undefined ones read as whatever they hold.
    pub fn registers(&self) -> Registers {
        let st = &self.st;
        Registers { a: st.a, x: st.x, y: st.y, sp: st.sp, pc: st.pc, cc: st.cc }
    }

    /// Set the registers, all of them defined. For tests and debuggers.
    pub fn registers_set(&mut self, registers: Registers) {
        assert!(!self.waiting, "registers set in the middle of a step");
        let Registers { a, x, y, sp, pc, cc } = registers;
        let pc = pc & 0xFF_FFFF;
        self.st = State { a, x, y, sp, pc, cc, known: known::ALL, sleep: None, woken: None };
    }

    /// Set the interrupt requests, for the steps from now on.
    pub fn requests_set(&mut self, requests: Requests) {
        self.requests = requests;
    }

    /// Set the AL bit of CFG_GCR, the activation level, for the steps from
    /// now on. RM0016 rev 14, section 1.3.3.
    pub fn al_set(&mut self, al: bool) {
        self.al = al;
    }

    /// How the core sleeps, if it does.
    pub fn sleeping(&self) -> Option<Sleep> {
        self.st.sleep
    }

    /// The IRQ whose interrupt the next step takes, if any.
    pub fn next_interrupt(&self) -> Option<u32> {
        let pending = self.requests.pending & ((1 << IRQS) - 1);
        // TLI cannot be masked. RM0016 rev 14, section 6.2.2.
        if pending & 1 != 0 {
            return Some(0);
        }
        let mut best = None;
        let mut above = level(self.level_bits());
        for irq in (1..IRQS).filter(|irq| pending & 1 << irq != 0) {
            let level = level(self.requests.priority(irq));
            if level > above {
                best = Some(irq);
                above = level;
            }
        }
        best
    }

    /// The IRQ that the step in progress takes, if it takes one.
    pub(crate) fn entering(&self) -> Option<u32> {
        self.entering
    }

    /// The AL bit of CFG_GCR.
    pub(crate) fn al(&self) -> bool {
        self.al
    }

    /// The I1 and I0 bits of CC, I1 in bit 1.
    fn level_bits(&self) -> u8 {
        u8::from(self.has(flag::I1)) << 1 | u8::from(self.has(flag::I0))
    }

    /// Set I1 and I0 from `bits`, I1 in bit 1.
    pub(crate) fn level_set(&mut self, bits: u8) {
        self.flag_set(flag::I1, bits & 0b10 != 0);
        self.flag_set(flag::I0, bits & 0b01 != 0);
    }

    /// The I1 and I0 bits of the priority of `irq`: level 3 for TLI.
    pub(crate) fn priority(&self, irq: u32) -> u8 {
        if irq == 0 { TOP_LEVEL } else { self.requests.priority(irq) }
    }

    /// The chip's cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Run each cycle of the core in `divider` cycles of the chip, from the
    /// next step on.
    pub fn divider_set(&mut self, divider: u64) {
        assert!(!self.waiting, "a change of fCPU in the middle of a step");
        assert!(divider > 0, "fCPU's divider is at least 1");
        self.divider = divider;
    }

    /// The chip's cycles in a cycle of the core's.
    pub fn divider(&self) -> u64 {
        self.divider
    }

    /// Let time pass to `cycle` while the core does nothing.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// The state as the instruction in progress started.
    pub(crate) fn start_state(&self) -> &State {
        &self.start
    }

    /// Take an interrupt, or run one instruction, or, asleep, nothing.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        assert!(!self.waiting, "a step while another waits for its access");
        self.entering = self.next_interrupt();
        if self.st.sleep.is_some() && self.entering.is_none() {
            return Ok(Step::Asleep);
        }
        self.journal.clear();
        self.start = self.st;
        self.run(bus)
    }

    /// Carry on with the step that waits, now that its access came to
    /// `answer`: the value read, or anything for a write.
    pub fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u8, ComponentFault>,
    ) -> Result<Step, ComponentFault> {
        assert!(self.waiting, "a resume without a step that waits");
        self.waiting = false;
        let undefined = |fault: &ComponentFault| {
            matches!(
                fault,
                ComponentFault::Undefined { .. }
                    | ComponentFault::Peripheral { fault: PeripheralFault::Undefined { .. }, .. }
            )
        };
        self.journal.push(match answer {
            // Nothing uses the value, so it may be undefined.
            Err(fault) if self.unused && undefined(&fault) => 0,
            answer => answer?,
        });
        self.run(bus)
    }

    /// Run the instruction in progress from its start, replaying what is
    /// in the journal.
    fn run<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        self.st = self.start;
        self.unused = false;
        self.access = 0;
        self.cycles = 0;
        let pc = self.st.pc;
        match self.execute(bus) {
            Ok(()) => {
                self.now += u64::from(self.cycles) * self.divider;
                Ok(match self.entering.take() {
                    Some(irq) => Step::Entered { irq, cycles: self.cycles },
                    None => Step::Ran(self.cycles),
                })
            }
            Err(Stop::Io(access)) => {
                // A read is in the decode stage, the first cycle, and a
                // write in the execution stage, the last.
                let offset = match access {
                    Access::Read(_) => 0,
                    Access::Write(..) => self.cycles.saturating_sub(1),
                };
                self.st = self.start;
                self.waiting = true;
                let cycle = self.now + u64::from(offset) * self.divider;
                Ok(Step::Waiting { cycle, access })
            }
            Err(Stop::Illegal(opcode)) => {
                self.st = self.start;
                Ok(Step::Illegal { pc, opcode })
            }
            Err(Stop::Fault(fault)) => {
                self.st = self.start;
                self.entering = None;
                Err(fault)
            }
        }
    }

    /// The address of vector `n`: 0 for reset, 1 for TRAP, 2 for TLI, and
    /// from 3 the maskable interrupts. PM0044 rev 3, section 4.1, and
    /// RM0016 rev 14, table 10.
    pub(crate) fn vector(&self, n: u32) -> u32 {
        self.config.vectors + 4 * n
    }

    // ---- data accesses ----

    /// Read the byte at `addr` on the data bus, or take it from the
    /// journal when a replay has it.
    pub(crate) fn read<B: Bus>(&mut self, bus: &mut B, addr: u32) -> Result<u8, Stop> {
        let addr = addr & 0xFF_FFFF;
        if let Some(&value) = self.journal.get(self.access) {
            self.access += 1;
            return Ok(value);
        }
        match bus.read(addr)? {
            Answer::Now(value) => {
                self.journal.push(value);
                self.access += 1;
                Ok(value)
            }
            Answer::Io => Err(Stop::Io(Access::Read(addr))),
        }
    }

    /// Read the byte at `addr` on the data bus and drop it. It may be
    /// undefined.
    pub(crate) fn read_unused<B: Bus>(&mut self, bus: &mut B, addr: u32) -> Result<(), Stop> {
        let addr = addr & 0xFF_FFFF;
        if self.access == self.journal.len() {
            match bus.read_unused(addr)? {
                Answer::Now(value) => self.journal.push(value),
                Answer::Io => {
                    self.unused = true;
                    return Err(Stop::Io(Access::Read(addr)));
                }
            }
        }
        self.access += 1;
        Ok(())
    }

    /// Write `value` to `addr` on the data bus, unless a replay did so
    /// already.
    pub(crate) fn write<B: Bus>(&mut self, bus: &mut B, addr: u32, value: u8) -> Result<(), Stop> {
        let addr = addr & 0xFF_FFFF;
        if self.access < self.journal.len() {
            self.access += 1;
            return Ok(());
        }
        match bus.write(addr, value)? {
            Answer::Now(()) => {
                self.journal.push(0);
                self.access += 1;
                Ok(())
            }
            Answer::Io => Err(Stop::Io(Access::Write(addr, value))),
        }
    }

    /// Read a word at `addr` and the address after it, the least
    /// significant byte, at `addr + 1`, first. RM0016 rev 14, section
    /// 17.3.1, and measured on an STM8S103F3.
    pub(crate) fn word_read<B: Bus>(&mut self, bus: &mut B, addr: u32) -> Result<u16, Stop> {
        let low = self.read(bus, addr + 1)?;
        let high = self.read(bus, addr)?;
        Ok(u16::from_be_bytes([high, low]))
    }

    /// Write a word to `addr` and the address after it, the least
    /// significant byte, at `addr + 1`, first. RM0016 rev 14, sections
    /// 17.3.2 and 17.5.1.
    pub(crate) fn word_write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        value: u16,
    ) -> Result<(), Stop> {
        let [high, low] = value.to_be_bytes();
        self.write(bus, addr + 1, low)?;
        self.write(bus, addr, high)
    }

    /// Fetch the byte at the PC, and move the PC past it.
    pub(crate) fn fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u8, Stop> {
        let value = bus.fetch(self.st.pc)?;
        self.st.pc = (self.st.pc + 1) & 0xFF_FFFF;
        Ok(value)
    }

    /// Fetch a word at the PC, the most significant byte first.
    pub(crate) fn word_fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u16, Stop> {
        let high = self.fetch(bus)?;
        let low = self.fetch(bus)?;
        Ok(u16::from_be_bytes([high, low]))
    }

    /// Fetch a 24-bit address at the PC, the most significant byte first.
    pub(crate) fn fetch_ext<B: Bus>(&mut self, bus: &mut B) -> Result<u32, Stop> {
        let ext = self.fetch(bus)?;
        let word = self.word_fetch(bus)?;
        Ok(u32::from(ext) << 16 | u32::from(word))
    }

    // ---- the stack ----

    /// Push a byte: write it at SP, then decrement SP. PM0044 rev 3,
    /// section 7.4, PUSH.
    pub(crate) fn push<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), Stop> {
        self.write(bus, u32::from(self.st.sp), value)?;
        self.st.sp = self.st.sp.wrapping_sub(1);
        Ok(())
    }

    /// Pop a byte: increment SP, then read at it. PM0044 rev 3, section
    /// 7.4, POP.
    pub(crate) fn pop<B: Bus>(&mut self, bus: &mut B) -> Result<u8, Stop> {
        self.st.sp = self.st.sp.wrapping_add(1);
        self.read(bus, u32::from(self.st.sp))
    }

    /// Push a word, the least significant byte first, so that it is in
    /// memory with the most significant byte first. PM0044 rev 3, section
    /// 7.4, PUSHW.
    pub(crate) fn word_push<B: Bus>(&mut self, bus: &mut B, value: u16) -> Result<(), Stop> {
        let [high, low] = value.to_be_bytes();
        self.push(bus, low)?;
        self.push(bus, high)
    }

    /// Pop a word, the most significant byte first. PM0044 rev 3, section
    /// 7.4, POPW.
    pub(crate) fn word_pop<B: Bus>(&mut self, bus: &mut B) -> Result<u16, Stop> {
        let high = self.pop(bus)?;
        let low = self.pop(bus)?;
        Ok(u16::from_be_bytes([high, low]))
    }

    // ---- registers ----

    fn defined(&self, bits: u8, what: &'static str) -> Result<(), Stop> {
        if self.st.known & bits != bits {
            return Err(Stop::Fault(ComponentFault::Undefined { what }));
        }
        Ok(())
    }

    /// X or Y.
    pub(crate) fn index(&self, index: Index) -> Result<u16, Stop> {
        match index {
            Index::X => {
                self.defined(known::XH | known::XL, "X after DIVW by zero")?;
                Ok(self.st.x)
            }
            Index::Y => {
                self.defined(known::YH | known::YL, "Y after DIVW by zero")?;
                Ok(self.st.y)
            }
        }
    }

    /// Set X or Y.
    pub(crate) fn index_set(&mut self, index: Index, value: u16) {
        match index {
            Index::X => {
                self.st.x = value;
                self.st.known |= known::XH | known::XL;
            }
            Index::Y => {
                self.st.y = value;
                self.st.known |= known::YH | known::YL;
            }
        }
    }

    /// Mark X and Y undefined.
    pub(crate) fn forget_indexes(&mut self) {
        self.st.known = 0;
    }

    /// Whether `known` bits are all defined, or a fault naming `what`.
    pub(crate) fn check_known(&self, bits: u8, what: &'static str) -> Result<(), Stop> {
        self.defined(bits, what)
    }

    /// Mark the bytes in `bits` defined.
    pub(crate) fn learn(&mut self, bits: u8) {
        self.st.known |= bits;
    }

    pub(crate) fn has(&self, flag: u8) -> bool {
        self.st.cc & flag != 0
    }

    /// Set or clear `flag` in CC.
    pub(crate) fn flag_set(&mut self, flag: u8, on: bool) {
        if on {
            self.st.cc |= flag;
        } else {
            self.st.cc &= !flag;
        }
    }

    /// Set CC as a whole, as POP CC and IRET do.
    pub(crate) fn cc_set(&mut self, cc: u8) {
        self.st.cc = cc;
    }
}
