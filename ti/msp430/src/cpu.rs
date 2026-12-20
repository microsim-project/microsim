//! The MSP430 CPU: its registers, the bus it runs on, and how it steps.
//!
//! This is the 16-bit CPU of SLAU144K chapter 3, as in the MSP430G2xx. The
//! extended CPUX is another core.
//!
//! # Cycles
//!
//! An instruction takes the cycles of MCLK that SLAU144K section 3.4.4
//! gives it: they depend on its format and its addressing modes, and not on
//! the operation. Jumps take 2 whether they are taken or not. A constant of
//! the constant generator counts as register mode: section 3.2.4 says it
//! needs "no code memory access", and that R3 gives #0 "with As=00", which
//! is register mode. The tables have no row for it.
//!
//! The core counts its time, [`Cpu::now`], in its own cycles, those of
//! MCLK. What MCLK runs from is the chip's.
//!
//! # Waiting for the bus mid-instruction
//!
//! A [`Bus`] can leave a data access to whoever runs the core, as for the
//! register of a peripheral that has to catch up first. The core then
//! returns [`Step::Waiting`] with the access and its cycle, and
//! [`Cpu::resume`] carries on with the answer. To carry on, the core
//! replays the instruction from its start, and the accesses before the one
//! that waited take what they came to the first time. Fetches have no side
//! effects, so a replay fetches again.
//!
//! SLAU144K does not say in which cycle of an instruction a read or a write
//! happens. The core puts reads in the first and writes in the last.
//!
//! # Reset
//!
//! A new core, or one after [`Cpu::reset`], loads the PC from the reset
//! vector at 0FFFEh in its first step, which takes 4 cycles. SR is 0. "If
//! the reset vectors content is 0FFFFh the device will be disabled", and
//! the core then reports [`Step::Disabled`] from every step. SLAU144K
//! section 2.1.2 and table 3-14.
//!
//! An instruction fetch from 0h to 01FFh, the peripherals' addresses,
//! causes a PUC, SLAU144K section 2.1, and so does one from an address
//! where the [`Bus`] has nothing to fetch. The core reports it with
//! [`Step::FetchReset`] and does nothing more: the chip resets.
//!
//! # Interrupts
//!
//! The chip gives the core its interrupt requests with
//! [`Cpu::set_requests`], as vectors: vector n is at 0FFC0h + 2n, and the
//! higher n is, the higher its priority. Non-maskable ones are taken
//! whatever GIE is, maskable ones only with GIE set. SLAU144K sections 2.2
//! and 2.2.4, table 2-1.
//!
//! Taking one takes 6 cycles: the PC and SR are pushed, SR is cleared but
//! for SCG0, and the PC is loaded from the vector. [`Step::Entered`] tells
//! the chip, which clears the flag of a single-source interrupt. SLAU144K
//! section 2.2.3.1 says "The SR is cleared", but section 2.3.1 says only
//! CPUOFF, SCG1 and OSCOFF are, along with GIE, which section 2.2.3.1 says
//! is cleared too. The core follows section 2.3.1, the more particular.
//!
//! "The instruction following the enable interrupt instruction (EINT) is
//! always executed, even if an interrupt service request is pending", and
//! DINT has to be followed by another instruction before interrupts are
//! surely off, SLAU144K sections 3.4.6.19 and 3.4.6.20. Both come out of
//! one rule, which the core follows: a maskable interrupt is taken after an
//! instruction if GIE was set as the instruction started. So after RETI
//! that sets GIE again, one instruction runs before the next interrupt.
//!
//! # Low-power modes
//!
//! With CPUOFF set in SR the CPU is off, and [`Cpu::sleeping`] says so. A
//! step then does nothing until there is an interrupt to take. The
//! interrupt clears CPUOFF, and RETI restores it, so the CPU goes back to
//! sleep unless the service routine changed the SR on the stack. SLAU144K
//! section 2.3. Which clocks SCG0, SCG1 and OSCOFF stop is the chip's.
//!
//! # What faults
//!
//! What SLAU144K calls unpredictable or leaves open faults:
//!
//! - RRA, RRC, SWPB and SXT on an immediate or a constant, which section
//!   3.4.4.2 says "results in an unpredictable program operation".
//! - A word access at an odd address: "When using word instructions, only even
//!   addresses may be used", section 1.4.5.
//! - SR, the PC or SP as a byte register. SR "can be used in the register mode
//!   only addressed with word instructions", section 3.2.3, and SP "is a
//!   word-aligned register", section 3.4.6.22.
//! - An instruction that sets the status bits with SR as its destination, which
//!   leaves open whether SR gets the result or the status bits.
//! - R3 as an indexed destination, which table 3-2 does not give.
//! - PUSH with an operand that SP addresses or is, which leaves open whether
//!   the operand is read before SP is decremented: section 3.4.6.35 gives the
//!   decrement first, and figure 3-5's PUSH SP does not say which value is
//!   pushed.
//!
//! DADD leaves V undefined, and its result for digits above 9, SLAU144K
//! section 3.4.6.16. The core faults on such a digit, and marks V
//! undefined: JGE, JL and reading SR then fault. BIC and BIS on SR, such as
//! SETC and CLRC, change only the bits they name, so they keep V undefined
//! unless they set or clear it. An interrupt pushes SR as it is, and RETI
//! makes V defined again.

// TODO: measure on an MSP430G2553 in which cycle of an instruction its reads
// and writes happen.
// TODO: check on an MSP430G2553 what PUSH SP pushes.

use microsim_core::ComponentFault;

use crate::decode::Width;
use crate::{Answer, Bus};

/// The bits of the status register SR, R2.
///
/// SLAU144K section 3.2.3, figure 3-6.
pub mod flag {
    /// Overflow.
    pub const V: u16 = 0x0100;
    /// System clock generator 1: turns off SMCLK.
    pub const SCG1: u16 = 0x0080;
    /// System clock generator 0: turns off the DCO's DC generator.
    pub const SCG0: u16 = 0x0040;
    /// Turns off LFXT1.
    pub const OSCOFF: u16 = 0x0020;
    /// Turns off the CPU.
    pub const CPUOFF: u16 = 0x0010;
    /// General interrupt enable.
    pub const GIE: u16 = 0x0008;
    /// Negative.
    pub const N: u16 = 0x0004;
    /// Zero.
    pub const Z: u16 = 0x0002;
    /// Carry.
    pub const C: u16 = 0x0001;
}

/// The bits of SR that hold anything. Bits 15 to 9 are reserved.
/// SLAU144K section 3.2.3, figure 3-6.
const SR_BITS: u16 = 0x01FF;

/// The program counter, R0.
pub(crate) const PC: u8 = 0;
/// The stack pointer, R1.
pub(crate) const SP: u8 = 1;
/// The status register and constant generator 1, R2.
pub(crate) const SR: u8 = 2;
/// Constant generator 2, R3.
pub(crate) const CG2: u8 = 3;

/// The address of the reset vector. SLAU144K section 2.1.2.
pub const RESET_VECTOR: u32 = 0xFFFE;

/// The address of the lowest vector, vector 0. SLAU144K table 2-1.
pub const VECTORS: u32 = 0xFFC0;

/// What the core faults with if the bus has no vectors.
const NO_VECTORS: ComponentFault = ComponentFault::BadProgramAddress { word_addr: VECTORS };

/// The interrupt requests, as the chip gives them to the core: bit n of a
/// mask asks for vector n.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// Taken only with GIE set.
    pub maskable: u32,
    /// Taken whatever GIE is.
    pub nonmaskable: u32,
}

/// The registers, as a debugger or a test sees them: R0 to R15.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registers {
    pub r: [u16; 16],
}

impl Registers {
    pub fn pc(&self) -> u16 {
        self.r[usize::from(PC)]
    }

    pub fn sp(&self) -> u16 {
        self.r[usize::from(SP)]
    }

    pub fn sr(&self) -> u16 {
        self.r[usize::from(SR)]
    }
}

/// A data access that the core leaves to whoever runs it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Read(u32, Width),
    Write(u32, Width, u16),
}

/// What a step of the core came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// The core loaded the PC from the reset vector, in this many cycles.
    Started(u32),
    /// The reset vector is 0FFFFh: the device is disabled.
    Disabled,
    /// An instruction took this many cycles.
    Ran(u32),
    /// The word at `pc` is not an instruction of the CPU. The core is as
    /// it was before it.
    Illegal { pc: u16, opcode: u16 },
    /// A word of the instruction at the PC would be fetched from the
    /// peripherals' addresses, 0h to 01FFh, or from where the bus has
    /// nothing, which causes a PUC. The core is as it was before it, and
    /// `pc` is the address of the word.
    FetchReset { pc: u16 },
    /// The step waits for `access`, at `cycle`. [`Cpu::resume`] carries on
    /// with its result.
    Waiting { cycle: u64, access: Access },
    /// The core took the interrupt of `vector`, in this many cycles, and is
    /// at the start of its service routine.
    Entered { vector: u32, cycles: u32 },
    /// The CPU is off, and there is no interrupt to wake it.
    Asleep,
}

/// Everything an instruction may change in the core, to go back to when
/// it waits.
#[derive(Clone, Copy, Debug)]
pub(crate) struct State {
    pub r: [u16; 16],
    /// Whether V holds a defined value: DADD leaves it undefined.
    pub v_known: bool,
    /// Whether GIE was set as the last instruction started: a maskable
    /// interrupt is taken after it only if so.
    pub gie_before: bool,
    /// The PC is still to be loaded from the reset vector.
    pub starting: bool,
    /// The reset vector was 0FFFFh.
    pub disabled: bool,
}

/// Why an instruction stopped before its end.
pub(crate) enum Stop {
    /// It waits for whoever runs the core to do this access.
    Io(Access),
    Fault(ComponentFault),
    /// The word is not an instruction.
    Illegal(u16),
    /// An instruction fetch from 0h to 01FFh, or from where the bus has
    /// nothing.
    FetchReset,
}

impl From<ComponentFault> for Stop {
    fn from(fault: ComponentFault) -> Stop {
        Stop::Fault(fault)
    }
}

/// The MSP430 CPU.
#[derive(Clone, Debug)]
pub struct Cpu {
    pub(crate) st: State,
    /// The state as the instruction in progress started.
    start: State,
    /// MCLK's cycles since power-on. Reset keeps counting.
    now: u64,
    /// The cycles of the instruction in progress, as far as it is known.
    pub(crate) cycles: u32,
    /// What each data access of the instruction in progress came to: the
    /// value read, or 0 for a write. A replay takes them from here.
    journal: Vec<u16>,
    /// The data access of the instruction in progress that is next.
    access: usize,
    /// A step waits for [`Cpu::resume`].
    waiting: bool,
    requests: Requests,
    /// The vector that the step in progress takes, instead of an
    /// instruction.
    entering: Option<u32>,
}

impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpu {
    /// A core as it comes out of reset, about to load the PC from the
    /// reset vector. Every register is 0: SLAU144K section 2.1.2 says SR
    /// is reset, and gives no value for the others.
    // TODO: check on an MSP430G2553 what R4 to R15 and SP hold after reset.
    pub fn new() -> Cpu {
        let st =
            State { r: [0; 16], v_known: true, gie_before: false, starting: true, disabled: false };
        Cpu {
            st,
            start: st,
            now: 0,
            cycles: 0,
            journal: Vec::new(),
            access: 0,
            waiting: false,
            requests: Requests::default(),
            entering: None,
        }
    }

    /// Reset the core. Time keeps counting. The requests go back to none,
    /// which the chip has to give again as its flags are. A step that waits
    /// for its access is abandoned, as when the access resets the chip.
    pub fn reset(&mut self) {
        *self = Cpu { now: self.now, ..Cpu::new() };
    }

    /// The registers. R3 reads as 0.
    pub fn registers(&self) -> Registers {
        Registers { r: self.st.r }
    }

    /// Set the registers, as if the core had started. For tests and
    /// debuggers. The PC and SP lose bit 0, SR its reserved bits, and R3
    /// stays 0.
    pub fn set_registers(&mut self, registers: Registers) {
        assert!(!self.waiting, "registers set in the middle of a step");
        let mut r = registers.r;
        r[usize::from(PC)] &= !1;
        r[usize::from(SP)] &= !1;
        r[usize::from(SR)] &= SR_BITS;
        r[usize::from(CG2)] = 0;
        let gie_before = r[usize::from(SR)] & flag::GIE != 0;
        self.st = State { r, v_known: true, gie_before, starting: false, disabled: false };
    }

    /// Set the interrupt requests, for the steps from now on.
    pub fn set_requests(&mut self, requests: Requests) {
        self.requests = requests;
    }

    /// Whether V in SR holds a defined value. DADD leaves it undefined, and
    /// [`Cpu::registers`] gives it as 0 then.
    pub fn v_defined(&self) -> bool {
        self.st.v_known
    }

    /// Whether the CPU is off, with CPUOFF set in SR.
    pub fn sleeping(&self) -> bool {
        self.sr() & flag::CPUOFF != 0
    }

    /// The vector whose interrupt the next step takes, if any.
    pub fn next_interrupt(&self) -> Option<u32> {
        if self.st.starting || self.st.disabled {
            return None;
        }
        // Asleep, no instruction is in progress, and GIE counts as it is.
        let gie = if self.sleeping() { self.sr() & flag::GIE != 0 } else { self.st.gie_before };
        let maskable = if gie { self.requests.maskable } else { 0 };
        let pending = self.requests.nonmaskable | maskable;
        (pending != 0).then(|| 31 - pending.leading_zeros())
    }

    /// MCLK's cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Let time pass to `cycle` while the core does nothing.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// Start, take an interrupt, or run one instruction, or, asleep or
    /// disabled, nothing.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        assert!(!self.waiting, "a step while another waits for its access");
        if self.st.disabled {
            return Ok(Step::Disabled);
        }
        if self.st.starting {
            return self.start(bus);
        }
        self.entering = self.next_interrupt();
        if self.sleeping() && self.entering.is_none() {
            return Ok(Step::Asleep);
        }
        self.journal.clear();
        self.start = self.st;
        self.run(bus)
    }

    /// Load the PC from the reset vector. SLAU144K section 2.1.2 and table
    /// 3-14.
    fn start<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        let vector = bus.fetch(RESET_VECTOR)?.ok_or(NO_VECTORS)?;
        if vector == 0xFFFF {
            self.st.disabled = true;
            return Ok(Step::Disabled);
        }
        self.st.starting = false;
        self.st.r[usize::from(PC)] = vector & !1;
        self.now += 4;
        Ok(Step::Started(4))
    }

    /// Carry on with the step that waits, now that its access came to
    /// `answer`: the value read, or anything for a write.
    pub fn resume<B: Bus>(
        &mut self,
        bus: &mut B,
        answer: Result<u16, ComponentFault>,
    ) -> Result<Step, ComponentFault> {
        assert!(self.waiting, "a resume without a step that waits");
        self.waiting = false;
        self.journal.push(answer?);
        self.run(bus)
    }

    /// Run the instruction in progress from its start, replaying what is
    /// in the journal.
    fn run<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        self.st = self.start;
        self.access = 0;
        self.cycles = 0;
        let pc = self.pc();
        let result = match self.entering {
            Some(vector) => self.enter(bus, vector),
            None => self.execute(bus),
        };
        match result {
            Ok(()) => {
                self.now += u64::from(self.cycles);
                Ok(match self.entering.take() {
                    Some(vector) => {
                        self.st.gie_before = false;
                        Step::Entered { vector, cycles: self.cycles }
                    }
                    None => {
                        self.st.gie_before = self.start.r[usize::from(SR)] & flag::GIE != 0;
                        Step::Ran(self.cycles)
                    }
                })
            }
            Err(Stop::Io(access)) => {
                let offset = match access {
                    Access::Read(..) => 0,
                    Access::Write(..) => self.cycles.saturating_sub(1),
                };
                self.st = self.start;
                self.waiting = true;
                Ok(Step::Waiting { cycle: self.now + u64::from(offset), access })
            }
            Err(Stop::Illegal(opcode)) => {
                self.st = self.start;
                Ok(Step::Illegal { pc, opcode })
            }
            Err(Stop::FetchReset) => {
                let pc = self.pc();
                self.st = self.start;
                Ok(Step::FetchReset { pc })
            }
            Err(Stop::Fault(fault)) => {
                self.st = self.start;
                self.entering = None;
                Err(fault)
            }
        }
    }

    /// Take the interrupt of `vector`: push the PC and SR, clear SR but for
    /// SCG0, and load the PC from the vector. SLAU144K sections 2.2.3.1 and
    /// 2.3.1, and table 3-14.
    fn enter<B: Bus>(&mut self, bus: &mut B, vector: u32) -> Result<(), Stop> {
        self.cycles = 6;
        let (pc, sr) = (self.pc(), self.sr());
        self.push(bus, pc)?;
        self.push(bus, sr)?;
        self.st.r[usize::from(SR)] = sr & flag::SCG0;
        self.st.v_known = true;
        let target = bus.fetch(VECTORS + 2 * vector)?.ok_or(NO_VECTORS)?;
        self.st.r[usize::from(PC)] = target & !1;
        Ok(())
    }

    // ---- registers ----

    pub(crate) fn pc(&self) -> u16 {
        self.st.r[usize::from(PC)]
    }

    pub(crate) fn sr(&self) -> u16 {
        self.st.r[usize::from(SR)]
    }

    pub(crate) fn has(&self, flag: u16) -> bool {
        self.sr() & flag != 0
    }

    /// Set or clear `bit` in SR.
    pub(crate) fn set_flag(&mut self, bit: u16, on: bool) {
        let sr = &mut self.st.r[usize::from(SR)];
        if on {
            *sr |= bit;
        } else {
            *sr &= !bit;
        }
        if bit & flag::V != 0 {
            self.st.v_known = true;
        }
    }

    /// V, or a fault when DADD left it undefined.
    pub(crate) fn v(&self) -> Result<bool, Stop> {
        if !self.st.v_known {
            return Err(Stop::Fault(ComponentFault::Undefined { what: "V after DADD" }));
        }
        Ok(self.has(flag::V))
    }

    /// Read register `reg` as an operand of `width`. R3 reads as 0, as it
    /// does in register mode. SLAU144K table 3-2.
    pub(crate) fn reg(&self, reg: u8, width: Width) -> Result<u16, Stop> {
        if reg == SR {
            if width == Width::Byte {
                return Err(self.unpredictable("SR as a byte register"));
            }
            if !self.st.v_known {
                return Err(Stop::Fault(ComponentFault::Undefined {
                    what: "SR, whose V is undefined after DADD",
                }));
            }
        }
        Ok(self.st.r[usize::from(reg)] & width.mask())
    }

    /// Write `value` to register `reg` as an operand of `width`. A byte
    /// clears the high byte, SLAU144K section 3.3.1. The PC and SP keep bit
    /// 0 clear, figures 3-2 and 3-3, and SR its reserved bits, figure 3-6.
    /// R3 takes nothing: the constant generators "act as source-only
    /// registers", section 3.2.4.
    pub(crate) fn set_reg(&mut self, reg: u8, width: Width, value: u16) -> Result<(), Stop> {
        if width == Width::Byte && matches!(reg, PC | SP | SR) {
            return Err(self.unpredictable(match reg {
                PC => "the PC as a byte register",
                SP => "SP as a byte register",
                _ => "SR as a byte register",
            }));
        }
        let value = value & width.mask();
        match reg {
            PC | SP => self.st.r[usize::from(reg)] = value & !1,
            SR => {
                self.st.r[usize::from(SR)] = value & SR_BITS;
                self.st.v_known = true;
            }
            CG2 => {}
            _ => self.st.r[usize::from(reg)] = value,
        }
        Ok(())
    }

    /// A fault for what SLAU144K leaves unpredictable, at the instruction
    /// in progress.
    pub(crate) fn unpredictable(&self, what: &'static str) -> Stop {
        Stop::Fault(ComponentFault::Unpredictable { pc: u32::from(self.start.r[0]), what })
    }

    // ---- bus accesses ----

    /// Fetch the word at the PC, and move the PC past it. A fetch from 0h
    /// to 01FFh causes a PUC, SLAU144K section 2.1, and so does one where
    /// the bus has nothing.
    pub(crate) fn fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u16, Stop> {
        let pc = self.pc();
        if pc < 0x0200 {
            return Err(Stop::FetchReset);
        }
        let word = bus.fetch(u32::from(pc))?.ok_or(Stop::FetchReset)?;
        self.st.r[usize::from(PC)] = pc.wrapping_add(2);
        Ok(word)
    }

    /// Read `width` at `addr`, or take it from the journal when a replay
    /// has it.
    pub(crate) fn read<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u16,
        width: Width,
    ) -> Result<u16, Stop> {
        self.aligned(addr, width)?;
        if let Some(&value) = self.journal.get(self.access) {
            self.access += 1;
            return Ok(value);
        }
        match bus.read(u32::from(addr), width)? {
            Answer::Now(value) => {
                let value = value & width.mask();
                self.journal.push(value);
                self.access += 1;
                Ok(value)
            }
            Answer::Io => Err(Stop::Io(Access::Read(u32::from(addr), width))),
        }
    }

    /// Write `value` of `width` to `addr`, unless a replay did so already.
    pub(crate) fn write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u16,
        width: Width,
        value: u16,
    ) -> Result<(), Stop> {
        self.aligned(addr, width)?;
        if self.access < self.journal.len() {
            self.access += 1;
            return Ok(());
        }
        let value = value & width.mask();
        match bus.write(u32::from(addr), width, value)? {
            Answer::Now(()) => {
                self.journal.push(0);
                self.access += 1;
                Ok(())
            }
            Answer::Io => Err(Stop::Io(Access::Write(u32::from(addr), width, value))),
        }
    }

    /// A word access must be at an even address. SLAU144K section 1.4.5.
    fn aligned(&self, addr: u16, width: Width) -> Result<(), Stop> {
        if width == Width::Word && addr & 1 != 0 {
            return Err(self.unpredictable("a word access at an odd address"));
        }
        Ok(())
    }

    /// Push a word: decrement SP by 2, then write at SP. SLAU144K section
    /// 3.2.2.
    pub(crate) fn push<B: Bus>(&mut self, bus: &mut B, value: u16) -> Result<(), Stop> {
        self.push_width(bus, Width::Word, value)
    }

    /// Push a byte or a word. SP goes down by 2 either way. SLAU144K
    /// section 3.4.6.35.
    pub(crate) fn push_width<B: Bus>(
        &mut self,
        bus: &mut B,
        width: Width,
        value: u16,
    ) -> Result<(), Stop> {
        let sp = self.st.r[usize::from(SP)].wrapping_sub(2);
        self.st.r[usize::from(SP)] = sp;
        self.write(bus, sp, width, value)
    }

    /// Pop a word: read at SP, then increment SP by 2. SLAU144K section
    /// 3.2.2.
    pub(crate) fn pop<B: Bus>(&mut self, bus: &mut B) -> Result<u16, Stop> {
        let sp = self.st.r[usize::from(SP)];
        let value = self.read(bus, sp, Width::Word)?;
        self.st.r[usize::from(SP)] = sp.wrapping_add(2);
        Ok(value)
    }
}
