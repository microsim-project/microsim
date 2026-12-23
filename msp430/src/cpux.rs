//! The MSP430X CPU, CPUX: the MSP430 CPU extended to 20-bit registers and
//! addresses, as in the MSP430FR2xx.
//!
//! This follows SLAU445I chapter 4, which describes the CPUXV2 of the
//! MSP430FR4xx and MSP430FR2xx, with SLAU144K chapter 4 as a second source.
//! SLAU144K's CPUX is that of the MSP430F2xx, which runs the same
//! instructions in other cycles: CALLA Rn takes 4 cycles there, table
//! 4-17, and 5 here. Where the documents differ in cycles, the core follows
//! SLAU445I and a comment names both.
//!
//! The core shares the arithmetic and logic of [`crate::cpu`]'s MSP430 CPU,
//! its [`Bus`], and the way it waits for the bus mid-instruction, and is a
//! type of its own.
//!
//! # Registers
//!
//! R0 to R15 are 20 bits wide. "Any byte-write to a CPU register clears
//! bits 19:8. Any word-write to a register clears bits 19:16", and an
//! address-word write sets all 20, SLAU445I section 4.3.5. SR is the
//! exception: it is used "in register mode addressed with word instructions"
//! only, section 4.3.3, and anything else faults.
//!
//! # Addressing
//!
//! An instruction of the MSP430 CPU, without an extension word, works with
//! 16-bit indexes, addresses and immediates. An index is added to a register
//! below 10000h in 16 bits, and to a register above in 20 bits, sign
//! extended: SLAU445I sections 4.4.2.1 and 4.4.2.2. The same goes for the PC
//! in symbolic mode, sections 4.4.3.1 and 4.4.3.2. @Rn and @Rn+ always use
//! the register's 20 bits, sections 4.4.5 and 4.4.6. An extension word gives
//! an index, address or immediate its bits 19 to 16, section 4.5.2.
//!
//! An address-word in memory is two words, the low one first, with bits 19
//! to 16 in the low bits of the second. SLAU445I figure 4-30. The core reads
//! and writes it as two word accesses, and writes the second word's bits 15
//! to 4 as 0.
//!
//! # Cycles
//!
//! The cycles are those of SLAU445I section 4.5: tables 4-8 to 4-10 for the
//! MSP430 instructions, table 4-17 for the extended single-operand ones,
//! table 4-18 for the extended double-operand ones and table 4-19 for the
//! address instructions. Jumps take 2. As in [`crate::cpu`], a constant of
//! the constant generator counts as register mode.
//!
//! # Reset and interrupts
//!
//! A reset loads the PC from the reset vector at 0FFFEh in 4 cycles, table
//! 4-8. SR is 0. Vector n is at 0FF80h + 2n, and 63 is reset's. The vectors
//! hold 16-bit addresses: "all interrupt handlers must start in the lower 64KB
//! memory", SLAU445I section 4.2.
//!
//! An interrupt takes 6 cycles. It pushes the PC's bits 15 to 0, then SR
//! with the PC's bits 19 to 16 in its bits 15 to 12, figure 4-2, and clears
//! SR but for SCG0, section 1.3.4.1. RETI restores both. Which interrupt
//! is taken, and when, is as for the MSP430 CPU, see [`crate::cpu`].
//!
//! "If the enable interrupt instruction (EINT) is immediately followed by a
//! disable interrupt instruction (DINT), a pending interrupt might not be
//! serviced. Further instructions after DINT might execute incorrectly",
//! and the same goes for any instruction that sets GIE followed by one that
//! clears it, SLAU445I section 1.3.4.1. The core faults on the second.
//!
//! An instruction fetch from where the [`Bus`] has nothing to fetch causes
//! a PUC, which the core reports with [`Step::FetchReset`]. On the
//! MSP430FR2xx that is the peripherals' addresses, SLAU445I section 1.2.
//! Which those are is the chip's.
//!
//! # What faults
//!
//! What SLAU445I calls unpredictable or leaves open faults, as for the
//! MSP430 CPU, see [`crate::cpu`]. Also:
//!
//! - SR as a byte or address-word register: "Do not write 20-bit values to the
//!   SR. Unpredictable operation can result", SLAU445I section 4.3.3.
//! - A word or address-word access at an odd address. SLAU445I does not say
//!   what one does.
//!
//! # Errata
//!
//! SLAZ664S gives the MSP430FR2433's CPU four advisories, which the core
//! models for every revision, as the erratum sheet has them on all:
//!
//! - CPU21, POPM of SR into a low-power mode while an interrupt is requested,
//!   which "may hang up" the device: the core faults.
//! - CPU22, an indirect source through the PC, @PC, after which the next
//!   instruction is not executed: the core faults, as where the PC goes is not
//!   given.
//! - CPU40, a jump followed by a word 0X40h or 0X50h, after which the PC is 2
//!   too far: the core faults, where the [`Bus`] can [`peek`](Bus::peek) at the
//!   word.
//! - CPU46, the read that POPM makes after its last increment of SP: the core
//!   makes it as a [`Bus::stray_read`], which sets VMAIFG in vacant memory.

// TODO: measure on an MSP430FR2433 in which cycle of an instruction its reads
// and writes happen, and whether an interrupt is taken within a repeat.

mod decode;
mod execute;
#[cfg(test)]
mod tests;

use microsim_core::ComponentFault;

use crate::alu::Size;
use crate::cpu::{Access, Requests, Stop, flag};
use crate::journal::Journal;
use crate::{Bus, Width};

/// The bits of SR that hold anything. Bits 15 to 9 are reserved. SLAU445I
/// figure 4-9.
const SR_BITS: u32 = 0x01FF;

/// The 20 bits of an address or a register.
pub const ADDRESS: u32 = 0xF_FFFF;

/// The program counter, R0.
pub(crate) const PC: u8 = 0;
/// The stack pointer, R1.
pub(crate) const SP: u8 = 1;
/// The status register and constant generator 1, R2.
pub(crate) const SR: u8 = 2;
/// Constant generator 2, R3.
pub(crate) const CG2: u8 = 3;

/// The address of the reset vector. SLAU445I section 1.3.4.
pub const RESET_VECTOR: u32 = 0xFFFE;

/// The address of the lowest vector, vector 0. "The interrupt vectors are
/// in the address range 0FFFFh to 0FF80h, for a maximum of 64 interrupt
/// sources", SLAU445I section 1.3.6. Vector 63 is reset's.
pub const VECTORS: u32 = 0xFF80;

/// What the core faults with if the bus has no reset vector.
const NO_VECTORS: ComponentFault = ComponentFault::BadProgramAddress { word_addr: RESET_VECTOR };

/// The registers, as a debugger or a test sees them: R0 to R15, 20 bits
/// each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registers {
    pub r: [u32; 16],
}

impl Registers {
    pub fn pc(&self) -> u32 {
        self.r[usize::from(PC)]
    }

    pub fn sp(&self) -> u32 {
        self.r[usize::from(SP)]
    }

    pub fn sr(&self) -> u16 {
        self.r[usize::from(SR)] as u16
    }
}

/// What a step of the core came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// The core loaded the PC from the reset vector, in this many cycles.
    Started(u32),
    /// An instruction took this many cycles.
    Ran(u32),
    /// The word at `pc` is not an instruction of CPUX. An extension word
    /// and the word after it that it does not extend are given as one, the
    /// extension word in the high half. The core is as it was before it.
    Illegal { pc: u32, opcode: u32 },
    /// A word of the instruction at the PC would be fetched from where the
    /// bus has nothing, which causes a PUC. The core is as it was before
    /// it, and `pc` is the address of the word.
    FetchReset { pc: u32 },
    /// The step waits for `access`, at `cycle`. [`Cpux::resume`] carries
    /// on with its result.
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
    pub r: [u32; 16],
    /// Whether V holds a defined value: DADD and RLAM leave it undefined.
    pub v_known: bool,
    /// Whether GIE was set as the last instruction started: a maskable
    /// interrupt is taken after it only if so.
    pub gie_before: bool,
    /// Whether the last instruction set GIE, so that the next must not
    /// clear it.
    pub gie_set: bool,
    /// The PC is still to be loaded from the reset vector.
    pub starting: bool,
    /// The last instruction was RETI.
    pub returned: bool,
}

/// The MSP430X CPU.
#[derive(Clone, Debug)]
pub struct Cpux {
    pub(crate) st: State,
    /// The state as the instruction in progress started.
    start: State,
    /// MCLK's cycles since power-on. Reset keeps counting.
    now: u64,
    /// The cycles of the instruction in progress, as far as it is known.
    pub(crate) cycles: u32,
    /// The data accesses of the instruction in progress, for a replay.
    journal: Journal,
    /// A step waits for [`Cpux::resume`].
    waiting: bool,
    requests: Requests,
    /// The vector that the step in progress takes, instead of an
    /// instruction.
    entering: Option<u32>,
}

impl Default for Cpux {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpux {
    /// A core as it comes out of reset, about to load the PC from the
    /// reset vector. Every register is 0: SR is reset, SLAU445I section
    /// 1.3.4.1, and SLAU445I gives no value for the others.
    // TODO: check on an MSP430FR2433 what R4 to R15 and SP hold after reset.
    pub fn new() -> Cpux {
        let st = State {
            r: [0; 16],
            v_known: true,
            gie_before: false,
            gie_set: false,
            starting: true,
            returned: false,
        };
        Cpux {
            st,
            start: st,
            now: 0,
            cycles: 0,
            journal: Journal::default(),
            waiting: false,
            requests: Requests::default(),
            entering: None,
        }
    }

    /// Reset the core. Time keeps counting. The requests go back to none,
    /// which the chip has to give again as its flags are. A step that waits
    /// for its access is abandoned, as when the access resets the chip.
    pub fn reset(&mut self) {
        *self = Cpux { now: self.now, ..Cpux::new() };
    }

    /// The registers. R3 reads as 0.
    pub fn registers(&self) -> Registers {
        Registers { r: self.st.r }
    }

    /// Set the registers, as if the core had started. For tests and
    /// debuggers. Each keeps 20 bits, the PC and SP lose bit 0, SR its
    /// reserved bits, and R3 stays 0.
    pub fn set_registers(&mut self, registers: Registers) {
        assert!(!self.waiting, "registers set in the middle of a step");
        let mut r = registers.r.map(|value| value & ADDRESS);
        r[usize::from(PC)] &= !1;
        r[usize::from(SP)] &= !1;
        r[usize::from(SR)] &= SR_BITS;
        r[usize::from(CG2)] = 0;
        let gie_before = r[usize::from(SR)] & u32::from(flag::GIE) != 0;
        self.st = State {
            r,
            v_known: true,
            gie_before,
            gie_set: false,
            starting: false,
            returned: false,
        };
    }

    /// Set the interrupt requests, for the steps from now on.
    pub fn set_requests(&mut self, requests: Requests) {
        self.requests = requests;
    }

    /// Whether V in SR holds a defined value. DADD and RLAM leave it
    /// undefined, and [`Cpux::registers`] gives it as 0 then.
    pub fn v_defined(&self) -> bool {
        self.st.v_known
    }

    /// Whether the last step ran RETI, which returns from an interrupt.
    pub fn returned(&self) -> bool {
        self.st.returned
    }

    /// Whether the CPU is off, with CPUOFF set in SR.
    pub fn sleeping(&self) -> bool {
        self.has(flag::CPUOFF)
    }

    /// The vector whose interrupt the next step takes, if any.
    pub fn next_interrupt(&self) -> Option<u32> {
        if self.st.starting {
            return None;
        }
        // Asleep, no instruction is in progress, and GIE counts as it is.
        let gie = if self.sleeping() { self.has(flag::GIE) } else { self.st.gie_before };
        let maskable = if gie { self.requests.maskable } else { 0 };
        let pending = self.requests.nonmaskable | maskable;
        (pending != 0).then(|| 63 - pending.leading_zeros())
    }

    /// MCLK's cycles since power-on.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// Let time pass to `cycle` while the core does nothing.
    pub fn skip_until(&mut self, cycle: u64) {
        self.now = self.now.max(cycle);
    }

    /// Start, take an interrupt, or run one instruction, or, asleep,
    /// nothing.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        assert!(!self.waiting, "a step while another waits for its access");
        if self.st.starting {
            return self.start(bus);
        }
        self.entering = self.next_interrupt();
        if self.sleeping() && self.entering.is_none() {
            return Ok(Step::Asleep);
        }
        self.journal.clear();
        self.st.returned = false;
        self.start = self.st;
        self.run(bus)
    }

    /// Load the PC from the reset vector. SLAU445I table 4-8.
    fn start<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        let vector = bus.fetch(RESET_VECTOR)?.ok_or(NO_VECTORS)?;
        self.st.starting = false;
        self.st.r[usize::from(PC)] = u32::from(vector & !1);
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
        self.journal.answer(answer?);
        self.run(bus)
    }

    /// Run the instruction in progress from its start, replaying what is
    /// in the journal.
    fn run<B: Bus>(&mut self, bus: &mut B) -> Result<Step, ComponentFault> {
        self.st = self.start;
        self.journal.rewind();
        self.cycles = 0;
        let pc = self.pc();
        let result = match self.entering {
            Some(vector) => self.enter(bus, vector),
            None => self.execute(bus).and_then(|()| self.gie_cleared_after_set()),
        };
        match result {
            Ok(()) => {
                self.now += u64::from(self.cycles);
                let gie_before = self.start.r[usize::from(SR)] & u32::from(flag::GIE) != 0;
                Ok(match self.entering.take() {
                    Some(vector) => {
                        self.st.gie_before = false;
                        self.st.gie_set = false;
                        Step::Entered { vector, cycles: self.cycles }
                    }
                    None => {
                        self.st.gie_set = !gie_before && self.has(flag::GIE);
                        self.st.gie_before = gie_before;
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

    /// Fault if the instruction cleared GIE right after one that set it.
    /// SLAU445I section 1.3.4.1.
    fn gie_cleared_after_set(&self) -> Result<(), Stop> {
        if self.start.gie_set && !self.has(flag::GIE) {
            return Err(self.unpredictable(
                "an instruction that clears GIE right after one that set it (SLAU445I section \
                 1.3.4.1)",
            ));
        }
        Ok(())
    }

    /// Take the interrupt of `vector`: push the PC's bits 15 to 0, then SR
    /// with the PC's bits 19 to 16, clear SR but for SCG0, and load the PC
    /// from the vector. SLAU445I sections 1.3.4.1 and 4.2, and table 4-8.
    fn enter<B: Bus>(&mut self, bus: &mut B, vector: u32) -> Result<(), Stop> {
        self.cycles = 6;
        let (pc, sr) = (self.pc(), self.st.r[usize::from(SR)]);
        self.push(bus, Size::Word, pc & 0xFFFF)?;
        self.push(bus, Size::Word, (pc >> 16) << 12 | sr)?;
        self.st.r[usize::from(SR)] = sr & u32::from(flag::SCG0);
        self.st.v_known = true;
        let at = VECTORS + 2 * vector;
        let target = bus.fetch(at)?.ok_or(NO_VECTORS)?;
        self.st.r[usize::from(PC)] = u32::from(target & !1);
        Ok(())
    }

    // ---- registers ----

    pub(crate) fn pc(&self) -> u32 {
        self.st.r[usize::from(PC)]
    }

    pub(crate) fn has(&self, flag: u16) -> bool {
        self.st.r[usize::from(SR)] & u32::from(flag) != 0
    }

    /// Set or clear `bit` in SR.
    pub(crate) fn set_flag(&mut self, bit: u16, on: bool) {
        let sr = &mut self.st.r[usize::from(SR)];
        if on {
            *sr |= u32::from(bit);
        } else {
            *sr &= !u32::from(bit);
        }
        if bit & flag::V != 0 {
            self.st.v_known = true;
        }
    }

    /// V, or a fault when an instruction left it undefined.
    pub(crate) fn v(&self) -> Result<bool, Stop> {
        if !self.st.v_known {
            return Err(Stop::Fault(ComponentFault::Undefined { what: "V after DADD or RLAM" }));
        }
        Ok(self.has(flag::V))
    }

    /// Read register `reg` as an operand of `size`. R3 reads as 0, as it
    /// does in register mode. SLAU445I table 4-2.
    pub(crate) fn reg(&self, reg: u8, size: Size) -> Result<u32, Stop> {
        if reg == SR {
            if size != Size::Word {
                return Err(self.unpredictable("SR as a byte or address-word register"));
            }
            if !self.st.v_known {
                return Err(Stop::Fault(ComponentFault::Undefined {
                    what: "SR, whose V is undefined after DADD or RLAM",
                }));
            }
        }
        Ok(self.st.r[usize::from(reg)] & size.mask())
    }

    /// Write `value` to register `reg` as an operand of `size`, which
    /// clears the bits above it. SLAU445I section 4.3.5. The PC and SP keep
    /// bit 0 clear, figures 4-3 and 4-5, and SR its reserved bits, figure
    /// 4-9. R3 takes nothing, section 4.3.4.
    pub(crate) fn set_reg(&mut self, reg: u8, size: Size, value: u32) -> Result<(), Stop> {
        let value = value & size.mask();
        match (reg, size) {
            (PC, Size::Byte) => return Err(self.unpredictable("the PC as a byte register")),
            (SP, Size::Byte) => return Err(self.unpredictable("SP as a byte register")),
            (SR, Size::Byte | Size::Address) => {
                return Err(self.unpredictable("SR as a byte or address-word register"));
            }
            (PC | SP, _) => self.st.r[usize::from(reg)] = value & !1,
            (SR, _) => {
                self.st.r[usize::from(SR)] = value & SR_BITS;
                self.st.v_known = true;
            }
            (CG2, _) => {}
            _ => self.st.r[usize::from(reg)] = value,
        }
        Ok(())
    }

    /// The PC of the instruction in progress.
    pub(crate) fn start_pc(&self) -> u32 {
        self.start.r[usize::from(PC)]
    }

    /// A fault for what SLAU445I leaves unpredictable, at the instruction
    /// in progress.
    pub(crate) fn unpredictable(&self, what: &'static str) -> Stop {
        Stop::Fault(ComponentFault::Unpredictable { pc: self.start_pc(), what })
    }

    // ---- bus accesses ----

    /// Fetch the word at the PC, and move the PC past it. A fetch where
    /// the bus has nothing causes a PUC.
    pub(crate) fn fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u16, Stop> {
        let pc = self.pc();
        let word = bus.fetch(pc)?.ok_or(Stop::FetchReset)?;
        self.st.r[usize::from(PC)] = (pc + 2) & ADDRESS;
        Ok(word)
    }

    /// Read `size` at `addr`: an address-word as two words, the low one
    /// first. SLAU445I figure 4-30.
    pub(crate) fn read<B: Bus>(&mut self, bus: &mut B, addr: u32, size: Size) -> Result<u32, Stop> {
        let addr = addr & ADDRESS;
        self.aligned(addr, size)?;
        Ok(match size {
            Size::Byte => u32::from(self.journal.read(bus, addr, Width::Byte)?),
            Size::Word => u32::from(self.journal.read(bus, addr, Width::Word)?),
            Size::Address => {
                let low = self.journal.read(bus, addr, Width::Word)?;
                let high = self.journal.read(bus, (addr + 2) & ADDRESS, Width::Word)?;
                u32::from(high & 0xF) << 16 | u32::from(low)
            }
        })
    }

    /// Write `value` of `size` to `addr`: an address-word as two words, the
    /// low one first, with bits 31 to 20 clear. SLAU445I figure 4-30.
    pub(crate) fn write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Result<(), Stop> {
        let addr = addr & ADDRESS;
        self.aligned(addr, size)?;
        match size {
            Size::Byte => self.journal.write(bus, addr, Width::Byte, value as u16),
            Size::Word => self.journal.write(bus, addr, Width::Word, value as u16),
            Size::Address => {
                self.journal.write(bus, addr, Width::Word, value as u16)?;
                let high = ((value >> 16) & 0xF) as u16;
                self.journal.write(bus, (addr + 2) & ADDRESS, Width::Word, high)
            }
        }
    }

    /// A word or address-word access must be at an even address: SLAU445I
    /// does not say what one at an odd address does.
    fn aligned(&self, addr: u32, size: Size) -> Result<(), Stop> {
        if size != Size::Byte && addr & 1 != 0 {
            return Err(Stop::Fault(ComponentFault::Undefined {
                what: "a word access at an odd address",
            }));
        }
        Ok(())
    }

    /// Push `size`: decrement SP by 2, then write at SP. SP goes down by 2
    /// for a byte too. An address-word is two words, the high one pushed
    /// first: "The MSBs are stored first (higher address)". SLAU445I
    /// sections 4.6.2.35, 4.6.3.19 and 4.6.3.21.
    pub(crate) fn push<B: Bus>(&mut self, bus: &mut B, size: Size, value: u32) -> Result<(), Stop> {
        if size == Size::Address {
            self.push(bus, Size::Word, value >> 16 & 0xF)?;
            return self.push(bus, Size::Word, value & 0xFFFF);
        }
        let sp = self.st.r[usize::from(SP)].wrapping_sub(2) & ADDRESS;
        self.st.r[usize::from(SP)] = sp;
        self.write(bus, sp, size, value)
    }

    /// Pop `size`: read at SP, then increment SP by 2, or by 4 for an
    /// address-word. SLAU445I sections 4.6.2.34 and 4.6.3.20.
    pub(crate) fn pop<B: Bus>(&mut self, bus: &mut B, size: Size) -> Result<u32, Stop> {
        let sp = self.st.r[usize::from(SP)];
        let value = self.read(bus, sp, size)?;
        let by = if size == Size::Address { 4 } else { 2 };
        self.st.r[usize::from(SP)] = (sp + by) & ADDRESS;
        Ok(value)
    }
}
