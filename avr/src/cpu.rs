//! The AVR CPU cores of the ATmega and ATtiny chips: [`Cpu`], with the classic
//! instruction set, AVRe or AVRe+, and `ReducedCpu`, with the reduced one,
//! AVRrc.
//!
//! They are an [`AvrCpu`] each, which has what the cores share, with an
//! [`InstructionSet`] of its own.

use std::marker::PhantomData;

use microsim_core::FindingKind;

use super::Bus;
use super::chip::Replay;
use crate::alu::Alu;
pub use crate::alu::{Cycles, flag};
use crate::sleep::Asleep;

mod classic;
#[cfg(feature = "rc")]
pub mod reduced;

pub use classic::Classic;
#[cfg(feature = "rc")]
pub use reduced::Reduced;

/// Data-space addresses of the registers that live inside a [`Classic`] core.
pub const SPL: u16 = 0x5D;
pub const SPH: u16 = 0x5E;
pub const SREG: u16 = 0x5F;
/// EIND, on the chips that have it. DS40002211A section 7.6.2.
pub const EIND: u16 = 0x5C;
/// RAMPZ, on the chips that have it. DS40002211A section 7.6.1.
pub const RAMPZ: u16 = 0x5B;

const RETI: u16 = 0x9518;

#[cfg(test)]
mod tests;

/// Per-chip parameters of the core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Mask applied to the program counter (flash size in words, minus one).
    pub pc_mask: u32,
    /// Value of the stack pointer after reset.
    pub sp_reset: u16,
    /// Whether the chip has SPH. Without it the stack pointer is SPL alone, and
    /// an access to SPH is one to a register that the chip does not have.
    pub sph: bool,
    /// The first address of SRAM. A stack below it is a finding.
    pub ram_start: u16,
    /// The word address the program starts from after reset.
    pub reset_vector: u32,
    /// Calls, returns and interrupts move the program counter as three
    /// bytes, not two.
    pub three_byte_pc: bool,
    /// The bits of EIND that exist, or 0 where the chip has no EIND, nor
    /// EICALL and EIJMP.
    pub eind_mask: u8,
    /// The bits of RAMPZ that exist, or 0 where the chip has no RAMPZ, nor
    /// ELPM.
    pub rampz_mask: u8,
    /// Whether the core has the multiply instructions, as AVRe+ does and AVRe
    /// does not. Without them their encodings are not instructions.
    pub multiply: bool,
    /// Whether the core has JMP and CALL. Without them their encodings are not
    /// instructions.
    pub long_jumps: bool,
}

/// The core of the ATmega and ATtiny chips with the classic instruction set.
pub type Cpu = AvrCpu<Classic>;

/// The core of the ATtiny4, 5, 9 and 10, with the reduced instruction set.
#[cfg(feature = "rc")]
pub type ReducedCpu = AvrCpu<Reduced>;

/// What a core does that not every [`AvrCpu`] does alike.
///
/// Only the instruction sets of this crate implement it.
pub trait InstructionSet: sealed::Sealed + Sized + Send + 'static {
    /// The names that chip descriptions have for the set, those of DS40002198B
    /// table 5-1.
    const NAMES: &'static [&'static str];

    /// Execute the instruction `op`, from the word address `at`, with the
    /// program counter after it. Returns the cycles it takes.
    fn execute<B: Bus>(
        cpu: &mut AvrCpu<Self>,
        bus: &mut B,
        op: u16,
        at: u32,
    ) -> Result<Cycles, B::Error>;

    /// Read data memory as IN does, which is not an access through the data
    /// space: [`Bus::data_space`]. The registers that live inside the core are
    /// in it.
    fn io_read<B: Bus>(cpu: &mut AvrCpu<Self>, bus: &mut B, addr: u16) -> Result<u8, B::Error>;

    /// Write data memory as OUT does: [`InstructionSet::io_read`].
    fn io_write<B: Bus>(
        cpu: &mut AvrCpu<Self>,
        bus: &mut B,
        addr: u16,
        value: u8,
    ) -> Result<(), B::Error>;
}

mod sealed {
    pub trait Sealed {}
}

/// An AVR core that runs the instruction set `S`.
#[derive(Clone, Debug)]
pub struct AvrCpu<S> {
    /// General-purpose registers r0..r31.
    pub r: [u8; 32],
    pub sreg: u8,
    pub sp: u16,
    /// Program counter, as a word address.
    pub pc: u32,
    /// The bits of the program counter above Z that EICALL and EIJMP jump
    /// to. Always 0 on a chip without EIND.
    pub eind: u8,
    /// The bits of a program memory address above Z that ELPM reads. Always
    /// 0 on a chip without RAMPZ.
    pub rampz: u8,
    /// Set by SLEEP. The chip decides what wakes the CPU.
    pub sleeping: bool,
    /// The cycles of the wake-up that have passed before the CPU takes the
    /// interrupt that woke it, while `sleeping`.
    pub(crate) woken_for: u64,
    /// Clock cycles since power-on, counted by the chip that runs the core.
    /// Reset keeps it: time does not go back. It counts on through the sleep
    /// modes that stop the clock.
    pub cycles: u64,
    /// The instruction just executed enabled interrupts or was RETI. The
    /// datasheet guarantees one more instruction runs before any interrupt.
    irq_delay: bool,
    /// Which cycle of the current instruction its data accesses fall in.
    access_cycle: Cycles,
    config: Config,
    /// The instruction, or interrupt entry, that waits for the chip.
    pub(crate) waiting: Option<Replay>,
    /// Where the CPU stands in a sleep mode other than idle, while
    /// `sleeping`.
    pub(crate) asleep: Option<Asleep>,
    set: PhantomData<S>,
}

/// What an instruction may change in the core. The rest is fixed, or set
/// again by each instruction before it is used.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Snapshot {
    r: [u8; 32],
    sreg: u8,
    sp: u16,
    pc: u32,
    eind: u8,
    rampz: u8,
    sleeping: bool,
    woken_for: u64,
    cycles: u64,
    irq_delay: bool,
}

impl<S: InstructionSet> AvrCpu<S> {
    pub fn new(config: Config) -> Self {
        AvrCpu {
            r: [0; 32],
            sreg: 0,
            sp: config.sp_reset,
            pc: config.reset_vector,
            eind: 0,
            rampz: 0,
            sleeping: false,
            woken_for: 0,
            cycles: 0,
            irq_delay: false,
            access_cycle: 1,
            config,
            waiting: None,
            asleep: None,
            set: PhantomData,
        }
    }

    /// Reset the core: it starts again from the reset vector, and r0 to r31
    /// keep what they hold.
    ///
    /// DS40002061B section 11.1 sets the I/O registers to their initial values
    /// during reset, and says nothing of r0 to r31. Microchip's simulator core
    /// keeps them.
    pub fn reset(&mut self) {
        *self = AvrCpu { cycles: self.cycles, r: self.r, ..AvrCpu::new(self.config) };
    }

    /// Start as at power-on, with r0 to r31 as a new core has them. The cycles
    /// go on counting.
    pub fn power_on(&mut self) {
        *self = AvrCpu { cycles: self.cycles, ..AvrCpu::new(self.config) };
    }

    /// Start from the word address `address`, not the reset vector, as the
    /// chip comes out of reset.
    pub fn start_from(&mut self, address: u32) {
        self.pc = address & self.config.pc_mask;
    }

    /// What an instruction may change, as it is now.
    pub(crate) fn snapshot(&self) -> Snapshot {
        // Every field is named, so that a new one has to be placed.
        let AvrCpu {
            r,
            sreg,
            sp,
            pc,
            eind,
            rampz,
            sleeping,
            woken_for,
            cycles,
            irq_delay,
            access_cycle: _,
            config: _,
            waiting: _,
            asleep: _,
            set: _,
        } = self;
        Snapshot {
            r: *r,
            sreg: *sreg,
            sp: *sp,
            pc: *pc,
            eind: *eind,
            rampz: *rampz,
            sleeping: *sleeping,
            woken_for: *woken_for,
            cycles: *cycles,
            irq_delay: *irq_delay,
        }
    }

    /// Go back to a snapshot.
    pub(crate) fn restore(&mut self, snapshot: Snapshot) {
        let Snapshot { r, sreg, sp, pc, eind, rampz, sleeping, woken_for, cycles, irq_delay } =
            snapshot;
        (self.r, self.sreg, self.sp, self.pc) = (r, sreg, sp, pc);
        (self.eind, self.rampz) = (eind, rampz);
        (self.sleeping, self.woken_for) = (sleeping, woken_for);
        (self.cycles, self.irq_delay) = (cycles, irq_delay);
    }

    pub fn flag(&self, mask: u8) -> bool {
        self.sreg & mask != 0
    }

    /// Execute one instruction and return how many cycles it took.
    ///
    /// On a fault the program counter is left pointing at the faulting
    /// instruction. Other state may be partly updated.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Cycles, B::Error> {
        let at = self.pc;
        let op = bus.fetch(at)?;
        self.pc = (at + 1) & self.config.pc_mask;
        // Loads and stores take two cycles and touch memory in the second.
        // The one-cycle I/O instructions override this.
        self.access_cycle = 1;
        let interrupts_were_enabled = self.flag(flag::I);
        let result = S::execute(self, bus, op, at);
        if result.is_err() {
            self.pc = at;
        }
        self.irq_delay = (self.flag(flag::I) && !interrupts_were_enabled) || op == RETI;
        result
    }

    /// Whether an interrupt may be taken before the next instruction.
    pub fn can_interrupt(&self) -> bool {
        self.flag(flag::I) && !self.irq_delay
    }

    /// Enter an interrupt handler: push the return address, disable
    /// interrupts and jump to the vector. Returns the cycles taken.
    ///
    /// DS40002061B section 7.7.1: four cycles with a two-byte program
    /// counter. DS40002211A section 7.8.1: five with a three-byte one.
    pub fn interrupt<B: Bus>(&mut self, bus: &mut B, vector_addr: u32) -> Result<Cycles, B::Error> {
        self.access_cycle = 1;
        self.pc_push(bus)?;
        self.sreg &= !flag::I;
        self.pc = vector_addr & self.config.pc_mask;
        (self.sleeping, self.asleep) = (false, None);
        Ok(self.interrupt_cycles())
    }

    /// The cycles an interrupt's response takes. The same again pass when
    /// it wakes the CPU from sleep: four in DS40002061B section 7.7.1, five
    /// in DS40002211A section 7.8.1.
    pub fn interrupt_cycles(&self) -> Cycles {
        self.with_pc_bytes(4)
    }

    /// The cycles of an instruction that moves the program counter to or
    /// from the stack, which take one more with a three-byte program
    /// counter. DS40002198B gives both, in its 16-bit and 22-bit PC columns.
    fn with_pc_bytes(&self, cycles: Cycles) -> Cycles {
        if self.config.three_byte_pc { cycles + 1 } else { cycles }
    }

    #[inline(always)]
    fn alu(&mut self) -> Alu<'_> {
        Alu { r: &mut self.r, sreg: &mut self.sreg }
    }

    // ---- registers and memory ----

    pub fn reg16(&self, low: usize) -> u16 {
        u16::from_le_bytes([self.r[low], self.r[low + 1]])
    }

    pub fn reg16_set(&mut self, low: usize, value: u16) {
        [self.r[low], self.r[low + 1]] = value.to_le_bytes();
    }

    /// Read data memory through the data space, including the registers
    /// that live inside the core.
    pub fn read<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<u8, B::Error> {
        bus.data_space(addr, None, self.access_cycle)?;
        S::io_read(self, bus, addr)
    }

    /// Write data memory through the data space, including the registers
    /// that live inside the core.
    pub fn write<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8) -> Result<(), B::Error> {
        bus.data_space(addr, Some(value), self.access_cycle)?;
        S::io_write(self, bus, addr, value)
    }

    fn load_post_inc<B: Bus>(&mut self, bus: &mut B, ptr: usize) -> Result<u8, B::Error> {
        let addr = self.reg16(ptr);
        let value = self.read(bus, addr)?;
        self.reg16_set(ptr, addr.wrapping_add(1));
        Ok(value)
    }

    fn load_pre_dec<B: Bus>(&mut self, bus: &mut B, ptr: usize) -> Result<u8, B::Error> {
        let addr = self.reg16(ptr).wrapping_sub(1);
        self.reg16_set(ptr, addr);
        self.read(bus, addr)
    }

    fn store_post_inc<B: Bus>(
        &mut self,
        bus: &mut B,
        ptr: usize,
        value: u8,
    ) -> Result<(), B::Error> {
        let addr = self.reg16(ptr);
        self.write(bus, addr, value)?;
        self.reg16_set(ptr, addr.wrapping_add(1));
        Ok(())
    }

    fn store_pre_dec<B: Bus>(
        &mut self,
        bus: &mut B,
        ptr: usize,
        value: u8,
    ) -> Result<(), B::Error> {
        let addr = self.reg16(ptr).wrapping_sub(1);
        self.reg16_set(ptr, addr);
        self.write(bus, addr, value)
    }

    /// Report a stack outside SRAM if any of `addrs`, the stack bytes an
    /// instruction reaches, is below it. The stack pointer "must be set to
    /// point above start of the SRAM" (DS40002061B section 7.5). The
    /// instruction then goes on: what it reaches is what hardware reaches.
    fn stack_check<B: Bus>(&self, bus: &mut B, addrs: &[u16]) -> Result<(), B::Error> {
        if addrs.iter().any(|&addr| addr < self.config.ram_start) {
            bus.report(FindingKind::StackOutsideRam, self.access_cycle)?;
        }
        Ok(())
    }

    fn push<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), B::Error> {
        self.stack_check(bus, &[self.sp])?;
        self.push_unchecked(bus, value)
    }

    fn push_unchecked<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), B::Error> {
        self.write(bus, self.sp, value)?;
        self.sp = self.sp.wrapping_sub(1);
        Ok(())
    }

    fn pop<B: Bus>(&mut self, bus: &mut B) -> Result<u8, B::Error> {
        self.stack_check(bus, &[self.sp.wrapping_add(1)])?;
        self.pop_unchecked(bus)
    }

    fn pop_unchecked<B: Bus>(&mut self, bus: &mut B) -> Result<u8, B::Error> {
        self.sp = self.sp.wrapping_add(1);
        self.read(bus, self.sp)
    }

    /// How many bytes of the stack the program counter takes.
    fn pc_bytes(&self) -> usize {
        if self.config.three_byte_pc { 3 } else { 2 }
    }

    /// Push the current program counter (the return address), low byte first.
    fn pc_push<B: Bus>(&mut self, bus: &mut B) -> Result<(), B::Error> {
        let bytes = self.pc_bytes();
        let reached = [0, 1, 2].map(|i| self.sp.wrapping_sub(i));
        self.stack_check(bus, &reached[..bytes])?;
        for byte in &self.pc.to_le_bytes()[..bytes] {
            self.push_unchecked(bus, *byte)?;
        }
        Ok(())
    }

    /// Pop the return address that [`AvrCpu::pc_push`] pushed.
    fn pc_pop<B: Bus>(&mut self, bus: &mut B) -> Result<u32, B::Error> {
        let bytes = self.pc_bytes();
        let reached = [1, 2, 3].map(|i| self.sp.wrapping_add(i));
        self.stack_check(bus, &reached[..bytes])?;
        let mut pc = 0;
        for _ in 0..bytes {
            pc = (pc << 8) | u32::from(self.pop_unchecked(bus)?);
        }
        Ok(pc & self.config.pc_mask)
    }

    // ---- program memory and control flow ----

    /// Target of a relative jump, measured from the following instruction.
    fn relative(&self, offset: i32) -> u32 {
        self.pc.wrapping_add_signed(offset) & self.config.pc_mask
    }
}
