//! The Thumb-2 instructions that every core with the full set runs alike:
//! integer and DSP data processing, loads and stores, branches, IT blocks,
//! and the loads, stores and transfers of the floating-point registers.
//!
//! Each core is a type of its own, with its own decoder, timing, exceptions
//! and system registers. It implements [`Thumb2`], and its decoder calls the
//! functions here for the encodings that its architecture has in common with
//! the others. They say what an instruction does, and leave to the core how
//! long it takes.
//!
//! Sections are those of the ARMv7-M Architecture Reference Manual (DDI
//! 0403E.e). The ARMv8-M one (DDI 0553B.z) lists the same instructions by
//! name in section C2.4, with the same operation and the same UNPREDICTABLE
//! cases. Where the two differ, the instruction is not here.

use microsim_core::ComponentFault;

pub(crate) mod basic;
pub(crate) mod dsp;
pub(crate) mod fetch;
pub(crate) mod float;
pub(crate) mod integer;
pub(crate) mod it;
pub(crate) mod load_store;
pub(crate) mod memory;

use self::memory::Access;
use crate::alu::flag;
use crate::step::Stepping;
use crate::{Answer, Bus, Cycles, Rights, Size};

/// Register numbers with a special meaning.
pub(crate) const SP: usize = 13;
pub(crate) const LR: usize = 14;
pub(crate) const PC: usize = 15;

/// A fault that an instruction here raises. Each core has its own faults,
/// which these are among.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Raised {
    /// UNDEFINSTR: an UNDEFINED instruction.
    Undefined,
    /// UNALIGNED: an access that has to be aligned and is not.
    Unaligned,
    /// DIVBYZERO: a division by zero with CCR.DIV_0_TRP set.
    DivideByZero,
}

/// What an instruction here leaves to its core.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Effect {
    /// Nothing.
    Done,
    /// It branched.
    Branched,
    /// This access, which the core does, or starts.
    Access(Access),
}

/// What the instructions here need of the core that runs them.
pub(crate) trait Thumb2: Stepping {
    /// Why an instruction did not finish normally.
    type Trap: From<ComponentFault> + Send;

    /// A register as an instruction reads it: PC reads as the address of
    /// the instruction plus 4.
    fn reg(&self, n: usize) -> u32;

    /// Write r0 to r14. PC is written by [`branch_to`](Thumb2::branch_to)
    /// and [`bx_write_pc`](Thumb2::bx_write_pc).
    fn reg_set(&mut self, n: usize, value: u32);

    /// The address of the instruction being executed.
    fn at(&self) -> u32;

    /// The address of the next instruction.
    fn pc(&self) -> u32;

    /// The flags of APSR, with Q, and GE if the core has it.
    fn apsr(&self) -> u32;

    fn apsr_mut(&mut self) -> &mut u32;

    /// S0 to S31, the registers of the floating-point extension. D0 to D15
    /// are pairs of them: `S<2n>` is the low half of `D<n>` (DDI 0403E.e
    /// A2.5.2).
    fn s(&mut self) -> &mut [u32; 32];

    /// FPSCR.
    fn fpscr(&mut self) -> &mut u32;

    /// Whether the core has the DSP extension.
    fn has_dsp(&self) -> bool;

    /// CCR.DIV_0_TRP: a division by zero raises a fault.
    fn div_0_trp(&self) -> bool;

    /// Raise a fault, for the reason given.
    fn raise(&self, fault: Raised, why: &'static str) -> Self::Trap;

    /// ExecuteFPCheck() (DDI 0403E.e B1.6.3), but for whether the core has
    /// and permits the FPU, once a floating-point instruction is known to
    /// run.
    fn fp_begin(&mut self) -> Result<(), Self::Trap>;

    /// Branch to `addr`, without a change of state.
    fn branch_to(&mut self, addr: u32);

    /// Branch as BX and a load into PC do.
    fn bx_write_pc(&mut self, addr: u32);

    /// Whether an instruction may be fetched from `addr`.
    fn check_fetch(&self, addr: u32) -> Result<(), Self::Trap>;

    /// The rights of a fetch from `addr`: all, unless the core tells its own.
    fn fetch_rights(&self, _addr: u32) -> Rights {
        Rights::ALL
    }

    /// An aligned data read by an instruction, `user` if made as
    /// unprivileged code makes it.
    fn load<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<u32, B::Io>, Self::Trap>;

    /// An aligned data write by an instruction, `user` if made as
    /// unprivileged code makes it.
    fn store<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, Self::Trap>;

    /// Write a word of the lazy save of the floating-point state, `user` if as
    /// unprivileged code.
    fn preserve<B: Bus + ?Sized>(
        &mut self,
        bus: &mut B,
        addr: u32,
        value: u32,
        cycle: Cycles,
        user: bool,
    ) -> Result<Answer<(), B::Io>, Self::Trap> {
        self.store(bus, addr, Size::Word, value, cycle, user)
    }

    /// The lazy save of the floating-point state is complete.
    fn preserved(&mut self);

    fn flag(&self, bit: u32) -> bool {
        self.apsr() >> bit & 1 != 0
    }

    fn flag_set(&mut self, bit: u32, value: bool) {
        let apsr = self.apsr_mut();
        *apsr = (*apsr & !(1 << bit)) | u32::from(value) << bit;
    }

    fn set_nz(&mut self, result: u32) {
        self.flag_set(flag::N, result >> 31 != 0);
        self.flag_set(flag::Z, result == 0);
    }

    fn nzcv_set(&mut self, result: u32, carry: bool, overflow: bool) {
        self.set_nz(result);
        self.flag_set(flag::C, carry);
        self.flag_set(flag::V, overflow);
    }

    /// An UNDEFINED encoding.
    fn undefined(&self) -> Self::Trap {
        self.raise(Raised::Undefined, "an undefined instruction")
    }

    /// What the architecture calls UNPREDICTABLE stops the run.
    fn unpredictable(&self, what: &'static str) -> Self::Trap {
        ComponentFault::Unpredictable { pc: self.at(), what }.into()
    }

    /// An instruction or feature that is not modelled yet stops the run.
    fn unsupported(&self, what: &'static str) -> Self::Trap {
        ComponentFault::Unsupported { pc: self.at(), what }.into()
    }
}
