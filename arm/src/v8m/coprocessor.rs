//! The coprocessors that a chip adds to an ARMv8-M core: CP0 to CP7, on the
//! core's coprocessor interface (DDI 0553B.z section B3.36 and 100230 0004-00
//! chapter B6).
//!
//! A chip names them in [`Config::coprocessors`](super::Config::coprocessors).
//! The core decodes the instructions, decides with CPACR and NSACR who may use
//! which coprocessor, and moves the values to and from its registers. What an
//! instruction does is for the [`Coprocessor`].

use std::fmt::Debug;

use microsim_core::{ComponentFault, FindingKind};

use crate::Rights;

/// A coprocessor that a chip adds to its core.
///
/// The function in [`Config::coprocessors`](super::Config::coprocessors) makes
/// it, or the chip gives it to
/// [`Cpu::with_coprocessors`](super::Cpu::with_coprocessors).
pub trait Coprocessor: Debug + Send {
    /// The core is reset, and the coprocessor with it.
    fn reset(&mut self);

    /// Do what `instruction` says.
    ///
    /// It takes one cycle, and the cycles that the coprocessor stalls it for. A
    /// fault stops the run: it is for what has no model, or what the chip's
    /// documents leave undefined.
    fn execute(
        &mut self,
        instruction: Instruction,
        context: Context,
    ) -> Result<Outcome, ComponentFault>;

    /// The core took an exception instead of waiting any longer for the
    /// instruction that the coprocessor stalls. The instruction may run again
    /// after the handler, as any other.
    fn abandoned(&mut self) {}

    /// Whether the coprocessor requests the NMI. The core asks after each
    /// instruction and after [`Coprocessor::abandoned`], and holds the request
    /// until reset.
    fn nmi(&self) -> bool {
        false
    }

    /// What the coprocessor found that is probably a mistake, once: a finding
    /// of this kind, by this. The core asks when it asks for
    /// [`Coprocessor::nmi`].
    fn finding(&mut self) -> Option<(FindingKind, &'static str)> {
        None
    }
}

/// An instruction for a coprocessor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    /// Whether it is the variant with a 2 in its name, such as MCR2.
    pub second: bool,
    pub operation: Operation,
}

/// What an instruction asks of a coprocessor, with its operands as the
/// instruction's fields are called (DDI 0553B.z section C2.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// CDP: an operation that moves nothing to or from the core.
    Cdp { opc1: u8, crd: u8, crn: u8, crm: u8, opc2: u8 },
    /// MCR: take the value of a register.
    Mcr { opc1: u8, crn: u8, crm: u8, opc2: u8, value: u32 },
    /// MCRR: take the values of Rt and Rt2.
    Mcrr { opc1: u8, crm: u8, values: [u32; 2] },
    /// MRC: give the value for a register, or with `flags` for the condition
    /// flags, which take only its bits 31 to 28.
    Mrc { opc1: u8, crn: u8, crm: u8, opc2: u8, flags: bool },
    /// MRRC: give the values for Rt and Rt2.
    Mrrc { opc1: u8, crm: u8 },
}

/// Who runs an instruction, and when.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    /// The Security state of the core, and whether the code is privileged.
    pub rights: Rights,
    /// The core's cycle.
    pub now: u64,
    /// The address of the instruction, for a fault.
    pub pc: u32,
}

/// What a coprocessor makes of an instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// It is done, with the values for Rt and Rt2. MRC takes only the first,
    /// and the instructions that give none ignore both.
    Done([u32; 2]),
    /// The coprocessor has no such instruction, which raises an UNDEFINSTR
    /// UsageFault.
    Undefined,
    /// Wait until this cycle, or with `None` for ever, and then ask again. Only
    /// an exception cuts that short.
    Stall(Option<u64>),
    /// Load the words at these addresses for Rt and Rt2, or for MRC only the
    /// first. They are the coprocessor's own accesses, which the MPU and the
    /// attribution units do not see, all in the instruction's one cycle.
    Load([u32; 2]),
    /// Store these values at these addresses, in the same way.
    Store([Option<(u32, u32)>; 2]),
}

/// A coprocessor, and where it is on the core's interface.
#[derive(Debug)]
pub struct Port {
    /// Its number, 0 to 7.
    pub number: u8,
    /// Whether only Secure software can have it. Then its fields of CPACR_NS
    /// and NSACR are RAZ/WI (100230 0004-00 section B6.5).
    pub secure_only: bool,
    pub coprocessor: Box<dyn Coprocessor>,
}

/// The coprocessors that the software of each Security state can have, as a
/// bit for each number: those of the Non-secure state, and those of the Secure
/// state or of a core that has only one.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Present {
    pub non_secure: u8,
    pub secure: u8,
}

impl Present {
    /// Those of `ports`. Panics if a number is past 7 or there twice.
    pub fn new(ports: &[Port]) -> Present {
        let mut present = Present::default();
        for port in ports {
            assert!(port.number < 8, "CP{} is not a coprocessor of a chip", port.number);
            let bit = 1 << port.number;
            assert!(present.secure & bit == 0, "two coprocessors are CP{}", port.number);
            present.secure |= bit;
            present.non_secure |= if port.secure_only { 0 } else { bit };
        }
        present
    }
}
