//! The faults with an exception of configurable priority, and the registers
//! that say what caused them: what the ARMv7-M core and the ARMv8-M one have
//! in common.
//!
//! Sections are those of the ARMv7-M Architecture Reference Manual (DDI
//! 0403E.e). The ARMv8-M one (DDI 0553B.z) has the same registers, with
//! STKOF besides, in section D1.2, and the same escalation, in section
//! E2.1.78, CreateException().

use microsim_core::ComponentFault;

use crate::nvic::exception::*;
use crate::nvic::{Masks, Nvic};

/// The offsets of the registers from the System Control Space's base.
pub(crate) mod reg {
    pub const CFSR: u32 = 0xD28;
    pub const HFSR: u32 = 0xD2C;
    pub const MMFAR: u32 = 0xD34;
    pub const BFAR: u32 = 0xD38;
}

/// SHCSR's enable bits: MEMFAULTENA, BUSFAULTENA and USGFAULTENA (DDI
/// 0403E.e B3.2.13).
const SHCSR_ENABLES: u32 = 0x7_0000;
pub(crate) const BUSFAULTENA: u32 = 1 << 17;

/// The bits of CFSR that are BFSR.
pub(crate) const BFSR: u32 = 0xFF00;

/// The bits of HFSR that the core sets (DDI 0403E.e B3.2.16). VECTTBL is for a
/// vector that cannot be read. A bus error does not set it, as that stops the
/// run.
mod hfsr {
    pub const VECTTBL: u32 = 1 << 1;
    pub const FORCED: u32 = 1 << 30;
    pub const DEBUGEVT: u32 = 1 << 31;
}

/// The bits of CFSR (DDI 0403E.e B3.2.15).
mod cfsr {
    pub const IACCVIOL: u32 = 1 << 0;
    pub const DACCVIOL: u32 = 1 << 1;
    pub const MUNSTKERR: u32 = 1 << 3;
    pub const MSTKERR: u32 = 1 << 4;
    pub const MLSPERR: u32 = 1 << 5;
    pub const PRECISERR: u32 = 1 << 9;
    pub const IMPRECISERR: u32 = 1 << 10;
    pub const BFARVALID: u32 = 1 << 15;
    pub const MMARVALID: u32 = 1 << 7;
    pub const UNDEFINSTR: u32 = 1 << 16;
    pub const INVSTATE: u32 = 1 << 17;
    pub const INVPC: u32 = 1 << 18;
    pub const NOCP: u32 = 1 << 19;
    pub const STKOF: u32 = 1 << 20;
    pub const UNALIGNED: u32 = 1 << 24;
    pub const DIVBYZERO: u32 = 1 << 25;
}

/// A fault that the core raises, of those DDI 0403E.e B1.5.14 lists.
///
/// Bus errors other than the core's own stop the run as
/// [`ComponentFault::BadDataAddress`] and the like, as on ARMv6-M, rather
/// than raise BusFaults: whether an error is precise is up to the bus
/// (B3.2.15), and the chips' models do not say. The exception is an access of
/// an instruction that the chip answers with [`PeripheralFault::Refused`]. On
/// an ARMv7-M core that is only one of a single load or store. So the faults on
/// stacking, unstacking and the vector read are not here.
///
/// [`PeripheralFault::Refused`]: microsim_core::PeripheralFault::Refused
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// UNDEFINSTR: an undefined instruction.
    Undefined,
    /// INVSTATE: execution with EPSR.T clear.
    InvalidState,
    /// INVPC: an exception return that fails the integrity checks.
    InvalidPc,
    /// UNALIGNED: an unaligned load or store multiple, dual or exclusive,
    /// or any unaligned access with CCR.UNALIGN_TRP set.
    Unaligned,
    /// DIVBYZERO: SDIV or UDIV by zero with CCR.DIV_0_TRP set.
    DivideByZero,
    /// NOCP: a coprocessor that is absent or disabled.
    NoCoprocessor,
    /// STKOF: SP would go below its limit. Only an ARMv8-M core has the
    /// limits (DDI 0553B.z section B3.21).
    StackOverflow,
    /// PRECISERR: a precise bus error on a data access, at this address.
    PreciseBusError(u32),
    /// IMPRECISERR: a bus error on a store that comes once the core has gone
    /// on, with no address. Only an ARMv7-M core has it.
    ImpreciseBusError,
    /// IACCVIOL: a fetch from an Execute Never region, or one that the MPU does
    /// not permit.
    ExecuteNever,
    /// DACCVIOL: a data access at this address that the MPU does not permit.
    /// Only an ARMv8-M core has a model of the MPU.
    DataAccess(u32),
    /// MSTKERR: exception entry stacking where the MPU does not permit it.
    Stacking,
    /// MUNSTKERR: exception return unstacking where the MPU does not permit it.
    Unstacking,
    /// MLSPERR: a lazy save of the floating-point state where the MPU does not
    /// permit it.
    LazySave,
    /// SecureFault, which only an ARMv8-M core with the Security Extension
    /// raises.
    Secure(Violation),
    /// VECTTBL: a Non-secure exception whose vector is in Secure memory, which
    /// is a HardFault at once.
    VectorTable,
    /// BKPT, which escalates to a HardFault with DEBUGEVT: without a
    /// debugger, DEMCR.MON_EN is clear and DebugMonitor is disabled.
    Breakpoint,
}

/// What raises a SecureFault, by its bit in SFSR (DDI 0553B.z section
/// D1.2.232).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Violation {
    /// INVEP: a branch from Non-secure code to Secure memory that is not a
    /// valid entry to the Secure state.
    InvalidEntry,
    /// INVIS: an exception return to a stack without the integrity signature.
    InvalidSignature,
    /// INVER: an exception return of Non-secure code as if from a Secure
    /// handler, or one with a DCRS that no Non-secure handler gets.
    InvalidReturn,
    /// INVTRAN: a branch from Secure code to Non-secure memory that does not
    /// change the state.
    InvalidTransition,
    /// AUVIOL: an access of Non-secure code to this address, which is Secure.
    Access(u32),
    /// LSPERR: a lazy save of the floating-point state of Non-secure code to
    /// this address, which is Secure.
    LazySave(u32),
    /// LSERR: an active floating-point state while a lazy save is outstanding,
    /// or a return that would hand that of Secure code to Non-secure code.
    LazyState,
}

impl Violation {
    /// The bits the violation sets in SFSR.
    pub(crate) fn status(self) -> u32 {
        match self {
            Violation::InvalidEntry => 1 << 0,
            Violation::InvalidSignature => 1 << 1,
            Violation::InvalidReturn => 1 << 2,
            Violation::Access(_) => 1 << 3 | SFARVALID,
            Violation::LazySave(_) => 1 << 5 | SFARVALID,
            Violation::InvalidTransition => 1 << 4,
            Violation::LazyState => 1 << 7,
        }
    }
}

/// SFSR's bit that says that SFAR holds the address of the violation.
pub(crate) const SFARVALID: u32 = 1 << 6;

impl Fault {
    /// The exception that handles the fault, unless it escalates.
    pub(crate) fn exception(self) -> u32 {
        match self {
            Fault::Undefined
            | Fault::InvalidState
            | Fault::InvalidPc
            | Fault::Unaligned
            | Fault::DivideByZero
            | Fault::NoCoprocessor
            | Fault::StackOverflow => USAGE_FAULT,
            Fault::PreciseBusError(_) | Fault::ImpreciseBusError => BUS_FAULT,
            Fault::ExecuteNever
            | Fault::DataAccess(_)
            | Fault::Stacking
            | Fault::Unstacking
            | Fault::LazySave => MEM_MANAGE,
            Fault::Secure(_) => SECURE_FAULT,
            Fault::VectorTable => HARD_FAULT,
            Fault::Breakpoint => DEBUG_MONITOR,
        }
    }

    /// The bit the fault sets in CFSR, or for a breakpoint and a vector in HFSR
    /// and for a SecureFault in SFSR.
    fn status(self) -> u32 {
        match self {
            Fault::Undefined => cfsr::UNDEFINSTR,
            Fault::InvalidState => cfsr::INVSTATE,
            Fault::InvalidPc => cfsr::INVPC,
            Fault::Unaligned => cfsr::UNALIGNED,
            Fault::DivideByZero => cfsr::DIVBYZERO,
            Fault::NoCoprocessor => cfsr::NOCP,
            Fault::StackOverflow => cfsr::STKOF,
            Fault::PreciseBusError(_) => cfsr::PRECISERR | cfsr::BFARVALID,
            Fault::ImpreciseBusError => cfsr::IMPRECISERR,
            Fault::ExecuteNever => cfsr::IACCVIOL,
            Fault::DataAccess(_) => cfsr::DACCVIOL | cfsr::MMARVALID,
            Fault::Stacking => cfsr::MSTKERR,
            Fault::Unstacking => cfsr::MUNSTKERR,
            Fault::LazySave => cfsr::MLSPERR,
            Fault::Secure(violation) => violation.status(),
            Fault::VectorTable => hfsr::VECTTBL,
            Fault::Breakpoint => hfsr::DEBUGEVT,
        }
    }
}

/// SHCSR's enable bits, CFSR, HFSR, and the fault address.
#[derive(Clone, Debug, Default)]
pub(crate) struct Faults {
    /// SHCSR's enable bits, in their place.
    enables: u32,
    cfsr: u32,
    hfsr: u32,
    /// MMFAR and BFAR, which are one register, on the Cortex-M4 (100166
    /// 0001-04 table 4-1) as on the Cortex-M33 without the Security
    /// Extension: "The processor has one physical fault address register. It
    /// is shared between the MMFAR and BFAR" (PM0264 rev 8, "Fault status
    /// registers and fault address registers"). `None` while unknown, as at
    /// reset.
    address: Option<u32>,
}

impl Faults {
    /// Record that `fault` happened, and give the exception that handles
    /// it: its own if that is enabled and its group priority preempts the
    /// execution priority, or else HardFault, to which it escalates with
    /// HFSR.FORCED (DDI 0403E.e B1.5.4, "Priority escalation").
    pub(crate) fn raise(&mut self, fault: Fault, nvic: &Nvic, masks: Masks) -> u32 {
        if fault == Fault::Breakpoint {
            return self.breakpoint();
        }
        let number = fault.exception();
        self.record(fault);
        if self.enabled(number) && nvic.group_priority(number) < nvic.execution_priority(masks) {
            number
        } else {
            self.escalate()
        }
    }

    /// A breakpoint escalates to HardFault, and sets HFSR.DEBUGEVT.
    pub(crate) fn breakpoint(&mut self) -> u32 {
        self.hfsr |= Fault::Breakpoint.status();
        HARD_FAULT
    }

    /// A vector that cannot be read sets HFSR.VECTTBL.
    pub(crate) fn vector_record(&mut self) {
        self.hfsr |= Fault::VectorTable.status();
    }

    /// Set the bits of CFSR for `fault`, and its address.
    pub(crate) fn record(&mut self, fault: Fault) {
        if let Fault::PreciseBusError(address) | Fault::DataAccess(address) = fault {
            self.address_record(address);
        }
        self.cfsr |= fault.status();
    }

    /// Set the fault address. MMFAR and BFAR are one register, so "the
    /// BFARVALID and MMFARVALID bits are mutually exclusive" (100166 0001-04
    /// table 4-1).
    pub(crate) fn address_record(&mut self, address: u32) {
        self.cfsr &= !(cfsr::MMARVALID | cfsr::BFARVALID);
        self.address = Some(address);
    }

    /// Hand what belongs to BusFault and HardFault over to `other`, the faults
    /// of the other Security state: SHCSR.BUSFAULTENA, BFSR and HFSR.
    pub(crate) fn bus_faults_move(&mut self, other: &mut Faults) {
        for (own, other, bits) in [
            (&mut self.enables, &mut other.enables, BUSFAULTENA),
            (&mut self.cfsr, &mut other.cfsr, BFSR),
            (&mut self.hfsr, &mut other.hfsr, u32::MAX),
        ] {
            *other = *other & !bits | *own & bits;
            *own &= !bits;
        }
    }

    /// An exception that cannot be taken escalates to HardFault, and sets
    /// HFSR.FORCED (DDI 0403E.e B1.5.4).
    pub(crate) fn escalate(&mut self) -> u32 {
        self.hfsr |= hfsr::FORCED;
        HARD_FAULT
    }

    /// Whether SHCSR enables the configurable fault exception `number`.
    pub(crate) fn enabled(&self, number: u32) -> bool {
        match number {
            MEM_MANAGE => self.enables & 1 << 16 != 0,
            BUS_FAULT => self.enables & 1 << 17 != 0,
            USAGE_FAULT => self.enables & 1 << 18 != 0,
            _ => false,
        }
    }

    /// SHCSR's enable bits, in their place.
    pub(crate) fn enables(&self) -> u32 {
        self.enables
    }

    /// Write SHCSR's enable bits. The rest of it is the exceptions' state.
    ///
    /// A configurable fault that is pending while disabled faults as
    /// unmodelled: the architecture says what a disabled fault does when it
    /// happens, not what one that is already pending does.
    pub(crate) fn write_enables(&mut self, value: u32) -> Result<(), ComponentFault> {
        let enables = value & SHCSR_ENABLES;
        for (enable, pended) in [(16, 13), (17, 14), (18, 12)] {
            if value >> pended & 1 != 0 && enables >> enable & 1 == 0 {
                return Err(ComponentFault::Unmodelled {
                    what: "a MemManage, BusFault or UsageFault pending while disabled",
                });
            }
        }
        self.enables = enables;
        Ok(())
    }

    /// Read CFSR, HFSR, MMFAR or BFAR.
    pub(crate) fn read(&self, offset: u32) -> Result<u32, ComponentFault> {
        match offset {
            reg::CFSR => Ok(self.cfsr),
            reg::HFSR => Ok(self.hfsr),
            _ => self.address.ok_or(ComponentFault::Unmodelled {
                what: "MMFAR and BFAR before a fault or a write sets them, as they are unknown \
                       at reset",
            }),
        }
    }

    /// Write CFSR, HFSR, MMFAR or BFAR. Ones clear the bits of the status
    /// registers (B3.2.15 and B3.2.16).
    pub(crate) fn write(&mut self, offset: u32, value: u32) {
        match offset {
            reg::CFSR => self.cfsr &= !value,
            reg::HFSR => self.hfsr &= !value,
            _ => self.address = Some(value),
        }
    }
}
