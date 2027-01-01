//! The instructions of the coprocessors that the chip adds: who may use them,
//! and their way to the coprocessor and back (DDI 0553B.z sections C2.4.32,
//! C2.4.115, C2.4.116, C2.4.123, C2.4.124 and E2.1.242).

use super::super::coprocessor::{Context, Instruction, Operation, Outcome};
use super::{Cpu, Exec, Sleep, Thumb2, Transition, Trap, cycles};
use crate::Size;
use crate::faults::Fault;
use crate::step::Cx;

/// The registers that take what a coprocessor gives.
#[derive(Clone, Copy, Debug)]
pub(super) enum Target {
    None,
    /// The register of MRC.
    One(usize),
    /// MRC with Rt of 15: the condition flags.
    Flags,
    /// Rt and Rt2 of MRRC.
    Two([usize; 2]),
}

/// The accesses that a coprocessor makes on the chip's bus.
#[derive(Clone, Copy, Debug)]
pub(super) enum Accesses {
    Load([u32; 2], Target),
    Store([Option<(u32, u32)>; 2]),
}

/// Whether code may use a coprocessor (section E2.1.242, IsCPEnabled()).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum CpAccess {
    Permitted,
    /// It raises a NOCP UsageFault, in the Secure state or not.
    Denied {
        secure: bool,
    },
    /// Its field of CPACR has the reserved value.
    Reserved,
}

/// Why an instruction may not run, with CPACR or NSACR.
pub(super) struct Reasons {
    pub cpacr: &'static str,
    pub nsacr: &'static str,
    pub reserved: &'static str,
}

const REASONS: Reasons = Reasons {
    cpacr: "a coprocessor instruction while CPACR denies access",
    nsacr: "a coprocessor instruction while NSACR denies access",
    reserved: "a coprocessor instruction with CPACR reserved",
};

impl Cpu {
    /// Whether CPACR and NSACR let code of the Secure state, or of the
    /// Non-secure one, use coprocessor `number`, `privileged` or not.
    pub(super) fn cp_access(&self, number: u32, privileged: bool, secure: bool) -> CpAccess {
        let permitted = match self.scs.cpacr_field(number, secure) {
            0b11 => true,
            0b10 => return CpAccess::Reserved,
            0b01 => privileged,
            _ => false,
        };
        match permitted {
            false => CpAccess::Denied { secure },
            true if !secure && !self.scs.nsacr_permits(number) => CpAccess::Denied { secure: true },
            true => CpAccess::Permitted,
        }
    }

    /// An instruction of coprocessor `number` raises a NOCP UsageFault where
    /// CPACR does not permit it, and in Non-secure state where NSACR does not,
    /// for the Secure state to handle.
    pub(super) fn cp_enabled_check(&self, number: u32, reasons: &Reasons) -> Result<(), Trap> {
        let fault = Fault::NoCoprocessor;
        match self.cp_access(number, self.privileged(), self.is_secure()) {
            CpAccess::Permitted => Ok(()),
            CpAccess::Denied { secure } if secure == self.is_secure() => {
                Err(Trap::Raise(fault, reasons.cpacr))
            }
            CpAccess::Denied { .. } => {
                Err(Trap::RaiseIn { secure: true, fault, why: reasons.nsacr })
            }
            CpAccess::Reserved => Err(self.unpredictable(reasons.reserved)),
        }
    }

    /// An instruction for coprocessor `number`, 0 to 7, `op1` and `op2` its
    /// halfwords.
    pub(super) fn chip_coprocessor(&mut self, number: u32, op1: u32, op2: u32) -> Exec {
        let Some(port) = self.coprocessors.iter().position(|port| u32::from(port.number) == number)
        else {
            return Err(Trap::Raise(
                Fault::NoCoprocessor,
                "an instruction for a coprocessor the core does not have",
            ));
        };
        self.cp_enabled_check(number, &REASONS)?;
        let (operation, target) = self.cp_operation(op1, op2)?;
        let instruction = Instruction { second: op1 & 1 << 12 != 0, operation };
        let context = Context { rights: self.own_rights(false), now: self.now, pc: self.at };
        let outcome = self.coprocessors[port].coprocessor.execute(instruction, context)?;
        self.cp_signals(port);
        match outcome {
            Outcome::Done(values) => self.cp_values_set(target, values),
            Outcome::Undefined => {
                let why = "an instruction that the coprocessor does not have";
                return Err(Trap::Raise(Fault::Undefined, why));
            }
            Outcome::Stall(until) => {
                // Nothing of it has happened, and it runs again.
                self.pc = self.at;
                self.sleep = Some(Sleep::Stall { until, port });
                return Err(Trap::Restart(0));
            }
            Outcome::Load(addrs) => {
                self.transition = Some(Transition::Coprocessor(Accesses::Load(addrs, target)));
            }
            Outcome::Store(values) => {
                self.transition = Some(Transition::Coprocessor(Accesses::Store(values)));
            }
        }
        Ok(cycles::PLAIN)
    }

    /// What an instruction asks of its coprocessor, and the registers that take
    /// what that gives.
    ///
    /// The Cortex-M33 does not support LDC and STC: one for a coprocessor that
    /// is there raises an UNDEFINSTR UsageFault (100230 0004-00 section B6.3).
    /// It does so for SP as a register to move too, which the architecture has
    /// as UNPREDICTABLE, and which stops the run here.
    fn cp_operation(&self, op1: u32, op2: u32) -> Result<(Operation, Target), Trap> {
        let field = |op: u32, shift: u32, mask: u32| (op >> shift & mask) as u8;
        let (crn, crm, opc2) = (field(op1, 0, 0xF), field(op2, 0, 0xF), field(op2, 5, 7));
        let (t, t2) = ((op2 >> 12) as usize, (op1 & 0xF) as usize);
        let unpredictable = |what| Err(self.unpredictable(what));
        Ok(match op1 >> 4 & 0x3F {
            0b00_0100 | 0b00_0101 if t >= 15 || t2 >= 15 || t == 13 || t2 == 13 => {
                return unpredictable("MCRR or MRRC with SP or PC");
            }
            0b00_0100 => {
                let values = [self.reg(t), self.reg(t2)];
                (Operation::Mcrr { opc1: field(op2, 4, 0xF), crm, values }, Target::None)
            }
            0b00_0101 if t == t2 => return unpredictable("MRRC with the same register twice"),
            0b00_0101 => (Operation::Mrrc { opc1: field(op2, 4, 0xF), crm }, Target::Two([t, t2])),
            0b10_0000..=0b10_1111 if op2 & 1 << 4 == 0 => {
                let (opc1, crd) = (field(op1, 4, 0xF), t as u8);
                (Operation::Cdp { opc1, crd, crn, crm, opc2 }, Target::None)
            }
            op @ 0b10_0000..=0b10_1111 => {
                let opc1 = field(op1, 5, 7);
                match op & 1 == 0 {
                    _ if t == 13 => return unpredictable("MCR or MRC with SP"),
                    true if t == 15 => return unpredictable("MCR with PC"),
                    true => {
                        let value = self.reg(t);
                        (Operation::Mcr { opc1, crn, crm, opc2, value }, Target::None)
                    }
                    false => {
                        let flags = t == 15;
                        let target = if flags { Target::Flags } else { Target::One(t) };
                        (Operation::Mrc { opc1, crn, crm, opc2, flags }, target)
                    }
                }
            }
            _ => return Err(self.undefined()),
        })
    }

    /// Put what a coprocessor gave where the instruction wants it.
    fn cp_values_set(&mut self, target: Target, values: [u32; 2]) {
        match target {
            Target::None => {}
            Target::One(t) => self.reg_set(t, values[0]),
            Target::Flags => self.apsr = self.apsr & 0x0FFF_FFFF | values[0] & 0xF000_0000,
            Target::Two([t, t2]) => {
                self.reg_set(t, values[0]);
                self.reg_set(t2, values[1]);
            }
        }
    }

    /// Tell the coprocessor on `port` that the core no longer waits for it.
    pub(super) fn cp_abandon(&mut self, port: usize) {
        self.coprocessors[port].coprocessor.abandoned();
        self.cp_signals(port);
    }

    /// Hear what the coprocessor on `port` has for the core besides its answer:
    /// a finding, and a request of the NMI, which stays from now on.
    fn cp_signals(&mut self, port: usize) {
        let coprocessor = &mut self.coprocessors[port].coprocessor;
        if let Some(finding) = coprocessor.finding() {
            self.finding = Some(finding);
        }
        if coprocessor.nmi() {
            self.nmi = true;
            self.event |= self.scs.nvic.nmi_line_raise();
        }
    }
}

impl<Io> Cx<Cpu, Io> {
    /// Make the accesses of a coprocessor, with the rights of the code that
    /// runs, whatever the attribution units say of the address.
    pub(super) async fn cp_accesses(&self, accesses: Accesses) -> Result<(), Trap> {
        let rights = |cpu: &Cpu| cpu.own_rights(false);
        match accesses {
            Accesses::Load(addrs, target) => {
                let mut values = [0; 2];
                let count = if matches!(target, Target::Two(_)) { 2 } else { 1 };
                for (value, addr) in values.iter_mut().zip(addrs).take(count) {
                    *value = self.read_as(addr, Size::Word, rights, 0).await?;
                }
                self.with(|cpu, _| cpu.cp_values_set(target, values));
            }
            Accesses::Store(stores) => {
                for (addr, value) in stores.into_iter().flatten() {
                    self.write_as(addr, Size::Word, value, rights, 0).await?;
                }
            }
        }
        Ok(())
    }
}
