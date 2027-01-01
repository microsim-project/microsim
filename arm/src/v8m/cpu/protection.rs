//! What the MPU makes of the core's accesses (DDI 0553B.z sections E2.1.48,
//! CheckPermission(), E2.1.306, MPUCheck(), and E2.1.419, ValidateAddress()).
//!
//! The regions are of multiples of 32 bytes, and an access is checked in each
//! that it touches: "each access to a different 32-byte aligned region makes a
//! new MPU lookup" (100230 0004-00 section C.8).

use super::super::monitor::GlobalMonitor;
use super::super::mpu::{Found, is_device};
use super::{Cpu, Fault, Raised, Thumb2, Trap, UNALIGNED_DEVICE, Violation};
use crate::nvic::exception::{HARD_FAULT, MEM_MANAGE, SECURE_FAULT, USAGE_FAULT};
use crate::step::Cx;
use crate::thumb2::memory::Access;
use crate::{ComponentFault, Cycles, Rights, Size};

/// TT_RESP's MRVALID, R and RW, "Readable" and "Read and writable" (section
/// D1.2.269).
const MRVALID: u32 = 1 << 16;
pub(super) const R: u32 = 1 << 18;
pub(super) const RW: u32 = 1 << 19;

const NOT_PERMITTED: &str = "a data access that the MPU does not permit";

/// The first address of an access from `first` to `last`, and those of each
/// further 32 bytes that it touches.
pub(super) fn granules(first: u32, last: u32) -> impl Iterator<Item = u32> {
    (first >> 5..=last >> 5).map(move |granule| first.max(granule << 5))
}

impl<Io> Cx<Cpu, Io> {
    /// Read a word of a stack frame, or of what else the core reads itself, as
    /// code with the state and the privilege of `code` does.
    pub(super) async fn word_read(
        &self,
        addr: u32,
        code: Rights,
        cycle: Cycles,
    ) -> Result<u32, ComponentFault> {
        let rights = move |cpu: &Cpu| cpu.access_rights(addr, code);
        self.read_as(addr, Size::Word, rights, cycle).await
    }

    /// As [`Cx::word_read`], to write a word.
    pub(super) async fn word_write(
        &self,
        addr: u32,
        value: u32,
        code: Rights,
        cycle: Cycles,
    ) -> Result<(), ComponentFault> {
        let rights = move |cpu: &Cpu| cpu.access_rights(addr, code);
        self.write_as(addr, Size::Word, value, rights, cycle).await
    }
}

impl Cpu {
    /// Whether the execution priority that the Secure state or the Non-secure
    /// one asks for is negative (section E2.1.262, IsReqExcPriNeg()).
    pub(super) fn asks_negative_priority(&self, secure: bool) -> bool {
        let own = secure == self.is_secure();
        let faultmask = if own { self.faultmask } else { self.other.faultmask };
        self.scs.asks_negative_priority(secure, faultmask)
    }

    /// The state and the privilege of the code that runs, or without privilege
    /// if `user`.
    pub(super) fn own_rights(&self, user: bool) -> Rights {
        Rights { secure: self.is_secure(), privileged: self.privileged() && !user }
    }

    /// What the bus sees of an access to `addr` by code with the state and the
    /// privilege of `code`.
    ///
    /// Secure code makes a Non-secure access where the attribution units say
    /// that the address is Non-secure (section B3.14, R_XSPQ).
    pub(super) fn access_rights(&self, addr: u32, code: Rights) -> Rights {
        let found = self.scs.attribution(addr, code.secure);
        Rights { secure: code.secure && found.is_none_or(|found| !found.non_secure), ..code }
    }

    /// Whether the MPU's regions matter to an access made now.
    #[inline]
    pub(super) fn mpu_is_on(&self) -> bool {
        self.scs.own_mpu().is_on(|| self.asks_negative_priority(self.is_secure()))
    }

    /// As [`Cpu::mpu_is_on`], for the MPU of the Secure state or of the
    /// Non-secure one.
    #[inline]
    fn mpu_is_on_in(&self, secure: bool) -> bool {
        self.scs.mpu(secure).is_on(|| self.asks_negative_priority(secure))
    }

    /// What the MPU says of `addr`, for the instruction being executed.
    fn mpu_find(&self, addr: u32, privileged: bool) -> Result<Found, Trap> {
        self.mpu_find_in(self.is_secure(), addr, privileged)
    }

    fn mpu_find_in(&self, secure: bool, addr: u32, privileged: bool) -> Result<Found, Trap> {
        self.scs.mpu(secure).find(addr, privileged).map_err(|what| self.unpredictable(what))
    }

    /// Check a fetch from `addr`, in memory of the Secure state or of the
    /// Non-secure one, whose MPU decides. One from Device memory without XN is
    /// UNPREDICTABLE. The Cortex-M33 makes it (100230 0004-00 section C.8).
    #[cold]
    pub(super) fn mpu_fetch_check(&self, addr: u32, secure: bool) -> Result<(), Trap> {
        let found = self.mpu_find_in(secure, addr, self.privileged_in(secure))?;
        if !found.execute {
            let why = "a fetch that the MPU does not permit";
            return Err(Trap::RaiseIn { secure, fault: Fault::ExecuteNever, why });
        }
        if found.device {
            return Err(self.unpredictable("a fetch from Device memory that is not Execute Never"));
        }
        Ok(())
    }

    /// Check a fetch of Non-secure code from Secure memory that it may call:
    /// the Secure state's MPU decides (section E2.1.419, ValidateAddress()).
    #[cold]
    pub(super) fn mpu_entry_check(&self, addr: u32) -> Result<(), Trap> {
        if self.mpu_is_on_in(true) {
            return self.mpu_fetch_check(addr, true);
        }
        if is_device(addr) {
            let why = "a fetch from an Execute Never region";
            return Err(Trap::RaiseIn { secure: true, fault: Fault::ExecuteNever, why });
        }
        Ok(())
    }

    /// Check the access of an instruction, before any of it is done, for the
    /// type of the memory, and a load for the permission to read all of it. The
    /// registers that a load would write stay as they are if it faults, which
    /// the architecture asks only of the base register.
    pub(super) fn mpu_access_check(&self, access: &Access, unaligned: bool) -> Result<(), Trap> {
        let (first, last) = access.range();
        let privileged = self.privileged() && !access.is_unprivileged();
        let mut device = None;
        for addr in granules(first, last) {
            let found = self.mpu_find(addr, privileged)?;
            // "UNALIGNED UsageFault exception if access to Device memory is
            // unaligned" comes before what the attribution units say, and the
            // permissions after it (section E2.1.419, ValidateAddress()).
            let is_unaligned = unaligned && found.device && !found.refused;
            if self.scs.is_restricted() && !is_unaligned {
                match self.security_check(addr) {
                    Err(violation) if access.is_load() => return Err(violation),
                    Err(_) => return Ok(()),
                    Ok(()) => {}
                }
            }
            if found.refused {
                // A store gets as far as it may, and then faults.
                return match access.is_load() {
                    true => Err(Trap::Raise(Fault::DataAccess(addr), NOT_PERMITTED)),
                    false => Ok(()),
                };
            }
            if device.is_some_and(|device| device != found.device) {
                return Err(self.unpredictable("an access to both Normal and Device memory"));
            }
            device = Some(found.device);
            if unaligned && found.device {
                return Err(self.raise(Raised::Unaligned, UNALIGNED_DEVICE));
            }
            if access.is_load() && !found.read {
                return Err(Trap::Raise(Fault::DataAccess(addr), NOT_PERMITTED));
            }
        }
        Ok(())
    }

    /// Check a store of an aligned word or less at `addr`, `user` if made as
    /// unprivileged code makes it.
    pub(super) fn mpu_store_check(&self, addr: u32, user: bool) -> Result<(), Trap> {
        if !self.mpu_find(addr, self.privileged() && !user)?.write {
            return Err(Trap::Raise(Fault::DataAccess(addr), NOT_PERMITTED));
        }
        Ok(())
    }

    /// Check the loads or the stores of the `words` words from `addr` up, which
    /// an instruction makes in one go.
    pub(super) fn words_check(&self, addr: u32, words: u32, load: bool) -> Result<(), Trap> {
        for addr in granules(addr, addr.wrapping_add(4 * words - 1)) {
            self.security_check(addr)?;
            if self.mpu_is_on() {
                let found = self.mpu_find(addr, self.privileged())?;
                if !(if load { found.read } else { found.write }) {
                    return Err(Trap::Raise(Fault::DataAccess(addr), NOT_PERMITTED));
                }
            }
        }
        Ok(())
    }

    /// The global monitor that an exclusive access to `addr` uses, if any: one
    /// to shareable Normal memory does (section B9.3), and with
    /// ACTLR.EXTEXCLALL each does.
    pub(super) fn exclusive_monitor(&self, addr: u32) -> Result<Option<GlobalMonitor>, Trap> {
        let shareable = self.mpu_is_on() && self.mpu_find(addr, self.privileged())?.shareable;
        if !shareable && !self.scs.exclusives_leave() {
            return Ok(None);
        }
        match self.config.global_monitor {
            Some(monitor) => Ok(Some(monitor)),
            None => Err(self.unsupported("an exclusive access to shareable memory")),
        }
    }

    /// Check the stores or the loads of the `words` words of a stack frame from
    /// `addr` up, of the Secure state or the Non-secure one, `privileged` or
    /// not. `fault` tells what is done with the frame, and is raised if the MPU
    /// does not permit that. Returns the fault to raise, if any.
    ///
    /// None of a frame is accessed that is not permitted in full. "Only the
    /// stack locations, not the store order, are architected" (section
    /// E2.1.331), so neither is what the frame has after a fault.
    pub(super) fn frame_check(
        &self,
        fault: Fault,
        addr: u32,
        words: u32,
        privileged: bool,
        secure: bool,
    ) -> Result<Option<Fault>, ComponentFault> {
        let negative = match fault {
            // Whether the code that the state belongs to ran at a negative
            // priority (section E2.1.262).
            Fault::LazySave => !self.scs.hfrdy(),
            _ => self.asks_negative_priority(secure),
        };
        let mpu = self.scs.mpu(secure);
        let mpu = mpu.is_on(|| negative).then_some(mpu);
        for addr in granules(addr, addr.wrapping_add(4 * words - 1)) {
            // The attribution units come before the permissions of the MPU
            // (section E2.1.419).
            let found = self.scs.attribution(addr, secure).filter(|_| !secure);
            if found.is_some_and(|found| !found.non_secure) {
                return Ok(Some(Fault::Secure(match fault {
                    Fault::LazySave => Violation::LazySave(addr),
                    _ => Violation::Access(addr),
                })));
            }
            let Some(mpu) = mpu else { continue };
            let found = mpu.find(addr, privileged);
            let found = found.map_err(|what| self.unpredictable_fault(what))?;
            if !(if fault == Fault::Unstacking { found.read } else { found.write }) {
                return Ok(Some(fault));
            }
        }
        Ok(None)
    }

    /// The lazy save of the floating-point state of the Secure state, or of the
    /// Non-secure one, raises `fault` (section E2.1.401,
    /// TakePreserveFPException()).
    ///
    /// Whether the fault escalates depends on the code that the state belongs
    /// to, as FPCCR has recorded it. If the exception preempts what runs now,
    /// it is taken, and LSPACT stays set. Otherwise it is left pending, and the
    /// instruction carries on without the save.
    pub(super) fn lazy_save_fault(&mut self, fault: Fault, secure: bool) -> Result<(), Trap> {
        const WHY: &str = "a lazy save of the floating-point state that is not permitted";
        let (number, ready) = match fault {
            Fault::Secure(_) => (SECURE_FAULT, self.scs.sfrdy()),
            Fault::NoCoprocessor => (USAGE_FAULT, self.scs.ufrdy(secure)),
            _ => (MEM_MANAGE, self.scs.mmrdy(secure)),
        };
        let handler = self.scs.target(number, secure);
        self.scs.fault_record(fault, handler.secure);
        if ready && !self.scs.fault_enabled(handler) {
            return Err(self.unsupported(
                "a lazy save of the floating-point state that is not permitted, with the \
                 fault's exception disabled since the exception entry",
            ));
        }
        let hard_fault = self.scs.target(HARD_FAULT, handler.secure);
        let target = if ready { handler } else { hard_fault };
        if !ready && self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why: WHY }.into());
        }
        let preempts = self.scs.group_priority(target) < self.scs.execution_priority(self.masks());
        if !preempts && !self.scs.hfrdy() {
            return Err(ComponentFault::Lockup { pc: self.at, why: WHY }.into());
        }
        if !ready {
            self.scs.escalate(handler.secure);
        }
        if preempts {
            return Err(Trap::Take(target));
        }
        self.scs.set_pending(target);
        Ok(())
    }

    /// TT_RESP for `addr`, `unprivileged` for TTT (section E2.1.408, TTResp()).
    /// With the MPU off, every address can be read and written, and is in no
    /// region.
    ///
    /// `alternate` for TTA and TTAT, which ask the MPU of the Non-secure state
    /// with its CONTROL.nPRIV. Unprivileged code is told nothing of its own
    /// MPU.
    pub(super) fn tt_response(
        &self,
        addr: u32,
        unprivileged: bool,
        alternate: bool,
    ) -> Result<u32, Trap> {
        if !self.privileged() && !alternate {
            return Ok(0);
        }
        let secure = self.is_secure() && !alternate;
        if !self.mpu_is_on_in(secure) {
            return Ok(R | RW);
        }
        let privileged = self.privileged_in(secure) && !unprivileged;
        let found = self.mpu_find_in(secure, addr, privileged)?;
        Ok(found.region.map_or(0, |region| MRVALID | region)
            | if found.read { R } else { 0 }
            | if found.write { RW } else { 0 })
    }
}
