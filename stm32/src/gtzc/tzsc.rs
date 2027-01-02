//! The TrustZone security controllers: RM0456 rev 7 sections 5.6 and 5.9.
//!
//! GTZCx_TZSC_SECCFGRy makes a securable peripheral secure, and
//! GTZCx_TZSC_PRIVCFGRy privileged. Secure code alone writes the first, and
//! privileged code alone the second. A bit of a peripheral that is both is for
//! Secure and privileged code. LCK keeps them all until the next reset.
//!
//! GTZC1's has the watermarks of the external memories and of the backup SRAM
//! too, for Secure and privileged code alone.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, MemoryRequest, Partition, Peripheral, Reset, Size,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::{
    BACKUP_WATERMARKS, DOCUMENTED, GTZC2, RESERVED, Source, SubRegion, Watermarked, access_check,
    refused, source_of, trusted_passes,
};
use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const SECCFGR1: u32 = 0x10;
const PRIVCFGR1: u32 = 0x20;
/// The registers of MPCWM1: ACFGR, AR, BCFGR and BR. Those of the others
/// follow.
const MPCWM1: u32 = 0x40;
const MPCWM_END: u32 = 0xA0;

/// GTZCx_TZSC_CR.
const LCK: u32 = 1 << 0;

// GTZC1_TZSC_MPCWMxzCFGR, section 5.6.8.
pub(super) const SREN: u32 = 1 << 0;
const SRLOCK: u32 = 1 << 1;
pub(super) const SEC: u32 = 1 << 8;
pub(super) const PRIV: u32 = 1 << 9;

/// START and LENGTH of GTZC1_TZSC_MPCWMxAR and GTZC1_TZSC_MPCWMxBR.
const START: u32 = 0x7FF;
const LENGTH: u32 = 0xFFF << 16;

pub(super) const fn register(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

pub const REGISTERS_1: &[ModelledRegister] = &[
    register("CR", CR),
    register("SECCFGR1", SECCFGR1),
    register("SECCFGR2", SECCFGR1 + 4),
    register("SECCFGR3", SECCFGR1 + 8),
    register("PRIVCFGR1", PRIVCFGR1),
    register("PRIVCFGR2", PRIVCFGR1 + 4),
    register("PRIVCFGR3", PRIVCFGR1 + 8),
    register("MPCWM1ACFGR", MPCWM1),
    register("MPCWM1AR", MPCWM1 + 0x4),
    register("MPCWM1BCFGR", MPCWM1 + 0x8),
    register("MPCWM1BR", MPCWM1 + 0xC),
    register("MPCWM4ACFGR", MPCWM1 + 0x30),
    register("MPCWM4AR", MPCWM1 + 0x34),
];

/// The watermarks of GTZC1's for memories that only some chips have.
pub const WATERMARKS: &[ModelledRegister] = &[
    register("MPCWM2ACFGR", MPCWM1 + 0x10),
    register("MPCWM2AR", MPCWM1 + 0x14),
    register("MPCWM2BCFGR", MPCWM1 + 0x18),
    register("MPCWM2BR", MPCWM1 + 0x1C),
    register("MPCWM3ACFGR", MPCWM1 + 0x20),
    register("MPCWM3AR", MPCWM1 + 0x24),
    register("MPCWM5ACFGR", MPCWM1 + 0x40),
    register("MPCWM5AR", MPCWM1 + 0x44),
    register("MPCWM5BCFGR", MPCWM1 + 0x48),
    register("MPCWM5BR", MPCWM1 + 0x4C),
    register("MPCWM6ACFGR", MPCWM1 + 0x50),
    register("MPCWM6AR", MPCWM1 + 0x54),
    register("MPCWM6BCFGR", MPCWM1 + 0x58),
    register("MPCWM6BR", MPCWM1 + 0x5C),
];

pub const REGISTERS_2: &[ModelledRegister] =
    &[register("CR", CR), register("SECCFGR1", SECCFGR1), register("PRIVCFGR1", PRIVCFGR1)];

/// The TZSC of GTZC1 or GTZC2.
struct Tzsc {
    base: u32,
    names: Names,
    gate: Gate,
    /// The place of SECCFGR1 among the registers of the TZICs, and how many
    /// SECCFGRx there are.
    first: usize,
    count: usize,
    source: Source,
    is_locked: bool,
    /// It has the watermarks.
    has_memories: bool,
    /// The partition that the backup SRAM has.
    told: Option<Partition>,
    is_told: bool,
    /// The net of [`CHANGES`], whose level is `is_high`, with TrustZone on.
    changes: Option<DriverId>,
    is_high: bool,
}

/// The signals that change as GTZC1's and GTZC2's SECCFGRx do, for the GPIO
/// ports to look at who is secure again.
pub(crate) const CHANGES: [&str; 2] = ["GTZC1_SECURITY", "GTZC2_SECURITY"];

pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let has_memories = description.name == "GTZC1_TZSC";
    let (first, count) = if has_memories { (0, 3) } else { (GTZC2, 1) };
    let changes = cx.trustzone.then(|| {
        let net = cx.signal(CHANGES[usize::from(!has_memories)]);
        cx.sim.driver_add(net, Electrical::PLACEHOLDER)
    });
    let tzsc = Tzsc {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        first,
        count,
        source: source_of(&description.name),
        is_locked: false,
        has_memories,
        told: None,
        is_told: false,
        changes,
        is_high: false,
    };
    cx.add(description, tzsc);
}

/// What a register of a TZSC is.
enum Register {
    Control,
    /// SECCFGRx and PRIVCFGRx, by the place among the registers of the TZICs.
    Secure(usize),
    Privileged(usize),
    /// Of a watermarked memory and a sub-region: its CFGR, or its start and
    /// length.
    Config(usize, usize),
    Extent(usize, usize),
}

impl Tzsc {
    fn find(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<Register, PeripheralFault> {
        access_check(self.gate.is_on(cx), size)?;
        let offset = addr - self.base;
        let index = (offset % 0x10 / 4) as usize;
        Ok(match offset & !0xF {
            _ if offset == CR => Register::Control,
            SECCFGR1 if index < self.count => Register::Secure(self.first + index),
            PRIVCFGR1 if index < self.count => Register::Privileged(self.first + index),
            MPCWM1..MPCWM_END if self.has_memories => {
                let memory = ((offset - MPCWM1) / 0x10) as usize;
                let found = cx.shared::<Shared>().u5.gtzc.watermarked.get(memory);
                if !found.is_some_and(|found| found.size > 0 && index / 2 < found.count) {
                    return Err(self.names.no_model(offset));
                }
                match index % 2 {
                    0 => Register::Config(memory, index / 2),
                    _ => Register::Extent(memory, index / 2),
                }
            }
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// Have the backup SRAM take the accesses that its watermarks permit.
    fn publish(&mut self, cx: &mut BusCx) {
        self.is_told = true;
        if !self.has_memories {
            return;
        }
        let gtzc = &cx.shared::<Shared>().u5.gtzc;
        let memory @ Watermarked { base, size, unit, .. } = gtzc.watermarked[BACKUP_WATERMARKS];
        let partition = match gtzc.has_trustzone {
            true => gtzc.partition((base, size), unit, false, |addr| memory.rule(addr)),
            false => None,
        };
        if self.told != partition {
            self.told.clone_from(&partition);
            cx.memory(MemoryRequest::Partition { addr: base, partition });
        }
    }

    /// Write SECCFGRx or PRIVCFGRx, whose bits that `kept` has stay.
    fn bits_write(
        &self,
        old: u32,
        value: u32,
        register: usize,
        kept: u32,
        present: u32,
    ) -> Result<u32, PeripheralFault> {
        if value & !DOCUMENTED[register] != 0 {
            return refused(RESERVED);
        }
        Ok(if self.is_locked { old } else { old & kept | value & !kept & present })
    }
}

impl SubRegion {
    /// Write the sub-region's CFGR. "If SUBA_LENGTH = 0, the sub-region A is
    /// disabled. (SREN bit in GTZC1_TZSC_MPCMWxACFGR is cleared)."
    fn config_write(&mut self, value: u32) {
        let enable = if self.length == 0 { 0 } else { SREN };
        self.config = value & (SRLOCK | SEC | PRIV | enable);
    }

    /// Write its start and length. "When SUBA_START + SUBA_LENGTH is higher
    /// than the maximum size allowed for the memory, a saturation of
    /// SUBA_LENGTH is applied automatically."
    fn extent_write(&mut self, value: u32, units: u32) {
        self.start = value & START;
        self.length = ((value & LENGTH) >> 16).min(units.saturating_sub(self.start));
        self.config_write(self.config);
    }
}

impl MemoryMapped for Tzsc {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.find(addr, size, cx)?;
        let gtzc = &cx.shared::<Shared>().u5.gtzc;
        // "Read accesses are authorized for any type of transactions".
        let value = match register {
            Register::Secure(register) => return Ok(gtzc.secure[register]),
            Register::Privileged(register) => return Ok(gtzc.privileged[register]),
            Register::Control => u32::from(self.is_locked),
            Register::Config(memory, part) => gtzc.watermarked[memory].parts[part].config,
            Register::Extent(memory, part) => {
                let SubRegion { start, length, .. } = gtzc.watermarked[memory].parts[part];
                start | length << 16
            }
        };
        Ok(if trusted_passes(true, self.source, cx) { value } else { 0 })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.find(addr, size, cx)?;
        let rights = cx.rights();
        let passes = match register {
            Register::Privileged(_) => rights.privileged,
            Register::Secure(_) => trusted_passes(false, self.source, cx),
            _ => trusted_passes(true, self.source, cx),
        };
        if !passes {
            return Ok(());
        }
        let gtzc = &mut cx.shared_mut::<Shared>().u5.gtzc;
        match register {
            Register::Control if value & !LCK != 0 => return refused(RESERVED),
            Register::Control => self.is_locked |= value & LCK != 0,
            Register::Secure(register) => {
                let kept = if rights.privileged { 0 } else { gtzc.privileged[register] };
                let (old, present) = (gtzc.secure[register], gtzc.present[register]);
                let new = self.bits_write(old, value, register, kept, present)?;
                gtzc.secure[register] = new;
                if let Some(changes) = self.changes.filter(|_| new != old) {
                    self.is_high = !self.is_high;
                    cx.drive(changes, if self.is_high { Drive::High } else { Drive::Low });
                }
            }
            Register::Privileged(register) => {
                let kept = if rights.secure { 0 } else { gtzc.secure[register] };
                let (old, present) = (gtzc.privileged[register], gtzc.present[register]);
                gtzc.privileged[register] = self.bits_write(old, value, register, kept, present)?;
            }
            Register::Config(memory, part) => {
                if value & !(SREN | SRLOCK | SEC | PRIV) != 0 {
                    return refused(RESERVED);
                }
                let part = &mut gtzc.watermarked[memory].parts[part];
                if part.config & SRLOCK == 0 {
                    part.config_write(value);
                }
            }
            Register::Extent(memory, part) => {
                if value & !(START | LENGTH) != 0 {
                    return refused(RESERVED);
                }
                let Watermarked { size, unit, parts, .. } = &mut gtzc.watermarked[memory];
                if parts[part].config & SRLOCK == 0 {
                    parts[part].extent_write(value, *size / *unit);
                }
            }
        }
        self.publish(cx);
        Ok(())
    }
}

impl Peripheral for Tzsc {
    fn poll(&mut self, cx: &mut BusCx) {
        if !self.is_told {
            self.publish(cx);
        }
    }

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// The chip puts back the state that the GTZCs share.
    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.is_locked = false;
        self.publish(cx);
        Ok(())
    }
}
