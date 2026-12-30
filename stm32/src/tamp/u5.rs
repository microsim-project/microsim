//! The tamper and backup registers, TAMP, of the STM32U5: RM0456 rev 7 chapter
//! 64, as on the STM32U545.
//!
//! The 32 backup registers keep what firmware writes to them until a power-on
//! reset or RCC_BDCR's BDRST resets the backup domain, which the other
//! registers are in too. They need no RTCCLK, only the APB clock that RTCAPBEN
//! switches on (section 64.4.2), and PWR_DBPR's DBP to be written (section
//! 64.4.4).
//!
//! TAMP_COUNT1R counts the writes to it. TAMP_SECCFGR's BHKLOCK keeps firmware
//! from backup registers 0 to 7, which then read as 0 and ignore writes, until
//! the backup domain's reset. TrustZone is off, so that the protection zones of
//! BKPRWSEC and BKPWSEC let every access through, and TAMPSEC and CNT1SEC
//! cannot be written (section 64.7.9).
//!
//! Nothing in the model sets off an internal tamper, but the overflow of the
//! calendar and the LSE's clock security system, on whose failure RCC faults
//! with internal tamper 3 enabled, and ADC4's watchdogs, internal tampers 7, 12
//! and 13, which cannot be enabled. The supply and the temperature have no
//! monitors, the readout protection is off, and an IWDG reset is a tamper only
//! with another flag set. So the enables of these are kept, and TAMP_SR reads
//! as 0.
//!
//! A tamper would do more than on the STM32G071: it erases SRAM2 and the
//! caches' content, or blocks SRAM2, with the backup registers (table 644). Not
//! modelled and a fault are thus the tamper inputs, passive and active,
//! internal tamper 5 on the calendar's overflow, erasing and blocking by
//! software (BKERASE and BKBLOCK), and the counter past its maximum. So are
//! privileged access only (TAMP_PRIVCFGR), reserved bits, accesses narrower
//! than a word, which section 64.7 rules out, accesses with RTCAPBEN clear or
//! while BDRST holds the domain in reset, and writes with DBP clear.
// TODO: measure on hardware: whether a write without DBP is ignored.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const FLTCR: u32 = 0x0C;
    pub const ATCR1: u32 = 0x10;
    pub const ATSEEDR: u32 = 0x14;
    pub const ATOR: u32 = 0x18;
    pub const ATCR2: u32 = 0x1C;
    pub const SECCFGR: u32 = 0x20;
    pub const PRIVCFGR: u32 = 0x24;
    pub const IER: u32 = 0x2C;
    pub const SR: u32 = 0x30;
    pub const MISR: u32 = 0x34;
    pub const SMISR: u32 = 0x38;
    pub const SCR: u32 = 0x3C;
    pub const COUNT1R: u32 = 0x40;
    pub const ERCFGR: u32 = 0x54;
    pub const BKP0R: u32 = 0x100;
    pub const BKP31R: u32 = 0x17C;
}

/// The bits of tamper inputs 1 to 8 in TAMP_CR1, TAMP_IER and TAMP_SCR, and in
/// TAMP_CR2 for TAMPxNOER. Sections 64.7.1, 64.7.2, 64.7.11 and 64.7.15.
pub const TAMP: u32 = 0xFF;
/// The bits of internal tampers 1 to 13 in TAMP_CR3, which has no 4 and 10.
/// Section 64.7.3.
pub const ITAMP_NOER: u32 = 0x1DF7;
/// Their bits in TAMP_CR1, TAMP_IER and TAMP_SCR.
pub const ITAMP: u32 = ITAMP_NOER << 16;
/// The bit of internal tamper 3, the LSE's clock security system, there.
pub const ITAMP3: u32 = 1 << 18;
/// The bit of internal tamper 5, the calendar's overflow, there.
pub const ITAMP5: u32 = 1 << 20;
/// Those of internal tampers 7, 12 and 13, ADC4's watchdogs, there.
pub const ITAMP_ADC4: u32 = 1 << 22 | 0b11 << 27;
// TAMP_CR2, section 64.7.2.
/// TAMP1MSK to TAMP3MSK.
pub const TAMPMSK: u32 = 0b111 << 16;
pub const BKBLOCK: u32 = 1 << 22;
pub const BKERASE: u32 = 1 << 23;
const CR2_BITS: u32 = TAMP << 24 | TAMPMSK | TAMP;
/// Section 64.7.4.
const FLTCR_BITS: u32 = 0xFF;
/// TAMP_ATCR1 after a backup domain reset. Section 64.7.5.
pub const ATCR1_RESET: u32 = 0x0007_0000;
// TAMP_SECCFGR, section 64.7.9.
pub const TAMPSEC: u32 = 1 << 31;
pub const BHKLOCK: u32 = 1 << 30;
pub const CNT1SEC: u32 = 1 << 15;
/// BKPWSEC and BKPRWSEC, which are from 0 to 32.
const ZONES: u32 = 0x00FF_00FF;
const ZONE_MAX: u32 = 32;
/// ERCFG0, section 64.7.17: the backup SRAM is one of the secrets that a tamper
/// erases.
pub const ERCFG0: u32 = 1 << 0;
/// The backup registers that BHKLOCK locks.
const BOOT_KEY: usize = 8;

const RESERVED: &str = "setting a reserved bit of a register of TAMP";

/// TAMP's registers, with their reset values after a backup domain reset.
pub const REGISTERS: &[ModelledRegister] = &{
    const OTHERS: [ModelledRegister; 17] = [
        ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
        ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
        ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
        ModelledRegister { name: "FLTCR", offset: reg::FLTCR, reset: Some(0) },
        ModelledRegister { name: "ATCR1", offset: reg::ATCR1, reset: Some(ATCR1_RESET) },
        ModelledRegister { name: "ATSEEDR", offset: reg::ATSEEDR, reset: Some(0) },
        ModelledRegister { name: "ATOR", offset: reg::ATOR, reset: Some(0) },
        ModelledRegister { name: "ATCR2", offset: reg::ATCR2, reset: Some(0) },
        ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
        ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
        ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
        ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
        ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
        ModelledRegister { name: "SMISR", offset: reg::SMISR, reset: Some(0) },
        ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
        ModelledRegister { name: "COUNT1R", offset: reg::COUNT1R, reset: Some(0) },
        ModelledRegister { name: "ERCFGR", offset: reg::ERCFGR, reset: Some(0) },
    ];
    const BACKUP: [&str; 32] = [
        "BKP0R", "BKP1R", "BKP2R", "BKP3R", "BKP4R", "BKP5R", "BKP6R", "BKP7R", "BKP8R", "BKP9R",
        "BKP10R", "BKP11R", "BKP12R", "BKP13R", "BKP14R", "BKP15R", "BKP16R", "BKP17R", "BKP18R",
        "BKP19R", "BKP20R", "BKP21R", "BKP22R", "BKP23R", "BKP24R", "BKP25R", "BKP26R", "BKP27R",
        "BKP28R", "BKP29R", "BKP30R", "BKP31R",
    ];
    let mut registers = [OTHERS[0]; OTHERS.len() + BACKUP.len()];
    let mut i = 0;
    while i < registers.len() {
        registers[i] = match i.checked_sub(OTHERS.len()) {
            None => OTHERS[i],
            Some(x) => {
                let offset = reg::BKP0R + 4 * x as u32;
                ModelledRegister { name: BACKUP[x], offset, reset: Some(0) }
            }
        };
        i += 1;
    }
    registers
};

/// The registers that the backup domain's reset resets.
#[derive(Clone, Copy, Debug, Default)]
struct Regs {
    cr1: u32,
    cr2: u32,
    cr3: u32,
    fltcr: u32,
    seccfgr: u32,
    ier: u32,
    count: u32,
    ercfgr: u32,
    backup: [u32; 32],
}

/// TAMP.
struct Tamp {
    base: u32,
    names: Names,
    gate: Gate,
    regs: Regs,
    /// The last reset of the backup domain seen.
    domain_reset_at: Time,
}

pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let gate = cx.gate(&description.name);
    let names = Names::new(description);
    let (regs, domain_reset_at) = (Regs::default(), Time::ZERO);
    cx.add(description, Tamp { base: description.base, names, gate, regs, domain_reset_at });
}

/// TAMP refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// TAMP_COUNT1R after another write to it at `count`.
///
/// Section 64.7.16: it "does not roll-over and freezes upon reaching its
/// maximum value", whose overflow is internal tamper 8.
fn count_next(count: u32) -> Result<u32, PeripheralFault> {
    match count.checked_add(1) {
        Some(next) => Ok(next),
        None => refused("a write to TAMP_COUNT1R at its maximum, which is internal tamper 8"),
    }
}

impl Regs {
    /// Whether BHKLOCK keeps firmware from backup register `x`.
    fn is_locked(&self, x: usize) -> bool {
        self.seccfgr & BHKLOCK != 0 && x < BOOT_KEY
    }

    fn cr1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(ITAMP | TAMP) != 0 {
            return refused(RESERVED);
        }
        if value & TAMP != 0 {
            return refused("the tamper inputs (TAMP_CR1 TAMPxE)");
        }
        if value & ITAMP5 != 0 {
            return refused("internal tamper 5, the calendar's overflow (TAMP_CR1 ITAMP5E)");
        }
        if value & ITAMP_ADC4 != 0 {
            return refused(
                "internal tampers 7, 12 and 13, ADC4's watchdogs (TAMP_CR1 ITAMP7E, 12E and 13E)",
            );
        }
        self.cr1 = value;
        Ok(())
    }

    fn cr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & (BKERASE | BKBLOCK) != 0 {
            return refused(
                "erasing or blocking the backup registers and SRAM2 (TAMP_CR2 BKERASE, BKBLOCK)",
            );
        }
        if value & !CR2_BITS != 0 {
            return refused(RESERVED);
        }
        self.masks_check(value, self.ier)?;
        self.cr2 = value;
        Ok(())
    }

    /// Section 64.4.11: "Setting TAMPxIE is not allowed when the corresponding
    /// TAMPxMSK is set."
    fn masks_check(&self, cr2: u32, ier: u32) -> Result<(), PeripheralFault> {
        if (cr2 & TAMPMSK) >> 16 & ier != 0 {
            return refused(
                "TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed",
            );
        }
        Ok(())
    }

    /// Write TAMP_SECCFGR. TAMPSEC and CNT1SEC "cannot be written" with
    /// TrustZone off, and BHKLOCK "can only be written to 1".
    fn seccfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(TAMPSEC | BHKLOCK | CNT1SEC | ZONES) != 0 {
            return refused(RESERVED);
        }
        if value & 0xFF > ZONE_MAX || value >> 16 & 0xFF > ZONE_MAX {
            return refused("a protection zone past the backup registers (TAMP_SECCFGR)");
        }
        self.seccfgr = self.seccfgr & BHKLOCK | value & (BHKLOCK | ZONES);
        Ok(())
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.cr1_write(value)?,
            reg::CR2 => self.cr2_write(value)?,
            reg::CR3 if value & !ITAMP_NOER != 0 => return refused(RESERVED),
            reg::CR3 => self.cr3 = value,
            reg::FLTCR if value & !FLTCR_BITS != 0 => return refused(RESERVED),
            reg::FLTCR => self.fltcr = value,
            reg::ATCR1 if value != ATCR1_RESET => {
                return refused("active tamper detection (TAMP_ATCR1)");
            }
            reg::ATCR2 if value != 0 => return refused("active tamper detection (TAMP_ATCR2)"),
            reg::ATSEEDR => return refused("active tamper detection (TAMP_ATSEEDR)"),
            reg::SECCFGR => self.seccfgr_write(value)?,
            reg::PRIVCFGR if value != 0 => {
                return refused("privileged access only to TAMP (TAMP_PRIVCFGR)");
            }
            reg::IER | reg::SCR if value & !(ITAMP | TAMP) != 0 => return refused(RESERVED),
            reg::IER => {
                self.masks_check(self.cr2, value)?;
                self.ier = value;
            }
            reg::COUNT1R => self.count = count_next(self.count)?,
            reg::ERCFGR if value & !ERCFG0 != 0 => return refused(RESERVED),
            reg::ERCFGR => self.ercfgr = value,
            reg::BKP0R..=reg::BKP31R => {
                let x = ((offset - reg::BKP0R) / 4) as usize;
                if !self.is_locked(x) {
                    self.backup[x] = value;
                }
            }
            // Read-only, or with nothing to clear or change.
            _ => {}
        }
        Ok(())
    }
}

impl Tamp {
    /// Tell RCC whether internal tamper 3 is enabled.
    fn publish(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().lse_tamper = self.regs.cr1 & ITAMP3 != 0;
    }

    /// Catch up with RCC, and give the offset of the register that `addr` has.
    fn check(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("TAMP with its clock disabled in RCC_APB3ENR (RTCAPBEN)");
        }
        let domain = cx.shared::<Shared>().rtc;
        if domain.reset_at != self.domain_reset_at {
            self.domain_reset_at = domain.reset_at;
            self.regs = Regs::default();
        }
        if domain.held {
            return refused("an access to TAMP while RCC_BDCR's BDRST holds it in reset");
        }
        let offset = addr - self.base;
        if !REGISTERS.iter().any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to TAMP narrower than a word");
        }
        Ok(offset)
    }
}

impl MemoryMapped for Tamp {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        let regs = &self.regs;
        Ok(match offset {
            reg::CR1 => regs.cr1,
            reg::CR2 => regs.cr2,
            reg::CR3 => regs.cr3,
            reg::FLTCR => regs.fltcr,
            reg::ATCR1 => ATCR1_RESET,
            reg::SECCFGR => regs.seccfgr,
            reg::IER => regs.ier,
            reg::COUNT1R => regs.count,
            reg::ERCFGR => regs.ercfgr,
            reg::BKP0R..=reg::BKP31R => {
                let x = ((offset - reg::BKP0R) / 4) as usize;
                if regs.is_locked(x) { 0 } else { regs.backup[x] }
            }
            // Write-only, or with nothing to show.
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check(addr, size, cx)?;
        if !cx.shared::<Shared>().dbp {
            return refused("a write to TAMP while PWR_DBPR's DBP is clear");
        }
        self.regs.write(offset, value)?;
        self.publish(cx);
        Ok(())
    }
}

/// Nothing here changes over time.
impl Peripheral for Tamp {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Sections 64.7.1 to 64.7.18: "System reset: not affected".
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cause == Reset::PowerOn {
            self.regs = Regs::default();
        }
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
