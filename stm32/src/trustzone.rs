//! What a chip with TrustZone on has around its peripherals: RM0456 rev 7
//! chapter 3.
//!
//! The option TZEN, which a test sets with
//! [`Config::option`](crate::Config::option), gives the core its Secure state,
//! in which it starts at the address in SECBOOTADD0.
//!
//! The flash, the SRAMs and the peripherals have a second address each, their
//! secure alias. The implementation defined attribution unit has it as Secure,
//! and Non-secure callable, whatever the SAU says. An alias shows the same
//! memory or registers, and says nothing of who may reach them: that goes by
//! the rights of the access.
//!
//! The options SECWM1_PSTRT to SECWM2_PEND say which pages of the flash are
//! secure, all of them as shipped, and FLASH_SECBB1R1 and FLASH_SECBB2R1 add
//! others. Each Security state reaches its own pages alone (section 7.5), and
//! Secure code has registers of its own to program them. HDP1EN to HDP2_PEND
//! have hide protection, and BOOT_LOCK keeps SECBOOTADD0.
//!
//! # Not modelled
//!
//! A fault while TZEN is set:
//!
//! - an access to an SRAM that is not Secure and privileged. After a reset, the
//!   SRAMs take no other (section 5.4.6), and the GTZC, which can change that,
//!   has no model
//! - an access to a TrustZone-aware peripheral that is not Secure and
//!   privileged, and any to its registers that say what is secure or privileged
//! - any access to the DMAs, SDMMC1 and OCTOSPI1, whose own accesses, or those
//!   to the memory behind them, go by the GTZC
//! - the root security services (RSS) at 0x0FF8_0000
//! - firmware that sets TZEN: the core cannot get another state once it is
//!   built

use microsim_arm::v8m;
use microsim_arm::v8m::{Attribute, Idau};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    Allowed, Block, BusCx, MemoryMapped, MemoryRequest, Partition, Peripheral, Reset, Rights, Size,
};

use crate::front::{Filter, Front};
use crate::memory_map::{SRAM1_PAGE, SRAM2_PAGE_1};
use crate::ramcfg::access::SRAM2;
use crate::ramcfg::ecc;
use crate::{Context, Description, Names, PeripheralDescription, backup_sram};

/// Whether the option bytes `words` of `chip` turn TrustZone on.
pub(crate) fn is_on(chip: &Description, words: &[u32]) -> bool {
    let mut options = chip.options.iter().zip(words);
    options.any(|(word, value)| {
        word.fields.iter().any(|field| field.name == "TZEN" && value & field.mask() != 0)
    })
}

/// The implementation defined attribution unit: section 2.2 and table 3.
///
/// It "provides a first memory partition as nonsecure or nonsecure callable
/// attributes". The second are those of the secure aliases.
// TODO: find out on hardware which region numbers TT reports. No document gives
// them.
pub(crate) fn idau(addr: u32) -> Idau {
    let attribute =
        if canonical(addr) == addr { Attribute::NonSecure } else { Attribute::NonSecureCallable };
    Idau { attribute, region: None }
}

/// The address outside the secure aliases of what is at `addr`.
pub(crate) fn canonical(addr: u32) -> u32 {
    addr - offset(addr)
}

/// How far the secure alias that `addr` is in is above what it shows, or 0.
fn offset(addr: u32) -> u32 {
    match addr {
        0x0C00_0000..=0x0FFF_FFFF => CODE_OFFSET,
        0x3000_0000..=0x3FFF_FFFF | 0x5000_0000..=0x5FFF_FFFF => OFFSET,
        _ => 0,
    }
}

/// How far the secure aliases are above what they show, in the code area and
/// elsewhere.
const CODE_OFFSET: u32 = 0x0400_0000;
const OFFSET: u32 = 0x1000_0000;

/// Where the secure alias of `addr` is, if it has one.
pub(crate) fn alias(addr: u32) -> Option<u32> {
    match addr {
        0x0800_0000..=0x0BFF_FFFF => Some(addr + CODE_OFFSET),
        0x2000_0000..=0x2FFF_FFFF | 0x4000_0000..=0x4FFF_FFFF => Some(addr + OFFSET),
        _ => None,
    }
}

/// The config of `core` on a chip whose option bytes have SECBOOTADD0 in the
/// word `boot`.
///
/// Section 2.2: "Up to eight SAU configurable regions are available".
pub(crate) fn core(core: v8m::Config, boot: u32) -> v8m::Config {
    let security = v8m::Security::Secure { sau_regions: 8, idau };
    v8m::Config { security, init_vtor: boot & !0x7F, ..core }
}

/// Show the flash and the SRAMs of `chip` at their secure aliases too.
pub(crate) fn memories_alias(chip: &Description, cx: &mut Context) {
    cx.secure_alias("flash", chip.flash.0);
    let names = ["ram", "sram1 page 2", "sram1 page 3"].into_iter();
    let sram1 = names.zip((chip.ram.0..chip.ram.0 + chip.ram.1).step_by(SRAM1_PAGE as usize));
    let sram2 = chip
        .sram2
        .into_iter()
        .flat_map(|(base, _)| [("sram2 page 1", base), ("sram2 page 2", base + SRAM2_PAGE_1)]);
    let on_c_bus = chip.family.memory_map.sram_alias;
    for (name, base) in sram1.chain(sram2) {
        cx.secure_alias(name, base);
        if let Some(start) = on_c_bus {
            cx.secure_alias(name, start + (base - chip.ram.0));
        }
    }
    if let Some((base, _)) = chip.sram4 {
        cx.secure_alias("sram4", base);
    }
}

// ---- the peripherals ----

/// What becomes of the accesses to a peripheral while TZEN is set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Policy {
    /// They reach it. A securable peripheral is neither secure nor privileged
    /// after a reset (section 3.5.4), and the flash looks at them itself.
    Open,
    /// Those that are Secure and privileged do.
    Trusted,
    /// The same, for the model of an SRAM.
    Sram,
    /// None does, for this reason.
    Refused(&'static str),
}

/// The policy for a peripheral of `kind`. Table 5 lists those that are
/// TrustZone-aware. The ICACHE and DCACHE1 are too, but the TZSC has their
/// registers (note 1 of table 4).
fn policy(kind: &str) -> Policy {
    match kind {
        "dbgmcu" | "exti" | "gpio" | "lpgpio" | "otfdec" | "pwr" | "rcc" | "rtc" | "syscfg"
        | "tamp" => Policy::Trusted,
        "gpdma" | "lpdma" => {
            Policy::Refused("a DMA with TrustZone on, whose channels are secure or not,")
        }
        "sdmmc" => Policy::Refused("SDMMC1 with TrustZone on, whose DMA is secure or not,"),
        "octospi" => Policy::Refused("OCTOSPI1 with TrustZone on, whose memory the GTZC protects,"),
        _ => Policy::Open,
    }
}

/// Takes the accesses at either address of a peripheral, and has its model see
/// that outside the secure alias.
struct Firewall {
    policy: Policy,
    base: u32,
    names: Names,
}

impl Firewall {
    /// Why the access to `addr` does not reach the model, if so.
    fn check(&self, addr: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let what = match self.policy {
            Policy::Refused(what) => what,
            Policy::Trusted if cx.rights() != Rights::ALL => {
                "a Non-secure or unprivileged access to a TrustZone-aware peripheral"
            }
            Policy::Trusted if self.is_about_rights(addr) => {
                "a register that says what is secure or privileged, with TrustZone on,"
            }
            Policy::Sram if cx.rights() != Rights::ALL => SRAM_REFUSES,
            Policy::Open | Policy::Trusted | Policy::Sram => return Ok(()),
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Whether the register at `addr` is about what is secure or privileged:
    /// a SECCFGR, a PRIVCFGR, SYSCFG_CSLCKR, or an SMISR, which has the
    /// interrupts of Secure code.
    fn is_about_rights(&self, addr: u32) -> bool {
        let Some(name) = addr.checked_sub(self.base).and_then(|offset| self.names.at(offset))
        else {
            return false;
        };
        ["SECCFGR", "PRIVCFGR", "CSLCKR", "SMISR"].iter().any(|start| name.starts_with(start))
    }
}

impl Filter for Firewall {
    fn read(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let addr = canonical(addr);
        self.check(addr, cx)?;
        inner.read(addr, size, cx)
    }

    fn write(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let addr = canonical(addr);
        self.check(addr, cx)?;
        inner.write(addr, size, value, cx)
    }
}

/// Give `peripheral` its secure alias and its firewall. If the registers belong
/// to the model of another, as the common ones of the ADC do, that gives them
/// their alias with [`Context::claim`].
pub(crate) fn firewall_add(peripheral: &PeripheralDescription, cx: &mut Context) {
    let Some(id) = cx.builder.find(&peripheral.name) else { return };
    for (first, last) in
        peripheral.blocks.iter().filter_map(|&(first, last)| alias(first).zip(alias(last)))
    {
        cx.builder.claim(id, first, last);
    }
    let filter = Firewall {
        policy: policy(&peripheral.kind),
        base: peripheral.base,
        names: Names::new(peripheral),
    };
    cx.builder.wrap(id, |inner| Front { inner, filter });
}

// ---- the SRAMs ----

/// The regions of the SRAMs of `chip`: base and size.
fn sram_regions(chip: &Description) -> Vec<(u32, u32)> {
    let (sram1, size) = chip.ram;
    let pages = (sram1..sram1 + size).step_by(SRAM1_PAGE as usize);
    let mut regions: Vec<_> =
        pages.map(|base| (base, SRAM1_PAGE.min(sram1 + size - base))).collect();
    if let Some((base, size)) = chip.sram2 {
        regions.extend([(base, SRAM2_PAGE_1), (base + SRAM2_PAGE_1, size - SRAM2_PAGE_1)]);
    }
    regions.extend(chip.sram4);
    regions.extend(chip.backup_sram);
    regions
}

/// The rules of the SRAMs as after a reset. Section 5.4.6: the GTZC makes
/// "these internal memories block secure and privileged by default", and the
/// backup SRAM too.
struct Srams {
    regions: Vec<(u32, u32)>,
    is_told: bool,
}

/// Why an access that an SRAM refuses is a fault.
const SRAM_REFUSES: &str =
    "a Non-secure or unprivileged access to an SRAM, which the GTZC has to permit,";

impl MemoryMapped for Srams {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: SRAM_REFUSES })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: SRAM_REFUSES })
    }
}

impl Peripheral for Srams {
    fn poll(&mut self, cx: &mut BusCx) {
        if std::mem::replace(&mut self.is_told, true) {
            return;
        }
        let trusted = Allowed::by(|rights| rights == Rights::ALL);
        for &(addr, size) in &self.regions {
            let blocks = vec![Block { data: trusted, code: trusted }];
            cx.memory(MemoryRequest::Partition {
                addr,
                partition: Some(Partition { size, blocks }),
            });
        }
    }

    /// The rules are those of after a reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// Have the SRAMs of `chip` take only Secure and privileged accesses.
pub(crate) fn srams_add(chip: &Description, cx: &mut Context) {
    let regions = sram_regions(chip);
    // SRAM2 with ECC and the backup SRAM have models, which take the accesses
    // that the memory does not.
    let has_model = |base| {
        let is_in = |(first, size): (u32, u32)| (first..first + size).contains(&base);
        ecc::is_on(SRAM2, &cx.options) && chip.sram2.is_some_and(is_in)
            || chip.backup_sram.is_some_and(is_in)
    };
    let (sram1, _) = chip.ram;
    let on_c_bus = chip.family.memory_map.sram_alias;
    let mut claims = Vec::new();
    for &(base, size) in regions.iter().filter(|&&(base, _)| !has_model(base)) {
        let is_sram4 = chip.sram4.is_some_and(|(sram4, _)| sram4 == base);
        let code = on_c_bus.filter(|_| !is_sram4).map(|start| start + (base - sram1));
        for first in [Some(base), code].into_iter().flatten() {
            claims.extend([Some(first), alias(first)].into_iter().flatten().map(|at| (at, size)));
        }
    }
    let id = cx.builder.unmapped("SRAM", Srams { regions, is_told: false });
    for (first, size) in claims {
        cx.builder.claim(id, first, first + (size - 1));
    }
    for name in ["SRAM2", backup_sram::NAME] {
        let Some(id) = cx.builder.find(name) else { continue };
        let filter = Firewall { policy: Policy::Sram, base: 0, names: Names::default() };
        cx.builder.wrap(id, |inner| Front { inner, filter });
    }
}

#[cfg(test)]
mod tests;
