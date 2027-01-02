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
//! Who reaches the SRAMs, the other memories and the securable peripherals goes
//! by the GTZC: see [`crate::gtzc`]. What it makes privileged is so with
//! TrustZone off too, and then has the same firewall in front of it.
//!
//! The peripherals that are TrustZone-aware decide themselves, for each of
//! their registers or bits: see `aware`, `crate::tamp::u5` and
//! [`crate::dma::u5`], where each channel has its rights.
//!
//! # Not modelled
//!
//! A fault while TZEN is set:
//!
//! - an access to a delay block that is not Secure and privileged, as no
//!   document says what becomes of it
//! - the root security services (RSS) at 0x0FF8_0000
//! - firmware that sets TZEN: the core cannot get another state once it is
//!   built

use microsim_arm::v8m;
use microsim_arm::v8m::{Attribute, Idau, Purpose};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Rights, Size};

use self::aware::Aware;
use crate::front::{Filter, Front};
use crate::gtzc::{self, Source};
use crate::memory_map::{SRAM1_PAGE, SRAM1_PAGES, SRAM2_PAGE_1, sram3_pages, sram5_pages};
use crate::ramcfg::access::{SRAM1, SRAM2, SRAM3, SRAM4, SRAM5, regions};
use crate::ramcfg::ecc;
use crate::{Context, Description, PeripheralDescription, Shared, backup_sram, gfxmmu};

pub(crate) mod aware;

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
pub(crate) fn idau(addr: u32, _: Purpose) -> Idau {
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
    let names = SRAM1_PAGES.into_iter();
    let sram1 = names.zip((chip.ram.0..chip.ram.0 + chip.ram.1).step_by(SRAM1_PAGE as usize));
    let sram2 = chip
        .sram2
        .into_iter()
        .flat_map(|(base, _)| [("sram2 page 1", base), ("sram2 page 2", base + SRAM2_PAGE_1)]);
    let on_c_bus = chip.family.memory_map.sram_alias;
    for (name, base) in sram1.chain(sram2).chain(sram3_pages(chip)).chain(sram5_pages(chip)) {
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

/// What becomes of the accesses to a peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Policy {
    /// They reach it. It looks at them itself, or nothing restricts them.
    Open,
    /// The TZSC says which do.
    Securable(Source),
    /// The same, and it has a memory, which the GTZC protects too.
    WithMemory(Source),
    /// The same, and it has the virtual buffers of the GFXMMU, which the TZSC
    /// secures on their own.
    WithBuffers(Source),
    /// It is the model of an SRAM, which the GTZC protects.
    Memory,
    /// It has rules for each of its bits: see [`aware`].
    Aware(Aware),
    /// Those that are Secure and privileged do. The others are a fault, as no
    /// document says what becomes of them.
    Trusted,
}

/// The policy for `peripheral`, with TrustZone on or not. Table 5 lists those
/// that are TrustZone-aware, which with TrustZone off do as without it. The
/// ICACHE and DCACHE1 are too, but the TZSC has their registers (note 1 of
/// table 4).
fn policy(peripheral: &PeripheralDescription, has_trustzone: bool) -> Policy {
    if let Some(aware) = Aware::of(peripheral, has_trustzone) {
        return Policy::Aware(aware);
    }
    let securable = gtzc::securable(&peripheral.name);
    match peripheral.kind.as_str() {
        "octospi" | "hspi" => securable.map_or(Policy::Open, Policy::WithMemory),
        "gfxmmu" => securable.map_or(Policy::Open, Policy::WithBuffers),
        "dlyb" if has_trustzone => Policy::Trusted,
        _ => securable.map_or(Policy::Open, Policy::Securable),
    }
}

/// The first address of the external memories: table 3.
const EXTERNAL: u32 = 0x6000_0000;

/// Takes the accesses to a peripheral at either of its addresses, and has its
/// model see those that may reach it, outside the secure alias.
struct Firewall {
    policy: Policy,
    has_trustzone: bool,
    base: u32,
}

impl Firewall {
    /// Whether the access of `size` to `addr`, which `reads` or writes, reaches
    /// the model. If not, it reads 0 or changes nothing.
    fn passes(
        &self,
        addr: u32,
        size: Size,
        reads: bool,
        cx: &mut BusCx,
    ) -> Result<bool, PeripheralFault> {
        let rights = cx.rights();
        // Nothing else is refused with TrustZone off, which is the usual case.
        if !self.has_trustzone && rights.privileged {
            return Ok(true);
        }
        match self.policy {
            Policy::Trusted if rights != Rights::ALL => Err(PeripheralFault::Unmodelled {
                what: "a Non-secure or unprivileged access to a delay block, of which no document \
                       says who may make it,",
            }),
            Policy::Open | Policy::Aware(_) | Policy::Trusted => Ok(true),
            Policy::Memory => Ok(memory_passes(addr, cx)),
            Policy::WithMemory(_) if addr >= EXTERNAL => {
                let passes = memory_passes(addr, cx);
                if !passes && reads && size == Size::Half && !cx.outside() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a halfword read by the core, which may be a fetch, from external \
                               memory that the GTZC protects from it",
                    });
                }
                Ok(passes)
            }
            Policy::Securable(source)
            | Policy::WithMemory(source)
            | Policy::WithBuffers(source) => {
                let is_buffer =
                    matches!(self.policy, Policy::WithBuffers(_)) && gfxmmu::is_virtual(addr);
                let source = if is_buffer { gtzc::GFXMMU_MEMORY } else { source };
                let verdict = cx.shared::<Shared>().u5.gtzc.peripheral(source, rights);
                Ok(gtzc::passes(verdict, source, cx))
            }
        }
    }
}

/// Whether the GTZC lets the access to `addr`, outside the secure aliases,
/// reach the memory there.
fn memory_passes(addr: u32, cx: &mut BusCx) -> bool {
    let found = cx.shared::<Shared>().u5.gtzc.memory(addr, cx.rights());
    found.is_none_or(|(source, verdict)| gtzc::passes(verdict, source, cx))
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
        if let Policy::Aware(aware) = self.policy {
            return aware.read(inner, (self.base, addr - self.base), size, cx);
        }
        if self.passes(addr, size, true, cx)? { inner.read(addr, size, cx) } else { Ok(0) }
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
        if let Policy::Aware(aware) = self.policy {
            return aware.write(inner, (self.base, addr - self.base), size, value, cx);
        }
        if self.passes(addr, size, false, cx)? {
            inner.write(addr, size, value, cx)
        } else {
            Ok(())
        }
    }

    fn reset_alone(&mut self, cx: &mut BusCx) {
        if let Policy::Aware(aware) = self.policy {
            aware.reset(cx);
        }
    }
}

/// Give `peripheral` its firewall, if it needs one, and with TrustZone on its
/// secure alias. If the registers belong to the model of another, as the common
/// ones of the ADC do, that gives them their alias with [`Context::claim`].
pub(crate) fn firewall_add(peripheral: &PeripheralDescription, cx: &mut Context) {
    let Some(id) = cx.builder.find(&peripheral.name) else { return };
    if cx.trustzone {
        let blocks = peripheral.blocks.iter();
        for (first, last) in blocks.filter_map(|&(first, last)| alias(first).zip(alias(last))) {
            cx.builder.claim(id, first, last);
        }
    }
    let policy = policy(peripheral, cx.trustzone);
    if policy == Policy::Open && !cx.trustzone {
        return;
    }
    let filter = Firewall { policy, has_trustzone: cx.trustzone, base: peripheral.base };
    cx.builder.wrap(id, |inner| Front { inner, filter });
}

// ---- the SRAMs ----

/// Takes the accesses that an SRAM refuses, at any of its addresses.
struct Srams;

impl Srams {
    /// Take the access to `addr`, which reads 0 or changes nothing.
    fn refuse(addr: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match memory_passes(canonical(addr), cx) {
            false => Ok(()),
            true => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }
}

impl MemoryMapped for Srams {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Srams::refuse(addr, cx).map(|()| 0)
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Srams::refuse(addr, cx)
    }
}

impl Peripheral for Srams {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// Have the accesses that the SRAMs of `chip` refuse, as the GTZC has them do,
/// answered as those to a protected peripheral.
pub(crate) fn srams_add(chip: &Description, cx: &mut Context) {
    // SRAM2 and SRAM3 with ECC and the backup SRAM have models, which take the
    // accesses that the memory does not.
    let regions = regions(chip);
    let mut without_model =
        vec![(&regions[SRAM1][..], true), (&regions[SRAM4], false), (&regions[SRAM5], true)];
    if !ecc::is_on(SRAM2, &cx.options) {
        without_model.push((&regions[SRAM2], true));
    }
    let sram3 = match &regions[SRAM3][..] {
        [.., _] if ecc::is_on(SRAM3, &cx.options) => {
            &regions[SRAM3][ecc::SRAM3_ECC_PAGES..regions[SRAM3].len() - 1]
        }
        all => all,
    };
    without_model.push((sram3, true));
    let (sram1, _) = chip.ram;
    let on_c_bus = chip.family.memory_map.sram_alias;
    let mut claims = Vec::new();
    for (regions, has_alias) in without_model {
        for &(base, size) in regions {
            let code = on_c_bus.filter(|_| has_alias).map(|start| start + (base - sram1));
            for first in [Some(base), code].into_iter().flatten() {
                let secure = alias(first).filter(|_| cx.trustzone);
                claims.extend([Some(first), secure].into_iter().flatten().map(|at| (at, size)));
            }
        }
    }
    let id = cx.builder.unmapped("SRAM", Srams);
    for (first, size) in claims {
        cx.builder.claim(id, first, first + (size - 1));
    }
    let [sram3, check_bits] = ecc::SRAM3_MODELS;
    for name in ["SRAM2", sram3, check_bits, backup_sram::NAME] {
        let Some(id) = cx.builder.find(name) else { continue };
        let filter = Firewall { policy: Policy::Memory, has_trustzone: cx.trustzone, base: 0 };
        cx.builder.wrap(id, |inner| Front { inner, filter });
    }
}

#[cfg(test)]
mod aware_tests;
#[cfg(test)]
mod backup_tests;
#[cfg(test)]
mod dma_tests;
#[cfg(test)]
pub(crate) mod tests;
