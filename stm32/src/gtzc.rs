//! The global TrustZone controllers of the STM32U5: RM0456 rev 7 chapter 5.
//!
//! GTZC1 and GTZC2 say who reaches the peripherals and the memories, which the
//! chip asks through [`State`]:
//!
//! - a TZSC ([`tzsc`]) makes each securable peripheral secure or privileged,
//!   and has watermarks for the external memories and the backup SRAM
//! - an MPCBB ([`mpcbb`]) does the same for each block of 512 bytes of an SRAM
//! - a TZIC ([`tzic`]) has a flag and an interrupt for each illegal access
//!
//! What is secure takes Secure accesses alone. An SRAM block or a part of a
//! watermarked memory that is not secure takes Non-secure ones alone, unless
//! SRWILADIS of the MPCBB lets Secure data accesses through. Any other access
//! is illegal: it reads 0 or changes nothing, and the TZIC hears of it. The
//! same becomes of an unprivileged access to what is privileged, but without a
//! word to the TZIC (section 5.4.2). A fetch that an SRAM refuses stops the
//! run.
//!
//! With TrustZone off, nothing is secure and what is privileged works the same
//! (section 3.5.7). The TZIC and the watermarks then do nothing: section 5.4.6
//! has the second "not accessible".
//!
//! # Not modelled
//!
//! A fault:
//!
//! - an illegal access while the TZIC has no clock. No document says whether
//!   its flag is set
//! - a halfword that the core may not read from an external memory. A fetch
//!   looks the same to the model, and is a bus error on the chip
//! - the registers of memories that the chip does not have, reserved bits, and
//!   accesses to the registers narrower than a word
// TODO: measure on hardware:
//
// - whether a write that a rule cuts to some of its bits is an illegal access,
//   which it is not here
// - whether SRLOCK of one sub-region locks the other, which it does not here
// - whether a watermark register reads the length after its saturation, as here

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{Allowed, Block, BusCx, Partition, Rights, Signal, Size};

use crate::octospi::{WINDOW_SIZE, WINDOWS, hspi};
use crate::{Description, Shared};

pub mod mpcbb;
pub mod tzic;
pub mod tzsc;

/// What becomes of an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Verdict {
    /// It is made.
    Open,
    /// It reads 0 or changes nothing.
    Denied,
    /// The same, and it is an illegal access, of which the TZIC hears.
    Illegal,
}

// ---- the sources ----

/// What an illegal access was to: a bit of a register of a TZIC.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Source {
    /// Which of IER1 to IER4 of GTZC1's TZIC, from 0, or IER1 or IER2 of
    /// GTZC2's, from [`GTZC2`].
    register: usize,
    bit: u32,
}

/// The number of the first register of GTZC2's TZIC, after the four of GTZC1's.
pub(crate) const GTZC2: usize = 4;
/// The registers of both TZICs.
const REGISTERS: usize = 6;

const fn source(register: usize, bit: u32) -> Source {
    Source { register, bit }
}

pub(crate) const FLASH_REGISTERS: Source = source(3, 1);
pub(crate) const FLASH_MEMORY: Source = source(3, 2);
/// The virtual buffers.
pub(crate) const GFXMMU_MEMORY: Source = source(2, 24);
const OCTOSPI1_MEMORY: Source = source(3, 16);
/// For MPCWM2 and MPCWM3.
const FSMC_MEMORY: Source = source(3, 17);
const OCTOSPI2_MEMORY: Source = source(3, 19);
const HSPI1_MEMORY: Source = source(3, 20);
const BACKUP_SRAM: Source = source(3, 18);
pub(crate) const SRAM1: Source = source(3, 24);
pub(crate) const SRAM2: Source = source(3, 26);
const SRAM3: Source = source(3, 28);
const SRAM4: Source = source(5, 24);
const SRAM5: Source = source(3, 30);
pub(crate) const GPDMA1: Source = source(3, 0);
pub(crate) const LTDC: Source = source(1, 9);
/// Of the OTG_FS or the OTG_HS.
pub(crate) const OTG: Source = source(2, 10);
pub(crate) const UCPD1: Source = source(0, 19);
pub(crate) const OTFDEC1: Source = source(3, 3);
pub(crate) const OTFDEC2: Source = source(3, 4);
pub(crate) const SYSCFG: Source = source(5, 0);
pub(crate) const RTC: Source = source(5, 1);
pub(crate) const TAMP: Source = source(5, 2);
pub(crate) const PWR: Source = source(5, 3);
pub(crate) const RCC: Source = source(5, 4);
pub(crate) const LPDMA1: Source = source(5, 5);
pub(crate) const EXTI: Source = source(5, 6);

/// The sources, each with the peripheral that a chip has it with: sections
/// 5.7.1 to 5.7.4, 5.10.1 and 5.10.2. A peripheral's registers come before the
/// memory that is behind it. The registers 1 to 3 of GTZC1, and 1 of GTZC2,
/// have the securable peripherals, in the order of the TZSC (sections 5.6.2 to
/// 5.6.4 and 5.9.2).
const SOURCES: &[(&str, Source)] = &[
    ("TIM2", source(0, 0)),
    ("TIM3", source(0, 1)),
    ("TIM4", source(0, 2)),
    ("TIM5", source(0, 3)),
    ("TIM6", source(0, 4)),
    ("TIM7", source(0, 5)),
    ("WWDG", source(0, 6)),
    ("IWDG", source(0, 7)),
    ("SPI2", source(0, 8)),
    ("USART2", source(0, 9)),
    ("USART3", source(0, 10)),
    ("UART4", source(0, 11)),
    ("UART5", source(0, 12)),
    ("I2C1", source(0, 13)),
    ("I2C2", source(0, 14)),
    ("CRS", source(0, 15)),
    ("I2C4", source(0, 16)),
    ("LPTIM2", source(0, 17)),
    ("FDCAN1", source(0, 18)),
    ("UCPD1", UCPD1),
    ("USART6", source(0, 21)),
    ("I2C5", source(0, 22)),
    ("I2C6", source(0, 23)),
    ("TIM1", source(1, 0)),
    ("SPI1", source(1, 1)),
    ("TIM8", source(1, 2)),
    ("USART1", source(1, 3)),
    ("TIM15", source(1, 4)),
    ("TIM16", source(1, 5)),
    ("TIM17", source(1, 6)),
    ("SAI1", source(1, 7)),
    ("SAI2", source(1, 8)),
    ("USB", source(1, 9)),
    ("LTDC", LTDC),
    ("DSI", source(1, 10)),
    ("MDF1", source(2, 0)),
    ("CORDIC", source(2, 1)),
    ("FMAC", source(2, 2)),
    ("CRC", source(2, 3)),
    ("TSC", source(2, 4)),
    ("DMA2D", source(2, 5)),
    ("ICACHE", source(2, 6)),
    ("DCACHE1", source(2, 7)),
    ("ADC1", source(2, 8)),
    ("ADC2", source(2, 8)),
    ("ADC12", source(2, 8)),
    ("DCMI", source(2, 9)),
    ("PSSI", source(2, 9)),
    ("OTG_FS", OTG),
    ("OTG_HS", OTG),
    ("AES", source(2, 11)),
    ("HASH", source(2, 12)),
    ("RNG", source(2, 13)),
    ("PKA", source(2, 14)),
    ("SAES", source(2, 15)),
    ("OCTOSPIM", source(2, 16)),
    ("SDMMC1", source(2, 17)),
    ("SDMMC2", source(2, 18)),
    ("FMC", source(2, 19)),
    ("FMC", FSMC_MEMORY),
    ("OCTOSPI1", source(2, 20)),
    ("OCTOSPI1", OCTOSPI1_MEMORY),
    ("OCTOSPI2", source(2, 21)),
    ("OCTOSPI2", OCTOSPI2_MEMORY),
    ("RAMCFG", source(2, 22)),
    ("GPU2D", source(2, 23)),
    ("GFXMMU", source(2, 25)),
    ("GFXMMU", GFXMMU_MEMORY),
    ("HSPI1", source(2, 26)),
    ("HSPI1", HSPI1_MEMORY),
    ("DCACHE2", source(2, 27)),
    ("GPDMA1", GPDMA1),
    ("FLASH", FLASH_REGISTERS),
    ("FLASH", FLASH_MEMORY),
    ("OTFDEC1", OTFDEC1),
    ("OTFDEC2", OTFDEC2),
    ("GTZC1_TZSC", source(3, 14)),
    ("GTZC1_TZSC", BACKUP_SRAM),
    ("GTZC1_TZIC", source(3, 15)),
    ("GTZC1_MPCBB1", source(3, 25)),
    ("GTZC1_MPCBB1", SRAM1),
    ("GTZC1_MPCBB2", source(3, 27)),
    ("GTZC1_MPCBB2", SRAM2),
    ("GTZC1_MPCBB3", source(3, 29)),
    ("GTZC1_MPCBB3", SRAM3),
    ("GTZC1_MPCBB5", source(3, 31)),
    ("GTZC1_MPCBB5", SRAM5),
    ("SPI3", source(4, 0)),
    ("LPUART1", source(4, 1)),
    ("I2C3", source(4, 2)),
    ("LPTIM1", source(4, 3)),
    ("LPTIM3", source(4, 4)),
    ("LPTIM4", source(4, 5)),
    ("OPAMP", source(4, 6)),
    ("COMP", source(4, 7)),
    ("ADC4", source(4, 8)),
    ("VREFBUF", source(4, 9)),
    ("DAC1", source(4, 11)),
    ("ADF1", source(4, 12)),
    ("SYSCFG", SYSCFG),
    ("RTC", RTC),
    ("TAMP", TAMP),
    ("PWR", PWR),
    ("RCC", RCC),
    ("LPDMA1", LPDMA1),
    ("EXTI", EXTI),
    ("GTZC2_TZSC", source(5, 14)),
    ("GTZC2_TZIC", source(5, 15)),
    ("GTZC2_MPCBB4", source(5, 25)),
    ("GTZC2_MPCBB4", SRAM4),
];

/// The bits of each register that some chip of the series has. The manual has
/// the others as reserved, and those of peripherals that a chip lacks too, but
/// ST's HAL sets these all with GTZC_PERIPH_ALL.
const DOCUMENTED: [u32; REGISTERS] =
    [0x00EF_FFFF, 0x0000_0FFF, 0x1FFF_FFFF, 0xFFDF_C01F, 0x0000_1BFF, 0x0300_C07F];

/// The source that the registers of the peripheral `name` are.
///
/// # Panics
///
/// If they are none.
fn source_of(name: &str) -> Source {
    let found = SOURCES.iter().find(|(of, _)| *of == name);
    found.unwrap_or_else(|| panic!("{name} is no source of a TZIC")).1
}

/// The source of the peripheral `name`, if a TZSC makes it secure.
pub(crate) fn securable(name: &str) -> Option<Source> {
    let found = SOURCES.iter().find(|(of, _)| *of == name).map(|&(_, source)| source);
    found.filter(|source| matches!(source.register, 0..=2 | GTZC2))
}

// ---- the memories ----

/// Who a block of a memory is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Rule {
    secure: bool,
    privileged: bool,
}

/// The bytes of a block of an SRAM, and of a super-block.
const BLOCK: u32 = 0x200;
const SUPER_BLOCK: u32 = 32 * BLOCK;

/// An SRAM behind an MPCBB, with a bit for each block, 32 in a word.
#[derive(Clone, Debug, Default)]
struct Sram {
    base: u32,
    secure: Vec<u32>,
    privileged: Vec<u32>,
    /// SRWILADIS: the blocks that are not secure take Secure data accesses too.
    is_lenient: bool,
    /// INVSECSTATE: its clock in RCC is secure if no block is, and only then.
    is_clock_inverted: bool,
}

impl Sram {
    fn new(base: u32, size: u32, is_trusted: bool) -> Sram {
        let blocks = vec![if is_trusted { u32::MAX } else { 0 }; (size / SUPER_BLOCK) as usize];
        Sram { base, secure: blocks.clone(), privileged: blocks, ..Sram::default() }
    }

    /// The end of the memory.
    fn end(&self) -> u32 {
        self.base + self.secure.len() as u32 * SUPER_BLOCK
    }

    fn rule(&self, addr: u32) -> Rule {
        let block = (addr - self.base) / BLOCK;
        let has = |blocks: &[u32]| blocks[block as usize / 32] >> (block % 32) & 1 != 0;
        Rule { secure: has(&self.secure), privileged: has(&self.privileged) }
    }
}

/// The SRAMs with an MPCBB, by their place in [`State`]. SRAM3 and SRAM5 are
/// empty on a chip without them.
const SRAMS: [Source; 5] = [SRAM1, SRAM2, SRAM3, SRAM4, SRAM5];

/// A part of a watermarked memory.
#[derive(Clone, Copy, Debug, Default)]
struct SubRegion {
    /// GTZC1_TZSC_MPCWMxzCFGR.
    config: u32,
    /// START and LENGTH, in units of the memory.
    start: u32,
    length: u32,
}

/// A memory that MPCWMx of GTZC1's TZSC has in up to two parts. Its size is 0
/// on a chip without it.
#[derive(Clone, Copy, Debug, Default)]
struct Watermarked {
    source: Source,
    base: u32,
    size: u32,
    /// What START and LENGTH count: table 31.
    unit: u32,
    /// How many parts it has: table 31.
    count: usize,
    parts: [SubRegion; 2],
}

/// The place in [`State`] of the backup SRAM, which MPCWM4 has.
const BACKUP_WATERMARKS: usize = 3;

impl Watermarked {
    /// Tables 36 and 37: where two parts overlap, one that is not secure or not
    /// privileged wins. Outside them, the memory is "secure-privileged".
    fn rule(&self, addr: u32) -> Rule {
        let unit = (addr - self.base) / self.unit;
        let mut rule = Rule { secure: true, privileged: true };
        for SubRegion { config, start, length } in self.parts {
            if config & tzsc::SREN != 0 && (start..start + length).contains(&unit) {
                rule.secure &= config & tzsc::SEC != 0;
                rule.privileged &= config & tzsc::PRIV != 0;
            }
        }
        rule
    }
}

/// What the GTZCs tell the rest of the chip.
#[derive(Clone, Debug, Default)]
pub struct State {
    /// TZEN.
    has_trustzone: bool,
    /// The bits of the TZSCs' registers, in the places that they have in the
    /// TZICs'.
    secure: [u32; REGISTERS],
    privileged: [u32; REGISTERS],
    /// The bits that the chip has.
    present: [u32; REGISTERS],
    srams: [Sram; SRAMS.len()],
    /// Where the C-bus has SRAM1, and SRAM2, SRAM3 and SRAM5 behind it.
    on_c_bus: Range<u32>,
    /// The memories of MPCWM1 to MPCWM6.
    watermarked: [Watermarked; 6],
    /// The addresses of the two TZICs.
    tzics: [u32; 2],
}

impl State {
    /// The GTZCs of `chip` as after a reset, with TrustZone on or not.
    pub(crate) fn new(chip: &Description, has_trustzone: bool) -> State {
        let mut present = [0; REGISTERS];
        for (_, source) in SOURCES.iter().filter(|(name, _)| chip.peripheral(name).is_some()) {
            present[source.register] |= 1 << source.bit;
        }
        let (sram2, size) = chip.sram2.expect("a U5 has SRAM2");
        let sram3 = chip.sram3.unwrap_or((sram2 + size, 0));
        let sram4 = chip.sram4.expect("a U5 has SRAM4");
        let sram5 = chip.sram5.unwrap_or((sram3.0 + sram3.1, 0));
        let srams = [chip.ram, (sram2, size), sram3, sram4, sram5]
            .map(|(base, size)| Sram::new(base, size, has_trustzone));
        let behind = srams[4].end() - srams[0].base;
        let start = chip.family.memory_map.sram_alias.expect("a U5 has its SRAMs on the C-bus");
        let on_c_bus = start..start + behind;
        let (backup, backup_size) = chip.backup_sram.expect("a U5 has a backup SRAM");
        // Table 31, and table 6 for the addresses. Section 5.7.4 has MPCWM2 for
        // the FSMC's NAND and MPCWM3 for its NOR memories, but table 9 has them
        // the other way around, as does table 31.
        let size_of = |name: &str| if chip.peripheral(name).is_some() { WINDOW_SIZE } else { 0 };
        let watermarked = [
            (OCTOSPI1_MEMORY, WINDOWS[0], size_of("OCTOSPI1"), 0x2_0000, 2),
            (FSMC_MEMORY, 0x6000_0000, size_of("FMC"), 0x2_0000, 2),
            (FSMC_MEMORY, 0x8000_0000, size_of("FMC"), 0x2_0000, 1),
            (BACKUP_SRAM, backup, backup_size, 32, 1),
            (OCTOSPI2_MEMORY, WINDOWS[1], size_of("OCTOSPI2"), 0x2_0000, 2),
            (HSPI1_MEMORY, hspi::WINDOW, size_of("HSPI1"), 0x2_0000, 2),
        ];
        let watermarked = watermarked.map(|(source, base, size, unit, count)| Watermarked {
            source,
            base,
            size,
            unit,
            count,
            parts: Default::default(),
        });
        let tzics = ["GTZC1_TZIC", "GTZC2_TZIC"]
            .map(|name| chip.peripheral(name).expect("a U5 has two GTZCs").base);
        State {
            has_trustzone,
            secure: [0; REGISTERS],
            privileged: [0; REGISTERS],
            present,
            srams,
            on_c_bus,
            watermarked,
            tzics,
        }
    }

    /// Whether TrustZone is on.
    pub(crate) fn has_trustzone(&self) -> bool {
        self.has_trustzone
    }

    fn verdict(&self, rule: Rule, rights: Rights, is_lenient: bool) -> Verdict {
        let is_wrong = rule.secure != rights.secure && !(is_lenient && rights.secure);
        if self.has_trustzone && is_wrong {
            Verdict::Illegal
        } else if rule.privileged && !rights.privileged {
            Verdict::Denied
        } else {
            Verdict::Open
        }
    }

    /// What becomes of an access with `rights` to the registers of a peripheral
    /// that a TZSC makes secure. One that is not takes Secure accesses too.
    pub(crate) fn peripheral(&self, Source { register, bit }: Source, rights: Rights) -> Verdict {
        let has = |bits: &[u32; REGISTERS]| bits[register] >> bit & 1 != 0;
        let rule = Rule { secure: has(&self.secure), privileged: has(&self.privileged) };
        self.verdict(rule, rights, !rule.secure)
    }

    /// Whether a TZSC has `source` as secure.
    pub(crate) fn is_secure(&self, Source { register, bit }: Source) -> bool {
        self.secure[register] >> bit & 1 != 0
    }

    /// Whether the clock of the SRAM at `index` of [`SRAMS`] is secure.
    ///
    /// Section 5.8.1, INVSECSTATE at 0: "SRAMs clocks are secure if a secure
    /// area exists in the MPCBB".
    pub(crate) fn is_sram_clock_secure(&self, index: usize) -> bool {
        let Sram { secure, is_clock_inverted, .. } = &self.srams[index];
        secure.iter().any(|&blocks| blocks != 0) != *is_clock_inverted
    }

    /// Whether a part of the backup SRAM is secure.
    pub(crate) fn is_backup_sram_secure(&self) -> bool {
        let memory = &self.watermarked[BACKUP_WATERMARKS];
        let mut units = (memory.base..memory.base + memory.size).step_by(memory.unit as usize);
        units.any(|addr| memory.rule(addr).secure)
    }

    /// The rights with which a peripheral that is a bus master makes its
    /// accesses. Section 3.5.4: one that is secure "automatically issues secure
    /// transactions", and one that is privileged privileged ones.
    pub(crate) fn master(&self, Source { register, bit }: Source) -> Rights {
        let has = |bits: &[u32; REGISTERS]| bits[register] >> bit & 1 != 0;
        Rights {
            secure: has(&self.secure) || !self.has_trustzone,
            privileged: has(&self.privileged),
        }
    }

    /// What becomes of a read or a write with `rights` at `addr`, outside the
    /// secure aliases, and the memory's source, if it is in an SRAM or a
    /// watermarked memory. The core splits an unaligned access.
    pub(crate) fn memory(&self, addr: u32, rights: Rights) -> Option<(Source, Verdict)> {
        let addr = match self.on_c_bus.contains(&addr) {
            true => self.srams[0].base + (addr - self.on_c_bus.start),
            false => addr,
        };
        for (sram, source) in self.srams.iter().zip(SRAMS) {
            if (sram.base..sram.end()).contains(&addr) {
                return Some((source, self.verdict(sram.rule(addr), rights, sram.is_lenient)));
            }
        }
        let is_in =
            |&&Watermarked { base, size, .. }: &&Watermarked| (base..base + size).contains(&addr);
        let memory = self.watermarked.iter().find(is_in)?;
        let verdict = match self.has_trustzone {
            true => self.verdict(memory.rule(addr), rights, false),
            false => Verdict::Open,
        };
        Some((memory.source, verdict))
    }

    /// The blocks of a memory's region of `size` at `base`, each of `bytes`,
    /// whose rules `rule` gives, or None if they are all open.
    fn partition(
        &self,
        (base, size): (u32, u32),
        bytes: u32,
        is_lenient: bool,
        rule: impl Fn(u32) -> Rule,
    ) -> Option<Partition> {
        let blocks = (base..base + size).step_by(bytes as usize).map(|addr| {
            let takes = |is_lenient| {
                let verdict = |rights| self.verdict(rule(addr), rights, is_lenient);
                Allowed::by(|rights| verdict(rights) == Verdict::Open)
            };
            Block { data: takes(is_lenient), code: takes(false) }
        });
        let blocks: Vec<_> = blocks.collect();
        let all = Allowed::by(|_| true);
        let is_open = blocks.iter().all(|&block| block == Block { data: all, code: all });
        (!is_open).then_some(Partition { size: bytes, blocks })
    }
}

/// Have the TZIC hear of an illegal access to `source`.
pub(crate) fn raise(source: Source, cx: &mut BusCx) {
    let Source { register, bit } = source;
    let tzic = cx.shared::<Shared>().u5.gtzc.tzics[usize::from(register >= GTZC2)];
    cx.peripheral_signal(tzic, Signal { number: register as u32, data: [bit, 0] });
}

/// Whether an access that has `verdict` is made. The TZIC hears of one that is
/// illegal.
pub(crate) fn passes(verdict: Verdict, source: Source, cx: &mut BusCx) -> bool {
    if verdict == Verdict::Illegal {
        raise(source, cx);
    }
    verdict == Verdict::Open
}

/// What an access to the registers of a GTZC that are for Secure and privileged
/// code alone comes to, or for Secure code alone: see [`passes`].
///
/// "All secure registers in TrustZone-aware peripherals are RAZ/WI" with
/// TrustZone off (section 3.5.7).
pub(crate) fn trusted_passes(needs_privilege: bool, source: Source, cx: &mut BusCx) -> bool {
    let rights = cx.rights();
    let verdict = if !cx.shared::<Shared>().u5.gtzc.has_trustzone {
        Verdict::Denied
    } else if !rights.secure {
        Verdict::Illegal
    } else if needs_privilege && !rights.privileged {
        Verdict::Denied
    } else {
        Verdict::Open
    };
    passes(verdict, source, cx)
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The registers of a GTZC take words alone (sections 5.6 to 5.11), and need
/// its clock.
fn access_check(is_clocked: bool, size: Size) -> Result<(), PeripheralFault> {
    if !is_clocked {
        return refused("a GTZC with its clock disabled in RCC");
    }
    if size != Size::Word {
        return refused("an access to a GTZC narrower than a word");
    }
    Ok(())
}

const RESERVED: &str = "setting a reserved bit of a GTZC";

#[cfg(test)]
pub(crate) mod tests;
