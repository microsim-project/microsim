//! The error code correction of SRAM2, SRAM3 and the backup SRAM: RM0456 rev 7
//! section 6.3.2.
//!
//! The accesses to a memory with ECC go through a peripheral, which knows for
//! each word what its check bits were made from. While RAMCFG_MxCR's ECCE is
//! set, a write makes them anew, and a read compares: a single wrong bit is
//! corrected, two give the data as it is, as ST's example
//! RAMCFG_ECC_Error_Generation expects, and more are a fault. A write of a byte
//! or a halfword reads the word first. While ECCE is clear, a write leaves the
//! check bits alone.
//!
//! An erase gives a word check bits. A word that neither an erase nor a write
//! with ECCE set gave any since the memory had its supply has random ones on a
//! chip. To read it is a finding, [`FindingKind::UnwrittenMemory`], and gives
//! the data.
//!
//! SRAM2 is such a memory if the chip is built with the option SRAM2_ECC at 0,
//! as every access costs time, and the first 256 Kbytes of SRAM3 with SRAM3_ECC
//! at 0. The backup SRAM always is.
//!
//! Not modelled, and a fault: a byte or halfword written into a word with two
//! wrong bits, of which the manual gives no result, and the last 64 Kbytes of
//! SRAM3 with SRAM3_ECC at 0, which store the check bits. The cycles that a
//! write of a byte or a halfword takes more are not modelled, as those of a
//! wait state. What a loader puts into the memory has no check bits, and the
//! ECC does not see it.
// TODO: measure on hardware:
//
// - whether an erased word has check bits that fit, as here
// - what a byte written into a word with two wrong bits leaves
// - whether a corrected word is written back to the SRAM, which it is not here

use microsim_core::peripheral::{
    BusCx, MemoryMapped, MemoryRequest, Peripheral, Reset, Signal, Size,
};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::access::{BACKUP, SRAM2, SRAM3};
use crate::memory_map::{SRAM2_PAGE_1, SRAM3_PAGE, sram3_pages};
use crate::{Context, Description, Shared};

/// The signals to the peripheral of a memory with ECC, whose region from
/// `data[0]` on is erased, or loses its supply.
const ERASE: u32 = 0;
const LOSE: u32 = 1;

/// SRAM2_ECC, SRAM3_ECC and BKPRAM_ECC of FLASH_OPTR, which switch the ECC on
/// if they are clear: section 7.9.13.
const SRAM2_ECC: u32 = 1 << 24;
const SRAM3_ECC: u32 = 1 << 23;
const BKPRAM_ECC: u32 = 1 << 22;

/// What RAMCFG and a memory with ECC tell each other.
#[derive(Clone, Copy, Debug, Default)]
pub struct Ecc {
    /// ECCE.
    pub on: bool,
    /// SEDC and DED.
    pub single: bool,
    pub double: bool,
    /// Whether an error's address goes to RAMCFG_MxSEAR and RAMCFG_MxDEAR.
    pub latches: [bool; 2],
    /// RAMCFG_MxSEAR and RAMCFG_MxDEAR.
    pub addresses: [u32; 2],
}

impl Ecc {
    /// Take a single or a double error in the word at `addr`. "Single errors
    /// cannot be detected when the SEDC bit is set", nor double ones when DED
    /// is.
    fn error(&mut self, double: bool, addr: u32) {
        let flag = if double { &mut self.double } else { &mut self.single };
        let detected = !std::mem::replace(flag, true);
        if detected && self.latches[usize::from(double)] {
            self.addresses[usize::from(double)] = addr;
        }
    }
}

/// Whether the option bytes `options` switch the ECC of `memory` on.
pub fn is_on(memory: usize, options: &[u32]) -> bool {
    let bit = match memory {
        SRAM2 => SRAM2_ECC,
        SRAM3 => SRAM3_ECC,
        BACKUP => BKPRAM_ECC,
        _ => return false,
    };
    options[0] & bit == 0
}

/// Erase the region of an SRAM that starts at `base`.
pub fn erase(base: u32, cx: &mut BusCx) {
    clear(ERASE, base, cx);
}

/// Have the region of an SRAM that starts at `base` lose its supply.
pub fn power_off(base: u32, cx: &mut BusCx) {
    clear(LOSE, base, cx);
}

fn clear(number: u32, base: u32, cx: &mut BusCx) {
    if cx
        .shared::<Shared>()
        .u5
        .srams
        .behind
        .iter()
        .any(|&(first, last)| first <= base && base < last)
    {
        cx.peripheral_signal(base, Signal { number, data: [base, 0] });
    } else {
        cx.memory(MemoryRequest::PowerOff(base));
    }
}

/// Why an access, which is a write or not, does not reach the memory, if so.
type Check = fn(&Shared, bool) -> Option<&'static str>;

/// A word of the memory.
#[derive(Clone, Copy)]
struct Word {
    data: u32,
    /// The data that its check bits were made from. None if they are random.
    coded: Option<u32>,
}

/// A memory with ECC.
pub struct Sram {
    memory: usize,
    by: &'static str,
    base: u32,
    /// The base and the size of its regions.
    regions: Vec<(u32, u32)>,
    /// How far below the memory its alias is, if it has one.
    alias: u32,
    words: Vec<Word>,
    check: Check,
    /// The core's reads go to the memory itself, and not through here.
    is_open: bool,
}

impl Sram {
    /// RAMCFG's `memory`, whose `regions` are in the chip's layout with their
    /// names and hold zeros, and are its peripheral's to program from now on.
    pub fn add(
        name: &'static str,
        memory: usize,
        regions: &[(&'static str, u32, u32)],
        alias: u32,
        check: Check,
        cx: &mut Context,
    ) {
        let (_, base, _) = regions[0];
        let size: u32 = regions.iter().map(|&(.., size)| size).sum();
        // As after the power-on reset below, which a new chip has had.
        let word = Word { data: 0, coded: (memory == BACKUP).then_some(0) };
        let sram = Sram {
            memory,
            by: match memory {
                SRAM2 => "the ECC of SRAM2",
                SRAM3 => "the ECC of SRAM3",
                _ => "the ECC of the backup SRAM",
            },
            base,
            regions: regions.iter().map(|&(_, base, size)| (base, size)).collect(),
            alias,
            words: vec![word; size as usize / 4],
            check,
            is_open: true,
        };
        cx.shared.u5.srams.behind.push((base, base + size));
        let id = cx.builder.unmapped(name, sram);
        for (region, ..) in regions {
            cx.builder.programs(id, region);
        }
    }

    /// Have the core reach the memory itself while that makes no difference.
    fn follow(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        let is_open = !shared.u5.srams.ecc[self.memory].on && (self.check)(shared, false).is_none();
        if std::mem::replace(&mut self.is_open, is_open) != is_open {
            let request = if is_open { MemoryRequest::Open } else { MemoryRequest::Close };
            self.regions.iter().for_each(|&(base, _)| cx.memory(request(base)));
        }
    }

    /// Fill the region that starts at `base` with zeros, with check bits if it
    /// is `erased`.
    fn clear(&mut self, base: u32, erased: bool, cx: &mut BusCx) {
        let found = self.regions.iter().find(|&&(first, _)| first == base);
        let &(_, size) = found.expect("a region starts there");
        let first = ((base - self.base) / 4) as usize;
        let word = Word { data: 0, coded: erased.then_some(0) };
        self.words[first..first + size as usize / 4].fill(word);
        cx.memory(MemoryRequest::Program { addr: base, data: vec![0; size as usize] });
    }

    fn is_on(&self, cx: &BusCx) -> bool {
        cx.shared::<Shared>().u5.srams.ecc[self.memory].on
    }

    /// What the ECC makes of the word `index`, and whether two of its bits are
    /// wrong.
    fn corrected(&self, index: usize, cx: &mut BusCx) -> Result<(u32, bool), PeripheralFault> {
        let Word { data, coded } = self.words[index];
        let Some(coded) = coded else {
            cx.report(Finding {
                kind: FindingKind::UnwrittenMemory,
                net: None,
                time: cx.time(),
                by: self.by,
                component: (),
            });
            return Ok((data, false));
        };
        let wrong = (data ^ coded).count_ones();
        if wrong > 2 {
            return Err(PeripheralFault::Undefined {
                what: "a word of an SRAM with ECC of which more than two bits are wrong",
            });
        }
        if wrong > 0 {
            let addr = self.base + 4 * index as u32;
            cx.shared_mut::<Shared>().u5.srams.ecc[self.memory].error(wrong == 2, addr);
        }
        Ok((if wrong == 1 { coded } else { data }, wrong == 2))
    }

    /// The words that an access of `size` at `addr` reaches, which is one if it
    /// is aligned: the index of each, the bit of the access that is the word's
    /// bit 0, and the word's bits that the access has.
    fn parts(&self, addr: u32, size: Size) -> impl Iterator<Item = (usize, i64, u32)> + use<> {
        let addr = if addr < self.base { addr + self.alias } else { addr };
        let offset = u64::from(addr - self.base);
        let end = offset + u64::from(size.bytes());
        (offset / 4..end.div_ceil(4)).map(move |index| {
            let bytes = (0..4).filter(move |byte| (offset..end).contains(&(4 * index + byte)));
            let mask = bytes.fold(0, |mask, byte| mask | 0xFF << (8 * byte));
            (index as usize, 8 * (4 * index as i64 - offset as i64), mask)
        })
    }
}

/// `value` with its bit 0 at bit `by`, which may be below 0.
fn shifted(value: u32, by: i64) -> u32 {
    if by >= 0 { value << by } else { value >> -by }
}

impl MemoryMapped for Sram {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(what) = (self.check)(cx.shared(), false) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        let on = self.is_on(cx);
        let mut value = 0;
        for (index, start, mask) in self.parts(addr, size) {
            let word = if on { self.corrected(index, cx)?.0 } else { self.words[index].data };
            value |= shifted(word & mask, start);
        }
        Ok(value)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(what) = (self.check)(cx.shared(), true) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        let on = self.is_on(cx);
        for (index, start, mask) in self.parts(addr, size) {
            let mut data = self.words[index].data;
            if on && mask != u32::MAX {
                let (word, double) = self.corrected(index, cx)?;
                if double {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a write of a part of a word of an SRAM with ECC of which two bits \
                               are wrong",
                    });
                }
                data = word;
            }
            data = data & !mask | shifted(value, -start) & mask;
            let word = &mut self.words[index];
            word.data = data;
            if on {
                word.coded = Some(data);
            }
            let addr = self.base + 4 * index as u32;
            cx.memory(MemoryRequest::Program { addr, data: data.to_le_bytes().to_vec() });
        }
        Ok(())
    }
}

impl Peripheral for Sram {
    fn poll(&mut self, cx: &mut BusCx) {
        self.follow(cx);
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clear(signal.data[0], signal.number == ERASE, cx);
        Ok(())
    }

    /// The backup SRAM is erased "in case of a backup domain reset" (section
    /// 6.3.1), which that at power-on is.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cause == Reset::PowerOn {
            for (base, _) in self.regions.clone() {
                self.clear(base, self.memory == BACKUP, cx);
            }
        }
        Ok(())
    }
}

/// Add the ECC of SRAM2 and SRAM3, if the option bytes of a U5 switch it on.
pub fn add(chip: &Description, cx: &mut Context) {
    let (ram, _) = chip.ram;
    let alias = chip.family.memory_map.sram_alias.map_or(0, |alias| ram - alias);
    sram2_add(chip, alias, cx);
    if chip.sram3.is_some() && is_on(SRAM3, &cx.options) {
        sram3_add(chip, alias, cx);
    }
}

/// The names of the models of SRAM3's pages with ECC, and of the page with
/// their check bits.
pub const SRAM3_MODELS: [&str; 2] = ["SRAM3", "SRAM3's check bits"];
/// The pages of SRAM3 with ECC.
pub const SRAM3_ECC_PAGES: usize = 4;

/// Add the ECC of SRAM3. "When the ECC is enabled for SRAM3, only the first 256
/// Kbytes of SRAM3 are with ECC. The next 192 Kbytes for STM32U575/585 or 512
/// Kbytes for STM32U59x/5Ax/5Fx/5Gx are without ECC, and the last block is used
/// to store the ECC, so cannot be used for application."
fn sram3_add(chip: &Description, alias: u32, cx: &mut Context) {
    let pages: Vec<_> = sram3_pages(chip).map(|(name, base)| (name, base, SRAM3_PAGE)).collect();
    let (coded, last) = (&pages[..SRAM3_ECC_PAGES], &pages[pages.len() - 1..]);
    Sram::add(SRAM3_MODELS[0], SRAM3, coded, alias, |_, _| None, cx);
    let check: Check = |_, _| Some("an access to the last 64 Kbytes of SRAM3, which has its ECC");
    Sram::add(SRAM3_MODELS[1], SRAM3, last, alias, check, cx);
}

fn sram2_add(chip: &Description, alias: u32, cx: &mut Context) {
    let Some((base, size)) = chip.sram2 else { return };
    if !is_on(SRAM2, &cx.options) {
        return;
    }
    let regions = [
        ("sram2 page 1", base, SRAM2_PAGE_1),
        ("sram2 page 2", base + SRAM2_PAGE_1, size - SRAM2_PAGE_1),
    ];
    Sram::add("SRAM2", SRAM2, &regions, alias, |_, _| None, cx);
}

#[cfg(test)]
mod tests;
