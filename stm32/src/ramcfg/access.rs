//! Which SRAMs of the STM32U5 may be reached: not one that is being erased, nor
//! one that TAMP blocks, and no write to a page of SRAM2 under write
//! protection.
//!
//! An access during an erase has "wait states [...] inserted on the AHB bus
//! until the end of the erase operation" (RM0456 rev 7 section 6.3.5), and a
//! blocked SRAM is "read-as-zero, write-ignored" (section 3.7.3). The model has
//! neither: such an access is a fault, whether the core fetches, reads or
//! writes, or a bus master does. So is a write to a protected page, of which
//! section 6.3.3 does not say what becomes.

use microsim_core::peripheral::{BusCx, Guard, MemoryRequest};

use super::ecc::{self, Ecc};
use crate::memory_map::{SRAM1_PAGE, SRAM2_PAGE_1, SRAM3_PAGE, sram3_pages, sram5_pages};
use crate::{Description, Shared};

/// The indices of the SRAMs and the backup SRAM among RAMCFG's memories.
pub const SRAM1: usize = 0;
pub const SRAM2: usize = 1;
pub const SRAM3: usize = 2;
pub const SRAM4: usize = 3;
pub const BACKUP: usize = 4;
pub const SRAM5: usize = 5;
/// How many memories RAMCFG numbers, without SRAM6. Not every chip has SRAM3
/// and SRAM5.
pub const MEMORIES: usize = 6;

/// The size of a page of SRAM2 that RAMCFG_M2WPR1 and RAMCFG_M2WPR2 protect.
const PROTECTED_PAGE: u32 = 0x400;

/// What keeps the SRAMs from being reached, and the ECC, by RAMCFG's number
/// less one.
#[derive(Clone, Debug, Default)]
pub struct State {
    /// The cycle until which an erase runs.
    pub erasing: [u64; MEMORIES],
    /// TAMP blocks the memory.
    pub blocked: [bool; MEMORIES],
    pub ecc: [Ecc; MEMORIES],
    /// SYSCFG_CFGR2's SPL.
    pub breaks_timers: bool,
    /// The memories whose accesses go through a peripheral, from the first
    /// address up to the last, which is not in it.
    pub behind: Vec<(u32, u32)>,
}

impl State {
    /// SRAMBUSY of the memory at cycle `cycle`.
    pub fn is_erasing(&self, memory: usize, cycle: u64) -> bool {
        self.erasing[memory] > cycle
    }

    /// Whether TAMP blocks or erases the device secrets, of which SRAM2 always
    /// is one.
    pub fn blocks_secrets(&self, cycle: u64) -> bool {
        self.blocked[SRAM2] || self.is_erasing(SRAM2, cycle)
    }

    fn what(&self, memory: usize, cycle: u64) -> Option<&'static str> {
        if self.is_erasing(memory, cycle) {
            Some("an access to an SRAM while it is erased, which takes until the erase is over")
        } else if self.blocked[memory] {
            Some(
                "an access to SRAM2 or the backup SRAM while TAMP blocks it, for a tamper flag or \
                 TAMP_CR2's BKBLOCK",
            )
        } else {
            None
        }
    }
}

/// The base and the size of each region of each memory of `chip`.
pub fn regions(chip: &Description) -> [Vec<(u32, u32)>; MEMORIES] {
    let (sram1, size) = chip.ram;
    let pages = (sram1..sram1 + size).step_by(SRAM1_PAGE as usize);
    let pages = pages.map(|base| (base, SRAM1_PAGE.min(sram1 + size - base)));
    let (sram2, size) = chip.sram2.expect("a U5 has SRAM2");
    let page_1 = SRAM2_PAGE_1;
    [
        pages.collect(),
        vec![(sram2, page_1), (sram2 + page_1, size - page_1)],
        sram3_pages(chip).map(|(_, base)| (base, SRAM3_PAGE)).collect(),
        chip.sram4.into_iter().collect(),
        chip.backup_sram.into_iter().collect(),
        sram5_pages(chip).map(|(_, base)| (base, SRAM3_PAGE)).collect(),
    ]
}

/// Where the memories are.
#[derive(Clone, Debug)]
pub struct Banks {
    /// The base and the size of each region of each memory.
    regions: [Vec<(u32, u32)>; MEMORIES],
}

impl Banks {
    /// The SRAMs of `chip`.
    pub fn new(chip: &Description) -> Banks {
        Banks { regions: regions(chip) }
    }

    /// Erase `memory`, and keep it from being reached until the erase is over.
    ///
    /// Section 6.3.5: "The total duration of each SRAM erase is N AHB clock
    /// cycles, where N is the size of the SRAM in 32-bit words." The content is
    /// gone at once, as nothing reads it meanwhile.
    pub fn erase(&self, memory: usize, cx: &mut BusCx) {
        self.regions[memory].iter().for_each(|&(base, _)| ecc::erase(base, cx));
        let bytes: u32 = self.regions[memory].iter().map(|&(_, size)| size).sum();
        let end = cx.cycle + u64::from(bytes / 4);
        cx.shared_mut::<Shared>().u5.srams.erasing[memory] = end;
    }

    /// The guard of the region of `memory` at `base`, whose size is `size`,
    /// while `what` closes the memory, or with the pages of SRAM2 that `pages`
    /// has protected.
    fn guard(
        &self,
        memory: usize,
        (base, size): (u32, u32),
        what: Option<&'static str>,
        pages: u64,
    ) -> Option<Guard> {
        if let Some(what) = what {
            return Some(Guard { private: None, own_code: true, read_only: Vec::new(), what });
        }
        if memory != SRAM2 || pages == 0 {
            return None;
        }
        let (sram2, _) = self.regions[SRAM2][0];
        let pages = (0..64).filter(|page| pages >> page & 1 != 0);
        let pages = pages.map(|page| sram2 + page * PROTECTED_PAGE);
        let pages = pages.filter(|page| (base..base + size).contains(page));
        Some(Guard {
            private: None,
            own_code: false,
            read_only: pages.map(|page| (page, page + PROTECTED_PAGE - 1)).collect(),
            what: "a write to a page of SRAM2 under write protection (RAMCFG_M2WPR1 and \
                   RAMCFG_M2WPR2)",
        })
    }
}

/// What RAMCFG tells the memories.
#[derive(Clone, Debug)]
pub struct Guards {
    pub banks: Banks,
    /// What it last told each, which outlasts a reset: what closes it, and the
    /// protected pages.
    told: [(Option<&'static str>, u64); MEMORIES],
}

impl Guards {
    pub fn new(chip: &Description) -> Guards {
        Guards { banks: Banks::new(chip), told: Default::default() }
    }

    /// Tell the memories what keeps them from being reached now, with the pages
    /// of SRAM2 that `pages` has protected.
    pub fn publish(&mut self, pages: u64, cx: &mut BusCx) {
        let srams = &cx.shared::<Shared>().u5.srams;
        let now = std::array::from_fn(|memory| {
            (srams.what(memory, cx.cycle), if memory == SRAM2 { pages } else { 0 })
        });
        let told = std::mem::replace(&mut self.told, now);
        for (memory, regions) in self.banks.regions.iter().enumerate() {
            if told[memory] == now[memory] {
                continue;
            }
            let (what, pages) = now[memory];
            for &region in regions {
                let guard = self.banks.guard(memory, region, what, pages);
                cx.memory(MemoryRequest::Guard { addr: region.0, guard });
                cx.memory(MemoryRequest::ForbidCode { addr: region.0, what });
            }
        }
    }
}
