//! Which SRAMs of the STM32U5 may be reached: not one that is being erased, nor
//! one that TAMP blocks.
//!
//! An access during an erase has "wait states [...] inserted on the AHB bus
//! until the end of the erase operation" (RM0456 rev 7 section 6.3.5), and a
//! blocked SRAM is "read-as-zero, write-ignored" (section 3.7.3). The model has
//! neither: such an access is a fault, whether the core fetches, reads or
//! writes, or a bus master does.

use microsim_core::peripheral::{BusCx, Guard, MemoryRequest};

use crate::pwr::u5::standby;
use crate::{Description, Shared, backup_sram};

/// The indices of SRAM2 and the backup SRAM among RAMCFG's memories.
pub const SRAM2: usize = 1;
pub const BACKUP: usize = 4;
/// How many memories RAMCFG numbers, of which the STM32U545 has no third.
pub const MEMORIES: usize = 5;

/// What keeps the SRAMs from being reached, by RAMCFG's number less one.
#[derive(Clone, Copy, Debug, Default)]
pub struct Closed {
    /// The cycle until which an erase runs.
    pub erasing: [u64; MEMORIES],
    /// TAMP blocks the memory.
    pub blocked: [bool; MEMORIES],
    /// What an access faults with, as the memories were last told.
    told: [Option<&'static str>; MEMORIES],
}

impl Closed {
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

/// Where the memories are.
#[derive(Clone, Debug)]
pub struct Banks {
    /// The base and the size of each region of each memory.
    regions: [Vec<(u32, u32)>; MEMORIES],
}

impl Banks {
    /// SRAM2 and the backup SRAM of `chip`.
    pub fn new(chip: &Description) -> Banks {
        let mut regions = [const { Vec::new() }; MEMORIES];
        let (base, size) = chip.sram2.expect("a U5 has SRAM2");
        let page_1 = standby::SRAM2_PAGE_1;
        regions[SRAM2] = vec![(base, page_1), (base + page_1, size - page_1)];
        regions[BACKUP].extend(chip.backup_sram);
        Banks { regions }
    }

    /// Erase `memory`, and keep it from being reached until the erase is over.
    /// The cycle of its end.
    ///
    /// Section 6.3.5: "The total duration of each SRAM erase is N AHB clock
    /// cycles, where N is the size of the SRAM in 32-bit words." The content is
    /// gone at once, as nothing reads it meanwhile.
    pub fn erase(&self, memory: usize, cx: &mut BusCx) -> u64 {
        let mut bytes = 0;
        for &(base, size) in &self.regions[memory] {
            bytes += u64::from(size);
            if memory == BACKUP {
                backup_sram::erase((base, size), cx);
            } else {
                cx.memory(MemoryRequest::PowerOff(base));
            }
        }
        let end = cx.cycle + bytes / 4;
        cx.shared_mut::<Shared>().srams.erasing[memory] = end;
        end
    }

    /// Tell the memories what keeps them from being reached now. With `again`,
    /// also those that know, as after a reset, which leaves them as they are.
    pub fn publish(&self, again: bool, cx: &mut BusCx) {
        for (memory, regions) in self.regions.iter().enumerate() {
            let cycle = cx.cycle;
            let closed = &mut cx.shared_mut::<Shared>().srams;
            let what = closed.what(memory, cycle);
            if std::mem::replace(&mut closed.told[memory], what) == what && !again {
                continue;
            }
            for &(addr, _) in regions {
                let guard = what.map(|what| Guard {
                    private: None,
                    own_code: true,
                    read_only: Vec::new(),
                    what,
                });
                cx.memory(MemoryRequest::Guard { addr, guard });
                cx.memory(MemoryRequest::ForbidCode { addr, what });
            }
        }
    }
}
