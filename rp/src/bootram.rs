//! The RP2350's BOOTRAM: the RAM of the boot ROM, its write-once bits and its
//! locks.
//!
//! Section numbers are those of the RP2350 datasheet, build f6dffdf503a8.
//!
//! An access takes the core one cycle. On the chip it is "three cycles for a
//! read and four cycles for a write" (section 4.3), as APB has them.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::BLOCK;
use crate::bus::{Modelled, Names, UNREPLICATED};

const WRITE_ONCE0: u32 = 0x800;
const WRITE_ONCE1: u32 = 0x804;
const BOOTLOCK_STAT: u32 = 0x808;
const BOOTLOCK0: u32 = 0x80C;
const BOOTLOCK7: u32 = 0x828;

/// The locks that no one holds: all eight.
const UNCLAIMED: u32 = 0xFF;

pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "WRITE_ONCE0", offset: WRITE_ONCE0, reset: Some(0) },
    Modelled { name: "WRITE_ONCE1", offset: WRITE_ONCE1, reset: Some(0) },
    Modelled { name: "BOOTLOCK_STAT", offset: BOOTLOCK_STAT, reset: Some(UNCLAIMED) },
    // A read claims the lock, so what the description gives is not what a first
    // read reads.
    Modelled { name: "BOOTLOCK0", offset: BOOTLOCK0, reset: None },
    Modelled { name: "BOOTLOCK1", offset: 0x810, reset: None },
    Modelled { name: "BOOTLOCK2", offset: 0x814, reset: None },
    Modelled { name: "BOOTLOCK3", offset: 0x818, reset: None },
    Modelled { name: "BOOTLOCK4", offset: 0x81C, reset: None },
    Modelled { name: "BOOTLOCK5", offset: 0x820, reset: None },
    Modelled { name: "BOOTLOCK6", offset: 0x824, reset: None },
    Modelled { name: "BOOTLOCK7", offset: BOOTLOCK7, reset: None },
];

/// The boot RAM and its registers.
///
/// They are there again at 0x1000, 0x2000 and 0x3000, where a write is an
/// atomic XOR, set and clear (section 2.1.3). The datasheet does not say what a
/// read there gives, so that is a fault.
pub(crate) struct BootRam {
    names: Names,
    ram: Vec<u32>,
    write_once: [u32; 2],
    /// BOOTLOCK_STAT: a bit for each lock, set if no one holds it.
    unclaimed: u32,
}

impl BootRam {
    /// The boot RAM with `size` bytes, and with the names of its registers.
    pub(crate) fn new(names: Names, size: u32) -> BootRam {
        let ram = vec![0; size as usize / 4];
        BootRam { names, ram, write_once: [0; 2], unclaimed: UNCLAIMED }
    }

    /// The word at `offset`, which is none of the locks.
    fn word(&mut self, offset: u32) -> Option<&mut u32> {
        match offset {
            WRITE_ONCE0 => Some(&mut self.write_once[0]),
            WRITE_ONCE1 => Some(&mut self.write_once[1]),
            _ => self.ram.get_mut(offset as usize / 4),
        }
    }
}

/// The lock whose register is at `offset`, as its bit in BOOTLOCK_STAT.
fn lock(offset: u32) -> Option<u32> {
    (BOOTLOCK0..=BOOTLOCK7).contains(&offset).then(|| 1 << ((offset - BOOTLOCK0) / 4))
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl MemoryMapped for BootRam {
    /// A read of a byte or a halfword picks it out of the word, which the bus
    /// reads whole (section 2.1.5).
    fn read(&mut self, address: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.names.offset(address) & !3;
        if offset >= 4 * BLOCK {
            return unmodelled(UNREPLICATED);
        }
        if offset >= BLOCK {
            return unmodelled("a read at an alias for atomic access");
        }
        let word = if let Some(lock) = lock(offset) {
            let claimed = self.unclaimed & lock;
            self.unclaimed &= !lock;
            claimed
        } else if offset == BOOTLOCK_STAT {
            self.unclaimed
        } else {
            match self.word(offset) {
                Some(word) => *word,
                None => return Err(self.names.no_model(address)),
            }
        };
        let lanes = word >> (8 * (address & 3));
        Ok(match size {
            Size::Byte => lanes & 0xFF,
            Size::Half => lanes & 0xFFFF,
            Size::Word => lanes,
        })
    }

    /// A byte or a halfword goes to all of a register (section 2.1.5), but in
    /// the RAM only to its own place, at the aliases for atomic access too. The
    /// datasheet does not say so, but the boot ROM needs it. It has its stack
    /// there, with structures of neighbouring bytes, such as
    /// `boot_scan_context_t` of its `varm_boot_path.h`, and `boot_diagnostic`,
    /// which is two halfwords whose bits it sets through an alias.
    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.names.offset(address) & !3;
        if offset >= 4 * BLOCK {
            return unmodelled(UNREPLICATED);
        }
        let (alias, offset) = (offset / BLOCK, offset % BLOCK);
        let (value, lanes) = match size {
            Size::Byte => ((value & 0xFF) * 0x0101_0101, 0xFF << (8 * (address & 3))),
            Size::Half => ((value & 0xFFFF) * 0x0001_0001, 0xFFFF << (8 * (address & 2))),
            Size::Word => (value, !0),
        };
        let lanes = if (offset as usize) < 4 * self.ram.len() { lanes } else { !0 };
        if let Some(lock) = lock(offset) {
            if alias != 0 {
                return unmodelled("an atomic access to a boot lock");
            }
            self.unclaimed |= lock;
            return Ok(());
        }
        if offset == BOOTLOCK_STAT {
            return unmodelled("a write to BOOTLOCK_STAT");
        }
        let Some(word) = self.word(offset) else { return Err(self.names.no_model(address)) };
        let new = match alias {
            0 => value,
            1 => *word ^ value,
            2 => *word | value,
            _ => *word & !value,
        };
        // "This registers always ORs writes into its current contents."
        let kept = if matches!(offset, WRITE_ONCE0 | WRITE_ONCE1) { *word } else { 0 };
        *word = (*word & !lanes) | (new & lanes) | kept;
        Ok(())
    }
}

impl Peripheral for BootRam {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// The RAM keeps its contents while it has power, as it is "always powered
    /// when the switched core domain is powered" (section 4.3). While that is
    /// off they can go with the XIP domain, which [`crate::powman`] has as a
    /// [`Reset::Shutdown`].
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::PowerOn | Reset::Shutdown) {
            self.ram.fill(0);
        }
        self.write_once = [0; 2];
        self.unclaimed = UNCLAIMED;
        Ok(())
    }
}
