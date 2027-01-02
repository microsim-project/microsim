//! The cache and the MMU: their registers, and what they hold.

use microsim_core::peripheral::{BusCx, Size};

use super::{LINEAR, MMU, WINDOWS, WORD};
use crate::Shared;
use crate::block::{READ_ONLY, Refused};
use crate::registers::Registers;

// Offsets of the registers, in the order of `extmem_reg.h`.
const ICACHE_CTRL: u32 = 0x000;
const ICACHE_CTRL1: u32 = 0x004;
const ICACHE_TAG_POWER_CTRL: u32 = 0x008;
const ICACHE_PRELOCK_CTRL: u32 = 0x00C;
const ICACHE_PRELOCK_SCT0_ADDR: u32 = 0x010;
const ICACHE_PRELOCK_SCT1_ADDR: u32 = 0x014;
const ICACHE_PRELOCK_SCT_SIZE: u32 = 0x018;
const ICACHE_LOCK_CTRL: u32 = 0x01C;
const ICACHE_LOCK_ADDR: u32 = 0x020;
const ICACHE_LOCK_SIZE: u32 = 0x024;
const ICACHE_SYNC_CTRL: u32 = 0x028;
const ICACHE_SYNC_ADDR: u32 = 0x02C;
const ICACHE_SYNC_SIZE: u32 = 0x030;
const ICACHE_PRELOAD_CTRL: u32 = 0x034;
const ICACHE_PRELOAD_ADDR: u32 = 0x038;
const ICACHE_PRELOAD_SIZE: u32 = 0x03C;
const ICACHE_AUTOLOAD_CTRL: u32 = 0x040;
const ICACHE_AUTOLOAD_SCT0_ADDR: u32 = 0x044;
const DBUS_TO_FLASH_END_VADDR: u32 = 0x060;
const CACHE_ILG_INT_ENA: u32 = 0x078;
const CACHE_ILG_INT_CLR: u32 = 0x07C;
const CACHE_ILG_INT_ST: u32 = 0x080;
const CORE0_ACS_CACHE_INT_ENA: u32 = 0x084;
const CORE0_ACS_CACHE_INT_CLR: u32 = 0x088;
const CORE0_ACS_CACHE_INT_ST: u32 = 0x08C;
const CACHE_WRAP_AROUND_CTRL: u32 = 0x0A8;
const CACHE_MMU_POWER_CTRL: u32 = 0x0AC;
const CACHE_STATE: u32 = 0x0B0;
const CACHE_ENCRYPT_DECRYPT_RECORD_DISABLE: u32 = 0x0B4;
const CACHE_ENCRYPT_DECRYPT_CLK_FORCE_ON: u32 = 0x0B8;
const CACHE_MMU_OWNER: u32 = 0x0C4;
const CACHE_CONF_MISC: u32 = 0x0C8;
const ICACHE_FREEZE: u32 = 0x0CC;
const ICACHE_ATOMIC_OPERATE_ENA: u32 = 0x0D0;
const CACHE_REQUEST: u32 = 0x0D4;
const IBUS_PMS_TBL_LOCK: u32 = 0x0D8;
const DBUS_PMS_TBL_ATTR: u32 = 0x0FC;
const CLOCK_GATE: u32 = 0x100;
const REG_DATE: u32 = 0x3FC;

// Of EXTMEM_ICACHE_LOCK_CTRL_REG.
const LOCK_ENA: u32 = 1 << 0;
const UNLOCK_ENA: u32 = 1 << 1;
const LOCK_DONE: u32 = 1 << 2;
// Of EXTMEM_ICACHE_SYNC_CTRL_REG.
const INVALIDATE_ENA: u32 = 1 << 0;
const SYNC_DONE: u32 = 1 << 1;
// Of EXTMEM_ICACHE_PRELOAD_CTRL_REG.
const PRELOAD_ENA: u32 = 1 << 0;
const PRELOAD_DONE: u32 = 1 << 1;
const PRELOAD_ORDER: u32 = 1 << 2;
// Of EXTMEM_ICACHE_AUTOLOAD_CTRL_REG.
const AUTOLOAD_ENA: u32 = 1 << 2;
const AUTOLOAD_DONE: u32 = 1 << 3;
// Of EXTMEM_ICACHE_FREEZE_REG.
const FREEZE_ENA: u32 = 1 << 0;
const FREEZE_MODE: u32 = 1 << 1;
const FREEZE_DONE: u32 = 1 << 2;

/// The bytes of a block.
pub(super) const BLOCK: u32 = 32;
const WAYS: usize = 8;
/// The sets: 16 KB in blocks of 32 bytes, eight to a set.
const SETS: usize = 64;

/// The cycles that an invalidation takes for each set that it has blocks of. An
/// ESP32-C3 of revision 0.4 took 7 cycles of a CPU at 160 MHz longer for one
/// block than this model without them, and 322 longer for 2048.
const SET_CYCLES: u64 = 5;

/// The bits of an entry of the MMU, and the one that has it map nothing.
const ENTRY: u32 = 0x1FF;
const INVALID: u32 = 1 << 8;
const ENTRIES: usize = 128;
/// The bits of an address in a page.
const PAGE_BITS: u32 = 16;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Line {
    /// The number of the block among those of the MMU's addresses.
    block: u32,
    is_valid: bool,
    is_locked: bool,
    /// How many blocks the cache had read before this one.
    order: u64,
}

/// A block that is being read from the flash.
#[derive(Clone, Debug)]
struct Fill {
    /// The number of the block among those of the CPU's addresses, as the other
    /// bus does not see what has arrived.
    block: u32,
    /// Its place among the lines.
    place: usize,
    /// What has arrived of it.
    data: Vec<u8>,
}

#[derive(Clone, Copy, Debug)]
struct Preload {
    /// The next block, and how many are left.
    block: u32,
    left: u32,
    descends: bool,
}

#[derive(Clone)]
pub(super) struct Cache {
    registers: Registers,
    /// By set and way.
    lines: Vec<Line>,
    /// The blocks, in the order of `lines`.
    data: Vec<u8>,
    /// How many blocks it has read.
    count: u64,
    fill: Option<Fill>,
    mmu: Vec<u32>,
    preload: Option<Preload>,
    /// The cycle at which the last invalidation is over.
    sync_end: u64,
}

impl Cache {
    pub fn new(registers: Registers) -> Cache {
        Cache {
            registers,
            lines: vec![Line::default(); SETS * WAYS],
            data: vec![0; SETS * WAYS * BLOCK as usize],
            count: 0,
            fill: None,
            mmu: vec![INVALID; ENTRIES],
            preload: None,
            sync_end: 0,
        }
    }

    /// Refuse an access at `address` of one of [`WINDOWS`] while the cache does
    /// not take it. The hardware reports one with an interrupt, and what it
    /// reads is not documented.
    pub fn access_check(&self, address: u32, bus: &BusCx) -> Result<(), Refused> {
        self.access_check_with(address, bus.shared::<Shared>())
    }

    #[inline]
    pub fn access_check_with(&self, address: u32, shared: &Shared) -> Result<(), Refused> {
        let is_data = address <= WINDOWS[0].1;
        let shut = self.registers.of(ICACHE_CTRL1) >> u32::from(is_data) & 1 != 0;
        if self.registers.of(ICACHE_CTRL) & 1 == 0 || !shared.clocks.cache_runs() {
            return Err(Refused::Undefined("an access to the flash while the cache is off"));
        }
        if !shared.cache_has_sram0 {
            return Err(Refused::Undefined(
                "an access to the flash while the CPU has SRAM 0, which the cache needs \
                 (PMS_INTERNAL_SRAM_USAGE_CPU_CACHE)",
            ));
        }
        if shut {
            return Err(Refused::Undefined(
                "an access to the flash while its bus is off (EXTMEM_ICACHE_CTRL1)",
            ));
        }
        Ok(())
    }

    /// The place among `lines` of the block that has the address `address`.
    #[inline]
    fn find(&self, address: u32) -> Option<usize> {
        let block = (address & LINEAR) / BLOCK;
        let set = block as usize % SETS * WAYS;
        let ways = &self.lines[set..set + WAYS];
        let way = ways.iter().position(|line| line.is_valid && line.block == block)?;
        Some(set + way)
    }

    /// What the cache has at `address`, if it is there. Of a block that is
    /// being read that is what has arrived, even if it was invalidated since.
    #[inline]
    pub fn get(&self, address: u32, size: Size) -> Option<u32> {
        let offset = (address % BLOCK) as usize;
        let bytes = match &self.fill {
            Some(fill) if fill.block == address / BLOCK => {
                fill.data.get(offset..offset + size.bytes() as usize)?
            }
            fill => {
                let place = self.find(address)?;
                if fill.as_ref().is_some_and(|fill| fill.place == place) {
                    return None;
                }
                let start = place * BLOCK as usize + offset;
                &self.data[start..start + size.bytes() as usize]
            }
        };
        Some(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    /// Whether the block around `address` is being read for its bus.
    pub fn is_filling(&self, address: u32) -> bool {
        self.fill.as_ref().is_some_and(|fill| fill.block == address / BLOCK)
    }

    /// Whether any block is being read.
    pub fn is_busy(&self) -> bool {
        self.fill.is_some()
    }

    /// The address in the flash of the block around `address`.
    pub fn flash_address(&self, address: u32) -> Result<u32, Refused> {
        let linear = address & LINEAR;
        let entry = self.mmu[(linear >> PAGE_BITS) as usize];
        if entry & INVALID != 0 {
            return Err(Refused::Undefined("an access to the flash at a page that is not mapped"));
        }
        Ok((entry << PAGE_BITS | linear & 0xFFFF) & !(BLOCK - 1))
    }

    /// Refuse a miss that the cache does not go on from.
    pub fn miss_check(&self) -> Result<(), Refused> {
        match self.registers.of(ICACHE_FREEZE) & FREEZE_ENA {
            0 => Ok(()),
            _ => Err(Refused::Unmodelled("an access that misses while the cache is frozen")),
        }
    }

    /// Begin to read the block around `address`. Its line is taken at once.
    pub fn fill_start(&mut self, address: u32) {
        let block = (address & LINEAR) / BLOCK;
        let set = block as usize % SETS * WAYS;
        let ways = &self.lines[set..set + WAYS];
        // "when all ways within the cache are locked, the cache will replace
        // data, as if it was not locked" (section 3.3.3.3).
        let rank = |line: &Line| (line.is_valid, line.is_valid && line.is_locked, line.order);
        let place = self.find(address).unwrap_or_else(|| {
            set + (0..WAYS).min_by_key(|&way| rank(&ways[way])).expect("a set has ways")
        });
        let is_locked = self.is_prelocked(block * BLOCK);
        self.lines[place] = Line { block, is_valid: true, is_locked, order: self.count };
        self.count += 1;
        self.fill = Some(Fill { block: address / BLOCK, place, data: Vec::new() });
    }

    /// Take a word of the block that is being read. With the last one the line
    /// has the block, unless it was invalidated since.
    pub fn fill_word(&mut self, word: [u8; WORD]) {
        // The cache was reset during the transfer.
        let Some(fill) = &mut self.fill else { return };
        fill.data.extend(word);
        if fill.data.len() == BLOCK as usize {
            self.data[fill.place * BLOCK as usize..][..BLOCK as usize].copy_from_slice(&fill.data);
            self.fill = None;
        }
    }

    /// Give up the block that is being read, as the controllers were reset.
    pub fn fill_drop(&mut self) {
        if let Some(fill) = self.fill.take() {
            self.lines[fill.place].is_valid = false;
        }
    }

    /// Whether the block at `linear` is in one of the two sections that are
    /// locked as they are filled. Their sizes are in bytes, which the header
    /// does not say.
    // TODO: measure on hardware the unit of the sizes.
    fn is_prelocked(&self, linear: u32) -> bool {
        let sizes = self.registers.of(ICACHE_PRELOCK_SCT_SIZE);
        let sections =
            [(ICACHE_PRELOCK_SCT0_ADDR, sizes >> 16), (ICACHE_PRELOCK_SCT1_ADDR, sizes & 0xFFFF)];
        sections.iter().enumerate().any(|(n, &(address, size))| {
            let start = self.registers.of(address) & LINEAR;
            self.registers.of(ICACHE_PRELOCK_CTRL) >> n & 1 != 0
                && (start..start + size).contains(&linear)
        })
    }

    /// Do `change` to each line that holds one of `blocks` blocks from the
    /// address `address` on.
    fn lines_change(&mut self, address: u32, blocks: u32, change: impl Fn(&mut Line)) {
        let first = (address & LINEAR) / BLOCK;
        for line in &mut self.lines {
            if line.is_valid && (first..first.saturating_add(blocks)).contains(&line.block) {
                change(line);
            }
        }
    }

    /// The next block to read ahead, by its address for the CPU and that in the
    /// flash, if there is one that the cache does not have.
    pub fn preload_next(&mut self) -> Option<(u32, u32)> {
        while let Some(Preload { block, left, descends }) = self.preload {
            if left == 0 {
                self.preload = None;
                break;
            }
            let next = if descends { block.wrapping_sub(1) } else { block + 1 };
            self.preload = Some(Preload { block: next, left: left - 1, descends });
            let address = block.wrapping_mul(BLOCK);
            // "The bit is used to disable checking mmu entry fault by preload
            // operation", and is set after a reset.
            if self.find(address).is_none()
                && let Ok(flash) = self.flash_address(address)
            {
                return Some((address, flash));
            }
        }
        None
    }

    fn entry_index(address: u32) -> usize {
        ((address - MMU.0) / 4) as usize
    }

    /// The MMU's entry at `address` of its table.
    pub fn entry(&self, address: u32) -> Result<u32, Refused> {
        self.mmu.get(Cache::entry_index(address)).copied().ok_or(Refused::NoModel)
    }

    pub fn entry_set(&mut self, address: u32, value: u32) -> Result<(), Refused> {
        let entry = self.mmu.get_mut(Cache::entry_index(address)).ok_or(Refused::NoModel)?;
        *entry = value & ENTRY;
        Ok(())
    }

    pub fn read(&self, offset: u32, cycle: u64) -> Result<u32, Refused> {
        let value = self.registers.get(offset)?;
        Ok(match offset {
            ICACHE_LOCK_CTRL => LOCK_DONE,
            ICACHE_SYNC_CTRL if cycle < self.sync_end => INVALIDATE_ENA,
            ICACHE_SYNC_CTRL => SYNC_DONE,
            ICACHE_PRELOAD_CTRL => {
                let is_busy = self.preload.is_some();
                value & PRELOAD_ORDER | if is_busy { PRELOAD_ENA } else { PRELOAD_DONE }
            }
            ICACHE_AUTOLOAD_CTRL => value | AUTOLOAD_DONE,
            ICACHE_FREEZE if value & FREEZE_ENA != 0 => value | FREEZE_DONE,
            // No access that would raise one goes on.
            // ESP-IDF reads those that clear it to set a bit, and no document
            // says what they read as.
            CACHE_ILG_INT_ST
            | CORE0_ACS_CACHE_INT_ST
            | CACHE_ILG_INT_CLR
            | CORE0_ACS_CACHE_INT_CLR => 0,
            // "1: in idle state, 0: not in idle state".
            CACHE_STATE => u32::from(!self.is_busy()),
            CLOCK_GATE => 1,
            _ if kept_bits(offset).is_some() => value,
            _ => return Err(Refused::NoModel),
        })
    }

    pub fn write(&mut self, offset: u32, value: u32, cycle: u64) -> Result<(), Refused> {
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        match offset {
            ICACHE_CTRL if value & 1 == 0 && self.preload.is_some() => {
                return unmodelled("turning the cache off during a preload");
            }
            ICACHE_LOCK_CTRL => {
                let address = self.registers.of(ICACHE_LOCK_ADDR);
                let blocks = self.registers.of(ICACHE_LOCK_SIZE);
                match value & (LOCK_ENA | UNLOCK_ENA) {
                    0 => {}
                    LOCK_ENA => self.lines_change(address, blocks, |line| line.is_locked = true),
                    UNLOCK_ENA => self.lines_change(address, blocks, |line| line.is_locked = false),
                    _ => return Err(Refused::Undefined("to lock and unlock the cache at once")),
                }
                return Ok(());
            }
            ICACHE_SYNC_CTRL => {
                if value & INVALIDATE_ENA != 0 {
                    let address = self.registers.of(ICACHE_SYNC_ADDR);
                    // The boot ROM's function that invalidates all of the cache
                    // writes an address and a size of 0.
                    let blocks = match self.registers.of(ICACHE_SYNC_SIZE) {
                        0 => u32::MAX,
                        blocks => blocks,
                    };
                    // "the Manual-Invalidate operations will only work on the
                    // unlocked data" (section 3.3.3.3).
                    self.lines_change(address, blocks, |line| line.is_valid = line.is_locked);
                    self.sync_end = cycle + SET_CYCLES * u64::from(blocks.min(SETS as u32));
                }
                return Ok(());
            }
            ICACHE_PRELOAD_CTRL if value & PRELOAD_ENA != 0 => {
                if self.preload.is_some() {
                    return Err(Refused::Undefined("a preload of the cache during another"));
                }
                self.preload = Some(Preload {
                    block: self.registers.of(ICACHE_PRELOAD_ADDR) / BLOCK,
                    left: self.registers.of(ICACHE_PRELOAD_SIZE),
                    descends: value & PRELOAD_ORDER != 0,
                });
            }
            ICACHE_AUTOLOAD_CTRL if value & AUTOLOAD_ENA != 0 => {
                return unmodelled("the autoload of the cache");
            }
            CACHE_STATE | CACHE_ILG_INT_ST | CORE0_ACS_CACHE_INT_ST => return Err(READ_ONLY),
            CACHE_ILG_INT_CLR | CORE0_ACS_CACHE_INT_CLR => return Ok(()),
            CLOCK_GATE if value & 1 == 0 => {
                return unmodelled("the cache with the clock of its registers stopped");
            }
            CLOCK_GATE => {}
            CACHE_WRAP_AROUND_CTRL if value & 1 != 0 => {
                return unmodelled("a read of the flash that wraps around in the block");
            }
            ICACHE_TAG_POWER_CTRL | CACHE_MMU_POWER_CTRL if value & 2 != 0 => {
                return unmodelled("the memory of the cache or of the MMU without its power");
            }
            IBUS_PMS_TBL_LOCK..=DBUS_PMS_TBL_ATTR if value != self.registers.get(offset)? => {
                return unmodelled("the permissions of the flash's addresses");
            }
            _ => {}
        }
        let kept = kept_bits(offset).ok_or(Refused::NoModel)?;
        self.registers.set(offset, value & kept)
    }

    /// Lose what it holds, as a reset by SYSTEM_ICACHE_RESET does.
    pub fn clear(&mut self) {
        self.lines.fill(Line::default());
        self.fill = None;
    }
}

/// The bits of the register at `offset` that hold what is written.
fn kept_bits(offset: u32) -> Option<u32> {
    Some(match offset {
        ICACHE_CTRL
        | CACHE_WRAP_AROUND_CTRL
        | ICACHE_ATOMIC_OPERATE_ENA
        | CACHE_REQUEST
        | CLOCK_GATE => 1,
        ICACHE_CTRL1 | ICACHE_PRELOCK_CTRL | CACHE_ENCRYPT_DECRYPT_RECORD_DISABLE => 3,
        ICACHE_TAG_POWER_CTRL
        | CACHE_MMU_POWER_CTRL
        | CACHE_ENCRYPT_DECRYPT_CLK_FORCE_ON
        | CACHE_CONF_MISC => 7,
        ICACHE_PRELOCK_SCT0_ADDR..=ICACHE_PRELOCK_SCT_SIZE
        | ICACHE_LOCK_ADDR
        | ICACHE_SYNC_ADDR
        | ICACHE_PRELOAD_ADDR => u32::MAX,
        ICACHE_LOCK_SIZE | ICACHE_PRELOAD_SIZE => 0xFFFF,
        ICACHE_SYNC_SIZE => 0x7F_FFFF,
        ICACHE_PRELOAD_CTRL => PRELOAD_ORDER,
        ICACHE_AUTOLOAD_CTRL => 0x73,
        // The sections of the autoload, and the addresses whose accesses the
        // counters count. Neither has a model that reads them.
        ICACHE_AUTOLOAD_SCT0_ADDR..=DBUS_TO_FLASH_END_VADDR => u32::MAX,
        CACHE_ILG_INT_ENA => 0x1A3,
        CORE0_ACS_CACHE_INT_ENA => 0x3F,
        ICACHE_FREEZE => FREEZE_ENA | FREEZE_MODE,
        IBUS_PMS_TBL_LOCK..=DBUS_PMS_TBL_ATTR => 0xFFF,
        // "0: Internal Memory, 1: External Memory", in the order of its bits.
        CACHE_MMU_OWNER => 0xF,
        REG_DATE => 0x0FFF_FFFF,
        _ => return None,
    })
}
