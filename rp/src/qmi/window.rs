//! The address windows of the RP2350's external memory, and their cache: RP2350
//! datasheet section 4.4.1.
//!
//! The memory is there four times, by bits 27 and 26 of the address:
//!
//! - at 0x10 a read looks in the cache, and a miss puts the line in it,
//! - at 0x14 a read goes to the flash,
//! - at 0x18 a write maintains a line of the cache, with the operation that the
//!   lowest three bits of its address select,
//! - at 0x1C a read goes to the flash without address translation.
//!
//! The cache is "16 kB, two-way set-associative", with lines of 8 bytes. It
//! caches the address before its translation. "Initially, the state of all
//! cache lines is undefined", so an access that would look at a line which has
//! not been invalidated since the chip got its supply is a fault. The lines
//! keep their state over a reset.
//!
//! The memory is read-only, which is "implemented by downgrading writes to
//! reads, so writes will still cause allocation of an address, but have no
//! other effect". Only the lines that are pinned in the upper half of the
//! space, which no flash is in, can be written: the cache as SRAM.
//!
//! "Cache eviction policy is random, and the cache only makes one attempt to
//! select an eviction way." The model evicts the two lines of a set in turn,
//! and fills a line that is invalid first. If the turn is that of a pinned
//! line, "the access is demoted to an uncached access".
//!
//! Every access counts as Secure. The core itself refuses those of U-mode to
//! the windows at 0x18 and 0x1C.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Reset, Size};

use super::{CS1, Qmi, ctrl};
use crate::Shared;
use crate::bus::Bus;

/// The sets of the cache: 16 kB in lines of 8 bytes, two to a set.
const SETS: usize = 1024;

/// The windows, by bits 27 and 26 of the address.
const CACHED: u32 = 0;
const UNCACHED: u32 = 1;
const MAINTENANCE: u32 = 2;

/// The offset into the 64 MB space of the external memory.
const SPACE: u32 = 0x03FF_FFFF;
/// The half of it that the QMI's two chip selects do not have.
const UPPER_HALF: u32 = 1 << 25;
/// The 16 MB of the second chip select.
const SECOND: u32 = 1 << 24;

/// The operations of a maintenance write that have a model.
const INVALIDATE_BY_SET_WAY: u32 = 0;
const CLEAN_BY_SET_WAY: u32 = 1;
const INVALIDATE_BY_ADDRESS: u32 = 2;
const CLEAN_BY_ADDRESS: u32 = 3;
const PIN: u32 = 7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// As after power-on: anything.
    Undefined,
    Invalid,
    /// It holds what the flash had. No line is dirty, as no write reaches the
    /// flash.
    Clean,
    Pinned,
}

/// A line of the cache.
#[derive(Clone, Copy, Debug)]
struct Line {
    state: State,
    /// The bits of the address above those that select the set.
    tag: u32,
    data: u64,
}

#[derive(Clone, Copy, Debug)]
struct Set {
    lines: [Line; 2],
    /// The line that is evicted next.
    next: usize,
}

/// The line that a miss is to fill.
#[derive(Clone, Copy, Debug)]
struct Place {
    set: usize,
    way: usize,
    tag: u32,
}

#[derive(Clone)]
struct Cache {
    sets: Vec<Set>,
}

/// The set and the tag of an address in the space.
fn set_and_tag(address: u32) -> (usize, u32) {
    ((address >> 3) as usize % SETS, address >> 13)
}

impl Cache {
    /// The cache as after power-on.
    fn new() -> Cache {
        let line = Line { state: State::Undefined, tag: 0, data: 0 };
        Cache { sets: vec![Set { lines: [line; 2], next: 0 }; SETS] }
    }

    /// The line that holds `address`, if one does.
    fn find(&self, address: u32) -> Option<&Line> {
        let (set, tag) = set_and_tag(address);
        self.sets[set].lines.iter().find(|line| line.holds(tag))
    }

    fn find_mut(&mut self, address: u32) -> Option<&mut Line> {
        let (set, tag) = set_and_tag(address);
        self.sets[set].lines.iter_mut().find(|line| line.holds(tag))
    }

    /// Check that what the cache does with `address` is known.
    fn check(&self, address: u32) -> Result<(), PeripheralFault> {
        let (set, _) = set_and_tag(address);
        match self.sets[set].lines.iter().any(|line| line.state == State::Undefined) {
            true => Err(unmodelled("the XIP cache before its lines have been invalidated")),
            false => Ok(()),
        }
    }

    /// Where a line for `address`, which the cache does not hold, goes, or None
    /// if the line to evict is pinned.
    fn evict(&mut self, address: u32) -> Option<Place> {
        let (set, tag) = set_and_tag(address);
        let Set { lines, next } = &mut self.sets[set];
        let invalid = lines.iter().position(|line| line.state == State::Invalid);
        let way = invalid.unwrap_or_else(|| {
            *next ^= 1;
            *next ^ 1
        });
        if lines[way].state == State::Pinned {
            return None;
        }
        lines[way].state = State::Invalid;
        Some(Place { set, way, tag })
    }

    fn fill(&mut self, Place { set, way, tag }: Place, data: u64) {
        self.sets[set].lines[way] = Line { state: State::Clean, tag, data };
    }

    /// Do what a write at `address` in the maintenance window does (section
    /// 4.4.1.1).
    fn maintain(&mut self, address: u32) -> Result<(), PeripheralFault> {
        // "Bit 13 of the system bus address selects the cache way."
        let (way, (set, tag)) = ((address >> 13 & 1) as usize, set_and_tag(address));
        match address & 7 {
            INVALIDATE_BY_SET_WAY => self.sets[set].lines[way].state = State::Invalid,
            // No line is dirty.
            CLEAN_BY_SET_WAY | CLEAN_BY_ADDRESS => self.check(address)?,
            INVALIDATE_BY_ADDRESS => {
                self.check(address)?;
                if let Some(line) = self.find_mut(address) {
                    line.state = State::Invalid;
                }
            }
            // It invalidates the address first, so that "each address is
            // allocated in only one cache way". The data stays.
            PIN => {
                if let Some(line) = self.find_mut(address) {
                    line.state = State::Invalid;
                }
                let line = &mut self.sets[set].lines[way];
                (line.state, line.tag) = (State::Pinned, tag);
            }
            _ => return Err(unmodelled("a cache maintenance operation of 4, 5 or 6")),
        }
        Ok(())
    }
}

impl Line {
    #[inline]
    fn holds(&self, tag: u32) -> bool {
        self.tag == tag && matches!(self.state, State::Clean | State::Pinned)
    }
}

/// What an access of `size` at `address` reads of `data`, the 8 bytes around
/// it.
#[inline]
fn lanes(data: u64, address: u32, size: Size) -> u32 {
    (data >> (8 * (address & 7)) & mask(size)) as u32
}

fn mask(size: Size) -> u64 {
    (1 << (8 * size.bytes())) - 1
}

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

/// A read of the flash that an access to a window waits for.
#[derive(Clone, Copy, Debug)]
pub(super) struct Miss {
    /// The address in the flash.
    pub address: u32,
    /// How many bytes to read: 8 for a line, or as many as the access has.
    pub bytes: u32,
    /// The line that takes them.
    fill: Option<Place>,
}

/// The QMI on the bus: its registers, and the address windows with their cache.
/// [`super::run::run`] runs alongside.
#[derive(Clone)]
pub(crate) struct External {
    pub(super) qmi: Bus<Qmi>,
    cache: Cache,
    /// The read of the flash that an access waits for, until the function takes
    /// it.
    pub(super) miss: Option<Miss>,
}

impl External {
    pub(crate) fn new(qmi: Bus<Qmi>) -> External {
        External { qmi, cache: Cache::new(), miss: None }
    }

    /// The flash has been read for `miss`, and gave `data`, the first byte in
    /// the lowest bits. Gives what the access reads.
    pub(super) fn answer(&mut self, miss: Miss, data: u64, address: u32, size: Size) -> u32 {
        match miss.fill {
            Some(place) => {
                self.cache.fill(place, data);
                lanes(data, address, size)
            }
            None => (data & mask(size)) as u32,
        }
    }

    /// Have the function read the flash for an access of `size` at `address`,
    /// which fills a line of the cache if `allocates`.
    fn defer(
        &mut self,
        address: u32,
        size: Size,
        allocates: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = address & SPACE;
        if offset & UPPER_HALF != 0 {
            let what = "the upper half of the external memory's space, where only the cache is";
            return Err(unmodelled(what));
        }
        let qmi = &self.qmi.block;
        // "Memory-mapped accesses will generate bus errors when direct serial
        // mode is enabled" (table 1403).
        if qmi.is_direct() {
            return Err(PeripheralFault::BadDataAddress { addr: address });
        }
        if offset & SECOND != 0 {
            return Err(unmodelled(CS1));
        }
        let translated = match address >> 26 & 3 {
            CACHED | UNCACHED => qmi.translate(offset),
            _ => Some(offset),
        };
        let physical = translated.ok_or(PeripheralFault::BadDataAddress { addr: address })?;
        cx.defer()?;
        let fill = if allocates { self.cache.evict(offset) } else { None };
        let (address, bytes) = match fill {
            Some(_) => (physical & !7, 8),
            None => (physical, size.bytes()),
        };
        self.miss = Some(Miss { address, bytes, fill });
        Ok(())
    }

    /// Whether the access at `address` looks in the cache. Fails if it is one
    /// that XIP_CTRL refuses.
    fn is_cached(&self, address: u32, cx: &BusCx) -> Result<bool, PeripheralFault> {
        let ctrl = cx.shared::<Shared>().xip_ctrl;
        let refuses = match address >> 26 & 3 {
            CACHED => return Ok(ctrl & ctrl::EN_SECURE != 0),
            UNCACHED => ctrl & ctrl::NO_UNCACHED_SEC != 0,
            _ => ctrl & ctrl::NO_UNTRANSLATED_SEC != 0,
        };
        match refuses {
            true => Err(PeripheralFault::BadDataAddress { addr: address }),
            false => Ok(false),
        }
    }

    fn window_read(
        &mut self,
        address: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if address >> 26 & 3 == MAINTENANCE {
            return Err(unmodelled("a read of the cache maintenance window"));
        }
        let is_cached = self.is_cached(address, cx)?;
        if is_cached {
            self.cache.check(address & SPACE)?;
            if let Some(line) = self.cache.find(address & SPACE) {
                return Ok(lanes(line.data, address, size));
            }
        }
        self.defer(address, size, is_cached, cx)?;
        Ok(0)
    }

    fn window_write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = address & SPACE;
        if address >> 26 & 3 == MAINTENANCE {
            if cx.shared::<Shared>().xip_ctrl & ctrl::POWER_DOWN != 0 {
                return Err(unmodelled("cache maintenance while the cache is powered down"));
            }
            return self.cache.maintain(offset);
        }
        let is_cached = self.is_cached(address, cx)?;
        if is_cached {
            self.cache.check(offset)?;
            if let Some(line) = self.cache.find_mut(offset) {
                if offset & UPPER_HALF != 0 {
                    let shift = 8 * (offset & 7);
                    let value = u64::from(value) & mask(size);
                    line.data = line.data & !(mask(size) << shift) | value << shift;
                }
                return Ok(());
            }
        }
        self.defer(address, size, is_cached, cx)
    }

    /// Whether `address` is in one of the windows, and not among the registers.
    fn is_window(address: u32) -> bool {
        address >> 28 == 1
    }
}

impl MemoryMapped for External {
    /// A read that the cache answers does nothing else. The counters of
    /// accesses and hits have no model.
    fn peek(&self, address: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        if address >> 26 != 0x10 >> 2 || cx.shared::<Shared>().xip_ctrl & ctrl::EN_SECURE == 0 {
            return None;
        }
        Some(lanes(self.cache.find(address & SPACE)?.data, address, size))
    }

    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match External::is_window(address) {
            true => self.window_read(address, size, cx),
            false => self.qmi.read(address, size, cx),
        }
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match External::is_window(address) {
            true => self.window_write(address, size, value, cx),
            false => self.qmi.write(address, size, value, cx),
        }
    }
}

impl Registers for External {
    /// "This memory contents do not change on reset, so pinned lines remain
    /// pinned across resets" (section 4.4.1.3). They go with the power of the
    /// XIP domain, which [`crate::powman`] has as a [`Reset::Shutdown`].
    fn reset(&mut self, initial: &External, cause: Reset, _: &mut BusCx) {
        self.qmi.clone_from(&initial.qmi);
        self.miss = None;
        if matches!(cause, Reset::PowerOn | Reset::Shutdown) {
            self.cache.clone_from(&initial.cache);
        }
    }
}
