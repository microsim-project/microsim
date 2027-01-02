//! When the flash and the RAM answer the core: the wait states and the
//! instruction cache, 4413_417 v1.11 sections 4.1.3.1, 4.2 and 4.3.8.
//!
//! # The flash
//!
//! It has 2 wait states with the cache off, and 3 with it on, for what the
//! cache does not have. A hit "has a 0 wait-state delay". The cache has 2048
//! bytes (section 4.3.10.2), and is off after a reset.
//!
//! The document does not say how wide the flash is, how the cache maps it or
//! when a read starts. The rules here are fitted to the cycles of 792 short
//! programs on an nRF52840-QIAA-D:
//!
//! - A read is of a row of 16 bytes. The flash keeps the row it read last for
//!   instructions, and one for data, with the cache off too.
//! - One row is read at a time. A read of data goes before one of instructions
//!   that has not started.
//! - The cache has 128 lines of a row each, and a row can be in only one of
//!   them. The third wait state is the cycle in which it looks for the row,
//!   before the flash reads that.
//! - A branch can leave a row that has just come for one in the cache. The
//!   cache does not keep such a row.
//! - A read of data that is not in the row kept takes 3 wait states, whatever
//!   the cache does. The next read can start a cycle before the data comes.
//! - The cache works from 167 cycles after it is enabled. Until then the flash
//!   answers as without it.
//! - While CONFIG enables writing or erasing, which keeps the cache empty, no
//!   row is kept for instructions, and each fetch has the 2 wait states. The
//!   cache works again at once after that.
//!
//! The profiling counts each word that the core fetches from the flash. It is a
//! hit if the row is the last one or in the cache, and also until the cache
//! works. On the chip there is often one hit fewer in a program, for a fetch
//! that the core takes back.
//!
//! # The RAM
//!
//! It has no wait states, and nine slaves on the bus (section 4.2.1). Loads and
//! stores take the cycles that they do in the core's manual. Fetches over the
//! system bus do not: "instructions fetched from the system bus take two
//! cycles", and "back-to-back instruction fetches from the system bus are not
//! possible" (100166 0001-04 section 2.3.1). The Code RAM is on the ICode bus,
//! where a fetch takes one.
//!
//! A load goes before a fetch. On the chip, it takes a cycle more if a fetch
//! has the bus in its cycle: the system bus, or a slave of the RAM.
//!
//! # How well that fits
//!
//! Of 488 programs that the rules were not fitted to, 97 % take the cycles that
//! they do on the chip if they are in the cache, 89 % if that is empty, and of
//! 440, 86 % with the cache off, 90 % in the Code RAM and 82 % in the Data RAM.
//! Most others are off by a cycle or two, and all together by 0.1 to 1.1 %.
//
// TODO: measure on hardware:
// - EasyDMA reading the flash or the RAM, which competes with the core.
// - Loads from the flash while CONFIG enables writing or erasing, and fetches
//   then with the cache off, and what the cache counts in both.
// - Stores while code runs from the RAM, some of which take a cycle or more
//   longer on the chip. The rule for them is not known.

use std::sync::Arc;
use std::sync::atomic::AtomicU32;
use std::sync::atomic::Ordering::Relaxed;

use microsim_arm::wait_states::{DataRead, WaitStates};

/// What the NVMC says of the flash: the cache is on, CONFIG enables writing or
/// erasing, and the cache counts.
pub(crate) const CACHE: u32 = 1;
pub(crate) const CHANGES: u32 = 2;
pub(crate) const PROFILE: u32 = 4;

/// Section 4.3.10.2: 2048 bytes, in lines of a row.
const LINES: usize = 128;

/// The cycles of a read of a row, for instructions and for data.
const READ: i64 = 3;
const READ_DATA: i64 = 4;

/// The cycles from the enabling of the cache until it works.
const START: i64 = 167;

/// Where the core finds the RAM on the ICode and DCode buses, and on the system
/// bus. The flash is below.
const CODE_RAM: u32 = 0x0080_0000;
const DATA_RAM: u32 = 0x2000_0000;

fn row(addr: u32) -> u32 {
    addr >> 4
}

/// The line of the cache that `row` goes into.
fn line(row: u32) -> usize {
    row as usize % LINES
}

/// The slave of the RAM that `addr` is in (section 4.2.1): eight have 8 kB, and
/// the last has the rest.
fn slave(addr: u32) -> u32 {
    ((addr & (CODE_RAM - 1)) >> 13).min(8)
}

/// A fetch from the RAM.
struct RamFetch {
    /// The cycle in which it has the bus.
    at: i64,
    /// The slave of the RAM, or `None` if it has the whole system bus.
    slave: Option<u32>,
}

/// The fetches from the flash that the cache counted: IHIT and IMISS.
#[derive(Default)]
pub(crate) struct Counters {
    pub hits: AtomicU32,
    pub misses: AtomicU32,
}

/// Section 4.3.8: the counters "do not wrap around after reaching the maximum
/// value".
fn count(counter: &AtomicU32) {
    counter.store(counter.load(Relaxed).saturating_add(1), Relaxed);
}

/// The flash and the RAM, as [`WaitStates`].
pub(crate) struct Memories {
    counters: Arc<Counters>,
    control: u32,
    /// The cache was enabled, and nothing has been fetched since.
    starts: bool,
    /// When the cache works.
    started: i64,
    /// The rows in the cache.
    lines: [Option<u32>; LINES],
    /// The row that instructions come from, and when it is there.
    row: Option<u32>,
    ready: i64,
    /// It came from the flash, for the cache.
    fills: bool,
    /// The row that data comes from.
    data_row: Option<u32>,
    /// When the last read started, if it is one of instructions, and when the
    /// flash could have started it.
    reading: Option<(i64, i64)>,
    /// When the flash can start the next read.
    free: i64,
    /// The last fetch, if it was from the RAM.
    ram_fetch: Option<RamFetch>,
    /// When the RAM has answered the last load.
    ram_free: i64,
}

impl Memories {
    pub fn new(counters: Arc<Counters>) -> Memories {
        Memories {
            counters,
            control: 0,
            starts: false,
            started: 0,
            lines: [None; LINES],
            row: None,
            ready: 0,
            fills: false,
            data_row: None,
            reading: None,
            free: 0,
            ram_fetch: None,
            ram_free: 0,
        }
    }

    /// The core asks the RAM for the instruction word at `addr` in cycle `at`.
    fn ram_fetch(&mut self, addr: u32, at: i64) -> i64 {
        let is_system = addr >= DATA_RAM;
        let at = (at + i64::from(is_system)).max(self.ram_free);
        self.ram_fetch = Some(RamFetch { at, slave: (!is_system).then(|| slave(addr)) });
        at + 1
    }

    /// The core reads the RAM at `addr` in cycle `at`.
    fn ram_read(&mut self, addr: u32, at: i64) -> DataRead {
        let at = at.max(self.ram_free);
        let waits = self.ram_fetch.as_ref().is_some_and(|fetch| {
            fetch.at == at && fetch.slave.is_none_or(|fetched| fetched == slave(addr))
        });
        self.ram_free = at + 1 + i64::from(waits);
        DataRead { arrives: self.ram_free, delays_fetch: 0 }
    }

    /// Count a fetch from the flash, if the cache is profiled.
    fn count(&self, hit: bool) {
        if self.control & PROFILE != 0 {
            count(if hit { &self.counters.hits } else { &self.counters.misses });
        }
    }

    /// Whether the cache works in cycle `at`.
    fn caches(&self, at: i64) -> bool {
        self.control & (CACHE | CHANGES) == CACHE && at >= self.started
    }
}

impl WaitStates for Memories {
    /// `control` is [`CACHE`], [`CHANGES`] and [`PROFILE`].
    fn control(&mut self, control: u32) {
        let changed = control ^ self.control;
        self.control = control;
        if changed & CACHE != 0 {
            self.starts = control & CACHE != 0;
            self.lines = [None; LINES];
        }
        if control & CHANGES != 0 {
            self.lines = [None; LINES];
            self.row = None;
            self.fills = false;
        }
    }

    fn fetch(&mut self, addr: u32, at: i64, _earliest: i64) -> i64 {
        if std::mem::take(&mut self.starts) {
            self.started = at + START;
        }
        if addr >= CODE_RAM {
            return self.ram_fetch(addr, at);
        }
        self.ram_fetch = None;
        let row = row(addr);
        if self.row == Some(row) {
            self.count(true);
            return self.ready.max(at + 1);
        }
        let caches = self.caches(at);
        let left = self.row.filter(|_| std::mem::take(&mut self.fills));
        self.row = (self.control & CHANGES == 0).then_some(row);
        if caches && self.lines[line(row)] == Some(row) {
            if let Some(left) = left
                && at <= self.ready
            {
                self.lines[line(left)] = None;
            }
            self.count(true);
            self.ready = at + 1;
            return self.ready;
        }
        self.count(!caches);
        let start = (at + i64::from(caches)).max(self.free);
        self.reading = Some((start, self.free));
        self.ready = start + READ;
        self.free = self.ready;
        if caches {
            self.lines[line(row)] = Some(row);
            self.fills = true;
        }
        self.ready
    }

    fn read(&mut self, addr: u32, at: i64) -> DataRead {
        if addr >= CODE_RAM {
            return self.ram_read(addr, at);
        }
        let row = row(addr);
        if self.data_row == Some(row) {
            return DataRead { arrives: at + 1, delays_fetch: 0 };
        }
        self.data_row = Some(row);
        // Data goes before instructions whose read has not started.
        if let Some((start, free)) = &mut self.reading
            && *start >= at
        {
            let arrives = at.max(*free) + READ_DATA;
            (*start, *free) = (arrives - 1, arrives - 1);
            let ready = *start + READ;
            let delays_fetch = ready - self.ready;
            (self.free, self.ready) = (ready, ready);
            return DataRead { arrives, delays_fetch };
        }
        self.reading = None;
        let arrives = at.max(self.free) + READ_DATA;
        self.free = arrives - 1;
        DataRead { arrives, delays_fetch: 0 }
    }

    fn keeps_address(&self) -> bool {
        true
    }

    fn misses(&self, addr: u32) -> bool {
        let row = row(addr);
        addr < CODE_RAM && self.row != Some(row) && self.lines[line(row)] != Some(row)
    }
}
