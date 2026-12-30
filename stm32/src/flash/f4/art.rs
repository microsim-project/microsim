//! When the flash answers the core: the wait states, the prefetch and the two
//! caches, RM0383 rev 4 section 3.4.
//!
//! "Each flash memory read operation provides 128 bits", and takes a cycle and
//! the wait states. The prefetch reads "the next sequential instruction line".
//! The instruction cache can "retain 64 lines of 128 bits", and the data cache
//! "8 rows". The least recently used one is replaced. Reads of data "have
//! priority" over those of instructions (section 3.4.2).
//!
//! The manual does not say when each read starts. The rules here are fitted to
//! the cycles of 720 short programs on an STM32F411RET6:
//!
//! - The flash keeps the row it read last for instructions, and one for data,
//!   with the caches off too.
//! - One row is read at a time. A read of data goes before one of instructions
//!   that has not started.
//! - The prefetch reads the row after the last one, once that has come. A read
//!   of another row aborts it, and after one of data it starts again.
//! - A prefetched row goes into the instruction cache only if the core had to
//!   wait for it. A row that comes from the cache has the one after it
//!   prefetched, in place of what was.
//! - The manual has the instruction cache answer "without inserting any delay".
//!   On the chip, the first row to come from it right after one was written to
//!   it takes a cycle more.
//!
//! Only the time is modelled. What the core reads is what the flash holds, also
//! where a cache would hold a row from before an erase.
//
// TODO: measure on hardware, and model: a DMA reading the flash, which competes
// with the core for it, a read of the OTP area or the option bytes, code and
// data in the system memory, and the caches after a reset.

use microsim_arm::wait_states::{DataRead, WaitStates};

use super::{DCEN, DCRST, ICEN, ICRST, LATENCY, PRFTEN};

/// The lines of the instruction cache and the data cache.
const INSTRUCTION_LINES: usize = 64;
const DATA_LINES: usize = 8;

/// The number of the 128-bit row at `addr`. The flash is at 0 too, below this
/// many bytes.
fn row(addr: u32) -> u32 {
    (addr & 0x07FF_FFFF) >> 4
}

/// The rows that a cache holds, the least recently used first.
#[derive(Default)]
struct Cache(Vec<u32>);

impl Cache {
    /// Whether the cache holds `row`, which it is then the last to replace.
    fn hit(&mut self, row: u32) -> bool {
        let Some(at) = self.0.iter().rposition(|&held| held == row) else { return false };
        self.0[at..].rotate_left(1);
        true
    }

    /// Put `row` into the cache, of `lines` lines.
    fn fill(&mut self, row: u32, lines: usize) {
        if self.hit(row) {
            return;
        }
        if self.0.len() == lines {
            self.0.remove(0);
        }
        self.0.push(row);
    }
}

/// What the flash reads, or read last.
#[derive(Default, PartialEq, Eq)]
enum Reading {
    #[default]
    Nothing,
    /// Instructions, from cycle `start`. The flash was free from `free`.
    Instructions { start: i64, free: i64 },
    /// What the core has not asked for.
    Prefetch,
}

/// The flash interface, as [`WaitStates`].
#[derive(Default)]
pub(super) struct Accelerator {
    latency: i64,
    prefetches: bool,
    caches_instructions: bool,
    caches_data: bool,
    instructions: Cache,
    data: Cache,
    /// The row that instructions come from, and when it is there.
    row: Option<u32>,
    ready: i64,
    /// The row that data comes from.
    data_row: Option<u32>,
    reading: Reading,
    /// When the flash can start the next read.
    free: i64,
    /// The prefetched row, and when it is there.
    prefetched: Option<(u32, i64)>,
    /// The row to prefetch next, and from when.
    next: Option<(u32, i64)>,
    /// When a row was last written to the instruction cache.
    filled: i64,
}

impl Accelerator {
    /// The cycles of a read of a row.
    fn access(&self) -> i64 {
        1 + self.latency
    }

    /// Start the prefetch that waits, if it does so before cycle `at`.
    fn prefetch(&mut self, at: i64) {
        let Some((row, from)) = self.next else { return };
        let start = from.max(self.free);
        if start >= at {
            return;
        }
        self.next = None;
        let is_there = self.row == Some(row)
            || self.prefetched.is_some_and(|(prefetched, _)| prefetched == row)
            || self.caches_instructions && self.instructions.0.contains(&row);
        if !is_there {
            self.free = start + self.access();
            self.prefetched = Some((row, self.free));
            self.reading = Reading::Prefetch;
        }
    }

    /// Abort the prefetch that runs in cycle `at`. Returns the row it read.
    fn prefetch_abort(&mut self, at: i64) -> Option<u32> {
        if self.reading != Reading::Prefetch {
            return None;
        }
        let (row, _) = self.prefetched.take_if(|&mut (_, ready)| ready > at)?;
        self.free = at;
        self.reading = Reading::Nothing;
        Some(row)
    }

    /// Copy the row that instructions come from into their cache.
    fn cache_fill(&mut self, row: u32) {
        if self.caches_instructions {
            self.instructions.fill(row, INSTRUCTION_LINES);
            self.filled = self.ready;
        }
    }
}

impl WaitStates for Accelerator {
    /// `control` is FLASH_ACR.
    fn control(&mut self, control: u32) {
        self.latency = i64::from(control & LATENCY);
        self.prefetches = control & PRFTEN != 0;
        self.caches_instructions = control & ICEN != 0;
        self.caches_data = control & DCEN != 0;
        if !self.prefetches {
            (self.prefetched, self.next) = (None, None);
        }
        if control & ICRST != 0 {
            self.instructions = Cache::default();
        }
        if control & DCRST != 0 {
            self.data = Cache::default();
        }
    }

    fn fetch(&mut self, addr: u32, at: i64, earliest: i64) -> i64 {
        if self.latency == 0 {
            return at + 1;
        }
        let row = row(addr);
        if self.row == Some(row) {
            return self.ready.max(at + 1);
        }
        self.prefetch(at);
        if let Some((_, ready)) = self.prefetched.take_if(|&mut (prefetched, _)| prefetched == row)
        {
            self.row = Some(row);
            self.ready = ready.max(at + 1);
            self.next = Some((row + 1, self.ready - 1));
            if ready > at {
                self.cache_fill(row);
            }
            return self.ready;
        }
        if self.caches_instructions && self.instructions.hit(row) {
            if self.prefetches {
                self.prefetch_abort(at);
                self.prefetched = None;
                self.next = Some((row + 1, at + 1));
            }
            self.row = Some(row);
            self.ready = at + 1 + i64::from(at <= self.filled);
            return self.ready;
        }
        self.prefetch_abort(at);
        let start = at.max(earliest).max(self.free);
        self.reading = Reading::Instructions { start, free: self.free };
        self.free = start + self.access();
        self.row = Some(row);
        self.ready = self.free;
        self.cache_fill(row);
        self.next = self.prefetches.then_some((row + 1, self.ready));
        self.ready
    }

    fn read(&mut self, addr: u32, at: i64) -> DataRead {
        let row = row(addr);
        if self.latency == 0 || self.data_row == Some(row) {
            return DataRead { arrives: at + 1, delays_fetch: 0 };
        }
        self.data_row = Some(row);
        if self.caches_data && self.data.hit(row) {
            return DataRead { arrives: at + 1, delays_fetch: 0 };
        }
        if self.caches_data {
            self.data.fill(row, DATA_LINES);
        }
        self.prefetch(at);
        if let Some(aborted) = self.prefetch_abort(at) {
            self.next = Some((aborted, self.free));
        }
        // Data goes before instructions whose read has not started.
        if let Reading::Instructions { start, free } = &mut self.reading
            && *start >= at
        {
            let arrives = at.max(*free) + 1 + self.latency;
            (*start, *free) = (arrives, arrives);
            let ready = arrives + 1 + self.latency;
            let delays_fetch = ready - self.free;
            (self.free, self.ready) = (ready, ready);
            return DataRead { arrives, delays_fetch };
        }
        self.reading = Reading::Nothing;
        self.free = at.max(self.free) + self.access();
        DataRead { arrives: self.free, delays_fetch: 0 }
    }

    fn misses(&self, addr: u32) -> bool {
        let row = row(addr);
        self.latency != 0
            && self.row != Some(row)
            && !(self.caches_instructions && self.instructions.0.contains(&row))
            && self.prefetched.is_none_or(|(prefetched, _)| prefetched != row)
    }
}

#[cfg(test)]
mod tests;
