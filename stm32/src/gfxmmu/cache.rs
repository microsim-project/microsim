//! What the cache of the GFXMMU may hold: RM0456 rev 7 section 21.4.3.

use microsim_core::PeripheralFault;

/// "three lines are needed".
const LINES: usize = 3;

/// What the memory and a line have to do with each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// They have the same data.
    Clean,
    /// The line has what was written, and the memory may not.
    Dirty,
    /// The memory was written past the cache since.
    Stale,
}

#[derive(Clone, Copy, Debug)]
struct Line {
    /// The address of the block in the memory, over its size.
    block: u32,
    /// The virtual buffer that it was reached through.
    buffer: usize,
    state: State,
}

/// The lines that the cache may hold, the last used last.
#[derive(Clone, Debug, Default)]
pub struct Cache(Vec<Line>);

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Cache {
    /// Take a cacheable access to `block`, through `buffer`. Each miss evicts
    /// what there is, but while the caching is forced.
    pub fn access(
        &mut self,
        block: u32,
        buffer: usize,
        writes: bool,
        is_forced: bool,
    ) -> Result<(), PeripheralFault> {
        let found = self.0.iter().position(|line| line.block == block);
        let mut line = match found {
            Some(index) => self.0.remove(index),
            None => {
                if !is_forced {
                    self.0.clear();
                } else if self.0.len() == LINES {
                    self.0.remove(0);
                }
                Line { block, buffer, state: State::Clean }
            }
        };
        if line.state == State::Stale {
            return unmodelled(
                "an access to what the cache of the GFXMMU may hold, as the memory has changed \
                 since without an invalidation (GFXMMU_CCR FI)",
            );
        }
        if writes {
            line.state = State::Dirty;
        }
        self.0.push(line);
        Ok(())
    }

    /// Take an access to `block` that goes past the cache. Unless the caching
    /// is forced, it evicts the lines "if the buffer has data cached".
    pub fn pass(
        &mut self,
        block: u32,
        buffer: usize,
        writes: bool,
        is_forced: bool,
    ) -> Result<(), PeripheralFault> {
        if !is_forced {
            self.0.retain(|line| line.buffer != buffer);
        }
        let Some(line) = self.0.iter_mut().find(|line| line.block == block) else { return Ok(()) };
        if line.state == State::Dirty {
            return unmodelled(
                "an access past the cache of the GFXMMU to what that may hold, without a flush \
                 (GFXMMU_CCR FF)",
            );
        }
        if writes {
            line.state = State::Stale;
        }
        Ok(())
    }

    /// Have the memory hold what was written.
    pub fn flush(&mut self) {
        let dirty = self.0.iter_mut().filter(|line| line.state == State::Dirty);
        dirty.for_each(|line| line.state = State::Clean);
    }

    /// Lose the lines.
    pub fn invalidate(&mut self) -> Result<(), PeripheralFault> {
        if self.0.iter().any(|line| line.state == State::Dirty) {
            return unmodelled(
                "losing what the cache of the GFXMMU may hold of what was written, without a \
                 flush (GFXMMU_CCR FF)",
            );
        }
        self.0.clear();
        Ok(())
    }
}
