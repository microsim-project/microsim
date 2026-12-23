//! The data accesses of the instruction in progress, which a core replays
//! when it carries on after waiting for one.
//!
//! See [`crate::cpu`] on waiting for the bus mid-instruction. Both cores
//! work this way.

use crate::cpu::{Access, Stop};
use crate::{Answer, Bus, Width};

/// What each data access of the instruction in progress came to: the value
/// read, or 0 for a write.
#[derive(Clone, Debug, Default)]
pub(crate) struct Journal {
    done: Vec<u16>,
    /// The access that is next.
    next: usize,
}

impl Journal {
    /// Forget the accesses, for a new instruction.
    pub(crate) fn clear(&mut self) {
        self.done.clear();
        self.next = 0;
    }

    /// Go back to the first access, to replay the instruction.
    pub(crate) fn rewind(&mut self) {
        self.next = 0;
    }

    /// Record what the access the instruction waited for came to.
    pub(crate) fn answer(&mut self, value: u16) {
        self.done.push(value);
    }

    /// Read `width` at `addr`, or take it from the journal when a replay
    /// has it.
    pub(crate) fn read<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        width: Width,
    ) -> Result<u16, Stop> {
        if let Some(&value) = self.done.get(self.next) {
            self.next += 1;
            return Ok(value);
        }
        match bus.read(addr, width)? {
            Answer::Now(value) => {
                let value = value & width.mask();
                self.done.push(value);
                self.next += 1;
                Ok(value)
            }
            Answer::Io => Err(Stop::Io(Access::Read(addr, width))),
        }
    }

    /// Write `value` of `width` to `addr`, unless a replay did so already.
    pub(crate) fn write<B: Bus>(
        &mut self,
        bus: &mut B,
        addr: u32,
        width: Width,
        value: u16,
    ) -> Result<(), Stop> {
        if self.next < self.done.len() {
            self.next += 1;
            return Ok(());
        }
        let value = value & width.mask();
        match bus.write(addr, width, value)? {
            Answer::Now(()) => {
                self.done.push(0);
                self.next += 1;
                Ok(())
            }
            Answer::Io => Err(Stop::Io(Access::Write(addr, width, value))),
        }
    }
}
