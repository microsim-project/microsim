//! The message RAM: RM0456 rev 7 section 70.3.6 and figure 888.

use microsim_core::peripheral::BusCx;
use microsim_core::{Finding, FindingKind};

// Where its sections start, in words.
pub const STANDARD_FILTERS: u32 = 0;
pub const EXTENDED_FILTERS: u32 = 0x070 / 4;
/// The two Rx FIFOs.
pub const RECEIVED: [u32; 2] = [0x0B0 / 4, 0x188 / 4];
pub const EVENTS: u32 = 0x260 / 4;
pub const BUFFERS: u32 = 0x278 / 4;

/// The words of an element of an Rx FIFO and of a Tx buffer.
pub const ELEMENT: u32 = 18;

/// The size in bytes.
pub const SIZE: u32 = 0x350;

/// The memory, with None for a word that nothing has written.
#[derive(Clone)]
pub struct Memory {
    words: Vec<Option<u32>>,
    /// [`crate::Shared::pram_losses`] as it saw it last.
    losses: u32,
}

impl Memory {
    pub fn new() -> Memory {
        Memory { words: vec![None; SIZE as usize / 4], losses: 0 }
    }

    /// Lose what it holds, if a Stop mode has had PWR switch it off.
    pub fn follow(&mut self, losses: u32) {
        if losses != self.losses {
            *self = Memory { losses, ..Memory::new() };
        }
    }

    /// Read a word. That nothing has written it is a finding of `by`.
    pub fn read(&self, word: u32, by: &'static str, cx: &mut BusCx) -> u32 {
        self.words[word as usize].unwrap_or_else(|| {
            let kind = FindingKind::UnwrittenMemory;
            cx.report(Finding { kind, net: None, time: cx.time(), by, component: () });
            0
        })
    }

    pub fn write(&mut self, word: u32, value: u32) {
        self.words[word as usize] = Some(value);
    }
}
