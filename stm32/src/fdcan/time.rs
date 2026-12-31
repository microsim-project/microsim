//! The timestamp and the timeout counter: RM0456 rev 7 sections 70.3.4 and
//! 70.4.8 to 70.4.11.
//!
//! Both count bit times, or multiples of them, from when INIT is cleared. The
//! model does not have them follow the resynchronisation of the bits. The
//! timestamp can be the count of TIM3 instead, which the task reads over the
//! chip's bus as it needs it.

use super::{ETOC, Regs, TOO, TOP, TOS, TSS, TSS_EXTERNAL, TSS_INTERNAL, TSW, field, reg};

#[derive(Clone, Copy, Debug)]
pub struct Time {
    /// The cycle that INIT was cleared at, while it is.
    started: Option<u64>,
    /// The cycles of a tick.
    unit: u64,
    /// The ticks since then that both counters have counted.
    ticks: u64,
    /// The timestamp counter.
    pub stamp: u16,
    /// Its value at the last start of a frame.
    pub captured: u16,
    /// A frame has started, and `captured` is to have TIM3's count.
    pub captures: bool,
    /// The timeout counter.
    pub timeout: u16,
}

impl Time {
    pub const RESET: Time = Time {
        started: None,
        unit: 1,
        ticks: 0,
        stamp: 0,
        captured: 0,
        captures: false,
        timeout: 0xFFFF,
    };

    pub fn start(&mut self, cycle: u64, unit: u64) {
        (self.started, self.unit, self.ticks) = (Some(cycle), unit, 0);
    }

    pub fn stop(&mut self) {
        self.started = None;
    }

    /// Have the timeout counter start from TOP in `tocc`.
    pub fn timeout_preset(&mut self, tocc: u32) {
        self.timeout = field(tocc, TOP) as u16;
    }
}

impl Regs {
    fn stamps(&self) -> bool {
        self.get(reg::TSCC) & TSS == TSS_INTERNAL
    }

    /// Whether the timestamps are "from TIM3 value (tim3_cnt[0:15])" (section
    /// 70.4.8).
    pub(super) fn stamps_from_tim3(&self) -> bool {
        self.get(reg::TSCC) & TSS == TSS_EXTERNAL
    }

    /// Capture the timestamp: "on start of frame (both Rx and Tx)" (section
    /// 70.4.9).
    pub(super) fn stamp_capture(&mut self) {
        self.time.captured = self.time.stamp;
        self.time.captures = self.stamps_from_tim3();
    }

    /// Whether the timeout counter counts. One that a FIFO controls stops at 0.
    fn times_out(&self) -> bool {
        let is_started = match field(self.get(reg::TOCC), TOS) {
            0 => true,
            1 => self.events.fill > 0,
            2 => self.received[0].fill > 0,
            _ => self.received[1].fill > 0,
        };
        self.get(reg::TOCC) & ETOC != 0 && is_started && self.time.timeout > 0
    }

    /// An empty FIFO presets the counter that it controls.
    pub(super) fn timeout_follow(&mut self) {
        let tocc = self.get(reg::TOCC);
        let is_empty = match field(tocc, TOS) {
            0 => false,
            1 => self.events.fill == 0,
            2 => self.received[0].fill == 0,
            _ => self.received[1].fill == 0,
        };
        if is_empty {
            self.time.timeout_preset(tocc);
        }
    }

    /// Count the ticks until `cycle`, of which none but the last wraps the
    /// timestamp or ends the timeout: see [`Regs::time_next`].
    pub(super) fn time_settle(&mut self, cycle: u64) {
        let Some(started) = self.time.started else { return };
        let ticks = cycle.saturating_sub(started) / self.time.unit;
        let passed = (ticks - self.time.ticks) as u32;
        if passed == 0 {
            return;
        }
        if self.stamps() {
            let stamp = u32::from(self.time.stamp) + passed;
            self.ir |= if stamp > 0xFFFF { TSW } else { 0 };
            self.time.stamp = stamp as u16;
        }
        if self.times_out() {
            self.time.timeout -= passed as u16;
            if self.time.timeout == 0 {
                self.ir |= TOO;
                if field(self.get(reg::TOCC), TOS) == 0 {
                    self.time.timeout_preset(self.get(reg::TOCC));
                }
            }
        }
        self.time.ticks = ticks;
    }

    /// The cycle at which a counter next sets a flag.
    pub(super) fn time_next(&self) -> Option<u64> {
        let wrap = self.stamps().then(|| 0x1_0000 - u64::from(self.time.stamp));
        let timeout = self.times_out().then_some(u64::from(self.time.timeout));
        let ticks = self.time.ticks + wrap.into_iter().chain(timeout).min()?;
        Some(self.time.started? + ticks * self.time.unit)
    }
}
