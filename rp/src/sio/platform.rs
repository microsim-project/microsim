//! What the RP2350's SIO has of the RISC-V privileged specification: the
//! platform timer, section 3.1.8 of its datasheet, and the software interrupts.
//!
//! The timer is "usable equally by the Arm and RISC-V processors". Its 64-bit
//! counter is shared, and counts the ticks of a tick generator of its own,
//! which is off after reset, or the cycles of `clk_sys`. Each core has a
//! comparator, whose interrupt is requested "whenever the current time
//! indicated in the MTIME registers is greater than or equal to that core's
//! MTIMECMP".
//!
//! It stands still while the SIO or the tick generators have no clock, which
//! the datasheet does not say of it.
//!
//! The DBGPAUSE bits of MTIME_CTRL hold their value, as nothing here debugs the
//! cores.

use microsim_core::peripheral::BusCx;

use crate::bus::{Refused, Requests};
use crate::wake::Wake;
use crate::{Shared, ticks};

const SOFTIRQ: u32 = 0x1A0;
const MTIME_CTRL: u32 = 0x1A4;
const MTIME: u32 = 0x1B0;
const MTIMEH: u32 = 0x1B4;
const MTIMECMP: u32 = 0x1B8;
const MTIMECMPH: u32 = 0x1BC;

/// The first and the last of the registers.
pub(super) const FIRST: u32 = SOFTIRQ;
pub(super) const LAST: u32 = MTIMECMPH;

// MTIME_CTRL, table 80.
const DBGPAUSE: u32 = 0b11 << 2;
const FULLSPEED: u32 = 1 << 1;
const EN: u32 = 1 << 0;

/// How far ahead the timer waits for a comparator at once, which keeps the
/// arithmetic in range.
const AHEAD: u64 = 1 << 28;
/// What is further ahead than this does not come within a run: at 150 MHz it is
/// fifteen years.
const NEVER: u64 = 1 << 56;

pub(super) struct Platform {
    /// The cores' software interrupts, one bit each.
    software: u32,
    /// Those that were set at a cycle, and that cycle.
    software_set: (u64, u32),
    ctrl: u32,
    /// What the timer counts was at this count when its time was 0.
    zero: u64,
    /// Its time while EN is clear.
    stopped: Option<u64>,
    /// Its time while the SIO has no clock.
    gated: Option<u64>,
    /// MTIMECMP and MTIMECMPH of each core.
    compare: [u64; 2],
    /// The comparators have nothing more to do until a register is written.
    settled: bool,
    /// The interrupts: the timer's of each core in bits 0 and 1, and the
    /// software's in bits 2 and 3.
    requests: Requests,
}

/// `value` with its low half, or else its high half, replaced.
fn half_set(value: u64, high: bool, half: u32) -> u64 {
    match high {
        false => value >> 32 << 32 | u64::from(half),
        true => value & 0xFFFF_FFFF | u64::from(half) << 32,
    }
}

impl Platform {
    /// As after reset (tables 79 to 84).
    pub(super) fn new() -> Platform {
        Platform {
            software: 0,
            software_set: (0, 0),
            ctrl: DBGPAUSE | EN,
            zero: 0,
            stopped: None,
            gated: None,
            compare: [u64::MAX; 2],
            settled: false,
            requests: Requests::default(),
        }
    }

    /// How far what the timer counts has come.
    fn raw(&self, cx: &BusCx) -> u64 {
        match self.ctrl & FULLSPEED {
            0 => cx.shared::<Shared>().clocks.tick_count(ticks::RISCV, cx.time()),
            _ => cx.cycle,
        }
    }

    fn time(&self, cx: &BusCx) -> u64 {
        let held = self.gated.or(self.stopped);
        held.unwrap_or_else(|| self.raw(cx).wrapping_sub(self.zero))
    }

    /// Have the timer go on from `time`, or stand still there.
    fn time_set(&mut self, time: u64, cx: &BusCx) {
        self.stopped = (self.ctrl & EN == 0).then_some(time);
        self.zero = self.raw(cx).wrapping_sub(time);
    }

    pub(super) fn read(&self, offset: u32, cx: &BusCx) -> Result<u32, Refused> {
        let compare = self.compare[cx.core()];
        Ok(match offset {
            // "Read to get the status of this flag", of those that set and
            // those that clear (table 79).
            SOFTIRQ => self.software | self.software << 8,
            MTIME_CTRL => self.ctrl,
            MTIME => self.time(cx) as u32,
            MTIMEH => (self.time(cx) >> 32) as u32,
            MTIMECMP => compare as u32,
            MTIMECMPH => (compare >> 32) as u32,
            _ => return Err(Refused::NoModel),
        })
    }

    pub(super) fn write(&mut self, offset: u32, value: u32, cx: &BusCx) -> Result<(), Refused> {
        match offset {
            SOFTIRQ => self.software_write(value, cx.cycle),
            MTIME_CTRL => {
                let time = self.time(cx);
                self.ctrl = value & (DBGPAUSE | FULLSPEED | EN);
                self.time_set(time, cx);
            }
            // "If both cores write on the same cycle, core 1 takes precedence"
            // (tables 81 and 82), and its write comes second here.
            MTIME | MTIMEH => {
                self.time_set(half_set(self.time(cx), offset == MTIMEH, value), cx);
            }
            MTIMECMP | MTIMECMPH => {
                let compare = &mut self.compare[cx.core()];
                *compare = half_set(*compare, offset == MTIMECMPH, value);
            }
            _ => return Err(Refused::NoModel),
        }
        self.settled = false;
        Ok(())
    }

    /// "The set/clear effect is accumulated across both cores, and then
    /// applied. If a flag is both set and cleared on the same cycle, only the
    /// set takes effect" (table 79).
    fn software_write(&mut self, value: u32, cycle: u64) {
        if self.software_set.0 != cycle {
            self.software_set = (cycle, 0);
        }
        self.software_set.1 |= value & 0b11;
        self.software = self.software & !(value >> 8) | self.software_set.1;
    }

    /// Request the interrupts as they are at `cx.cycle`, and have the chip poll
    /// the SIO when the next comparator matches.
    pub(super) fn poll(&mut self, wake: &mut Wake, cx: &mut BusCx) {
        self.gate_follow(cx);
        if self.settled {
            return;
        }
        let time = self.time(cx);
        let due = [0, 1].map(|core| time >= self.compare[core]);
        let timer = u32::from(due[0]) | u32::from(due[1]) << 1;
        self.requests.set(cx.cycle, timer | self.software << 2);
        let to_come = self.compare.iter().filter_map(|compare| compare.checked_sub(time));
        let ahead = to_come.filter(|&ahead| (1..NEVER).contains(&ahead)).min();
        self.settled = ahead.is_none();
        let at = ahead.and_then(|ahead| self.cycle_ahead(ahead.min(AHEAD), cx));
        wake.set(at, cx);
    }

    /// Stand still while the gate of the SIO's clock is closed, and go on from
    /// there.
    fn gate_follow(&mut self, cx: &BusCx) {
        let gates = &cx.shared::<Shared>().clocks.gates;
        match (gates.has(gates.layout.of_registers("SIO")), self.gated) {
            (false, None) => self.gated = Some(self.time(cx)),
            (true, Some(time)) => {
                self.gated = None;
                self.time_set(time, cx);
            }
            _ => return,
        }
        self.settled = false;
    }

    /// The cycle at which the time is `ahead` more than it is at `cx.cycle`, if
    /// the timer runs.
    fn cycle_ahead(&self, ahead: u64, cx: &BusCx) -> Option<u64> {
        if self.gated.or(self.stopped).is_some() {
            return None;
        }
        if self.ctrl & FULLSPEED != 0 {
            return Some(cx.cycle + ahead);
        }
        let clocks = &cx.shared::<Shared>().clocks;
        let at = clocks.time_of_tick(ticks::RISCV, self.raw(cx) + ahead, cx.time())?;
        Some(cx.clock.edge_at_or_after(at))
    }

    /// The cores whose timer interrupt is requested at the edge `cycle`, one
    /// bit each.
    pub(super) fn timer_requested(&self, cycle: u64) -> u32 {
        self.requests.at(cycle) & 0b11
    }

    /// Those whose software interrupt is.
    pub(super) fn software_requested(&self, cycle: u64) -> u32 {
        self.requests.at(cycle) >> 2
    }
}
