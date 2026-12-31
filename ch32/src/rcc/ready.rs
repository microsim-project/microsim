//! The interrupts for clocks that have become ready: RCC_INTR, reference manual
//! V1.9 section 3.4.3.

use std::task::Waker;

use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;

/// The flags LSIRDYF, HSIRDYF, HSERDYF and PLLRDYF.
pub const LSIRDYF: u32 = 1 << 0;
pub const HSIRDYF: u32 = 1 << 2;
pub const HSERDYF: u32 = 1 << 3;
pub const PLLRDYF: u32 = 1 << 4;
pub const FLAGS: u32 = LSIRDYF | HSIRDYF | HSERDYF | PLLRDYF;
/// How many bits the flags take.
const BITS: usize = 5;

/// The state of the interrupts, with each clock at the bit of its flag.
///
/// A flag is set as its clock becomes ready while its enable is set. The manual
/// has it "Hardware set" and does not name the enable, which RM0316 rev 10
/// section 9.4.3 does for the same register of the STM32F3.
// TODO: measure on hardware whether a clock sets its flag with the enable
// clear, and whether clearing the enable withdraws the request of a flag that
// is set. Here it does not.
#[derive(Default)]
pub struct Ready {
    enables: u32,
    flags: u32,
    /// When each enable was last set.
    enabled_at: [Time; BITS],
    /// The time each clock was ready at that set its flag, so that clearing the
    /// flag does not set it again.
    flagged: [Option<Time>; BITS],
    /// The cycle that RCC waits for to set the next flag.
    wait: Option<u64>,
    pub waker: Option<Waker>,
}

impl Ready {
    /// The enables and flags as RCC_INTR has them.
    pub fn register(&self) -> u32 {
        self.enables << 8 | self.flags
    }

    pub fn is_requested(&self) -> bool {
        self.flags != 0
    }

    /// Whether a clock is still to become ready whose enable is set.
    pub fn is_waiting(&self) -> bool {
        self.wait.is_some()
    }

    /// Leave the flag `flag` as it is when its clock is ready at `at`.
    pub fn flag_skip(&mut self, flag: u32, at: Time) {
        self.flagged[flag.trailing_zeros() as usize] = Some(at);
    }

    /// Take the enables and the clears of a write of `value`.
    pub fn write(&mut self, value: u32, now: Time) {
        let enables = value >> 8 & FLAGS;
        for bit in (0..BITS).filter(|bit| (enables & !self.enables) >> bit & 1 != 0) {
            self.enabled_at[bit] = now;
        }
        self.enables = enables;
        self.flags &= !(value >> 16);
    }

    /// Set the flags of the clocks that have become ready since their enable
    /// was set, and have the chip poll RCC when the next will. `ready_at` gives
    /// the time at which the clock of a flag is ready, or was.
    pub fn update(&mut self, ready_at: impl Fn(u32) -> Option<Time>, cx: &mut BusCx) {
        if self.enables == 0 && self.wait.is_none() {
            return;
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut next: Option<Time> = None;
        for bit in (0..BITS).filter(|bit| self.enables >> bit & 1 != 0) {
            let Some(at) = ready_at(1 << bit) else { continue };
            if at <= self.enabled_at[bit] || self.flagged[bit] == Some(at) {
                continue;
            }
            if at <= now {
                self.flags |= 1 << bit;
                self.flagged[bit] = Some(at);
            } else {
                next = Some(next.map_or(at, |next| next.min(at)));
            }
        }
        let cycle = next.map(|at| cx.clock.edge_at_or_after(at));
        if cycle == self.wait {
            return;
        }
        if let Some(old) = self.wait {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(old)));
        }
        if let (Some(cycle), Some(waker)) = (cycle, &self.waker) {
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        self.wait = cycle;
    }

    /// As after a reset, when the chip has forgotten RCC's waits.
    pub fn reset(&mut self) {
        *self = Ready { waker: self.waker.take(), ..Ready::default() };
    }
}
