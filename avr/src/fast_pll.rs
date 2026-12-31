//! The PLL of the ATtiny25/45/85, doc2586Q sections 6.1.5 and 12.3.9, and of
//! the ATtiny261A/461A/861A, doc8197C sections 6.2.2 and 12.12.6, which say the
//! same.
//!
//! It multiplies the internal RC oscillator, or half of it with LSM set, by 8
//! to the fast peripheral clock PCK, of 64 or 32 MHz. Timer/Counter1 runs from
//! that with PCKE set, and the CPU from a quarter of it where the CKSEL fuses
//! say so.
//!
//! The [`System`](crate::system::System) model holds it, and shares the clock
//! that PCKE selects with the timer as a [`FastClock`].

use microsim_core::PeripheralFault;
use microsim_core::sim::{Clock, Rate, Time};

use crate::layout::ModelledRegister;
use crate::pll::{PLLCSR, Pck};

/// Low Speed Mode: PCK is 32 MHz instead of 64 MHz.
const PLLCSR_LSM: u8 = 1 << 7;
/// PCK Enable: Timer/Counter1 runs from PCK.
const PLLCSR_PCKE: u8 = 1 << 2;
/// PLL Enable, which reads 1 where the PLL is the system clock.
const PLLCSR_PLLE: u8 = 1 << 1;
/// PLL Lock Detector, read-only.
const PLLCSR_PLOCK: u8 = 1 << 0;

/// The nominal frequency of the PLL's output without LSM.
const OUTPUT_HZ: u64 = 64_000_000;

/// Where PCK saturates, section 6.1.5.
const SATURATED_HZ: u64 = 85_000_000;
/// The nominal frequency of the system clock from the PLL, table 6-4.
pub(crate) const SYSTEM_HZ: u64 = OUTPUT_HZ / 4;

/// How long the PLL takes to lock.
///
/// Section 12.3.9: "The PLOCK bit should be ignored during initial PLL lock-in
/// sequence when PLL frequency overshoots and undershoots, before reaching
/// steady state. The steady state is obtained within 100 µs."
pub(crate) const LOCK_TIME: Time = Time::from_us(100);

/// The supply voltage below which LSM must be set, section 12.3.9.
const LSM_BELOW: f64 = 2.7;

/// What a read of PLOCK finds that must be ignored.
pub(crate) const LOCKING: &str = "PLOCK within 100 µs of enabling the PLL (PLLCSR)";

/// What the CPU runs from, as far as it matters to the PLL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CpuSource {
    /// The PLL.
    Pll,
    /// The RC oscillator, which the PLL runs from too.
    Rc,
    /// A clock that has nothing to do with the PLL's.
    Other,
}

/// The clock that Timer/Counter1 counts on, which PCKE selects (figure 12-1).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum FastClock {
    /// PCKE is 0: the synchronous mode, on the system clock CK.
    #[default]
    System,
    /// PCKE is 1, and the PLL does not run.
    Stopped,
    /// PCKE is 1: the asynchronous mode, on PCK, which is steady from `from`.
    Pck { from: Time, edges: Edges },
}

/// Where the edges of PCK are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Edges {
    /// The CPU's clock comes from the RC oscillator too, so each of its cycles
    /// has a whole number of PCK's.
    Geared(Geared),
    /// The CPU's clock is another.
    Free(Pck),
}

/// A clock with `ratio` edges in a cycle of the CPU from the time `at` of one
/// of the CPU's edges on, which is its edge `edge`, and with `before` of them
/// until then.
///
/// It has the time and not the CPU's cycle, as a clock domain that was stopped
/// numbers its cycles otherwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geared {
    at: Time,
    edge: u64,
    ratio: u64,
    before: u64,
}

impl Geared {
    /// The last edge at or before edge `cycle` of `clock`, the CPU's.
    fn edges_by(self, cycle: u64, clock: &Clock) -> u64 {
        let anchor = clock.edge_at_or_after(self.at);
        if cycle >= anchor {
            self.edge + (cycle - anchor) * self.ratio
        } else {
            self.edge.saturating_sub((anchor - cycle) * self.before)
        }
    }

    /// The edge of `clock`, the CPU's, at or after `edge`.
    fn cycle_of(self, edge: u64, clock: &Clock) -> u64 {
        let anchor = clock.edge_at_or_after(self.at);
        if edge >= self.edge {
            anchor + (edge - self.edge).div_ceil(self.ratio)
        } else {
            anchor - (self.edge - edge) / self.before
        }
    }
}

impl FastClock {
    /// The edges of the clock up to and including the CPU's edge `cycle`.
    pub fn edges_by(&self, cycle: u64, clock: &Clock) -> u64 {
        match self {
            FastClock::System => cycle,
            FastClock::Stopped => 0,
            FastClock::Pck { edges: Edges::Geared(geared), .. } => geared.edges_by(cycle, clock),
            FastClock::Pck { edges: Edges::Free(pck), .. } => {
                pck.edges_by(clock.time_of_edge(cycle))
            }
        }
    }

    /// The CPU's edge at or after edge `edge` of the clock, which runs.
    pub fn cycle_of(&self, edge: u64, clock: &Clock) -> u64 {
        match self {
            FastClock::System => edge,
            FastClock::Stopped => unreachable!("PCK has no edges while the PLL is disabled"),
            FastClock::Pck { edges: Edges::Geared(geared), .. } => geared.cycle_of(edge, clock),
            FastClock::Pck { edges: Edges::Free(pck), .. } => {
                clock.edge_at_or_after(pck.time_of(edge))
            }
        }
    }

    /// Whether this is `before` with only the CPU's clock changed, so that the
    /// edges keep their numbers.
    pub fn continues(&self, before: &FastClock) -> bool {
        let geared = |clock: &FastClock| match clock {
            FastClock::Pck { from, edges: Edges::Geared(_) } => Some(*from),
            _ => None,
        };
        geared(self).is_some() && geared(self) == geared(before)
    }

    /// What is undefined about counting on the clock at the CPU's edge `cycle`,
    /// if something is, for a timer whose PCK has to be faster than `times` the
    /// system clock, two or three.
    pub fn unusable(&self, times: u64, cycle: u64, clock: &Clock) -> Option<&'static str> {
        let (from, outruns) = match self {
            FastClock::System => return None,
            FastClock::Stopped => {
                return Some("Timer/Counter1 counting on the PLL while it is off (PLLCSR PLLE)");
            }
            FastClock::Pck { from, edges: Edges::Geared(geared) } => (from, geared.ratio > times),
            FastClock::Pck { from, edges: Edges::Free(pck) } => {
                (from, clock.nominal_hz() * times < pck.output.nominal_hz)
            }
        };
        if clock.time_of_edge(cycle) < *from {
            return Some("Timer/Counter1 counting on the PLL before it locks (PLLCSR PLOCK)");
        }
        // Section 12.2 has a third and doc8197C section 12.2.4 half for
        // `times`: "the system clock frequency must be lower than one
        // third of the PCK frequency. ... If the frequency of the system clock
        // is too high, it is a risk that data or control values are lost."
        (!outruns).then_some(if times == 2 {
            "Timer/Counter1 on a PCK not faster than twice the system clock (PLLCSR PCKE)"
        } else {
            "Timer/Counter1 on a PCK not faster than three times the system clock (PLLCSR PCKE)"
        })
    }
}

/// PLLCSR, and whether the PLL has locked.
#[derive(Clone, Debug)]
pub(crate) struct FastPll {
    /// LSM, PCKE and PLLE.
    pllcsr: u8,
    rc: Rate,
    source: CpuSource,
    /// The CLKPS bits of the system clock's prescaler.
    clkps: u8,
    /// While the PLL runs: from when it is locked.
    lock: Option<Time>,
    /// Whether a sleep mode has switched it off.
    halted: bool,
    /// Whether PLOCK was read too early since the PLL was started.
    read_early: bool,
    /// Where PCK's edges are, where the CPU's clock comes from the RC
    /// oscillator.
    geared: Geared,
}

impl FastPll {
    /// Its register. PLLE is 1 after a reset where the PLL is the system
    /// clock.
    pub const REGISTERS: [ModelledRegister; 1] =
        [ModelledRegister { name: "PLLCSR", bytes: &[PLLCSR], reset: None }];

    /// The PLL after a reset, on an RC oscillator at `rc`, with the CPU on
    /// `source` through the prescaler `clkps`.
    pub fn new(rc: Rate, source: CpuSource, clkps: u8) -> FastPll {
        let is_system = source == CpuSource::Pll;
        let mut pll = FastPll {
            pllcsr: if is_system { PLLCSR_PLLE } else { 0 },
            rc,
            source,
            clkps,
            lock: is_system.then_some(Time::ZERO),
            halted: false,
            read_early: false,
            geared: Geared { at: Time::ZERO, edge: 0, ratio: 1, before: 1 },
        };
        pll.gear(Time::ZERO, 0);
        pll
    }

    /// The PLL after another reset, on an RC oscillator at `rc`, with the
    /// prescaler at `clkps`.
    pub fn reset(&self, rc: Rate, clkps: u8) -> FastPll {
        FastPll::new(rc, self.source, clkps)
    }

    /// OSCCAL trims the RC oscillator to `rc` from edge `cycle` of `clock`, the
    /// CPU's, on. Section 6.1.5: that "will adjust the fast peripheral clock at
    /// the same time".
    pub fn trim(&mut self, rc: Rate, cycle: u64, clock: &Clock) -> Result<(), PeripheralFault> {
        self.rc = rc;
        if self.pllcsr & PLLCSR_PLLE == 0 {
            return Ok(());
        }
        // PCK's edges are counted from the lock, at one frequency.
        if self.source == CpuSource::Other {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of OSCCAL while the PLL runs beside another system clock",
            });
        }
        self.check_locked_on()?;
        self.follow(cycle, clock);
        Ok(())
    }

    /// Section 6.1.5: "even if the RC oscillator is taken to a higher frequency
    /// than 8 MHz, the fast peripheral clock frequency saturates at 85 MHz
    /// (worst case)", and is "not locked any longer with the RC oscillator
    /// clock".
    fn check_locked_on(&self) -> Result<(), PeripheralFault> {
        if self.rc.derived(self.output_hz()).hz > SATURATED_HZ {
            return Err(PeripheralFault::Undefined {
                what: "the PLL above 85 MHz, where it does not follow the RC oscillator (OSCCAL)",
            });
        }
        Ok(())
    }

    /// The nominal frequency of PCK.
    fn output_hz(&self) -> u64 {
        if self.pllcsr & PLLCSR_LSM == 0 { OUTPUT_HZ } else { OUTPUT_HZ / 2 }
    }

    /// Count PCK's edges in the cycles of the CPU as they are from edge `cycle`
    /// of `clock` on.
    fn follow(&mut self, cycle: u64, clock: &Clock) {
        let edge = self.geared.edges_by(cycle, clock);
        self.gear(clock.time_of_edge(cycle), edge);
    }

    /// As [`FastPll::follow`], where the edge is PCK's edge `edge` and at `at`.
    fn gear(&mut self, at: Time, edge: u64) {
        let cpu_hz = if self.source == CpuSource::Pll { SYSTEM_HZ } else { self.rc.nominal_hz };
        self.geared = Geared {
            at,
            edge,
            ratio: (self.output_hz() / cpu_hz) << self.clkps,
            before: self.geared.ratio,
        };
    }

    /// The CPU's clock is divided by the prescaler `clkps` from edge `cycle` of
    /// `clock`, which it is, on.
    pub fn prescale(&mut self, clkps: u8, cycle: u64, clock: &Clock) {
        self.clkps = clkps;
        self.follow(cycle, clock);
    }

    /// Read PLLCSR at `now`: its value, and whether PLOCK is one that "should
    /// be ignored", the first time since the PLL was started. It reads 0
    /// until the PLL has locked.
    pub fn read(&mut self, now: Time) -> (u8, bool) {
        let locked = self.lock.is_some_and(|from| from <= now);
        let early = self.lock.is_some() && !locked && !self.read_early;
        self.read_early |= early;
        (self.pllcsr | if locked { PLLCSR_PLOCK } else { 0 }, early)
    }

    /// Write PLLCSR at edge `cycle` of `clock`, the CPU's, with the supply at
    /// `vcc` volts if that is known.
    ///
    /// Bits 6 to 3 and PLOCK are read-only. A change of LSM while the PLL runs
    /// has it lock anew: the datasheet only says to stop the timer for it.
    pub fn write(
        &mut self,
        value: u8,
        cycle: u64,
        clock: &Clock,
        vcc: Option<f64>,
    ) -> Result<(), PeripheralFault> {
        let now = clock.time_of_edge(cycle);
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        let is_system = self.source == CpuSource::Pll;
        let mut next = value & (PLLCSR_LSM | PLLCSR_PCKE | PLLCSR_PLLE);
        if is_system {
            next |= PLLCSR_PLLE;
        }
        let set = next & !self.pllcsr;
        let changed = next ^ self.pllcsr;
        if is_system && set & PLLCSR_LSM != 0 {
            return undefined("LSM with the PLL as the system clock (PLLCSR)");
        }
        if next & (PLLCSR_PCKE | PLLCSR_PLLE) == PLLCSR_PCKE {
            return undefined("PCKE with the PLL disabled (PLLCSR)");
        }
        // Section 12.3.9: "The bit PCKE can only be set, if the PLL has been
        // enabled earlier", and "It is safe to set this bit only when the PLL
        // is locked".
        if set & PLLCSR_PCKE != 0 && self.lock.is_none_or(|from| now < from) {
            return undefined("setting PCKE before the PLL has locked (PLLCSR)");
        }
        if next & (PLLCSR_LSM | PLLCSR_PLLE) == PLLCSR_PLLE
            && changed & (PLLCSR_LSM | PLLCSR_PLLE) != 0
            && vcc.is_some_and(|volts| volts < LSM_BELOW)
        {
            return undefined("the PLL without LSM at a supply below 2.7 V (PLLCSR)");
        }
        self.pllcsr = next;
        if next & PLLCSR_PLLE != 0 {
            self.check_locked_on()?;
        }
        if next & PLLCSR_PLLE == 0 {
            self.lock = None;
        } else if changed & (PLLCSR_LSM | PLLCSR_PLLE) != 0 {
            self.start(now + LOCK_TIME);
        }
        self.follow(cycle, clock);
        Ok(())
    }

    /// The PLL starts, and has locked at `lock`.
    fn start(&mut self, lock: Time) {
        self.lock = Some(lock);
        self.read_early = false;
    }

    /// The chip enters a sleep mode that stops the main clock. Section 6.1.5:
    /// "Both internal RC oscillator and PLL are switched off in power down and
    /// stand-by sleep modes."
    pub fn halt(&mut self) {
        self.halted = self.lock.take().is_some();
    }

    /// The chip wakes at edge `cycle` of its `clock`. The PLL locks anew, but
    /// for one that the start-up time was for, as the system clock.
    pub fn resume(&mut self, cycle: u64, clock: &Clock) {
        if std::mem::take(&mut self.halted) {
            let now = clock.time_of_edge(cycle);
            let is_system = self.source == CpuSource::Pll;
            self.start(if is_system { now } else { now + LOCK_TIME });
            self.follow(cycle, clock);
        }
    }

    /// The clock that Timer/Counter1 counts on.
    pub fn timer_clock(&self) -> FastClock {
        if self.pllcsr & PLLCSR_PCKE == 0 {
            return FastClock::System;
        }
        let Some(from) = self.lock else { return FastClock::Stopped };
        let edges = if self.source == CpuSource::Other {
            Edges::Free(Pck { output: self.rc.derived(self.output_hz()), halves: 2, from })
        } else {
            Edges::Geared(self.geared)
        };
        FastClock::Pck { from, edges }
    }
}

#[cfg(test)]
mod tests;
