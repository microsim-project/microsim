//! The watchdog timer, WDT_A. SLAU445I chapter 12, and SLASE59F section
//! 6.10.4.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter WDTCNT from the
//! cycles since it was last set, and the function wakes when it reaches the
//! end of the interval. It works as the WDT+ of the MSP430G2xx does (see
//! [`crate::wdt`]), with its clock domain, [`Counting`], and its clock's edges,
//! [`Tick`].
//!
//! WDTCTL reads 069h in its upper byte, and a byte read of either byte gives
//! the lower one. A write has to be a word with 05Ah in the upper byte: one
//! without it, or a byte write, is a password violation, which causes a PUC
//! and sets SYSRSTIV's flag 18h, SLAU445I section 12.2 and SLASE59F table 6-9.
//!
//! WDTCNT counts the clock that WDTSSEL selects: SMCLK, ACLK or VLOCLK.
//! SLASE59F table 6-8 reserves 11b, which is undefined. The interval is 2^31,
//! 2^27, 2^23, 2^19, 2^15, 2^13, 2^9 or 2^6 of its cycles, as WDTIS selects,
//! and ends each time the counter reaches a multiple of it. In watchdog mode
//! the end of the interval causes a PUC, which sets SYSRSTIV's flag 16h. In
//! interval timer mode it sets WDTIFG, which requests the interval timer
//! interrupt with WDTIE set: see [`crate::fr2xx::sfr`]. WDTCNTCL clears the
//! counter, and WDTHOLD stops it. After a PUC the WDT_A counts SMCLK in
//! watchdog mode with an interval of 2^15, section 12.2.2, from when the chip
//! runs.
//!
//! The documents disagree on WDTIFG after a watchdog's reset: section 12.2.4
//! says the flag shows that the watchdog "initiated the reset condition", and
//! table 1-10 that "In watchdog mode, WDTIFG self clears upon a watchdog
//! timeout event", which figure 1-19's `-0`, reset by a PUC, agrees with. The
//! model clears it, as the two say.
//!
//! In watchdog mode the counter's clock runs whatever the low-power mode,
//! with the direct clock request of SLAU445I figure 3-5. In interval timer mode
//! the WDT_A requests its clock as other peripherals do, section 3.2.12: SMCLK
//! runs unless SCG1 or SMCLKOFF stops it and SMCLKREQEN is clear, and ACLK
//! unless OSCOFF stops it and ACLKREQEN is clear. The VLO runs while the WDT_A
//! counts it.
//!
//! The counter counts in a clock domain of its own, so the interval ends at an
//! edge of its clock, whatever MCLK. An interval that ends on SMCLK from the
//! DCO before the FLL has locked is a finding, as its time is not known: see
//! [`crate::fr2xx::cs`]. The counter counts on across a change of its clock,
//! or of what decides whether it runs, which the clock system signals: see
//! [`crate::bcs::CLOCK_CHANGED`].
//!
//! Not modelled, and a fault: counting with an interval other than the one
//! the counter last counted with, without WDTCNTCL and while the counter is
//! not 0, which "may cause an unexpected immediate PUC or interrupt", section
//! 12.2.3. A change while WDTHOLD holds the counter is safe until it counts
//! again, so `WDTPW | WDTHOLD`, as TI's examples stop it, is no fault. Also a
//! fault: changing the clock without WDTCNTCL while
//! the counter counts, as it "should be halted before changing the clock
//! source to avoid a possible incorrect interval". The fail-safe, which
//! counts the VLO when SMCLK or ACLK fails, section 12.2.5, has nothing to do:
//! neither fails on this chip, whose XT1 falls back to the REFO.

// TODO: measure on an MSP430FR2433 at which cycle of its clock after the write
// that clears it WDTCNT starts to count, and how many cycles after the
// interval's end the PUC or WDTIFG comes.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::cs::{Line, csctl8};
use super::sfr::{IFG1, ifg1};
use super::sys::{Shared, flag, source};
use crate::bcs::{CLOCK_CHANGED, Counting, Tick};

/// WDTCTL's bits. SLAU445I section 12.3.1, table 12-2.
pub mod ctl {
    /// The password, which a write has in the upper byte.
    pub const WDTPW: u16 = 0x5A00;
    /// What a read gives in the upper byte.
    pub const READ: u16 = 0x6900;
    pub const WDTHOLD: u8 = 0x80;
    pub const WDTSSEL: u8 = 0x60;
    pub const WDTTMSEL: u8 = 0x10;
    pub const WDTCNTCL: u8 = 0x08;
    pub const WDTIS: u8 = 0x07;
}

/// WDTCTL's lower byte after a PUC: WDTIS = 100b. Table 12-2.
const RESET: u8 = 0x04;

/// What the WDT_A is named as among those that count a clock.
const WHO: &str = "the WDT_A";

/// The low-power mode's bits, SR's bits 7:4 shifted down.
mod mode {
    pub const OSCOFF: u32 = 0b0010;
    pub const SCG1: u32 = 0b1000;
}

/// WDTCTL and the counter.
#[derive(Clone, Debug)]
pub struct Regs {
    /// WDTCTL's address, at which the clock system signals a change of the
    /// clock.
    base: u32,
    /// WDTCTL's lower byte, without WDTCNTCL, which reads as 0.
    ctl: u8,
    /// The counter's value at a time, from which it counts the edges of
    /// its clock while it counts. None until the chip runs.
    from: Option<(Time, u64)>,
    /// The clock it counts.
    clock: Option<Tick>,
    /// The low-power mode.
    mode: u32,
    /// CSCTL5's SMCLKOFF and CSCTL8's request enables, as the clock system
    /// last gave them.
    smclk_off: bool,
    requests: u16,
    /// The count at which the interval ends next.
    next: u64,
    /// WDTIS as the counter last counted, or as WDTCNTCL last cleared it.
    counted_is: u8,
    /// The counter's clock domain.
    counting: Counting,
    /// A write broke the password, which has yet to set its flag.
    violated: bool,
}

impl Regs {
    /// The registers at `base`, as after a PUC.
    fn new(base: u32) -> Regs {
        Regs {
            base,
            ctl: RESET,
            from: None,
            clock: None,
            mode: 0,
            smclk_off: false,
            requests: csctl8::SMCLKREQEN | csctl8::MCLKREQEN | csctl8::ACLKREQEN,
            next: 0,
            counted_is: RESET,
            counting: Counting::default(),
            violated: false,
        }
    }
}

pub type Wdt = Async<Regs>;

/// The WDT_A with WDTCTL at `base`, as after a PUC.
pub fn new(base: u32) -> Wdt {
    Async::new(Regs::new(base), behaviour)
}

/// Start counting once the chip runs, and see to the end of each interval.
/// Wake for that, after a write, after the core sleeps or wakes, and after
/// its clock changes, which moves the cycle at which the interval ends.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(Regs::start);
    loop {
        let wake = cx.access(Regs::step);
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The clock's cycles in an interval. Table 12-2.
    fn interval(&self) -> u64 {
        1 << [31, 27, 23, 19, 15, 13, 9, 6][usize::from(self.ctl & ctl::WDTIS)]
    }

    fn interval_mode(&self) -> bool {
        self.ctl & ctl::WDTTMSEL != 0
    }

    fn line(&self) -> Line {
        match self.ctl & ctl::WDTSSEL {
            0x00 => Line::Smclk,
            0x20 => Line::Aclk,
            _ => Line::Vlo,
        }
    }

    /// Whether the counter's clock runs: always in watchdog mode, and in
    /// interval timer mode as the low-power mode and the clock requests
    /// say. SLAU445I table 3-2.
    fn clock_runs(&self) -> bool {
        let request = |enable| self.requests & enable != 0;
        match self.line() {
            _ if !self.interval_mode() => true,
            Line::Smclk => {
                request(csctl8::SMCLKREQEN) || self.mode & mode::SCG1 == 0 && !self.smclk_off
            }
            Line::Aclk => request(csctl8::ACLKREQEN) || self.mode & mode::OSCOFF == 0,
            Line::Vlo => true,
        }
    }

    /// Whether the counter counts: not held, and with its clock running.
    fn counting(&self) -> bool {
        self.ctl & ctl::WDTHOLD == 0 && self.clock_runs()
    }

    /// The counter at `time`.
    fn count_at(&self, time: Time) -> u64 {
        match (self.from, self.clock) {
            (Some((from, count)), Some(clock)) if self.counting() => {
                count + clock.edges_between(from, time)
            }
            (Some((_, count)), _) => count,
            (None, _) => 0,
        }
    }

    /// Note the counter as it is at `time`, before what counts changes.
    fn anchor(&mut self, time: Time) {
        if self.from.is_some() {
            self.from = Some((time, self.count_at(time)));
        }
    }

    /// Start counting from 0, as the chip starts to run.
    fn start(&mut self, cx: &mut BusCx) {
        self.from = Some((cx.time(), 0));
        self.next = self.interval();
        self.follow(cx);
    }

    /// Take the clock that WDTSSEL selects, and what decides whether it
    /// runs, and have the clock system keep it while the counter counts it,
    /// and signal a change of it.
    fn follow(&mut self, cx: &mut BusCx) {
        let clocks = &cx.shared::<Shared>().clocks;
        let line = self.line();
        self.clock = Some(clocks.get(line));
        (self.smclk_off, self.requests) = (clocks.smclk_off, clocks.requests);
        let counted = (self.ctl & ctl::WDTHOLD == 0).then_some(line);
        if clocks.counted_by(WHO) != counted {
            cx.shared_mut::<Shared>().clocks.follow(WHO, counted, self.base);
        }
    }

    /// See to an interval that ends at the cycle being processed, and give
    /// the cycle at which the next ends, if the counter counts.
    fn step(&mut self, cx: &mut BusCx) -> Option<u64> {
        let tick = self.clock.filter(|_| self.from.is_some() && self.counting());
        self.counting.follow(tick, cx);
        let (Some((from, count_from)), Some(clock)) = (self.from, self.clock) else { return None };
        if !self.counting() {
            return None;
        }
        let interval = self.interval();
        let count = self.count_at(cx.time());
        if count >= self.next {
            let time = cx.time();
            if !cx.shared::<Shared>().clocks.known_at(self.line(), time) {
                cx.report(Finding::unknown_frequency(time, "the WDT_A"));
            }
            self.next = (count / interval + 1) * interval;
            if self.interval_mode() {
                cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::WDTIFG;
            } else {
                cx.hold_in_reset(Reset::Watchdog);
                return None;
            }
        }
        Some(cx.clock.edge_at_or_after(clock.nth_after(from, self.next - count_from)))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = ctl::READ | u16::from(self.ctl);
        Ok(match size {
            Size::Byte => u32::from(self.ctl),
            _ if addr & 1 != 0 => unreachable!("a word access at an odd address"),
            _ => u32::from(value),
        })
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size == Size::Byte || value & 0xFF00 != u32::from(ctl::WDTPW) {
            self.violated = true;
            cx.hold_in_reset(Reset::Software);
            return Ok(());
        }
        let value = value as u8;
        if value & ctl::WDTSSEL == ctl::WDTSSEL {
            return Err(PeripheralFault::Undefined {
                what: "WDTSSEL = 11b, which SLASE59F table 6-8 reserves",
            });
        }
        let now = cx.time();
        let clear = value & ctl::WDTCNTCL != 0;
        let changed = value ^ self.ctl;
        let counts = value & ctl::WDTHOLD == 0;
        let moved = (value ^ self.counted_is) & ctl::WDTIS != 0;
        if moved && counts && !clear && self.count_at(now) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "changing the WDT_A's interval without WDTCNTCL, which SLAU445I section \
                       12.2.3 says may cause an unexpected immediate PUC or interrupt",
            });
        }
        let running = self.from.is_some() && self.ctl & ctl::WDTHOLD == 0;
        if changed & ctl::WDTSSEL != 0 && !clear && running {
            return Err(PeripheralFault::Undefined {
                what: "changing the WDT_A's clock while it counts, which SLAU445I section 12.2.3 \
                       says may give an incorrect interval",
            });
        }
        self.anchor(now);
        if clear && let Some((_, count)) = &mut self.from {
            *count = 0;
        }
        self.ctl = value & !ctl::WDTCNTCL;
        if counts || clear {
            self.counted_is = value & ctl::WDTIS;
        }
        if clear || changed & ctl::WDTIS != 0 {
            self.next = self.interval();
        }
        if self.from.is_some() {
            self.follow(cx);
        }
        let interval = self.interval_mode();
        if cx.shared::<Shared>().wdt_interval != interval {
            cx.shared_mut::<Shared>().wdt_interval = interval;
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// "If the WDT is enabled and in watchdog mode, the device does not
    /// enter LPMx.5", SLAU445I section 1.4.3.1, which does not say what it
    /// does instead: that faults.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let watchdog = self.ctl & ctl::WDTHOLD == 0 && !self.interval_mode();
        if watchdog && mode.is_some_and(|mode| cx.shared::<Shared>().enters_lpmx5(mode)) {
            return Err(PeripheralFault::Undefined {
                what: "LPM3.5 or LPM4.5 with the watchdog in watchdog mode, which SLAU445I \
                       section 1.4.3.1 says the chip does not enter, without saying what it does",
            });
        }
        let mode = mode.unwrap_or(0);
        if mode == self.mode {
            return Ok(false);
        }
        self.anchor(cx.time());
        self.mode = mode;
        Ok(true)
    }

    /// The clock changed, [`CLOCK_CHANGED`], or what decides whether it runs:
    /// count the old one up to now, and go on with the new one. SLAU445I
    /// section 3.2.14 has a switch of SMCLK "synchronized ... to avoid
    /// critical race conditions", and says nothing against one while the
    /// watchdog counts SMCLK, only against changing WDTSSEL then.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == CLOCK_CHANGED && self.from.is_some() {
            self.anchor(cx.time());
            self.follow(cx);
        }
        Ok(())
    }

    /// The password violation that caused the PUC sets its flag.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if self.violated && cause == Reset::Software {
            cx.shared_mut::<Shared>().resets |= flag(source::WDTPW);
        }
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
