//! The watchdog timer, WDT+. SLAU144K chapter 10.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter WDTCNT from the
//! cycles since it was last set, and the function wakes when it reaches the
//! end of the interval.
//!
//! WDTCTL takes word accesses only, and reads 069h in its upper byte. A
//! write without 05Ah there is a security key violation, which causes a
//! PUC, whatever the mode (section 10.2). The PUC sets WDTIFG, SLAS735J
//! table 7, as the reset is the watchdog's.
//!
//! WDTCNT counts the clock that WDTSSEL selects, SMCLK or ACLK, as the
//! basic clock module gives it (see [`crate::bcs`]). The interval is 32768,
//! 8192, 512 or 64 of its cycles, as WDTISx selects, and ends each time the
//! counter reaches a multiple of it. In watchdog mode the end of the
//! interval causes a PUC that sets WDTIFG. In interval timer mode it sets
//! WDTIFG, which requests the interval timer interrupt with WDTIE set: see
//! [`crate::sfr`]. WDTCNTCL clears the counter, and WDTHOLD stops it.
//! After a PUC the WDT+ counts SMCLK, from DCOCLK, in watchdog mode with an
//! interval of 32768, from when the chip runs (section 10.2.2).
//!
//! SCG1 turns SMCLK off, SLAU144K section 2.3, which stops the counter in
//! interval timer mode. In watchdog mode the clock fail-safe keeps it
//! running, section 10.2.5. A clock with no oscillator, such as ACLK
//! without a crystal, has no edges, so the counter does not count in
//! interval timer mode, "there is no fail-safe feature for the clock
//! source". The counter counts in a clock domain of its own, so the interval
//! ends at an edge of its clock, whatever MCLK (see [`crate::bcs::Counting`]).
//! It counts on across a change of its clock, which the basic clock module
//! signals: see [`crate::bcs::CLOCK_CHANGED`].
//!
//! WDTNMI selects the NMI function of the RST/NMI pin, and WDTNMIES its
//! edge: see [`crate::reset`]. Clearing WDTNMI while the pin is low resets
//! the chip, as the pin is in reset mode then. Changing WDTNMIES in NMI mode
//! faults, as section 2.2.1.1 says that it "can" generate an NMI,
//! "depending on the actual level at the RST/NMI pin". Changing it as the
//! same write selects NMI mode does not, as "When the NMI edge select bit
//! is changed before selecting the NMI mode, no NMI is generated".
//!
//! Not modelled, and a fault: the fail-safe's switch to MCLK in watchdog
//! mode for a clock with no oscillator, and counting a clock while its
//! crystal starts. Changing the interval without WDTCNTCL while the
//! counter is not 0 faults too, as section 10.2.3 warns that it may cause
//! "an unexpected immediate PUC or interrupt".

// TODO: measure on an MSP430G2553 at which cycle of SMCLK after the write
// that clears it WDTCNT starts to count, and how many cycles after the
// interval's end the PUC or WDTIFG comes.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::bcs::{CLOCK_CHANGED, Counting, Line, Tick};
use crate::reset::{BY, Nmi};
use crate::sfr::{IFG1, Shared, ifg1};

/// WDTCTL's bits. SLAU144K section 10.3.1, table 10-2.
pub mod ctl {
    /// The password, which a write has in the upper byte.
    pub const WDTPW: u16 = 0x5A00;
    /// What a read gives in the upper byte.
    pub const READ: u16 = 0x6900;
    pub const WDTHOLD: u8 = 0x80;
    pub const WDTNMIES: u8 = 0x40;
    pub const WDTNMI: u8 = 0x20;
    pub const WDTTMSEL: u8 = 0x10;
    pub const WDTCNTCL: u8 = 0x08;
    pub const WDTSSEL: u8 = 0x04;
    pub const WDTIS: u8 = 0x03;
}

/// What the WDT+ is named as among those that count a clock.
const WHO: &str = "the WDT+";

/// WDTCTL and the counter.
#[derive(Clone, Debug, Default)]
pub struct Regs {
    /// WDTCTL's address, at which the basic clock module signals a change of
    /// the clock.
    base: u32,
    /// WDTCTL's lower byte, without WDTCNTCL, which reads as 0.
    ctl: u8,
    /// The counter's value at a time, from which it counts the edges of
    /// `clock` while it counts. None until the chip runs.
    from: Option<(Time, u64)>,
    /// The clock it counts, unless that has no oscillator.
    clock: Option<Tick>,
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    /// The count at which the interval ends next.
    next: u64,
    /// The counter's clock domain.
    counting: Counting,
}

pub type Wdt = Async<Regs>;

/// The WDT+ with WDTCTL at `base`, as after a PUC.
pub fn new(base: u32) -> Wdt {
    Async::new(Regs { base, ..Regs::default() }, behaviour)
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
    /// The clock's cycles in an interval. Section 10.3.1, table 10-2.
    fn interval(&self) -> u64 {
        [32768, 8192, 512, 64][usize::from(self.ctl & ctl::WDTIS)]
    }

    fn interval_mode(&self) -> bool {
        self.ctl & ctl::WDTTMSEL != 0
    }

    fn line(&self) -> Line {
        match self.ctl & ctl::WDTSSEL {
            0 => Line::Smclk,
            _ => Line::Aclk,
        }
    }

    /// Whether the counter counts: not held, and with its clock on.
    fn counting(&self) -> bool {
        let stopped = self.interval_mode() && self.smclk_off && self.line() == Line::Smclk;
        self.ctl & ctl::WDTHOLD == 0 && !stopped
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
        if let Err(fault) = self.follow(cx) {
            cx.fault(fault);
        }
    }

    /// Take the clock that WDTSSEL selects, and have the basic clock module
    /// keep it while the counter counts it, and signal a change of it.
    fn follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let held = self.ctl & ctl::WDTHOLD != 0;
        let line = self.line();
        let clocks = &cx.shared::<Shared>().clocks;
        self.clock = clocks.get(line);
        if !held {
            match self.clock {
                Some(clock) if clock.phase > cx.time() => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the WDT+ counting a clock whose crystal is starting",
                    });
                }
                None if !self.interval_mode() => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the WDT+'s fail-safe, which counts MCLK in watchdog mode in \
                               place of a clock that has no oscillator",
                    });
                }
                _ => {}
            }
        }
        let counted = (!held).then_some(line);
        if clocks.counted_by(WHO) != counted {
            cx.shared_mut::<Shared>().clocks.follow(WHO, counted, self.base);
        }
        Ok(())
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

    /// Give RST/NMI the function that WDTNMI selects, `nmi` being whether
    /// it did before and does now, with WDTNMIES `falling`. Reset mode
    /// with the pin low resets the chip, see [`crate::reset`].
    fn select_nmi(nmi: (bool, bool), falling: bool, cx: &mut BusCx) {
        let time = cx.time();
        match nmi {
            (false, true) => cx.shared_mut::<Shared>().nmi = Some(Nmi { falling, since: time }),
            (true, false) => {
                let shared = cx.shared_mut::<Shared>();
                shared.nmi = None;
                let Some(pin) = shared.rst else { return };
                match cx.nets.reading_at(pin.input, time) {
                    Level::High => {}
                    Level::Low => cx.hold_in_reset(Reset::External),
                    level => {
                        if let Some(finding) = Finding::unclear_input(level, pin.net, time, BY) {
                            cx.report(finding);
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// Check an access, which has to be a word.
    fn check(size: Size) -> Result<(), PeripheralFault> {
        match size {
            Size::Half => Ok(()),
            _ => Err(PeripheralFault::Undefined {
                what: "a byte access to WDTCTL, which SLAU144K section 10.2 says must use word \
                       instructions",
            }),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, _: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Regs::check(size)?;
        Ok(u32::from(ctl::READ | u16::from(self.ctl)))
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Regs::check(size)?;
        if value & 0xFF00 != u32::from(ctl::WDTPW) {
            cx.hold_in_reset(Reset::Watchdog);
            return Ok(());
        }
        let value = value as u8;
        let nmi = (self.ctl & ctl::WDTNMI != 0, value & ctl::WDTNMI != 0);
        if nmi == (true, true) && (value ^ self.ctl) & ctl::WDTNMIES != 0 {
            return Err(PeripheralFault::Undefined {
                what: "changing WDTNMIES in NMI mode, which SLAU144K section 2.2.1.1 says can \
                       generate an NMI, depending on the level at RST/NMI",
            });
        }
        let now = cx.time();
        let clear = value & ctl::WDTCNTCL != 0;
        let new_interval = (value ^ self.ctl) & ctl::WDTIS != 0;
        if new_interval && !clear && self.count_at(now) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "changing the WDT+ interval without WDTCNTCL, which SLAU144K section \
                       10.2.3 says may cause an immediate PUC or interrupt",
            });
        }
        self.anchor(now);
        if clear && let Some((_, count)) = &mut self.from {
            *count = 0;
        }
        self.ctl = value & !ctl::WDTCNTCL;
        if clear || new_interval {
            self.next = self.interval();
        }
        self.follow(cx)?;
        Regs::select_nmi(nmi, value & ctl::WDTNMIES != 0, cx);
        let interval = self.interval_mode();
        if cx.shared::<Shared>().wdt_interval != interval {
            cx.shared_mut::<Shared>().wdt_interval = interval;
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// SCG1 is bit 3 of the mode, see [`crate::chip`].
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let smclk_off = mode.is_some_and(|mode| mode & 0b1000 != 0);
        if smclk_off == self.smclk_off {
            return Ok(false);
        }
        self.anchor(cx.time());
        self.smclk_off = smclk_off;
        Ok(true)
    }

    /// The clock changed, [`CLOCK_CHANGED`]: count the old one up to now, and
    /// go on with the new one. SLAU144K section 5.2.8 has a switch of MCLK or
    /// SMCLK "synchronized to avoid critical race conditions", and says
    /// nothing against one while the WDT+ counts it, only against changing
    /// WDTSSEL then, section 10.2.3.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == CLOCK_CHANGED && self.from.is_some() {
            self.anchor(cx.time());
            self.follow(cx)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
