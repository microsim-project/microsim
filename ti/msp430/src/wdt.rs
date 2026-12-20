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
//! WDTCNT counts the clock that WDTSSEL selects. The interval is 32768,
//! 8192, 512 or 64 of its cycles, as WDTISx selects, and ends each time the
//! counter reaches a multiple of it. In watchdog mode the end of the
//! interval causes a PUC that sets WDTIFG. In interval timer mode it sets
//! WDTIFG, which requests the interval timer interrupt with WDTIE set: see
//! [`crate::sfr`]. WDTCNTCL clears the counter, and WDTHOLD stops it.
//! After a PUC the WDT+ counts SMCLK, from DCOCLK, in watchdog mode with an
//! interval of 32768, from when the chip runs (section 10.2.2).
//!
//! SMCLK is MCLK, the chip's clock, as after a PUC: the basic clock module
//! has no model, so firmware cannot change it. SCG1 turns SMCLK off,
//! SLAU144K section 2.3, which stops the counter in interval timer mode. In
//! watchdog mode the clock fail-safe keeps it running, section 10.2.5.
//!
//! Not modelled, and a fault: counting ACLK, and the NMI function of the
//! RST/NMI pin, WDTNMI. Changing the interval without WDTCNTCL while the
//! counter is not 0 faults too, as section 10.2.3 warns that it may cause
//! "an unexpected immediate PUC or interrupt".

// TODO: measure on an MSP430G2553 at which cycle of SMCLK after the write
// that clears it WDTCNT starts to count, and how many cycles after the
// interval's end the PUC or WDTIFG comes.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::first;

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

/// WDTCTL and the counter.
#[derive(Clone, Debug, Default)]
pub struct Regs {
    /// WDTCTL's lower byte, without WDTCNTCL, which reads as 0.
    ctl: u8,
    /// The counter's value at a cycle, from which it counts a cycle of
    /// SMCLK each cycle while it counts. None until the chip runs.
    from: Option<(u64, u64)>,
    /// SCG1 is set: SMCLK is off.
    smclk_off: bool,
    /// The cycle of the last interval's end that the model saw to.
    ended: Option<u64>,
}

pub type Wdt = Async<Regs>;

/// The WDT+, as after a PUC.
pub fn new() -> Wdt {
    Async::new(Regs::default(), behaviour)
}

/// Start counting once the chip runs, and see to the end of each interval.
/// Wake for that, after a write, and after the core sleeps or wakes.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(|regs, bus| regs.from = Some((bus.cycle, 0)));
    loop {
        let wake = cx.access(Regs::step);
        let waits = [cx.written()].into_iter();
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

    /// Whether the counter counts: not held, and with its clock on.
    fn counting(&self) -> bool {
        self.ctl & ctl::WDTHOLD == 0 && !(self.interval_mode() && self.smclk_off)
    }

    /// The counter at `cycle`.
    fn count_at(&self, cycle: u64) -> u64 {
        match self.from {
            Some((from, count)) if self.counting() => count + cycle.saturating_sub(from),
            Some((_, count)) => count,
            None => 0,
        }
    }

    /// Note the counter as it is at `cycle`, before what counts changes.
    fn anchor(&mut self, cycle: u64) {
        if self.from.is_some() {
            self.from = Some((cycle, self.count_at(cycle)));
        }
    }

    /// See to an interval that ends at the cycle being processed, and give
    /// the cycle at which the next ends, if the counter counts.
    fn step(&mut self, cx: &mut BusCx) -> Option<u64> {
        if self.from.is_none() || !self.counting() {
            return None;
        }
        let (now, interval) = (cx.cycle, self.interval());
        let count = self.count_at(now);
        if count > 0 && count.is_multiple_of(interval) && self.ended != Some(now) {
            self.ended = Some(now);
            if self.interval_mode() {
                cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::WDTIFG;
            } else {
                cx.hold_in_reset(Reset::Watchdog);
                return None;
            }
        }
        Some(now + interval - count % interval)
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
        if value & ctl::WDTNMI != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the NMI function of the RST/NMI pin (WDTNMI)",
            });
        }
        if value & (ctl::WDTSSEL | ctl::WDTHOLD) == ctl::WDTSSEL {
            return Err(PeripheralFault::Unmodelled {
                what: "the WDT+ counting ACLK (WDTSSEL), which the basic clock module gives",
            });
        }
        let now = cx.cycle;
        let clear = value & ctl::WDTCNTCL != 0;
        if (value ^ self.ctl) & ctl::WDTIS != 0 && !clear && self.count_at(now) != 0 {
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
        self.anchor(cx.cycle);
        self.smclk_off = smclk_off;
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
