//! The windowed watchdog timer, WWDT: UM11126 rev 2.8 chapter 29.
//!
//! It counts the 1 MHz FRO, divided by WDTCLKDIV of SYSCON and by 4, down from
//! TC. A feed, which is 0xAA and then 0x55 written to FEED, loads TC and, once
//! WDEN is set, starts it for good. It times out 4 x (TC + 1) clocks after it
//! was loaded, by the intervals of section 29.2, with TV at 0 for the last
//! four.
//!
//! A time-out sets WDTOF while the watchdog runs, and so does a feed error: a
//! wrong value or any other access between the two of a feed, a feed while TV
//! is above WINDOW, or above WARNINT with WDPROTECT, and a write to TC with
//! WDPROTECT. By figure 104, WDTOF resets the chip as long as WDRESET is set.
//! The flag stays through the reset, so that firmware that sets WDRESET again
//! without clearing it resets the chip at once.
//!
//! The interrupt is that of WDINT alone, as in the figure. By section 29.6.3 a
//! feed error "causes an immediate reset/interrupt".
//!
//! Section 29.6.1 has a feed "be performed before any changes to the WDMOD
//! register take effect", where the figure has that only for WDEN, which this
//! follows.
//!
//! Table 1060 has a watchdog reset leave the watchdog as it is, where note 1 to
//! table 581 has only WDTOF stay, which this follows. With WDRESET too, the
//! chip would not come out of the reset.
//!
//! Starting the watchdog without its clock is a finding.
//!
//! Not modelled, and faults: setting WDPROTECT within three clocks of a feed,
//! for which "software must add a delay", and resetting a watchdog that runs
//! with WWDT_RST of PRESETCTRL0, as one "requires a hardware reset or a
//! watchdog reset to be disabled".
// TODO: measure on hardware: when TV first has TC after a feed, whether the
// fixed divider starts again with it (the model: yes), how late TV reads, when
// WDINT is set with a WARNINT of 0 (the model: with the time-out), whether a
// feed at a TV equal to WARNINT is an error with WDPROTECT (the model: no),
// whether a feed error without WDRESET interrupts, what WWDT_RST does to a
// watchdog that runs, and which registers a watchdog reset leaves.

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};

use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Function, RESERVED, is_clocked};

const MOD: u32 = 0x00;
const TC: u32 = 0x04;
const FEED: u32 = 0x08;
const TV: u32 = 0x0C;
const WARNINT: u32 = 0x14;
const WINDOW: u32 = 0x18;

/// Table 580.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "MOD", offset: MOD, reset: Some(0) },
    Modelled { name: "TC", offset: TC, reset: Some(LEAST) },
    Modelled { name: "FEED", offset: FEED, reset: None },
    Modelled { name: "TV", offset: TV, reset: Some(LEAST) },
    Modelled { name: "WARNINT", offset: WARNINT, reset: Some(0) },
    Modelled { name: "WINDOW", offset: WINDOW, reset: Some(MOST) },
];

/// MOD (table 581).
const WDEN: u32 = 1 << 0;
const WDRESET: u32 = 1 << 1;
const WDTOF: u32 = 1 << 2;
const WDINT: u32 = 1 << 3;
const WDPROTECT: u32 = 1 << 4;
/// "Once the WDEN, WDPROTECT, or WDRESET bits are set they can not be cleared
/// by software."
const STICKY: u32 = WDEN | WDRESET | WDPROTECT;

/// The least that TC takes, and the most.
const LEAST: u32 = 0xFF;
const MOST: u32 = 0xFF_FFFF;
/// The bits of WARNINT.
const WARNINT_BITS: u32 = 0x3FF;

/// The clocks of a count.
const COUNT: u64 = 4;
/// Those before WDPROTECT can be set after a feed.
const SETTLING: u64 = 3;

pub(crate) struct Wwdt {
    irq: u32,
    /// The bits of MOD.
    mode: u32,
    constant: u32,
    warning: u32,
    window: u32,
    /// 0xAA was written, and 0x55 is to come.
    feeding: bool,
    /// The cycle from which WDPROTECT can be set.
    settled_at: u64,
    /// What TV has while the watchdog does not run.
    idle: u32,
    run: Option<Run>,
}

/// The watchdog since its last feed.
#[derive(Clone, Copy)]
struct Run {
    /// The cycle in which it has the value `from`, and what it had before.
    loaded_at: u64,
    from: u32,
    before: u32,
    /// It has come to WARNINT, and to its end.
    warned: bool,
    timed_out: bool,
}

impl Run {
    fn value(&self, cycle: u64) -> u32 {
        match cycle.checked_sub(self.loaded_at) {
            Some(clocks) => u64::from(self.from).saturating_sub(clocks / COUNT) as u32,
            None => self.before,
        }
    }

    /// The cycle in which it times out.
    fn ends_at(&self) -> u64 {
        self.loaded_at + COUNT * (u64::from(self.from) + 1)
    }

    /// The cycle in which the interrupt is due with `warning` in WARNINT,
    /// "after the subsequent WDCLK". "If WARNINT is 0, the interrupt will occur
    /// at the same time as the watchdog event."
    fn warns_at(&self, warning: u32) -> u64 {
        match warning {
            0 => self.ends_at(),
            _ => self.loaded_at + COUNT * u64::from(self.from.saturating_sub(warning)) + 1,
        }
    }
}

impl Wwdt {
    /// A watchdog that requests the interrupt `irq`.
    pub fn new(irq: u32) -> Wwdt {
        Wwdt {
            irq,
            mode: 0,
            constant: LEAST,
            warning: 0,
            window: MOST,
            feeding: false,
            settled_at: 0,
            idle: LEAST,
            run: None,
        }
    }

    /// Take in the clocks up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        let Some(run) = &mut self.run else { return };
        if !run.warned && run.warns_at(self.warning) <= cycle {
            run.warned = true;
            self.mode |= WDINT;
        }
        if !run.timed_out && run.ends_at() <= cycle {
            run.timed_out = true;
            self.mode |= WDTOF;
        }
    }

    fn value(&self, cycle: u64) -> u32 {
        self.run.map_or(self.idle, |run| run.value(cycle))
    }

    /// "Until then, the watchdog will ignore feed errors."
    fn feed_error(&mut self) {
        if self.run.is_some() {
            self.mode |= WDTOF;
        }
    }

    /// Any access to a register but FEED, after 0xAA was written to that.
    fn accessed(&mut self) {
        if std::mem::take(&mut self.feeding) {
            self.feed_error();
        }
    }

    fn feed_write(&mut self, value: u32, cx: &mut BusCx) {
        match (value, std::mem::take(&mut self.feeding)) {
            (0xAA, false) => self.feeding = true,
            (0x55, true) => self.feed(cx),
            _ => self.feed_error(),
        }
    }

    fn feed(&mut self, cx: &mut BusCx) {
        let before = self.value(cx.cycle);
        let too_early = before > self.window || self.has(WDPROTECT) && before > self.warning;
        if self.run.is_some() && too_early {
            self.feed_error();
            return;
        }
        self.settled_at = cx.cycle + SETTLING;
        if !self.has(WDEN) {
            self.idle = self.constant;
            return;
        }
        if self.run.is_none() && !is_clocked(Function::Wwdt, cx) {
            cx.report(Finding::clock_stopped(cx.time(), "WWDT"));
        }
        let (loaded_at, from) = (cx.cycle + 1, self.constant);
        self.run = Some(Run { loaded_at, from, before, warned: false, timed_out: false });
    }

    fn has(&self, bit: u32) -> bool {
        self.mode & bit != 0
    }

    fn mode_write(&mut self, value: u32, cycle: u64) -> Result<(), Refused> {
        if value & !(STICKY | WDTOF | WDINT) != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        if value & !self.mode & WDPROTECT != 0 && cycle < self.settled_at {
            return Err(Refused::Unmodelled("setting WDPROTECT within three clocks of a feed"));
        }
        self.mode |= value & STICKY;
        // "Cleared by software writing a 0", and "a 1", but not "while the
        // WARNINT value is equal to the value of the TV register."
        self.mode &= value | !WDTOF;
        let is_equal = self.run.is_some() && self.value(cycle) == self.warning;
        if value & WDINT != 0 && !is_equal {
            self.mode &= !WDINT;
        }
        Ok(())
    }
}

impl Block for Wwdt {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.advance(cx.cycle);
        self.accessed();
        Ok(match offset {
            MOD => self.mode,
            TC => self.constant,
            FEED => {
                return Err(Refused::Unmodelled("a read of a register that is only written"));
            }
            TV => self.value(cx.cycle),
            WARNINT => self.warning,
            WINDOW => self.window,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let bits = match offset {
            FEED => 0xFF,
            WARNINT => WARNINT_BITS,
            TC | WINDOW => MOST,
            _ => !0,
        };
        if value & !bits != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        self.advance(cx.cycle);
        if offset != FEED {
            self.accessed();
        }
        match offset {
            MOD => self.mode_write(value, cx.cycle)?,
            TC if self.has(WDPROTECT) => self.feed_error(),
            TC => self.constant = value.max(LEAST),
            FEED => self.feed_write(value, cx),
            TV => return Err(Refused::Unmodelled("a write to a register that is only read")),
            WARNINT => {
                self.warning = value;
                if let Some(run) = &mut self.run {
                    run.warned &= run.warns_at(value) <= cx.cycle;
                }
            }
            WINDOW => self.window = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// "Only an external or power-on reset has this effect" on WDTOF, and so
    /// has deep power-down mode: see [`crate::power::is_power_on`].
    fn reset(&mut self, cause: Reset, _: &mut BusCx) {
        let kept = match cause {
            Reset::PowerOn | Reset::External | Reset::Standby => 0,
            _ => self.mode & WDTOF,
        };
        *self = Wwdt { mode: kept, ..Wwdt::new(self.irq) };
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        if self.run.is_some() {
            return Err("WWDT_RST of PRESETCTRL0 while the watchdog runs");
        }
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.advance(cx.cycle);
        if self.has(WDTOF) && self.has(WDRESET) {
            cx.hold_in_reset(Reset::Watchdog);
        }
    }

    fn waits(&self, _: &BusCx) -> Vec<WaitFor> {
        let Some(run) = self.run else { return Vec::new() };
        let warning = (!run.warned).then(|| run.warns_at(self.warning));
        let end = (!run.timed_out).then(|| run.ends_at());
        warning.into_iter().chain(end).map(WaitFor::Cycle).collect()
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.has(WDINT)) << self.irq
    }
}
