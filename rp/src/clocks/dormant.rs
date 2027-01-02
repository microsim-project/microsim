//! The DORMANT state, in which every clock of the chip stands still: RP2040
//! datasheet sections 2.11.3, 2.16.5 and 2.17.7, and RP2350 datasheet sections
//! 6.5.3, 8.2.6 and 8.3.10. Sections and tables are the RP2040's where nothing
//! else is said.
//!
//! A write of the keyword to DORMANT of the oscillator that `clk_ref` and
//! `clk_sys` run from stops it, and the chip stands still from the edge after
//! the write. An interrupt of IO_BANK0's dormant_wake or of the RTC "restarts"
//! the oscillator, "and ungates the oscillator output once it is stable". The
//! crystal oscillator takes the delay of STARTUP again, and the ring oscillator
//! "approximately 1 μs". "System state is retained, so code execution resumes
//! immediately". A low RUN pin resets the chip, and so starts it at once, and
//! so does the brown-out detector (see [`crate::brown_out`]).
//!
//! While a pin requests the wake already, the write does nothing: an RP2040 B1
//! runs on, and its oscillator stays stable.
//!
//! The tick generators lose the time. What they count goes on as if the chip's
//! clocks had run through.
//!
//! On the RP2350 the pins of IO_QSPI wake the chip too, and the alarm of the
//! always-on timer does in place of the RTC. That timer counts on if it has the
//! low-power oscillator, which does not stop. `clk_ref` may run from that
//! oscillator as well, while `clk_sys` is on the one that stops.
//!
//! An external clock "is not affected", so the RTC counts on if `clk_rtc` comes
//! from a pin.
//!
//! Not modelled, and faults: the oscillator stopped that the chip does not run
//! from, or that is a clock on XIN, a PLL that runs on entry, which "will be
//! corrupted", and the resus circuit or the frequency counter at work. So are a
//! generator that runs from anything but `clk_sys`, and an RTC that is enabled
//! and whose clock is not a pin's. On the RP2350 so are an always-on timer that
//! runs from the crystal, and one whose alarm has fired on entry. Without an
//! interrupt "the XOSC or ROSC will never restart", and the chip stands still
//! to the end of the run.
// TODO: check on hardware whether a low RUN pin needs no clock, what an RTC
// that requests its interrupt on entry does, which is a fault here, and whether
// the chip runs before the crystal oscillator's STABLE is set.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::{CLK_PERI, CLK_RTC, ENABLE, Peri, Pll, Source, Tree};
use crate::Shared;
use crate::bus::Refused;

/// What stops an oscillator, written to its DORMANT: 1668246881 (tables 262 and
/// 269). "An invalid write will also select WAKE".
pub(crate) const DORMANT: u32 = 0x636F_6D61;

/// An oscillator that can be stopped.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Oscillator {
    Ring,
    Crystal,
}

/// The end of a standstill that nothing ends. Time itself ends after 213 days.
pub(crate) const NEVER: Time = Time::from_ms(200 * 24 * 3600 * 1000);

/// A standstill of the chip's clocks.
#[derive(Clone, Copy)]
pub(super) struct Still {
    /// The edge of the chip's clock that waits for the end, and when it would
    /// have come.
    edge: u64,
    from: Time,
    /// When it comes, as far as is known.
    to: Time,
    /// When something that woke the chip has it come.
    woken: Option<Time>,
    /// How long the oscillator takes to restart.
    restart: Time,
}

impl Tree {
    /// Whether the chip stands still at `now`, or is about to.
    pub(crate) fn is_dormant(&self, now: Time) -> bool {
        self.still.is_some_and(|still| now < still.to)
    }

    /// The time `now` as the tick generators have it, without the last
    /// standstill.
    pub(super) fn time_awake(&self, now: Time) -> Time {
        match self.still {
            // The edge that waited, to a peripheral that is polled before the
            // chip's clock has it at the end that is now known.
            Some(still) if now >= NEVER => still.from,
            Some(still) if now >= still.to => now - (still.to - still.from),
            Some(still) => now.min(still.from),
            None => now,
        }
    }

    /// When it is `at` as the tick generators have it: the inverse of
    /// [`Tree::time_awake`].
    pub(super) fn time_of_awake(&self, at: Time) -> Time {
        match self.still {
            Some(still) if at >= still.from => at + (still.to - still.from),
            _ => at,
        }
    }

    /// The tree with the last standstill, which is over, in when its tick
    /// generators last changed.
    pub(super) fn settled(mut self) -> Tree {
        if let Some(still) = self.still.take() {
            for ticker in &mut self.tickers {
                ticker.at += still.to - still.from;
            }
        }
        self
    }

    /// Stop `oscillator`, and with it the chip, which takes `restart` to start
    /// again. Nothing stops while a pin requests the wake.
    pub(crate) fn stop(
        &self,
        oscillator: Oscillator,
        restart: Time,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        let (shared, now) = (cx.shared::<Shared>(), cx.time());
        self.stop_check(oscillator, shared, now).map_err(Refused::Unmodelled)?;
        if shared.pins_wake != 0 {
            return Ok(());
        }
        let (edge, hz) = (cx.cycle + 1, cx.clock.rate());
        let from = cx.clock.time_of_edge(edge);
        let still = Some(Still { edge, from, to: NEVER, woken: None, restart });
        cx.shared_mut::<Shared>().timer_wakes_at = None;
        cx.shared_mut::<Shared>().clocks = Tree { still, ..self.settled() };
        cx.clock_switch(edge, hz, NEVER);
        Ok(())
    }

    /// Whether the model has what it does to stop `oscillator` at `now`.
    fn stop_check(
        &self,
        oscillator: Oscillator,
        shared: &Shared,
        now: Time,
    ) -> Result<(), &'static str> {
        let is_it = |source| match source {
            Source::Rosc => oscillator == Oscillator::Ring,
            Source::Xosc => oscillator == Oscillator::Crystal,
            _ => false,
        };
        let sys = self.sys_source()?;
        // The low-power oscillator, which the RP2350's clk_ref can run from,
        // runs on in any case.
        let on_lposc = matches!(self.ref_source()?, Source::Lposc) && is_it(sys);
        if !on_lposc && (!is_it(self.ref_source()?) || !(is_it(sys) || matches!(sys, Source::Ref)))
        {
            return Err("DORMANT of an oscillator that clk_ref and clk_sys do not both run from");
        }
        if oscillator == Oscillator::Crystal && self.xosc.is_none_or(|xosc| xosc.on_clock) {
            return Err("the DORMANT state on a clock on XIN");
        }
        if self.plls != [Pll::Off; 2] {
            return Err("the DORMANT state with a PLL running, which corrupts it");
        }
        if self.resus.watches() {
            return Err("the DORMANT state with the resus circuit enabled");
        }
        let others = (0..self.ctrl.len()).any(|index| {
            self.ctrl[index] & ENABLE != 0
                && index != CLK_RTC
                && !(index == CLK_PERI && self.peri(now) == Some(Peri::Sys))
        });
        if others {
            return Err("the DORMANT state with a clock generator enabled that does not run from \
                        clk_sys");
        }
        let rtc_runs = shared.rtc_free_from.is_none_or(|free| now < free);
        if rtc_runs && self.rtc_clock(now).is_none_or(|clock| clock.on_pin.is_none()) {
            return Err("the DORMANT state while the RTC runs from a clock that is not a pin's");
        }
        if shared.brown_out.is_some_and(|watch| watch.programming) {
            return Err("the DORMANT state before BOD's new threshold takes effect");
        }
        Ok(())
    }
}

/// The numbers of the waits for RUN, for the end of a standstill and for DVDD
/// among the clocks block's.
const RUN_WAIT: u64 = 16;
const END_WAIT: u64 = 17;
const DVDD_WAIT: u64 = 18;

/// Restart the oscillator once something asks for it, as the clocks block is
/// polled. Have the chip poll the block again when RUN changes, and in the end.
pub(super) fn follow(waker: Option<&Waker>, cx: &mut BusCx) {
    let (shared, now) = (cx.shared::<Shared>(), cx.moment());
    let Some(still) = shared.clocks.still else { return };
    if now >= still.to {
        if still.to == NEVER {
            let what = "an access in the DORMANT state from outside, or more than 200 days in it";
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        return;
    }
    let after = |at: Time| at.max(now) + still.restart;
    let woken = match shared.pins_wake != 0 {
        true => Some(after(now)),
        false => shared.timer_wakes_at.map(after),
    };
    let (run, brown_out) = (shared.run, shared.brown_out);
    let reset = (cx.nets.level(run) == Level::Low).then_some(now);
    let woken = [still.woken, woken, reset].into_iter().flatten().min();
    // DVDD may rise again before the detector resets the chip.
    let browns_out = brown_out.and_then(|watch| watch.resets_at(cx.nets, now, now));
    let to = [woken, browns_out].into_iter().flatten().min().unwrap_or(NEVER);
    if (to, woken) != (still.to, still.woken) {
        cx.shared_mut::<Shared>().clocks.still = Some(Still { to, woken, ..still });
    }
    if to != still.to {
        cx.clock_switch(still.edge, cx.chip_clock().rate(), to);
    }
    let Some(waker) = waker else { return };
    let dvdd = brown_out.map(|watch| (DVDD_WAIT, WaitFor::Net(watch.dvdd)));
    let waits = [(RUN_WAIT, WaitFor::Net(run)), (END_WAIT, WaitFor::Cycle(still.edge))];
    for (wait, on) in waits.into_iter().chain(dvdd) {
        cx.wait(WaitRequest::Cancel(wait, on));
        cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
