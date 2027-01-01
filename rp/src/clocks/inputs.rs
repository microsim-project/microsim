//! The clock inputs, GPIN0, GPIN1 and XIN: RP2040 datasheet sections 2.15.2.3,
//! 2.15.6.4 and 2.16.1.
//!
//! GPIO20 and GPIO22 have them as their function 8 (table 280). While a
//! generator that runs has one as its auxiliary source, the clock is the one
//! that the pad reads from the pin's net, with its frequency and, undivided,
//! its edges. Nothing here happens at each of those.
//!
//! XIN is the crystal oscillator's input, and a clock on it is the oscillator's
//! output. While the oscillator is disabled it is so at once, for a generator
//! or a PLL that runs from it. An enabled one counts STARTUP's delay first: see
//! [`crate::xosc`]. XOUT has to be left open, as table 649 has it "floating".
//!
//! The clock has to be there when something starts to run from it, and may not
//! stop or change until nothing does. Each is a fault, and so are a pad with
//! its input disabled, a clock of more than 50 MHz and one that is not a whole
//! number of hertz. A clock whose levels are not sure to reach the pin's
//! thresholds is a finding.
// TODO: measure on hardware how long a clock takes from the pin to clk_sys. The
// model has their edges at the same time.
// TODO: check on hardware that a clock on XIN comes through while the
// oscillator is disabled. Section 2.16.1 says to "disable the oscillator
// circuit", and section 2.15.2.3 that "the XOSC must be configured to pass
// through the XIN signal", but not how.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::{ExternalClock, external_clock};
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{NetId, Nets};

use super::{Pll, Source, Tree, UNSTABLE};
use crate::Shared;

/// "All 3 inputs are limited to 50 MHz" (section 2.15.2.3).
const MAX_HZ: u64 = 50_000_000;

/// The pins that have GPIN0 and GPIN1 as their function 8 (table 280).
const GPIOS: [usize; 2] = [20, 22];

/// The place of XIN among the clock inputs, after GPIN0 and GPIN1.
pub(super) const XIN: usize = 2;

/// What reads each, for the findings of the pins.
const NAMES: [&str; 3] = ["GPIN0", "GPIN1", "XIN"];

/// The number of GPIN0's wait among the clocks block's, after those of the four
/// clock outputs.
pub(super) const WAITS: u64 = 4;

pub(super) const NO_CLOCK: &str = "a clock generator that runs from a pin without a clock";
pub(super) const NOT_WHOLE: &str = "a clock on a pin that is not a whole number of hertz";

/// Which clock input GPIO `pin` has as its function 8, if it has one.
pub(crate) fn of_gpio(pin: usize) -> Option<usize> {
    GPIOS.iter().position(|&gpio| gpio == pin)
}

/// The net of the clock input `index`, if the pin has a model.
pub(super) fn net(index: usize, shared: &Shared) -> Option<NetId> {
    match index {
        XIN => Some(shared.crystal.input),
        _ => shared.bank0.get(GPIOS[index]).map(|pad| pad.net),
    }
}

/// The clock on XIN, or why there is none that the chip can run from.
pub(crate) fn on_xin(shared: &Shared, nets: &Nets) -> Result<ExternalClock, &'static str> {
    let external = external_clock(nets, shared.xin).ok_or(UNSTABLE)?;
    let output = shared.crystal.output;
    if !nets.driving(output).is_empty() || nets.elements_on(output).next().is_some() {
        return Err("a clock on XIN while XOUT is not left open");
    }
    match external.clock.hz() {
        None => Err(NOT_WHOLE),
        Some(hz) if hz > MAX_HZ => Err("a clock on XIN of more than 50 MHz"),
        Some(_) => Ok(external),
    }
}

/// The clock on the input `index`, or why there is none that the chip can run
/// from.
pub(super) fn find(
    index: usize,
    shared: &Shared,
    nets: &Nets,
) -> Result<ExternalClock, &'static str> {
    if index == XIN {
        return on_xin(shared, nets);
    }
    let Some(pad) = shared.bank0.get(GPIOS[index]) else {
        return Err("a clock from GPIN0 or GPIN1");
    };
    if pad.clock_input().is_none() {
        return Err("a clock from GPIN0 or GPIN1 while its pin has another function");
    }
    if !pad.input_enabled() {
        return Err("a clock from a pin whose pad has its input disabled");
    }
    let external = external_clock(nets, pad.reads).ok_or(NO_CLOCK)?;
    match external.clock.hz() {
        None => Err(NOT_WHOLE),
        Some(hz) if hz > MAX_HZ => Err("a clock on GPIN0 or GPIN1 of more than 50 MHz"),
        Some(_) => Ok(external),
    }
}

impl Tree {
    /// Whether the chip runs from the clock on the input `index`.
    fn runs_from_input(&self, index: usize) -> bool {
        if index != XIN {
            return self.runs_from(|source| matches!(source, Source::Pin(pin) if pin == index));
        }
        match self.xosc {
            Some(xosc) => xosc.on_clock,
            None => self.runs_from_xosc() || self.plls != [Pll::Off; 2],
        }
    }

    /// The frequency of the crystal oscillator's output in hertz, for a PLL to
    /// start from it, or why it gives none.
    pub(crate) fn pll_reference(&self, cx: &BusCx) -> Result<u64, &'static str> {
        if self.xosc.is_some() || self.pins[XIN].is_some() {
            return self.source_hz(Source::Xosc, cx.clock.time_of_edge(cx.cycle));
        }
        on_xin(cx.shared::<Shared>(), cx.nets)?.clock.hz().ok_or(NOT_WHOLE)
    }

    /// Take the clocks from the pins that the chip starts to run from, and
    /// forget those that it does not any more.
    pub(super) fn pins_find(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        for index in 0..NAMES.len() {
            if !self.runs_from_input(index) {
                self.pins[index] = None;
            } else if self.pins[index].is_none() {
                let shared = cx.shared::<Shared>();
                let external = find(index, shared, cx.nets)?;
                let net = net(index, shared).ok_or(NO_CLOCK)?;
                self.pins[index] = Some(external.clock);
                if let Some(finding) = external.levels_check(net, cx.time(), NAMES[index]) {
                    cx.report(finding);
                }
            }
        }
        Ok(())
    }
}

/// Refuse a clock that is no longer the one that the chip started to run
/// from, as the clocks block is polled. Have the chip poll the block again when
/// what the pin carries changes.
pub(super) fn follow(waker: Option<&Waker>, cx: &mut BusCx) {
    for index in 0..NAMES.len() {
        let shared = cx.shared::<Shared>();
        let Some(clock) = shared.clocks.pins[index] else { continue };
        let Some(net) = net(index, shared) else { continue };
        if find(index, shared, cx.nets).map(|external| external.clock) != Ok(clock) {
            let what = match index {
                XIN => "a change of the clock on XIN while the chip runs from it",
                _ => "a change of the clock on a pin that a clock generator runs from",
            };
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        let (wait, on) = (WAITS + index as u64, WaitFor::Wave(net));
        cx.wait(WaitRequest::Cancel(wait, on));
        if let Some(waker) = waker {
            cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
        }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
