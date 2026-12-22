//! The clock inputs, GPIN0 and GPIN1: RP2040 datasheet sections 2.15.2.3 and
//! 2.15.6.4.
//!
//! GPIO20 and GPIO22 have them as their function 8 (table 280). While a
//! generator that runs has one as its auxiliary source, the clock is the one
//! that the pad reads from the pin's net, with its frequency and, undivided,
//! its edges. Nothing here happens at each of those.
//!
//! The clock has to be there when the generator starts to run from it, and may
//! not stop or change until none does. Each is a fault, and so are a pad with
//! its input disabled, a clock of more than 50 MHz and one that is not a whole
//! number of hertz. A clock whose levels are not sure to reach the pad's
//! thresholds is a finding.
// TODO: measure on hardware how long a clock takes from the pin to clk_sys. The
// model has their edges at the same time.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::{ExternalClock, external_clock};
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::Nets;

use super::Tree;
use crate::Shared;

/// "All 3 inputs are limited to 50 MHz" (section 2.15.2.3).
const MAX_HZ: u64 = 50_000_000;

/// The pins that have GPIN0 and GPIN1 as their function 8 (table 280).
const GPIOS: [usize; 2] = [20, 22];

/// What reads each, for the findings of the pins.
const NAMES: [&str; 2] = ["GPIN0", "GPIN1"];

/// The number of GPIN0's wait among the clocks block's, after those of the four
/// clock outputs.
const WAITS: u64 = 4;

pub(super) const NO_CLOCK: &str = "a clock generator that runs from a pin without a clock";
pub(super) const NOT_WHOLE: &str = "a clock on a pin that is not a whole number of hertz";

/// Which clock input GPIO `pin` has as its function 8, if it has one.
pub(crate) fn of_gpio(pin: usize) -> Option<usize> {
    GPIOS.iter().position(|&gpio| gpio == pin)
}

/// The clock on GPIN `index`, or why there is none that a generator can run
/// from.
fn find(index: usize, shared: &Shared, nets: &Nets) -> Result<ExternalClock, &'static str> {
    let pad = &shared.bank0[GPIOS[index]];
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
    /// Take the clocks from the pins that generators start to run from, and
    /// forget those that none does any more.
    pub(super) fn find_pins(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        for index in 0..GPIOS.len() {
            if !self.runs_from_pin(index) {
                self.pins[index] = None;
            } else if self.pins[index].is_none() {
                let shared = cx.shared::<Shared>();
                let external = find(index, shared, cx.nets)?;
                let net = shared.bank0[GPIOS[index]].net;
                self.pins[index] = Some(external.clock);
                if let Some(finding) = external.check_levels(net, cx.time(), NAMES[index]) {
                    cx.report(finding);
                }
            }
        }
        Ok(())
    }
}

/// Refuse a clock that is no longer the one that a generator started to run
/// from, as the clocks block is polled. Have the chip poll the block again when
/// what the pin carries changes.
pub(super) fn follow(waker: Option<&Waker>, cx: &mut BusCx) {
    for index in 0..GPIOS.len() {
        let shared = cx.shared::<Shared>();
        let Some(clock) = shared.clocks.pins[index] else { continue };
        let net = shared.bank0[GPIOS[index]].net;
        if find(index, shared, cx.nets).map(|external| external.clock) != Ok(clock) {
            let what = "a change of the clock on a pin that a clock generator runs from";
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        let (wait, on) = (WAITS + index as u64, WaitFor::Wave(net));
        cx.wait(WaitRequest::Cancel(wait, on));
        if let Some(waker) = waker {
            cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
        }
    }
}

#[cfg(test)]
mod tests;
