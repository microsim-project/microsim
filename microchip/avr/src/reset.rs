//! The RESET pin, DS40002061B section 11.4: "An External Reset is generated
//! by a low level on the RESET pin." The chip stays in reset until the
//! start-up time that SUT and CKSEL select has passed after the pin rises.
//!
//! The pin is PC6 while RSTDISBL is unprogrammed (section 14.3.2). It has
//! its pull-up (figure 11-1), which this model drives from the moment the
//! chip is built: a reset does not change it.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing
//! of its own: it works out from the net's history what is left to do. A
//! low pulse that rose since the cycle before, or whose start-up time has
//! not yet passed, is one it has still to see through. This also catches a
//! pulse that came and went between two of its polls, which is one shorter
//! than a cycle of the chip.

use microsim_core::Finding;
use microsim_core::fault::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Clock, Time, first};

use crate::fuses::StartUp;

/// tRST, DS40002061B table 29-11: the minimum pulse width on RESET. Section
/// 11.4: "Reset pulses longer than the minimum pulse width ... will
/// generate a reset ... Shorter pulses are not ensured to generate a
/// reset."
pub const MIN_PULSE: Time = Time::from_ns(2_500);

/// What a finding of the RESET pin names as having noticed it.
const BY: &str = "the RESET pin";

/// The RESET pin on `net`, and how long the chip stays in reset after it
/// rises.
#[derive(Clone)]
pub(crate) struct Pin {
    net: NetId,
    start_up: StartUp,
}

/// The RESET pin on `net`, which holds the chip in reset while it is low
/// and for `start_up` after it rises.
pub(crate) fn pin(net: NetId, start_up: StartUp) -> Async<Pin> {
    Async::new(Pin { net, start_up }, behaviour)
}

/// The RESET pin has no registers, so the chip never maps an address to it.
impl Registers for Pin {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        unreachable!("the RESET pin has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        unreachable!("the RESET pin has no registers")
    }
}

/// What the RESET pin's net says is to be done.
#[derive(Debug, PartialEq, Eq)]
enum State {
    /// It is low: hold the chip in reset.
    Low,
    /// It rose at `rose` after falling at `fell`: hold the chip in reset
    /// until cycle `release`.
    Rose { fell: Time, rose: Time, release: u64 },
    /// It is high, and any reset it caused is over.
    High,
    /// It is at a level nobody knows.
    Unclear(Level, Time),
}

/// What the history of the RESET pin's net says is to be done at cycle
/// `now` of `clock`.
fn state(history: &[(Time, Level)], clock: &Clock, start_up: Time, now: u64) -> State {
    let &(at, level) = history.last().expect("a net's history is never empty");
    match level {
        Level::Low => State::Low,
        Level::High => match history.len().checked_sub(2).map(|before| history[before]) {
            Some((fell, Level::Low)) => {
                // The chip is in reset for a cycle at least.
                let release =
                    clock.edge_at_or_after(at + start_up).max(clock.edge_at_or_after(at) + 1);
                if release > now { State::Rose { fell, rose: at, release } } else { State::High }
            }
            _ => State::High,
        },
        Level::Floating | Level::Unknown | Level::Conflict => State::Unclear(level, at),
    }
}

async fn behaviour(cx: Cx<Pin>) {
    let (net, start_up) = cx.regs(|pin| (pin.net, pin.start_up.time()));
    loop {
        let changed = cx.changed(net);
        let now = cx.now();
        match cx.nets(|nets, clock| state(nets.history(net), clock, start_up, now)) {
            State::Low => {
                // Section 11.1: "The I/O ports of the AVR are immediately
                // reset to their initial state when a reset source goes
                // active."
                cx.access(|_, bus| bus.hold_in_reset(Reset::External));
                changed.await;
            }
            State::Rose { fell, rose, release } => {
                if rose - fell < MIN_PULSE {
                    cx.report(Finding::pulse_duration(net, rose, BY));
                }
                // Resets the chip if the pulse came and went unseen.
                cx.access(|_, bus| bus.hold_in_reset(Reset::External));
                if first([cx.until(release), changed]).await.0 == 0 {
                    cx.access(|_, bus| bus.release_reset());
                }
            }
            State::High => changed.await,
            State::Unclear(level, at) => {
                if let Some(finding) = Finding::unclear_input(level, net, at, BY) {
                    cx.report(finding);
                }
                changed.await;
            }
        }
    }
}

#[cfg(test)]
mod tests;
