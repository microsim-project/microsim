//! What PC13 does to the LSE: ES0587 rev 6 section 2.2.1.
//!
//! "On LQFP and UFQFPN packages, the LSE crystal oscillator clock frequency can
//! be incorrect when PC13 is toggling in input or output". The model reports a
//! transition there while the LSE runs from a crystal, or once a clock on PC13
//! as it starts, and leaves the frequency as it is.

use std::task::Waker;

use microsim_core::finding::Finding;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Level, NetId, Wave};

use crate::{Context, Description};

pub const ERRATUM: &str = "a transition on PC13 while the LSE runs from a crystal, whose frequency \
                           can be incorrect then (ES0587 rev 6 section 2.2.1)";

/// RCC's wait for PC13.
const WAIT: u64 = 8;

/// PC13, on a part that the erratum is of.
pub struct Pc13 {
    net: Option<NetId>,
    /// The last level that is low or high, while the LSE runs from a crystal.
    level: Option<Level>,
    has_clock: bool,
}

impl Pc13 {
    pub fn new(chip: &Description, cx: &Context) -> Self {
        let has_erratum = ["LQFP", "UFQFPN"].iter().any(|name| chip.package.starts_with(name));
        let pad = has_erratum.then(|| "PC13".to_owned());
        let net = cx.clock_pin(chip, pad.as_ref()).map(|pin| pin.net);
        Pc13 { net, level: None, has_clock: false }
    }

    /// Report a transition since the last poll, if the LSE has run from a
    /// crystal since, and have the chip poll RCC at the next.
    pub fn check(&mut self, has_crystal: bool, waker: Option<&Waker>, cx: &mut BusCx) {
        let Some(net) = self.net else { return };
        cx.wait(WaitRequest::Cancel(WAIT, WaitFor::Wave(net)));
        if !has_crystal {
            (self.level, self.has_clock) = (None, false);
            return;
        }
        let (level, has_clock) = match cx.nets.wave(net) {
            Wave::Steady(level @ (Level::Low | Level::High)) => (Some(level), false),
            Wave::Steady(_) => (self.level, false),
            Wave::Clock { .. } => (None, true),
        };
        let has_moved = self.level.is_some() && level.is_some() && level != self.level;
        if has_moved || has_clock && !self.has_clock {
            cx.report(Finding::erratum(cx.time(), ERRATUM));
        }
        (self.level, self.has_clock) = (level, has_clock);
        if let Some(waker) = waker {
            cx.wait(WaitRequest::Wait(WAIT, WaitFor::Wave(net), waker.clone()));
        }
    }
}
