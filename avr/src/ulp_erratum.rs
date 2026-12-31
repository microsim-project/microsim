//! The erratum of a pin that needs the ULP oscillator: PD3 of the ATtiny828,
//! with SCL and SCK, and PB3 of the ATtiny1634.
//!
//! Doc8371A section 30.1, of revision A, the only one: "Port pin PD3 is not
//! guaranteed to perform as a reliable input when the Ultra Low Power (ULP)
//! oscillator is not running. In addition, the pin is pulled down internally
//! when ULP oscillator is disabled." Doc8303H section 31.1 has the same of PB3,
//! in every revision.
//!
//! The model reads the pin as if it were reliable, and each use of what it
//! reads while the oscillator is off is a finding: PINx with something on the
//! pin, a pin change interrupt, SCK of the SPI as a slave, SCL of the TWI, and
//! a conversion or comparison of the pin's channel. The documents give the
//! pull-down no strength, so the model does not have it.
//!
//! "The ULP oscillator is automatically activated when required", which is
//! while the watchdog runs, as the workaround has it, and while the chip runs
//! from it or has started it with CLKSR. The documents do not list what else
//! requires it.
// TODO: measure on hardware whether the brown-out detector does.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::NetId;
use microsim_core::{Finding, FindingKind};

use crate::{Shared, device};

/// The pin of a chip with the erratum, and what keeps the oscillator running,
/// as part of [`Shared`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub net: NetId,
    /// What a finding says of it.
    pub by: &'static str,
    /// Whether the chip runs from the ULP oscillator, or has started it to.
    pub is_clock: bool,
    /// Whether the watchdog runs.
    pub watchdog: bool,
}

/// What a finding says of `pin`, if it is one with the erratum.
pub(crate) fn by(pin: device::Pin) -> Option<&'static str> {
    match pin {
        device::Pin { port: 'D', bit: 3 } => {
            Some("an input on PD3 while the ULP oscillator is off (doc8371A section 30.1)")
        }
        device::Pin { port: 'B', bit: 3 } => {
            Some("an input on PB3 while the ULP oscillator is off (doc8303H section 31.1)")
        }
        _ => None,
    }
}

/// Report a use of what the input on `net` reads, if that is the pin and the
/// oscillator is off.
pub(crate) fn check(net: NetId, cx: &mut BusCx) {
    let pin = cx.shared::<Shared>().ulp_erratum;
    if let Some(Pin { by, .. }) = pin.filter(|pin| pin.net == net && !pin.is_clock && !pin.watchdog)
    {
        let (kind, time) = (FindingKind::Erratum, cx.time());
        cx.report(Finding { kind, net: Some(net), time, by, component: () });
    }
}

/// Note whether the chip runs from the oscillator, or has started it to.
pub(crate) fn clock_note(is_clock: bool, cx: &mut BusCx) {
    if cx.shared::<Shared>().ulp_erratum.is_some_and(|pin| pin.is_clock != is_clock)
        && let Some(pin) = &mut cx.shared_mut::<Shared>().ulp_erratum
    {
        pin.is_clock = is_clock;
    }
}

/// Note whether the watchdog runs.
pub(crate) fn watchdog_note(runs: bool, cx: &mut BusCx) {
    if cx.shared::<Shared>().ulp_erratum.is_some_and(|pin| pin.watchdog != runs)
        && let Some(pin) = &mut cx.shared_mut::<Shared>().ulp_erratum
    {
        pin.watchdog = runs;
    }
}
