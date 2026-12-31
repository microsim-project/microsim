//! The erratum of the ATtiny828's PD3, the pin of SCL and SCK.
//!
//! Doc8371A section 30.1, of revision A, the only one: "Port pin PD3 is not
//! guaranteed to perform as a reliable input when the Ultra Low Power (ULP)
//! oscillator is not running. In addition, the pin is pulled down internally
//! when ULP oscillator is disabled."
//!
//! The model reads the pin as if it were reliable, and each use of what it
//! reads while the oscillator is off is a finding: PIND with something on the
//! pin, a pin change interrupt, SCK of the SPI as a slave, SCL of the TWI and a
//! conversion of ADC27. The document gives the pull-down no strength, so the
//! model does not have it.
//!
//! "The ULP oscillator is automatically activated when required", which is
//! while the watchdog runs, as the workaround has it, and while the chip runs
//! from it. The document does not list what else requires it.
// TODO: measure on hardware whether the brown-out detector does.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::NetId;
use microsim_core::{Finding, FindingKind};

use crate::Shared;

/// The pin of a chip with the erratum, and what keeps the oscillator running,
/// as part of [`Shared`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub net: NetId,
    /// Whether the chip runs from the ULP oscillator.
    pub is_clock: bool,
    /// Whether the watchdog runs.
    pub watchdog: bool,
}

/// Report a use of what the input on `net` reads, if that is the pin and the
/// oscillator is off.
pub(crate) fn check(net: NetId, cx: &mut BusCx) {
    let pin = cx.shared::<Shared>().scl_erratum;
    if pin.is_some_and(|pin| pin.net == net && !pin.is_clock && !pin.watchdog) {
        let by = "an input on PD3 while the ULP oscillator is off (doc8371A section 30.1)";
        let (kind, time) = (FindingKind::Erratum, cx.time());
        cx.report(Finding { kind, net: Some(net), time, by, component: () });
    }
}

/// Note whether the watchdog runs.
pub(crate) fn watchdog_note(runs: bool, cx: &mut BusCx) {
    if cx.shared::<Shared>().scl_erratum.is_some_and(|pin| pin.watchdog != runs)
        && let Some(pin) = &mut cx.shared_mut::<Shared>().scl_erratum
    {
        pin.watchdog = runs;
    }
}
