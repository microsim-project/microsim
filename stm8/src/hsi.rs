//! The HSI, the high-speed internal RC oscillator of 16 MHz. RM0016 rev 14,
//! section 9.1.2.
//!
//! Its frequency differs from chip to chip and with voltage and temperature. It
//! is the parameter fHSI of a chip's description, and its start-up time the
//! parameter tsu(HSI). The clock controller starts and stops it: see
//! [`crate::clk`].

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::{Rate, Sim, Time};

use crate::description::Description;

/// The HSI's nominal frequency. DS6120 rev 15 and DS7147 rev 10 table 34, and
/// DS5855 rev 16 and DS5839 rev 13 table 33.
pub const HZ: u64 = 16_000_000;

/// The HSI of one chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hsi {
    /// Its frequency, and [`HZ`].
    pub rate: Rate,
    /// tsu(HSI), from switching it on until it is ready.
    pub start_up: Time,
}

impl Hsi {
    /// The HSI of a `device`, the component `component` of `sim`, as `params`
    /// choose its parameters, or why its description does not give them.
    pub(crate) fn of(
        device: &Description,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Hsi, String> {
        let hz = params
            .value("fHSI", &device.hsi_frequency, sim, component)
            .map_err(|error| format!("parameter fHSI: {error}"))?
            .as_hz();
        let start_up = params
            .value("tsu(HSI)", &device.hsi_start_up, sim, component)
            .map_err(|error| format!("parameter tsu(HSI): {error}"))?;
        Ok(Hsi { rate: Rate { hz, nominal_hz: HZ }, start_up })
    }
}
