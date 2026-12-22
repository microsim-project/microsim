//! The HSI, the high-speed internal RC oscillator that a chip starts from.
//!
//! It is the HSI48 on the C0 (RM0490 rev 6 section 6.2.2), the HSI16 on the G0
//! (RM0444 rev 6 section 5.2.2) and the HSI on the F3 (RM0316 rev 10 section
//! 9.2.2).
//!
//! Its frequency differs from chip to chip and with voltage and temperature. It
//! and the start-up time are parameters of a chip's description, which
//! [`Symbols`] names. RCC starts and stops it: see [`crate::rcc`].

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::{Rate, Sim, Time};

use crate::Description;

/// What a family's datasheets have of the HSI.
#[derive(Clone, Copy, Debug)]
pub struct Symbols {
    /// Its nominal frequency.
    pub hz: u64,
    /// The symbol of its frequency.
    pub frequency: &'static str,
    /// The symbol of its start-up time.
    pub start_up: &'static str,
}

/// The HSI of one chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hsi {
    pub rate: Rate,
    /// From switching it on until it is ready.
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
        let Symbols { hz: nominal_hz, frequency, start_up: symbol } = device.family.hsi;
        let hz = params
            .value(frequency, &device.hsi_frequency, sim, component)
            .map_err(|error| format!("parameter {frequency}: {error}"))?
            .as_hz();
        let start_up = params
            .value(symbol, &device.hsi_start_up, sim, component)
            .map_err(|error| format!("parameter {symbol}: {error}"))?;
        Ok(Hsi { rate: Rate { hz, nominal_hz }, start_up })
    }
}

/// The STM32C031's typical HSI48, for tests of a peripheral on its own: DS13867
/// rev 4 table 41.
#[cfg(test)]
pub(crate) const TEST: Hsi =
    Hsi { rate: Rate { hz: 48_000_000, nominal_hz: 48_000_000 }, start_up: Time::from_ns(1_400) };
