//! The ADCs, a model for each design of them.

use microsim_core::peripheral::BusCx;
use microsim_core::{Finding, FindingKind};

use crate::Voltages;

#[cfg(feature = "stm32u5")]
pub mod adc1;
#[cfg(feature = "stm32u5")]
pub mod adc4;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub(crate) mod u5;

/// The parameter `symbol`, in volts.
pub fn volts(voltages: &Voltages, symbol: &str) -> f64 {
    voltages.get(symbol).expect("the description has the ADC's voltages").as_volts()
}

/// Report a conversion that is over too soon to be accurate.
pub fn hasty(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::SetupTime, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

/// The result of `bits` bits for `volts` on the reference `full`: the nearest
/// code, as in DS10314 rev 8 figure 40, whose ideal step is VREF+ / 4096.
pub fn code(volts: f64, full: f64, bits: u32) -> u16 {
    let steps = f64::from(1u32 << bits);
    (steps * volts / full).round().clamp(0.0, steps - 1.0) as u16
}

/// What a data register with `data` reads as.
pub fn defined(data: Option<u16>, cx: &mut BusCx) -> u32 {
    if data.is_none() {
        let by = "the ADC's result of a conversion of an unknown voltage";
        cx.report(Finding::undefined_register(cx.time(), by));
    }
    data.unwrap_or(0).into()
}
