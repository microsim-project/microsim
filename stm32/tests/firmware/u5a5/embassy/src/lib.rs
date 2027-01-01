//! What the programs share.

#![no_std]

use embassy_stm32::Config;
use embassy_stm32::rcc::*;
use embassy_stm32::time::Hertz;

/// PLL1 on the crystal of 16 MHz for 160 MHz, and the crystal for the ADCs.
pub fn config() -> Config {
    let mut config = Config::default();
    config.rcc.hse = Some(Hse { freq: Hertz(16_000_000), mode: HseMode::Oscillator });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::Hse,
        prediv: PllPreDiv::Div1,
        mul: PllMul::Mul10,
        fracn: None,
        divp: None,
        divq: None,
        divr: Some(PllDiv::Div1),
    });
    config.rcc.sys = Sysclk::Pll1R;
    config.rcc.voltage_range = VoltageScale::Range1;
    config.rcc.mux.adcdacsel = mux::Adcdacsel::Hse;
    config
}
