//! What the programs share.

#![no_std]

use embassy_stm32::Config;
use embassy_stm32::rcc::*;

/// PLL1 on the HSI16 for 160 MHz, and the HSI48, which the CRS trims by the
/// USB, for the USB.
pub fn config() -> Config {
    let mut config = Config::default();
    config.rcc.hsi = true;
    config.rcc.pll1 = Some(Pll {
        source: PllSource::Hsi,
        prediv: PllPreDiv::Div1,
        mul: PllMul::Mul10,
        fracn: None,
        divp: None,
        divq: None,
        divr: Some(PllDiv::Div1),
    });
    config.rcc.sys = Sysclk::Pll1R;
    config.rcc.voltage_range = VoltageScale::Range1;
    config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
    config.rcc.mux.iclksel = mux::Iclksel::Hsi48;
    config
}
