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
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL10,
        divp: None,
        divq: None,
        divr: Some(PllDiv::DIV1),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.voltage_range = VoltageScale::RANGE1;
    config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
    config.rcc.mux.iclksel = mux::Iclksel::HSI48;
    config
}
