//! The integration tests of `microsim-rp`, as one binary. A file next to this
//! one runs only if it is a module here.

#[cfg(feature = "rp2040")]
mod boot_rom;
#[cfg(feature = "rp2350")]
mod rp2350;
#[cfg(feature = "rp2350")]
mod rp2350_adc;
#[cfg(feature = "rp2350")]
mod rp2350_aon_timer;
#[cfg(feature = "rp2350")]
mod rp2350_arm;
#[cfg(feature = "rp2350")]
mod rp2350_boot;
#[cfg(feature = "rp2350")]
mod rp2350_clocks;
#[cfg(feature = "rp2350")]
mod rp2350_cores;
#[cfg(feature = "rp2350")]
mod rp2350_description;
#[cfg(feature = "rp2350")]
mod rp2350_dma;
#[cfg(feature = "rp2350")]
mod rp2350_flash;
#[cfg(feature = "rp2350")]
mod rp2350_gpio;
#[cfg(feature = "rp2350")]
mod rp2350_i2c;
#[cfg(feature = "rp2350")]
mod rp2350_otp;
#[cfg(feature = "rp2350")]
mod rp2350_power;
#[cfg(feature = "rp2350")]
mod rp2350_powman;
#[cfg(feature = "rp2350")]
mod rp2350_pwm;
#[cfg(feature = "rp2350")]
mod rp2350_random;
#[cfg(feature = "rp2350")]
mod rp2350_sio;
#[cfg(feature = "rp2350")]
mod rp2350_sleep;
#[cfg(feature = "rp2350")]
mod rp2350_spi;
#[cfg(feature = "rp2350")]
mod rp2350_supply;
#[cfg(feature = "rp2350")]
mod rp2350_sysinfo;
#[cfg(feature = "rp2350")]
mod rp2350_timer;
#[cfg(feature = "rp2350")]
mod rp2350_uart;
#[cfg(feature = "rp2350")]
mod rp2350_usb;
#[cfg(feature = "rp2350")]
mod rp2350_watchdog;
