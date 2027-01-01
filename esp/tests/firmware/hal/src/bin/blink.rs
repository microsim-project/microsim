//! Blinks the blue LED of an ESP32-C3 Super Mini: on for 100 ms, off for 400 ms.
#![no_std]
#![no_main]

use esp_hal::delay::Delay;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::main;

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // The LED is between the 3.3 V and GPIO8.
    let mut led = Output::new(peripherals.GPIO8, Level::High, OutputConfig::default());
    let delay = Delay::new();
    loop {
        led.set_low();
        delay.delay_millis(100);
        led.set_high();
        delay.delay_millis(400);
    }
}
