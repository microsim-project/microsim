//! Toggles the LED of a Raspberry Pi Pico, on GPIO25, each time a button
//! between GPIO15 and ground is pressed. The pad pulls the pin up, and the
//! firmware sleeps until the pin's interrupt wakes it.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::gpio::{Input, Level, Output, Pull};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let peripherals = embassy_rp::init(Default::default());
    let mut led = Output::new(peripherals.PIN_25, Level::Low);
    let mut button = Input::new(peripherals.PIN_15, Pull::Up);
    loop {
        button.wait_for_falling_edge().await;
        led.toggle();
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
