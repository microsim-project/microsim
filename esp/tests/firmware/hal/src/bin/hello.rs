//! Greets over the USB Serial/JTAG of an ESP32-C3 ten times a second, and counts.
#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::delay::Delay;
use esp_hal::main;
use esp_hal::usb::usb_serial_jtag::{Config, UsbSerialJtag};

esp_bootloader_esp_idf::esp_app_desc!();

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let (dp, dm) = (peripherals.GPIO19, peripherals.GPIO18);
    let mut serial =
        UsbSerialJtag::new(peripherals.USB_DEVICE, dp, dm, Config::default()).unwrap();
    let delay = Delay::new();
    for count in 1.. {
        // They fail if no host listens.
        let _ = writeln!(serial, "Hello, world {count}\r");
        let _ = serial.flush();
        delay.delay_millis(100);
    }
    unreachable!()
}
