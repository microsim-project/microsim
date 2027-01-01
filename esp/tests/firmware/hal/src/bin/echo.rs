//! Sends back in upper case what UART0 receives at 115200 baud, from its
//! interrupt, on the pins TX and RX of an ESP32-C3 Super Mini.
#![no_std]
#![no_main]

use core::cell::RefCell;

use critical_section::Mutex;
use esp_hal::clock::CpuClock;
use esp_hal::uart::{Config, RxConfig, Uart, UartInterrupt};
use esp_hal::{Blocking, handler, main};

esp_bootloader_esp_idf::esp_app_desc!();

static UART: Mutex<RefCell<Option<Uart<'static, Blocking>>>> = Mutex::new(RefCell::new(None));

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[handler]
fn received() {
    critical_section::with(|cs| {
        let mut uart = UART.borrow_ref_mut(cs);
        let Some(uart) = uart.as_mut() else { return };
        let mut bytes = [0; 64];
        while let Ok(count @ 1..) = uart.read_buffered(&mut bytes) {
            bytes[..count].make_ascii_uppercase();
            let _ = uart.write(&bytes[..count]);
        }
        uart.clear_interrupts(UartInterrupt::RxFifoFull | UartInterrupt::RxTimeout);
    });
}

#[main]
fn main() -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::_160MHz);
    let peripherals = esp_hal::init(config);
    // An interrupt after 16 bytes, or when the line is idle.
    let rx = RxConfig::default().with_fifo_full_threshold(16).with_timeout(2);
    let mut uart = Uart::new(peripherals.UART0, Config::default().with_rx(rx))
        .unwrap()
        .with_tx(peripherals.GPIO21)
        .with_rx(peripherals.GPIO20);
    uart.write(b"ready\r\n").unwrap();
    uart.set_interrupt_handler(received);
    critical_section::with(|cs| {
        uart.listen(UartInterrupt::RxFifoFull | UartInterrupt::RxTimeout);
        UART.borrow_ref_mut(cs).replace(uart);
    });
    loop {
        esp_hal::interrupt::wait_for_interrupt();
    }
}
