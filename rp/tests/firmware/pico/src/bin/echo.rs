//! Echoes what a Raspberry Pi Pico receives on UART0 in upper case: 115200
//! baud, 8N1, transmitting on GPIO0 and receiving on GPIO1, from
//! interrupts.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::peripherals::UART0;
use embassy_rp::uart::{BufferedInterruptHandler, BufferedUart, Config};
use embedded_io_async::{Read, Write};

bind_interrupts!(struct Irqs {
    UART0_IRQ => BufferedInterruptHandler<UART0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let peripherals = embassy_rp::init(Default::default());
    let (tx, rx) = (peripherals.PIN_0, peripherals.PIN_1);
    let (mut tx_buffer, mut rx_buffer) = ([0; 16], [0; 16]);
    let mut uart = BufferedUart::new(
        peripherals.UART0,
        tx,
        rx,
        Irqs,
        &mut tx_buffer,
        &mut rx_buffer,
        Config::default(),
    );
    let mut bytes = [0; 16];
    loop {
        let Ok(count) = uart.read(&mut bytes).await else { continue };
        bytes[..count].make_ascii_uppercase();
        let _ = uart.write_all(&bytes[..count]).await;
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
