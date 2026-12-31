//! Drives the LED matrix of a Pimoroni Galactic Unicorn.
//!
//! The matrix is dark at first, and UART1 sends `ready` on GPIO4. Each colour
//! that it receives on GPIO5 as six hexadecimal digits, such as `88FF00`, goes to
//! the LED at the top left. The answer is the reading of the light sensor as a
//! decimal number, or `?` if the six characters are no colour. A line feed ends
//! each line that it sends.

#![no_std]
#![no_main]
// What the "nightly" feature of embassy-executor needs, which the library enables.
#![feature(impl_trait_in_assoc_type)]

use core::fmt::Write;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::peripherals::UART1;
use embassy_rp::uart::{Config, InterruptHandler, Uart};
use embedded_graphics_core::pixelcolor::Rgb888;
use embedded_graphics_core::prelude::Point;
use galactic_unicorn_embassy::pins::{UnicornDisplayPins, UnicornSensorPins};
use galactic_unicorn_embassy::{GalacticUnicorn, HEIGHT, WIDTH};
use unicorn_graphics::UnicornGraphics;

bind_interrupts!(struct Irqs {
    UART1_IRQ => InterruptHandler<UART1>;
});

/// The colour that `digits` give, red first.
fn colour(digits: &[u8]) -> Option<Rgb888> {
    let digits = str::from_utf8(digits).ok()?;
    if !digits.bytes().all(|digit| digit.is_ascii_hexdigit()) {
        return None;
    }
    let [_, red, green, blue] = u32::from_str_radix(digits, 16).ok()?.to_be_bytes();
    Some(Rgb888::new(red, green, blue))
}

/// A line of text to send, which holds any number of 16 bits.
#[derive(Default)]
struct Line {
    bytes: [u8; 8],
    length: usize,
}

impl Write for Line {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        let end = self.length + text.len();
        let to = self.bytes.get_mut(self.length..end).ok_or(core::fmt::Error)?;
        to.copy_from_slice(text.as_bytes());
        self.length = end;
        Ok(())
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let display = UnicornDisplayPins {
        column_clock: p.PIN_13,
        column_data: p.PIN_14,
        column_latch: p.PIN_15,
        column_blank: p.PIN_16,
        row_bit_0: p.PIN_17,
        row_bit_1: p.PIN_18,
        row_bit_2: p.PIN_19,
        row_bit_3: p.PIN_20,
    };
    let sensor = UnicornSensorPins { light_sensor: p.PIN_28 };
    let mut unicorn = GalacticUnicorn::new(p.PIO0, display, sensor, p.ADC, p.DMA_CH0, p.USB);
    let mut graphics = UnicornGraphics::<WIDTH, HEIGHT>::new();
    unicorn.set_pixels(&graphics);

    let mut uart =
        Uart::new(p.UART1, p.PIN_4, p.PIN_5, Irqs, p.DMA_CH1, p.DMA_CH2, Config::default());
    let _ = uart.write(b"ready\n").await;
    loop {
        let mut digits = [0; 6];
        let mut line = Line::default();
        let read = uart.read(&mut digits).await;
        if let Some(colour) = read.ok().and_then(|()| colour(&digits)) {
            graphics.set_pixel(Point::new(0, 0), colour);
            unicorn.set_pixels(&graphics);
            let _ = writeln!(line, "{}", unicorn.get_light_level().await);
        } else {
            let _ = writeln!(line, "?");
        }
        let _ = uart.write(&line.bytes[..line.length]).await;
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
