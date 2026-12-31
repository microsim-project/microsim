//! SPIs that read the W25Q16JV, a flash.
//!
//! Every program reads [`LENGTH`] bytes with Read Data (03h) into RAM, and ends
//! in a loop. SCK is a quarter of the clock, or 8 MHz on the nRF52840.

mod atmega328p;
mod msp430g2553;
mod nrf52840;
mod rp2040;
mod stm32c031;
mod stm32f411;
mod stm32u545;
mod stm8s103;

use microsim_core::chip::{Core, Standalone};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_parts::memory::w25q16jv::{self, Part, Timing};

use crate::benchmark::{Benchmark, Run, Work};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/spi", prepare: stm32c031::polled },
    Benchmark { name: "stm32c031/spi-dma", prepare: stm32c031::dma },
    Benchmark { name: "stm32f411/spi", prepare: stm32f411::polled },
    Benchmark { name: "stm32f411/spi-dma", prepare: stm32f411::dma },
    Benchmark { name: "stm32u545/spi", prepare: stm32u545::polled },
    Benchmark { name: "stm32u545/spi-dma", prepare: stm32u545::dma },
    Benchmark { name: "rp2040/spi", prepare: rp2040::polled },
    Benchmark { name: "rp2040/spi-dma", prepare: rp2040::dma },
    Benchmark { name: "nrf52840/spi", prepare: nrf52840::spi },
    Benchmark { name: "nrf52840/spim", prepare: nrf52840::spim },
    Benchmark { name: "atmega328p/spi", prepare: atmega328p::polled },
    Benchmark { name: "stm8s103/spi", prepare: stm8s103::polled },
    Benchmark { name: "msp430g2553/spi", prepare: msp430g2553::polled },
];

/// The bytes to read, of which the programs have the number too.
const LENGTH: usize = 1024;

/// The chip's pins on the flash's.
#[derive(Clone, Copy)]
struct Pins {
    cs: &'static str,
    clk: &'static str,
    di: &'static str,
    r#do: &'static str,
}

/// Where a program puts the bytes. One smaller than [`LENGTH`] has the last of
/// them in the end.
#[derive(Clone, Copy)]
struct Buffer {
    address: u32,
    size: usize,
}

/// `mcu`, with its program, on a board with the flash, run to the program's
/// end.
fn read<C: Core + 'static>(mut mcu: Standalone<C>, pins: Pins, buffer: Buffer) -> Run {
    // Not a pattern that repeats after 256 bytes.
    let image: Vec<u8> = (0..LENGTH).map(|n| (n * 7 + n / 256) as u8).collect();
    let [cs, clk, di, r#do] =
        [pins.cs, pins.clk, pins.di, pins.r#do].map(|pin| mcu.pad(pin).unwrap());
    let (sim, rails) = (&mut mcu.sim, mcu.rails);
    let (wp, hold) = (sim.net_add("WP"), sim.net_add("HOLD"));
    let resistors = sim.component_add("resistors", None);
    sim.rails_set(resistors, rails);
    // DO floats while /CS is high.
    for net in [cs, r#do, wp, hold] {
        let driver = sim.build(resistors).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::PullUp);
    }
    let flash = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(flash, rails);
    let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
    w25q16jv::add(&mut sim.build(flash), pins, Part::Iq, Timing::MAX_3V0, &image);

    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Halted));
        let read: Vec<_> = (buffer.address..)
            .take(buffer.size)
            .map(|address| mcu.read(address, Size::Byte).unwrap() as u8)
            .collect();
        let expected = &image[LENGTH - buffer.size..];
        assert!(read == expected, "the bytes in RAM are not those of the flash");
        Work::bytes(LENGTH as u64)
    })
}
