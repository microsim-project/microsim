//! SPIs that read the W25Q16JV, a flash.
//!
//! Every program reads 1024 bytes with Read Data (03h) into RAM, and ends
//! in a loop. SCK is a quarter of the clock, or 8 MHz on the nRF52840.

mod atmega328p;
mod attiny1614;
mod ch32v003;
mod lpc55s69;
mod msp430g2553;
mod nrf52840;
mod rp2040;
mod rp2350;
mod stm32c031;
mod stm32f411;
mod stm32u545;
mod stm8s103;

use microsim_core::chip::{Core, Standalone};
use microsim_core::sim::net::{Drive, Electrical};
use microsim_parts::memory::w25q16jv::{self, Part, Timing};

use crate::benchmark::{Benchmark, Run};
use crate::memory::{Buffer, image, read_run};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/spi", prepare: stm32c031::polled },
    Benchmark { name: "stm32c031/spi-dma", prepare: stm32c031::dma },
    Benchmark { name: "stm32f411/spi", prepare: stm32f411::polled },
    Benchmark { name: "stm32f411/spi-dma", prepare: stm32f411::dma },
    Benchmark { name: "stm32u545/spi", prepare: stm32u545::polled },
    Benchmark { name: "stm32u545/spi-dma", prepare: stm32u545::dma },
    Benchmark { name: "rp2040/spi", prepare: rp2040::polled },
    Benchmark { name: "rp2040/spi-dma", prepare: rp2040::dma },
    Benchmark { name: "rp2350/spi", prepare: rp2350::polled },
    Benchmark { name: "nrf52840/spi", prepare: nrf52840::spi },
    Benchmark { name: "nrf52840/spim", prepare: nrf52840::spim },
    Benchmark { name: "lpc55s69/spi", prepare: lpc55s69::polled },
    Benchmark { name: "lpc55s69/spi-dma", prepare: lpc55s69::dma },
    Benchmark { name: "atmega328p/spi", prepare: atmega328p::polled },
    Benchmark { name: "attiny1614/spi", prepare: attiny1614::polled },
    Benchmark { name: "ch32v003/spi", prepare: ch32v003::polled },
    Benchmark { name: "stm8s103/spi", prepare: stm8s103::polled },
    Benchmark { name: "msp430g2553/spi", prepare: msp430g2553::polled },
];

/// The chip's pins on the flash's.
#[derive(Clone, Copy)]
struct Pins {
    cs: &'static str,
    clk: &'static str,
    di: &'static str,
    r#do: &'static str,
}

/// `mcu`, with its program, on a board with the flash, run to the program's
/// end.
fn read<C: Core + 'static>(mut mcu: Standalone<C>, pins: Pins, buffer: Buffer) -> Run {
    let image = image();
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
    read_run(mcu, buffer, image)
}
