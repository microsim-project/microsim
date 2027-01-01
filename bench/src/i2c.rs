//! I2Cs that read the 24LC256, an EEPROM.
//!
//! Every program sets the EEPROM's address to 0 and reads 1024 bytes after
//! a repeated START, into RAM, and ends in a loop. SCL is as fast as the
//! EEPROM's 400 kHz allow with the chip's divider, or 250 kHz on the nRF52840.

mod atmega328p;
mod ch32v003;
mod msp430g2553;
mod nrf52840;
mod rp2040;
mod stm32c031;
mod stm32f411;
mod stm8s103;

use microsim_core::chip::{Core, Standalone};
use microsim_core::sim::net::{Drive, Electrical};
use microsim_parts::memory::eeprom_24xx::{self, Size, Timing};

use crate::benchmark::{Benchmark, Run};
use crate::memory::{Buffer, image, read_run};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/i2c", prepare: stm32c031::polled },
    Benchmark { name: "stm32f411/i2c", prepare: stm32f411::polled },
    Benchmark { name: "rp2040/i2c", prepare: rp2040::polled },
    Benchmark { name: "nrf52840/twi", prepare: nrf52840::twi },
    Benchmark { name: "nrf52840/twim", prepare: nrf52840::twim },
    Benchmark { name: "atmega328p/twi", prepare: atmega328p::polled },
    Benchmark { name: "ch32v003/i2c", prepare: ch32v003::polled },
    Benchmark { name: "stm8s103/i2c", prepare: stm8s103::polled },
    Benchmark { name: "msp430g2553/i2c", prepare: msp430g2553::polled },
];

/// The chip's pins on the EEPROM's.
#[derive(Clone, Copy)]
struct Pins {
    scl: &'static str,
    sda: &'static str,
}

/// `mcu`, with its program, on a board with the EEPROM, run to the program's
/// end.
fn read<C: Core + 'static>(mut mcu: Standalone<C>, pins: Pins, buffer: Buffer) -> Run {
    let image = image();
    let size = Size::Kbit256;
    let mut memory = image.clone();
    memory.resize(size.bytes(), 0xFF);

    let [scl, sda] = [pins.scl, pins.sda].map(|pin| mcu.pad(pin).unwrap());
    let mut board = mcu.sim.component_build("U2", Some("24LC256")).on(mcu.rails);
    let [a0, a1, a2, wp] = ["A0", "A1", "A2", "WP"].map(|name| board.net_add(name));
    for (net, drive) in [a0, a1, a2, wp]
        .map(|net| (net, Drive::Low))
        .into_iter()
        .chain([scl, sda].map(|net| (net, Drive::PullUp)))
    {
        let driver = board.driver_add(net, Electrical::PLACEHOLDER);
        board.drive(driver, drive);
    }
    let pins = eeprom_24xx::Pins { a0, a1, a2, scl, sda, wp };
    eeprom_24xx::add(&mut board, pins, size, Timing::VCC_2V5, memory);
    read_run(mcu, buffer, image)
}
