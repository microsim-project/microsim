//! ADCs that convert a voltage, a quarter of the supply.
//!
//! Every program sets its ADC up, clears a word, and waits for the word to
//! change, with which the measurement starts. It then puts [`LENGTH`] results
//! into RAM, and ends in a loop. With a DMA the core sleeps meanwhile. The
//! others start each conversion and poll for its end, so most of their cost is
//! the core's.
//!
//! There are no idle cases, as an ADC that does not convert does nothing.

mod atmega328p;
mod ch32v003;
mod msp430g2553;
mod nrf52840;
mod py32;
mod rp2040;
mod stm32f411;
mod stm32u545;
mod stm8s103;

use microsim_core::chip::{Core, Standalone};
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32f411/adc", prepare: stm32f411::polled },
    Benchmark { name: "stm32f411/adc-dma", prepare: stm32f411::dma },
    Benchmark { name: "stm32u545/adc1", prepare: stm32u545::adc1 },
    Benchmark { name: "stm32u545/adc4", prepare: stm32u545::adc4 },
    Benchmark { name: "py32f030/adc", prepare: py32::py32f030 },
    Benchmark { name: "py32f072/adc", prepare: py32::py32f072 },
    Benchmark { name: "rp2040/adc", prepare: rp2040::polled },
    Benchmark { name: "rp2040/adc-dma", prepare: rp2040::dma },
    Benchmark { name: "nrf52840/saadc", prepare: nrf52840::saadc },
    Benchmark { name: "atmega328p/adc", prepare: atmega328p::polled },
    Benchmark { name: "ch32v003/adc", prepare: ch32v003::polled },
    Benchmark { name: "stm8s103/adc", prepare: stm8s103::polled },
    Benchmark { name: "msp430g2553/adc10", prepare: msp430g2553::polled },
];

/// The conversions, of which the programs have the number too.
const LENGTH: usize = 1024;

/// When every program waits for its word.
const SET_UP: Time = Time::from_ms(5);

/// Where a program has its word and puts its results, of two bytes each with
/// the lower one first. A buffer with room for fewer than [`LENGTH`] is filled
/// again from its start.
#[derive(Clone, Copy)]
struct Memory {
    word: u32,
    buffer: u32,
    results: u32,
}

/// That of the ARM chips.
const SRAM: Memory = Memory { word: 0x2000_03FC, buffer: 0x2000_0400, results: LENGTH as u32 };

/// Runs `mcu` to its program's end, with a quarter of its supply on `pin`,
/// which its ADC gives as `code`.
fn convert<C: Core + 'static>(mut mcu: Standalone<C>, pin: &str, memory: Memory, code: u32) -> Run {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let supply = mcu.sim.voltage(rails.vcc, rails.gnd).unwrap();
    mcu.sim.source_add(net, rails.gnd, supply / 4.0);
    assert_eq!(mcu.advance_to(SET_UP), Ok(Stop::Deadline));
    mcu.write(memory.word, Size::Byte, 1).unwrap();
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(500)), Ok(Stop::Halted));
        for address in (memory.buffer..).step_by(2).take(memory.results as usize) {
            let [low, high] = [0, 1].map(|n| mcu.read(address + n, Size::Byte).unwrap());
            assert_eq!(high << 8 | low, code, "the result at {address:#x}");
        }
        assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
        Work::samples(LENGTH as u64)
    })
}
