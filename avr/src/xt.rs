//! The AVRxt core, of the tinyAVR 0-, 1- and 2-series, the megaAVR 0-series
//! and the AVR Dx, and what is around it.
//!
//! It runs the instructions of the classic core with other timing, has one
//! data space that the registers r0 to r31 are not in, and leaves interrupt
//! levels to an interrupt controller. The peripherals of these chips have
//! nothing in common with those of the classic ones either, so they are built
//! apart from them.

mod ac;
mod adc;
mod adc12;
pub mod bare;
pub(crate) mod blueprint;
mod bod;
mod ccl;
pub mod chip;
mod clkctrl;
pub mod cpu;
mod cpuint;
mod crcscan;
mod dac;
pub(crate) mod description;
mod divider;
mod errata;
mod events;
mod evsys;
mod fuses;
mod identity;
mod memory;
mod nvmctrl;
mod pins;
mod port;
mod rstctrl;
mod rtc;
mod sensor;
mod slpctrl;
mod spi;
mod storage;
mod tca;
mod tcb;
mod tcd;
mod temp;
#[cfg(test)]
pub(crate) mod testing;
mod twi;
mod ulp;
mod unmodelled;
mod usart;
mod vref;
mod wdt;

pub use cpu::{Access, Answer, Bus, Config, Cpu, Protection, Step};
pub use description::Description;
