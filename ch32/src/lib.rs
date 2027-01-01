//! WCH's CH32V microcontrollers for Microsim.
//!
//! A chip is built as `microsim-stm32` builds its own, from the [`Description`]
//! of one of its parts, but around a QingKe core of `microsim-riscv`. RCC, the
//! GPIO ports, AFIO, EXTI, the DMA, TIM1, TIM2, USART1, SPI1, I2C1, ADC1, the
//! IWDG, the WWDG, PWR, EXTEN, the debug module's data registers, the flash
//! interface, SysTick and the PFIC have models. What a model lacks stops
//! the run with a fault naming the register.
//!
//! [`ch32v003`] has the CH32V003's parts and what it takes to use one:
//!
//! ```
//! use microsim_ch32::ch32v003::*;
//!
//! let mcu = Standalone::new(Config::new(device())).unwrap();
//! assert!(mcu.pad("PD6").is_ok());
//! ```
//!
//! Sources: the CH32V003 Reference Manual V1.9, the CH32V003 Datasheet V1.8 and
//! the QingKeV2 Debug Manual V1.0.

use microsim_desc::Chip;

mod adc;
mod afio;
pub mod blueprint;
pub mod ch32v003;
mod config;
mod dm;
mod dma;
mod exten;
mod exti;
mod flash;
mod gpio;
mod i2c;
mod iwdg;
mod pwr;
mod rcc;
mod spi;
#[cfg(test)]
mod testing;
mod timer;
mod usart;
mod v003;
mod wwdg;

pub use config::Config;
pub use microsim_riscv::qingke::{Mcu, Standalone};
pub use microsim_stm32::{Description, Error, Param, Stop};

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[v003::ch32v003];
