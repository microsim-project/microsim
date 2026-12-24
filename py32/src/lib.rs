//! Puya PY32 microcontrollers for Microsim.
//!
//! A chip is built as `microsim-stm32` builds its own, from a
//! [`Description`] in a [`Family`] that this crate defines, in [`f0`].
//! Puya's chips share some of their peripherals with the STM32, so a kind of
//! peripheral has its model from there where that fits, and from here where it
//! does not. A peripheral whose kind has no model is still on the bus, and
//! touching it stops the run with a fault naming the register. The kinds with
//! models are those of [`rcc`], [`pwr`], [`flash`], [`gpio`], [`syscfg`],
//! [`exti`], [`dma`], [`timer`], [`lptim`], [`rtc`], [`usart`], [`spi`],
//! [`i2c`], [`adc`], [`comp`], [`crc`], [`led`], [`iwdg`], [`wwdg`] and
//! [`mod@dbg`].
//!
//! [`py32f030`] has the PY32F030's parts and what it takes to use one:
//!
//! ```
//! use microsim_py32::py32f030::*;
//!
//! let mcu = Standalone::new(Config::new(device())).unwrap();
//! assert!(mcu.pad("PA5").is_ok());
//! ```
//!
//! [`py32f003`] and [`py32f002a`] have those chips', which have a part of the
//! PY32F030's peripherals and clocks. What a chip's own documents leave out is
//! a fault there, even if it is on the die.
//!
//! [`py32f002b`] has the PY32F002B's, which is another die, and
//! [`py32f002b_c`] those of its wafer version C, which has a faster clock and
//! other bits in some of its peripherals.
//!
//! [`py32f040`] has the PY32F040's, a larger chip. Of its peripherals, RCC,
//! PWR, SYSCFG, DBG, the flash, the ports, EXTI, the DMA, the CRC, the
//! watchdogs, the RTC, the timers, the LPTIM, the USARTs, the SPIs, the I2Cs,
//! the ADC, the comparators, the operational amplifiers, the divider and the
//! LCD controller have models.
//!
//! Sources: the PY32F030 Reference Manual V1.6, the PY32F030 Datasheet V1.8,
//! the PY32F003 Reference Manual V1.5, the PY32F003 Datasheet V1.9, the
//! PY32F002A Reference Manual V1.4, the PY32F002A Datasheet V0.2, the PY32F002B
//! Reference Manual V1.0, the PY32F002B Datasheet V1.8, the PY32F002B-C
//! Reference Manual V1.0, the PY32F002B-C Datasheet V1.1, the PY32F040
//! Reference Manual V0.2 and the PY32F040 Datasheet V1.1. The models cite the
//! PY32F030's where they do not name another.

use microsim_desc::Chip;

pub mod adc;
pub mod blueprint;
pub mod comp;
pub mod crc;
pub mod dbg;
pub mod div;
pub mod dma;
pub mod exti;
pub mod f0;
pub mod f002a;
pub mod f002b;
pub mod f002b_c;
pub mod flash;
pub mod gpio;
pub mod i2c;
pub mod iwdg;
mod kernel;
pub mod lcd;
pub mod led;
mod limits;
pub mod lptim;
pub mod opa;
pub mod pwr;
pub mod py32f002a;
pub mod py32f002b;
pub mod py32f002b_c;
pub mod py32f003;
pub mod py32f030;
pub mod py32f040;
pub mod rcc;
pub mod rtc;
pub mod spi;
pub mod syscfg;
#[cfg(test)]
mod testing;
pub mod timer;
pub mod usart;
pub mod wwdg;

pub use microsim_stm32::{Config, Description, Error, Family, Mcu, Param, Standalone, Stop};

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<Chip, Error>] =
    &[f0::py32f002a, f0::py32f002b, f0::py32f002b_c, f0::py32f003, f0::py32f030, f0::py32f040];
