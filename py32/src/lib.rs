//! Puya PY32 microcontrollers for Microsim.
//!
//! A chip is built as `microsim-stm32` builds its own, from the
//! [`Description`] of one of its parts. Puya's chips share some of their
//! peripherals with the STM32, so a kind of peripheral has its model from there
//! where that fits, and from here where it does not. RCC, PWR, the flash, the
//! ports, SYSCFG, EXTI, the DMA, the timers, the LPTIM, the RTC, the USARTs,
//! the SPIs, the I2C, the ADC, the comparators, the CRC, the LED controller,
//! the watchdogs and DBG have models. A peripheral without one is still on the
//! bus, and touching it stops the run with a fault naming the register.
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
//! other bits in some of its peripherals. [`py32l020`] has the PY32L020's,
//! which differs from that one in its clocks, its ADC and its packages.
//!
//! [`py32f031`] has the PY32F031's, of the PY32F030's size but with the clocks
//! of the PY32F040, and a unit for sines, arctangents and square roots. Every
//! peripheral has a model.
//!
//! [`py32f021`] has the PY32F021's, which is a PY32F031 in 28 pins without the
//! LCD controller, the LSE, the second I2C and the third USART.
//!
//! [`py32f032`] has the PY32F032's, of the same size and speed again, but with
//! registers of its own. RCC, PWR, the flash, the ports, the CRC, the watchdogs
//! and the RTC have models.
//!
//! [`py32l090`] has the PY32L090's, with two banks of flash, low-power modes of
//! their own and registers that are mostly like the PY32F032's. RCC, PWR,
//! SYSCFG, DBG, the flash, the ports, EXTI, the DMA, the CRC, the RTC, TAMP,
//! the timers, with the PWM timer and the LPTIMs, the watchdogs, the USARTs,
//! the UARTs, the LPUARTs, the SPIs, the I2Cs, the ADC, the DAC, VREFBUF, the
//! operational amplifier and the comparators have models.
//!
//! [`py32f040`] has the PY32F040's, a larger chip. Of its peripherals, RCC,
//! PWR, SYSCFG, DBG, the flash, the ports, EXTI, the DMA, the CRC, the
//! watchdogs, the RTC, the timers, the LPTIM, the USARTs, the SPIs, the I2Cs,
//! the ADC, the comparators, the operational amplifiers, the divider and the
//! LCD controller have models.
//!
//! [`py32f040_e`] has the PY32F040-E's, which has the PY32F040's peripherals
//! with other references for the ADC and the comparators, and a TIM2 of 32
//! bits.
//!
//! [`py32f071`] and [`py32f072`] have those chips', which are the PY32F040 with
//! more peripherals: a third comparator and operational amplifier, a DAC and a
//! USB device, and the PY32F072 a CAN controller. The PY32F040's CTC, which its
//! manual does not describe, has no model.
//!
//! [`py32f071_e`] and [`py32f072_e`] are to these what the PY32F040-E is to the
//! PY32F040.
//!
//! Sources: the PY32F030 Reference Manual V1.6, the PY32F030 Datasheet V1.8,
//! the PY32F003 Reference Manual V1.5, the PY32F003 Datasheet V1.9, the
//! PY32F002A Reference Manual V1.4, the PY32F002A Datasheet V0.2, the PY32F002B
//! Reference Manual V1.0, the PY32F002B Datasheet V1.8, the PY32F002B-C
//! Reference Manual V1.0, the PY32F002B-C Datasheet V1.1, the PY32F040
//! Reference Manual V0.2, the PY32F040 Datasheet V1.1, the PY32F040-E Reference
//! Manual V0.2, the PY32F040-E Datasheet V1.2, the PY32F07X Reference Manual
//! V0.2, the PY32F071 Datasheet V0.8, the PY32F072 Datasheet V1.3, the
//! PY32F07X-E Reference Manual V0.2, the PY32F071-E Datasheet V1.4 and the
//! PY32F072-E Datasheet V1.2, the PY32F031 Reference Manual V0.6 and the
//! PY32F031 Datasheet V1.1, the PY32F032 Reference Manual (Chinese) V0.3 and
//! the PY32F032 Datasheet V0.11, the PY32L020 Reference Manual V1.3 and the
//! PY32L020 Datasheet V2.0, the PY32F021 Reference Manual (Chinese) V0.5 and
//! the PY32F021 Datasheet (Chinese) V0.5, the PY32L090 Reference Manual
//! (Chinese) V0.2 and the PY32L090 Datasheet V1.4, with the PY32T090 Reference
//! Manual V0.3 for what the former leaves out.
//! The models cite the PY32F030's where they do not name another.

use microsim_desc::Chip;

mod adc;
pub mod blueprint;
mod can;
mod comp;
mod cordic;
mod crc;
mod ctc;
mod dac;
mod dbg;
mod div;
mod dma;
mod exti;
mod f0;
mod f002a;
mod f002b;
mod f002b_c;
mod flash;
mod gpio;
mod i2c;
mod iwdg;
mod kernel;
mod lcd;
mod led;
mod limits;
mod lptim;
mod lpuart;
mod opa;
mod pwm;
mod pwr;
pub mod py32f002a;
pub mod py32f002b;
pub mod py32f002b_c;
pub mod py32f003;
pub mod py32f021;
pub mod py32f030;
pub mod py32f031;
pub mod py32f032;
pub mod py32f040;
pub mod py32f040_e;
pub mod py32f071;
pub mod py32f071_e;
pub mod py32f072;
pub mod py32f072_e;
pub mod py32l020;
pub mod py32l090;
mod rcc;
mod rtc;
mod spi;
mod syscfg;
mod tamp;
#[cfg(test)]
mod testing;
mod timer;
mod uart;
mod usart;
mod usb;
mod vrefbuf;
mod wwdg;

pub use microsim_stm32::{Config, Description, Error, Mcu, Param, Standalone, Stop};

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[
    f0::py32f002a,
    f0::py32f002b,
    f0::py32f002b_c,
    f0::py32f003,
    f0::py32f021,
    f0::py32f030,
    f0::py32f031,
    f0::py32f032,
    f0::py32f040,
    f0::py32f040_e,
    f0::py32f071,
    f0::py32f071_e,
    f0::py32f072,
    f0::py32f072_e,
    f0::py32l020,
    f0::py32l090,
];
