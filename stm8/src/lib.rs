//! STM8 support for Microsim: the STM8 CPU core, a bare machine with only
//! flash and RAM for running programs without a chip around it, and the
//! STM8S chips, built from their descriptions.
//!
//! The core follows the STM8 CPU programming manual, PM0044 rev 3, and the
//! STM8S reference manual, RM0016 rev 14, where that says more. See [`cpu`]
//! for what it does and what it leaves to the chip.
//!
//! A chip is built from a [`Description`] of one of its parts: its
//! memories, its core's configuration, and its peripherals. A peripheral
//! without a model is still on the bus, and touching it stops the run with a
//! fault naming the register. See [`chip`] for how a chip behaves. Each chip
//! has a module, such as [`stm8s103`], with its parts:
//!
//! ```
//! use microsim_stm8::stm8s103::*;
//!
//! let mcu = Standalone::new(device()).unwrap();
//! assert_eq!(mcu.name(), "STM8S103F3P");
//! ```

mod adc;
mod awu;
pub mod bare;
mod beep;
pub mod blueprint;
mod cfg;
pub mod chip;
mod clk;
pub mod cpu;
mod decode;
mod description;
mod execute;
mod exti;
mod flash;
mod gate;
mod gpio;
mod halt;
mod hsi;
mod i2c;
mod itc;
mod iwdg;
mod lsi;
mod remap;
mod reset;
mod rst;
mod shared;
mod spi;
mod stm8s;
pub mod stm8s003;
pub mod stm8s103;
pub mod stm8s105;
pub mod stm8s207;
mod tim2;
mod tim4;
mod uart;
mod unmodelled;
mod wwdg;

#[cfg(test)]
mod output_tests;
#[cfg(test)]
mod pull_tests;
#[cfg(test)]
mod tests;

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<microsim_desc::Chip, microsim_desc::Error>] =
    &[stm8s::stm8s103, stm8s::stm8s003, stm8s::stm8s105, stm8s::stm8s207];

pub use cpu::{Access, Config, Cpu, Registers, Requests, Sleep, Step, flag};
pub use description::{Description, Error};
use microsim_core::ComponentFault;

/// The memory and peripherals around the core.
///
/// The STM8 has a Harvard architecture: the program bus fetches
/// instructions, and the data bus reads and writes data. Both reach the
/// same address space of 16 Mbyte. PM0044 rev 3, section 4.3.
///
/// The bus answers a data access at once when it can, as plain memory
/// such as flash or RAM does. When something outside the core has to
/// perform it, such as a peripheral, the bus answers with [`Answer::Io`]
/// instead. The instruction then waits, and whoever runs the core performs
/// the access and hands it the result with [`Cpu::resume`]. Fetches never
/// wait.
pub trait Bus {
    /// Read a byte of an instruction at `addr`, a 24-bit address.
    fn fetch(&mut self, addr: u32) -> Result<u8, ComponentFault>;

    /// Read a byte of data at `addr`, a 24-bit address.
    fn read(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault>;

    /// Read a byte of data at `addr` that the instruction does not use, as
    /// CLR does. The same as [`Bus::read`], unless the bus overrides it:
    /// one that reports reads of memory nothing has written has no reason
    /// to report this one.
    fn read_unused(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault> {
        self.read(addr)
    }

    /// Write a byte of data to `addr`, a 24-bit address.
    fn write(&mut self, addr: u32, value: u8) -> Result<Answer<()>, ComponentFault>;
}

/// How a [`Bus`] answers a data access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T> {
    /// Done, with this result.
    Now(T),
    /// Not done: whoever runs the core does it, and hands the core the
    /// result with [`Cpu::resume`]. Nothing has happened yet.
    Io,
}
