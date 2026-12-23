//! MSP430 support for Microsim: the MSP430 CPU core, a bare machine with only
//! flash and RAM for running programs without a chip around it, and the chips
//! built from their descriptions, such as the [`msp430g2553`].
//!
//! The core follows the MSP430F2xx, MSP430G2xx family user's guide,
//! SLAU144K. See [`cpu`] for what it does and what it leaves to the chip.

pub mod adc10;
mod alu;
pub mod bare;
pub mod bcs;
pub mod blueprint;
pub mod chip;
pub mod comp_a;
pub mod cpu;
pub mod cpux;
mod decode;
mod execute;
pub mod flash;
pub mod fr2xx;
pub mod i2c;
mod journal;
pub mod msp430fr2433;
pub mod msp430g2553;
mod pins;
pub mod port;
pub mod reset;
pub mod sfr;
pub mod spi;
pub mod timer_a;
pub mod tlv;
pub mod uart;
mod unmodelled;
pub mod usci_a;
pub mod usci_b;
pub mod wdt;
pub mod x2xx;

#[cfg(test)]
mod pull_tests;
#[cfg(test)]
mod tests;

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<microsim_desc::Chip, microsim_desc::Error>] =
    &[x2xx::msp430g2553, fr2xx::msp430fr2433];

pub use cpu::{Access, Cpu, Registers, Requests, Step, flag};
pub use decode::Width;
use microsim_core::ComponentFault;

/// The memory and peripherals around the core.
///
/// The MSP430 has one address space for code and data, SLAU144K section
/// 1.4. The core fetches instructions a word at a time, always at an even
/// address, and reads and writes data as bytes or words. A word access is
/// at an even address too, and its low byte is at that address. Addresses
/// are 32 bits wide, so that the extended CPUX can use the same bus.
///
/// The bus answers a data access at once when it can, as plain memory does.
/// When something outside the core has to perform it, such as a peripheral,
/// the bus answers with [`Answer::Io`] instead. The instruction then waits,
/// and whoever runs the core performs the access and hands it the result
/// with [`Cpu::resume`]. Fetches never wait.
pub trait Bus {
    /// Read the word of an instruction at `addr`, or `None` where the chip
    /// has nothing to fetch from, which causes a PUC.
    fn fetch(&mut self, addr: u32) -> Result<Option<u16>, ComponentFault>;

    /// Read a byte or a word of data at `addr`.
    fn read(&mut self, addr: u32, width: Width) -> Result<Answer<u16>, ComponentFault>;

    /// Write a byte or a word of data to `addr`.
    fn write(&mut self, addr: u32, width: Width, value: u16) -> Result<Answer<()>, ComponentFault>;

    /// The word at `addr` as memory holds it, without an access, where the
    /// bus can tell: for a core that checks what follows an instruction.
    fn peek(&self, _addr: u32) -> Option<u16> {
        None
    }

    /// A read of a word at `addr` that the core makes without using what it
    /// reads, as an erratum's: it has the effects of a read, as setting a
    /// flag, where the bus models them, and none where it does not.
    fn stray_read(&mut self, _addr: u32) -> Result<(), ComponentFault> {
        Ok(())
    }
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
