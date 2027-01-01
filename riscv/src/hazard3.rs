//! The Hazard3 core as the RP2350 has it, a microcontroller around it in
//! [`mcu`], and a bare machine with only flash and RAM for running programs
//! without a chip around them.
//!
//! The core runs RV32IMAC with Zba, Zbb, Zbs, Zbkb, Zcb, Zcmp, Xh3bextm and
//! Xh3power so far. See [`cpu`] for what it does with the rest.

pub mod bare;
mod bitmanip;
mod compressed;
pub mod cpu;
mod csr;
mod frontend;
mod irq;
pub mod mcu;
#[cfg(test)]
mod mcu_tests;
mod monitor;
mod pmp;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_core_tests;

pub use cpu::{Config, Cpu};
use microsim_core::ComponentFault;

use crate::Size;
pub use crate::{Answer, Cycles, Progress};

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the
/// core checks alignment before it asks the bus.
///
/// The bus answers a data access at once when it can, as plain memory
/// such as flash or RAM does. When something outside the core has to
/// perform it, such as a peripheral, the bus answers with an
/// [`Answer::Io`] instead. The instruction then waits, and whoever runs
/// the core performs the access and hands it the result with
/// [`Cpu::resume`].
///
/// A fetch can wait too, such as one of code in an external flash. The core
/// fetches ahead, and asks for a word that has to wait only once it needs an
/// instruction from it. It then has [`Cpu::resume`] wait for the whole word.
///
/// An access to an address where nothing answers fails with
/// [`ComponentFault::BadDataAddress`], and a fetch there with
/// [`ComponentFault::BadProgramAddress`]. One that a peripheral answers with an
/// error of the bus fails with a [`ComponentFault::Peripheral`] that holds a
/// `PeripheralFault::BadDataAddress`. The core takes them as bus errors, which
/// raise access fault exceptions. Any other fault stops the run, a fetch's once
/// the instruction would execute.
///
/// The bus also has the global exclusive monitor, which LR.W, SC.W and the
/// AMOs use. The core asks it about each exclusive access and then makes
/// the access as an ordinary read or write. An AMO waits only
/// for its read, and only where the monitor grants no reservation. Where it
/// grants one, the bus answers at once, or the run stops.
pub trait Bus {
    /// An access the bus leaves to whoever runs the core.
    type Io;

    /// Read one halfword of an instruction.
    ///
    /// An [`Answer::Io`] is the read of the word of 32 bits that has the
    /// halfword, as Hazard3 fetches words. It may come for a fetch that the
    /// core then never waits for.
    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault>;

    /// Read data, zero-extended to 32 bits.
    ///
    /// `cycle` says in which cycle of the instruction the access goes out,
    /// counting from zero.
    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault>;

    /// Write the low `size` bytes of `value`.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault>;

    /// What an exclusive access in cycle `cycle` of the instruction has to wait
    /// for first, if anything, such as another core that acts before it. Any
    /// answer then ends the wait.
    ///
    /// The core asks before [`Bus::reserve`] and [`Bus::exclusive_write`],
    /// which do not wait.
    fn turn_wait(&mut self, _cycle: Cycles) -> Option<Self::Io> {
        None
    }

    /// Reserve the word at `addr` for an exclusive read, and say whether
    /// the global monitor granted the reservation.
    ///
    /// The core asks just before the read. Where the bus has no exclusive
    /// support, the monitor grants none, and the read goes ahead as an
    /// ordinary one, or as the first half of an AMO, which then fails.
    fn reserve(&mut self, addr: u32) -> bool;

    /// Ask the global monitor about an exclusive write of the word at
    /// `addr`, which ends this core's reservation.
    ///
    /// The core asks just before the write, and only while its own local
    /// monitor holds a reservation.
    fn exclusive_write(&mut self, addr: u32) -> Exclusive;
}

/// What the global monitor makes of an exclusive write.
///
/// RP2350 datasheet f6dffdf503a8, section 2.1.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exclusive {
    /// The reservation holds: the write goes ahead and succeeds.
    Succeeds,
    /// The reservation is lost: the monitor shoots the write down.
    ShotDown,
    /// The address has no exclusive support: the write goes ahead, but
    /// reports failure.
    Unsupported,
}
