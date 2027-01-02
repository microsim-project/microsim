//! ARM Cortex-M support for Microsim: the ARMv6-M core of the Cortex-M0+,
//! the ARMv7-M core of the Cortex-M4 in [`v7m`], the ARMv8-M core of the
//! Cortex-M33 in [`v8m`], and a bare machine with only flash and RAM for
//! running programs without a chip around them.
//!
//! Each core includes its own registers at 0xE000_E000: the NVIC, SysTick
//! and the System Control Block, in [`scs`], [`v7m::scs`] and [`v8m::scs`].
//!
//! Each architecture needs its feature: `armv6m`, `armv7m` or `armv8m`. None is
//! on by default.

#![cfg_attr(
    not(all(feature = "armv6m", feature = "armv7m", feature = "armv8m")),
    allow(dead_code, reason = "the shared modules have what only some of the cores use")
)]

use std::ops::RangeInclusive;

use microsim_core::ComponentFault;
pub use microsim_core::chip::wait_states;
pub use microsim_core::peripheral::{Rights, Size};

mod alu;
pub mod bare;
#[cfg(feature = "armv6m")]
pub mod cpu;
pub mod deep_sleep;
#[cfg(any(feature = "armv7m", feature = "armv8m"))]
mod dwt;
#[cfg(any(feature = "armv7m", feature = "armv8m"))]
mod faults;
pub mod fp_flags;
pub mod mcu;
pub mod nvic;
#[cfg(feature = "armv6m")]
pub mod scs;
#[cfg(any(feature = "armv7m", feature = "armv8m"))]
mod softfloat;
mod step;
mod systick;
#[cfg(any(feature = "armv7m", feature = "armv8m"))]
mod thumb2;
#[cfg(feature = "armv7m")]
pub mod v7m;
#[cfg(feature = "armv8m")]
pub mod v8m;

#[cfg(all(test, feature = "armv6m"))]
mod exception_tests;
#[cfg(all(test, feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
mod mcu_tests;
#[cfg(all(test, feature = "armv6m"))]
mod tests;
#[cfg(all(test, feature = "armv6m", feature = "armv7m"))]
mod two_core_tests;

#[cfg(feature = "armv6m")]
pub use cpu::{Config, Cpu};
use wait_states::WaitStates;

/// CPU cycles taken by an instruction.
pub type Cycles = u32;

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the
/// core checks alignment before it asks the bus.
///
/// The bus answers an access at once when it can, as plain memory such
/// as flash or RAM does. When something outside the core has to perform
/// it, such as a peripheral, the bus answers with an [`Answer::Io`]
/// instead. The instruction then waits, and whoever runs the core
/// performs the access and hands it the result. That holds for fetches
/// too: code can be in a peripheral, such as a window onto an external
/// flash.
pub trait Bus {
    /// An access the bus leaves to whoever runs the core.
    type Io;

    /// Read one halfword of an instruction.
    ///
    /// A fetch that is left to whoever runs the core is a read of a
    /// halfword. If it ends with [`ComponentFault::BadDataAddress`] for its
    /// address, the core reports [`ComponentFault::BadProgramAddress`].
    ///
    /// `rights` gives those that the core makes the fetch with. A bus that has
    /// no use for them does not ask, as finding them takes time.
    fn fetch(
        &mut self,
        addr: u32,
        rights: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, Self::Io>, ComponentFault>;

    /// Read data, zero-extended to 32 bits.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero. `rights` is as for [`Bus::fetch`].
    fn read(
        &mut self,
        addr: u32,
        size: Size,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault>;

    /// Write the low `size` bytes of `value`.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault>;

    /// Have the chip's global exclusive monitor watch the addresses `range`,
    /// which the core has reserved, or none. For a bus on which others write
    /// too.
    fn reservation_set(&mut self, _range: Option<RangeInclusive<u32>>) {}

    /// Whether nothing else on the bus has written to what
    /// [`Bus::reservation_set`] last named.
    fn has_reservation(&self) -> bool {
        true
    }

    /// The memory with wait states, if the bus has one: see [`wait_states`].
    fn wait_states(&mut self) -> Option<&mut dyn WaitStates> {
        None
    }

    /// Whether `addr` is in that memory.
    fn has_wait_states(&self, _addr: u32) -> bool {
        false
    }

    /// Whether a load from `load` waits a cycle right after an instruction that
    /// stored to `store` in a single one. That is up to the chip's memories.
    /// Only an ARMv7-M core asks.
    fn store_delays_load(&self, _store: u32, _load: u32) -> bool {
        false
    }

    /// The instruction in progress makes `count` accesses, to words from `addr`
    /// up, which are writes or reads. A bus on which others are in the way
    /// wants to know before the first.
    fn run_note(&mut self, _addr: u32, _count: u32, _write: bool) {}

    /// The instruction that was just fetched starts `cycles` later, as it had
    /// to wait for its words.
    fn delay(&mut self, _cycles: Cycles) {}
}

/// The rights of an access by a core that does not tell its own.
fn all() -> Rights {
    Rights::ALL
}

/// How a [`Bus`] answers an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T, Io> {
    /// Done, with this result.
    Now(T),
    /// Not done: whoever runs the core does it. Nothing has happened yet,
    /// so the answer can be dropped and the access asked for again.
    Io(Io),
}
