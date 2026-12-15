//! ARM Cortex-M0+ support for Microsim: the CPU core (ARMv6-M, Thumb
//! instruction set), and a bare machine with only flash and RAM for
//! running programs without a chip around them.
//!
//! The core includes its own registers at 0xE000_E000: the NVIC, SysTick
//! and the System Control Block, in [`scs`].

use microsim_core::Fault;
pub use microsim_core::peripheral::Size;

pub mod bare;
pub mod cpu;
pub mod mcu;
pub mod scs;

#[cfg(test)]
mod exception_tests;
#[cfg(test)]
mod mcu_tests;
#[cfg(test)]
mod tests;

pub use cpu::{Config, Cpu, Cycles};

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the
/// core checks alignment before it asks the bus.
///
/// The bus answers a data access at once when it can, as plain memory
/// such as flash or RAM does. When something outside the core has to
/// perform it, such as a peripheral, the bus answers with an
/// [`Answer::Io`] instead, and the core suspends the instruction at
/// [`Bus::perform`] until it is done. Fetches never suspend.
// The futures need not be `Send`: an instruction runs where it starts.
#[allow(async_fn_in_trait)]
pub trait Bus {
    /// A data access the bus leaves to [`Bus::perform`].
    type Io;

    /// Read one halfword of an instruction.
    fn fetch(&mut self, addr: u32) -> Result<u16, Fault>;

    /// Read data, zero-extended to 32 bits.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero.
    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, Fault>;

    /// Write the low `size` bytes of `value`.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, Fault>;

    /// Perform an access that [`Bus::read`] or [`Bus::write`] left. Returns
    /// the value read, or 0 for a write.
    async fn perform(&mut self, io: Self::Io) -> Result<u32, Fault>;
}

/// How a [`Bus`] answers a data access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T, Io> {
    /// Done, with this result.
    Now(T),
    /// Not done: [`Bus::perform`] does it. Nothing has happened yet, so
    /// the answer can be dropped and the access asked for again.
    Io(Io),
}

/// Run a future that never suspends, such as an instruction on a bus that
/// answers every access at once.
///
/// Panics if it suspends: nothing here could answer it.
///
/// It takes the future pinned where it was made: moving a future costs a
/// copy of all its state.
pub(crate) fn at_once<T>(future: std::pin::Pin<&mut impl std::future::Future<Output = T>>) -> T {
    use std::task::{Context, Poll, Waker};
    match future.poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(value) => value,
        Poll::Pending => panic!("an access suspended, with nothing to perform it"),
    }
}
