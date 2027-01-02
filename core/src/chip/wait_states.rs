//! Memory that answers after wait states, and what that costs the core.
//!
//! A chip describes how its flash answers with a [`WaitStates`], and gives it
//! to [`Layout::wait_states`](super::layout::Layout::wait_states). An ARMv7-M core
//! then models its own fetches from that memory too, which run ahead of the
//! instructions. Of other memories, and on other cores, an access takes the
//! cycles that the core's manual gives.

/// When a memory with wait states, prefetching or caches answers.
///
/// Cycles count from power-on, and may be negative in the first instructions,
/// whose fetches the core puts before them. The cycles asked for do not go
/// back, but for a fetch that follows a data read in the same cycle.
pub trait WaitStates: Send {
    /// Take `control`, the value of the register that sets the wait states,
    /// from now on. See [`MemoryRequest::WaitStates`].
    ///
    /// [`MemoryRequest::WaitStates`]: crate::peripheral::MemoryRequest::WaitStates
    fn control(&mut self, control: u32);

    /// The core asks for the instruction word at `addr` in cycle `at`: the
    /// cycle in which it has it, `at + 1` or later. If the memory has to be
    /// read for it, that does not start before `earliest`, unless it
    /// [keeps the address](WaitStates::keeps_address).
    fn fetch(&mut self, addr: u32, at: i64, earliest: i64) -> i64;

    /// The core reads data at `addr` in cycle `at`.
    fn read(&mut self, addr: u32, at: i64) -> DataRead;

    /// Whether the memory takes the address of a fetch as it reads for the one
    /// before, so that the core cannot take it back for a branch. If not, the
    /// core does not fetch the target of a conditional branch before that
    /// executes.
    fn keeps_address(&self) -> bool {
        false
    }

    /// Whether the memory would have to be read for an instruction at `addr`.
    fn misses(&self, addr: u32) -> bool;
}

/// How a read of data went: see [`WaitStates::read`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataRead {
    /// The cycle in which the core has the data, the one after it asked or
    /// later.
    pub arrives: i64,
    /// The cycles by which the read held back the last fetch, which had not
    /// started.
    pub delays_fetch: i64,
}
