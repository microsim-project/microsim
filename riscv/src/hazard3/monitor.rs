//! What the RP2350's global exclusive monitor tracks for a core.

use std::ops::RangeInclusive;

use super::Exclusive;

/// The size of a reservation granule, which an exclusive read reserves.
///
/// RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
const GRANULE: u32 = 16;

/// The reservation that the global exclusive monitor tracks for a core.
#[derive(Clone, Debug, Default)]
pub(super) struct Monitor {
    /// The start of the granule the core holds a reservation for, if any.
    reservation: Option<u32>,
}

impl Monitor {
    /// The addresses the core holds a reservation for.
    pub fn reserved(&self) -> Option<RangeInclusive<u32>> {
        self.reservation.map(|first| first..=first + (GRANULE - 1))
    }

    /// Another bus master has written to what the core reserved.
    pub fn lose(&mut self) {
        self.reservation = None;
    }

    /// An exclusive read at `addr`, where the memory has exclusive support if
    /// `supported`. Returns whether it reserved its granule.
    ///
    /// One without exclusive support reserves nothing, and ends the reservation
    /// the core held. RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
    pub fn reserve(&mut self, addr: u32, supported: bool) -> bool {
        self.reservation = supported.then_some(addr & !(GRANULE - 1));
        supported
    }

    /// An exclusive write at `addr`, where the memory has exclusive support if
    /// `supported`.
    ///
    /// It succeeds if the core reserved its granule, unless another
    /// has written there since. Without exclusive support it goes ahead but
    /// fails. Any exclusive write ends the reservation. The monitor ignores the
    /// core's ordinary writes, which do not end it. RP2350 datasheet
    /// f6dffdf503a8, sections 2.1.6.1 and 2.1.6.2.
    pub fn exclusive_write(&mut self, addr: u32, supported: bool) -> Exclusive {
        let reserved = self.reservation.take() == Some(addr & !(GRANULE - 1));
        match (supported, reserved) {
            (true, true) => Exclusive::Succeeds,
            (true, false) => Exclusive::ShotDown,
            (false, _) => Exclusive::Unsupported,
        }
    }
}
