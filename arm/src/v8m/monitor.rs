//! A chip's global exclusive monitor, for the exclusive accesses that an
//! ARMv8-M core makes outside itself: DDI 0553B.z section B9.3.
//!
//! An access goes there if the MPU has its memory shareable, or with
//! ACTLR.EXTEXCLALL set (100230 0004-00 section B2.2). The core's own monitor
//! comes before it: a store that fails there does not leave the core.

use std::ops::RangeInclusive;

use microsim_core::peripheral::{Rights, Size};

/// Describes the global exclusive monitor of a chip.
///
/// What it does is that of the RP2350's (RP2350 datasheet f6dffdf503a8, section
/// 2.1.6). In a chip, a write of its other core or of another bus master ends
/// the reservation of the granule it is in, and sends the core that loses it an
/// event (sections 3.3 and 2.1.6.1). The ends by the core itself send none:
/// DDI 0553B.z section B9.3.1 has them do so too, but the datasheet names only
/// the others. No test on hardware settles it yet.
///
/// Of accesses by both cores in the same cycle, the first core's comes first,
/// whatever it is. The chip puts writes before loads, and plain writes before
/// exclusive ones (section 2.1.6.1). So an exclusive store may succeed that the
/// chip would have shot down, just before a plain store to its granule, and one
/// may fail whose load the chip would have put after the other core's write.
#[derive(Clone, Copy, Debug)]
pub struct GlobalMonitor {
    /// The first and the last address at which the chip supports exclusive
    /// accesses. Elsewhere a store goes ahead, and reports that it failed.
    pub first: u32,
    pub last: u32,
    /// The bytes that a load reserves around it, a power of two.
    pub granule: u32,
}

/// What a load reserved: a store succeeds to the same granule, of the same size
/// and "from the same security and privilege state".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Reservation {
    granule: u32,
    size: Size,
    rights: Rights,
}

/// What the monitor makes of an exclusive store.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stored {
    Succeeds,
    /// It is not done, and reports that it failed.
    ShotDown,
    /// It is done, and reports that it failed.
    Unsupported,
}

impl Reservation {
    /// The addresses that `monitor` has reserved.
    pub(super) fn addresses(&self, monitor: &GlobalMonitor) -> RangeInclusive<u32> {
        self.granule..=self.granule + (monitor.granule - 1)
    }
}

impl GlobalMonitor {
    fn range(&self) -> RangeInclusive<u32> {
        self.first..=self.last
    }

    /// What an exclusive access at `addr` reserves, or has to have reserved.
    pub(super) fn reservation(&self, addr: u32, size: Size, rights: Rights) -> Option<Reservation> {
        let granule = addr & !(self.granule - 1);
        self.range().contains(&addr).then_some(Reservation { granule, size, rights })
    }

    /// An exclusive store that needs the reservation `needs`, while the core
    /// has `held`. It ends whatever reservation the core has.
    pub(super) fn store(needs: Option<Reservation>, held: &mut Option<Reservation>) -> Stored {
        let held = held.take();
        match needs {
            None => Stored::Unsupported,
            Some(_) if needs == held => Stored::Succeeds,
            Some(_) => Stored::ShotDown,
        }
    }
}
