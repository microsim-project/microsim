//! An output of a peripheral to the pads: a net inside the chip.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId};

/// A driver on a net inside the chip, and what it was last asked to do.
pub(crate) struct Line {
    driver: DriverId,
    driven: Drive,
}

impl Line {
    pub(crate) fn new(driver: DriverId) -> Line {
        Line { driver, driven: Drive::HighZ }
    }

    pub(crate) fn set<R>(&mut self, drive: Drive, cx: &Cx<R>) {
        if drive != self.driven {
            self.driven = drive;
            cx.drive(self.driver, drive);
        }
    }
}

pub(crate) fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}
