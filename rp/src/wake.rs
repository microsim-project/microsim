//! The waits of a peripheral that is polled and has no `async` function, as the
//! cycle it waits for moves with the clocks.

use std::task::Waker;

use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};

/// Has the chip poll a peripheral at a cycle, and at a change of the clock
/// before that.
#[derive(Default)]
pub(crate) struct Wake {
    /// The cycle that the chip is to poll the peripheral at.
    cycle: Option<u64>,
    /// How often the clock had changed when the peripheral last asked for a
    /// poll at its next change.
    changes: Option<usize>,
    waker: Option<Waker>,
}

impl Wake {
    pub(crate) fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// The waker, for waits of the peripheral's own.
    pub(crate) fn waker(&self) -> Option<&Waker> {
        self.waker.as_ref()
    }

    /// A reset of the chip has forgotten the waits.
    pub(crate) fn chip_reset(&mut self) {
        (self.cycle, self.changes) = (None, None);
    }

    /// Have the chip poll the peripheral at the cycle `at`, and no longer at
    /// one that was set before.
    pub(crate) fn set(&mut self, at: Option<u64>, cx: &mut BusCx) {
        let Some(waker) = &self.waker else { return };
        // The edges after a change of the system clock fall at other times.
        let changes = cx.clock.changes();
        if at.is_some() && self.changes != Some(changes) {
            cx.wait(WaitRequest::Wait(1, WaitFor::Clock, waker.clone()));
            self.changes = Some(changes);
        }
        // A wait whose cycle has come is over.
        let waits = self.cycle.filter(|&cycle| cycle > cx.cycle);
        if at == waits {
            return;
        }
        if let Some(cycle) = waits {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
        }
        if let Some(cycle) = at {
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
        self.cycle = at;
    }
}
