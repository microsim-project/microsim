//! The reset logic, which has no registers: POWER's RESETREAS says what it did.
//!
//! 4413_417 v1.11 section 5.3.6. The core asks for a soft reset through
//! AIRCR.SYSRESETREQ. How long the chip stays in reset the document does not
//! say, so it leaves it at the next cycle. After power-on it runs at once,
//! while the chip takes a millisecond or more (tPOR, section 5.3.8.3).
//!
//! A lockup of the core stops the run with a fault, where the chip resets
//! itself.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};

#[derive(Clone)]
pub(crate) struct Logic;

impl MemoryMapped for Logic {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }
}

impl Registers for Logic {
    fn reset_requested(&mut self, bus: &mut BusCx) -> bool {
        bus.hold_in_reset(Reset::Software);
        true
    }
}

pub(crate) fn new() -> Async<Logic> {
    Async::new(Logic, run)
}

/// Let the chip out of a reset that holds it. A reset starts this again.
async fn run(cx: Cx<Logic>) {
    if cx.running_since().is_none() {
        cx.clocks(1).await;
        cx.access(|_, bus| bus.reset_release());
    }
}
