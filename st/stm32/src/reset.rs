//! The reset logic of an STM32C0: the power-on reset.
//!
//! RM0490 rev 6 section 5.2.1: the chip stays in reset for the POR temporization
//! tRSTTEMPO after VDD crosses VPOR, "indifferently from the configuration
//! of the BOR Option bits" (figure 6). DS13867 rev 4 table 26 gives it as
//! 270 µs typical and 500 µs at most. A chip powers on when it is built,
//! at edge 0 of its clock. [`StartUp`] chooses the time, or lets the chip
//! run at once.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing
//! of its own: it works out from the time of power-on what is left to do.

use microsim_core::chip::StartUp;
use microsim_core::fault::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::Time;

/// tRSTTEMPO, typical, DS13867 rev 4 table 26.
pub const TYPICAL: Time = Time::from_us(270);

/// tRSTTEMPO, at most, DS13867 rev 4 table 26.
pub const MAXIMUM: Time = Time::from_us(500);

/// How long the chip stays in reset after power-on, if at all.
pub fn temporization(start_up: StartUp) -> Option<Time> {
    match start_up {
        StartUp::Skip => None,
        StartUp::Typical => Some(TYPICAL),
        StartUp::Maximum => Some(MAXIMUM),
        StartUp::Exactly(time) => Some(time),
    }
}

/// The power-on reset, which holds the chip in reset for its temporization
/// after power-on.
#[derive(Clone)]
pub(crate) struct PowerOn {
    temporization: Time,
}

/// The power-on reset, holding the chip in reset for `temporization` after
/// power-on.
pub(crate) fn power_on(temporization: Time) -> Async<PowerOn> {
    Async::new(PowerOn { temporization }, behaviour)
}

/// The reset logic has no registers, so the chip never maps an address to
/// it.
impl Registers for PowerOn {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        unreachable!("the reset logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        unreachable!("the reset logic has no registers")
    }
}

async fn behaviour(cx: Cx<PowerOn>) {
    let temporization = cx.regs(|power_on| power_on.temporization);
    // The chip is in reset for a cycle at least.
    let release =
        cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(0) + temporization).max(1));
    if cx.now() < release {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        cx.until(release).await;
        cx.access(|_, bus| bus.release_reset());
    }
    std::future::pending().await
}

#[cfg(test)]
mod tests;
