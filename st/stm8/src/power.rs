//! The power-on reset: the chip stays in reset for tTEMP after power-on.
//!
//! DS6120 rev 15 and DS7147 rev 10, table 20: "Reset is always generated
//! after a tTEMP delay", the reset release delay, of 1.7 ms at most. Neither
//! gives a typical value, so a chip is not built with
//! [`StartUp::Typical`]. A chip powers on when it is built, at edge 0 of its
//! clock.
//!
//! The NRST pin, which RM0016 rev 14 chapter 8 says the chip holds low
//! during the delay, and the other reset sources are not modelled.

use microsim_core::Fault;
use microsim_core::chip::StartUp;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::Time;

/// tTEMP, at most. DS6120 rev 15 and DS7147 rev 10, table 20.
pub const MAXIMUM: Time = Time::from_us(1700);

/// How long the chip stays in reset after power-on, if at all, or why
/// `start_up` gives no time.
pub fn delay(start_up: StartUp) -> Result<Option<Time>, String> {
    match start_up {
        StartUp::Skip => Ok(None),
        StartUp::Typical => {
            Err("the datasheet gives tTEMP no typical value, only a maximum".to_owned())
        }
        StartUp::Maximum => Ok(Some(MAXIMUM)),
        StartUp::Exactly(time) => Ok(Some(time)),
    }
}

/// The power-on reset, which holds the chip for `delay` after power-on if
/// that is given.
#[derive(Clone, Debug)]
pub struct PowerOn {
    delay: Option<Time>,
}

/// The power-on reset has no registers, so the chip never maps an address
/// to it.
impl Registers for PowerOn {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        unreachable!("the power-on reset has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        unreachable!("the power-on reset has no registers")
    }
}

/// The power-on reset, holding the chip for `delay` after power-on.
pub fn new(delay: Option<Time>) -> Async<PowerOn> {
    Async::new(PowerOn { delay }, behaviour)
}

async fn behaviour(cx: Cx<PowerOn>) {
    if let Some(delay) = cx.regs(|power_on| power_on.delay) {
        let release = cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(0) + delay));
        if cx.now() < release {
            // Holding the chip resets it, and this model with it, which
            // then finds it held already.
            cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
            cx.until(release).await;
            cx.access(|_, bus| bus.release_reset());
        }
    }
    std::future::pending().await
}
