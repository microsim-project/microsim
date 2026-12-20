//! The reset logic: the power-on reset, and the PUC the core asks for.
//! SLAU144K section 2.1.
//!
//! The brownout reset holds the chip in reset for td(BOR) after power-on:
//! "During power up, the CPU begins code execution following a period of
//! td(BOR)", which is 2000 µs typically, and has no maximum. SLAS735J,
//! "POR, BOR", note 2. It is the parameter td(BOR) of the chip's
//! description. A chip powers on when it is built, at edge 0 of its clock.
//!
//! The core asks for a PUC when it fetches an instruction from 0h to 01FFh
//! or from an address with nothing there, SLAU144K section 2.1 and SLAS735J
//! table 5, note 1. The reset logic takes the request: it holds the chip in
//! reset, as [`Reset::Software`], and lets it go a cycle later.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing of
//! its own: it works out from the time of power-on and whether the chip is
//! held what is left to do.

// TODO: measure on an MSP430G2553 how long a PUC holds the chip in reset.
// SLAU144K figure 2-1 has the PUC latch clocked by MCLK, and gives no time.
// TODO: model the RST/NMI pin, which holds the chip in a POR while it is low
// in reset mode, and which the WDT+ switches to NMI mode.

use microsim_chipdesc::{Chip, Parameter};
use microsim_core::PeripheralFault;
use microsim_core::chip::StartUp;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::Time;

/// How long `chip` stays in reset after power-on, if at all: td(BOR), its
/// description's checked parameter of that name. Or why `start_up` gives no
/// time.
pub fn delay(start_up: StartUp, chip: &Chip) -> Result<Option<Time>, String> {
    let parameter = chip.parameter("td(BOR)").filter(|parameter| parameter.checked);
    let Some(limits) = parameter.and_then(Parameter::time) else {
        return Err("its description needs a checked parameter td(BOR), a time".to_owned());
    };
    let given = |value: Option<Time>, which: &str| {
        value.map(Some).ok_or_else(|| format!("the datasheet gives td(BOR) no {which} value"))
    };
    match start_up {
        StartUp::Skip => Ok(None),
        StartUp::Typical => given(limits.typical, "typical"),
        StartUp::Maximum => given(limits.maximum, "maximum"),
        StartUp::Exactly(time) => Ok(Some(time)),
    }
}

/// The reset logic: how long the chip stays in reset after power-on, if at
/// all.
#[derive(Clone, Debug)]
pub struct Logic {
    delay: Option<Time>,
}

impl MemoryMapped for Logic {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the reset logic has no registers")
    }
}

/// The reset logic has no registers, so the chip never maps an address to
/// it.
impl Registers for Logic {
    /// The core asks for a PUC only when it fetches from where it may not.
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        cx.hold_in_reset(Reset::Software);
        true
    }
}

/// The reset logic, holding the chip in reset for `delay` after power-on if
/// that is given.
pub fn new(delay: Option<Time>) -> Async<Logic> {
    Async::new(Logic { delay }, behaviour)
}

async fn behaviour(cx: Cx<Logic>) {
    let delay = cx.regs(|logic| logic.delay);
    let powered = delay
        .map(|delay| cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(0) + delay)));
    if let Some(powered) = powered
        && cx.now() < powered
    {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        cx.until(powered).await;
    } else if cx.running_since().is_none() {
        // A PUC.
        let now = cx.now();
        cx.until(now + 1).await;
    }
    cx.access(|_, bus| bus.release_reset());
    std::future::pending::<()>().await;
}
