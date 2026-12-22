//! The reset logic: how long a BOR holds the chip, and the PUC that the
//! core asks for. SLAU445I section 1.2.
//!
//! After power-on, and after every BOR, the chip is held in reset for
//! tWAKE-UP-RESET, the "Wake-up time from RST or BOR event to active mode",
//! until "the first instruction of the user program is executed", SLASE59F
//! table 5-3 and its note 2. It is the parameter of that name of the chip's
//! description, typically 1 ms. A chip powers on when it is built, at edge 0
//! of its clock. That time includes the boot code's, which runs before the
//! reset vector is read after a BOR, section 1.2.1: it has no model of its
//! own.
//!
//! The core asks for a PUC when it fetches an instruction from the
//! peripherals' addresses, 0h to 0FFFh, SLAU445I sections 1.2 and 1.9.1. The
//! reset logic takes the request: it holds the chip in reset, as
//! [`Reset::Software`], and sets SYSRSTIV's flag 1Eh, "Peripheral area fetch
//! (PUC)", SLASE59F table 6-9.
//!
//! A POR or a PUC that a peripheral starts holds the chip for a cycle.
//!
//! The RST/NMI pin has no model yet: the chip is built without its pins.

// TODO: measure on an MSP430FR2433 how long a POR and a PUC hold the chip in
// reset. SLAU445I figure 1-1 has the PUC logic clocked by MCLK, and gives no
// time.

use microsim_core::param::Params;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentId, PeripheralFault};
use microsim_desc::Chip;

use super::sys::{Depth, Shared, depth, flag, source};

/// How long a BOR holds `chip`, the component `component` of `sim`:
/// tWAKE-UP-RESET, its description's checked parameter of that name, as
/// `params` choose its value.
pub fn delay(
    chip: &Chip,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<Time, String> {
    let parameter = chip.parameter("tWAKE-UP-RESET").filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.time().is_some()) else {
        return Err("its description needs a checked parameter tWAKE-UP-RESET, a time".to_owned());
    };
    parameter.time_in(params, sim, component)
}

/// The reset logic.
#[derive(Clone, Debug)]
pub struct Logic {
    /// How long a BOR holds the chip.
    delay: Time,
    /// Whether power-on holds it too: a test may skip that.
    at_power_on: bool,
    /// The core asked for a PUC, which has yet to set its flag.
    fetched: bool,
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
        self.fetched = true;
        cx.hold_in_reset(Reset::Software);
        true
    }

    /// The PUC that the core asked for sets its flag.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if self.fetched && cause == Reset::Software {
            cx.shared_mut::<Shared>().resets |= flag(source::FETCH);
        }
        self.clone_from(initial);
    }
}

/// The reset logic, which holds the chip in reset for `delay` after a BOR,
/// and after power-on if `at_power_on`.
pub fn new(delay: Time, at_power_on: bool) -> Async<Logic> {
    Async::new(Logic { delay, at_power_on, fetched: false }, behaviour)
}

async fn behaviour(cx: Cx<Logic>) {
    let Logic { delay, at_power_on, .. } = cx.regs(|logic| logic.clone());
    let start = cx.now();
    let powered = cx.nets(|_, clock| clock.edge_at_or_after(cx.powered_at() + delay));
    if at_power_on && start < powered {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        cx.until(powered).await;
        cx.access(|_, bus| bus.release_reset());
        return;
    }
    // A reset that the model did not start, such as a PUC, or the power-on
    // reset of a chip that skips the wait.
    if cx.running_since().is_some() {
        return;
    }
    let bor = cx.last_reset().is_some_and(|(cause, _)| depth(cause).is_ok_and(|d| d >= Depth::Bor));
    let release = match bor {
        true => cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(start) + delay)),
        false => start + 1,
    };
    cx.until(release).await;
    cx.access(|_, bus| bus.release_reset());
}
