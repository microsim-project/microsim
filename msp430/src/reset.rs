//! The reset logic: the power-on reset, the RST/NMI pin and the PUC the
//! core asks for. SLAU144K section 2.1.
//!
//! The brownout reset holds the chip in reset for td(BOR) after power-on:
//! "During power up, the CPU begins code execution following a period of
//! td(BOR)", which is 2000 µs typically, and has no maximum. SLAS735J,
//! "POR, BOR", note 2. It is the parameter td(BOR) of the chip's
//! description. A chip powers on when it is built, at edge 0 of its clock,
//! if VCC is high enough then.
//!
//! The brownout reset watches VCC too. It holds the chip in reset while VCC
//! is below V(B_IT-), and from then on until VCC rises above V(B_IT-) +
//! Vhys(B_IT-): SLAU144K section 2.1.1 and SLAS735J, "POR, BOR", figure 12.
//! A brownout is a POR, [`Reset::PowerOn`], as the BOR "resets the device by
//! triggering a POR signal". Note 2 counts td(BOR) "after VCC = V(B_IT-) +
//! Vhys(B_IT-)". A chip that is built with VCC below that waits for VCC
//! likewise. Both levels are parameters of the chip's description, as typical
//! values. So is V(RAMh), "RAM retention supply voltage" (SLAS735J, "RAM"):
//! while VCC is below it, the RAM loses what it holds, and reads as nothing
//! has written it. A level of VCC that nobody knows counts as high. A VCC
//! below 1.8 V while the chip runs is a finding of the core's, as one outside
//! the chip's operating range.
//!
//! RST/NMI starts in reset mode, after every PUC (SLAU144K sections 2.1.2
//! and 10.2.2). Then "the CPU is held in the reset state as long as the
//! RST/NMI pin is held low", a POR, [`Reset::External`], and after the pin
//! rises the CPU starts from the reset vector "and the RSTIFG flag is set"
//! (section 2.2.1.1). The model lets the chip go at the first edge of MCLK
//! after the pin rises, and a cycle after the reset began at the earliest.
//! A low pulse shorter than t(reset), "Pulse duration needed at RST/NMI pin
//! to accepted reset internally", which SLAS735J ("POR, BOR") gives as at
//! least 2 µs, may or may not reset the chip, and is a finding. It is the
//! parameter t(reset) of the chip's description. A pin held low through
//! the power-on reset extends it, which then is the last reset: SLAS735J
//! table 7 has RSTIFG both "Set on a reset condition at RST/NMI pin" and
//! "Reset on VCC power-up", so RSTIFG holds no defined value after it, and
//! a read of IFG1 is a finding until firmware writes it. So does a pin low
//! during the power-on reset that rises before its end.
//!
//! WDTNMI in WDTCTL selects the NMI function (see [`crate::wdt`]). The edge
//! that WDTNMIES selects, rising with it clear, then sets NMIIFG, which
//! requests the NMI with NMIIE set (section 2.2.1.1, see [`crate::sfr`]).
//! The pin does not reset the chip then. As a PUC selects reset mode, the
//! chip stays in reset after one while the pin is low, a POR by section
//! 2.1, which resets the chip again while the PUC holds it, and lets it go
//! as the pin rises.
//!
//! The pin has no pull-up of its own: SLAU144K table 2-3 has a board put
//! 47 kΩ to VCC on it. So an RST/NMI that the board leaves open floats,
//! and that is a finding, as is a level that nobody knows. The pin reads by
//! the thresholds of the ports' Schmitt triggers, as SLAS735J gives RST/NMI
//! none of its own. Spy-Bi-Wire, which shares the pin, has no model.
//!
//! The core asks for a PUC when it fetches an instruction from 0h to 01FFh
//! or from an address with nothing there, SLAU144K section 2.1 and SLAS735J
//! table 5, note 1. The reset logic takes the request: it holds the chip in
//! reset, as [`Reset::Software`], and lets it go a cycle later.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing of
//! its own but which short pulse it has reported: it works out from the
//! time of power-on, whether the chip is held and the pin's history what is
//! left to do. This also catches a pulse that came and went between two of
//! its polls.

// TODO: measure on an MSP430G2553 how long a PUC holds the chip in reset.
// SLAU144K figure 2-1 has the PUC latch clocked by MCLK, and gives no time.
// TODO: measure how long after RST/NMI rises the first instruction comes.
// SLAU144K figure 2-1 has a delay of "~50 µs" after the POR latch, which
// section 2.2.1.1 does not mention, and which the model leaves out.

use std::future::Future;
use std::pin::Pin as Pinned;

use microsim_core::param::Params;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Clock, Sim, Time, first};
use microsim_core::{ComponentId, Finding, PeripheralFault};
use microsim_desc::Chip;

use crate::port::Pin;
use crate::sfr::{IFG1, Shared, ifg1};

mod supply;

pub use supply::{Levels, Supply};

/// What a finding of the RST/NMI pin names as having noticed it.
pub(crate) const BY: &str = "the RST/NMI pin";

/// Whether a reset after `cause` is a POR, which resets what SLAU144K
/// marks "with POR": power-on, or RST/NMI low in reset mode (section 2.1).
pub fn por(cause: Reset) -> bool {
    matches!(cause, Reset::PowerOn | Reset::External)
}

/// How long `chip`, the component `component` of `sim`, stays in reset
/// after power-on: td(BOR), its description's checked parameter of that
/// name, as `params` choose its value.
pub fn delay(
    chip: &Chip,
    params: &Params,
    sim: &Sim,
    component: ComponentId,
) -> Result<Time, String> {
    let parameter = chip.parameter("td(BOR)").filter(|parameter| parameter.checked);
    let Some(parameter) = parameter.filter(|parameter| parameter.time().is_some()) else {
        return Err("its description needs a checked parameter td(BOR), a time".to_owned());
    };
    parameter.time_in(params, sim, component)
}

/// The shortest low pulse on RST/NMI that surely resets `chip`: the minimum
/// of `symbol`, its description's checked parameter of that name.
pub fn shortest_pulse(chip: &Chip, symbol: &str) -> Result<Time, String> {
    let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
    match parameter.and_then(microsim_desc::Parameter::time).and_then(|limits| limits.minimum) {
        Some(minimum) => Ok(minimum),
        None => Err(format!(
            "its description needs a checked parameter {symbol}, a time with a minimum"
        )),
    }
}

/// The NMI function of RST/NMI, as WDTCTL selects it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Nmi {
    /// WDTNMIES: the NMI is on a falling edge, not a rising one.
    pub falling: bool,
    /// When WDTNMI was set: the pin's edges from then on count.
    pub since: Time,
}

/// The reset logic: how long the chip stays in reset after power-on, if at
/// all, and the RST/NMI pin.
#[derive(Clone, Debug)]
pub struct Logic {
    delay: Option<Time>,
    supply: Supply,
    pin: Pin,
    /// t(reset)'s minimum.
    shortest: Time,
    /// When the last pulse fell that was reported as too short.
    reported: Option<Time>,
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

    /// A reset leaves which pulse was reported, so that a reset that a
    /// pulse starts does not report it again.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        let reported = self.reported;
        self.clone_from(initial);
        self.reported = reported;
    }
}

/// The reset logic, holding the chip in reset for `delay` after power-on if
/// that is given, and while `supply` is too low, with RST/NMI on `pin`, which
/// a low pulse of `shortest` surely resets.
pub fn new(delay: Option<Time>, supply: Supply, pin: Pin, shortest: Time) -> Async<Logic> {
    let logic = Logic { delay, supply, pin, shortest, reported: None };
    Async::new(logic, behaviour)
}

/// What RST/NMI in reset mode asks for.
#[derive(Debug, PartialEq, Eq)]
enum State {
    /// It is low: hold the chip in reset.
    Low,
    /// It has risen, or a reset holds the chip anyway: hold the chip in
    /// reset until cycle `release`. `fell` is when the pin fell before, if
    /// it was low.
    Starting { release: u64, fell: Option<Time> },
    /// It does not hold the chip in reset.
    Running,
    /// It has a level that nobody knows, since this time.
    Unclear(Level, Time),
}

/// What RST/NMI in reset mode asks for at cycle `now` of `clock`, with
/// `history` what the pin has read as and `held` the cycle until which a
/// reset holds the chip anyway.
fn state(history: &[(Time, Level)], clock: &Clock, now: u64, held: u64) -> State {
    let &(at, level) = history.last().expect("a net's history is never empty");
    match level {
        Level::Low => State::Low,
        Level::High => {
            let fell = last_pulse(history, Time::ZERO).map(|(fell, _)| fell);
            let rose =
                fell.map(|fell| clock.edge_at_or_after(at).max(clock.edge_at_or_after(fell) + 1));
            let release = rose.unwrap_or(0).max(held);
            match release > now {
                true => State::Starting { release, fell },
                false => State::Running,
            }
        }
        Level::Floating | Level::Unknown | Level::Conflict => State::Unclear(level, at),
    }
}

/// When the pin fell and rose again, in the last low pulse of `history`,
/// if it rose at or after `since` and is the last change.
pub(crate) fn last_pulse(history: &[(Time, Level)], since: Time) -> Option<(Time, Time)> {
    let [.., (fell, Level::Low), (rose, Level::High)] = history else { return None };
    (*rose >= since).then_some((*fell, *rose))
}

async fn behaviour(cx: Cx<Logic>) {
    let supply = cx.regs(|logic| logic.supply);
    let time = |cycle| cx.nets(|_, clock| clock.time_of_edge(cycle));
    let last = cx.last_reset();
    // When VCC was high enough, and since when a drop of it counts.
    let (rose, since) = match last {
        None | Some((Reset::PowerOn, _)) => {
            let rose = supply.rise(&cx).await;
            (rose, rose)
        }
        // A reset that comes after the power-on reset, which td(BOR) ended.
        // It may have hidden a drop since the cycle before.
        Some(_) => (cx.powered_at(), time(cx.now().saturating_sub(1)).max(cx.powered_at())),
    };
    let parts: [Part<'_>; 2] = [Box::pin(supply.watch(&cx, since)), Box::pin(supplied(&cx, rose))];
    // A reset ends the other part, which would let the chip go, and starts
    // both again.
    first(parts).await;
}

/// A part of the reset logic, which runs beside the other.
type Part<'a> = Pinned<Box<dyn Future<Output = ()> + Send + 'a>>;

/// See to the resets with VCC high enough since `supplied`, after the last
/// brownout reset.
async fn supplied(cx: &Cx<Logic>, supplied: Time) {
    let Logic { delay, pin, shortest, .. } = cx.regs(|logic| logic.clone());
    let powered = delay.map(|delay| cx.nets(|_, clock| clock.edge_at_or_after(supplied + delay)));
    let start = cx.now();
    let held = match powered {
        Some(powered) if start < powered => {
            // Holding the chip resets it, and this model with it, which then
            // finds it held already.
            cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
            powered
        }
        // A reset that the model did not start, such as a PUC.
        _ if cx.running_since().is_none() => start + 1,
        _ => start,
    };
    let started = cx.nets(|_, clock| clock.time_of_edge(start));
    // When the power-on reset ends, if it is still to come.
    let power_on = powered.filter(|&powered| start < powered);
    let power_on = power_on.map(|powered| cx.nets(|_, clock| clock.time_of_edge(powered)));
    // The chip is in a reset that the pin started.
    let by_pin = cx.last_reset().is_some_and(|(cause, _)| cause == Reset::External);
    // When the last edge of the pin came that the NMI has seen.
    let mut seen = started;
    loop {
        let changed = cx.changed(pin.net);
        let now = cx.now();
        if let Some(nmi) = cx.access(|_, bus| bus.shared::<Shared>().nmi) {
            nmi_edges(cx, pin, nmi, &mut seen);
            changed.await;
            continue;
        }
        let pulse = cx.nets(|nets, _| last_pulse(nets.readings(pin.input), started));
        if let Some((fell, rose)) = pulse {
            check_pulse(cx, pin, shortest, fell, rose);
        }
        match cx.nets(|nets, clock| state(nets.readings(pin.input), clock, now, held)) {
            State::Low if now >= held => {
                cx.access(|_, bus| bus.hold_in_reset(Reset::External));
                changed.await;
            }
            // A low pin extends the power-on reset, or its own.
            State::Low if power_on.is_some() || by_pin => changed.await,
            // A PUC holds the chip, and the pin in reset mode makes that a
            // POR, which starts this model again, as one by the pin.
            State::Low => {
                cx.access(|_, bus| bus.hold_in_reset_again(Reset::External));
                changed.await;
            }
            State::Starting { release: until, fell } => {
                // Resets the chip if a pulse came and went unseen.
                if fell.is_some() && now >= held {
                    cx.access(|_, bus| bus.hold_in_reset(Reset::External));
                }
                if first([cx.until(until), changed]).await.0 == 0 {
                    let fell = cx.nets(|nets, _| last_pulse(nets.readings(pin.input), started));
                    release(cx, fell.map(|(fell, _)| fell), power_on);
                }
            }
            State::Running => {
                let fell = cx.nets(|nets, _| last_pulse(nets.readings(pin.input), started));
                release(cx, fell.map(|(fell, _)| fell), power_on);
                changed.await;
            }
            State::Unclear(level, at) => {
                if let Some(finding) = Finding::unclear_input(level, pin.net, at, BY) {
                    cx.report(finding);
                }
                changed.await;
            }
        }
    }
}

/// Let the chip out of reset. If it is held, and the pin fell at `fell`
/// before the power-on reset ended at `power_on`, RSTIFG holds no defined
/// value.
fn release(cx: &Cx<Logic>, fell: Option<Time>, power_on: Option<Time>) {
    let during_power_on = fell.zip(power_on).is_some_and(|(fell, end)| fell < end);
    cx.access(|_, bus| {
        if during_power_on && bus.running_since().is_none() {
            bus.shared_mut::<Shared>().undefined[IFG1] |= ifg1::RSTIFG;
        }
        bus.release_reset();
    });
}

/// Report a low pulse from `fell` to `rose` on `pin` that is shorter than
/// `shortest`, once.
fn check_pulse(cx: &Cx<Logic>, pin: Pin, shortest: Time, fell: Time, rose: Time) {
    if rose - fell >= shortest || cx.regs(|logic| logic.reported) == Some(fell) {
        return;
    }
    cx.regs(|logic| logic.reported = Some(fell));
    cx.report(Finding::pulse_duration(pin.net, fell, BY));
}

/// Set NMIIFG for each edge of `pin` after `seen` that `nmi` selects, and
/// report a level that nobody knows.
fn nmi_edges(cx: &Cx<Logic>, pin: Pin, nmi: Nmi, seen: &mut Time) {
    let from = (*seen).max(nmi.since);
    if nmi_edges_after(cx, pin, (from, nmi.falling), seen) {
        cx.access(|_, bus| bus.shared_mut::<Shared>().sfr[IFG1] |= ifg1::NMIIFG);
    }
}

/// Whether `pin` had an edge after `from` that `falling` selects, falling
/// or rising, reporting a level that nobody knows. `seen` becomes the time
/// of the last change of the pin.
pub(crate) fn nmi_edges_after<R>(
    cx: &Cx<R>,
    pin: Pin,
    (from, falling): (Time, bool),
    seen: &mut Time,
) -> bool {
    let (edges, unclear) = cx.nets(|nets, _| {
        let history = nets.readings(pin.input);
        let mut edges = 0;
        let mut unclear = None;
        for pair in history.windows(2).filter(|pair| pair[1].0 > from) {
            let ((_, was), (at, level)) = (pair[0], pair[1]);
            match (was, level) {
                (Level::Low, Level::High) if !falling => edges += 1,
                (Level::High, Level::Low) if falling => edges += 1,
                (_, Level::Low | Level::High) => {}
                (_, level) => unclear = unclear.or(Some((level, at))),
            }
        }
        (edges, unclear)
    });
    *seen = cx.nets(|nets, _| nets.readings(pin.input).last().map_or(from, |&(at, _)| at));
    if let Some((level, at)) = unclear
        && let Some(finding) = Finding::unclear_input(level, pin.net, at, BY)
    {
        cx.report(finding);
    }
    edges > 0
}

#[cfg(test)]
mod tests;
