//! The reset logic: the power-on reset, the NRST pin, and how long an
//! internal reset lasts. RM0016 rev 14, chapter 8.
//!
//! DS6120 rev 15, DS7147 rev 10, DS5855 rev 16 and DS5839 rev 13, table 20
//! or 19: "Reset is always generated after a tTEMP delay", the reset release
//! delay, of 1.7 ms at most. It is the parameter tTEMP of a chip's
//! description. None gives a minimum or a typical value, so the chip always
//! waits 1.7 ms unless it is given a value of its own. A chip powers on when
//! it is built, at edge 0 of its clock.
//!
//! "The NRST pin is both an input and an open-drain output with integrated
//! RPU weak pull-up resistor" (section 8.2), which this model drives from the
//! moment the chip is built. NRST reads by its voltage, as the ports' pins
//! do (see [`gpio::input`]). A low level on NRST resets the chip and holds
//! it in reset until NRST rises. Every reset source acts on the pin, "and it
//! is always kept low during the delay phase" (chapter 8): the chip drives
//! NRST low for tTEMP after power-on, and for tOP(NRST) after an internal
//! reset, which holds the chip in reset until the pin rises. A board that
//! holds NRST low keeps the chip in reset after either.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing of
//! its own: it works out from the time of power-on, the last reset and the
//! pin's history what is left to do. A low pulse that rose since the cycle
//! before is one it has still to see through. This also catches a pulse
//! that came and went between two of its polls, which is one shorter than a
//! cycle of the chip.

use microsim_core::param::Params;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{
    Drive, DriverId, Electricals, InputId, Level, NetId, Nets, Thresholds,
};
use microsim_core::sim::{Builder, Clock, Sim, Time, first};
use microsim_core::{ComponentId, Finding, PeripheralFault};

use crate::description::Description;
use crate::gpio;

/// The times of a chip's reset, which are parameters of its description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Times {
    /// tTEMP, how long the chip stays in reset after power-on, if at all.
    pub delay: Option<Time>,
    /// tINFP(NRST), the shortest pulse on NRST that is not filtered.
    ///
    /// The model resets the chip for any pulse, and a shorter one than this is
    /// a finding, as the chip may miss it: the datasheets have only those of
    /// up to tIFP(NRST), 75 ns, filtered.
    pub shortest_pulse: Time,
    /// tOP(NRST), how long the chip drives NRST low for an internal reset.
    ///
    /// RM0016 rev 14 section 8.2: "An internal temporization maintains a pulse
    /// of duration tOP(NRST) whatever the internal reset source." The
    /// datasheets give it only as a minimum, which the chip takes unless it is
    /// given a value of its own.
    pub output_pulse: Time,
}

impl Times {
    /// Those of a `device`, the component `component` of `sim`, as `params`
    /// choose its parameters, without tTEMP if `skip_start_up`. Or why its
    /// description does not give them.
    pub(crate) fn of(
        device: &Description,
        params: &Params,
        skip_start_up: bool,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Times, String> {
        let time = |symbol, limits| {
            let value = params.value(symbol, limits, sim, component);
            value.map_err(|error| format!("parameter {symbol}: {error}"))
        };
        let delay = (!skip_start_up).then(|| time("tTEMP", &device.t_temp)).transpose()?;
        Ok(Times {
            delay,
            shortest_pulse: time("tINFP(NRST)", &device.t_infp)?,
            output_pulse: time("tOP(NRST)", &device.t_op)?,
        })
    }
}

/// What a finding of the reset logic names as having noticed it.
const BY: &str = "the NRST pin";

/// The reset logic: the net of the NRST pin, the input that reads it and
/// the chip's driver on it, and its times.
#[derive(Clone, Debug)]
pub struct Logic {
    nrst: (NetId, InputId, DriverId),
    times: Times,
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
impl Registers for Logic {}

/// The reset logic, with the NRST pin on `nrst`, which it reads by
/// `thresholds`.
///
/// Its resets last as `times` says. The pin has its pull-up, that of
/// `electricals`, from now on.
pub fn new(
    sim: &mut Builder,
    nrst: NetId,
    electricals: Electricals,
    thresholds: &[(f64, Thresholds)],
    times: Times,
) -> Async<Logic> {
    let input = gpio::input(sim, nrst, thresholds);
    let driver = sim.add_driver(nrst, electricals);
    let now = sim.now();
    sim.nets_mut().drive(driver, Drive::PullUp, now);
    Async::new(Logic { nrst: (nrst, input, driver), times }, behaviour)
}

/// What is to be done.
#[derive(Debug, PartialEq, Eq)]
enum State {
    /// NRST is low: hold the chip in reset after `cause`.
    Low(Reset),
    /// Hold the chip in reset until cycle `release`, after `cause`.
    Starting { cause: Reset, release: u64 },
    /// Any reset is over.
    Running,
}

/// What the reset logic sees at cycle `now` of `clock`.
#[derive(Debug, PartialEq, Eq)]
struct Seen {
    state: State,
    /// A low pulse on NRST, when it fell and rose, that rose since the
    /// cycle before, and that reset the chip after power-on.
    pulse: Option<(Time, Time)>,
    /// A level of NRST that nobody knows, and since when.
    unclear: Option<(Level, Time)>,
}

/// What is to be done at cycle `now` of `clock`, with `input` what reads
/// NRST, and the power-on delay over at cycle `powered` unless the chip
/// skipped it.
fn seen(nets: &Nets, input: InputId, clock: &Clock, powered: Option<u64>, now: u64) -> Seen {
    let powered = powered.map(|cycle| clock.time_of_edge(cycle));
    // NRST low since before the power-on delay ended holds the power-on
    // reset.
    let power_on = |fell: Time| powered.is_some_and(|powered| fell <= powered);
    let cause = |fell: Time| if power_on(fell) { Reset::PowerOn } else { Reset::External };
    let mut seen = Seen { state: State::Running, pulse: None, unclear: None };
    let (at, level) = nets.reading_stretch_at(input, clock.time_of_edge(now));
    match level {
        Level::Low => seen.state = State::Low(cause(at)),
        Level::High => {
            let before =
                (at > Time::ZERO).then(|| nets.reading_stretch_at(input, at - Time::from_ps(1)));
            let Some((fell, Level::Low)) = before else { return seen };
            // The chip is in reset for a cycle at least.
            let release = clock.edge_at_or_after(at).max(clock.edge_at_or_after(fell) + 1);
            if release > now {
                seen.state = State::Starting { cause: cause(fell), release };
            }
            if cause(fell) == Reset::External && at > clock.time_of_edge(now.saturating_sub(1)) {
                seen.pulse = Some((fell, at));
            }
        }
        Level::Floating | Level::Unknown | Level::Conflict => seen.unclear = Some((level, at)),
    }
    seen
}

async fn behaviour(cx: Cx<Logic>) {
    let ((net, input, driver), times) = cx.regs(|logic| (logic.nrst, logic.times));
    let supplied = cx.powered_at();
    let powered =
        times.delay.map(|delay| cx.nets(|_, clock| clock.edge_at_or_after(supplied + delay)));
    if let Some(powered) = powered
        && cx.now() < powered
    {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.drive(driver, Drive::Low);
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        cx.until(powered).await;
        cx.drive(driver, Drive::PullUp);
    }
    if let Some((cause @ (Reset::Software | Reset::Watchdog | Reset::WindowWatchdog), at)) =
        cx.last_reset()
    {
        internal(&cx, cause, driver, at, times.output_pulse).await;
    }
    loop {
        let changed = cx.changed(net);
        let now = cx.now();
        let seen = cx.nets(|nets, clock| seen(nets, input, clock, powered, now));
        if let Some((level, at)) = seen.unclear
            && let Some(finding) = Finding::unclear_input(level, net, at, BY)
        {
            cx.report(finding);
        }
        if let Some((fell, rose)) = seen.pulse
            && rose - fell < times.shortest_pulse
        {
            cx.report(Finding::pulse_duration(net, rose, BY));
        }
        match seen.state {
            State::Low(cause) => {
                cx.access(|_, bus| bus.hold_in_reset(cause));
                changed.await;
            }
            State::Starting { cause, release } => {
                // Resets the chip if a pulse came and went unseen.
                cx.access(|_, bus| bus.hold_in_reset(cause));
                if first([cx.until(release), changed]).await.0 == 0 {
                    cx.access(|_, bus| bus.release_reset());
                }
            }
            State::Running => {
                cx.access(|_, bus| bus.release_reset());
                changed.await;
            }
        }
    }
}

/// See through an internal reset after `cause` that began at cycle `at`,
/// with `driver` the chip's driver on NRST.
///
/// The chip drives NRST low for `pulse`, and the pulse holds the chip in
/// reset until NRST rises, which the rest of the reset logic sees to.
async fn internal(cx: &Cx<Logic>, cause: Reset, driver: DriverId, at: u64, pulse: Time) {
    // A reset from outside the chip's own logic, such as a test's, does not
    // hold the chip. This one holds it, from the cycle it began.
    cx.access(|_, bus| bus.hold_in_reset(cause));
    let end = cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(at) + pulse));
    if cx.now() < end {
        cx.drive(driver, Drive::Low);
        cx.until(end).await;
    }
    cx.drive(driver, Drive::PullUp);
}

#[cfg(test)]
mod tests;
