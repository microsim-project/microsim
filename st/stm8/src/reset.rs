//! The reset logic: the power-on reset, the NRST pin, and how long an
//! internal reset lasts. RM0016 rev 14, chapter 8.
//!
//! DS6120 rev 15, DS7147 rev 10, DS5855 rev 16 and DS5839 rev 13, table 20
//! or 19: "Reset is always generated after a tTEMP delay", the reset release
//! delay, of 1.7 ms at most. It is the parameter tTEMP of a chip's
//! description. None gives a typical value, so a chip is not built with
//! [`StartUp::Typical`]. A chip powers on when it is built, at edge 0 of its
//! clock.
//!
//! "The NRST pin is both an input and an open-drain output with integrated
//! RPU weak pull-up resistor" (section 8.2), which this model drives from the
//! moment the chip is built. A low level on NRST resets the chip and holds
//! it in reset until NRST rises. Every reset source acts on the pin, "and it
//! is always kept low during the delay phase" (chapter 8): the chip drives
//! NRST low for tTEMP after power-on, and for [`PULSE`] after an internal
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

use microsim_chipdesc::Limits;
use microsim_core::Finding;
use microsim_core::PeripheralFault;
use microsim_core::chip::StartUp;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Clock, Time, first};

/// The electrical characteristics of the model's drivers.
// TODO: the values from the datasheet.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// tINFP(NRST), the shortest pulse on NRST that is not filtered.
///
/// DS6120 rev 15 table 42, DS7147 rev 10 table 42, DS5855 rev 16 and DS5839
/// rev 13 table 41: pulses of up to 75 ns, tIFP(NRST), are filtered, and
/// pulses of 500 ns or longer are not. The model resets the chip for any
/// pulse, and a shorter one than this is a finding, as the chip may miss it.
pub const MIN_PULSE: Time = Time::from_ns(500);

/// tOP(NRST), how long the chip drives NRST low for an internal reset.
///
/// RM0016 rev 14 section 8.2: "An internal temporization maintains a pulse
/// of duration tOP(NRST) whatever the internal reset source." Not settled:
/// the datasheets give it only as a minimum, 20 µs in DS6120 rev 15 and
/// DS7147 rev 10 table 42 and DS5855 rev 16 table 41, and 15 µs in DS5839
/// rev 13 table 41. The model takes 20 µs, which meets them all.
pub const PULSE: Time = Time::from_us(20);

/// What a finding of the reset logic names as having noticed it.
const BY: &str = "the NRST pin";

/// How long the chip stays in reset after power-on, if at all, given its
/// datasheet's `t_temp`, or why `start_up` gives no time.
pub fn delay(start_up: StartUp, t_temp: Limits<Time>) -> Result<Option<Time>, String> {
    let given = |value: Option<Time>, which: &str| {
        value.map(Some).ok_or_else(|| format!("the datasheet gives tTEMP no {which} value"))
    };
    match start_up {
        StartUp::Skip => Ok(None),
        StartUp::Typical => given(t_temp.typical, "typical"),
        StartUp::Maximum => given(t_temp.maximum, "maximum"),
        StartUp::Exactly(time) => Ok(Some(time)),
    }
}

/// The reset logic: the net of the NRST pin and the chip's driver on it,
/// and how long the chip stays in reset after power-on, if at all.
#[derive(Clone, Debug)]
pub struct Logic {
    nrst: (NetId, DriverId),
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
impl Registers for Logic {}

/// The reset logic, with the NRST pin on `nrst`, holding the chip in reset
/// for `delay` after power-on if that is given. The pin has its pull-up
/// from now on.
pub fn new(sim: &mut Builder, nrst: NetId, delay: Option<Time>) -> Async<Logic> {
    let driver = sim.add_driver(nrst, ELECTRICAL);
    let now = sim.now();
    sim.nets_mut().drive(driver, Drive::PullUp, now);
    Async::new(Logic { nrst: (nrst, driver), delay }, behaviour)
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

/// What is to be done at cycle `now` of `clock`, with `history` the
/// history of NRST's net, and the power-on delay over at cycle `powered`
/// unless the chip skipped it.
fn seen(history: &[(Time, Level)], clock: &Clock, powered: Option<u64>, now: u64) -> Seen {
    let powered = powered.map(|cycle| clock.time_of_edge(cycle));
    // NRST low since before the power-on delay ended holds the power-on
    // reset.
    let power_on = |fell: Time| powered.is_some_and(|powered| fell <= powered);
    let cause = |fell: Time| if power_on(fell) { Reset::PowerOn } else { Reset::External };
    let mut seen = Seen { state: State::Running, pulse: None, unclear: None };
    let &(at, level) = history.last().expect("a net's history is never empty");
    match level {
        Level::Low => seen.state = State::Low(cause(at)),
        Level::High => {
            let before = history.len().checked_sub(2).map(|before| history[before]);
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
    let ((net, driver), delay) = cx.regs(|logic| (logic.nrst, logic.delay));
    let powered = delay
        .map(|delay| cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(0) + delay)));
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
        internal(&cx, cause, driver, at).await;
    }
    loop {
        let changed = cx.changed(net);
        let now = cx.now();
        let seen = cx.nets(|nets, clock| seen(nets.history(net), clock, powered, now));
        if let Some((level, at)) = seen.unclear
            && let Some(finding) = Finding::unclear_input(level, net, at, BY)
        {
            cx.report(finding);
        }
        if let Some((fell, rose)) = seen.pulse
            && rose - fell < MIN_PULSE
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
/// The chip drives NRST low for [`PULSE`], and the pulse holds the chip in
/// reset until NRST rises, which the rest of the reset logic sees to.
async fn internal(cx: &Cx<Logic>, cause: Reset, driver: DriverId, at: u64) {
    // A reset from outside the chip's own logic, such as a test's, does not
    // hold the chip. This one holds it, from the cycle it began.
    cx.access(|_, bus| bus.hold_in_reset(cause));
    let end = cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(at) + PULSE));
    if cx.now() < end {
        cx.drive(driver, Drive::Low);
        cx.until(end).await;
    }
    cx.drive(driver, Drive::PullUp);
}

#[cfg(test)]
mod tests;
