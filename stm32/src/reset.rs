//! The reset logic of an STM32, first of the C0: the power-on reset and the
//! reset pin NRST.
//!
//! RM0490 rev 6 section 5.2.1: the chip stays in reset for the POR
//! temporization tRSTTEMPO after VDD crosses VPOR, "indifferently from the
//! configuration of the BOR Option bits" (figure 6). The chip's datasheet
//! gives it, typical and at most: for the STM32C031, DS13867 rev 4 table 26
//! gives 270 µs and 500 µs. It is the parameter tRSTTEMPO of the chip's
//! description, whose value the simulation chooses, unless the chip is told
//! to run at once with [`Config::skip_start_up`](crate::Config::skip_start_up).
//! A chip powers on when it is built, at edge 0 of its clock.
//!
//! The pad PF2-NRST is the reset pin or a GPIO pin, as the option NRST_MODE
//! says (RM0490 rev 6 section 6.1.2). Whatever it says, the chip drives the
//! pin low after power-on "until it is reconfigured to the expected mode when
//! the option bytes are loaded, in the fourth clock cycle after the end of
//! tRSTTEMPO", and the pin "keeps acting as reset I/O" until the chip is let
//! go (section 8.3.15). So a board that holds NRST low keeps the chip in
//! reset after power-on in every mode. As the reset pin, a low level on NRST
//! resets the chip and holds it in reset until NRST rises, and the pin has
//! its pull-up, RPU (DS13867 rev 4 section 5.3.14).
//!
//! The reset logic takes the core's request for a software reset, which
//! firmware makes through AIRCR.SYSRESETREQ: a system reset (section 6.1.2).
//! The independent watchdog's reset is another internal reset (see
//! [`crate::iwdg`]). In the bidirectional mode, the chip drives a pulse of
//! 20 µs at least on NRST for each internal reset, and the pulse holds the
//! chip in reset as a low level from outside does. With the option IRHEN,
//! the chip holds NRST low until it reads low. In the other modes, NRST does
//! not show the reset. The window watchdog's and the low-power resets are
//! not modelled.
//!
//! In Standby and Shutdown (see `crate::pwr`), the chip is held in reset too,
//! until NRST resets it, the watchdog does, or PWR says that a wake-up pin has
//! woken it. NRST is as it was, and the chip drives it low as it wakes, in
//! every mode, if it does so after power-on.
//!
//! With the brown-out reset on (see [`Thresholds`]), the chip stays in the
//! power-on reset until VCC is above the rising threshold, and tRSTTEMPO counts
//! from then. A VCC below the falling one resets the chip as at power-on. RAM
//! keeps what it holds. The STM32's is not modelled, and its option is refused.
//!
//! The pad NRST of the STM32U5 is nothing but the reset pin, in the
//! bidirectional mode (RM0456 rev 7 section 11.3.2).
// TODO: measure on hardware whether the STM32U5 drives NRST low as it wakes from
// Standby, a "power reset" (section 11.3.1), which figure 37 does not show.
//!
//! Another vendor's family may differ in what [`Traits`] has. Its flash may
//! load another NRST_MODE at a reset, which holds from then on (see
//! [`Shared::options_load`]).
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So the model keeps nothing
//! of its own: it works out from the time of power-on and the pin's history
//! what is left to do. A low pulse that rose since the cycle before is one
//! it has still to see through. This also catches a pulse that came and
//! went between two of its polls, which is one shorter than a cycle of the
//! chip.

use std::ops::Bound;

use microsim_arm::mcu::Layout;
use microsim_core::Finding;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electricals, InputId, Level, NetId, Nets};
use microsim_core::sim::{self, Clock, Time, first};

use self::brown_out::Detector;
pub use self::brown_out::Thresholds;
use crate::{Pin, Shared};

mod brown_out;

/// The cycles after tRSTTEMPO until the option bytes are loaded.
///
/// RM0490 rev 6 section 6.1.2: "in the fourth clock cycle after the end of
/// tRSTTEMPO". The model takes it as the fourth clock edge after it.
pub const LOAD_CYCLES: u64 = 4;

/// How long the chip drives NRST low for an internal reset in the
/// bidirectional mode.
///
/// RM0490 rev 6 section 6.1.2: "The pulse generator guarantees a minimum reset
/// pulse duration of 20 µs". RM0444 rev 6 section 5.1.2, RM0316 rev 10 section
/// 9.1.2 and RM0456 rev 7 section 11.3.2 have the same. Not settled: no
/// document gives how much longer the pulse may be. The model takes the
/// minimum. It is no parameter of a chip, as no datasheet has it.
pub const PULSE: Time = Time::from_us(20);

/// What differs between families in the reset logic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Traits {
    /// The cycles after the temporization until the chip is let go.
    pub load_cycles: u64,
    /// Whether the pad of NRST is the reset pin until the chip is let go
    /// after power-on, driven low by the chip, whatever NRST_MODE says.
    ///
    /// If not, the chip never drives the pin, not even as it wakes from
    /// Standby, and the pin has no part in the reset as a GPIO pin.
    pub shows_power_on: bool,
    /// Whether the option bytes can switch the brown-out reset on: see
    /// [`LoadedOptions::brown_out`](crate::LoadedOptions::brown_out).
    pub has_brown_out: bool,
    /// The symbol of the time that the chip stays in reset after another reset
    /// than that at power-on, if the datasheets give one: see [`Times::other`].
    pub other: Option<&'static str>,
}

impl Traits {
    /// The STM32's: RM0490 rev 6 section 6.1.2.
    pub const STM32: Traits = Traits {
        load_cycles: LOAD_CYCLES,
        shows_power_on: true,
        has_brown_out: false,
        other: None,
    };
}

/// The times of a chip's reset, which are parameters of its description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Times {
    /// tRSTTEMPO, how long the chip stays in reset after power-on, if at all.
    pub temporization: Option<Time>,
    /// The shortest pulse on NRST that is not filtered, such as VNF(NRST).
    ///
    /// The model resets the chip for any pulse, and a shorter one than this is
    /// a finding, as the chip may miss it. An STM32 filters only those of up to
    /// VF(NRST), which is 70 or 100 ns.
    pub shortest_pulse: Time,
    /// How long the chip stays in reset after NRST has risen, or after a reset
    /// that does not show on NRST.
    pub other: Time,
}

/// What a finding of the reset logic names as having noticed it.
const BY: &str = "the NRST pin";

/// What the pad that carries NRST is, once the chip is let go after
/// power-on: the option NRST_MODE.
///
/// RM0490 rev 6 section 4.7.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NrstMode {
    /// 0b01: "a low level on the NRST pin generates system reset; internal
    /// RESET is not propagated to the NRST pin."
    Input,
    /// 0b10: "PF2 GPIO: only internal RESET is possible".
    Gpio,
    /// 0b11: "the NRST pin is configured in reset input/output (legacy)
    /// mode", as the chip is shipped.
    Bidirectional,
}

impl NrstMode {
    /// The mode that NRST_MODE `value` selects, or why there is none.
    pub fn from_option(value: u32) -> Result<NrstMode, String> {
        match value {
            0b01 => Ok(NrstMode::Input),
            0b10 => Ok(NrstMode::Gpio),
            0b11 => Ok(NrstMode::Bidirectional),
            _ => Err(format!("option NRST_MODE is {value:#04b}, which RM0490 reserves")),
        }
    }

    /// Whether a low level on the pin resets the chip.
    fn resets(self) -> bool {
        self != NrstMode::Gpio
    }
}

/// The signal that changes its level when something wakes the chip from
/// Standby or Shutdown, with [`Shared::woken_until`] set.
pub const WOKEN: &str = "PWR_WOKEN";

/// What the reset logic hears of a reset from.
pub(crate) struct Sources {
    /// The pin that carries NRST and what its driver is like, if a pin does.
    pub nrst: Option<(Pin, Electricals)>,
    /// The net of [`WOKEN`].
    pub woken: NetId,
}

/// The reset logic: what its family has, the pin that carries NRST and the
/// chip's driver on it, if a pin does, whether IRHEN is set, and its times.
#[derive(Clone)]
pub(crate) struct Logic {
    traits: Traits,
    nrst: Option<(Pin, DriverId)>,
    /// The net of [`WOKEN`].
    woken: NetId,
    irhen: bool,
    times: Times,
    detector: Option<Detector>,
}

/// Add the reset logic to the chip being built, with `traits`, which hears of
/// resets from `sources`, built in `mode`, with IRHEN set if `irhen` and
/// the chip's `times`.
///
/// The pin has its pull-up from the moment the chip is built if it is the
/// reset pin. A reset puts the reset logic's drive back to that, as it does
/// every `async` peripheral's, and the reset logic drives the pin low after
/// power-on itself.
pub(crate) fn add(
    sim: &mut sim::Builder,
    builder: &mut Layout,
    traits: Traits,
    sources: &Sources,
    mode: NrstMode,
    irhen: bool,
    times: Times,
) {
    let woken = sources.woken;
    let nrst = sources.nrst.as_ref().map(|(pin, electricals)| {
        let driver = sim.driver_add(pin.net, electricals.clone());
        if mode.resets() {
            let now = sim.now();
            sim.nets_mut().drive(driver, Drive::PullUp, now);
        }
        (*pin, driver)
    });
    let detector = traits.has_brown_out.then(|| Detector::new(sim));
    let logic = Logic { traits, nrst, woken, irhen, times, detector };
    builder.unmapped("RESET", Async::new(logic, behaviour));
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
    /// A software reset: the chip is reset at once, and the function sees
    /// it through when the reset starts it again.
    ///
    /// RM0490 rev 6 section 6.1.2: a software reset is a system reset.
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        cx.hold_in_reset(Reset::Software);
        true
    }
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

/// What is to be done at cycle `now` of `clock`, with `input` the
/// pin's input, the option bytes loaded at cycle `loaded`
/// unless the chip skipped the wait after power-on, `resets` whether a
/// low level on the pin resets the chip once it has been let go, and `other`
/// that of [`Times`].
fn seen(
    nets: &Nets,
    input: InputId,
    clock: &Clock,
    loaded: Option<u64>,
    (resets, other): (bool, Time),
    now: u64,
) -> Seen {
    let loaded = loaded.map(|cycle| clock.time_of_edge(cycle));
    // NRST low since before the option bytes were loaded holds the
    // power-on reset, whatever the mode.
    //
    // RM0490 rev 6 section 8.3.15.
    let power_on = |fell: Time| loaded.is_some_and(|loaded| fell <= loaded);
    let mut seen = Seen { state: State::Running, pulse: None, unclear: None };
    let (at, level) = nets.reading_stretch_at(input, clock.time_of_edge(now));
    match level {
        Level::Low if power_on(at) => seen.state = State::Low(Reset::PowerOn),
        Level::Low if resets => seen.state = State::Low(Reset::External),
        Level::High => {
            let before =
                (at > Time::ZERO).then(|| nets.reading_stretch_at(input, at - Time::from_ps(1)));
            let Some((fell, Level::Low)) = before else { return seen };
            let cause = if power_on(fell) { Reset::PowerOn } else { Reset::External };
            if cause == Reset::External && !resets {
                return seen;
            }
            let end = if cause == Reset::External { at + other } else { at };
            // The chip is in reset for a cycle at least.
            let release = clock.edge_at_or_after(end).max(clock.edge_at_or_after(fell) + 1);
            if release > now {
                seen.state = State::Starting { cause, release };
            }
            if cause == Reset::External && at > clock.time_of_edge(now.saturating_sub(1)) {
                seen.pulse = Some((fell, at));
            }
        }
        Level::Floating | Level::Unknown | Level::Conflict if resets => {
            seen.unclear = Some((level, at));
        }
        _ => {}
    }
    seen
}

async fn behaviour(cx: Cx<Logic>) {
    let detector = cx.regs(|logic| logic.detector);
    let levels = cx.access(|_, bus| bus.shared::<Shared>().loaded.brown_out);
    let Some((detector, levels)) = detector.zip(levels) else {
        return reset(&cx, cx.powered_at()).await;
    };
    let powered = match cx.last_reset() {
        None | Some((Reset::PowerOn, _)) => detector.power_on(&cx, levels).await,
        _ => cx.powered_at(),
    };
    let rest: [Part<'_>; 2] =
        [Box::pin(detector.watch(&cx, levels)), Box::pin(reset(&cx, powered))];
    // A brown-out ends the rest, which would let the chip go if NRST changed
    // too. The reset starts the model again.
    first(rest).await;
}

/// A part of the reset logic, which runs beside the others.
type Part<'a> = std::pin::Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// See to every reset but the brown-out's, with the chip's supply up since
/// `powered`.
async fn reset(cx: &Cx<Logic>, powered: Time) {
    let Logic { traits, nrst, woken, irhen, times, .. } = cx.regs(|logic| logic.clone());
    let mode = cx.access(|_, bus| bus.shared::<Shared>().loaded.nrst_mode);
    // The options may have changed what the pin is since the chip was built.
    let nrst = nrst.filter(|&(_, driver)| {
        if !traits.shows_power_on {
            cx.drive(driver, if mode.resets() { Drive::PullUp } else { Drive::HighZ });
        }
        traits.shows_power_on || mode.resets()
    });
    let loaded = times.temporization.map(|temporization| {
        cx.nets(|_, clock| clock.edge_at_or_after(powered + temporization) + traits.load_cycles)
    });
    if let Some(loaded) = loaded
        && cx.now() < loaded
    {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        if let Some((_, driver)) = nrst.filter(|_| traits.shows_power_on) {
            cx.drive(driver, Drive::Low);
        }
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        cx.until(loaded).await;
        // The reset pin's pull-up, in every mode until the chip is let go.
        if let Some((_, driver)) = nrst {
            cx.drive(driver, Drive::PullUp);
        }
    }
    if let Some((cause, at)) = cx.last_reset()
        && !matches!(cause, Reset::PowerOn | Reset::External)
    {
        let shown = nrst.filter(|_| mode == NrstMode::Bidirectional);
        match cause {
            Reset::Standby | Reset::Shutdown => {
                let modes = (mode.resets(), traits.shows_power_on);
                standby(cx, nrst, modes, woken, at).await;
            }
            _ => internal(cx, cause, shown, (irhen, times.other), at).await,
        }
    }
    let Some((Pin { net, input }, driver)) = nrst else {
        cx.access(|_, bus| bus.reset_release());
        return std::future::pending().await;
    };
    loop {
        let changed = cx.changed(net);
        let now = cx.now();
        let resets = (mode.resets(), times.other);
        let seen = cx.nets(|nets, clock| seen(nets, input, clock, loaded, resets, now));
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
                // RM0490 rev 6 section 6.1.2: "System reset sets all registers
                // to their reset values".
                cx.access(|_, bus| bus.hold_in_reset(cause));
                changed.await;
            }
            State::Starting { cause, release } => {
                // Resets the chip if a pulse came and went unseen.
                cx.access(|_, bus| bus.hold_in_reset(cause));
                if first([cx.until(release), changed]).await.0 == 0 {
                    cx.access(|_, bus| bus.reset_release());
                }
            }
            State::Running => {
                cx.access(|_, bus| bus.reset_release());
                if mode == NrstMode::Gpio {
                    // The pin is the GPIO port's now.
                    cx.drive(driver, Drive::HighZ);
                    return std::future::pending().await;
                }
                changed.await;
            }
        }
    }
}

/// See through Standby or Shutdown, which the chip went into at cycle `at`,
/// with the pin that carries NRST and the chip's driver on it if a pin does,
/// `resets` whether a low level on it resets the chip, and `shows` whether the
/// chip drives it low as it wakes.
///
/// Once woken, the chip has NRST as "Reset input/output and driven low by the
/// system until it is reconfigured to the expected mode when the option bytes
/// are loaded" (RM0490 rev 6 section 6.1.2). That holds in every mode, so a
/// board that keeps NRST low then keeps the chip in reset, as after power-on.
/// Not settled: the section times it from the end of tRSTTEMPO, at least 270 µs
/// on the STM32C031, but the chip wakes in 35 µs at most (DS13867 rev 4 table
/// 36). The model takes the pin to be low for the wake-up time.
async fn standby(
    cx: &Cx<Logic>,
    nrst: Option<(Pin, DriverId)>,
    (resets, shows): (bool, bool),
    woken: NetId,
    at: u64,
) {
    let began = cx.nets(|_, clock| clock.time_of_edge(at));
    let until = loop {
        let changed = [Some(woken), nrst.map(|(pin, _)| pin.net)].into_iter().flatten();
        let changed: Vec<_> = changed.map(|net| cx.changed(net)).collect();
        if let Some((Pin { net, input }, _)) = nrst.filter(|_| resets) {
            let now = cx.now();
            let (low, level) = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                let since = (Bound::Excluded(began), Bound::Included(now));
                let mut changes = nets.reading_changes_in(input, since);
                (changes.any(|change| change.to == Level::Low), nets.reading_stretch_at(input, now))
            });
            if low {
                // Resets the chip, and this model with it.
                cx.access(|_, bus| bus.hold_in_reset(Reset::External));
                return std::future::pending().await;
            }
            if let Some(finding) = Finding::unclear_input(level.1, net, level.0, BY) {
                cx.report(finding);
            }
        }
        if let Some(until) = cx.access(|_, bus| bus.shared::<Shared>().woken_until) {
            break until;
        }
        first(changed).await;
    };
    let until = cx.nets(|_, clock| clock.edge_at_or_after(until));
    if let Some((Pin { net, input }, driver)) = nrst.filter(|_| shows) {
        cx.drive(driver, Drive::Low);
        cx.until(until).await;
        let mut changed = cx.changed(net);
        cx.drive(driver, Drive::PullUp);
        // The pin rises after this poll, unless the board holds it low.
        loop {
            changed.await;
            changed = cx.changed(net);
            if cx.nets(|nets, _| nets.reading(input)) != Level::Low {
                break;
            }
        }
    } else {
        cx.until(until).await;
    }
    cx.access(|_, bus| bus.reset_release());
}

/// See through an internal reset after `cause` that began at cycle `at`,
/// with the pin and the chip's driver on it if the reset shows on NRST, and
/// with IRHEN set if `irhen`, and `other` as [`Times`] has it.
///
/// On NRST, the pulse holds the chip in reset until NRST rises, which the
/// rest of the reset logic sees to. Otherwise the chip is let go after `other`,
/// and after a cycle at least. Not settled: no document of ST's gives how long
/// an internal reset that does not show on NRST lasts.
async fn internal(
    cx: &Cx<Logic>,
    cause: Reset,
    nrst: Option<(Pin, DriverId)>,
    (irhen, other): (bool, Time),
    at: u64,
) {
    // A reset from outside the chip's own logic, such as a test's, does not
    // hold the chip. This one holds it, from the cycle it began.
    cx.access(|_, bus| bus.hold_in_reset(cause));
    let Some((Pin { net, input }, driver)) = nrst else {
        let end = cx.nets(|_, clock| clock.edge_at_or_after(clock.time_of_edge(at) + other));
        cx.until(end.max(at + 1)).await;
        cx.access(|_, bus| bus.reset_release());
        return;
    };
    let began = cx.nets(|_, clock| clock.time_of_edge(at));
    let end = cx.nets(|_, clock| clock.edge_at_or_after(began + PULSE));
    if cx.now() < end {
        cx.drive(driver, Drive::Low);
        cx.until(end).await;
    }
    // RM0490 rev 6 section 4.7.6, IRHEN: "Internal resets drives NRST pin low
    // until it is seen as low level".
    let seen_low = || {
        let now = cx.now();
        cx.nets(|nets, clock| {
            let since = (Bound::Excluded(began), Bound::Included(clock.time_of_edge(now)));
            nets.reading_at(input, began) == Level::Low
                || nets.reading_changes_in(input, since).any(|change| change.to == Level::Low)
        })
    };
    while irhen && !seen_low() {
        cx.changed(net).await;
    }
    cx.drive(driver, Drive::PullUp);
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
