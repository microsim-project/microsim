//! The reset logic: how long a BOR holds the chip, the RST/NMI pin and its
//! register SFRRPCR, and the PUC that the core asks for. SLAU445I sections
//! 1.2, 1.7 and 1.14.3.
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
//! RST/NMI is in its reset function after every PUC, as SFRRPCR's bits are
//! all `-0` or `-1` (figure 1-20). Then "the RST/NMI pin is active low, and
//! a pulse applied to this pin that meets the reset timing specifications
//! generates a BOR-type device reset", SLASE59F section 7.1.4: the chip is
//! held in reset while the pin is low, [`Reset::External`], which sets
//! SYSRSTIV's flag 04h, and for tWAKE-UP-RESET after it rises, as that is
//! measured from "the edge of an external wake-up signal". A low pulse
//! shorter than tRESET, the "Pulse duration required at RST/NMI pin to
//! accept a reset", at least 2 µs, may or may not reset the chip, and is a
//! finding. The model resets it. SYSFLTE enables "a digital filter that
//! suppresses short pulses", SLAU445I section 1.7, whose pulses the
//! documents do not give: with it or without, such a pulse is a finding.
//! A pin low through the power-on reset makes it one by the pin when the
//! model first sees it, so SYSRSTIV gives the brownout's 02h and then 04h.
//!
//! SYSNMI selects the NMI function: "The external NMI is edge sensitive and
//! its edge is selectable by SYSNMIIES", and sets NMIIFG, which requests the
//! user NMI with NMIIE set, see [`crate::fr2xx::sfr`]. The pin does not
//! reset the chip then. "Modifying this bit can trigger an NMI", SYSNMIIES
//! with SYSNMI set, which faults, as the documents do not say when.
//!
//! The pin has a pull resistor, a pullup after a PUC: SYSRSTUP selects a
//! pullup or a pulldown. SLASE59F gives its resistance nowhere, so the model
//! takes the ports' RPull, tables 5-10 and 5-11. SYSRSTRE disables it, and
//! with it TEST's pulldown, erratum PORT28 in SLAZ664S: TEST has no model,
//! so clearing SYSRSTRE faults. A level that nobody knows, or a pin that
//! floats, is a finding.
//!
//! The core asks for a PUC when it fetches an instruction from the
//! peripherals' addresses, 0h to 0FFFh, SLAU445I sections 1.2 and 1.9.1. The
//! reset logic takes the request: it holds the chip in reset, as
//! [`Reset::Software`], and sets SYSRSTIV's flag 1Eh, "Peripheral area fetch
//! (PUC)", SLASE59F table 6-9.
//!
//! A POR or a PUC that a peripheral starts holds the chip for a cycle.
//!
//! In LPM3.5 and LPM4.5 the chip is held in reset, see [`crate::fr2xx::pmm`].
//! The RAM loses its supply as it enters one, "The SRAM content is lost",
//! SLAU445I section 1.4.3. The reset logic waits for a wake-up event, which
//! the ports and the RTC signal on a net of the chip's, `PMM.WAKE`, and
//! then sets SYSRSTIV's flag 08h, "LPMx.5 wakeup (BOR)", SLASE59F table 6-9,
//! and lets the chip go after the wake-up time, from the event to "the
//! first instruction of the user program", table 5-3 and its note 2. That
//! is tWAKE-UP LPM3.5 from LPM3.5, and from LPM4.5 tWAKE-UP LPM4.5, which
//! is longer with SVSHE clear, as "enabling the SVS also results in
//! approximately 10 times faster start-up time", SLAU445I section 2.2.4. Each
//! is a parameter of the chip's description. RST/NMI low in LPM3.5 or LPM4.5
//! resets the chip as it does otherwise: "Pulling the reset pin during the
//! LPM4.5 low-power reset state causes the device to enter its default reset
//! state", section 2.2.5.
//!
//! Not modelled: "The external RST/NMI terminal is pulled low on a BOR reset
//! condition", SLAU445I section 2.2.10, for a time that the documents do not
//! give, and Spy-Bi-Wire, which shares the pin.
//!
//! The reset logic is not reset by a reset, but a reset starts the model
//! again, as it does every `async` peripheral. So it works out from the
//! time of power-on, whether the chip is held and the pin's history what is
//! left to do. It sees each change of the pin as it comes, also between two
//! edges of MCLK, and while MCLK is stopped.

// TODO: measure on an MSP430FR2433 how long a POR and a PUC hold the chip in
// reset. SLAU445I figure 1-1 has the PUC logic clocked by MCLK, and gives no
// time.
// TODO: measure on an MSP430FR2433 how long a BOR pulls RST/NMI low, and the
// resistance of its pull resistor.

use microsim_core::param::Params;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Sim, Time, first};
use microsim_core::{ComponentId, Finding, PeripheralFault};
use microsim_desc::Chip;

use super::sfr::{IFG1, RPCR, ifg1, rpcr};
use super::sys::{Depth, Lpmx5, Shared, depth, flag, source};
use super::{read_lane, write_lane};
use crate::port::Pin;
use crate::reset::{BY, last_pulse, nmi_edges_after};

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

/// What the reset logic needs to see the chip through LPM3.5 and LPM4.5.
#[derive(Clone, Copy, Debug)]
pub struct Wake {
    /// The net on which the ports and the RTC wake the chip.
    pub net: NetId,
    /// The address of the RAM, which loses its supply.
    pub ram: u32,
    /// tWAKE-UP LPM3.5.
    pub lpm35: Time,
    /// tWAKE-UP LPM4.5 with SVSHE clear, and with it set.
    pub lpm45: [Time; 2],
}

/// What the reset logic of `chip` needs for LPM3.5 and LPM4.5, with the
/// wake-up net `net` and the RAM at `ram`.
///
/// The wake-up times are the description's checked parameters
/// `tWAKE-UP-LPM3.5`, `tWAKE-UP-LPM4.5` and `tWAKE-UP-LPM4.5-NOSVS`, as
/// `params` choose their values.
pub fn wake(
    chip: &Chip,
    params: &Params,
    (sim, component): (&Sim, ComponentId),
    (net, ram): (NetId, u32),
) -> Result<Wake, String> {
    let time = |symbol: &str| {
        let parameter = chip.parameter(symbol).filter(|parameter| parameter.checked);
        let Some(parameter) = parameter.filter(|parameter| parameter.time().is_some()) else {
            return Err(format!("its description needs a checked parameter {symbol}, a time"));
        };
        parameter.time_in(params, sim, component)
    };
    let lpm35 = time("tWAKE-UP-LPM3.5")?;
    let lpm45 = [time("tWAKE-UP-LPM4.5-NOSVS")?, time("tWAKE-UP-LPM4.5")?];
    Ok(Wake { net, ram, lpm35, lpm45 })
}

/// RST/NMI: its pin, the driver of its pull resistor and the address of
/// SFRRPCR.
#[derive(Clone, Copy, Debug)]
pub struct Rst {
    pub pin: Pin,
    pub pull: DriverId,
    pub sfrrpcr: u32,
}

/// The reset logic.
#[derive(Clone, Debug)]
pub struct Logic {
    /// How long a BOR holds the chip.
    delay: Time,
    /// Whether power-on holds it too: a test may skip that.
    at_power_on: bool,
    rst: Rst,
    /// tRESET's minimum.
    shortest: Time,
    /// The core asked for a PUC, which has yet to set its flag.
    fetched: bool,
    /// When SYSNMI was set: the pin's edges from then on count.
    nmi_since: Option<Time>,
    /// What the pull resistor drives.
    pulled: Drive,
    /// When the last pulse fell that was reported as too short.
    reported: Option<Time>,
    /// What it needs for LPM3.5 and LPM4.5.
    wake: Wake,
}

impl MemoryMapped for Logic {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(read_lane(cx.shared::<Shared>().sfr[RPCR], addr - self.rst.sfrrpcr, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let old = cx.shared::<Shared>().sfr[RPCR];
        let new = write_lane(old, addr - self.rst.sfrrpcr, size, value) & rpcr::BITS;
        if old & rpcr::SYSRSTRE != 0 && new & rpcr::SYSRSTRE == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "SYSRSTRE cleared, which disables TEST's pulldown too (erratum PORT28), \
                       and TEST has no model",
            });
        }
        if old & new & rpcr::SYSNMI != 0 && (old ^ new) & rpcr::SYSNMIIES != 0 {
            return Err(PeripheralFault::Undefined {
                what: "SYSNMIIES changed with SYSNMI set, which \"can trigger an NMI\"",
            });
        }
        if old & rpcr::SYSNMI == 0 && new & rpcr::SYSNMI != 0 {
            self.nmi_since = Some(cx.time());
        }
        cx.shared_mut::<Shared>().sfr[RPCR] = new;
        Ok(())
    }
}

impl Registers for Logic {
    /// The core asks for a PUC only when it fetches from where it may not.
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.fetched = true;
        cx.hold_in_reset(Reset::Software);
        true
    }

    /// The PUC that the core asked for sets its flag. A reset leaves what
    /// the pull resistor drives, and which pulse was reported, so that a
    /// reset that a pulse starts does not report it again.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if self.fetched && cause == Reset::Software {
            cx.shared_mut::<Shared>().resets |= flag(source::FETCH);
        }
        let (pulled, reported) = (self.pulled, self.reported);
        self.clone_from(initial);
        (self.pulled, self.reported) = (pulled, reported);
    }
}

/// The reset logic, with RST/NMI `rst`.
///
/// It holds the chip in reset for `delay` after a BOR, and after power-on
/// if `at_power_on`. A low pulse of `shortest` on the pin surely resets the
/// chip. The pull resistor drives the pin with `pulled` at power-on. `wake`
/// sees the chip through LPM3.5 and LPM4.5.
pub fn new(
    (delay, at_power_on): (Time, bool),
    rst: Rst,
    shortest: Time,
    pulled: Drive,
    wake: Wake,
) -> Async<Logic> {
    let logic = Logic {
        delay,
        at_power_on,
        rst,
        shortest,
        fetched: false,
        nmi_since: None,
        pulled,
        reported: None,
        wake,
    };
    Async::new(logic, behaviour)
}

/// What the pull resistor drives with SFRRPCR at `value`.
pub fn pull(value: u16) -> Drive {
    match value & rpcr::SYSRSTUP != 0 {
        true => Drive::PullUp,
        false => Drive::PullDown,
    }
}

async fn behaviour(cx: Cx<Logic>) {
    let Logic { delay, at_power_on, rst, wake, .. } = cx.regs(|logic| logic.clone());
    lpmx5(&cx, rst, wake).await;
    let start = cx.now();
    let started = cx.nets(|_, clock| clock.time_of_edge(start));
    let powered = cx.nets(|_, clock| clock.edge_at_or_after(cx.powered_at() + delay));
    let held_now = cx.running_since().is_none();
    let by_pin = held_now && matches!(cx.last_reset(), Some((Reset::External, _)));
    let power_on = at_power_on && start < powered && !by_pin;
    if power_on {
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
    }
    let bor = cx.last_reset().is_some_and(|(cause, _)| depth(cause).is_ok_and(|d| d >= Depth::Bor));
    // The cycle until which a reset holds the chip, whatever the pin does,
    // while one holds it. A reset that the model did not start, such as a
    // PUC, or the power-on reset of a chip that skips the wait, holds it
    // too.
    let mut held = match () {
        () if power_on => Some(powered),
        () if !held_now => None,
        () if by_pin => Some(start),
        () if bor => Some(cx.nets(|_, clock| clock.edge_at_or_after(started + delay))),
        () => Some(start + 1),
    };
    // When the last edge of the pin came that the NMI has seen.
    let mut seen = started;
    let mut seen_low = fall_seen(&cx, rst, by_pin);
    loop {
        let changed = cx.changed(rst.pin.net);
        let written = cx.written();
        let now = cx.now();
        let sfrrpcr = cx.access(|_, bus| bus.shared::<Shared>().sfr[RPCR]);
        drive_pull(&cx, rst, sfrrpcr);
        // A reset selects the reset function, so the chip runs.
        if sfrrpcr & rpcr::SYSNMI != 0 {
            let since = cx.regs(|logic| logic.nmi_since).unwrap_or(started);
            let falling = sfrrpcr & rpcr::SYSNMIIES != 0;
            if nmi_edges_after(&cx, rst.pin, (seen.max(since), falling), &mut seen) {
                cx.access(|_, bus| bus.shared_mut::<Shared>().sfr[IFG1] |= ifg1::NMIIFG);
            }
            first([changed, written]).await;
            continue;
        }
        let (at, level, pulse) = cx.nets(|nets, _| {
            let history = nets.readings(rst.pin.input);
            let &(at, level) = history.last().expect("a net's history is never empty");
            (at, level, last_pulse(history, started))
        });
        if let Some((fell, rose)) = pulse {
            check_pulse(&cx, rst.pin, fell, rose);
        }
        match seen_level(level, at, pulse, &mut seen_low) {
            Level::Low => {
                match held {
                    None => cx.access(|_, bus| bus.hold_in_reset(Reset::External)),
                    Some(_) if by_pin => {}
                    // Power-on or a lesser reset holds the chip, and the pin
                    // makes it a reset by the pin, which starts this model
                    // again.
                    Some(_) => cx.access(|_, bus| bus.hold_in_reset_again(Reset::External)),
                }
                first([changed, written]).await;
            }
            Level::High => {
                let release = match held {
                    Some(_) if by_pin => {
                        let rose = cx.nets(|_, clock| clock.edge_at_or_after(at + delay));
                        Some(rose.max(start + 1))
                    }
                    held => held,
                };
                let Some(release) = release else {
                    first([changed, written]).await;
                    continue;
                };
                if release <= now || first([cx.until(release), changed, written]).await.0 == 0 {
                    cx.access(|_, bus| bus.release_reset());
                    held = None;
                }
            }
            Level::Floating | Level::Unknown | Level::Conflict => {
                if let Some(finding) = Finding::unclear_input(level, rst.pin.net, at, BY) {
                    cx.report(finding);
                }
                first([changed, written]).await;
            }
        }
    }
}

/// See the chip through LPM3.5 or LPM4.5, if it entered one as it reset.
///
/// It takes the RAM's supply, waits for a wake-up event, and lets the chip go
/// the wake-up time after it, unless RST/NMI resets the chip first.
async fn lpmx5(cx: &Cx<Logic>, rst: Rst, wake: Wake) {
    let off = matches!(cx.last_reset(), Some((Reset::Standby | Reset::Shutdown, _)));
    if !off || cx.running_since().is_some() {
        return;
    }
    cx.access(|_, bus| bus.memory(MemoryRequest::PowerOff(wake.ram)));
    drive_pull(cx, rst, cx.access(|_, bus| bus.shared::<Shared>().sfr[RPCR]));
    let (woken, lpmx5) = loop {
        let changed = [cx.changed(rst.pin.net), cx.changed(wake.net)];
        if by_rst(cx, rst) {
            return std::future::pending().await;
        }
        let lpmx5 = cx.access(|_, bus| bus.shared::<Shared>().lpmx5);
        let lpmx5 = lpmx5.expect("the PMM has the chip enter LPM3.5 or LPM4.5 as it resets");
        if let Some(woken) = lpmx5.woken {
            break (woken, lpmx5);
        }
        first(changed).await;
    };
    cx.access(|_, bus| bus.shared_mut::<Shared>().resets |= flag(source::LPMX5));
    let time = match lpmx5 {
        Lpmx5 { rtc: true, .. } => wake.lpm35,
        Lpmx5 { svs, .. } => wake.lpm45[usize::from(svs)],
    };
    let until = cx.nets(|_, clock| clock.edge_at_or_after(woken + time));
    loop {
        let changed = cx.changed(rst.pin.net);
        if by_rst(cx, rst) {
            return std::future::pending().await;
        }
        if cx.now() >= until || first([cx.until(until), changed]).await.0 == 0 {
            break;
        }
    }
    cx.access(|_, bus| {
        bus.shared_mut::<Shared>().lpmx5 = None;
        bus.release_reset();
    });
}

/// Reset the chip by RST/NMI `rst`, in its reset function, if the pin is
/// low, and report a level that is not plain. Returns whether it reset it.
fn by_rst(cx: &Cx<Logic>, rst: Rst) -> bool {
    let (at, level) = cx.nets(|nets, _| {
        *nets.readings(rst.pin.input).last().expect("a net's history is never empty")
    });
    match level {
        Level::Low => {
            cx.access(|_, bus| bus.hold_in_reset(Reset::External));
            true
        }
        Level::High => false,
        level => {
            if let Some(finding) = Finding::unclear_input(level, rst.pin.net, at, BY) {
                cx.report(finding);
            }
            false
        }
    }
}

/// Drive the pull resistor of `rst` as SFRRPCR at `value` selects, if it
/// does not already.
fn drive_pull(cx: &Cx<Logic>, rst: Rst, value: u16) {
    let drive = pull(value);
    if cx.regs(|logic| std::mem::replace(&mut logic.pulled, drive)) != drive {
        cx.drive(rst.pull, drive);
    }
}

/// When the pin last fell as the model, starting, has seen it low: that of a
/// reset by the pin, `by_pin`, which started it again.
fn fall_seen(cx: &Cx<Logic>, rst: Rst, by_pin: bool) -> Option<Time> {
    let fell = cx.nets(|nets, _| {
        let history = nets.readings(rst.pin.input);
        history.iter().rev().find(|&&(_, level)| level == Level::Low).map(|&(at, _)| at)
    });
    fell.filter(|_| by_pin)
}

/// The pin's `level` since `at`, as the model takes it: low after a `pulse`
/// that came and went between two edges unseen, which resets the chip as a
/// low pin does. `seen_low` is when the pin last fell as the model saw it low.
fn seen_level(
    level: Level,
    at: Time,
    pulse: Option<(Time, Time)>,
    seen_low: &mut Option<Time>,
) -> Level {
    let unseen = pulse.is_some_and(|(fell, _)| Some(fell) != *seen_low);
    let level = if unseen { Level::Low } else { level };
    if level == Level::Low {
        *seen_low = Some(pulse.map_or(at, |(fell, _)| fell));
    }
    level
}

/// Report a low pulse from `fell` to `rose` on `pin` that is shorter than
/// tRESET, once.
fn check_pulse(cx: &Cx<Logic>, pin: Pin, fell: Time, rose: Time) {
    let shortest = cx.regs(|logic| logic.shortest);
    if rose - fell >= shortest || cx.regs(|logic| logic.reported) == Some(fell) {
        return;
    }
    cx.regs(|logic| logic.reported = Some(fell));
    cx.report(Finding::pulse_duration(pin.net, fell, BY));
}
