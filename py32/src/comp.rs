//! The comparators, COMP1 and COMP2: the PY32F030 Reference Manual V1.6 ("RM")
//! chapter 15.
//!
//! The PY32F030 Datasheet V1.8 ("DS") has their delays, in table 5-26.
//!
//! An async peripheral for each (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function wakes when the comparison, the
//! settings or the output changes.
//!
//! A comparator is high while the voltage of its positive input is at or above
//! that of its negative input. INPSEL and INMSEL select the inputs (sections
//! 15.4.1 and 15.4.3): pins, whatever the mode of their GPIO, VCC, or a
//! quarter, a half, three quarters or all of VREFINT, the parameter of the
//! chip's description. With WINMODE a comparator takes the other's positive
//! input instead (section 15.3.5). An input whose voltage nobody knows is a
//! finding, and the comparator is low.
//!
//! HYST switches the hysteresis of both comparators on, 20 mV: the output rises
//! 10 mV above the negative input, and falls 10 mV below it.
// TODO: measure on hardware: where the 20 mV lie. No document says.
//!
//! The output follows a change of the comparison after the propagation delay,
//! 40 ns in high speed mode and 0.9 µs in medium speed mode. A comparison that
//! changes back within it changes nothing. A latch then takes the level at the
//! next edge of the comparator's clock, and the filter, with FLTEN, passes it
//! on once it has held for FLTCNT + 1 periods (figure 15-3). RCC_CCIPR selects
//! the clock: PCLK, or the LSI or the LSE (section 15.3.3).
// TODO: measure on hardware: whether an output without the filter waits for
// the clock. Section 15.3.3 has a latch on it, but the notes of section 8.6.17
// ask for the clock only before FLTEN.
//!
//! POLARITY reverses the output, which goes to COMP_OUT, to the pins as the
//! signal `<name>_OUT`, and to EXTI's line 17 or 18, whose interrupt it is. A
//! comparator that is off is low before POLARITY.
// TODO: measure on hardware: what COMP_OUT reads with the comparator off and
// POLARITY set.
//!
//! A comparator is low until it has started: 5 µs after EN, or 15 µs in medium
//! speed mode, and for a part of VREFINT 200 µs after SCALER_EN, the longest
//! that DS gives. Reading COMP_OUT before is a finding.
//!
//! LOCK makes COMPx_CSR read-only but for PWRMODE, until the chip is reset
//! (section 15.3.4).
//!
//! COMP1_CSR's HYST and SCALER_EN are for both comparators. COMP2 needs
//! SCALER_EN for a part of VREFINT too (Puya's application note AN1065 V1.6
//! section 6).
//!
//! Not modelled, and a fault:
//!
//! - the temperature sensor as an input, and reserved inputs and bits
//! - a part of VREFINT without SCALER_EN, and WINMODE in both comparators,
//!   which section 15.4.1 rules out
//! - a change of COMPx_FR while the comparator is on (section 15.3.8)
//! - Stop mode with a comparator that is on and has PCLK as its clock (section
//!   15.3.3), or that is in high speed mode with the low-power regulator
//!   (section 15.3.7)
//! - a reset by RCC_APBRSTR2 of a comparator that is locked, of which sections
//!   15.3.3 and 15.3.4 do not say whether it ends the lock
//! - the comparators as break inputs, clears or captures of the timers, which
//!   [`crate::syscfg`] and [`crate::timer`] refuse

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::Gate;
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::kernel::Kernel;
use crate::rcc::COMPSEL;

pub mod reg {
    pub const CSR: u32 = 0x00;
    pub const FR: u32 = 0x04;
}

// COMPx_CSR, sections 15.4.1 and 15.4.3.
pub const EN: u32 = 1 << 0;
/// In COMP1_CSR only.
pub const SCALER_EN: u32 = 1 << 1;
pub const INMSEL: u32 = 0xF << 4;
pub const INPSEL: u32 = 0b11 << 8;
pub const WINMODE: u32 = 1 << 11;
pub const POLARITY: u32 = 1 << 15;
/// In COMP1_CSR only.
pub const HYST: u32 = 1 << 16;
pub const PWRMODE: u32 = 0b11 << 18;
const MEDIUM_SPEED: u32 = 0b01 << 18;
pub const COMP_OUT: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
const BOTH_HAVE: u32 = EN | INMSEL | INPSEL | WINMODE | POLARITY | PWRMODE | COMP_OUT | LOCK;

// COMPx_FR, sections 15.4.2 and 15.4.4.
pub const FLTEN: u32 = 1 << 0;
const FLTCNT: u32 = 0xFFFF << 16;

/// The registers of a comparator, with the reset values of section 15.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: reg::CSR, reset: Some(0) },
    ModelledRegister { name: "FR", offset: reg::FR, reset: Some(0) },
];

/// The signals of a comparator on the pins.
pub const SIGNALS: &[(&str, Direction)] = &[("OUT", Direction::Out)];

/// The pins of the positive inputs, by INPSEL. The fourth of COMP1 is reserved.
const PLUS: [&[(char, usize)]; 2] =
    [&[('B', 8), ('B', 2), ('A', 1)], &[('B', 4), ('B', 6), ('A', 3), ('F', 3)]];

/// tD, typical, of DS table 5-26, in high speed and medium speed mode.
const DELAY: [Time; 2] = [Time::from_ns(40), Time::from_ns(900)];
/// tSTART, at most, in high speed and medium speed mode. DS table 5-26.
const START: [Time; 2] = [Time::from_us(5), Time::from_us(15)];
/// tSTART_SCALER, at most. DS table 5-26.
const SCALER_START: Time = Time::from_us(200);
/// Half of Vhys of DS table 5-26, in volts.
const HALF_HYSTERESIS: f64 = 0.010;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip, which nothing outside it loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What reads of the inputs are reported as.
const BY: &str = "a comparator's input";

/// Add a comparator, with its output `<name>_OUT`.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let which = match description.name.as_str() {
        "COMP1" => 0,
        "COMP2" => 1,
        name => panic!("{name} is neither COMP1 nor COMP2"),
    };
    let wiring = Wiring::new(which, cx);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        which,
        wiring: Arc::new(wiring),
        csr: 0,
        fr: 0,
        scaler_since: Time::ZERO,
        enabled: None,
        above: false,
        clear: true,
        latching: None,
        latched: false,
        filtering: None,
        out: false,
        driven: None,
        aimed: None,
        aimed_at: Time::ZERO,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// The nets by which a comparator tells the other what both need, one for each
/// of [`WIRED`].
type Wires<T> = [T; 5];

/// The bits of a comparator's register that the other looks at: INPSEL and
/// WINMODE, and for COMP2, those that only COMP1 has.
const WIRED: Wires<u32> = [1 << 8, 1 << 9, WINMODE, HYST, SCALER_EN];

/// What a comparator is connected to.
struct Wiring {
    out: DriverId,
    /// This comparator's bits [`WIRED`].
    own: Wires<DriverId>,
    /// The other's.
    others: Wires<NetId>,
    /// The comparator proper, which registers aim at its inputs.
    crossing: InputId,
    rails: Rails,
    /// This chip's internal reference, in volts.
    vrefint: f64,
}

impl Wiring {
    fn new(which: usize, cx: &mut Context) -> Self {
        let mut wires = |which: usize| {
            WIRED.map(|bit| cx.signal(&format!("COMP{}_CSR{}", which + 1, bit.trailing_zeros())))
        };
        let (own, others) = (wires(which), wires(1 - which));
        let out = cx.signal(&format!("COMP{}_OUT", which + 1));
        let rails = cx.sim.rails(cx.sim.component()).expect("a PY32F030 has rails");
        let (net, against, volts) = resting(rails);
        Wiring {
            out: cx.sim.add_driver(out, INTERNAL),
            own: own.map(|net| cx.sim.add_driver(net, INTERNAL)),
            others,
            crossing: cx.sim.nets_mut().add_movable_crossing(
                net,
                against,
                volts.as_volts(),
                Time::ZERO,
            ),
            rails,
            vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
        }
    }
}

/// What a comparator compares: a net against a voltage above another.
type Aim = (NetId, NetId, Voltage);

/// Where a comparator that is off is aimed: at what never changes.
fn resting(rails: Rails) -> Aim {
    (rails.gnd, rails.gnd, Voltage::from_volts(1))
}

/// Catch up, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let others = cx.regs(|regs| regs.wiring.others);
    loop {
        let wake = cx.access(|regs, bus| {
            let wake = regs.catch_up(bus);
            regs.drive_out(bus);
            wake.unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let input = cx.regs(|regs| regs.enabled.and(regs.aimed)).map(|(net, ..)| net);
        if let Some(input) = input {
            let nets = others.into_iter().chain([input]).map(|net| cx.changed(net));
            let cycles = wake.map(|cycle| cx.until(cycle));
            first([cx.written(), cx.clock_changed()].into_iter().chain(cycles).chain(nets)).await;
        } else {
            cx.written().await;
        }
    }
}

/// A comparator that is on.
#[derive(Clone, Copy)]
struct Enabled {
    kernel: Kernel,
    since: Time,
}

/// The inputs that the registers select.
struct Inputs {
    plus: NetId,
    /// The negative input is a voltage above a net.
    against: NetId,
    volts: f64,
    /// It is a part of VREFINT, and the scaler has been on since then.
    scaler: Option<Time>,
}

/// The registers, and the comparator behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// 0 for COMP1, 1 for COMP2.
    which: usize,
    wiring: Arc<Wiring>,
    /// COMPx_CSR, but for COMP_OUT.
    csr: u32,
    fr: u32,
    /// When SCALER_EN was last set.
    scaler_since: Time,
    enabled: Option<Enabled>,
    /// The comparison.
    above: bool,
    /// The voltages of the inputs were known when last looked at.
    clear: bool,
    /// The comparison differs from the latch, which takes it at this edge of
    /// the clock.
    latching: Option<u64>,
    latched: bool,
    /// The latch differs from the output, which takes it at this edge.
    filtering: Option<u64>,
    /// The output, before POLARITY.
    out: bool,
    /// What the output's net was last driven to.
    driven: Option<bool>,
    /// What the crossing compares, and since when.
    aimed: Option<Aim>,
    aimed_at: Time,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn drive(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

impl Regs {
    /// 0 in high speed mode, and 1 in medium speed mode.
    fn speed(&self) -> usize {
        usize::from(self.csr & PWRMODE == MEDIUM_SPEED)
    }

    /// The other comparator's bits [`WIRED`], as a register has them.
    fn others(&self, cx: &BusCx) -> u32 {
        iter::zip(WIRED, self.wiring.others)
            .filter(|&(_, net)| cx.nets.level(net) == Level::High)
            .fold(0, |bits, (bit, _)| bits | bit)
    }

    /// COMP1_CSR's HYST and SCALER_EN.
    fn common(&self, cx: &BusCx) -> u32 {
        if self.which == 0 { self.csr } else { self.others(cx) }
    }

    fn inputs(&self, cx: &BusCx) -> Result<Inputs, PeripheralFault> {
        let (own, others) = (self.csr, self.others(cx));
        let (which, select) = match (own & WINMODE != 0, others & WINMODE != 0) {
            (true, true) => return undefined("WINMODE set in both comparators"),
            (true, false) => (1 - self.which, others),
            _ => (self.which, own),
        };
        let pads = |(port, pin): (char, usize)| cx.shared::<Shared>().inputs[&port].pads[pin];
        let Some(&plus) = PLUS[which].get(((select & INPSEL) >> 8) as usize) else {
            return refused("the reserved input 11 of COMP1's INPSEL");
        };
        let (against, volts, scaler) = self.minus(pads, cx)?;
        Ok(Inputs { plus: pads(plus), against, volts, scaler })
    }

    /// The negative input: a voltage above a net, and since when the scaler has
    /// been on, if it is a part of VREFINT.
    // TODO: measure on hardware: which of COMP2's INMSEL 0001 and 0010 is half
    // of VREFINT. The table of section 15.4.3 has it as 0010, where that of
    // COMP1 and Puya's HAL, for both comparators, have 0001.
    fn minus(
        &self,
        pads: impl Fn((char, usize)) -> NetId,
        cx: &BusCx,
    ) -> Result<(NetId, f64, Option<Time>), PeripheralFault> {
        let rails = self.wiring.rails;
        let pin = |pad| Ok((pads(pad), 0.0, None));
        let quarters = match ((self.csr & INMSEL) >> 4, self.which) {
            (4, _) => return Ok((rails.vcc, 0.0, None)),
            (5, _) => return refused("the temperature sensor as a comparator's input"),
            (6, 0) => return pin(('B', 1)),
            (6, _) => return pin(('B', 3)),
            (7, 0) => return refused("the reserved input 0111 of COMP1's INMSEL"),
            (7, _) => return pin(('B', 7)),
            (8, 0) => return pin(('A', 0)),
            (8, _) => return pin(('A', 2)),
            (1, _) => 2.0,
            (2, _) => 3.0,
            (3, _) => 4.0,
            // "Others: 1/4 VREFINT".
            _ => 1.0,
        };
        if self.common(cx) & SCALER_EN == 0 {
            return undefined("a comparator on a part of VREFINT without COMP1_CSR's SCALER_EN");
        }
        let since = match self.which {
            0 => self.scaler_since,
            _ => cx.nets.history(self.wiring.others[4]).last().expect("never empty").0,
        };
        Ok((rails.gnd, self.wiring.vrefint * quarters / 4.0, Some(since)))
    }

    /// When the comparator has started.
    fn ready(&self, enabled: Enabled, scaler: Option<Time>) -> Time {
        let ready = enabled.since + START[self.speed()];
        scaler.map_or(ready, |since| ready.max(since + SCALER_START))
    }

    /// What the crossing compares, by the comparison so far.
    fn aim_at(&self, inputs: &Inputs, cx: &BusCx) -> Aim {
        let hysteresis = match (self.common(cx) & HYST != 0, self.above) {
            (false, _) => 0.0,
            (true, false) => HALF_HYSTERESIS,
            (true, true) => -HALF_HYSTERESIS,
        };
        let microvolts = ((inputs.volts + hysteresis) * 1e6).round() as i64;
        (inputs.plus, inputs.against, Voltage::from_uv(microvolts))
    }

    /// Have the crossing compare `aim`, so that it wakes the function.
    fn aim(&mut self, aim: Aim, cx: &mut BusCx) {
        if self.aimed != Some(aim) {
            (self.aimed, self.aimed_at) = (Some(aim), cx.time());
            let (net, against, volts) = aim;
            cx.aim_crossing(self.wiring.crossing, net, against, volts);
        }
    }

    /// Whether the comparator is high now, by the voltages of its inputs. One
    /// that nobody knows is a finding.
    fn compare(&mut self, inputs: &Inputs, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let (net, against, volts) = self.aim_at(inputs, cx);
        let level = cx.nets.crossing(net, against, volts.as_volts());
        let was_clear =
            std::mem::replace(&mut self.clear, matches!(level, Level::High | Level::Low));
        if self.clear || !was_clear {
            return Ok(level == Level::High);
        }
        let gnd = self.wiring.rails.gnd;
        let unknown = [net, against].into_iter().find(|&net| cx.nets.voltage(net, gnd).is_none());
        match unknown {
            Some(net) if net != self.wiring.rails.vcc => cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            }),
            _ => return refused("a comparator with no voltage known for VCC"),
        }
        Ok(false)
    }

    /// Bring the output up to the cycle being processed. The next cycle at
    /// which something changes by itself.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(enabled) = self.enabled else {
            self.aim(resting(self.wiring.rails), cx);
            return Ok(None);
        };
        let kernel = enabled.kernel;
        self.pass_on(kernel, cx);
        let inputs = self.inputs(cx)?;
        let (now, ready) = (cx.time(), self.ready(enabled, inputs.scaler));
        let above = now >= ready && self.compare(&inputs, cx)?;
        if above != self.above {
            self.above = above;
            // The crossing knows when, between two cycles.
            let crossed = cx.nets.readings(self.wiring.crossing).last().expect("never empty").0;
            let since = crossed.max(self.aimed_at).max(ready).min(now);
            self.latching = match self.latching {
                Some(_) => None,
                None => Some(kernel.at_or_after(since + DELAY[self.speed()], cx)),
            };
            self.pass_on(kernel, cx);
        }
        self.aim(self.aim_at(&inputs, cx), cx);
        let starts = (now < ready).then(|| cx.clock.edge_at_or_after(ready));
        let edges = [self.latching, self.filtering].into_iter().flatten();
        Ok(edges.map(|edge| kernel.cycle_of(edge, cx)).chain(starts).min())
    }

    /// Pass the comparison on through the latch and the filter, up to the cycle
    /// being processed.
    fn pass_on(&mut self, kernel: Kernel, cx: &BusCx) {
        let Some(now) = kernel.now(cx) else { return };
        let due = |edge: Option<u64>| edge.filter(|&edge| edge <= now);
        // The filter sees what the latch held before the edge.
        if due(self.filtering).is_some_and(|at| self.latching.is_none_or(|next| at <= next)) {
            (self.out, self.filtering) = (self.latched, None);
        }
        if let Some(at) = due(self.latching) {
            (self.latched, self.latching) = (self.above, None);
            let periods = if self.fr & FLTEN != 0 { u64::from(self.fr >> 16) + 1 } else { 0 };
            self.filtering = if self.latched == self.out { None } else { Some(at + periods) };
        }
        if due(self.filtering).is_some() {
            (self.out, self.filtering) = (self.latched, None);
        }
    }

    /// The output, after POLARITY.
    fn output(&self) -> bool {
        self.out != (self.csr & POLARITY != 0)
    }

    fn drive_out(&mut self, cx: &mut BusCx) {
        let high = self.output();
        if self.driven != Some(high) {
            self.driven = Some(high);
            cx.drive(self.wiring.out, drive(high));
        }
    }

    // ---- registers ----

    /// The clock that RCC_CCIPR selects.
    fn kernel(&self, cx: &BusCx) -> Result<Kernel, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let kernel = match (shared.ccipr & COMPSEL[self.which] != 0, shared.lsc_is_lse) {
            (false, _) => Kernel::pclk(cx),
            (true, false) => Kernel::Lsi,
            (true, true) => Kernel::Lse,
        };
        if !kernel.is_running(cx) {
            return refused("enabling a comparator while the oscillator that clocks it is off");
        }
        Ok(kernel)
    }

    fn write_csr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let bits = if self.which == 0 { BOTH_HAVE | HYST | SCALER_EN } else { BOTH_HAVE };
        if value & !bits != 0 {
            return refused("a reserved bit of COMPx_CSR");
        }
        let writable = if self.csr & LOCK != 0 { PWRMODE } else { !COMP_OUT };
        let value = self.csr & !writable | value & writable;
        let changed = self.csr ^ value;
        if changed & EN != 0 {
            let kernel = match self.enabled {
                Some(Enabled { kernel, .. }) => kernel,
                None => self.kernel(cx)?,
            };
            let on = value & EN != 0;
            kernel.hold(self.gate, on, cx);
            self.enabled = on.then(|| Enabled { kernel, since: cx.time() });
            (self.above, self.latched, self.out) = (false, false, false);
            (self.clear, self.latching, self.filtering) = (true, None, None);
        }
        if changed & value & SCALER_EN != 0 {
            self.scaler_since = cx.time();
        }
        self.csr = value;
        for (bit, driver) in iter::zip(WIRED, self.wiring.own) {
            if changed & bit != 0 {
                cx.drive(driver, drive(value & bit != 0));
            }
        }
        Ok(())
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("a comparator with its clock disabled in RCC_APBENR2");
        }
        if size != Size::Word {
            return refused("an access to a comparator narrower than a word");
        }
        Ok(())
    }

    /// COMP_OUT, which means nothing before the comparator has started.
    fn read_out(&self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(enabled) = self.enabled {
            let ready = self.ready(enabled, self.inputs(cx)?.scaler);
            if cx.time() < ready {
                cx.report(Finding::busy(cx.time(), "a comparator that has not started yet"));
            }
        }
        Ok(if self.output() { COMP_OUT } else { 0 })
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        Ok(match addr - self.base {
            reg::CSR => self.csr | self.read_out(cx)?,
            reg::FR => self.fr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        match addr - self.base {
            reg::CSR => self.write_csr(value, cx)?,
            reg::FR if value & !(FLTCNT | FLTEN) != 0 => {
                return refused("a reserved bit of COMPx_FR");
            }
            reg::FR => {
                if self.enabled.is_some() && value != self.fr {
                    return undefined("a change of COMPx_FR while the comparator is on");
                }
                self.fr = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let Some(enabled) = self.enabled.filter(|_| mode.is_some()) else { return Ok(false) };
        if matches!(enabled.kernel, Kernel::Pclk { .. }) {
            return refused("Stop mode while a comparator that is on has PCLK, which stops");
        }
        if self.speed() == 0 && cx.shared::<Shared>().low_power_regulator {
            return undefined(
                "Stop mode on the low-power regulator with a comparator in high speed mode",
            );
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.csr & LOCK != 0 {
            return refused("a reset by RCC_APBRSTR2 of a comparator that is locked");
        }
        if let Some(enabled) = self.enabled {
            enabled.kernel.hold(self.gate, false, cx);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
