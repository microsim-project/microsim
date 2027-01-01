//! The analog comparator. DS40002204A chapter 29.
//!
//! Its output is high while the positive input is above the negative one, or
//! low then with INVERT. It is an event and, with OUTEN, on its pin, both
//! without a clock.
//!
//! STATE has the output from the third edge of the clock after a change ("three
//! cycles", section 29.5.4), once the propagation delay of table 36-32 or 36-33
//! is over, and CMP is set a cycle after it, both as in Microchip's simulator.
//! The event and the pin do not have the propagation delay.
//!
//! # Hysteresis
//!
//! Section 29.5.1 has the settings as ±10 mV, ±25 mV and ±50 mV, so that the
//! output changes as the positive input is VHYS of table 36-32 above the
//! negative one, and VHYS below it. The input offset voltage is not modelled.
//!
//! # Start-up
//!
//! "During the start-up time after enabling the AC, the output of the AC may be
//! invalid" (section 29.3.1). The output stays as it is without a difference,
//! low but for INVERT, until that is over, and the reference has started if it
//! is an input. A read of STATE before then is a finding. If the output is
//! another once it has started, that is a change as any other.
//!
//! # Sleep
//!
//! In standby mode without RUNSTDBY, and in power-down mode, the comparator is
//! off. With it the output works, but STATUS is not updated unless another
//! peripheral keeps the clock running (section 29.3.5). STATE follows once the
//! chip is awake again.
//!
//! # The tinyAVR 0-series
//!
//! Its comparator has neither the low-power mode nor a DAC as an input.
//! DS40002312A sections 28.5.1 and 28.5.2.
//!
//! # The tinyAVR 2-series
//!
//! It has no DAC but a divider of the reference, DACREF, and a third negative
//! pin. DS40002234B sections 29.5.2 and 29.5.3.
//!
//! # Silicon errata
//!
//! With [`Erratum::AcFlag`] CMP is only set while INTCTRL.CMP is.
// TODO: measure on an ATtiny1614 how the hysteresis lies about the crossing,
// whether the start sets CMP, and whether a change during standby mode sets it
// once the chip is awake.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::description::{ModelledRegister, Series};
use super::errata::{Errata, Erratum};
use super::events::{Generators, HEARD, USED};
use super::pins::{Drives, Output, Shared};
use super::slpctrl::Mode;
use super::vref::{Levels, References, Source, User};

const CTRLA: u32 = 0x00;
const MUXCTRLA: u32 = 0x02;
const DACREF: u32 = 0x04;
const INTCTRL: u32 = 0x06;
const STATUS: u32 = 0x07;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 29.4. DS40002234B section 29.4 has DACREF.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("MUXCTRLA", MUXCTRLA),
    ModelledRegister { name: "DACREF", offset: DACREF, reset: Some(0xFF) },
    zeroed("INTCTRL", INTCTRL),
    zeroed("STATUS", STATUS),
];

/// The bits of CTRLA. Section 29.5.1.
const RUNSTDBY: u8 = 1 << 7;
const OUTEN: u8 = 1 << 6;
const INTMODE: u8 = 0b11 << 4;
const BOTHEDGE: u8 = 0 << 4;
const NEGEDGE: u8 = 2 << 4;
const POSEDGE: u8 = 3 << 4;
const LPMODE: u8 = 1 << 3;
const HYSMODE: u8 = 0b11 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of MUXCTRLA. Section 29.5.2.
const INVERT: u8 = 1 << 7;
const MUXPOS: u8 = 0b11 << 3;
const MUXNEG: u8 = 0b11;
const VREF: u8 = 2;
const DAC: u8 = 3;
/// On the 2-series. DS40002234B section 29.5.2.
const LATER_DACREF: u8 = 3;

/// The bits of STATUS. Section 29.5.4. INTCTRL has CMP in the same place.
const STATE: u8 = 1 << 4;
const CMP: u8 = 1 << 0;

/// The edges after the first that has a change, up to the one with which STATE
/// does.
const SYNCHRONISER: u64 = 2;

/// What reads the inputs, in findings.
const BY: &str = "the analog comparator";

/// The parameters of a comparator, each without and with the low-power mode.
#[derive(Clone, Copy, Debug)]
pub struct Parameters {
    /// Those of the low-power mode are not used without `has_low_power`.
    pub has_low_power: bool,
    pub delay: [Time; 2],
    pub start_up: Time,
    /// In volts, by HYSMODE.
    pub hysteresis: [[f64; 4]; 2],
}

/// What the comparator is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    /// What compares, which `Nets::crossing_add_movable` registered.
    pub crossing: InputId,
    /// The same for VDD as the reference, for it to fall and to rise.
    pub supply: [InputId; 2],
    pub rails: Rails,
    pub series: Series,
    /// The positive inputs, and the negative ones, those that the package has.
    pub positive: [Option<NetId>; 4],
    pub negative: [Option<NetId>; 3],
    /// The output of the DAC of its number.
    pub dac: Option<NetId>,
    pub output: Output,
    pub generators: Generators,
    /// The output for the CCL.
    pub waveforms: Generators,
}

/// What the comparator compares: whether `net` is `volts` above `against`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Aim {
    net: NetId,
    against: NetId,
    volts: f64,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    irq: u32,
    number: usize,
    wires: Wires,
    levels: Levels,
    parameters: Parameters,
    ctrla: u8,
    muxctrla: u8,
    dacref: u8,
    intctrl: u8,
    /// Since when it runs.
    since: Option<Time>,
    /// The comparison, before INVERT, and what the crossing compares.
    above: bool,
    aimed: Option<Aim>,
    /// The supply that it compares with, in microvolts, if VDD is its
    /// reference.
    supply: Option<i64>,
    /// An input whose voltage nobody knows has been reported.
    is_reported: bool,
    /// The output.
    output: bool,
    /// What STATE is to have from which edge on.
    changes: VecDeque<(u64, bool)>,
    /// The edges with which CMP is to be set.
    flagging: VecDeque<u64>,
    state: bool,
    /// The cycle in which CMP was set.
    flagged: Option<u64>,
    /// What the pin was told last.
    driven: Drives,
    asleep: Option<u32>,
}

pub type Ac = Async<Regs>;

/// The comparator with the number `number` at `base`.
pub fn new(
    base: u16,
    irq: u32,
    number: usize,
    wires: Wires,
    levels: Levels,
    parameters: Parameters,
    errata: Errata,
) -> Ac {
    let regs = Regs {
        base: base.into(),
        errata,
        irq,
        number,
        wires,
        levels,
        parameters,
        ctrla: 0,
        muxctrla: 0,
        dacref: 0xFF,
        intctrl: 0,
        since: None,
        above: false,
        aimed: None,
        supply: None,
        is_reported: false,
        output: false,
        changes: VecDeque::new(),
        flagging: VecDeque::new(),
        state: false,
        flagged: None,
        driven: Drives::default(),
        asleep: None,
    };
    Async::new(regs, behaviour).between_edges()
}

/// Compare again as an input, the settings or the synchroniser change.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let is_early = cx.early();
        let next = cx.access(|regs, bus| regs.compare(is_early, bus));
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        waits.extend(cx.regs(|regs| regs.aimed).map(|aim| cx.changed(aim.net)));
        let supply = cx.regs(|regs| regs.supply.map(|_| regs.wires.rails.vcc));
        waits.extend(supply.map(|vcc| cx.changed(vcc)));
        waits.extend(next.map(|at| if at <= cx.now() { cx.edge() } else { cx.until(at) }));
        first(waits).await;
    }
}

impl Regs {
    fn is_running(&self) -> bool {
        let is_kept = self.ctrla & RUNSTDBY != 0;
        let is_awake = match self.asleep {
            None => true,
            Some(mode) => is_kept && mode == Mode::Standby.code(),
        };
        self.ctrla & ENABLE != 0 && is_awake
    }

    fn mode(&self) -> usize {
        usize::from(self.ctrla & LPMODE != 0)
    }

    /// Tell the ADC of the 2-series the setting of the divider.
    fn dacref_share(&self, cx: &mut BusCx) {
        let is_shared = self.wires.series == Series::Two && self.ctrla & ENABLE != 0;
        cx.shared_mut::<Shared>().dacref = is_shared.then_some(self.dacref);
    }

    /// Whether the negative input is the reference, or a part of it.
    fn uses_reference(&self) -> bool {
        self.muxctrla & MUXNEG
            == match self.wires.series {
                Series::ZeroAndOne => VREF,
                Series::Two => LATER_DACREF,
            }
    }

    /// What the settings have it compare, and from when it does. Section
    /// 29.5.2.
    fn aim(&self, since: Time, cx: &BusCx) -> Result<(Aim, Time), PeripheralFault> {
        let missing = || PeripheralFault::Undefined {
            what: "an input of the comparator that the package has no pin for (AC.MUXCTRLA)",
        };
        let positive = self.wires.positive[usize::from((self.muxctrla & MUXPOS) >> 3)];
        let net = positive.ok_or_else(missing)?;
        let started = since + self.parameters.start_up;
        let gnd = self.wires.rails.gnd;
        let (against, volts, ready) = match self.muxctrla & MUXNEG {
            _ if self.uses_reference() => {
                let source = Source::Dac(self.number);
                let (volts, ready) = self.levels.voltage(source, self.wires.rails, cx)?;
                let part = match self.wires.series {
                    Series::ZeroAndOne => 1.0,
                    Series::Two => f64::from(self.dacref) / 256.0,
                };
                (gnd, volts * part, ready.max(started))
            }
            DAC if self.wires.series == Series::ZeroAndOne => {
                let dac = self.wires.dac.ok_or(PeripheralFault::Undefined {
                    what: "a DAC that the chip does not have as an input of the comparator \
                           (AC.MUXCTRLA.MUXNEG)",
                })?;
                (dac, 0.0, started)
            }
            pin => (self.wires.negative[usize::from(pin)].ok_or_else(missing)?, 0.0, started),
        };
        let hysteresis = self.parameters.hysteresis[self.mode()];
        let hysteresis = hysteresis[usize::from((self.ctrla & HYSMODE) >> 1)];
        let volts = volts + if self.above { -hysteresis } else { hysteresis };
        Ok((Aim { net, against, volts }, ready))
    }

    /// Look at the inputs, and have what follows from a change happen up to
    /// now, before the edge that comes if `is_early`. The edge at which there
    /// is more to do.
    fn compare(&mut self, is_early: bool, cx: &mut BusCx) -> Option<u64> {
        let last = if is_early { cx.cycle.saturating_sub(1) } else { cx.cycle };
        self.synchronise(last, cx);
        let is_running = self.is_running();
        let uses = is_running && self.uses_reference();
        References::request(Source::Dac(self.number), User::Comparator, uses, cx);
        let now = cx.moment();
        self.since = is_running.then(|| self.since.unwrap_or(now));
        let mut starting = None;
        let mut target = None;
        match self.since.map(|since| self.aim(since, cx)) {
            None => self.above = false,
            Some(Ok((_, ready))) if now < ready => {
                self.above = false;
                starting = Some(cx.clock.edge_at_or_after(ready));
            }
            Some(Ok((aim, _))) => target = Some(self.settle(aim, cx)),
            Some(Err(fault)) => cx.fault(fault),
        }
        self.aim_at(target, cx);
        self.supply_follow(target.is_some(), cx);
        let output = is_running && self.above != (self.muxctrla & INVERT != 0);
        if std::mem::replace(&mut self.output, output) != output {
            self.change(output, now, last, cx);
        }
        self.pass_on(cx);
        let edges = [self.changes.front().map(|&(at, _)| at), self.flagging.front().copied()];
        edges.into_iter().flatten().filter(|_| self.is_clocked(cx)).chain(starting).min()
    }

    /// Take the comparison of `aim`, and return what it is with the hysteresis
    /// that comes of it.
    fn settle(&mut self, mut aim: Aim, cx: &mut BusCx) -> Aim {
        let level = cx.nets.crossing(aim.net, aim.against, Voltage::from_uv(microvolts(aim.volts)));
        let above = match level {
            Level::High => true,
            Level::Low => false,
            _ => {
                self.unknown_report(aim, cx);
                self.above = false;
                return aim;
            }
        };
        self.is_reported = false;
        if std::mem::replace(&mut self.above, above) != above {
            let hysteresis = self.parameters.hysteresis[self.mode()];
            let hysteresis = 2.0 * hysteresis[usize::from((self.ctrla & HYSMODE) >> 1)];
            aim.volts += if above { -hysteresis } else { hysteresis };
        }
        aim
    }

    /// Have the crossing compare `aim`, so that it wakes the function.
    fn aim_at(&mut self, aim: Option<Aim>, cx: &mut BusCx) {
        if std::mem::replace(&mut self.aimed, aim) == aim {
            return;
        }
        let gnd = self.wires.rails.gnd;
        // What never changes.
        let aim = aim.unwrap_or(Aim { net: gnd, against: gnd, volts: 1.0 });
        let volts = Voltage::from_uv(microvolts(aim.volts));
        cx.crossing_aim(self.wires.crossing, aim.net, aim.against, volts);
    }

    /// Have any change of VDD wake the function, if it compares and VDD is its
    /// reference.
    fn supply_follow(&mut self, compares: bool, cx: &mut BusCx) {
        let Rails { vcc, gnd } = self.wires.rails;
        let source = Source::Dac(self.number);
        let follows =
            compares && self.uses_reference() && cx.shared::<Shared>().references.is_supply(source);
        let volts = cx.nets.voltage(vcc, gnd).filter(|_| follows).map(microvolts);
        if std::mem::replace(&mut self.supply, volts) == volts {
            return;
        }
        // It is at the first voltage and not at the second.
        for (input, above) in self.wires.supply.into_iter().zip([0, 1]) {
            match volts {
                Some(volts) => cx.crossing_aim(input, vcc, gnd, Voltage::from_uv(volts + above)),
                None => cx.crossing_aim(input, gnd, gnd, 1.0),
            }
        }
    }

    /// Report the inputs of `aim` whose voltage nobody knows, once until they
    /// have one again.
    fn unknown_report(&mut self, aim: Aim, cx: &mut BusCx) {
        if std::mem::replace(&mut self.is_reported, true) {
            return;
        }
        let (gnd, time) = (self.wires.rails.gnd, cx.moment());
        for net in [aim.net, aim.against] {
            if net == gnd || cx.nets.voltage(net, gnd).is_some() {
                continue;
            }
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, time, BY),
                _ => Finding::unknown_input(net, time, BY),
            });
        }
    }

    /// Whether the synchroniser has a clock.
    fn is_clocked(&self, cx: &BusCx) -> bool {
        self.asleep.is_none() || cx.shared::<Shared>().clock_users != 0
    }

    /// The output is `output` from `now` on, after the edge `last`.
    fn change(&mut self, output: bool, now: Time, last: u64, cx: &BusCx) {
        if self.ctrla & ENABLE == 0 {
            // Switched off, there is nothing to be told.
            self.changes.clear();
            self.flagging.clear();
            self.state = false;
        }
        if self.ctrla & ENABLE == 0 || !self.is_clocked(cx) {
            return;
        }
        let first = cx.clock.edge_at_or_after(now + self.parameters.delay[self.mode()]);
        let at = first.max(last + 1) + SYNCHRONISER;
        // What is over by the edge that samples it goes unseen.
        while self.changes.back().is_some_and(|&(other, _)| other >= at) {
            self.changes.pop_back();
        }
        self.changes.push_back((at, output));
    }

    /// Have STATE and CMP be what they are after the edge `last`.
    fn synchronise(&mut self, last: u64, cx: &BusCx) {
        if !self.is_clocked(cx) {
            return;
        }
        while let Some((at, state)) = self.changes.pop_front_if(|(at, _)| *at <= last) {
            if std::mem::replace(&mut self.state, state) == state {
                continue;
            }
            let is_selected = match self.ctrla & INTMODE {
                BOTHEDGE => true,
                NEGEDGE => !state,
                _ => state,
            };
            if is_selected {
                self.flagging.push_back(at + 1);
            }
        }
        while let Some(at) = self.flagging.pop_front_if(|at| *at <= last) {
            if self.intctrl & CMP != 0 || !self.errata.has(Erratum::AcFlag) {
                self.flagged.get_or_insert(at);
            }
        }
    }

    /// Give the output to its event and its pin.
    fn pass_on(&mut self, cx: &mut BusCx) {
        self.wires.generators.pass_on(self.output.into(), cx);
        self.wires.waveforms.pass_on(self.output.into(), cx);
        let is_out = self.ctrla & OUTEN != 0 && self.is_running();
        let drives = Drives::of(is_out.then_some(self.output));
        if std::mem::replace(&mut self.driven, drives) != drives {
            self.wires.output.drive(drives, cx);
        }
    }
}

fn microvolts(volts: f64) -> i64 {
    (volts * 1e6).round() as i64
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match addr - self.base {
            CTRLA => self.ctrla,
            MUXCTRLA => self.muxctrla,
            DACREF if self.wires.series == Series::Two => self.dacref,
            INTCTRL => self.intctrl,
            STATUS => {
                self.synchronise(cx.cycle, cx);
                if let Some(since) = self.since
                    && cx.time() < self.aim(since, cx)?.1
                {
                    let (kind, time) = (FindingKind::SetupTime, cx.time());
                    let by = "the analog comparator's STATE within its start-up time";
                    cx.report(Finding { kind, net: None, time, by, component: () });
                }
                let state = if self.state { STATE } else { 0 };
                state | if self.flagged.is_some() { CMP } else { 0 }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        self.synchronise(cx.cycle, cx);
        match addr - self.base {
            CTRLA => {
                if !matches!(value & INTMODE, BOTHEDGE | NEGEDGE | POSEDGE) {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved interrupt mode of the comparator (AC.CTRLA.INTMODE)",
                    });
                }
                let bits = if self.parameters.has_low_power { 0xFF } else { !LPMODE };
                self.ctrla = value & bits;
                self.dacref_share(cx);
            }
            MUXCTRLA => self.muxctrla = value & (INVERT | MUXPOS | MUXNEG),
            DACREF if self.wires.series == Series::Two => {
                self.dacref = value;
                self.dacref_share(cx);
            }
            INTCTRL => self.intctrl = value & CMP,
            STATUS => {
                if value & CMP != 0 {
                    self.flagged = None;
                }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let is_due = self.flagged.is_some_and(|at| at < cycle);
        u64::from(is_due && self.intctrl & CMP != 0) << self.irq
    }

    /// Which of its events a channel has, whether the CCL has its output, or
    /// that its reference is another.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        match signal.number {
            USED => self.wires.generators.use_only(signal),
            HEARD => self.wires.waveforms.use_only(signal),
            _ => {}
        }
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.synchronise(cx.cycle, cx);
        self.asleep = mode;
        if mode.is_none() {
            self.changes.clear();
            self.flagging.clear();
            if self.state != self.output {
                self.changes.push_back((cx.cycle + 1 + SYNCHRONISER, self.output));
            }
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.wires.generators.drive(0, cx);
        self.wires.waveforms.drive(0, cx);
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
