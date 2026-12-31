//! The analog comparator: UM11126 rev 2.8 chapter 39, with table 45 of the data
//! sheet, LPC55S6x rev 2.5.
//!
//! Its registers are in two places: COMP in the PMC, and COMP_INT_CTRL and
//! COMP_INT_STATUS in SYSCON. Both need its clock enable in AHBCLKCTRL2, where
//! the comparator itself works without. PRESETCTRL2 resets the interrupt, and
//! leaves COMP, which table 304 has only resets of the chip for.
//!
//! It compares two of four pins and the voltage ladder, which has VREF steps of
//! a 31st of VDDA or of the pin PIO1_19. A pin takes part while IOCON connects
//! it, as for the ADC. One that is not connected or whose voltage nobody knows
//! is a finding, and leaves the comparator low.
//!
//! The hysteresis is 100 mV, half to each side. On revision 0A it "cannot be
//! enabled" (ES_LPC55S6x rev 2.9 section 3.6, CMP.1). The output follows a
//! comparison after 210 ns, or 900 ns in low power mode: the typical delays of
//! table 45 for the largest overdrive, around half of the supply. A smaller
//! overdrive takes longer there, and section 39.5.1 has 10 us and more. A
//! comparison that changes back within the delay changes nothing. The offset,
//! of up to 20 mV, is 0. After power-up it takes 3.3 us to start, and reading
//! VAL before is a finding.
//!
//! The output is a function of two pins, a capture input of the CTIMERs, a
//! trigger of the ADC and one of DMA0.
//!
//! The level sensitive interrupts are requested until INT_CLEAR, and again
//! while the level lasts.
//!
//! Not modelled, and a fault: the filter, as no document names the "Analog
//! Comparator clock" that it samples with.
// TODO: measure on hardware: the clock of the filter, whether an interrupt by a
// level goes away with it, what PRESETCTRL2 resets, and what the output is with
// the same input on both sides (the model: low).

use microsim_core::peripheral::{BusCx, Reset, WaitFor};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails};
use microsim_core::sim::{self, Time};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::bus::{Block, Refused};
use crate::fifos::check;
use crate::pads::{LineId, Lines, analog_net};
use crate::pmc::PDEN_COMP;
use crate::signals::{Signals, Trigger, Wire};
use crate::syscon::Gate;

/// Its clock enable, AHBCLKCTRL2 (table 57).
pub(crate) const GATE: Gate = Gate::new(2, 2);

/// COMP (table 745).
const HYST: u32 = 1 << 1;
const VREFINPUT: u32 = 1 << 2;
const LOWPOWER: u32 = 1 << 3;
const PMUX_AT: u32 = 4;
const NMUX_AT: u32 = 7;
const VREF_AT: u32 = 10;
const SAMPLEMODE: u32 = 3 << 16;
const COMP_BITS: u32 = 0x001F_7FFE;
pub(crate) const COMP_RESET: u32 = HYST | LOWPOWER;
/// COMP_INT_CTRL (table 746). Its INT_CTRL has 1 with the level sensitive ones,
/// and then a bit for a rising edge or a high level and one for the others.
const INT_ENABLE: u32 = 1 << 0;
const INT_CLEAR: u32 = 1 << 1;
const INT_LEVEL: u32 = 1 << 2;
const INT_HIGH: u32 = 1 << 3;
const INT_LOW: u32 = 1 << 4;
const INT_BITS: u32 = 0x3F;
/// COMP_INT_STATUS (table 747).
const STATUS: u32 = 1 << 0;
const INT_STATUS: u32 = 1 << 1;
const VAL: u32 = 1 << 2;

/// The pins that PMUX and NMUX select from 1 on, and ACMPVREF, counted through
/// both ports.
const PINS: [usize; 4] = [0, 9, 18, 46];
const REFERENCE: usize = 51;

/// Table 45 of the data sheet: tstartup, tdelay in high speed and in low power
/// mode, and half of Vhys.
const START: Time = Time::from_ns(3_300);
const DELAYS: [Time; 2] = [Time::from_ns(210), Time::from_ns(900)];
const HYSTERESIS: f64 = 0.050;
/// How far the reference of the ladder moves before the comparator follows it.
const STEP: f64 = 0.001;

const NAME: &str = "the comparator";

/// Its registers, which the PMC and SYSCON have, and what they show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Registers {
    control: u32,
    interrupt: u32,
    is_pending: bool,
    is_high: bool,
    /// When it has started, if it is on.
    ready_at: Option<Time>,
}

impl Registers {
    pub const RESET: Registers = Registers {
        control: COMP_RESET,
        interrupt: 0,
        is_pending: false,
        is_high: false,
        ready_at: None,
    };

    fn is_requesting(&self) -> bool {
        self.is_pending && self.interrupt & INT_ENABLE != 0
    }
}

/// Its registers, if its clock is on.
fn registers(cx: &BusCx) -> Result<Registers, Refused> {
    let shared = cx.shared::<Shared>();
    GATE.check(&shared.gates).map_err(Refused::Unmodelled)?;
    Ok(shared.comparator)
}

/// Read COMP.
pub(crate) fn control_read(cx: &BusCx) -> Result<u32, Refused> {
    Ok(registers(cx)?.control)
}

pub(crate) fn control_write(value: u32, cx: &mut BusCx) -> Result<(), Refused> {
    let registers = registers(cx)?;
    check(value, COMP_BITS, &[(SAMPLEMODE, "the filter of the comparator (FILTERCGF)")])?;
    if [PMUX_AT, NMUX_AT].iter().any(|at| (value >> at & 7) as usize > PINS.len()) {
        return Err(Refused::Unmodelled("a reserved input of the comparator (PMUX, NMUX)"));
    }
    cx.shared_mut::<Shared>().comparator = Registers { control: value, ..registers };
    Ok(())
}

/// Read COMP_INT_CTRL.
pub(crate) fn interrupt_read(cx: &BusCx) -> Result<u32, Refused> {
    Ok(registers(cx)?.interrupt)
}

pub(crate) fn interrupt_write(value: u32, cx: &mut BusCx) -> Result<(), Refused> {
    let mut registers = registers(cx)?;
    check(value, INT_BITS, &[])?;
    registers.is_pending &= value & INT_CLEAR == 0;
    registers.interrupt = value & !INT_CLEAR;
    cx.shared_mut::<Shared>().comparator = registers;
    Ok(())
}

/// Read COMP_INT_STATUS.
pub(crate) fn status_read(cx: &mut BusCx) -> Result<u32, Refused> {
    let registers = registers(cx)?;
    if registers.ready_at.is_some_and(|ready| cx.time() < ready) {
        cx.report(Finding::busy(cx.time(), "a comparator that has not started yet"));
    }
    let bit = |is_set, bit| if is_set { bit } else { 0 };
    Ok(bit(registers.is_pending, STATUS)
        | bit(registers.is_requesting(), INT_STATUS)
        | bit(registers.is_high, VAL))
}

/// PRESETCTRL2 resets it.
pub(crate) fn reset_alone(cx: &mut BusCx) {
    let shared = cx.shared_mut::<Shared>();
    let Registers { control, is_high, ready_at, .. } = shared.comparator;
    shared.comparator = Registers { control, is_high, ready_at, ..Registers::RESET };
}

/// What one of its sides is.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    Ladder,
    Pin(usize),
}

/// What a crossing compares: a net with a voltage above another.
type Aim = (NetId, NetId, Voltage);

#[derive(Clone)]
pub(crate) struct Comparator {
    /// Its interrupt.
    irq: u32,
    rails: Rails,
    has_hysteresis: bool,
    /// What compares its sides, and what tells of the ladder's reference going
    /// down and up. They wake the comparator.
    crossings: [InputId; 3],
    aimed: [Aim; 3],
    aimed_at: Time,
    /// The nets that the output is on, for the pins and for the peripherals.
    line: DriverId,
    trigger: Wire,
    state: State,
}

#[derive(Clone, Copy, Default)]
struct State {
    /// When it has started, if it is on.
    ready_at: Option<Time>,
    /// The positive side is above the other.
    is_above: bool,
    /// The voltages were not clear when last looked at.
    is_doubtful: bool,
    /// When the output takes over the last change of the comparison.
    due: Option<Time>,
    is_high: bool,
    is_requesting: bool,
}

fn volts(volts: f64) -> Voltage {
    Voltage::from_uv((volts * 1e6).round() as i64)
}

impl Comparator {
    /// That with the interrupt `irq` on the supply `rails`, and with the
    /// hysteresis if `has_hysteresis`.
    pub fn new(
        sim: &mut sim::Builder,
        irq: u32,
        rails: Rails,
        has_hysteresis: bool,
        lines: &Lines,
        signals: &Signals,
    ) -> Comparator {
        let resting = (rails.gnd, rails.gnd, Voltage::from_volts(1));
        let (net, against, at) = resting;
        let line = lines.line(LineId::COMPARATOR).out.1;
        sim.drive(line, Drive::Low);
        Comparator {
            irq,
            rails,
            has_hysteresis,
            crossings: std::array::from_fn(|_| {
                sim.nets_mut().crossing_add_movable(net, against, at, Time::ZERO)
            }),
            aimed: [resting; 3],
            aimed_at: Time::ZERO,
            line,
            trigger: signals.trigger(Trigger::Comparator),
            state: State::default(),
        }
    }

    /// Have the crossing `n` compare `aim`.
    fn aim(&mut self, n: usize, aim: Aim, cx: &mut BusCx) {
        if self.aimed[n] != aim {
            self.aimed[n] = aim;
            let (net, against, volts) = aim;
            cx.crossing_aim(self.crossings[n], net, against, volts);
            if n == 0 {
                self.aimed_at = cx.time();
            }
        }
    }

    /// Report that the voltage of `net` is not clear, once.
    fn doubt(&mut self, net: NetId, is_connected: bool, cx: &mut BusCx) {
        if std::mem::replace(&mut self.state.is_doubtful, true) {
            return;
        }
        let time = cx.time();
        cx.report(match cx.nets.level(net) {
            _ if !is_connected => {
                let kind = FindingKind::InputDisabled;
                Finding { kind, net: Some(net), time, by: NAME, component: () }
            }
            Level::Floating => Finding::floating_input(net, time, NAME),
            _ => Finding::unknown_input(net, time, NAME),
        });
    }

    /// The net of the pin `number`, if it is connected.
    fn pin(&mut self, number: usize, cx: &mut BusCx) -> Result<Option<NetId>, &'static str> {
        let (net, is_connected) = analog_net(cx, number)?;
        if !is_connected {
            self.doubt(net, false, cx);
        }
        Ok(is_connected.then_some(net))
    }

    /// The voltage of the ladder by `control`, in volts above ground.
    fn ladder(&mut self, control: u32, cx: &mut BusCx) -> Result<Option<f64>, &'static str> {
        let source = match control & VREFINPUT {
            0 => self.pin(REFERENCE, cx)?,
            _ => Some(self.rails.vcc),
        };
        let Some(source) = source else { return Ok(None) };
        let ground = self.rails.gnd;
        let Some(reference) = cx.nets.voltage(source, ground) else {
            self.doubt(source, true, cx);
            return Ok(None);
        };
        for (n, step) in [(1, -STEP), (2, STEP)] {
            // It follows only once the reference is that far off.
            let (net, against, at) = self.aimed[n];
            let is_near = (reference + step - at.as_volts()).abs() < STEP;
            if (net, against) != (source, ground) || !is_near {
                self.aim(n, (source, ground, volts(reference + step)), cx);
            }
        }
        Ok(Some(reference * f64::from(control >> VREF_AT & 0x1F) / 31.0))
    }

    /// Whether the positive side is above the negative one, by `control`. One
    /// whose voltage nobody knows is a finding.
    fn compare(&mut self, control: u32, cx: &mut BusCx) -> Result<bool, &'static str> {
        let [positive, negative] = [PMUX_AT, NMUX_AT].map(|at| match control >> at & 7 {
            0 => Side::Ladder,
            pin => Side::Pin(PINS[pin as usize - 1]),
        });
        if positive == negative {
            return Ok(false);
        }
        let hysteresis = match control & HYST {
            0 => 0.0,
            _ if !self.has_hysteresis => 0.0,
            _ => HYSTERESIS,
        };
        // How far the positive side has to be above the other.
        let above = if self.state.is_above { -hysteresis } else { hysteresis };
        let ground = self.rails.gnd;
        // The pin that a crossing takes, and whether that is the negative side.
        let (aim, is_negative) = match (positive, negative) {
            (Side::Pin(positive), Side::Pin(negative)) => {
                let nets = (self.pin(positive, cx)?, self.pin(negative, cx)?);
                let (Some(positive), Some(negative)) = nets else { return Ok(false) };
                ((positive, negative, volts(above)), false)
            }
            (Side::Pin(pin), _) | (_, Side::Pin(pin)) => {
                let is_negative = positive == Side::Ladder;
                let sides = (self.pin(pin, cx)?, self.ladder(control, cx)?);
                let (Some(pin), Some(ladder)) = sides else { return Ok(false) };
                let at = if is_negative { ladder - above } else { ladder + above };
                ((pin, ground, volts(at)), is_negative)
            }
            _ => return Ok(false),
        };
        self.aim(0, aim, cx);
        let (net, against, at) = aim;
        let level = cx.nets.crossing(net, against, at);
        if !matches!(level, Level::High | Level::Low) {
            let is_known = cx.nets.voltage(net, ground).is_some();
            self.doubt(if is_known { against } else { net }, true, cx);
            return Ok(false);
        }
        self.state.is_doubtful = false;
        Ok((level == Level::High) != is_negative)
    }

    /// Take in what the comparison is now.
    fn update(&mut self, control: u32, cx: &mut BusCx) -> Result<(), &'static str> {
        let now = cx.time();
        let is_on = cx.shared::<Shared>().clocks.powered_down & PDEN_COMP == 0;
        let Some(ready) = is_on.then(|| *self.state.ready_at.get_or_insert(now + START)) else {
            self.state = State { is_requesting: self.state.is_requesting, ..State::default() };
            return Ok(());
        };
        self.output_follow(cx);
        if now < ready {
            return Ok(());
        }
        let is_above = self.compare(control, cx)?;
        if is_above != self.state.is_above {
            self.state.is_above = is_above;
            // The crossing knows when, between two cycles.
            let crossed = cx.nets.reading_stretch_at(self.crossings[0], now).0;
            let since = crossed.max(self.aimed_at).max(ready).min(now);
            let delay = DELAYS[usize::from(control & LOWPOWER != 0)];
            self.state.due = Some(since + delay);
            self.output_follow(cx);
        }
        Ok(())
    }

    /// Pass the comparison on to the output, once it is due.
    fn output_follow(&mut self, cx: &BusCx) {
        if self.state.due.is_some_and(|due| cx.cycle >= cx.clock.edge_at_or_after(due)) {
            (self.state.is_high, self.state.due) = (self.state.is_above, None);
        }
    }
}

impl Block for Comparator {
    fn read(&mut self, _: u32, _: &mut BusCx) -> Result<u32, Refused> {
        unreachable!("the comparator's registers are in the PMC and in SYSCON")
    }

    fn write(&mut self, _: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        unreachable!("the comparator's registers are in the PMC and in SYSCON")
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.state = State::default();
        cx.drive(self.line, Drive::Low);
        self.trigger.drive(false, cx);
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        unreachable!("PRESETCTRL2 resets its registers")
    }

    fn interrupts(&self, _: u64) -> u64 {
        if self.state.is_requesting { 1 << self.irq } else { 0 }
    }

    fn poll(&mut self, cx: &mut BusCx) {
        let before = cx.shared::<Shared>().comparator;
        if let Err(what) = self.update(before.control, cx) {
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
        let State { is_high, ready_at, .. } = self.state;
        let mut registers = Registers { is_high, ready_at, ..before };
        if is_high != before.is_high {
            cx.drive(self.line, if is_high { Drive::High } else { Drive::Low });
            self.trigger.drive(is_high, cx);
        }
        let selected = if is_high { INT_HIGH } else { INT_LOW };
        let is_level = before.interrupt & INT_LEVEL != 0;
        if before.interrupt & (INT_HIGH | INT_LOW) == selected && is_level
            || before.interrupt & selected != 0 && !is_level && is_high != before.is_high
        {
            registers.is_pending = true;
        }
        self.state.is_requesting = registers.is_requesting();
        if registers != before {
            cx.shared_mut::<Shared>().comparator = registers;
        }
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let Some(ready) = self.state.ready_at else { return Vec::new() };
        let ready = Some(ready).filter(|&ready| ready > cx.time());
        let times = [ready, self.state.due].into_iter().flatten();
        let cycles = times.map(|time| WaitFor::Cycle(cx.clock.edge_at_or_after(time)));
        cycles.chain(self.aimed.iter().map(|&(net, ..)| WaitFor::Net(net))).collect()
    }
}
