//! An I/O port, with its registers at the port's own addresses and at those of
//! the virtual port. DS40002204A chapter 16.
//!
//! # Inputs
//!
//! A pin's level goes through the two flip-flops of a synchroniser before IN
//! has it (figure 16-1), so a read in cycle c returns what the pin was before
//! edge c - 1. An OUT in cycle n changes the pin at its end, and an IN three
//! cycles after it is the first to read that. In Microchip's simulator it is
//! the one after four.
//!
//! The edge detector compares what IN has with what it had in the cycle before.
//! A flag is set one cycle after IN changed, and requests its interrupt from
//! the next cycle on. The level sense sets its flag again one cycle after it
//! was cleared if the pin is still low, as the simulator does. INVEN inverts
//! the level before the synchroniser. An input that ISC disables leaves IN as
//! it was.
//!
//! Pins 2 and 6 of each port are fully asynchronous (table 5-1 note 2): a pulse
//! shorter than a cycle sets their flag. The others may miss one, which is a
//! finding.
//!
//! For three cycles after an edge set a flag, no other edge sets it (table
//! 16-3). The simulator has no such time for the level sense, and nor has this.
//!
//! # Sleep
//!
//! In standby and power-down mode the port's clock stops, and with it the
//! synchroniser (section 16.3.5). The asynchronous pins then set their flags by
//! themselves. Of the others, a level that differs from IN's wakes the chip if
//! the sense is BOTHEDGES, and a low one if it is LEVEL. "If the level
//! disappears, the MCU can wake up without any interrupt generated" (table
//! 16-3).
//!
//! # PA0
//!
//! PA0 is the UPDI pin as shipped, or the RESET pin, or a pin of the port,
//! as FUSE.SYSCFG0 selects. In the first two cases DIR, OUT and the pull-up
//! have no effect on it, and its pull-up is on. A low level on the UPDI pin
//! starts a communication, which is not modelled.
//!
//! # Peripherals
//!
//! A peripheral can override what a pin drives (section 16.3.2): see
//! [`super::pins`]. In general it replaces OUT's value, and DIR and INVEN are
//! the port's. Two peripherals on a pin at once fault, as no document says
//! which one has it.
// TODO: measure on an ATtiny1614 in which cycle IN has what OUT wrote, and
// whether the level sense has a dead time.

use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::description::ModelledRegister;
use super::events::SETUP;
use super::pins::{self, Drives, Selection, Shared, Told};

const DIR: u32 = 0x00;
const DIRSET: u32 = 0x01;
const DIRCLR: u32 = 0x02;
const DIRTGL: u32 = 0x03;
const OUT: u32 = 0x04;
const OUTSET: u32 = 0x05;
const OUTCLR: u32 = 0x06;
const OUTTGL: u32 = 0x07;
const IN: u32 = 0x08;
const INTFLAGS: u32 = 0x09;
const PORTCTRL: u32 = 0x0A;
const PIN0CTRL: u32 = 0x10;
const PIN7CTRL: u32 = 0x17;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of a port. DS40002204A section 16.4. IN reads the pins. The
/// tinyAVR 2-series alone has PORTCTRL: DS40002234B section 17.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("DIR", DIR),
    zeroed("DIRSET", DIRSET),
    zeroed("DIRCLR", DIRCLR),
    zeroed("DIRTGL", DIRTGL),
    zeroed("OUT", OUT),
    zeroed("OUTSET", OUTSET),
    zeroed("OUTCLR", OUTCLR),
    zeroed("OUTTGL", OUTTGL),
    ModelledRegister { name: "IN", offset: IN, reset: None },
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("PORTCTRL", PORTCTRL),
    zeroed("PIN0CTRL", PIN0CTRL),
    zeroed("PIN1CTRL", 0x11),
    zeroed("PIN2CTRL", 0x12),
    zeroed("PIN3CTRL", 0x13),
    zeroed("PIN4CTRL", 0x14),
    zeroed("PIN5CTRL", 0x15),
    zeroed("PIN6CTRL", 0x16),
    zeroed("PIN7CTRL", PIN7CTRL),
];

/// The registers of a virtual port. Section 16.6.
pub const VPORT_REGISTERS: &[ModelledRegister] = &[
    zeroed("DIR", 0),
    zeroed("OUT", 1),
    ModelledRegister { name: "IN", offset: 2, reset: None },
    zeroed("INTFLAGS", 3),
];

/// The registers of the port that those of the virtual port are. Table 16-1.
const VIRTUAL: [u32; 4] = [DIR, OUT, IN, INTFLAGS];

/// The bit of PORTCTRL. DS40002234B section 17.5.11.
const SRL: u8 = 1 << 0;

/// The bits of PINnCTRL. Section 16.5.11.
const INVEN: u8 = 1 << 7;
const PULLUPEN: u8 = 1 << 3;
const ISC: u8 = 0b111;

/// The pins that are fully asynchronous. DS40002204A table 5-1 note 2: "pins
/// Px2 and Px6 of each port have full asynchronous detection".
const ASYNCHRONOUS: u8 = 1 << 2 | 1 << 6;

/// The cycles after an edge set a flag in which no other does. Table 16-3.
const DEAD_TIME: u64 = 3;

/// How many cycles the synchroniser and the edge detector have a change for.
const PIPELINE: u64 = 3;

/// What a finding of a sensed pin names as having noticed it.
const SENSED_BY: &str = "a pin interrupt";

/// What PA0 is, as RSTPINCFG selects. Section 6.10.4.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// A pin of the port.
    Io,
    Reset,
    Updi,
}

/// What ISC has a pin do. Section 16.5.11.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sense {
    None,
    BothEdges,
    Rising,
    Falling,
    InputDisabled,
    Level,
}

impl Sense {
    /// What the ISC bits of `pinctrl` select, unless it is reserved.
    fn of(pinctrl: u8) -> Option<Sense> {
        Some(match pinctrl & ISC {
            0 => Sense::None,
            1 => Sense::BothEdges,
            2 => Sense::Rising,
            3 => Sense::Falling,
            4 => Sense::InputDisabled,
            5 => Sense::Level,
            _ => return None,
        })
    }

    /// Whether a change to `high` sets the flag.
    fn takes(self, high: bool) -> bool {
        match self {
            Sense::BothEdges => true,
            Sense::Rising => high,
            Sense::Falling => !high,
            Sense::None | Sense::InputDisabled | Sense::Level => false,
        }
    }

    fn interrupts(self) -> bool {
        !matches!(self, Sense::None | Sense::InputDisabled)
    }
}

/// How the inputs were set up for the edges after an edge.
#[derive(Clone, Copy, Debug)]
struct Setup {
    after: u64,
    /// The pins that INVEN inverts, one bit each.
    inverted: u8,
    /// The pins whose input is disabled, and what each held then.
    disabled: u8,
    held: u8,
}

/// The time that the port's clock stood still.
#[derive(Clone, Copy, Debug)]
struct Stop {
    /// Its last edge before.
    last: u64,
    /// The first after, unless it still stands still.
    first: Option<u64>,
}

/// A pin of a port that is on a net.
#[derive(Clone, Copy, Debug)]
pub struct Pin {
    pub net: NetId,
    pub input: InputId,
    pub driver: DriverId,
}

/// A signal of a peripheral that a pin of the port can have as an output.
#[derive(Clone, Copy, Debug)]
pub struct Function {
    /// The number of the signal.
    pub index: u32,
    pub bit: u8,
    pub selection: Selection,
    /// It is an event output.
    pub is_event: bool,
    /// PORTMUX moves it with others, but the datasheet does not say where to.
    pub is_astray: bool,
}

/// Where a port is, and what its pins are.
#[derive(Clone, Copy, Debug)]
pub struct Placed {
    /// Which of PORTA to PORTC it is.
    pub number: usize,
    pub base: u16,
    /// Where the registers of its virtual port are.
    pub virtual_base: u16,
    pub irq: u32,
    /// Those that the package bonds.
    pub pins: [Option<Pin>; 8],
    /// Where the registers of the event system and of the CCL are, which read
    /// the pins.
    pub readers: [Option<u16>; 2],
    /// What pin 0 is, and for how long after a reset its output stays off.
    pub pin_0: (Role, Time),
    /// The RESET pin, as a bit, if it is of this port.
    pub reset: u8,
}

/// A port's registers.
#[derive(Clone, Debug)]
pub struct Regs {
    placed: Placed,
    dir: u8,
    out: u8,
    portctrl: u8,
    pinctrl: [u8; 8],
    intflags: u8,
    /// The flags that were set last, and in which cycle.
    raised: (u64, u8),
    /// The cycle in which an edge last set each flag.
    edges: [Option<u64>; 8],
    /// The flags that were cleared last, and in which cycle.
    cleared: (u64, u8),
    /// How the inputs were set up, the latest first.
    setups: [Setup; 4],
    stop: Option<Stop>,
    /// The pins that wake the chip without a flag, one bit each.
    wake: u8,
    /// The pins with a level that nobody knows, one bit each, which has been
    /// reported.
    unclear: u8,
    /// Pin 0 drives nothing yet.
    pin_0_off: bool,
    /// The signals that its pins can have, and what each does.
    functions: Vec<(Function, Drives)>,
    /// PORTMUX's registers.
    multiplexer: u64,
    /// What the peripherals do to each pin.
    overrides: [Drives; 8],
}

pub type Port = Async<Regs>;

/// The port `placed` whose pins can have `functions`, as after a reset, and
/// what each of its drivers drives from the start.
pub fn new(placed: Placed, functions: Vec<Function>) -> (Port, Vec<(DriverId, Drive)>) {
    let setup = Setup { after: 0, inverted: 0, disabled: 0, held: 0 };
    let regs = Regs {
        placed,
        dir: 0,
        out: 0,
        portctrl: 0,
        pinctrl: [0; 8],
        intflags: 0,
        raised: (0, 0),
        edges: [None; 8],
        cleared: (0, 0),
        setups: [setup; 4],
        stop: None,
        wake: 0,
        unclear: 0,
        pin_0_off: placed.pin_0.0 == Role::Io,
        functions: functions.into_iter().map(|function| (function, Drives::default())).collect(),
        multiplexer: 0,
        overrides: [Drives::default(); 8],
    };
    let drives = regs.drives();
    let pins = placed.pins.iter().zip(drives);
    let initial = pins.filter_map(|(pin, drive)| Some(((*pin)?.driver, drive))).collect();
    (Async::new(regs, move |cx| behaviour(cx, drives)), initial)
}

/// Drive the pins as the registers say, and take in those that can interrupt.
async fn behaviour(cx: Cx<Regs>, mut driven: [Drive; 8]) {
    let placed = cx.regs(|regs| regs.placed);
    let mut settled = !cx.regs(|regs| regs.pin_0_off);
    if !settled && cx.running_since().is_none() {
        cx.running().await;
    }
    let settles = {
        let now = cx.now();
        cx.nets(|_, clock| clock.time_of_edge(now)) + placed.pin_0.1
    };
    loop {
        let now = cx.now();
        let settles = (!settled).then(|| cx.nets(|_, clock| clock.edge_at_or_after(settles)));
        if settles.is_some_and(|at| at <= now) {
            settled = true;
            cx.regs(|regs| regs.pin_0_off = false);
        }
        let drives = cx.regs(|regs| regs.drives());
        for (pin, drive) in drives.into_iter().enumerate() {
            let Some(Pin { driver, .. }) = placed.pins[pin] else { continue };
            if drive != driven[pin] {
                driven[pin] = drive;
                cx.drive(driver, drive);
            }
        }
        let watched = cx.regs(|regs| regs.watched());
        if watched == 0 && settled {
            cx.written().await;
            continue;
        }
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        let pins = placed.pins.iter().enumerate();
        let pins = pins.filter(|(pin, _)| watched >> pin & 1 != 0);
        waits.extend(pins.filter_map(|(_, pin)| Some(cx.changed((*pin)?.net))));
        let next = cx.access(Regs::take_in);
        waits.extend(next.map(|at| cx.until(at)));
        waits.extend(settles.filter(|_| !settled).map(|at| cx.until(at)));
        if !settled {
            // The clock may change before then.
            waits.push(cx.clock_changed());
        }
        first(waits).await;
    }
}

impl Regs {
    /// What each pin is driven with. Section 16.3.2.
    fn drives(&self) -> [Drive; 8] {
        std::array::from_fn(|pin| {
            let bit = 1 << pin;
            if self.is_taken(pin) {
                return Drive::PullUp;
            }
            let Drives { value, sinks, is_input, is_output, is_unknown } = self.overrides[pin];
            if sinks {
                return Drive::Low;
            }
            if is_unknown {
                return Drive::Unknown;
            }
            if (self.dir & bit != 0 || is_output) && !is_input {
                let value = value.unwrap_or(self.out & bit != 0);
                let high = value != (self.pinctrl[pin] & INVEN != 0);
                return match high {
                    _ if pin == 0 && self.pin_0_off => Drive::HighZ,
                    true => Drive::High,
                    false => Drive::Low,
                };
            }
            if self.pinctrl[pin] & PULLUPEN != 0 { Drive::PullUp } else { Drive::HighZ }
        })
    }

    /// Whether `pin` is the UPDI or the RESET pin.
    fn is_taken(&self, pin: usize) -> bool {
        pin == 0 && self.placed.pin_0.0 != Role::Io || self.placed.reset >> pin & 1 != 0
    }

    fn sense(&self, pin: usize) -> Sense {
        Sense::of(self.pinctrl[pin]).expect("a write of a reserved setting faults")
    }

    /// The pins that can interrupt, one bit each.
    fn sensed(&self) -> u8 {
        let pins = (0..8).filter(|&pin| self.sense(pin).interrupts());
        pins.fold(0, |mask, pin| mask | 1 << pin)
    }

    /// The pins to look at when they change, one bit each: the UPDI pin too.
    fn watched(&self) -> u8 {
        self.sensed() | u8::from(self.placed.pin_0.0 == Role::Updi)
    }

    /// The edge of the port's clock before `edge`.
    fn before(&self, edge: u64) -> u64 {
        match self.stop {
            Some(Stop { last, first: Some(first) }) if edge == first => last,
            _ => edge.saturating_sub(1),
        }
    }

    /// The setup of the inputs that `edge` samples them with.
    fn setup_at(&self, edge: u64) -> Setup {
        let found = self.setups.iter().find(|setup| setup.after < edge);
        *found.unwrap_or(&self.setups[self.setups.len() - 1])
    }

    /// Whether `pin` is high as `edge` samples it, or its level if that is not
    /// a plain one.
    fn sample(&self, pin: usize, edge: u64, nets: &Nets, clock: &Clock) -> Result<bool, Level> {
        let (setup, bit) = (self.setup_at(edge), 1 << pin);
        if setup.disabled & bit != 0 {
            return Ok(setup.held & bit != 0);
        }
        // A pad that the package does not bond has no pin to read.
        let Some(Pin { input, .. }) = self.placed.pins[pin] else { return Ok(false) };
        let level = nets.reading_before(input, clock.time_of_edge(edge));
        level.bit().map(|high| high != (setup.inverted & bit != 0)).ok_or(level)
    }

    /// What IN reads. A floating pin reads as 0, but on hardware it would be
    /// noise: if something on the board is connected to it, that is a finding.
    /// So is a level that nobody knows.
    fn input(&self, cx: &mut BusCx) -> u8 {
        const BY: &str = "a port's input register";
        let edge = self.before(cx.cycle);
        let time = cx.time();
        let mut value = 0;
        for pin in 0..8 {
            match self.sample(pin, edge, cx.nets, cx.clock) {
                Ok(high) => value |= u8::from(high) << pin,
                Err(level) => {
                    let net = self.placed.pins[pin].expect("it has a level").net;
                    if level == Level::Floating && cx.nets.component_count(net) == 1 {
                        continue;
                    }
                    if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                        cx.report(finding);
                    }
                }
            }
        }
        value
    }

    /// Take in what the pins that can interrupt did, up to this cycle. The next
    /// cycle to do so at, unless nothing is left to come through.
    fn take_in(&mut self, cx: &mut BusCx) -> Option<u64> {
        let now = cx.cycle;
        if self.placed.pin_0.0 == Role::Updi
            && let Some(Pin { input, .. }) = self.placed.pins[0]
            && cx.nets.reading(input) == Level::Low
        {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a low level on the UPDI pin, which starts a communication,",
            });
        }
        match self.stop {
            Some(Stop { last, first: None }) => {
                self.take_in_stopped(last, cx);
                return None;
            }
            Some(Stop { first: Some(first), .. }) if now < first => return Some(first),
            _ => {}
        }
        // The edges at which the detector's two levels were sampled.
        let new = self.before(self.before(now));
        let old = self.before(new);
        let mut busy = now <= self.setups[0].after + PIPELINE
            || self.stop.is_some_and(|stop| stop.first.is_some_and(|at| now <= at + PIPELINE));
        let sensed = self.sensed();
        for pin in (0..8).filter(|pin| sensed >> pin & 1 != 0) {
            let Some(Pin { net, input, .. }) = self.placed.pins[pin] else { continue };
            let (bit, sense) = (1u8 << pin, self.sense(pin));
            let clock = cx.clock;
            let (from, to) = (clock.time_of_edge(old), clock.time_of_edge(new));
            let changed = cx.nets.reading_stretch_at(input, clock.time_of_edge(now)).0;
            busy |= changed >= from;
            let levels = [old, new].map(|edge| self.sample(pin, edge, cx.nets, clock));
            let [Ok(before), Ok(after)] = levels else {
                self.unclear_report(pin, levels[1].err(), cx);
                continue;
            };
            self.unclear &= !bit;
            // What came and went between the two.
            let live = self.setup_at(new).disabled & bit == 0;
            let inverted = self.setup_at(new).inverted & bit != 0;
            let span = (Bound::Included(from), Bound::Excluded(to));
            let changes = cx.nets.reading_changes_in(input, span).filter(|_| live);
            let mut highs = changes.filter_map(|change| change.to.bit());
            let passed = before == after && highs.clone().next().is_some();
            let is_asynchronous = ASYNCHRONOUS & bit != 0;
            let pulse = |high: bool| if sense == Sense::Level { !high } else { sense.takes(high) };
            let passed = passed && highs.any(|high| pulse(high != inverted));
            // One while the clock stood still is lost by design: table 16-3.
            let stood_still = self.stop.is_some_and(|stop| stop.first == Some(new));
            if passed && !is_asynchronous && !stood_still && sense != Sense::Level {
                cx.report(Finding::pulse_duration(
                    net,
                    to,
                    "the shortest pulse of a pin interrupt",
                ));
            }
            let triggers = match sense {
                Sense::Level => !after || passed && is_asynchronous,
                _ => {
                    let dead = self.edges[pin].is_some_and(|edge| now <= edge + DEAD_TIME);
                    let edge = before != after && sense.takes(after) || passed && is_asynchronous;
                    edge && !dead
                }
            };
            if !triggers || self.intflags & bit != 0 {
                continue;
            }
            if self.cleared == (now, self.cleared.1) && self.cleared.1 & bit != 0 {
                // It is set again in the cycle after.
                busy = true;
                continue;
            }
            if sense != Sense::Level {
                self.edges[pin] = Some(now);
            }
            self.raise(bit, now);
        }
        busy.then_some(now + 1)
    }

    /// As [`Regs::take_in`], while the port's clock stands still since the edge
    /// `last`.
    fn take_in_stopped(&mut self, last: u64, cx: &mut BusCx) {
        let now = cx.cycle;
        let sensed = self.sensed();
        for pin in (0..8).filter(|pin| sensed >> pin & 1 != 0) {
            let Some(Pin { input, .. }) = self.placed.pins[pin] else { continue };
            let (bit, sense) = (1u8 << pin, self.sense(pin));
            let inverted = self.setups[0].inverted & bit != 0;
            let Some(high) = cx.nets.reading(input).bit() else {
                self.unclear_report(pin, Some(cx.nets.reading(input)), cx);
                continue;
            };
            self.unclear &= !bit;
            let high = high != inverted;
            if ASYNCHRONOUS & bit != 0 {
                let from = cx.clock.time_of_edge(self.before(self.before(last)));
                let span = (Bound::Included(from), Bound::Unbounded);
                let changes = cx.nets.reading_changes_in(input, span);
                let mut highs = changes.filter_map(|change| change.to.bit());
                let triggers = match sense {
                    Sense::Level => !high || highs.any(|high| high == inverted),
                    _ => highs.any(|high| sense.takes(high != inverted)),
                };
                if triggers && self.intflags & bit == 0 {
                    self.raise(bit, now);
                }
            } else {
                let held = self.sample(pin, self.before(last), cx.nets, cx.clock);
                let wakes = match sense {
                    Sense::BothEdges => held != Ok(high),
                    Sense::Level => !high,
                    _ => false,
                };
                if wakes && self.wake & bit == 0 {
                    self.wake |= bit;
                    self.raised = (now, bit);
                }
            }
        }
    }

    /// Report that `pin`, which can interrupt, has a level that is no plain
    /// one, once.
    fn unclear_report(&mut self, pin: usize, level: Option<Level>, cx: &mut BusCx) {
        let Some(level) = level.filter(|_| self.unclear >> pin & 1 == 0) else { return };
        self.unclear |= 1 << pin;
        let net = self.placed.pins[pin].expect("it has a level").net;
        if let Some(finding) = Finding::unclear_input(level, net, cx.time(), SENSED_BY) {
            cx.report(finding);
        }
    }

    /// Set the flags `bits` at `cycle`.
    fn raise(&mut self, bits: u8, cycle: u64) {
        self.intflags |= bits;
        let (at, others) = self.raised;
        self.raised = (cycle, if at == cycle { others | bits } else { bits });
    }

    /// Write `value` to PINnCTRL of `pin`.
    fn pinctrl_write(&mut self, pin: usize, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some(sense) = Sense::of(value) else {
            return Err(PeripheralFault::Undefined {
                what: "a reserved input sense setting (PINnCTRL.ISC)",
            });
        };
        if self.is_taken(pin) && sense.interrupts() {
            return Err(PeripheralFault::Unmodelled {
                what: "an interrupt of a pin while it is the UPDI or RESET pin",
            });
        }
        let bit = 1 << pin;
        let with = |mask: u8, set: bool| if set { mask | bit } else { mask & !bit };
        let mut setup = Setup { after: cx.cycle, ..self.setups[0] };
        setup.inverted = with(setup.inverted, value & INVEN != 0);
        let disabled = sense == Sense::InputDisabled;
        if disabled && setup.disabled & bit == 0 {
            // A level that nobody knows is held as one that reads as 0.
            let held = self.sample(pin, cx.cycle, cx.nets, cx.clock) == Ok(true);
            setup.held = with(setup.held, held);
        }
        setup.disabled = with(setup.disabled, disabled);
        let before = self.setups[0];
        if (setup.inverted, setup.disabled) != (before.inverted, before.disabled) {
            if before.after < cx.cycle {
                self.setups.rotate_right(1);
            }
            self.setups[0] = setup;
        }
        self.pinctrl[pin] = value & (INVEN | PULLUPEN | ISC);
        Ok(())
    }

    /// Work out what the peripherals do to the pins.
    fn override_pins(&mut self) -> Result<(), PeripheralFault> {
        self.overrides = [Drives::default(); 8];
        for (Function { bit, selection, is_event, is_astray, .. }, drives) in &self.functions {
            if *drives == Drives::default() {
                continue;
            }
            if !selection.is_selected(self.multiplexer) {
                if *is_astray {
                    return Err(PeripheralFault::Undefined {
                        what: "an output on an alternative pin that the datasheet does not give \
                               (PORTMUX)",
                    });
                }
                continue;
            }
            let pin = usize::from(*bit);
            if *is_event && drives.value == Some(true) && self.dir >> bit & 1 == 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "an event output on a pin that DIR has as an input, which the documents do \
                           not say it makes an output",
                });
            }
            if std::mem::replace(&mut self.overrides[pin], *drives) != Drives::default() {
                return Err(PeripheralFault::Unmodelled {
                    what: "two peripherals that drive the same pin",
                });
            }
        }
        let is_inverted = |pin: usize| self.pinctrl[pin] & INVEN != 0;
        if (0..8).any(|pin| self.overrides[pin].sinks && is_inverted(pin)) {
            return Err(PeripheralFault::Unmodelled {
                what: "an open-drain output of a peripheral on a pin that is inverted \
                       (PINnCTRL.INVEN)",
            });
        }
        Ok(())
    }

    /// Have the peripherals know what DIR and PINnCTRL say, if that changed.
    fn setup_tell(&self, cx: &mut BusCx) {
        let Setup { inverted, disabled, .. } = self.setups[0];
        let setup = pins::Setup { outputs: self.dir, inverted, disabled };
        let number = self.placed.number;
        if cx.shared::<Shared>().ports[number] != setup {
            cx.shared_mut::<Shared>().ports[number] = setup;
            for reader in self.placed.readers.into_iter().flatten() {
                cx.peripheral_signal(reader.into(), Signal { number: SETUP, data: [0; 2] });
            }
        }
    }

    /// The offset in the port of the register at `addr`, which may be one of
    /// the virtual port's.
    fn offset(&self, addr: u32) -> u32 {
        let Placed { base, virtual_base, .. } = self.placed;
        match addr.checked_sub(base.into()) {
            Some(offset) => offset,
            None => VIRTUAL[(addr - u32::from(virtual_base)) as usize],
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.offset(addr) {
            DIR..=DIRTGL => self.dir,
            OUT..=OUTTGL => self.out,
            IN => self.input(cx),
            INTFLAGS => self.intflags,
            PORTCTRL => self.portctrl,
            offset @ PIN0CTRL..=PIN7CTRL => self.pinctrl[(offset - PIN0CTRL) as usize],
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
        match self.offset(addr) {
            DIR => self.dir = value,
            DIRSET => self.dir |= value,
            DIRCLR => self.dir &= !value,
            DIRTGL => self.dir ^= value,
            OUT => self.out = value,
            OUTSET => self.out |= value,
            OUTCLR => self.out &= !value,
            OUTTGL | IN => self.out ^= value,
            INTFLAGS => {
                self.intflags &= !value;
                self.cleared = (cx.cycle, value);
            }
            // How fast the edges are, which the simulation does not have.
            PORTCTRL => self.portctrl = value & SRL,
            offset @ PIN0CTRL..=PIN7CTRL => {
                self.pinctrl_write((offset - PIN0CTRL) as usize, value, cx)?;
                self.override_pins()?;
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        self.setup_tell(cx);
        Ok(())
    }

    /// SBI and CBI change one bit alone: a 0 does nothing to IN or INTFLAGS.
    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr);
        let (old, bit) = (if offset == DIR { self.dir } else { self.out }, 1 << bit);
        let byte = match (offset, value) {
            (IN | INTFLAGS, true) => bit,
            (IN | INTFLAGS, false) => return Ok(()),
            (_, true) => old | bit,
            (_, false) => old & !bit,
        };
        self.write(addr, Size::Byte, byte.into(), cx)
    }
}

impl Registers for Regs {
    /// The flags of the pins whose interrupt is enabled, and what wakes the
    /// chip without one.
    fn interrupts(&self, cycle: u64) -> u64 {
        let new = if cycle <= self.raised.0 { self.raised.1 } else { 0 };
        let requested = (self.intflags & self.sensed() | self.wake) & !new != 0;
        u64::from(requested) << self.placed.irq
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match Told::of(signal) {
            Told::Drives(index, drives) => {
                let functions = self.functions.iter_mut();
                for (_, held) in functions.filter(|(function, _)| function.index == index) {
                    *held = drives;
                }
            }
            Told::Direction(index, output) => {
                let functions = self.functions.iter().map(|(function, _)| function);
                let multiplexer = self.multiplexer;
                let pins = functions.filter(|function| {
                    function.index == index && function.selection.is_selected(multiplexer)
                });
                let pins = pins.fold(0, |pins, function| pins | 1 << function.bit);
                self.dir = if output { self.dir | pins } else { self.dir & !pins };
                self.setup_tell(cx);
                return Ok(());
            }
            Told::Multiplexer(registers) => self.multiplexer = registers,
        }
        let before = self.drives();
        self.override_pins()?;
        // An output may change between two edges of the clock.
        for (pin, drive) in self.drives().into_iter().enumerate() {
            if let Some(Pin { driver, .. }) = self.placed.pins[pin].filter(|_| drive != before[pin])
            {
                cx.pass_on(driver, drive);
            }
        }
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.wake = 0;
        self.stop = match (mode, self.stop) {
            (Some(_), _) => Some(Stop { last: cx.cycle, first: None }),
            (None, Some(Stop { last, .. })) => Some(Stop { last, first: Some(cx.cycle + 1) }),
            (None, None) => None,
        };
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: microsim_core::peripheral::Reset, cx: &mut BusCx) {
        self.clone_from(initial);
        self.setups[0].after = cx.cycle;
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
