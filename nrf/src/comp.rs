//! The comparators COMP and LPCOMP, which share an ID and its registers.
//!
//! 4413_417 v1.11 sections 6.5 and 6.12. ENABLE says which of them it is, and
//! what a register's value means depends on that. The values are checked as
//! START takes them.
//!
//! The output is ABOVE while VIN+ is at VIN- or above it. The input offset and
//! the errors of the references are 0, their middle. The hysteresis is the
//! typical one, half of it to each side: 30 mV for the COMP in differential
//! mode, and 35 mV for the LPCOMP. As a comparator starts, it compares with the
//! upper threshold. An input whose voltage nobody knows is a finding, with
//! which the output stays as it is.
//!
//! # Timing
//!
//! READY comes after the typical start-up time. The output follows a change of
//! the comparison after the propagation delay, and one that changes back within
//! it changes nothing. An output that is ABOVE at READY gives no event, by
//! figure 43 and on an nRF52840-QIAA-D.
//!
//! The document has no time for the events. That chip gave those of the COMP
//! in high-speed mode 0.8 µs after its input moved, so that they come
//! [`COMP_EVENT`] after the output, and those of the LPCOMP after 1.9 µs. In
//! System OFF the LPCOMP takes tLPCANADET.
//!
//! # Disabling
//!
//! Disabling a comparator stops it. On that chip one that had no STOP before
//! starts again as it is enabled, with a READY.
//!
//! # System OFF
//!
//! An LPCOMP that has started works on in System OFF. There it gives no events,
//! but the ANADETECT signal, with which POWER wakes the chip. That resets it.
//!
//! # What is a fault
//!
//! What the document does not define or allow:
//!
//! - a START of a comparator that is not enabled or that has started, and a
//!   SAMPLE before READY
//! - configuring a comparator while it is enabled
//! - enabling the LPCOMP after the COMP was disabled without a STOP, or the
//!   other way round
//! - a VUP below VDOWN
//! - an internal reference with a supply that is too low for it
//! - System OFF before the READY of the LPCOMP
//! - converting the input of an enabled comparator with the SAADC
//!
//! # Erratum 275
//!
//! 4413_679 v1.4 section 3.56 is about a current. Its workaround turns the COMP
//! off and on through a register that the specification leaves out, as those
//! for the SAADC do.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::net::{InputId, Level, NetId, Rails};
use microsim_core::sim::{self, Time};
use microsim_core::units::Voltage;

use crate::Shared;
use crate::interface::{ANADETECT as DETECTED, Io, Model, Refused, Short};

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const SAMPLE: u32 = 0x008;
const READY: u32 = 0x100;
const DOWN: u32 = 0x104;
const UP: u32 = 0x108;
const CROSS: u32 = 0x10C;
const RESULT: u32 = 0x400;
const ENABLE: u32 = 0x500;
const PSEL: u32 = 0x504;
const REFSEL: u32 = 0x508;
const EXTREFSEL: u32 = 0x50C;
const ANADETECT: u32 = 0x520;
const TH: u32 = 0x530;
const MODE: u32 = 0x534;
const HYST: u32 = 0x538;
/// The register of the workaround for erratum 275.
const POWER: u32 = 0xFFC;

/// The registers of the configuration, with the greatest value that they have
/// for one of the two.
const CONFIGURATION: [(u32, u32); 7] = [
    (PSEL, 7),
    (REFSEL, 15),
    (EXTREFSEL, 7),
    (ANADETECT, 2),
    (TH, 0x3F3F),
    (MODE, 0x102),
    (HYST, 1),
];

/// MAIN of MODE: differential mode.
const DIFFERENTIAL: u32 = 1 << 8;

/// REFSEL of the COMP: VDD and AREF.
const COMP_VDD: u32 = 4;
const COMP_AREF: u32 = 5;
/// REFSEL of the LPCOMP: AREF.
const LPCOMP_AREF: u32 = 7;

/// The internal references, and what the supply has to be for each at least.
const INTERNAL: [(f64, f64); 3] = [(1.2, 1.7), (1.8, 2.0), (2.4, 2.6)];

/// Half of VDIFFHYST and of VHYST, typical.
const COMP_HYSTERESIS: f64 = 0.015;
const LPCOMP_HYSTERESIS: f64 = 0.0175;

/// tCOMP,START, which is 3 µs, typical, and was 3.4 to 3.8 µs on an
/// nRF52840-QIAA-D, and tINT_REF,START and tSTARTUP, typical.
const COMP_START: Time = Time::from_ns(3_500);
const REFERENCE_START: Time = Time::from_us(50);
const LPCOMP_START: Time = Time::from_us(140);

/// tPROPDLY of the COMP by SP of MODE, and the time from its output to the
/// events.
const COMP_DELAY: [Time; 3] = [Time::from_ns(600), Time::from_ns(200), Time::from_ns(100)];
const COMP_EVENT: Time = Time::from_ns(500);
/// The time from a crossing to the events of the LPCOMP, and tLPCANADET.
const LPCOMP_DELAY: Time = Time::from_ns(1_800);
const LPCOMP_DETECT: Time = Time::from_us(5);

const BY: &str = "a comparator";

/// Which of them is enabled, with the values that ENABLE has for them.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Enabled {
    Neither = 0,
    Lpcomp = 1,
    Comp = 2,
}

/// What VIN- is: `volts` above the net `against`, where the comparison so far
/// says which of the two, that for BELOW or that for ABOVE. They follow from
/// the voltage of `source`, if that is a net.
#[derive(Clone, Copy)]
struct Reference {
    against: NetId,
    volts: [f64; 2],
    source: Option<NetId>,
}

/// What a crossing compares: a net with a voltage above another.
type Aim = (NetId, NetId, Voltage);

/// A comparator that has started.
#[derive(Clone)]
struct Comparison {
    /// The cycle of READY, until it has come.
    ready: Option<u64>,
    /// VIN+ is above VIN-.
    is_above: bool,
    /// The output, and when it takes on the comparison, if that differs.
    output: bool,
    due: Option<Time>,
    /// The changes of the output that are to give their events, and when.
    events: VecDeque<(Time, bool)>,
    /// The voltages of the inputs were known when last looked at.
    is_clear: bool,
}

/// The nets, and what reads them.
#[derive(Clone)]
struct Wiring {
    rails: Rails,
    /// The nets of the analog inputs that the package has.
    inputs: [Option<NetId>; 8],
    /// It compares VIN+ with VIN-, so that a crossing wakes the model.
    crossing: InputId,
    /// They are a little to each side of the voltage of what VIN- follows
    /// from, so that a change of that wakes the model.
    sides: [InputId; 2],
    /// The address of POWER.
    power: u32,
}

#[derive(Clone)]
pub(crate) struct Comp {
    wiring: Wiring,
    enabled: Enabled,
    /// The registers of [`CONFIGURATION`].
    configuration: [u32; CONFIGURATION.len()],
    result: bool,
    comparison: Option<Comparison>,
    /// What was disabled without a STOP, and starts again with ENABLE.
    unstopped: Option<Enabled>,
    /// What the crossing and the ones beside the source compare.
    aimed: Option<Aim>,
    watched: Option<(NetId, Voltage)>,
    /// The chip is in System OFF.
    is_off: bool,
    is_powered: bool,
}

/// The place of the register at `offset` in the configuration.
fn place(offset: u32) -> Option<usize> {
    CONFIGURATION.iter().position(|&(register, _)| register == offset)
}

impl Comp {
    /// The comparators of a chip on `rails` with the analog `inputs`, whose
    /// POWER is at `power`.
    pub fn new(
        sim: &mut sim::Builder,
        rails: Rails,
        inputs: [Option<NetId>; 8],
        power: u32,
    ) -> Comp {
        let now = sim.now();
        let mut crossing = || {
            // What never changes.
            sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, Voltage::from_volts(1), now)
        };
        let wiring = Wiring {
            rails,
            inputs,
            crossing: crossing(),
            sides: [(); 2].map(|()| crossing()),
            power,
        };
        Comp::idle(wiring)
    }

    fn idle(wiring: Wiring) -> Comp {
        let mut configuration = [0; CONFIGURATION.len()];
        configuration[1] = COMP_VDD;
        Comp {
            wiring,
            enabled: Enabled::Neither,
            configuration,
            result: false,
            comparison: None,
            unstopped: None,
            aimed: None,
            watched: None,
            is_off: false,
            is_powered: true,
        }
    }

    /// The value of the register of the configuration at `offset`.
    fn value(&self, offset: u32) -> u32 {
        self.configuration[place(offset).expect("a register of the configuration")]
    }

    fn input(&self, input: u32) -> Result<NetId, Refused> {
        let net = self.wiring.inputs.get(input as usize).copied().flatten();
        net.ok_or(Refused::Undefined("an input of a comparator that the package lacks"))
    }

    /// The voltage of `net`, if it is known.
    fn volts(&self, net: NetId, bus: &BusCx) -> Option<f64> {
        bus.nets.voltage(net, self.wiring.rails.gnd)
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let enabled = match value {
            0 => Enabled::Neither,
            1 => Enabled::Lpcomp,
            2 => Enabled::Comp,
            _ => return Err(Refused::Undefined("a reserved value of ENABLE")),
        };
        if enabled == self.enabled {
            return Ok(());
        }
        if self.enabled != Enabled::Neither && enabled != Enabled::Neither {
            return Err(Refused::Undefined(
                "a COMP that becomes an LPCOMP, or the other way round",
            ));
        }
        if self.comparison.take().is_some() {
            self.unstopped = Some(self.enabled);
        }
        self.enabled = enabled;
        // The analog pins "will be acquired by the comparator once it is
        // enabled".
        bus.shared_mut::<Shared>().compared = match enabled {
            Enabled::Neither => 0,
            _ => 1 << self.value(PSEL) | self.external().map_or(0, |input| 1 << input),
        };
        if enabled == Enabled::Neither {
            return Ok(());
        }
        match self.unstopped.take() {
            None => Ok(()),
            Some(before) if before == enabled => self.start(bus),
            Some(_) => Err(Refused::Undefined(
                "a COMP that becomes an LPCOMP, or the other way round, without a STOP",
            )),
        }
    }

    /// The analog input that is the reference, if one is.
    fn external(&self) -> Option<u32> {
        let is_external = match self.enabled {
            Enabled::Neither => false,
            Enabled::Lpcomp => self.value(REFSEL) == LPCOMP_AREF,
            Enabled::Comp => {
                self.value(MODE) & DIFFERENTIAL != 0 || self.value(REFSEL) == COMP_AREF
            }
        };
        is_external.then(|| self.value(EXTREFSEL))
    }

    /// What VIN- is, or `None` if nobody knows the voltage that it follows
    /// from.
    fn reference(&self, bus: &BusCx) -> Result<Option<Reference>, Refused> {
        let external = self.external().map(|input| self.input(input)).transpose()?;
        let around = |against, middle: f64, hysteresis: f64, source| {
            let half = if self.value(HYST) != 0 { hysteresis } else { 0.0 };
            Reference { against, volts: [middle + half, middle - half], source }
        };
        let Rails { vcc, gnd } = self.wiring.rails;
        if self.enabled == Enabled::Lpcomp {
            return Ok(match external {
                Some(net) => Some(around(net, 0.0, LPCOMP_HYSTERESIS, None)),
                None => {
                    let sixteenths = match self.value(REFSEL) {
                        eighths @ 0..=6 => 2 * (eighths + 1),
                        odd => 2 * (odd - 8) + 1,
                    };
                    let part = f64::from(sixteenths) / 16.0;
                    let volts = self.volts(vcc, bus);
                    volts.map(|vdd| around(gnd, part * vdd, LPCOMP_HYSTERESIS, Some(vcc)))
                }
            });
        }
        if self.value(MODE) & DIFFERENTIAL != 0 {
            return Ok(external.map(|net| around(net, 0.0, COMP_HYSTERESIS, None)));
        }
        // The ladder has a tap for each state, and HYST has no effect.
        let source = external.unwrap_or(vcc);
        let Some(mut reference) = self.volts(source, bus) else { return Ok(None) };
        if let Some(&(internal, least)) = INTERNAL.get(self.value(REFSEL) as usize) {
            if reference < least {
                return Err(Refused::Undefined(
                    "a supply that is too low for the internal reference of the COMP",
                ));
            }
            reference = internal;
        }
        let tap = |th: u32| f64::from((th & 0x3F) + 1) / 64.0 * reference;
        let volts = [tap(self.value(TH) >> 8), tap(self.value(TH))];
        Ok(Some(Reference { against: gnd, volts, source: Some(source) }))
    }

    /// Refuse a configuration with values that are only the other one's.
    fn check(&self) -> Result<(), Refused> {
        let is_reserved = match self.enabled {
            Enabled::Neither => {
                return Err(Refused::Undefined("a task of a comparator that is not enabled"));
            }
            Enabled::Lpcomp => self.external().is_some_and(|input| input > 1),
            Enabled::Comp => {
                let [refsel, mode] = [REFSEL, MODE].map(|register| self.value(register));
                mode & 3 == 3 || refsel == 3 || refsel > COMP_AREF
            }
        };
        if is_reserved {
            return Err(Refused::Undefined(
                "a reserved value in the configuration of a comparator",
            ));
        }
        let th = self.value(TH);
        let is_single = self.enabled == Enabled::Comp && self.value(MODE) & DIFFERENTIAL == 0;
        if is_single && th >> 8 < th & 0x3F {
            return Err(Refused::Undefined("a VUP of the COMP below its VDOWN"));
        }
        self.input(self.value(PSEL)).map(|_| ())
    }

    fn start(&mut self, bus: &BusCx) -> Result<(), Refused> {
        self.check()?;
        if self.comparison.is_some() {
            return Err(Refused::Undefined("a START of a comparator that has started"));
        }
        self.reference(bus)?;
        let is_internal = (self.value(REFSEL) as usize) < INTERNAL.len();
        let start = match self.enabled {
            Enabled::Lpcomp => LPCOMP_START,
            _ if is_internal && self.value(MODE) & DIFFERENTIAL == 0 => REFERENCE_START,
            _ => COMP_START,
        };
        self.comparison = Some(Comparison {
            ready: Some(bus.clock.edge_at_or_after(bus.time() + start)),
            is_above: false,
            output: false,
            due: None,
            events: VecDeque::new(),
            is_clear: true,
        });
        Ok(())
    }

    /// The comparison, once READY has come.
    fn running(&self) -> Option<&Comparison> {
        self.comparison.as_ref().filter(|comparison| comparison.ready.is_none())
    }

    /// Compare the inputs, by the comparison so far. `None` if one has a
    /// voltage that nobody knows, which is a finding.
    fn compare(&mut self, bus: &mut BusCx) -> Result<Option<bool>, Refused> {
        let input = self.input(self.value(PSEL))?;
        let reference = self.reference(bus)?;
        let Some(comparison) = &mut self.comparison else { return Ok(None) };
        let level = match reference {
            None => Level::Unknown,
            Some(Reference { against, volts, source }) => {
                let volts = microvolts(volts[usize::from(comparison.is_above)]);
                let level = bus.nets.crossing(input, against, volts);
                let aim = (input, against, volts);
                if self.aimed != Some(aim) {
                    self.aimed = Some(aim);
                    bus.crossing_aim(self.wiring.crossing, input, against, volts);
                }
                self.watched = source_watch(&self.wiring, self.watched, source, bus);
                level
            }
        };
        let was_clear = comparison.is_clear;
        comparison.is_clear = matches!(level, Level::High | Level::Low);
        if !comparison.is_clear && was_clear {
            let nets = [
                Some(input),
                reference.map(|reference| reference.against),
                self.external().and_then(|external| self.wiring.inputs[external as usize]),
            ];
            let is_unknown = |net: &NetId| self.volts(*net, bus).is_none();
            let net = nets.into_iter().flatten().find(is_unknown).unwrap_or(input);
            bus.report(match bus.nets.level(net) {
                Level::Floating => Finding::floating_input(net, bus.time(), BY),
                _ => Finding::unknown_input(net, bus.time(), BY),
            });
        }
        Ok(match level {
            Level::High => Some(true),
            Level::Low => Some(false),
            _ => None,
        })
    }

    /// Follow the inputs, once the comparator is ready.
    fn follow(&mut self, bus: &mut BusCx) -> Result<(), Refused> {
        if self.running().is_none() {
            return Ok(());
        }
        let before = self.aimed;
        let Some(is_above) = self.compare(bus)? else { return Ok(()) };
        let delay = self.delay();
        let now = bus.time();
        let Some(comparison) = &mut self.comparison else { return Ok(()) };
        if is_above == comparison.is_above {
            return Ok(());
        }
        comparison.is_above = is_above;
        // The crossing knows when, between two cycles, unless it was aimed
        // elsewhere just now.
        let (since, reads) = bus.nets.reading_stretch_at(self.wiring.crossing, now);
        let is_known = before == self.aimed && (reads == Level::High) == is_above;
        let since = if is_known { since } else { now };
        comparison.due = match comparison.due {
            Some(_) => None,
            None => Some(since + delay),
        };
        // It is compared with the other threshold from now on.
        self.compare(bus)?;
        Ok(())
    }

    fn delay(&self) -> Time {
        match self.enabled {
            Enabled::Lpcomp if self.is_off => LPCOMP_DETECT,
            Enabled::Lpcomp => LPCOMP_DELAY,
            _ => COMP_DELAY[(self.value(MODE) & 3) as usize],
        }
    }

    /// The output has become `output`.
    fn crossed(&mut self, output: bool, io: &mut Io) {
        if !self.is_off {
            io.event(if output { UP } else { DOWN });
            io.event(CROSS);
            return;
        }
        // "In case of wakeup from System OFF, no events will be generated, only
        // the ANADETECT signal."
        let detects = match self.value(ANADETECT) {
            0 => true,
            1 => output,
            _ => !output,
        };
        if detects {
            let power = self.wiring.power;
            io.bus.peripheral_signal(power, Signal { number: DETECTED, data: [power, 0] });
        }
    }
}

fn microvolts(volts: f64) -> Voltage {
    Voltage::from_uv((volts * 1e6).round() as i64)
}

/// Have the crossings beside the voltage of `source` wake the model once it
/// changes, in place of those beside `before`. What they are beside now.
fn source_watch(
    wiring: &Wiring,
    before: Option<(NetId, Voltage)>,
    source: Option<NetId>,
    bus: &mut BusCx,
) -> Option<(NetId, Voltage)> {
    let gnd = wiring.rails.gnd;
    let volts = |net| Some((net, microvolts(bus.nets.voltage(net, gnd)?)));
    let watched = source.and_then(volts);
    if watched != before {
        for (crossing, aside) in wiring.sides.into_iter().zip([-10, 10]) {
            let (net, volts) = watched.unwrap_or((gnd, Voltage::from_volts(1)));
            bus.crossing_aim(crossing, net, gnd, Voltage::from_uv(volts.as_uv() + aside));
        }
    }
    watched
}

impl Model for Comp {
    const SHORTS: &'static [Short] =
        &[(0, READY, SAMPLE), (1, READY, STOP), (2, DOWN, STOP), (3, UP, STOP), (4, CROSS, STOP)];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            START => self.start(io.bus)?,
            // nrfx's drivers stop a comparator that has not started, and one
            // that is not enabled.
            STOP => (self.comparison, self.unstopped) = (None, None),
            SAMPLE => {
                let running = self.running();
                self.result = running
                    .ok_or(Refused::Undefined("a SAMPLE of a comparator before its READY"))?
                    .output;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn nets(&self, _: &BusCx) -> Vec<NetId> {
        if self.running().is_none() {
            return Vec::new();
        }
        let aimed = self.aimed.map(|(net, ..)| net);
        aimed.into_iter().chain(self.watched.map(|(net, _)| net)).collect()
    }

    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        if self.is_off && self.comparison.as_ref().is_some_and(|one| one.ready.is_some()) {
            return Err(Refused::Undefined("System OFF before the READY of the LPCOMP"));
        }
        self.follow(io.bus)
    }

    fn next(&self, io: &Io) -> Option<u64> {
        let comparison = self.comparison.as_ref()?;
        let event = comparison.events.front().map(|&(time, _)| time);
        let due = comparison.due.into_iter().chain(event).min();
        comparison.ready.or(due.map(|due| io.bus.clock.edge_at_or_after(due)))
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let Some(comparison) = &mut self.comparison else { return Ok(()) };
        if comparison.ready.take().is_some() {
            let is_above = self.compare(io.bus)?.unwrap_or(false);
            if let Some(comparison) = &mut self.comparison {
                (comparison.is_above, comparison.output) = (is_above, is_above);
            }
            io.event(READY);
            // By the threshold for that.
            return self.follow(io.bus);
        }
        let now = io.bus.time();
        let event = if self.enabled == Enabled::Comp { COMP_EVENT } else { Time::ZERO };
        if let Some(due) = comparison.due.take_if(|due| *due <= now) {
            comparison.output = comparison.is_above;
            comparison.events.push_back((due + event, comparison.output));
        }
        let Some(&(time, output)) = comparison.events.front() else { return Ok(()) };
        if time <= now {
            comparison.events.pop_front();
            self.crossed(output, io);
        }
        Ok(())
    }

    /// The chip has left System OFF: "when the device wakes up from System OFF,
    /// all LPCOMP registers will be reset."
    fn woken(&mut self) {
        *self = Comp::idle(self.wiring.clone());
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        if !self.is_powered && offset != POWER {
            return Err(Refused::Undefined("a read of the COMP while 0xFFC has it off"));
        }
        Ok(match offset {
            RESULT => self.result.into(),
            ENABLE => self.enabled as u32,
            POWER => self.is_powered.into(),
            _ => self.configuration[place(offset).ok_or(Refused::NoModel)?],
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        if !self.is_powered && offset != POWER {
            return Err(Refused::Undefined("a write of the COMP while 0xFFC has it off"));
        }
        match offset {
            ENABLE => self.enable(value, io.bus)?,
            RESULT => {
                return Err(Refused::Undefined("a write of RESULT, which can only be read"));
            }
            POWER if value > 1 => return Err(Refused::NoModel),
            POWER if value == 1 => self.is_powered = true,
            POWER => {
                if self.enabled != Enabled::Neither {
                    return Err(Refused::Undefined("0xFFC turning off a COMP that is enabled"));
                }
                *self = Comp::idle(self.wiring.clone());
                self.is_powered = false;
                io.reset();
            }
            _ => {
                let place = place(offset).ok_or(Refused::NoModel)?;
                let most = CONFIGURATION[place].1;
                if value > most
                    || offset == TH && value & 0xC0 != 0
                    || offset == MODE && value & 0xFC != 0
                {
                    return Err(Refused::Undefined(
                        "a reserved value in the configuration of a comparator",
                    ));
                }
                if self.enabled != Enabled::Neither && value != self.configuration[place] {
                    return Err(Refused::Undefined("configuring a comparator that is enabled"));
                }
                self.configuration[place] = value;
            }
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        // "All LPCOMP registers, including ENABLE, are classified as retained
        // registers when the LPCOMP is enabled."
        if cause == Reset::Standby && self.enabled == Enabled::Lpcomp {
            self.is_off = true;
            return;
        }
        self.clone_from(initial);
    }
}
