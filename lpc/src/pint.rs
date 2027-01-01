//! PINT, the pin interrupts and the pattern match, and the secure one:
//! UM11126 rev 2.8 chapter 19.
//!
//! INPUTMUX gives each of the eight inputs a pin, whatever the pin's function.
//! The secure PINT has two inputs, both on port 0. In its pattern match, the
//! others are low, and only the slices 0 and 1 have an interrupt (section
//! 19.6.13).
//! RISE and FALL hold its edges, "regardless of whether they are
//! interrupt-enabled". An input without a pin is low. Selecting a pin that is
//! high, or turning on its digital input, is a rising edge.
//!
//! An interrupt is requested from the clock edge after the one that takes in
//! the pin's change. A pulse shorter than a cycle counts too. A "non-sticky"
//! edge of the pattern match lasts for one cycle.
//!
//! The interrupts 0 to 3 are triggers of the DMAs too.
//!
//! While the clock of PINT is off, edges do not count, and one of an input with
//! an interrupt is a fault. So are the event to the cores, ENA_RXEV, a level
//! interrupt or a level in a pattern of an input without a pin, and reading IST
//! while the pattern match has the interrupts.
// TODO: measure on hardware how long after a change of a pin the interrupt is
// requested, how short a pulse may be, whether selecting a pin that is high is
// an edge, and what the edges do without a clock.

use std::ops::Bound;
use std::sync::Arc;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::inputmux::{SECURE_INPUT, pin_selected};
use crate::pads::{Doubts, Pin};
use crate::signals::{PINS, Signals, Trigger, Wire};
use crate::syscon::Gate;

const ISEL: u32 = 0x00;
const IENR: u32 = 0x04;
const SIENR: u32 = 0x08;
const CIENR: u32 = 0x0C;
const IENF: u32 = 0x10;
const SIENF: u32 = 0x14;
const CIENF: u32 = 0x18;
const RISE: u32 = 0x1C;
const FALL: u32 = 0x20;
const IST: u32 = 0x24;
const PMCTRL: u32 = 0x28;
const PMSRC: u32 = 0x2C;
const PMCFG: u32 = 0x30;

/// Table 394.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "ISEL", offset: ISEL, reset: Some(0) },
    Modelled { name: "IENR", offset: IENR, reset: Some(0) },
    Modelled { name: "SIENR", offset: SIENR, reset: None },
    Modelled { name: "CIENR", offset: CIENR, reset: None },
    Modelled { name: "IENF", offset: IENF, reset: Some(0) },
    Modelled { name: "SIENF", offset: SIENF, reset: None },
    Modelled { name: "CIENF", offset: CIENF, reset: None },
    Modelled { name: "RISE", offset: RISE, reset: Some(0) },
    Modelled { name: "FALL", offset: FALL, reset: Some(0) },
    Modelled { name: "IST", offset: IST, reset: Some(0) },
    Modelled { name: "PMCTRL", offset: PMCTRL, reset: Some(0) },
    Modelled { name: "PMSRC", offset: PMSRC, reset: Some(0) },
    Modelled { name: "PMCFG", offset: PMCFG, reset: Some(0) },
];

/// PMCTRL (table 405). PMAT is from bit 24 on.
const SEL_PMATCH: u32 = 1 << 0;
const PMAT_AT: u32 = 24;
const PMAT: u32 = 0xFF << PMAT_AT;
/// Where SRC0 and CFG0 start, of three bits like those that follow (tables 406
/// and 407).
const SLICES_AT: u32 = 8;
/// The bit of PMCFG for slice 7, which "is automatically considered a product
/// end point". NXP's driver may set it.
const ENDPOINT_7: u32 = 1 << 7;

/// Which of the two it is.
#[derive(Clone, Copy)]
pub(crate) struct Kind {
    name: &'static str,
    /// Its bit in AHBCLKCTRL and PRESETCTRL.
    gate: Gate,
    /// Its first input among those of INPUTMUX, and how many it has.
    first: usize,
    inputs: usize,
}

pub(crate) const PINT: Kind = Kind { name: "PINT", gate: Gate::new(0, 18), first: 0, inputs: 8 };
pub(crate) const SECPINT: Kind =
    Kind { name: "SECPINT", gate: Gate::new(2, 30), first: SECURE_INPUT, inputs: 2 };

impl Kind {
    /// The registers' bits for the inputs.
    fn mask(&self) -> u32 {
        (1 << self.inputs) - 1
    }
}

/// For how many cycles a match by a non-sticky edge requests its interrupt.
///
/// The NVIC has an interrupt pend from a pulse of one cycle, but the core's
/// model looks at the requests only between two instructions. This is longer
/// than those take, but for loads and stores of more than 14 registers, and
/// shorter than the entry into a handler and the return from it, after which a
/// request would count again.
// TODO: request it for one cycle once the NVIC's model takes a pulse.
const PULSE: u64 = 16;

/// What a slice of the pattern match adds to its product term (table 407).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Term {
    High,
    /// Since the edges were last forgotten, there was a rising or a falling
    /// one, for those that are true.
    Sticky(bool, bool),
    /// The level of the input.
    Level(bool),
    Low,
    /// There is an edge.
    Event,
}

impl Term {
    fn new(cfg: u32) -> Term {
        match cfg {
            0 => Term::High,
            1..=3 => Term::Sticky(cfg & 1 != 0, cfg & 2 != 0),
            4 => Term::Level(true),
            5 => Term::Level(false),
            6 => Term::Low,
            _ => Term::Event,
        }
    }

    fn has_input(self) -> bool {
        !matches!(self, Term::High | Term::Low)
    }
}

/// An input, as it was when the pins were last looked at.
#[derive(Clone, Copy, Default)]
struct Input {
    pin: Option<Pin>,
    level: bool,
}

pub(crate) struct Pint {
    kind: Kind,
    /// The IRQ of each input.
    irqs: Arc<[u32]>,
    /// The triggers of the DMAs, which the secure one has none of, and those
    /// that are high, one bit each.
    triggers: Option<[Wire; PINS]>,
    triggering: u32,
    /// Up to when the pins have been looked at.
    seen: Time,
    inputs: [Input; 8],
    is_level: u32,
    enabled: u32,
    /// IENF, with the active levels of the inputs that are level-sensitive.
    falling: u32,
    rise: u32,
    fall: u32,
    pattern: bool,
    sources: u32,
    terms: u32,
    /// The slices whose edge there was, and those that have one at the cycle
    /// `events_at`.
    sticky: u32,
    events: u32,
    events_at: u64,
    /// The matches by such an edge that still request their interrupt, and
    /// until which cycle.
    pulses: u32,
    pulses_end: u64,
    requests: Requests,
    doubts: Doubts,
}

impl Pint {
    /// The one of `kind`, whose inputs request the interrupts `irqs` and, for
    /// PINT, drive the triggers among `signals`.
    pub fn new(kind: Kind, irqs: &[u32], signals: &Signals) -> Result<Pint, String> {
        if irqs.len() != kind.inputs {
            return Err(format!("its {} does not have {} interrupts", kind.name, kind.inputs));
        }
        let trigger = |input| signals.trigger(Trigger::Pin(input));
        let triggers = (kind.inputs > PINS).then(|| std::array::from_fn(trigger));
        Ok(Pint::reset_as(kind, irqs.into(), triggers, 0))
    }

    /// The same after reset, while `triggering` are the triggers that are high.
    fn reset_as(
        kind: Kind,
        irqs: Arc<[u32]>,
        triggers: Option<[Wire; PINS]>,
        triggering: u32,
    ) -> Pint {
        Pint {
            kind,
            irqs,
            triggers,
            triggering,
            seen: Time::ZERO,
            inputs: [Input::default(); 8],
            is_level: 0,
            enabled: 0,
            falling: 0,
            rise: 0,
            fall: 0,
            pattern: false,
            sources: 0,
            terms: 0,
            sticky: 0,
            events: 0,
            events_at: 0,
            pulses: 0,
            pulses_end: 0,
            requests: Requests::default(),
            doubts: Doubts::default(),
        }
    }

    /// The pin that `input` has, by its number.
    fn pin_of(&self, input: usize, cx: &BusCx) -> Option<usize> {
        pin_selected(cx, self.kind.first + input)
    }

    /// The input and the term of each slice.
    fn slices(&self) -> impl Iterator<Item = (usize, Term)> + use<> {
        let (sources, terms) = (self.sources, self.terms);
        (0..8).map(move |slice| {
            let field = |register: u32| register >> (SLICES_AT + 3 * slice) & 7;
            (field(sources) as usize, Term::new(field(terms)))
        })
    }

    /// The inputs that can request an interrupt, one bit each.
    fn used(&self) -> u32 {
        if !self.pattern {
            return self.enabled | self.falling & !self.is_level;
        }
        let slices = self.slices().filter(|(_, term)| term.has_input());
        slices.fold(0, |used, (input, _)| used | 1 << input)
    }

    /// The inputs whose level can request one.
    fn used_by_level(&self) -> u32 {
        if !self.pattern {
            return self.enabled & self.is_level;
        }
        let slices = self.slices().filter(|(_, term)| matches!(term, Term::Level(_)));
        slices.fold(0, |used, (input, _)| used | 1 << input)
    }

    /// Have `input` be `level`, which `counts` as an edge if it was not.
    /// Returns whether it was not.
    fn level_set(&mut self, input: usize, level: bool, counts: bool) -> bool {
        let changed = std::mem::replace(&mut self.inputs[input].level, level) != level;
        if changed && counts {
            self.edge(input, level);
        }
        changed
    }

    /// Take in an edge of `input` to `level`.
    fn edge(&mut self, input: usize, level: bool) {
        *if level { &mut self.rise } else { &mut self.fall } |= 1 << input;
        if !self.pattern {
            return;
        }
        for (slice, (source, term)) in self.slices().enumerate() {
            match term {
                _ if source != input => {}
                Term::Sticky(rising, falling) => {
                    let is_wanted = if level { rising } else { falling };
                    self.sticky |= u32::from(is_wanted) << slice;
                }
                Term::Event => self.events |= 1 << slice,
                _ => {}
            }
        }
    }

    /// Take in what the pins have done up to now. Returns the inputs whose
    /// changes did not count, as PINT has no clock.
    fn sync(&mut self, cx: &BusCx) -> u32 {
        let now = cx.moment();
        let since = (Bound::Excluded(self.seen), Bound::Included(now));
        self.seen = now;
        if self.events_at != cx.cycle {
            (self.events, self.events_at) = (0, cx.cycle);
        }
        let shared = cx.shared::<Shared>();
        let gate = self.kind.gate;
        let counts = gate.check(&shared.gates).is_ok() && !gate.is_held(&shared.gates);
        let mut lost = 0;
        for input in 0..self.kind.inputs {
            let was = self.inputs[input];
            // As the pin was configured until now.
            if let Some((pin, (_, reads))) = was.pin.and_then(|pin| Some((pin, pin.input()?))) {
                let mut edges = 0;
                for change in cx.nets.reading_changes_in(reads, since) {
                    edges += u32::from(self.level_set(input, pin.takes(change.to), counts));
                    // One of each kind. The rest, as of a clock, change
                    // nothing.
                    if edges == 2 {
                        break;
                    }
                }
            }
            let pin = self.pin_of(input, cx).map(|pin| *shared.pads.pin(pin));
            let level = pin.is_some_and(|pin| pin.level_at(now, cx));
            self.level_set(input, level, counts);
            self.inputs[input].pin = pin;
            if !counts && level != was.level {
                lost |= 1 << input;
            }
        }
        if self.events != 0 {
            (self.pulses, self.pulses_end) = (self.pulses | self.matches(), cx.cycle + PULSE);
        } else if cx.cycle >= self.pulses_end {
            self.pulses = 0;
        }
        self.requests.set(cx.cycle, self.wanted());
        lost
    }

    /// The matches of the product terms, each at the slice that ends it.
    fn matches(&self) -> u32 {
        if !self.pattern {
            return 0;
        }
        let (mut matches, mut product) = (0, true);
        for (slice, (input, term)) in self.slices().enumerate() {
            product &= match term {
                Term::High => true,
                Term::Sticky(..) => self.sticky >> slice & 1 != 0,
                Term::Level(level) => self.inputs[input].level == level,
                Term::Low => false,
                Term::Event => self.events >> slice & 1 != 0,
            };
            if (self.terms | ENDPOINT_7) >> slice & 1 != 0 {
                matches |= u32::from(product) << slice;
                product = true;
            }
        }
        matches
    }

    /// IST: the interrupts that the pins ask for.
    fn status(&self) -> u32 {
        let levels = (0..8).fold(0, |bits, n| bits | u32::from(self.inputs[n].level) << n);
        let edges = self.rise & self.enabled | self.fall & self.falling;
        self.is_level & self.enabled & !(levels ^ self.falling) | !self.is_level & edges
    }

    fn wanted(&self) -> u32 {
        if self.pattern { self.matches() | self.pulses } else { self.status() }
    }

    fn triggers_drive(&mut self, cx: &mut BusCx) {
        let wanted = self.wanted();
        let changed = wanted ^ std::mem::replace(&mut self.triggering, wanted);
        for (input, wire) in self.triggers.iter().flatten().enumerate() {
            if changed >> input & 1 != 0 {
                wire.drive(wanted >> input & 1 != 0, cx);
            }
        }
    }

    /// "Writing any value to either the PMCFG register or the PMSRC register,
    /// or disabling the pattern-match feature [...] will erase all edge-detect
    /// history" (section 19.6.12).
    fn history_clear(&mut self) {
        (self.sticky, self.events) = (0, 0);
    }
}

impl Block for Pint {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        Ok(match offset {
            ISEL => self.is_level,
            IENR => self.enabled,
            IENF => self.falling,
            RISE => self.rise,
            FALL => self.fall,
            IST if self.pattern => {
                return Err(Refused::Unmodelled("a read of IST while SEL_PMATCH is set"));
            }
            IST => self.status(),
            PMCTRL => u32::from(self.pattern) | self.matches() << PMAT_AT,
            PMSRC => self.sources,
            PMCFG => self.terms,
            SIENR | CIENR | SIENF | CIENF => {
                return Err(Refused::Unmodelled("a read of a register that is only written"));
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let reserved = match offset {
            ISEL..=IST => !self.kind.mask(),
            // ENA_RXEV has a fault of its own, and PMAT is only read.
            PMCTRL => !(PMAT | 3),
            PMSRC => 0xFF,
            PMCFG => 0,
            _ => return Err(Refused::NoModel),
        };
        if value & reserved != 0 {
            return Err(Refused::Unmodelled("setting a reserved bit"));
        }
        self.sync(cx);
        match offset {
            ISEL => self.is_level = value,
            IENR => self.enabled = value,
            SIENR => self.enabled |= value,
            CIENR => self.enabled &= !value,
            IENF => self.falling = value,
            SIENF => self.falling |= value,
            CIENF => self.falling &= !value,
            RISE => self.rise &= !value,
            FALL => self.fall &= !value,
            // "For pins identified as edge-sensitive [...] writing ones to this
            // register clears both rising- and falling-edge detection for the
            // pin. For level-sensitive pins, writing ones inverts the
            // corresponding bit in the active level register" (section
            // 19.6.10).
            IST => {
                self.rise &= !(value & !self.is_level);
                self.fall &= !(value & !self.is_level);
                self.falling ^= value & self.is_level;
            }
            PMCTRL if value & !(PMAT | SEL_PMATCH) != 0 => {
                return Err(Refused::Unmodelled("the event to the cores (ENA_RXEV)"));
            }
            PMCTRL => {
                self.pattern = value & SEL_PMATCH != 0;
                if !self.pattern {
                    self.history_clear();
                }
            }
            PMSRC => {
                self.sources = value;
                self.history_clear();
            }
            _ => {
                self.terms = value & !ENDPOINT_7;
                self.history_clear();
            }
        }
        self.requests.set(cx.cycle, self.wanted());
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        let lost = self.sync(cx);
        self.triggers_drive(cx);
        let used = self.used();
        let inputs = 0..self.kind.inputs;
        let without_pin =
            inputs.filter(|&n| self.inputs[n].pin.is_none()).fold(0, |bits, n| bits | 1 << n);
        let fault = if lost & used != 0 {
            "a pin interrupt while its clock is off or it is held in reset"
        } else if without_pin & self.used_by_level() != 0 {
            "a level of an input without a pin in INPUTMUX"
        } else {
            let pins = (0..self.kind.inputs).filter(|n| used >> n & 1 != 0);
            let pins: Vec<_> = pins.filter_map(|input| self.pin_of(input, cx)).collect();
            self.doubts.report(&pins, self.kind.name, cx);
            return;
        };
        cx.fault(PeripheralFault::Unmodelled { what: fault });
    }

    fn waits(&self, _: &BusCx) -> Vec<WaitFor> {
        let used = self.used();
        let inputs = self.inputs.iter().enumerate().filter(|(n, _)| used >> n & 1 != 0);
        let nets = inputs.filter_map(|(_, input)| input.pin?.input());
        let event = (self.events != 0).then_some(WaitFor::Cycle(self.events_at + 1));
        let pulse = (self.pulses != 0).then_some(WaitFor::Cycle(self.pulses_end));
        nets.map(|(net, _)| WaitFor::Net(net)).chain(event).chain(pulse).collect()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.requests.at(cycle);
        let irqs = self.irqs.iter().enumerate().filter(|(n, _)| requested >> n & 1 != 0);
        irqs.fold(0, |irqs, (_, irq)| irqs | 1 << irq)
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Pint::reset_as(self.kind, self.irqs.clone(), self.triggers, self.triggering);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }
}
