//! The SCTimer/PWM, SCT0: UM11126 rev 2.8 chapter 23.
//!
//! It is a 32-bit counter or two of 16 bits, L and H, and 16 events. An event
//! is a match of a counter, a level or an edge of an input or an output, or
//! both, in the states that its mask has. It starts, stops, halts or limits the
//! counters, captures them, changes the outputs and the state, and requests an
//! interrupt or a transfer by a DMA.
//!
//! All of it works at the edges of the bus clock. At an edge, the events follow
//! from the counters, the outputs and the samples of the inputs as the edge
//! before left them, and what they do takes effect with it. So an edge of an
//! output is seen "by one SCT clock" later (table 532). A match is seen at the
//! edge at which its counter is, or would be, incremented, so that a period has
//! a clock more than the match register that limits it.
//!
//! An input is sampled at each edge, as AIN of INPUT. SIN, which the events
//! see, is that sample, or with INSYNC the one of two clocks before. An input
//! that an event uses while its counter is not halted and whose level is not
//! clear is a finding. So is one without INSYNC while the bus clock is above
//! 100 MHz.
//!
//! In bidirectional mode, a counter that reaches its limit turns and is
//! decremented at once. It reloads its match registers as it gets to 0.
//!
//! While the counter runs, only STOP and HALT of CTRL can be written, and the
//! other bits stay as they are. Writing COUNT, STATE, MATCH or OUTPUT of one
//! that is not halted is a bus error, which CONFLAG has.
//!
//! The SCT stands still while SYSCON has its clock off.
//!
//! Not modelled, and faults: the clock modes 2 and 3, input 7, whose clock
//! SCTCLKSEL gives, writes of the upper half of a register alone, "not
//! possible" by section 23.5.1, and what the manual leaves open: a limit of a
//! stopped counter, one of a counter that is at 0 and turns, and a start and a
//! stop at once.
// TODO: measure on hardware: whether a counter that an event stops or halts
// without a limit keeps its value, as here, or is incremented, which count a
// capture takes (the model: that before the edge), the clocks from an edge of
// an input to an output that it changes (the model: 4 with INSYNC, 2 without),
// what a limit does while the counter goes down (the model: it turns), and
// whether a write clears BUSERRL and BUSERRH (the model: no).

use std::array::from_fn;

use microsim_core::peripheral::{BusCx, Reset, Signal, Size, WaitFor};
use microsim_core::sim::net::Drive;
use microsim_core::{Finding, PeripheralFault};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::clocks::{RESERVED, speed_report};
use crate::inputmux::{SCT_MUXES, sct_line};
use crate::inputs::Inputs;
use crate::pads::{Line, LineId, Lines, SCT_OUTPUTS};
use crate::power::LowPower;
use crate::signals::{SCT_REQUESTS, Signals, TRIGGER_HANDLED, Trigger, Wire, is_selected};
use crate::syscon::Gate;

const CONFIG: u32 = 0x00;
const CTRL: u32 = 0x04;
const LIMIT: u32 = 0x08;
const HALT: u32 = 0x0C;
const STOP: u32 = 0x10;
const START: u32 = 0x14;
const COUNT: u32 = 0x40;
const STATE: u32 = 0x44;
const INPUT: u32 = 0x48;
const REGMODE: u32 = 0x4C;
const OUTPUT: u32 = 0x50;
const OUTPUTDIRCTRL: u32 = 0x54;
const RES: u32 = 0x58;
const DMAREQ0: u32 = 0x5C;
const DMAREQ1: u32 = 0x60;
const EVEN: u32 = 0xF0;
const EVFLAG: u32 = 0xF4;
const CONEN: u32 = 0xF8;
const CONFLAG: u32 = 0xFC;
/// The match registers, or capture registers by REGMODE, and then those that
/// they are reloaded from, or that select the events of a capture.
const MATCH: u32 = 0x100;
const MATCHREL: u32 = 0x200;
/// EVn_STATE and EVn_CTRL, and OUTn_SET and OUTn_CLR, in turn.
const EV: u32 = 0x300;
const OUT: u32 = 0x500;

/// The registers that are `$name`, a number and `$rest`, each `$step` after the
/// one before.
macro_rules! numbered {
    ($name:literal, $rest:literal, $first:expr, $step:expr; $($n:literal)*) => {
        &[$(Modelled {
            name: concat!($name, $n, $rest),
            offset: $first + $step * $n,
            reset: Some(0),
        }),*]
    };
}

/// MATCHn_CAPn and MATCHRELn_CAPCTRLn.
macro_rules! matches_and {
    ($name:literal, $capture:literal, $first:expr; $($n:literal)*) => {
        &[$(Modelled {
            name: concat!($name, $n, $capture, $n),
            offset: $first + 4 * $n,
            reset: Some(0),
        }),*]
    };
}

/// Table 507.
pub(crate) const REGISTERS: [&[Modelled]; 7] = [
    &[
        Modelled { name: "CONFIG", offset: CONFIG, reset: Some(CONFIG_RESET) },
        Modelled { name: "CTRL", offset: CTRL, reset: Some(HALTED | HALTED << 16) },
        Modelled { name: "LIMIT", offset: LIMIT, reset: Some(0) },
        Modelled { name: "HALT", offset: HALT, reset: Some(0) },
        Modelled { name: "STOP", offset: STOP, reset: Some(0) },
        Modelled { name: "START", offset: START, reset: Some(0) },
        Modelled { name: "COUNT", offset: COUNT, reset: Some(0) },
        Modelled { name: "STATE", offset: STATE, reset: Some(0) },
        Modelled { name: "INPUT", offset: INPUT, reset: Some(0) },
        Modelled { name: "REGMODE", offset: REGMODE, reset: Some(0) },
        Modelled { name: "OUTPUT", offset: OUTPUT, reset: Some(0) },
        Modelled { name: "OUTPUTDIRCTRL", offset: OUTPUTDIRCTRL, reset: Some(0) },
        Modelled { name: "RES", offset: RES, reset: Some(0) },
        Modelled { name: "DMAREQ0", offset: DMAREQ0, reset: Some(0) },
        Modelled { name: "DMAREQ1", offset: DMAREQ1, reset: Some(0) },
        Modelled { name: "EVEN", offset: EVEN, reset: Some(0) },
        Modelled { name: "EVFLAG", offset: EVFLAG, reset: Some(0) },
        Modelled { name: "CONEN", offset: CONEN, reset: Some(0) },
        Modelled { name: "CONFLAG", offset: CONFLAG, reset: Some(0) },
    ],
    matches_and!("MATCH", "_CAP", MATCH; 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15),
    matches_and!("MATCHREL", "_CAPCTRL", MATCHREL; 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15),
    numbered!("EV", "_STATE", EV, 8; 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15),
    numbered!("EV", "_CTRL", EV + 4, 8; 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15),
    numbered!("OUT", "_SET", OUT, 8; 0 1 2 3 4 5 6 7 8 9),
    numbered!("OUT", "_CLR", OUT + 4, 8; 0 1 2 3 4 5 6 7 8 9),
];

/// CONFIG (table 508).
const UNIFY: u32 = 1 << 0;
const CLKMODE: u32 = 3 << 1;
/// The counters count the edges of an input.
const SAMPLED: u32 = 1 << 1;
const CKSEL_AT: u32 = 3;
const CKSEL: u32 = 0xF << CKSEL_AT;
/// NORELOAD_L and AUTOLIMIT_L, with those of H behind them.
const NORELOAD_AT: usize = 7;
const INSYNC_AT: u32 = 9;
const AUTOLIMIT_AT: usize = 17;
const CONFIG_BITS: u32 = 0x7_FFFF;
const CONFIG_RESET: u32 = 0xFF << INSYNC_AT;
/// "The SCT clock frequency does not exceed 100 MHz" for an input without
/// INSYNC.
const UNSYNCED_MAX_HZ: u64 = 100_000_000;

/// The half of CTRL of a counter (table 509).
const DOWN: u32 = 1 << 0;
const STOPPED: u32 = 1 << 1;
const HALTED: u32 = 1 << 2;
const CLRCTR: u32 = 1 << 3;
const BIDIR: u32 = 1 << 4;
const PRE_AT: u32 = 5;
const CTRL_BITS: u32 = 0x1FFF;

/// STATE has five bits for each counter, of which the events have 16 states.
/// The others are locked (section 23.7.5).
const STATES: u32 = 0x1F;
const MASKED_STATES: u32 = 16;

/// DMAREQn (table 521).
const DRL: u32 = 1 << 30;
const DRQ: u32 = 1 << 31;

/// CONFLAG (table 526): BUSERRL, with BUSERRH behind it.
const BUSERR_AT: usize = 30;
const BUSERR: u32 = 3 << BUSERR_AT;

/// EVn_CTRL (table 532).
const MATCHSEL: u32 = 0xF;
const HEVENT: u32 = 1 << 4;
const OUTSEL: u32 = 1 << 5;
const IOSEL_AT: u32 = 6;
const IOCOND_AT: u32 = 10;
const COMBMODE_AT: u32 = 12;
const STATELD: u32 = 1 << 14;
const STATEV_AT: u32 = 15;
const MATCHMEM: u32 = 1 << 20;
const DIRECTION_AT: u32 = 21;
const EV_CTRL_BITS: u32 = 0x7F_FFFF;

const EVENTS: usize = 16;
const MATCHES: usize = 16;
/// The low halves of the registers, which are those of counter L.
const LOW: u32 = 0xFFFF;
const ALL_OUTPUTS: u32 = (1 << SCT_OUTPUTS) - 1;
/// Two bits for each output.
const ALL_PAIRS: u32 = (1 << (2 * SCT_OUTPUTS)) - 1;

const NAME: &str = "SCT0";
/// The bit of the SCT in AHBCLKCTRL1.
const GATE: Gate = Gate::new(1, 2);

/// IOCOND.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Condition {
    Low,
    Rise,
    Fall,
    High,
}

impl Condition {
    fn is_edge(self) -> bool {
        matches!(self, Condition::Rise | Condition::Fall)
    }
}

/// COMBMODE.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Combination {
    Or,
    Match,
    Io,
    And,
}

/// An event, by EVn_STATE and EVn_CTRL.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct Event {
    /// The states in which it is enabled, one bit each.
    states: u32,
    control: u32,
}

impl Event {
    /// The counter that it belongs to.
    fn counter(self) -> usize {
        usize::from(self.control & HEVENT != 0)
    }

    fn match_register(self) -> usize {
        (self.control & MATCHSEL) as usize
    }

    /// The number of its input or output.
    fn io(self) -> usize {
        (self.control >> IOSEL_AT & 0xF) as usize
    }

    fn is_of_output(self) -> bool {
        self.control & OUTSEL != 0
    }

    fn condition(self) -> Condition {
        match self.control >> IOCOND_AT & 3 {
            0 => Condition::Low,
            1 => Condition::Rise,
            2 => Condition::Fall,
            _ => Condition::High,
        }
    }

    fn combination(self) -> Combination {
        match self.control >> COMBMODE_AT & 3 {
            0 => Combination::Or,
            1 => Combination::Match,
            2 => Combination::Io,
            _ => Combination::And,
        }
    }

    fn uses_match(self) -> bool {
        self.combination() != Combination::Io
    }

    fn uses_io(self) -> bool {
        self.combination() != Combination::Match
    }
}

/// One of the two counters. The unified one is the first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Counter {
    count: u32,
    /// The count of its prescaler, and what that goes up to.
    prescale_count: u8,
    prescale: u8,
    state: u32,
    halted: bool,
    stopped: bool,
    down: bool,
    bidirectional: bool,
}

impl Counter {
    const RESET: Counter = Counter {
        count: 0,
        prescale_count: 0,
        prescale: 0,
        state: 0,
        halted: true,
        stopped: false,
        down: false,
        bidirectional: false,
    };

    fn runs(&self) -> bool {
        !self.halted && !self.stopped
    }

    fn control(&self) -> u32 {
        let bits = [
            (self.down, DOWN),
            (self.stopped, STOPPED),
            (self.halted, HALTED),
            (self.bidirectional, BIDIR),
        ];
        let bits: u32 = bits.into_iter().filter(|(is_set, _)| *is_set).map(|(_, bit)| bit).sum();
        bits | u32::from(self.prescale) << PRE_AT
    }

    /// Set what `value` has for it in its half of CTRL.
    fn control_set(&mut self, value: u32) {
        if !self.runs() {
            self.bidirectional = value & BIDIR != 0;
            self.down &= self.bidirectional;
            self.prescale = (value >> PRE_AT) as u8;
        }
        if self.halted && value & CLRCTR != 0 {
            self.count_set(0);
        }
        self.halted = value & HALTED != 0;
        self.stopped = value & STOPPED != 0 && !self.halted;
    }

    /// Have the program set the count, which clears the prescaler (section
    /// 23.7.7).
    fn count_set(&mut self, count: u32) {
        (self.count, self.prescale_count) = (count, 0);
        self.down &= count != 0;
    }

    /// The clocks before the one that counts, while the counter runs.
    fn clocks_before(&self) -> u64 {
        self.prescale.wrapping_sub(self.prescale_count).into()
    }

    /// Whether its count is the match `value`, or beyond it with MATCHMEM.
    fn is_at(&self, value: u32, with_beyond: bool) -> bool {
        match with_beyond {
            false => self.count == value,
            true if self.down => self.count <= value,
            true => self.count >= value,
        }
    }

    /// How many counts there are until the count is `value`, if it gets there
    /// before it turns or starts again.
    fn counts_to(&self, value: u32) -> Option<u32> {
        if self.down { self.count.checked_sub(value) } else { value.checked_sub(self.count) }
    }

    /// Take in `clocks` that do nothing but count.
    fn count_on(&mut self, clocks: u64) {
        let Some(more) = clocks.checked_sub(self.clocks_before() + 1) else {
            self.prescale_count = self.prescale_count.wrapping_add(clocks as u8);
            return;
        };
        let period = u64::from(self.prescale) + 1;
        self.prescale_count = (more % period) as u8;
        let counts = (1 + more / period) as u32;
        if self.down { self.count -= counts } else { self.count += counts }
    }
}

pub(crate) struct Sct {
    irq: u32,
    outputs: [Line; SCT_OUTPUTS],
    /// The nets of its DMA requests.
    triggers: [Wire; SCT_REQUESTS],
    state: State,
    /// The outputs as the lines carry them.
    driven: Option<u32>,
    /// The DMA requests as the nets have them.
    requesting: u32,
    inputs: Inputs,
    /// Input 0 to 6 are sampled, as INPUT was read.
    input_read: bool,
    /// SYSCON has its clock off.
    is_off: bool,
    /// It uses an input without INSYNC that the clock is too fast for.
    is_too_fast: bool,
    interrupt: Requests,
}

/// The registers, and what the edges of the clock change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct State {
    /// The cycle of the last clock edge that is in the rest.
    cycle: u64,
    config: u32,
    counters: [Counter; 2],
    /// LIMIT, HALT, STOP and START.
    limits: u32,
    halts: u32,
    stops: u32,
    starts: u32,
    captures: u32,
    outputs: u32,
    output_directions: u32,
    resolution: u32,
    dma: [u32; SCT_REQUESTS],
    /// DRQ of each of them, one bit each.
    requests: u32,
    enabled: u32,
    flags: u32,
    conflicts_enabled: u32,
    conflicts: u32,
    matches: [u32; MATCHES],
    reloads: [u32; MATCHES],
    events: [Event; EVENTS],
    sets: [u32; SCT_OUTPUTS],
    clears: [u32; SCT_OUTPUTS],
    /// The outputs before the last edge.
    outputs_before: u32,
    /// The inputs that are high, one bit each, and that were at the last edges,
    /// the latest first.
    inputs: u32,
    samples: [u32; 4],
    /// Something has happened that the manual does not say the effect of.
    undecided: Option<&'static str>,
}

/// Whether the bit `n` of `bits` is set.
fn bit(bits: u32, n: usize) -> bool {
    bits >> n & 1 != 0
}

/// The half of `register` for `counter`.
fn half(register: u32, counter: usize) -> u32 {
    register >> (16 * counter) & LOW
}

impl State {
    fn new(cycle: u64) -> State {
        State {
            cycle,
            config: CONFIG_RESET,
            counters: [Counter::RESET; 2],
            limits: 0,
            halts: 0,
            stops: 0,
            starts: 0,
            captures: 0,
            outputs: 0,
            output_directions: 0,
            resolution: 0,
            dma: [0; SCT_REQUESTS],
            requests: 0,
            enabled: 0,
            flags: 0,
            conflicts_enabled: 0,
            conflicts: 0,
            matches: [0; MATCHES],
            reloads: [0; MATCHES],
            events: [Event::default(); EVENTS],
            sets: [0; SCT_OUTPUTS],
            clears: [0; SCT_OUTPUTS],
            outputs_before: 0,
            inputs: 0,
            samples: [0; 4],
            undecided: None,
        }
    }

    fn is_unified(&self) -> bool {
        self.config & UNIFY != 0
    }

    /// The counters that there are.
    fn counters(&self) -> std::ops::Range<usize> {
        0..if self.is_unified() { 1 } else { 2 }
    }

    /// The highest count of a counter.
    fn top(&self) -> u32 {
        if self.is_unified() { u32::MAX } else { LOW }
    }

    /// What `register`, of a match or a capture, has for `counter`.
    fn value(&self, register: u32, counter: usize) -> u32 {
        if self.is_unified() { register } else { half(register, counter) }
    }

    /// The bits of such a register for `counter`.
    fn value_mask(&self, counter: usize) -> u32 {
        if self.is_unified() { u32::MAX } else { LOW << (16 * counter) }
    }

    /// The value of the match register `n` for `counter`, if it is one.
    fn match_value(&self, n: usize, counter: usize) -> Option<u32> {
        let is_match = !bit(self.captures, n + 16 * counter);
        is_match.then(|| self.value(self.matches[n], counter))
    }

    /// The match register that limits `counter` by AUTOLIMIT.
    fn automatic_limit(&self, counter: usize) -> Option<u32> {
        bit(self.config, AUTOLIMIT_AT + counter).then(|| self.match_value(0, counter))?
    }

    /// The input whose edges are counted, if one's are, and whether by falling.
    fn counted(&self) -> Option<(usize, bool)> {
        let select = (self.config & CKSEL) >> CKSEL_AT;
        (self.config & CLKMODE == SAMPLED).then_some((select as usize >> 1, select & 1 != 0))
    }

    /// The inputs as the events see them at the last edge, or `age` edges
    /// before it.
    fn synced(&self, age: usize) -> u32 {
        let insync = self.config >> INSYNC_AT;
        self.samples[2 + age] & insync | self.samples[age] & !insync
    }

    fn has_condition(&self, condition: Condition, is_high: bool, was_high: bool) -> bool {
        match condition {
            Condition::Low => !is_high,
            Condition::High => is_high,
            Condition::Rise => is_high && !was_high,
            Condition::Fall => !is_high && was_high,
        }
    }

    /// Whether the input or output of `event` is as it says.
    fn has_io(&self, event: Event) -> bool {
        let (now, before) = if event.is_of_output() {
            (self.outputs, self.outputs_before)
        } else {
            (self.synced(0), self.synced(1))
        };
        self.has_condition(event.condition(), bit(now, event.io()), bit(before, event.io()))
    }

    /// Whether `event` can occur in the state that its counter is in.
    fn is_enabled(&self, event: Event) -> bool {
        if event.states == 0 {
            return false;
        }
        let counter = &self.counters[event.counter()];
        let in_state = counter.state < MASKED_STATES && bit(event.states, counter.state as usize);
        let goes_its_way = match event.control >> DIRECTION_AT {
            1 => !counter.bidirectional || !counter.down,
            2 => !counter.bidirectional || counter.down,
            _ => true,
        };
        !counter.halted && in_state && goes_its_way
    }

    /// Whether the counter of `event` is at its match register.
    fn is_at_match(&self, event: Event) -> bool {
        let value = self.match_value(event.match_register(), event.counter());
        let counter = &self.counters[event.counter()];
        value.is_some_and(|value| counter.is_at(value, event.control & MATCHMEM != 0))
    }

    /// The events that occur at the next edge, one bit each, at which the
    /// counters in `counting` count (table 535).
    fn events_now(&self, counting: [bool; 2]) -> u32 {
        let occurs = |event: Event| {
            let matches = || counting[event.counter()] && self.is_at_match(event);
            match event.combination() {
                Combination::Or => self.has_io(event) || matches(),
                Combination::Match => matches(),
                Combination::Io => self.has_io(event),
                Combination::And if event.condition().is_edge() => {
                    self.has_io(event) && self.is_at_match(event)
                }
                Combination::And => self.has_io(event) && matches(),
            }
        };
        let events = self.events.iter().enumerate();
        let now = events.filter(|&(_, &event)| self.is_enabled(event) && occurs(event));
        now.fold(0, |events, (n, _)| events | 1 << n)
    }

    /// How many clock edges from now there is one that does more than count, if
    /// no input changes before.
    fn edges_to_event(&self) -> Option<u64> {
        if self.counters().all(|n| self.counters[n].halted) && self.is_settled() {
            return None;
        }
        let is_level = |event: &Event| {
            let has_level = matches!(event.combination(), Combination::Io | Combination::Or);
            has_level && !event.condition().is_edge() && self.has_io(*event)
        };
        let level = || self.events.iter().any(|event| self.is_enabled(*event) && is_level(event));
        if !self.is_settled() || level() {
            return Some(1);
        }
        self.counters().filter_map(|counter| self.edges_to_match(counter)).min()
    }

    /// Whether the events see the inputs and the outputs as they are now and
    /// without edges.
    fn is_settled(&self) -> bool {
        self.samples == [self.inputs; 4] && self.outputs_before == self.outputs
    }

    /// How many clock edges from now `number` counts from a value at which
    /// something can happen, if it runs by itself.
    fn edges_to_match(&self, number: usize) -> Option<u64> {
        let counter = &self.counters[number];
        if !counter.runs() || self.counted().is_some() {
            return None;
        }
        let turn = if counter.down { 1 } else { self.top() };
        let limit = self.automatic_limit(number);
        let first = counter.counts_to(turn).into_iter();
        let first = first.chain(limit.and_then(|limit| counter.counts_to(limit))).min();
        let events = self.events.iter().filter(|&&event| {
            let has_io = || {
                let condition = event.condition();
                event.combination() != Combination::And
                    || !condition.is_edge() && self.has_io(event)
            };
            event.counter() == number && event.uses_match() && self.is_enabled(event) && has_io()
        });
        let matches = events.filter_map(|&event| {
            if self.is_at_match(event) {
                return Some(0);
            }
            counter.counts_to(self.match_value(event.match_register(), number)?)
        });
        let counts = matches.chain(first).min().unwrap_or(0);
        let period = u64::from(counter.prescale) + 1;
        Some(counter.clocks_before() + u64::from(counts) * period + 1)
    }

    /// Take in the clock edges up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        while let Some(left) = cycle.checked_sub(self.cycle).filter(|&left| left > 0) {
            match self.edges_to_event().filter(|&edges| edges <= left) {
                Some(edges) => {
                    self.count_on(edges - 1);
                    self.edge();
                }
                None => self.count_on(left),
            }
        }
    }

    /// Take in `edges` clock edges that only count.
    fn count_on(&mut self, edges: u64) {
        self.cycle += edges;
        if edges == 0 || self.counted().is_some() {
            return;
        }
        for number in self.counters() {
            if self.counters[number].runs() {
                self.counters[number].count_on(edges);
            }
        }
    }

    /// Take in the next clock edge.
    fn edge(&mut self) {
        self.cycle += 1;
        let is_clocked = self.counted().is_none_or(|(input, by_falling)| {
            let edge = if by_falling { Condition::Fall } else { Condition::Rise };
            self.has_condition(edge, bit(self.synced(0), input), bit(self.synced(1), input))
        });
        let clocked = self.counters.map(|counter| counter.runs() && is_clocked);
        let counting: [bool; 2] =
            from_fn(|n| clocked[n] && self.counters[n].prescale_count == self.counters[n].prescale);
        let events = self.events_now(counting);
        let outputs = self.outputs;
        self.flags |= events;
        for (request, mask) in self.dma.iter().enumerate() {
            self.requests |= u32::from(mask & events != 0) << request;
        }
        self.outputs_change(events);
        for number in self.counters() {
            self.capture(number, events);
            self.state_change(number, events);
            self.step(number, events, clocked[number], counting[number]);
        }
        self.outputs_before = outputs;
        self.samples = [self.inputs, self.samples[0], self.samples[1], self.samples[2]];
    }

    /// Have `counter` be captured as `events` say.
    fn capture(&mut self, counter: usize, events: u32) {
        let mask = self.value_mask(counter);
        let count = self.counters[counter].count << (16 * counter);
        for n in (0..MATCHES).filter(|n| bit(self.captures, n + 16 * counter)) {
            if half(self.reloads[n], counter) & events != 0 {
                self.matches[n] = self.matches[n] & !mask | count;
            }
        }
    }

    /// Change the state of `counter` by the highest of its `events`.
    fn state_change(&mut self, counter: usize, events: u32) {
        let own = |n: &usize| bit(events, *n) && self.events[*n].counter() == counter;
        if let Some(last) = (0..EVENTS).rev().find(own) {
            let control = self.events[last].control;
            let value = control >> STATEV_AT & STATES;
            let state = &mut self.counters[counter].state;
            *state = if control & STATELD != 0 { value } else { (*state + value) & STATES };
        }
    }

    /// Have the counter `number` go on as `events` say. Its prescaler does if
    /// it `is_clocked`, and it counts if it `is_counting`.
    fn step(&mut self, number: usize, events: u32, is_clocked: bool, is_counting: bool) {
        let selected = |register: u32| half(register, number) & events != 0;
        let (starts, stops) = (selected(self.starts), selected(self.stops));
        let halts = selected(self.halts);
        let (limit, top) = (self.automatic_limit(number), self.top());
        let counter = &mut self.counters[number];
        let is_at_limit = limit == Some(counter.count) || !counter.down && counter.count == top;
        let is_limited = selected(self.limits) || is_counting && is_at_limit;
        if starts && stops {
            self.undecided = Some("a start and a stop of a counter of the SCTimer at once");
        }
        if is_limited && !counter.runs() {
            self.undecided = Some("a limit of a stopped counter of the SCTimer");
        }
        if is_clocked {
            let next = counter.prescale_count.wrapping_add(1);
            counter.prescale_count = if is_counting { 0 } else { next };
        }
        let mut reloads = false;
        let counts = is_counting && !stops && !halts;
        if !counter.bidirectional {
            if is_limited {
                (counter.count, counter.prescale_count) = (0, 0);
                reloads = true;
            } else if counts {
                counter.count += 1;
            }
        } else {
            if is_limited && !counter.down && counter.count == 0 {
                self.undecided = Some("a counter of the SCTimer that turns at 0");
            }
            counter.down ^= is_limited;
            if counts && counter.down {
                counter.count = counter.count.saturating_sub(1);
                reloads = counter.count == 0;
                counter.down = !reloads;
            } else if counts {
                counter.count += 1;
            }
        }
        counter.stopped = !counter.halted && !halts && (counter.stopped && !starts || stops);
        counter.halted |= halts;
        if reloads && !bit(self.config, NORELOAD_AT + number) {
            self.reload(number);
        }
    }

    /// Load the match registers of `counter` from their reload registers.
    fn reload(&mut self, counter: usize) {
        let mask = self.value_mask(counter);
        for n in (0..MATCHES).filter(|n| !bit(self.captures, n + 16 * counter)) {
            self.matches[n] = self.matches[n] & !mask | self.reloads[n] & mask;
        }
        for (request, dma) in self.dma.iter().enumerate() {
            self.requests |= u32::from(counter == 0 && dma & DRL != 0) << request;
        }
    }

    /// Change the outputs as `events` say. They do "when neither counter is
    /// halted" (table 533).
    fn outputs_change(&mut self, events: u32) {
        if events == 0 || self.counters().any(|n| self.counters[n].halted) {
            return;
        }
        for output in 0..SCT_OUTPUTS {
            let pair = |register: u32| register >> (2 * output) & 3;
            let is_reversed = match pair(self.output_directions) {
                0 => false,
                direction => self.counters[direction as usize - 1].down,
            };
            let sets = self.sets[output] & events != 0;
            let clears = self.clears[output] & events != 0;
            let is_high = bit(self.outputs, output);
            let level = match (sets, clears) {
                (false, false) => continue,
                (true, true) => match pair(self.resolution) {
                    0 => {
                        self.conflicts |= 1 << output;
                        continue;
                    }
                    1 => !is_reversed,
                    2 => is_reversed,
                    _ => !is_high,
                },
                _ => sets != is_reversed,
            };
            self.outputs = self.outputs & !(1 << output) | u32::from(level) << output;
        }
    }

    /// The inputs that it looks at, one bit each.
    fn inputs_used(&self) -> u32 {
        if self.counters().all(|n| self.counters[n].halted) {
            return 0;
        }
        let uses = |event: &&Event| {
            let is_halted = self.counters[event.counter()].halted;
            event.states != 0 && event.uses_io() && !event.is_of_output() && !is_halted
        };
        let events = self.events.iter().filter(uses).map(|event| event.io());
        let counted = self.counted().map(|(input, _)| input);
        events.chain(counted).fold(0, |used, input| used | 1 << input)
    }

    /// Whether a clock edge can change what others see.
    fn is_visible(&self) -> bool {
        self.enabled != 0
            || self.conflicts_enabled != 0
            || self.dma != [0; SCT_REQUESTS]
            || self.sets.iter().chain(&self.clears).any(|&events| events != 0)
    }

    fn requests_interrupt(&self) -> bool {
        self.flags & self.enabled | self.conflicts & self.conflicts_enabled != 0
    }

    /// Check that there is a model for what the registers say, once a counter
    /// runs by them.
    fn check(&self) -> Result<(), &'static str> {
        if self.counters().all(|n| self.counters[n].halted) {
            return Ok(());
        }
        let pairs = (0..SCT_OUTPUTS).map(|output| self.output_directions >> (2 * output) & 3);
        if self.is_unified() && pairs.into_iter().any(|direction| direction == 2) {
            return Err("an output of the SCTimer reversed by counter H with UNIFY");
        }
        for event in self.events.iter().filter(|event| event.states != 0) {
            if self.is_unified() && event.counter() != 0 {
                return Err("an event of the SCTimer's counter H with UNIFY");
            }
            let is_match = self.match_value(event.match_register(), event.counter()).is_some();
            if event.uses_match() && !is_match {
                return Err("an event of the SCTimer that matches a capture register");
            }
            if event.uses_io() {
                match event.io() {
                    output if event.is_of_output() && output >= SCT_OUTPUTS => {
                        return Err("an event of an output that the SCTimer does not have");
                    }
                    input if !event.is_of_output() && input > SCT_MUXES => {
                        return Err("an event of an input that the SCTimer does not have");
                    }
                    _ => {}
                }
            }
        }
        if bit(self.inputs_used(), SCT_MUXES) {
            return Err(CLOCK_INPUT);
        }
        Ok(())
    }

    fn read(&self, offset: u32) -> Result<u32, Refused> {
        let both =
            |value: fn(&Counter) -> u32| value(&self.counters[0]) | value(&self.counters[1]) << 16;
        Ok(match offset {
            CONFIG => self.config,
            CTRL => both(Counter::control),
            LIMIT => self.limits,
            HALT => self.halts,
            STOP => self.stops,
            START => self.starts,
            COUNT if self.is_unified() => self.counters[0].count,
            COUNT => both(|counter| counter.count),
            STATE => both(|counter| counter.state),
            INPUT => self.samples[0] | self.synced(0) << 16,
            REGMODE => self.captures,
            OUTPUT => self.outputs,
            OUTPUTDIRCTRL => self.output_directions,
            RES => self.resolution,
            DMAREQ0 | DMAREQ1 => {
                let request = usize::from(offset == DMAREQ1);
                self.dma[request] | if bit(self.requests, request) { DRQ } else { 0 }
            }
            EVEN => self.enabled,
            EVFLAG => self.flags,
            CONEN => self.conflicts_enabled,
            CONFLAG => self.conflicts,
            _ => match bank(offset).ok_or(Refused::NoModel)? {
                Bank::Match(n) => self.matches[n],
                Bank::Reload(n) => self.reloads[n],
                Bank::States(n) => self.events[n].states,
                Bank::Control(n) => self.events[n].control,
                Bank::Set(n) => self.sets[n],
                Bank::Clear(n) => self.clears[n],
            },
        })
    }

    /// Write `value` to the register at `offset`, or only its lower half if not
    /// `is_word`.
    fn write(&mut self, offset: u32, value: u32, is_word: bool) -> Result<(), Refused> {
        if value & !defined(offset) != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        let merged = |old: u32| if is_word { value } else { old & !LOW | value };
        match offset {
            CONFIG => return self.config_write(value),
            CTRL => {
                let written = if is_word { 2 } else { 1 };
                for (n, counter) in self.counters.iter_mut().enumerate().take(written) {
                    counter.control_set(half(value, n));
                }
            }
            LIMIT => self.limits = merged(self.limits),
            HALT => self.halts = merged(self.halts),
            STOP => self.stops = merged(self.stops),
            START => self.starts = merged(self.starts),
            COUNT => {
                return self.halted_write(is_word, |state, n| {
                    let count = state.value(value, n);
                    state.counters[n].count_set(count);
                });
            }
            STATE => {
                return self
                    .halted_write(is_word, |state, n| state.counters[n].state = half(value, n));
            }
            REGMODE => self.captures = merged(self.captures),
            OUTPUT => {
                let errors = self.errors(is_word);
                if errors != 0 {
                    self.conflicts = self.conflicts & !BUSERR | errors;
                    return Err(Refused::BusError);
                }
                self.outputs = value;
            }
            OUTPUTDIRCTRL => {
                if value & value >> 1 & (ALL_PAIRS / 3) != 0 {
                    return Err(Refused::Unmodelled("the reserved SETCLRn of OUTPUTDIRCTRL"));
                }
                self.output_directions = value;
            }
            RES => self.resolution = value,
            DMAREQ0 => self.dma[0] = value & !DRQ,
            DMAREQ1 => self.dma[1] = value & !DRQ,
            EVEN => self.enabled = value,
            EVFLAG => self.flags &= !value,
            CONEN => self.conflicts_enabled = value,
            CONFLAG => self.conflicts &= !value | BUSERR,
            INPUT => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => match bank(offset).ok_or(Refused::NoModel)? {
                Bank::Match(n) => return self.match_write(n, value, is_word),
                Bank::Reload(n) => self.reloads[n] = merged(self.reloads[n]),
                Bank::States(n) => self.events[n].states = value,
                Bank::Control(_) if value >> DIRECTION_AT == 3 => {
                    return Err(Refused::Unmodelled("the reserved DIRECTION of EVn_CTRL"));
                }
                Bank::Control(n) => self.events[n].control = value,
                Bank::Set(n) => self.sets[n] = value,
                Bank::Clear(n) => self.clears[n] = value,
            },
        }
        Ok(())
    }

    fn config_write(&mut self, value: u32) -> Result<(), Refused> {
        let changed = self.config ^ value;
        let is_halted = self.counters().all(|n| self.counters[n].halted);
        if changed & (UNIFY | CLKMODE | CKSEL) != 0 && !is_halted {
            return Err(Refused::Unmodelled("a change of the SCTimer's clock or UNIFY as it runs"));
        }
        if value & CLKMODE > SAMPLED {
            return Err(Refused::Unmodelled("a CLKMODE of the SCTimer with an input as its clock"));
        }
        let count = self.read(COUNT)?;
        self.config = value;
        if changed & UNIFY != 0 {
            let counts = [self.value(count, 0), count >> 16];
            for (counter, count) in self.counters.iter_mut().zip(counts) {
                counter.count = count;
            }
        }
        Ok(())
    }

    /// BUSERRL and BUSERRH for a write that needs the counters it is for to be
    /// halted.
    fn errors(&self, is_word: bool) -> u32 {
        let written = self.counters().filter(|&n| is_word || n == 0);
        let running = written.filter(|&n| !self.counters[n].halted);
        running.fold(0, |errors, n| errors | 1 << (BUSERR_AT + n))
    }

    /// Have `write` write the part of a register for each counter that is
    /// halted. Those of others are bus errors.
    fn halted_write(
        &mut self,
        is_word: bool,
        write: impl Fn(&mut State, usize),
    ) -> Result<(), Refused> {
        let errors = self.errors(is_word);
        for n in self.counters().filter(|&n| is_word || n == 0) {
            if !bit(errors, BUSERR_AT + n) {
                write(self, n);
            }
        }
        if errors == 0 {
            return Ok(());
        }
        self.conflicts = self.conflicts & !BUSERR | errors;
        Err(Refused::BusError)
    }

    fn match_write(&mut self, n: usize, value: u32, is_word: bool) -> Result<(), Refused> {
        let written = self.counters().filter(|&counter| is_word || counter == 0);
        for counter in written.filter(|counter| bit(self.captures, n + 16 * counter)) {
            if (self.matches[n] ^ value) & self.value_mask(counter) != 0 {
                return Err(Refused::Unmodelled("a write to a capture register of the SCTimer"));
            }
        }
        self.halted_write(is_word, |state, counter| {
            let mask = state.value_mask(counter);
            state.matches[n] = state.matches[n] & !mask | value & mask;
        })
    }
}

const CLOCK_INPUT: &str = "the input 7 of the SCTimer, its function clock";

/// The bits that the register at `offset` has.
fn defined(offset: u32) -> u32 {
    match offset {
        CONFIG => CONFIG_BITS,
        CTRL => CTRL_BITS | CTRL_BITS << 16,
        STATE => STATES | STATES << 16,
        OUTPUT | CONEN => ALL_OUTPUTS,
        OUTPUTDIRCTRL | RES => ALL_PAIRS,
        DMAREQ0 | DMAREQ1 => LOW | DRL | DRQ,
        EVEN | EVFLAG => LOW,
        CONFLAG => ALL_OUTPUTS | BUSERR,
        _ => match bank(offset) {
            Some(Bank::Control(_)) => EV_CTRL_BITS,
            Some(Bank::States(_) | Bank::Set(_) | Bank::Clear(_)) => LOW,
            _ => u32::MAX,
        },
    }
}

/// A register that there are many of, with its number.
enum Bank {
    Match(usize),
    Reload(usize),
    States(usize),
    Control(usize),
    Set(usize),
    Clear(usize),
}

fn bank(offset: u32) -> Option<Bank> {
    let number = |first: u32, size: u32, count: usize| {
        let number = (offset.checked_sub(first)? / size) as usize;
        (number < count).then_some(number)
    };
    let is_first = offset.is_multiple_of(8);
    let event = || {
        let n = number(EV, 8, EVENTS)?;
        Some(if is_first { Bank::States(n) } else { Bank::Control(n) })
    };
    let output = || {
        let n = number(OUT, 8, SCT_OUTPUTS)?;
        Some(if is_first { Bank::Set(n) } else { Bank::Clear(n) })
    };
    let matches = number(MATCH, 4, MATCHES).map(Bank::Match);
    let matches = matches.or_else(|| number(MATCHREL, 4, MATCHES).map(Bank::Reload));
    matches.or_else(event).or_else(output)
}

/// Whether the register at `offset` is one of two, for L and for H.
fn is_halved(offset: u32) -> bool {
    matches!(offset, CTRL | LIMIT | HALT | STOP | START | COUNT | STATE | REGMODE)
        || matches!(bank(offset), Some(Bank::Match(_) | Bank::Reload(_)))
}

impl Sct {
    /// The SCT, which drives its outputs among `lines` and its DMA requests
    /// among `signals`, and requests the interrupt `irq`.
    pub fn new(irq: u32, lines: &Lines, signals: &Signals) -> Sct {
        Sct {
            irq,
            outputs: from_fn(|output| lines.line(LineId::sct_output(output))),
            triggers: from_fn(|request| signals.trigger(Trigger::Sct(request))),
            state: State::new(0),
            driven: None,
            requesting: 0,
            inputs: Inputs::default(),
            input_read: false,
            is_off: true,
            is_too_fast: false,
            interrupt: Requests::default(),
        }
    }

    /// Take in the clock edges up to now, unless the clock was off.
    fn sync(&mut self, cx: &BusCx) {
        if self.is_off {
            self.state.cycle = cx.cycle;
        } else {
            self.state.advance(cx.cycle);
        }
        self.is_off = !cx.shared::<Shared>().has_bus_clock(GATE);
    }

    fn undecided_check(&mut self) -> Result<(), Refused> {
        self.state.undecided.take().map_or(Ok(()), |what| Err(Refused::Unmodelled(what)))
    }

    /// The lines that INPUTMUX selects as the inputs, of those that are one.
    fn lines(&self, cx: &BusCx) -> [Option<LineId>; SCT_MUXES] {
        cx.shared::<Shared>().sct_inputs.map(sct_line)
    }

    /// Take in the levels of the inputs that are used. One that was not used
    /// before has no edge.
    fn inputs_take(&mut self, cx: &mut BusCx) {
        let lines = self.lines(cx);
        let selected = || lines.iter().enumerate().filter(|(_, line)| line.is_some());
        let read = if self.input_read { selected().map(|(n, _)| 1 << n).sum() } else { 0 };
        let used = self.state.inputs_used() | read;
        let new = self.inputs.take(used, &lines, NAME, cx);
        let high = self.inputs.high;
        self.state.inputs = high;
        for sample in &mut self.state.samples {
            *sample = *sample & !new | high & new;
        }
        let unsynced = used & !(self.state.config >> INSYNC_AT) != 0;
        let now = cx.time();
        let is_too_fast = unsynced && {
            let system = cx.shared::<Shared>().clocks.system(now);
            system.is_ok_and(|rate| rate.nominal_hz > UNSYNCED_MAX_HZ)
        };
        if is_too_fast && !self.is_too_fast {
            speed_report(cx, "an input of the SCTimer without INSYNC above 100 MHz");
        }
        self.is_too_fast = is_too_fast;
    }

    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let outputs = self.state.outputs;
        let before = self.driven.replace(outputs);
        for (n, line) in self.outputs.iter().enumerate() {
            let is_high = bit(outputs, n);
            if before.map(|before| bit(before, n)) != Some(is_high) {
                cx.drive(line.out.1, if is_high { Drive::High } else { Drive::Low });
            }
        }
    }

    /// Drive the requests that a DMA has a channel for.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        let requests = (0..SCT_REQUESTS)
            .filter(|&n| bit(self.state.requests, n) && is_selected(Trigger::Sct(n), cx))
            .fold(0, |requests, n| requests | 1 << n);
        let changed = requests ^ std::mem::replace(&mut self.requesting, requests);
        for (n, wire) in self.triggers.iter().enumerate() {
            if bit(changed, n) {
                wire.drive(bit(requests, n), cx);
            }
        }
    }

    fn register_write(&mut self, offset: u32, value: u32, is_word: bool) -> Result<(), Refused> {
        self.undecided_check()?;
        self.state.write(offset, value, is_word)?;
        self.state.check().map_err(Refused::Unmodelled)
    }
}

impl Block for Sct {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        self.undecided_check()?;
        if offset == INPUT {
            if cx.shared::<Shared>().clocks.has_sct_clock() {
                return Err(Refused::Unmodelled(CLOCK_INPUT));
            }
            self.input_read = true;
            self.inputs_take(cx);
        }
        self.state.read(offset)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        self.register_write(offset, value, true)
    }

    fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        if size != Size::Half || !is_halved(offset & !3) {
            return Err(Refused::Unmodelled("a read of less than a word"));
        }
        Ok(half(self.read(offset & !3, cx)?, (offset as usize & 2) / 2))
    }

    /// "Attempting to write a half-word value results in a bus error" for
    /// CONFIG, and so for the DMA requests.
    ///
    /// Of most registers the unified counter uses "only the _L bits", so their
    /// lower half can be written for it too, as NXP's driver does. COUNT and
    /// the match registers have 32 bits then, and the manual does not say what
    /// writing half of one does.
    fn narrow_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        self.sync(cx);
        let register = offset & !3;
        if size == Size::Half && matches!(register, CONFIG | DMAREQ0 | DMAREQ1) {
            return Err(Refused::BusError);
        }
        let has_32_bits = register == COUNT || matches!(bank(register), Some(Bank::Match(_)));
        let is_whole = has_32_bits && self.state.is_unified();
        if size != Size::Half || !is_halved(register) || is_whole {
            return Err(Refused::Unmodelled("a write of less than a word"));
        }
        if offset != register {
            let what = "a write of the upper half of a register of the SCTimer alone";
            return Err(Refused::Unmodelled(what));
        }
        self.register_write(register, value, false)
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        (self.state, self.inputs) = (State::new(cx.cycle), Inputs::default());
        (self.input_read, self.is_off) = (false, true);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn sleep(&mut self, _: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        if self.state.counters.iter().any(Counter::runs) {
            cx.report(Finding::clock_stopped(cx.time(), "SCT"));
        }
        Ok(())
    }

    /// A DMA took a request.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), Refused> {
        if signal.number != TRIGGER_HANDLED {
            return Err(Refused::Unmodelled("a signal that the SCTimer does not know"));
        }
        self.sync(cx);
        self.state.requests &= !(1 << signal.data[0]);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.sync(cx);
        if let Some(what) = self.state.undecided.take() {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        self.inputs_take(cx);
        self.outputs_drive(cx);
        self.requests_drive(cx);
        self.interrupt.set(cx.cycle, self.state.requests_interrupt().into());
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        if self.is_off {
            return Vec::new();
        }
        let event = self.state.edges_to_event().filter(|_| self.state.is_visible());
        let event = event.map(|edges| WaitFor::Cycle(self.state.cycle.saturating_add(edges)));
        self.inputs.waits(&self.lines(cx), cx).into_iter().chain(event).collect()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.interrupt.at(cycle)) << self.irq
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Numbers that follow from the one before, after Marsaglia's xorshift32.
    struct Numbers(u32);

    impl Numbers {
        fn next(&mut self) -> u32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 17;
            self.0 ^= self.0 << 5;
            self.0
        }

        fn below(&mut self, end: u32) -> u32 {
            self.next() % end
        }
    }

    /// An SCT with registers of any values that a program can run it with.
    fn any_state(numbers: &mut Numbers) -> State {
        let mut state = State::new(0);
        let is_unified = numbers.below(2);
        let others = numbers.next() & (3 << NORELOAD_AT | 3 << AUTOLIMIT_AT | 0xFF << INSYNC_AT);
        let sampled = if numbers.below(4) == 0 { SAMPLED } else { 0 };
        state.config = is_unified | sampled | numbers.below(4) << CKSEL_AT | others;
        for n in 0..MATCHES {
            state.matches[n] = numbers.below(40) | numbers.below(40) << 16;
            state.reloads[n] = numbers.below(40) | numbers.below(40) << 16;
            if is_unified != 0 {
                (state.matches[n], state.reloads[n]) = (numbers.below(90), numbers.below(90));
            }
        }
        for event in &mut state.events[..6] {
            event.states = numbers.below(8);
            event.control = numbers.next() & EV_CTRL_BITS & !(2 << IOSEL_AT | 0xC << IOSEL_AT);
            event.control &= !(2 << DIRECTION_AT) | numbers.below(2) << (DIRECTION_AT + 1);
            if event.control >> DIRECTION_AT == 3 {
                event.control &= !(1 << DIRECTION_AT);
            }
            if is_unified != 0 {
                event.control &= !HEVENT;
            }
        }
        // Few events for each of these, as they often mean that little goes on.
        let mut few = || numbers.next() & numbers.next() & numbers.next() & 0x3F_003F;
        (state.limits, state.stops, state.starts) = (few(), few(), few());
        state.halts = few() & few();
        for output in 0..SCT_OUTPUTS {
            (state.sets[output], state.clears[output]) = (few() & LOW, few() & LOW);
        }
        state.dma = [few() & LOW | DRL, few() & LOW];
        state.resolution = numbers.next() & ALL_PAIRS;
        state.output_directions = numbers.next() & (ALL_PAIRS / 3);
        for counter in &mut state.counters {
            counter.halted = false;
            counter.bidirectional = numbers.below(2) != 0;
            counter.prescale = if numbers.below(2) != 0 { 0 } else { numbers.below(5) as u8 };
            counter.state = numbers.below(3);
        }
        state
    }

    /// Skipping the clock edges that only count gives what each of them does.
    #[test]
    fn edges_that_only_count_can_be_skipped() {
        let mut numbers = Numbers(1);
        for _ in 0..3000 {
            let mut skipping = any_state(&mut numbers);
            let mut stepping = skipping;
            for _ in 0..12 {
                let edges = numbers.below(200);
                skipping.advance(skipping.cycle + u64::from(edges));
                for _ in 0..edges {
                    stepping.edge();
                }
                assert_eq!(skipping, stepping);
                skipping.inputs = numbers.below(2);
                stepping.inputs = skipping.inputs;
            }
        }
    }
}
