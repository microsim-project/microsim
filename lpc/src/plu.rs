//! The programmable logic unit, PLU: UM11126 rev 2.8 chapter 37.
//!
//! It has 26 look-up tables, LUTs, each with five inputs that select from the
//! pins PLU_IN0 to PLU_IN5, the other LUTs and four flip-flops. PLU_CLKIN
//! clocks the flip-flops, which take the outputs of LUT0 to LUT3. Its eight
//! outputs go to pins, to OUTPUTS and to the interrupt. All that works with the
//! bus clock off.
//!
//! Each input of a LUT has 36 sources, among which the slot of the LUT itself
//! is low, as figure 139 and NXP's `fsl_plu.h` have it. By section 37.5 there
//! are 35, and by table 702 "the remaining LUTs" follow each other.
//!
//! The LUTs have no delay here, as the manual only has "long and widely
//! disparate delays", and so the outputs have no glitches. LUTs can be in a
//! loop, as in a latch. Where the order in which they change matters there,
//! LUT0 is the first. Those that never settle, as in a ring of an odd number of
//! inverters, are unknown.
//!
//! An input is unknown if its pin floats, has its digital input off or is not
//! there, and then so is what depends on it: a LUT that gives the same for
//! either level does not. A use of an unknown output, by a pin, a read of
//! OUTPUTS or the interrupt, is a finding.
//!
//! The flip-flops take what the LUTs were before the edge. The manual has no
//! set-up and hold times. A clock of more than 25 MHz is a finding (LPC55S6x
//! rev 2.5 table 3).
//!
//! The interrupt is requested while an enabled output is high, unless a filter
//! or a latch comes between. The filter takes a level that lasts for a cycle of
//! its clock more than FILTER_MODE has, which are the pulses that by table 706
//! always pass. Shorter ones that may do so do not. Its clock needs
//! PLU_DEGLITCH_CLK_ENA of CLOCK_CTRL, without which it stays as it is.
//! INTR_CLEAR clears the latch at the falling edge after the next rising one of
//! PLU_CLKIN, which are the "up to 1.5 clock cycles" of table 706.
//!
//! Not modelled, and faults: the third clock of the filter, the filter together
//! with the latch, and access to INTR_CLEAR while the bus clock is off.
// TODO: measure on hardware: the delay of a LUT, whether the filter holds a
// request as long as it holds one back, the edges at which INTR_CLEAR takes
// effect, and what it does without LATCH_ENABLE.

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::clocks::Source;
use crate::fifos::check;
use crate::pads::{LineId, Lines, PLU_INPUTS, PLU_OUTPUTS, line_doubt};

const LUTS: usize = 26;
const LUT_INPUTS: usize = 5;
const FLIP_FLOPS: usize = 4;

/// The registers of each LUT's inputs are this far from those of the next.
const LUT_STEP: u32 = 0x20;
const MUXES_END: u32 = LUT_STEP * LUTS as u32;
const TRUTH: u32 = 0x800;
const TRUTH_END: u32 = TRUTH + 4 * LUTS as u32;
const OUTPUTS: u32 = 0x900;
const WAKEINT_CTRL: u32 = 0x904;
const OUTPUT_MUX: u32 = 0xC00;
const OUTPUT_MUX_END: u32 = OUTPUT_MUX + 4 * PLU_OUTPUTS as u32;

/// The value of a multiplexer that selects none of the inputs, of LUTs and of
/// outputs.
const NO_INPUT: u32 = 0x3F;
const NO_OUTPUT: u32 = 0x1F;

/// The registers of each LUT.
macro_rules! luts {
    ($($n:literal)*) => {
        &[$(
            luts!(input $n 0), luts!(input $n 1), luts!(input $n 2), luts!(input $n 3),
            luts!(input $n 4),
            Modelled {
                name: concat!("LUT", $n, "_TRUTH"),
                offset: TRUTH + 4 * $n,
                reset: Some(0),
            },
        )*]
    };
    (input $n:literal $input:literal) => {
        Modelled {
            name: concat!("LUT", $n, "_INP", $input, "_MUX"),
            offset: LUT_STEP * $n + 4 * $input,
            reset: Some(NO_INPUT),
        }
    };
}

/// Those that select the outputs.
macro_rules! outputs {
    ($($n:literal)*) => {
        &[$(Modelled {
            name: concat!("OUTPUT", $n, "_MUX"),
            offset: OUTPUT_MUX + 4 * $n,
            reset: Some(NO_OUTPUT),
        }),*]
    };
}

/// Table 701.
pub(crate) const REGISTERS: [&[Modelled]; 3] = [
    luts!(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25),
    outputs!(0 1 2 3 4 5 6 7),
    &[
        Modelled { name: "OUTPUTS", offset: OUTPUTS, reset: Some(0) },
        Modelled { name: "WAKEINT_CTRL", offset: WAKEINT_CTRL, reset: Some(0) },
    ],
];

/// WAKEINT_CTRL (table 706).
const MASK: u32 = 0xFF;
const FILTER_MODE_AT: u32 = 8;
const FILTER_MODE: u32 = 3 << FILTER_MODE_AT;
const FILTER_CLKSEL_AT: u32 = 10;
const FILTER_CLKSEL: u32 = 3 << FILTER_CLKSEL_AT;
const LATCH_ENABLE: u32 = 1 << 12;
const INTR_CLEAR: u32 = 1 << 13;
const CONTROL_BITS: u32 = 0x3FFF;

/// "PLU clock input. Maximum frequency on PLU clock input is 25 MHz" (table 3
/// of the data sheet).
const SHORTEST_CYCLE: Time = Time::from_ns(40);

const NAME: &str = "the PLU";

/// The sources that a LUT selects from, by the values of its multiplexers.
const FIRST_LUT: usize = PLU_INPUTS;
const FIRST_FLIP_FLOP: usize = FIRST_LUT + LUTS;
const SOURCES: usize = FIRST_FLIP_FLOP + FLIP_FLOPS;

/// Up to 64 signals, each of which is low, high or unknown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Signals {
    /// Those that are high. An unknown one is not.
    high: u64,
    unknown: u64,
}

/// A signal of them: whether it is high, or None if it is unknown.
type Signal = Option<bool>;

/// The signal that is `one` or `other`, and nobody knows which.
fn either(one: Signal, other: Signal) -> Signal {
    one.filter(|_| one == other)
}

fn signal(level: Level) -> Signal {
    match level {
        Level::Low => Some(false),
        Level::High => Some(true),
        _ => None,
    }
}

impl Signals {
    fn get(&self, n: usize) -> Signal {
        (self.unknown >> n & 1 == 0).then_some(self.high >> n & 1 != 0)
    }

    fn set(&mut self, n: usize, signal: Signal) {
        let bit = 1 << n;
        self.high = self.high & !bit | if signal == Some(true) { bit } else { 0 };
        self.unknown = self.unknown & !bit | if signal.is_none() { bit } else { 0 };
    }
}

/// How the LUTs are programmed.
#[derive(Clone)]
struct Network {
    inputs: [[u32; LUT_INPUTS]; LUTS],
    truths: [u32; LUTS],
}

impl Network {
    const RESET: Network = Network { inputs: [[NO_INPUT; LUT_INPUTS]; LUTS], truths: [0; LUTS] };

    /// The output of the LUT `n` by `sources`. Of its truth table each input
    /// leaves half, the last one first.
    fn lut(&self, n: usize, sources: &Signals) -> Signal {
        let (mut high, mut unknown) = (self.truths[n], 0);
        for (input, &source) in self.inputs[n].iter().enumerate().rev() {
            let half = 1 << input;
            // NO_INPUT is a source that nothing sets.
            let signal = match source as usize {
                source if source == FIRST_LUT + n => Some(false),
                source => sources.get(source),
            };
            match signal {
                Some(false) => {}
                Some(true) => (high, unknown) = (high >> half, unknown >> half),
                None => unknown |= unknown >> half | high ^ high >> half,
            }
        }
        (unknown & 1 == 0).then_some(high & 1 != 0)
    }

    /// Have the LUTs in `sources` be what they give for the others there.
    fn settle(&self, sources: &mut Signals) {
        // With no loop, each round gets at least one more LUT right.
        for round in 0.. {
            let before = *sources;
            for n in 0..LUTS {
                let (at, output) = (FIRST_LUT + n, self.lut(n, sources));
                let is_endless = round > LUTS;
                sources.set(at, if is_endless { either(output, before.get(at)) } else { output });
            }
            if *sources == before {
                return;
            }
        }
    }

    /// The first of the primary inputs that some LUT has an unknown output for.
    fn culprit(&self, sources: &Signals) -> Option<usize> {
        let is_one = |input: &usize| {
            let by = |n: &usize| self.inputs[*n].contains(&(*input as u32));
            sources.get(*input).is_none()
                && (0..LUTS).filter(by).any(|n| sources.get(FIRST_LUT + n).is_none())
        };
        (0..PLU_INPUTS).find(is_one)
    }
}

/// How far a write of INTR_CLEAR has come.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Clearing {
    No,
    Asked,
    /// It takes effect at the next falling edge.
    Due,
}

#[derive(Clone)]
struct State {
    network: Network,
    outputs: [u32; PLU_OUTPUTS],
    control: u32,
    /// The inputs, the LUTs and the flip-flops as they are now.
    sources: Signals,
    /// The level of PLU_CLKIN, and when it last rose.
    clock: Signal,
    rose_at: Option<Time>,
    /// The outputs as the pins have them.
    driven: Signals,
    /// The enabled outputs ask for an interrupt, and do so after the filter.
    raw: bool,
    is_filtered: bool,
    /// When the two came to differ, if the filter runs.
    differ_since: Option<Time>,
    is_latched: bool,
    clearing: Clearing,
    /// An unknown output is in use.
    is_doubtful: bool,
}

impl State {
    fn new() -> State {
        State {
            network: Network::RESET,
            outputs: [NO_OUTPUT; PLU_OUTPUTS],
            control: 0,
            sources: Signals::default(),
            clock: None,
            rose_at: None,
            driven: Signals::default(),
            raw: false,
            is_filtered: false,
            differ_since: None,
            is_latched: false,
            clearing: Clearing::No,
            is_doubtful: false,
        }
    }

    /// The output `n`, by `sources`.
    fn output(&self, n: usize, sources: &Signals) -> Signal {
        match self.outputs[n] {
            NO_OUTPUT => Some(false),
            source => sources.get(FIRST_LUT + source as usize),
        }
    }

    /// The outputs that MASK enables, by `sources`, if they are known.
    fn wanted(&self, sources: &Signals) -> Signal {
        let mut enabled = (0..PLU_OUTPUTS).filter(|n| self.control & MASK & 1 << n != 0);
        enabled
            .try_fold(false, |any, n| match self.output(n, sources) {
                // One that is high is enough, whatever the others are.
                Some(true) => Err(Some(true)),
                Some(false) => Ok(any),
                None => Ok(true),
            })
            .map_or_else(|high| high, |has_unknown| (!has_unknown).then_some(false))
    }

    fn is_requesting(&self) -> bool {
        match self.control {
            control if control & LATCH_ENABLE != 0 => self.is_latched,
            control if control & FILTER_MODE != 0 => self.is_filtered,
            _ => self.raw,
        }
    }
}

#[derive(Clone)]
pub(crate) struct Plu {
    irq: u32,
    /// What it reads the pins from, and what it drives for the others.
    inputs: [NetId; PLU_INPUTS],
    clock: NetId,
    outputs: [DriverId; PLU_OUTPUTS],
    state: State,
    requests: Requests,
}

impl Plu {
    /// That with the interrupt `irq`, whose pins have `lines`.
    pub fn new(irq: u32, lines: &Lines) -> Plu {
        Plu {
            irq,
            inputs: std::array::from_fn(|n| lines.line(LineId::plu_input(n)).input.0),
            clock: lines.line(LineId::PLU_CLKIN).input.0,
            outputs: std::array::from_fn(|n| lines.line(LineId::plu_output(n)).out.1),
            state: State::new(),
            requests: Requests::default(),
        }
    }

    /// Take in the clock, which may have risen or fallen by now.
    fn clock_take(&mut self, cx: &mut BusCx) {
        let (now, clock) = (cx.moment(), signal(cx.nets.level(self.clock)));
        let state = &mut self.state;
        let before = std::mem::replace(&mut state.clock, clock);
        if clock == before {
            return;
        }
        if clock == Some(false) && state.clearing == Clearing::Due {
            (state.is_latched, state.clearing) = (false, Clearing::No);
        }
        if before == Some(true) || clock == Some(false) {
            return;
        }
        // What the LUTs were before, also if an input changes at the same time.
        let mut sources = state.sources;
        for (n, &net) in self.inputs.iter().enumerate() {
            sources.set(n, signal(cx.nets.level_before(net, now)));
        }
        state.network.settle(&mut sources);
        // It may not have risen, or have done so before, if a level is unknown.
        let is_edge = before.is_some() && clock.is_some();
        for n in 0..FLIP_FLOPS {
            let (at, next) = (FIRST_FLIP_FLOP + n, sources.get(FIRST_LUT + n));
            let next = if is_edge { next } else { either(next, state.sources.get(at)) };
            state.sources.set(at, next);
        }
        if !is_edge {
            return;
        }
        if state.control & LATCH_ENABLE != 0 {
            state.is_latched |= state.wanted(&sources) == Some(true);
        }
        if state.clearing == Clearing::Asked {
            state.clearing = Clearing::Due;
        }
        let last = state.rose_at.replace(now);
        if last.is_some_and(|last| now - last < SHORTEST_CYCLE) {
            cx.report(Finding::clock_frequency(self.clock, now, NAME));
        }
    }

    /// When the filter takes the level that it has now, if it runs.
    fn filter_due(&self, cx: &BusCx) -> Option<Time> {
        let state = &self.state;
        let cycles = (state.control & FILTER_MODE) >> FILTER_MODE_AT;
        let hz = u128::from(filter_hz(state.control, cx)?);
        // The first edge of its clock that sees the level, and as many more.
        let since = u128::from(state.differ_since?.as_ps());
        let edge = (since * hz).div_ceil(PS) + u128::from(cycles);
        Some(Time::from_ps((edge * PS).div_ceil(hz) as u64))
    }

    /// Have the filter take the level that it had until now, if that lasted.
    fn filter_take(&mut self, cx: &BusCx) {
        if self.filter_due(cx).is_some_and(|due| cx.moment() >= due) {
            self.state.is_filtered = self.state.raw;
            self.state.differ_since = None;
        }
    }

    /// Take in what the pins and the registers are now, and pass the outputs
    /// on.
    fn update(&mut self, cx: &mut BusCx) {
        self.filter_take(cx);
        self.clock_take(cx);
        for (n, &net) in self.inputs.iter().enumerate() {
            self.state.sources.set(n, signal(cx.nets.level(net)));
        }
        let state = &mut self.state;
        state.network.settle(&mut state.sources);
        let mut is_doubtful = false;
        for (n, &driver) in self.outputs.iter().enumerate() {
            let output = state.output(n, &state.sources);
            if output != state.driven.get(n) {
                state.driven.set(n, output);
                let drive = match output {
                    Some(true) => Drive::High,
                    Some(false) => Drive::Low,
                    None => Drive::Unknown,
                };
                cx.pass_on(driver, drive);
            }
            let has_pin = || cx.shared::<Shared>().pads.has_pin(LineId::plu_output(n));
            is_doubtful |= output.is_none() && has_pin();
        }
        let wanted = state.wanted(&state.sources);
        state.raw = wanted == Some(true);
        if state.raw == state.is_filtered || filter_hz(state.control, cx).is_none() {
            state.differ_since = None;
        } else {
            state.differ_since.get_or_insert(cx.moment());
        }
        let wanted = state.is_requesting();
        self.requests.set(cx.cycle, wanted.into());
        is_doubtful |= state.wanted(&state.sources).is_none();
        let was_doubtful = std::mem::replace(&mut state.is_doubtful, is_doubtful);
        if is_doubtful && !was_doubtful {
            self.doubt(cx);
        }
    }

    /// Report why an output is unknown: an input is, the clock is, either was
    /// as a flip-flop took it in, or some LUTs do not settle.
    fn doubt(&self, cx: &mut BusCx) {
        let State { network, sources, clock, .. } = &self.state;
        let (id, net) = match network.culprit(sources) {
            Some(input) => (LineId::plu_input(input), self.inputs[input]),
            None => (LineId::PLU_CLKIN, self.clock),
        };
        let time = cx.moment();
        let is_held = network.culprit(sources).is_none();
        match cx.nets.level(net) {
            _ if is_held && sources.unknown >> FIRST_FLIP_FLOP == 0 => {
                cx.report(Finding::unknown_input(net, time, "a loop of the PLU"));
            }
            _ if is_held && clock.is_some() => {
                cx.report(Finding::unknown_input(net, time, "a flip-flop of the PLU"));
            }
            Level::Floating => cx.report(Finding::floating_input(net, time, NAME)),
            _ => line_doubt(cx, id, NAME),
        }
    }
}

const PS: u128 = 1_000_000_000_000;

/// The frequency of the filter's clock by `control`, if the filter is in use
/// and it runs.
fn filter_hz(control: u32, cx: &BusCx) -> Option<u64> {
    let clocks = &cx.shared::<Shared>().clocks;
    if control & FILTER_MODE == 0 || !clocks.has_filter_clock() {
        return None;
    }
    let source = match control & FILTER_CLKSEL {
        0 => Source::Fro1mUngated,
        _ => Source::Fro12m,
    };
    clocks.rate(source, cx.moment()).ok().map(|rate| rate.hz)
}

/// The LUT and its input whose multiplexer is at `offset`.
fn mux(offset: u32) -> Option<(usize, usize)> {
    let (lut, input) = ((offset / LUT_STEP) as usize, (offset % LUT_STEP / 4) as usize);
    (offset < MUXES_END && input < LUT_INPUTS).then_some((lut, input))
}

impl Block for Plu {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.update(cx);
        let state = &self.state;
        if let Some((lut, input)) = mux(offset) {
            return Ok(state.network.inputs[lut][input]);
        }
        Ok(match offset {
            TRUTH..TRUTH_END => state.network.truths[((offset - TRUTH) / 4) as usize],
            OUTPUTS => {
                if state.driven.unknown != 0 && !state.is_doubtful {
                    self.doubt(cx);
                }
                self.state.driven.high as u32
            }
            WAKEINT_CTRL => {
                state.control | if state.clearing == Clearing::No { 0 } else { INTR_CLEAR }
            }
            OUTPUT_MUX..OUTPUT_MUX_END => state.outputs[((offset - OUTPUT_MUX) / 4) as usize],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.update(cx);
        let state = &mut self.state;
        if let Some((lut, input)) = mux(offset) {
            check(value, NO_INPUT, &[])?;
            if value as usize >= SOURCES && value != NO_INPUT {
                return Err(Refused::Unmodelled("a reserved input of a LUT"));
            }
            state.network.inputs[lut][input] = value;
        } else {
            match offset {
                TRUTH..TRUTH_END => state.network.truths[((offset - TRUTH) / 4) as usize] = value,
                OUTPUTS => {
                    return Err(Refused::Unmodelled("a write of a register that only reads"));
                }
                WAKEINT_CTRL => {
                    let third = value & FILTER_CLKSEL >= 2 << FILTER_CLKSEL_AT;
                    check(value, CONTROL_BITS, &[])?;
                    if third {
                        return Err(Refused::Unmodelled(
                            "a third clock of the PLU's filter (FILTER_CLKSEL)",
                        ));
                    }
                    if value & LATCH_ENABLE != 0 && value & FILTER_MODE != 0 {
                        return Err(Refused::Unmodelled(
                            "the latch of the PLU's interrupt with its filter (LATCH_ENABLE)",
                        ));
                    }
                    state.control = value & !INTR_CLEAR;
                    if value & INTR_CLEAR != 0 {
                        state.clearing = Clearing::Asked;
                    }
                }
                OUTPUT_MUX..OUTPUT_MUX_END => {
                    check(value, NO_OUTPUT, &[])?;
                    if value as usize >= LUTS + FLIP_FLOPS && value != NO_OUTPUT {
                        return Err(Refused::Unmodelled("a reserved source of an output"));
                    }
                    state.outputs[((offset - OUTPUT_MUX) / 4) as usize] = value;
                }
                _ => return Err(Refused::NoModel),
            }
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.state = State::new();
        self.requests = Requests::default();
        for output in self.outputs {
            cx.drive(output, Drive::Low);
        }
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.irq
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.update(cx);
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let nets = self.inputs.iter().chain([&self.clock]);
        let due = self.filter_due(cx).map(|due| WaitFor::Cycle(cx.clock.edge_at_or_after(due)));
        nets.map(|&net| WaitFor::Net(net)).chain(due).collect()
    }
}
