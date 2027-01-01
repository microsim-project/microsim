//! The standard counters and timers, CTIMER0 to CTIMER4: UM11126 rev 2.8
//! chapter 24.
//!
//! A timer works at the edges of its function clock, which CTIMERCLKSELn of
//! SYSCON selects. A write takes effect at the next one. The prescale counter
//! PC goes from 0 to PR, and the timer counter TC is incremented as PC returns
//! to 0, or at the edges of a capture input in counter mode.
//!
//! A match is TC coming to equal a match register, or the register to equal TC.
//! With it the match output changes. At the next clock edge the interrupt flag
//! is set or the timer is stopped, and once TC has been at the value in full it
//! returns to 0 (section 24.7). In figure 97 a stop clears CEN a clock later
//! than the text has it, which the model follows. A stop with a reset leaves
//! TC at 0.
//!
//! An output that PWMC has as a PWM output is EMn of EMR too. It goes low as TC
//! is reset, unless its match register is 0, and is high from its match on.
//!
//! A capture input is what INPUTMUX selects among CT_INP0 to CT_INP16. A timer
//! samples it at each clock edge and compares two samples, so that it does not
//! see a shorter pulse. An input that it uses whose level is not clear, or that
//! has no pin, is a finding. So is starting a timer without a function clock.
//!
//! A match with MR0 or MR1 also triggers a DMA, "regardless" of what MCR and
//! EMR say (section 24.7.2). The trigger stays until the DMA takes it or the
//! program clears the flag in IR.
//!
//! Not modelled, and faults: counter mode with a prescaler, of which section
//! 24.6.11 does not say what it does, and captures of the input that is
//! counted, which "must be programmed as 000".
// TODO: measure on hardware: when a stop clears CEN and whether PC then is 0,
// what TC is after a stop with a reset, how long a write takes to reach a timer
// with a slow clock (the model: the next edge, also for a CRST that is set and
// cleared before it), which TC a capture takes (the model: that before the
// edge), whether a match register written with the value of TC matches, what
// CEN does without a function clock, and whether the timer counts on while its
// bus clock is off (the model: yes).

use std::array::from_fn;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, Signal, WaitFor};
use microsim_core::sim::net::Drive;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Function, RESERVED, TIMERS, is_clocked};
use crate::inputmux::COMP_OUTPUT;
use crate::inputs::{INPUTS, Inputs};
use crate::pads::{CAPTURES, Line, LineId, Lines, MATCHES};
use crate::signals::{Signals, TIMER_MATCHES, Trigger, Wire, is_selected};

const IR: u32 = 0x00;
const TCR: u32 = 0x04;
const TC: u32 = 0x08;
const PR: u32 = 0x0C;
const PC: u32 = 0x10;
const MCR: u32 = 0x14;
const MR0: u32 = 0x18;
const CCR: u32 = 0x28;
const CR0: u32 = 0x2C;
const EMR: u32 = 0x3C;
const CTCR: u32 = 0x70;
const PWMC: u32 = 0x74;
const MSR0: u32 = 0x78;

/// Table 538.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "IR", offset: IR, reset: Some(0) },
    Modelled { name: "TCR", offset: TCR, reset: Some(0) },
    Modelled { name: "TC", offset: TC, reset: Some(0) },
    Modelled { name: "PR", offset: PR, reset: Some(0) },
    Modelled { name: "PC", offset: PC, reset: Some(0) },
    Modelled { name: "MCR", offset: MCR, reset: Some(0) },
    Modelled { name: "MR0", offset: MR0, reset: Some(0) },
    Modelled { name: "MR1", offset: MR0 + 0x4, reset: Some(0) },
    Modelled { name: "MR2", offset: MR0 + 0x8, reset: Some(0) },
    Modelled { name: "MR3", offset: MR0 + 0xC, reset: Some(0) },
    Modelled { name: "CCR", offset: CCR, reset: Some(0) },
    Modelled { name: "CR0", offset: CR0, reset: Some(0) },
    Modelled { name: "CR1", offset: CR0 + 0x4, reset: Some(0) },
    Modelled { name: "CR2", offset: CR0 + 0x8, reset: Some(0) },
    Modelled { name: "CR3", offset: CR0 + 0xC, reset: Some(0) },
    Modelled { name: "EMR", offset: EMR, reset: Some(0) },
    Modelled { name: "CTCR", offset: CTCR, reset: Some(0) },
    Modelled { name: "PWMC", offset: PWMC, reset: Some(0) },
    Modelled { name: "MSR0", offset: MSR0, reset: Some(0) },
    Modelled { name: "MSR1", offset: MSR0 + 0x4, reset: Some(0) },
    Modelled { name: "MSR2", offset: MSR0 + 0x8, reset: Some(0) },
    Modelled { name: "MSR3", offset: MSR0 + 0xC, reset: Some(0) },
];

/// IR (table 539): the flags of the matches, and then of the captures.
const FLAGS: u32 = 0xFF;
const CAPTURED_AT: usize = 4;
/// The match registers that have a trigger.
const TRIGGERS: u32 = 0b11;
/// TCR (table 540).
const CEN: u32 = 1 << 0;
const CRST: u32 = 1 << 1;
/// MCR (table 544): three bits for each match register, and MRnRL.
const MRI: u32 = 1 << 0;
const MRR: u32 = 1 << 1;
const MRS: u32 = 1 << 2;
const RELOAD_AT: usize = 24;
const MCR_BITS: u32 = 0x0F00_0FFF;
const MCR_INTERRUPTS: u32 = 0o1111;
/// CCR (table 546): three bits for each input.
const CAPRE: u32 = 1 << 0;
const CAPFE: u32 = 1 << 1;
const CAPI: u32 = 1 << 2;
const CCR_BITS: u32 = 0xFFF;
const CCR_INTERRUPTS: u32 = 0o4444;
/// EMR (table 548): the outputs, and then two bits for each that say what a
/// match does to it.
const OUTPUTS: u32 = 0xF;
const CONTROL_AT: usize = 4;
const EMR_BITS: u32 = 0xFFF;
const EMR_CONTROLS: u32 = EMR_BITS & !OUTPUTS;
/// CTCR (table 549).
const CTMODE: u32 = 3;
const ON_RISE: u32 = 1 << 0;
const ON_FALL: u32 = 1 << 1;
const CINSEL_AT: u32 = 2;
const ENCC: u32 = 1 << 4;
const SELCC_AT: u32 = 5;
const CTCR_BITS: u32 = 0xFF;

/// The number of the [`Signal`] that a DMA took the trigger of the match
/// register in its data.
pub(crate) const TRIGGER_HANDLED: u32 = 0;

const NAMES: [&str; TIMERS] = ["CTIMER0", "CTIMER1", "CTIMER2", "CTIMER3", "CTIMER4"];

pub(crate) struct Ctimer {
    number: usize,
    /// Its interrupt.
    irq: u32,
    outputs: [Line; MATCHES],
    /// The nets of its triggers.
    triggers: [Wire; TIMER_MATCHES],
    state: State,
    /// The outputs as the lines carry them.
    driven: Option<u32>,
    /// The triggers as the nets have them.
    triggering: u32,
    inputs: Inputs,
}

/// The registers, and what the edges of the clock change.
#[derive(Clone, Copy, Default)]
struct State {
    /// The cycle of the last clock edge that is in the rest.
    cycle: u64,
    flags: u32,
    /// The match registers whose trigger is set, one bit each.
    triggers: u32,
    /// CEN and CRST.
    control: u32,
    count: u32,
    prescale: u32,
    prescale_count: u32,
    match_control: u32,
    matches: [u32; MATCHES],
    shadows: [u32; MATCHES],
    capture_control: u32,
    captures: [u32; INPUTS],
    /// The outputs in EMR, and its controls.
    outputs: u32,
    output_control: u32,
    count_control: u32,
    pwm: u32,
    /// CRST was set, and no clock edge has come yet.
    reset_due: bool,
    /// The match registers that TC equalled at the last edge, one bit each.
    equal: u32,
    /// Those of them that it had just come to.
    matched: u32,
    /// The inputs that are high, one bit each, and that were at the last edge.
    inputs: u32,
    sampled: u32,
}

/// The bits of the numbers below 4 that `is_set` is true for.
fn bits(is_set: impl Fn(usize) -> bool) -> u32 {
    (0..4).map(|n| u32::from(is_set(n)) << n).sum()
}

impl State {
    fn new(cycle: u64) -> State {
        State { cycle, equal: bits(|_| true), ..State::default() }
    }

    /// The bits of the match register `channel` in MCR.
    fn match_control(&self, channel: usize) -> u32 {
        self.match_control >> (3 * channel)
    }

    /// The bits of `input` in CCR.
    fn capture_control(&self, input: usize) -> u32 {
        self.capture_control >> (3 * input)
    }

    /// The input whose edges are counted, in counter mode.
    fn counted(&self) -> Option<usize> {
        let input = self.count_control >> CINSEL_AT & 3;
        (self.count_control & CTMODE != 0).then_some(input as usize)
    }

    /// The input that clears the timer, if one does, and whether by falling.
    fn clearing(&self) -> Option<(usize, bool)> {
        let select = self.count_control >> SELCC_AT;
        let input = select as usize >> 1;
        (self.count_control & ENCC != 0).then_some((input, select & 1 != 0))
    }

    /// Whether the timer looks at `input`.
    fn uses(&self, input: usize) -> bool {
        self.capture_control(input) & (CAPRE | CAPFE) != 0
            || self.counted() == Some(input)
            || self.clearing().is_some_and(|(clearing, _)| clearing == input)
    }

    /// The match registers that TC equals.
    fn equal_now(&self) -> u32 {
        bits(|channel| self.matches[channel] == self.count)
    }

    /// Whether PC is incremented at each clock edge.
    fn runs(&self) -> bool {
        self.control & (CEN | CRST) == CEN && self.counted().is_none()
    }

    /// Whether TC returns to 0 instead of being incremented.
    fn returns(&self) -> bool {
        (0..MATCHES).any(|channel| {
            self.match_control(channel) & MRR != 0 && self.matches[channel] == self.count
        })
    }

    /// How many clock edges from now there is one that does more than count, if
    /// nothing changes before.
    fn edges_to_event(&self) -> Option<u64> {
        let changes = self.equal_now() != self.equal || self.inputs != self.sampled;
        if self.reset_due || self.matched != 0 || changes {
            return Some(1);
        }
        if !self.runs() {
            return None;
        }
        let first = u64::from(self.prescale.wrapping_sub(self.prescale_count)) + 1;
        if self.returns() {
            return Some(first);
        }
        // One that TC equals now comes after all other values.
        let distance = |matching: u32| match matching.wrapping_sub(self.count) {
            0 => 1 << 32,
            distance => u64::from(distance),
        };
        let counts = self.matches.into_iter().map(distance).min().unwrap_or(1 << 32);
        Some(first.saturating_add((counts - 1).saturating_mul(u64::from(self.prescale) + 1)))
    }

    /// Take in `edges` clock edges that only count.
    fn count_on(&mut self, edges: u64) {
        self.cycle += edges;
        if edges == 0 || !self.runs() {
            return;
        }
        let first = u64::from(self.prescale.wrapping_sub(self.prescale_count)) + 1;
        let Some(more) = edges.checked_sub(first) else {
            self.prescale_count = self.prescale_count.wrapping_add(edges as u32);
            return;
        };
        let period = u64::from(self.prescale) + 1;
        self.prescale_count = (more % period) as u32;
        self.count = self.count.wrapping_add((1 + more / period) as u32);
        self.equal = self.equal_now();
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

    /// Take in the next clock edge.
    fn edge(&mut self) {
        self.cycle += 1;
        let changed = self.inputs ^ self.sampled;
        let (rises, falls) = (changed & self.inputs, changed & !self.inputs);
        self.sampled = self.inputs;
        let is_edge = |input: usize, on_rise: bool, on_fall: bool| {
            on_rise && rises >> input & 1 != 0 || on_fall && falls >> input & 1 != 0
        };
        for input in 0..INPUTS {
            let control = self.capture_control(input);
            if is_edge(input, control & CAPRE != 0, control & CAPFE != 0) {
                self.captures[input] = self.count;
                if control & CAPI != 0 {
                    self.flags |= 1 << (CAPTURED_AT + input);
                }
            }
        }
        let mut resets = std::mem::take(&mut self.reset_due);
        let matched = std::mem::take(&mut self.matched);
        self.triggers |= matched & TRIGGERS;
        for channel in (0..MATCHES).filter(|channel| matched >> channel & 1 != 0) {
            let control = self.match_control(channel);
            if control & MRI != 0 {
                self.flags |= 1 << channel;
            }
            if control & MRS != 0 {
                self.control &= !CEN;
                resets |= control & MRR != 0;
            }
        }
        if let Some((input, by_falling)) = self.clearing() {
            resets |= is_edge(input, !by_falling, by_falling);
        }
        if resets {
            self.clear();
        } else if self.control & (CEN | CRST) == CEN {
            let mode = self.count_control;
            let counts = match self.counted() {
                Some(input) => is_edge(input, mode & ON_RISE != 0, mode & ON_FALL != 0),
                None if self.prescale_count == self.prescale => {
                    self.prescale_count = 0;
                    true
                }
                None => {
                    self.prescale_count = self.prescale_count.wrapping_add(1);
                    false
                }
            };
            match counts {
                true if self.returns() => self.clear(),
                true => self.count = self.count.wrapping_add(1),
                false => {}
            }
        }
        let equal = self.equal_now();
        let matched = equal & !std::mem::replace(&mut self.equal, equal);
        if self.control & CEN != 0 {
            self.matched = matched;
            self.outputs_match(matched);
        }
    }

    /// Reset TC and PC.
    fn clear(&mut self) {
        (self.count, self.prescale_count) = (0, 0);
        for channel in 0..MATCHES {
            if self.match_control >> (RELOAD_AT + channel) & 1 != 0 {
                self.matches[channel] = self.shadows[channel];
            }
        }
        let ends = bits(|channel| self.matches[channel] != 0);
        self.outputs &= !(self.pwm & ends);
    }

    /// Change the outputs of the match registers `matched`.
    fn outputs_match(&mut self, matched: u32) {
        for channel in (0..MATCHES).filter(|channel| matched >> channel & 1 != 0) {
            let output = 1 << channel;
            match self.output_control >> (CONTROL_AT + 2 * channel) & 3 {
                _ if self.pwm & output != 0 => self.outputs |= output,
                0 => {}
                1 => self.outputs &= !output,
                2 => self.outputs |= output,
                _ => self.outputs ^= output,
            }
        }
    }

    /// Whether a clock edge can change what others see.
    fn is_visible(&self) -> bool {
        self.match_control & MCR_INTERRUPTS != 0
            || self.capture_control & CCR_INTERRUPTS != 0
            || self.output_control != 0
            || self.pwm != 0
    }

    fn read(&self, offset: u32) -> Result<u32, Refused> {
        let banks = [(MR0, &self.matches), (CR0, &self.captures), (MSR0, &self.shadows)];
        for (first, registers) in banks {
            if let Some(n) = word(offset, first) {
                return Ok(registers[n]);
            }
        }
        Ok(match offset {
            IR => self.flags,
            TCR => self.control,
            TC => self.count,
            PR => self.prescale,
            PC => self.prescale_count,
            MCR => self.match_control,
            CCR => self.capture_control,
            EMR => self.outputs | self.output_control,
            CTCR => self.count_control,
            PWMC => self.pwm,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let defined = match offset {
            IR => FLAGS,
            TCR => CEN | CRST,
            MCR => MCR_BITS,
            CCR => CCR_BITS,
            EMR => EMR_BITS,
            CTCR => CTCR_BITS,
            PWMC => OUTPUTS,
            _ => !0,
        };
        if value & !defined != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        for (first, registers) in [(MR0, &mut self.matches), (MSR0, &mut self.shadows)] {
            if let Some(n) = word(offset, first) {
                registers[n] = value;
                return Ok(());
            }
        }
        match offset {
            IR => {
                self.flags &= !value;
                self.triggers &= !value;
            }
            TCR => {
                self.reset_due |= value & !self.control & CRST != 0;
                self.control = value;
            }
            TC => self.count = value,
            PR => self.prescale = value,
            PC => self.prescale_count = value,
            MCR => self.match_control = value,
            CCR => self.capture_control = value,
            EMR => (self.outputs, self.output_control) = (value & OUTPUTS, value & EMR_CONTROLS),
            CTCR => self.count_control = value,
            PWMC => self.pwm = value,
            _ if word(offset, CR0).is_some() => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        if let Some(input) = self.counted() {
            if self.prescale != 0 {
                return Err(Refused::Unmodelled("the counter mode of a CTIMER with a prescaler"));
            }
            if self.capture_control(input) & (CAPRE | CAPFE | CAPI) != 0 {
                return Err(Refused::Unmodelled("captures of the input that a CTIMER counts"));
            }
        }
        Ok(())
    }
}

/// Which of the four registers from `first` on is at `offset`.
fn word(offset: u32, first: u32) -> Option<usize> {
    offset.checked_sub(first).map(|from| from as usize / 4).filter(|&n| n < 4)
}

impl Ctimer {
    /// The CTIMER `number`, which drives its outputs among `lines` and its
    /// triggers among `signals`, and requests the interrupt `irq`.
    pub fn new(number: usize, irq: u32, lines: &Lines, signals: &Signals) -> Ctimer {
        Ctimer {
            number,
            irq,
            outputs: from_fn(|channel| lines.line(LineId::matching(number, channel))),
            triggers: from_fn(|channel| signals.trigger(Trigger::Match(number, channel))),
            state: State::new(0),
            driven: None,
            triggering: 0,
            inputs: Inputs::default(),
        }
    }

    /// The triggers that a DMA has a channel for, one bit each.
    fn triggers_used(&self, cx: &BusCx) -> u32 {
        bits(|channel| {
            channel < TIMER_MATCHES && is_selected(Trigger::Match(self.number, channel), cx)
        })
    }

    fn triggers_drive(&mut self, cx: &mut BusCx) {
        let triggers = match self.state.triggers {
            0 => 0,
            triggers => triggers & self.triggers_used(cx),
        };
        let changed = triggers ^ std::mem::replace(&mut self.triggering, triggers);
        for (channel, wire) in self.triggers.iter().enumerate() {
            if changed >> channel & 1 != 0 {
                wire.drive(triggers >> channel & 1 != 0, cx);
            }
        }
    }

    fn name(&self) -> &'static str {
        NAMES[self.number]
    }

    /// The lines that INPUTMUX selects as the inputs, of those that are one.
    fn lines(&self, cx: &BusCx) -> [Option<LineId>; INPUTS] {
        cx.shared::<Shared>().captures[self.number].map(captured)
    }

    /// Take in the levels of the inputs that are used. One that was not used
    /// before has no edge.
    fn inputs_take(&mut self, cx: &mut BusCx) {
        let used = bits(|input| self.state.uses(input));
        let new = self.inputs.take(used, self.lines(cx), self.name(), cx);
        self.state.inputs = self.inputs.high;
        self.state.sampled = self.state.sampled & !new | self.state.inputs & new;
    }

    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let outputs = self.state.outputs;
        let before = self.driven.replace(outputs);
        for (channel, line) in self.outputs.iter().enumerate() {
            let is_high = |outputs: u32| outputs >> channel & 1 != 0;
            if before.map(is_high) != Some(is_high(outputs)) {
                cx.drive(line.out.1, if is_high(outputs) { Drive::High } else { Drive::Low });
            }
        }
    }
}

/// The line that a value of a TIMERnCAPTSELm register selects (table 373), if
/// it is one of a pin or of the comparator.
fn captured(select: u32) -> Option<LineId> {
    match select {
        COMP_OUTPUT => Some(LineId::COMPARATOR),
        _ => (select < CAPTURES as u32).then(|| LineId::capture(select as usize)),
    }
}

impl Block for Ctimer {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.state.advance(cx.cycle);
        self.state.read(offset)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.state.advance(cx.cycle);
        self.state.write(offset, value)?;
        if offset == TCR && value & CEN != 0 && !is_clocked(Function::Ctimer(self.number), cx) {
            cx.report(Finding::clock_stopped(cx.time(), self.name()));
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        (self.state, self.inputs) = (State::new(cx.cycle), Inputs::default());
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), Refused> {
        if signal.number != TRIGGER_HANDLED {
            return Err(Refused::Unmodelled("a signal that a CTIMER does not know"));
        }
        self.state.advance(cx.cycle);
        self.state.triggers &= !(1 << signal.data[0]);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.state.advance(cx.cycle);
        self.inputs_take(cx);
        self.outputs_drive(cx);
        self.triggers_drive(cx);
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let triggers = || self.triggers_used(cx) & !self.state.triggers != 0;
        let event = self.state.edges_to_event().filter(|_| self.state.is_visible() || triggers());
        let event = event.map(|edges| WaitFor::Cycle(self.state.cycle.saturating_add(edges)));
        self.inputs.waits(self.lines(cx), cx).into_iter().chain(event).collect()
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.state.flags != 0) << self.irq
    }
}
