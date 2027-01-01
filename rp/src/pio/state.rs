//! What a PIO block simulates, and how the blocks of a chip that are linked
//! execute together.
//!
//! A [`State`] has the state machines of a block and what they work on.
//! [`advance`] executes their cycles up to an edge, and [`next_change`] says
//! when they next do something that is seen outside of them.

use super::clkdiv::Divider;
use super::sm::{DEPTH, Env, INSTRUCTIONS, Pins, StateMachine};

/// How many cycles of a state machine depend on levels sampled before
/// they began: the synchroniser's two and the register stage's one.
const SETTLE: u64 = 3;

/// How far [`next_change`] looks ahead for a change of the pins, in cycles in
/// which a state machine executes, before it looks again.
const LOOKAHEAD: u64 = 4096;

/// A write that the state machines see from the cycle `from` on.
#[derive(Clone, Copy)]
struct Late {
    from: u64,
    write: LateWrite,
}

/// What of a write the state machines see a cycle later than others.
#[derive(Clone, Copy)]
pub(super) enum LateWrite {
    /// CTRL: SM_ENABLE, and the state machines that SM_RESTART restarts.
    Ctrl { enabled: u8, restarted: u8 },
    /// SMx_CLKDIV of the state machine `index`.
    Clkdiv { index: usize, value: u32 },
}

/// The state machines of a block, its registers and its instruction memory.
#[derive(Clone)]
pub(super) struct State {
    /// The name the block's findings give.
    pub name: &'static str,
    pub instructions: [u16; INSTRUCTIONS],
    pub sms: [StateMachine; 4],
    /// SM_ENABLE of CTRL, as the state machines see it.
    enabled: u8,
    /// A write of CTRL or SMx_CLKDIV that the state machines do not see yet.
    late: Option<Late>,
    /// The IRQ flags.
    pub irq: u8,
    /// INPUT_SYNC_BYPASS.
    pub bypass: u32,
    /// The output levels and output enables of the GPIOs, as DBG_PADOUT and
    /// DBG_PADOE read.
    pub out: u32,
    pub oe: u32,
    pub fdebug: u32,
    /// The clock dividers of the state machines.
    pub dividers: [Divider; 4],
    /// IRQ0_INTE and IRQ1_INTE.
    pub inte: [u32; 2],
    /// IRQ0_INTF and IRQ1_INTF.
    pub intf: [u32; 2],
    /// The next cycle the state machines execute.
    pub cycle: u64,
    /// What a state machine met that has no model. The block has stopped.
    pub failed: Option<&'static str>,
}

/// What is seen of a block from outside: its pins, its interrupt lines and the
/// words of its DREQs.
type Seen = (u32, u32, u8, [usize; 8]);

impl State {
    /// The block called `name` after a reset at `cycle`.
    pub fn new(name: &'static str, cycle: u64) -> State {
        State {
            name,
            instructions: [0; INSTRUCTIONS],
            sms: [0, 1, 2, 3].map(StateMachine::new),
            enabled: 0,
            late: None,
            irq: 0,
            bypass: 0,
            out: 0,
            oe: 0,
            fdebug: 0,
            dividers: [Divider::restarted(cycle); 4],
            inte: [0; 2],
            intf: [0; 2],
            cycle,
            failed: None,
        }
    }

    /// The state machines that may do something: those enabled, those with an
    /// instruction written to SMx_INSTR, and those that OUT_STICKY has write
    /// the pins. None once one failed.
    fn active(&self) -> u8 {
        if self.failed.is_some() {
            return 0;
        }
        let sms = self.sms.iter().enumerate();
        let forced = sms.filter(|(_, sm)| sm.forced.is_some() || sm.is_sticky());
        forced.fold(self.enabled, |active, (index, _)| active | 1 << index)
    }

    /// The late write, if the block has not failed.
    fn late(&self) -> Option<Late> {
        self.late.filter(|_| self.failed.is_none())
    }

    /// The first cycle from `cycle` on in which a state machine executes, as
    /// its clock divider pulses or it has an instruction written to SMx_INSTR,
    /// or in which they see a late write.
    fn next_cycle(&mut self, cycle: u64) -> Option<u64> {
        let active = self.active();
        let late = self.late().map(|late| late.from.max(cycle));
        let pulses = (0..4).filter(|index| active >> index & 1 != 0);
        let next = |index: usize| match self.sms[index].forced {
            Some(_) => cycle,
            None => self.dividers[index].next(cycle, self.sms[index].clkdiv),
        };
        pulses.map(next).chain(late).min()
    }

    /// Have the state machines see a late write if they do by `cycle`, and say
    /// whether there was one.
    fn late_take(&mut self, cycle: u64) -> bool {
        let Some(Late { from, write }) = self.late.take_if(|late| late.from <= cycle) else {
            return false;
        };
        match write {
            LateWrite::Ctrl { enabled, restarted } => {
                self.enabled = enabled;
                for (index, sm) in self.sms.iter_mut().enumerate() {
                    if restarted >> index & 1 != 0 {
                        sm.restart();
                    }
                }
            }
            LateWrite::Clkdiv { index, value } => {
                // The divider runs on from where it is, with the new divisor
                // from its next pulse.
                let sm = &mut self.sms[index];
                self.dividers[index].next(from, sm.clkdiv);
                sm.clkdiv = value;
            }
        }
        true
    }

    /// Have the state machines see `write` from the cycle after `cycle`. One
    /// that they do not see yet, written in the same cycle, is seen at once.
    pub fn late_write(&mut self, write: LateWrite, cycle: u64) {
        self.late_take(u64::MAX);
        self.late = Some(Late { from: cycle + 1, write });
    }

    /// SM_ENABLE as CTRL reads, as it was last written.
    pub fn enabled(&self) -> u8 {
        match self.late {
            Some(Late { write: LateWrite::Ctrl { enabled, .. }, .. }) => enabled,
            _ => self.enabled,
        }
    }

    /// SMx_CLKDIV of the state machine `index` as it reads, as it was last
    /// written.
    pub fn clkdiv(&self, index: usize) -> u32 {
        match self.late {
            Some(Late { write: LateWrite::Clkdiv { index: of, value }, .. }) if of == index => {
                value
            }
            _ => self.sms[index].clkdiv,
        }
    }

    /// Execute `cycle`, and say what came of it.
    ///
    /// "For each GPIO, PIO collates the writes from all four state
    /// machines, and applies the write from the highest-numbered state
    /// machine", and "If no state machine asserts a write to a GPIO's level
    /// or direction, the value does not change" (section 3.5.6.1).
    ///
    /// Only the state machines whose clock divider pulses in the cycle
    /// execute: "The state machine is completely idle on cycles where clock
    /// enable is low" (section 3.5.5). But an instruction written to SMx_INSTR
    /// executes "immediately, ignoring the state machine clock divider"
    /// (section 3.5.7), as measured on an RP2040 B1 too.
    fn step(&mut self, cycle: u64, pins: &mut dyn Pins) -> Stepped {
        let before = (self.sms, self.out, self.oe, self.fdebug);
        let mut done = Stepped::default();
        let mut env = Env {
            by: self.name,
            instructions: &self.instructions,
            irq: self.irq,
            bypass: self.bypass,
            cycle,
            pins,
        };
        for (index, sm) in self.sms.iter_mut().enumerate() {
            let pulse = self.dividers[index].pulses(cycle, sm.clkdiv);
            if !pulse && sm.forced.is_none() {
                continue;
            }
            done.executed |= 1 << index;
            match sm.step(self.enabled >> index & 1 != 0, pulse, &mut env) {
                Ok(fx) => {
                    if let Some((mask, levels)) = fx.out {
                        self.out = self.out & !mask | levels;
                    }
                    if let Some((mask, enables)) = fx.oe {
                        self.oe = self.oe & !mask | enables;
                    }
                    (done.set, done.clear) = (done.set | fx.irq_set, done.clear | fx.irq_clear);
                    self.fdebug |= fx.fdebug;
                }
                Err(what) => {
                    self.failed = Some(what);
                    break;
                }
            }
        }
        done.changed = before != (self.sms, self.out, self.oe, self.fdebug);
        done
    }

    /// INTR: the IRQ flags 0 to 3, TX FIFOs not full and RX FIFOs not
    /// empty (table 408).
    pub fn intr(&self) -> u32 {
        let fstat = self.fstat();
        u32::from(self.irq & 0xF) << 8 | (!fstat >> 16 & 0xF) << 4 | (!fstat >> 8 & 0xF)
    }

    /// IRQ0_INTS or IRQ1_INTS: "Interrupt status after masking & forcing"
    /// (tables 411 and 414).
    pub fn ints(&self, line: usize) -> u32 {
        self.intr() & self.inte[line] | self.intf[line]
    }

    /// The block's interrupts IRQ_0 and IRQ_1, a bit each, which are requested
    /// while their INTS is not 0.
    pub fn lines(&self) -> u8 {
        if self.inte == [0; 2] && self.intf == [0; 2] {
            return 0;
        }
        u8::from(self.ints(0) != 0) | u8::from(self.ints(1) != 0) << 1
    }

    /// What the DREQs carry: the words each TX FIFO has room for, and
    /// then those each RX FIFO holds.
    pub fn words(&self) -> [usize; 8] {
        std::array::from_fn(|index| {
            let sm = &self.sms[index % 4];
            match index {
                0..4 => sm.depths().0 - sm.tx.len(),
                _ => sm.rx.len(),
            }
        })
    }

    /// FSTAT: a FIFO of no depth, the other of a joined pair, is "both
    /// full and empty" (table 392).
    pub fn fstat(&self) -> u32 {
        self.sms.iter().enumerate().fold(0, |fstat, (index, sm)| {
            let (tx, rx) = sm.depths();
            let flags = u32::from(sm.tx.len() == 0) << 24
                | u32::from(sm.tx.len() == tx) << 16
                | u32::from(sm.rx.len() == 0) << 8
                | u32::from(sm.rx.len() == rx);
            fstat | flags << index
        })
    }

    pub fn flevel(&self) -> u32 {
        self.sms.iter().enumerate().fold(0, |flevel, (index, sm)| {
            flevel | ((sm.rx.len() as u32) << 4 | sm.tx.len() as u32) << (8 * index)
        })
    }

    fn seen(&self) -> Seen {
        (self.out, self.oe, self.lines(), self.words())
    }
}

/// The words the DREQs carry after reset, with every FIFO empty: those
/// the TX FIFOs have room for, then those the RX FIFOs hold.
pub(crate) const RESET_WORDS: [usize; 8] = [DEPTH, DEPTH, DEPTH, DEPTH, 0, 0, 0, 0];

/// What came of a cycle of a block.
#[derive(Default)]
struct Stepped {
    /// It changed something, the IRQ flags aside.
    changed: bool,
    /// The state machines that executed.
    executed: u8,
    /// The IRQ flags that they set and cleared.
    set: u8,
    clear: u8,
}

/// The state machines of each block that are known to have nothing to do. One
/// whose cycle changes nothing, once the levels sampled before the first have
/// passed the synchronisers, would change nothing again until something else
/// changes: a register access, a change of a pin it reads, or what another
/// state machine does.
struct Quiet<const N: usize> {
    /// The first of the cycles.
    start: u64,
    sms: [u8; N],
}

impl<const N: usize> Quiet<N> {
    fn new(start: u64) -> Self {
        Quiet { start, sms: [0; N] }
    }

    /// Whether the block `index` may have something to do.
    fn is_busy(&self, index: usize, state: &State) -> bool {
        state.active() & !self.sms[index] != 0 || state.late().is_some()
    }

    /// The first cycle from `cycle` on in which a block may have something to
    /// do, if any has.
    fn next_cycle(&self, states: &mut [&mut State; N], cycle: u64) -> Option<u64> {
        let states = states.iter_mut().enumerate();
        states
            .filter_map(|(index, state)| {
                self.is_busy(index, state).then(|| state.next_cycle(cycle)).flatten()
            })
            .min()
    }

    /// Execute `cycle` in the blocks that may have something to do, and say
    /// which of them it changed, a bit each.
    ///
    /// "When a flag is both set and cleared on the same cycle, the set takes
    /// precedence and the clear is ignored" (section 3.2.7).
    fn step(&mut self, states: &mut [&mut State; N], cycle: u64, pins: &mut dyn Pins) -> u32 {
        let mut changes = 0;
        for (index, state) in states.iter_mut().enumerate() {
            if state.late().is_some() && state.late_take(cycle) {
                self.sms[index] = 0;
            }
            if !self.is_busy(index, state) {
                continue;
            }
            let done = state.step(cycle, pins);
            let irq = state.irq & !done.clear | done.set;
            let changed = done.changed || irq != state.irq;
            state.irq = irq;
            if changed || state.failed.is_some() {
                changes |= 1 << index;
                self.sms[index] = 0;
            } else if cycle >= self.start + SETTLE {
                self.sms[index] |= done.executed;
            }
        }
        changes
    }
}

/// The next cycle that the blocks execute. One that was reset is behind, and
/// has nothing to catch up on.
fn cycle_of<const N: usize>(states: &[&mut State; N]) -> u64 {
    states.iter().map(|state| state.cycle).max().unwrap_or(0)
}

/// Execute the cycles up to `until`, reading the pins from `pins`.
///
/// Only the cycles in which a state machine's clock divider pulses
/// are executed: in the others nothing happens. Once every state machine is
/// [`Quiet`], the cycles up to `until` are skipped.
pub(super) fn advance<const N: usize>(
    states: &mut [&mut State; N],
    until: u64,
    pins: &mut dyn Pins,
) {
    let mut cycle = cycle_of(states);
    let mut quiet = Quiet::new(cycle);
    while let Some(next) = quiet.next_cycle(states, cycle).filter(|&next| next < until) {
        quiet.step(states, next, pins);
        cycle = next + 1;
    }
    for state in states {
        state.cycle = cycle.max(until);
    }
}

/// The edge at which a block next changes its pins, its interrupts or its
/// DREQs, if nothing else happens first. See [`advance`].
pub(super) fn next_change<const N: usize>(states: [&State; N], pins: &mut dyn Pins) -> Option<u64> {
    if states.iter().all(|state| state.active() == 0 && state.late().is_none()) {
        return None;
    }
    let now = states.map(State::seen);
    let mut ahead = states.map(State::clone);
    let states = &mut ahead.each_mut();
    let mut cycle = cycle_of(states);
    let mut quiet = Quiet::new(cycle);
    for _ in 0..LOOKAHEAD {
        let next = quiet.next_cycle(states, cycle)?;
        let changes = quiet.step(states, next, pins);
        cycle = next + 1;
        let is_seen = |(index, state): (usize, &&mut State)| {
            // A failure, at the edge after it, for the block to meet it.
            changes >> index & 1 != 0 && (state.failed.is_some() || state.seen() != now[index])
        };
        if states.iter().enumerate().any(is_seen) {
            break;
        }
    }
    Some(cycle)
}
