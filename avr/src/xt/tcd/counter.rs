//! The counter of the TCD with its waveforms, its inputs and its delay, all on
//! CLK_TCD_SYNC. DS40002204A sections 22.3.3.2 to 22.3.3.5.
//!
//! It is told how many ticks of that clock pass, and says after how many it
//! next does something that others can tell.

use microsim_core::PeripheralFault;

/// The places of the compare values.
pub const ASET: usize = 0;
pub const ACLR: usize = 1;
pub const BSET: usize = 2;
pub const BCLR: usize = 3;

/// The largest value of the counter, which has 12 bits.
pub const MAX: u16 = 0xFFF;

/// The equal samples that change the output of the digital filter. Section
/// 22.3.3.4.2.
const FILTER_SAMPLES: u8 = 4;

/// The ticks from the one that samples an input to the one with its effect:
/// "two/three clock cycles" from the event to the output (section 22.3.3.4).
const STAGES: usize = 3;

/// How often an input may change the flow at one tick.
const ROUNDS: usize = 6;

/// The waveform generation modes. Section 22.5.2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    OneRamp,
    TwoRamp,
    FourRamp,
    DualSlope,
}

/// The states of a TCD cycle. Section 22.3.3.2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    #[default]
    DeadA,
    OnA,
    DeadB,
    OnB,
}

impl Phase {
    /// The dead time of the output `output`.
    fn dead(output: usize) -> Phase {
        if output == 0 { Phase::DeadA } else { Phase::DeadB }
    }

    /// The output that it is about, WOA or WOB.
    fn output(self) -> usize {
        usize::from(matches!(self, Phase::DeadB | Phase::OnB))
    }

    fn is_on(self) -> bool {
        matches!(self, Phase::OnA | Phase::OnB)
    }
}

/// What the input events do, as INPUTCTRLx numbers them. Section 22.5.11.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Action {
    #[default]
    None,
    JumpWait,
    ExecuteWait,
    ExecuteFault,
    Frequency,
    ExecuteDeadTime,
    Wait,
    WaitSoftware,
    EdgeTrigger,
    EdgeTriggerFrequency,
    LevelTriggerFrequency,
}

impl Action {
    /// What the value `mode` of INPUTMODE selects, unless it is reserved.
    pub fn of(mode: u8) -> Option<Action> {
        Some(match mode {
            0 => Action::None,
            1 => Action::JumpWait,
            2 => Action::ExecuteWait,
            3 => Action::ExecuteFault,
            4 => Action::Frequency,
            5 => Action::ExecuteDeadTime,
            6 => Action::Wait,
            7 => Action::WaitSoftware,
            8 => Action::EdgeTrigger,
            9 => Action::EdgeTriggerFrequency,
            10 => Action::LevelTriggerFrequency,
            _ => return None,
        })
    }

    /// Whether it works in `mode`. Table 22-5.
    pub fn is_valid(self, mode: Mode) -> bool {
        match self {
            Action::None | Action::Frequency | Action::WaitSoftware => true,
            Action::JumpWait
            | Action::EdgeTrigger
            | Action::EdgeTriggerFrequency
            | Action::LevelTriggerFrequency => mode != Mode::DualSlope,
            Action::ExecuteWait | Action::ExecuteFault | Action::ExecuteDeadTime | Action::Wait => {
                matches!(mode, Mode::TwoRamp | Mode::FourRamp)
            }
        }
    }

    /// Whether it needs to know in which state the TCD cycle is.
    pub fn uses_phase(self) -> bool {
        matches!(self, Action::JumpWait | Action::EdgeTrigger)
    }
}

/// The states whose compare value a dither cycle has one count longer. Section
/// 22.5.16.
const DITHERED: [[bool; 4]; 4] = [
    [false, false, false, true],
    [false, true, false, true],
    [false, false, true, false],
    [true, false, true, false],
];

/// What the double-buffered registers hold. Table 22-2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Values {
    /// CMPASET, CMPACLR, CMPBSET and CMPBCLR.
    pub compares: [u16; 4],
    /// Which states DITHERSEL selects.
    pub dither_select: u8,
    pub dither: u8,
    /// What DLYSEL has the delay do.
    pub delay: Delay,
    /// The compare value whose match DLYTRIG has start the delay.
    pub delay_trigger: usize,
    /// How long the delay is, in ticks.
    pub delay_ticks: u32,
}

/// What the delay is for. Section 22.5.14.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Delay {
    #[default]
    Off,
    Blanking,
    Event,
}

/// How an input takes its event in. Section 22.5.6.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Setup {
    pub action: Action,
    pub is_filtered: bool,
    pub is_asynchronous: bool,
}

/// What the static registers have it do.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    pub mode: Mode,
    /// What the counter's prescaler divides CLK_TCD_SYNC by.
    pub division: u32,
    pub inputs: [Setup; 2],
}

/// What the counter waits for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Pause {
    #[default]
    None,
    /// That the inputs are not active, one bit each. Then `phase` begins.
    Inputs(u8),
    /// The command RESTART.
    Restart,
}

/// What an input has the counter do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Flow {
    Jump(Phase),
    /// Begin that state once the input is not active.
    Wait(Phase),
    Stop,
}

/// An input, on its way from the event to its effect.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Input {
    /// The event is active.
    is_asserted: bool,
    /// The digital filter's output, and how many samples differed from it.
    filtered: bool,
    samples: u8,
    stages: [bool; STAGES],
}

impl Input {
    /// Whether it is active for the counter.
    fn is_active(&self) -> bool {
        self.stages[STAGES - 1]
    }
}

/// What a tick did that others can tell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Outcome {
    /// A TCD cycle ended.
    pub ended: bool,
    /// The inputs that became active, one bit each.
    pub triggered: u8,
    /// The count that those capture, before they change the flow.
    pub count: u16,
}

/// The counter.
#[derive(Clone, Debug, Default)]
pub struct Counter {
    config: Config,
    values: Values,
    count: u16,
    /// It counts down, in dual slope mode.
    is_down: bool,
    phase: Phase,
    /// The next count starts it from 0 in that state, and a TCD cycle ends with
    /// that.
    wraps: Option<Phase>,
    ends: bool,
    /// The ticks since the counter last counted.
    prescaler: u32,
    pause: Pause,
    /// The compare outputs A and B.
    outputs: [bool; 2],
    /// The outputs that stay off for the rest of their on time.
    blocked: [bool; 2],
    /// The inputs whose opposite cycle has been executed.
    executed: [bool; 2],
    inputs: [Input; 2],
    /// Ticks left of the delay.
    delay: Option<u32>,
    /// Ticks left of the events CMPBCLR, CMPASET, CMPBSET and PROGEV.
    pulses: [u32; 4],
    accumulator: u8,
    /// The TCD cycle has the dither's additional count.
    is_dithered: bool,
}

impl Counter {
    /// One that starts now.
    pub fn new(config: Config, values: Values) -> Counter {
        let mut counter = Counter { config, values, ..Counter::default() };
        counter.begin();
        counter
    }

    /// Start a TCD cycle from its first count.
    fn begin(&mut self) {
        self.is_down = self.config.mode == Mode::DualSlope;
        self.enter(Phase::DeadA);
        if self.is_down {
            self.count = self.values.compares[BCLR];
        }
        self.compare();
    }

    /// Enter the dead time `phase` with both outputs off.
    fn enter(&mut self, phase: Phase) {
        self.outputs = [false; 2];
        self.phase = phase;
        (self.wraps, self.ends) = (None, false);
        self.prescaler = 0;
        // One ramp mode has the dead time B follow from CMPACLR. So does
        // Microchip's simulator.
        let continues = self.config.mode == Mode::OneRamp && phase == Phase::DeadB;
        self.count = if continues { self.effective(ACLR) } else { 0 };
    }

    /// The command RESTART: "it will always start on dead time A".
    pub fn restart(&mut self) -> Result<(), PeripheralFault> {
        self.pause = Pause::None;
        self.blocked = [false; 2];
        self.executed = [false; 2];
        self.begin();
        self.react(0)
    }

    /// Take the double-buffered registers in.
    pub fn load(&mut self, values: Values) -> Result<(), PeripheralFault> {
        self.values = values;
        if self.wraps.is_none() && self.pause == Pause::None && self.count > self.top() {
            return Err(PeripheralFault::Unmodelled {
                what: "a counter that is beyond the compare value it is to stop at, after SYNC",
            });
        }
        Ok(())
    }

    pub fn count(&self) -> u16 {
        self.count
    }

    /// The state of its outputs. A ramp's last count is in the state after it.
    pub fn phase(&self) -> Phase {
        self.wraps.unwrap_or(self.phase)
    }

    /// Whether the output `output` is in its on time.
    pub fn is_on(&self, output: usize) -> bool {
        self.outputs[output]
    }

    /// The events that are high: CMPBCLR, CMPASET, CMPBSET and PROGEV.
    pub fn events(&self) -> u32 {
        self.pulses.iter().enumerate().map(|(at, &left)| u32::from(left != 0) << at).sum()
    }

    /// The compare value `at`, with the dither's additional count.
    fn effective(&self, at: usize) -> u16 {
        let select = usize::from(self.values.dither_select);
        self.values.compares[at] + u16::from(self.is_dithered && DITHERED[select][at])
    }

    /// The value at which the counter, as it counts up, starts from 0 again.
    fn top(&self) -> u16 {
        let at = match (self.config.mode, self.phase) {
            (Mode::TwoRamp, phase) => [ACLR, BCLR][phase.output()],
            (Mode::FourRamp, Phase::DeadA) => ASET,
            (Mode::FourRamp, Phase::OnA) => ACLR,
            (Mode::FourRamp, Phase::DeadB) => BSET,
            (Mode::DualSlope | Mode::OneRamp, _) | (Mode::FourRamp, Phase::OnB) => BCLR,
        };
        self.effective(at)
    }

    /// The compare values that the counter can match in its state.
    fn relevant(&self) -> &'static [usize] {
        match (self.config.mode, self.phase) {
            (Mode::OneRamp, _) => &[ASET, ACLR, BSET, BCLR],
            (Mode::DualSlope, _) => &[ASET, BSET, BCLR],
            (Mode::TwoRamp, phase) => [&[ASET, ACLR], &[BSET, BCLR]][phase.output()],
            (Mode::FourRamp, Phase::DeadA) => &[ASET],
            (Mode::FourRamp, Phase::OnA) => &[ACLR],
            (Mode::FourRamp, Phase::DeadB) => &[BSET],
            (Mode::FourRamp, Phase::OnB) => &[BCLR],
        }
    }

    /// Do what the compare values that the counter matches say.
    fn compare(&mut self) {
        let matches = self.relevant().iter().copied();
        // The end of a cycle in dual slope mode is its last count, not its
        // first.
        let matches = matches.filter(|&at| at != BCLR || !self.is_down);
        let matches: Vec<_> = matches.filter(|&at| self.effective(at) == self.count).collect();
        let has = |at| matches.contains(&at);
        if self.config.mode == Mode::DualSlope {
            self.outputs[0] = if has(ASET) { self.is_down } else { self.outputs[0] };
            self.outputs[1] = if has(BSET) { !self.is_down } else { self.outputs[1] };
        } else {
            for (output, set, clear) in [(0, ASET, ACLR), (1, BSET, BCLR)] {
                if has(set) {
                    self.outputs[output] = true;
                    self.phase = [Phase::OnA, Phase::OnB][output];
                    if self.config.mode == Mode::FourRamp {
                        self.wraps = Some(self.phase);
                    }
                }
                if has(clear) {
                    self.outputs[output] = false;
                    let next = Phase::dead(1 - output);
                    if self.config.mode != Mode::OneRamp {
                        self.wraps = Some(next);
                    } else if clear == ACLR {
                        self.phase = next;
                    }
                }
            }
            if has(BCLR) {
                // "A match with CMPBCLR will always result in all outputs being
                // cleared."
                self.outputs = [false; 2];
                (self.wraps, self.ends) = (Some(Phase::DeadA), true);
            }
        }
        for at in matches {
            // The event of CMPACLR is no output of its own.
            if let Some(event) = [Some(1), None, Some(2), Some(0)][at] {
                self.pulses[event] = self.config.division;
            }
            if at == self.values.delay_trigger {
                self.trigger();
            }
        }
    }

    /// Start the delay.
    fn trigger(&mut self) {
        let ticks = self.values.delay_ticks;
        match self.values.delay {
            Delay::Off => {}
            Delay::Blanking => {
                self.pulses[3] = 1;
                self.delay = (ticks != 0).then_some(ticks);
            }
            Delay::Event if ticks == 0 => self.pulses[3] = 1,
            Delay::Event => self.delay = Some(ticks),
        }
    }

    /// Count once.
    fn step(&mut self, outcome: &mut Outcome) {
        if self.config.mode == Mode::DualSlope {
            let top = self.effective(BCLR);
            match (self.is_down, self.count) {
                (true, 0) => (self.is_down, self.count) = (false, 1.min(top)),
                (true, _) => self.count -= 1,
                (false, count) if count >= top => {
                    self.is_down = true;
                    outcome.ended = true;
                }
                (false, _) => self.count += 1,
            }
        } else if let Some(phase) = self.wraps.take() {
            (self.count, self.phase) = (0, phase);
            outcome.ended = std::mem::take(&mut self.ends);
        } else {
            self.count += 1;
        }
        if outcome.ended {
            // "The DITHER value is added to a 4-bit accumulator at the end of
            // each TCD cycle" (section 22.5.17).
            self.accumulator += self.values.dither;
            self.is_dithered = self.accumulator > 0xF;
            self.accumulator &= 0xF;
        }
    }

    /// Have the event of `input` be active, or not, from now on.
    pub fn assert(&mut self, input: usize, is_asserted: bool) {
        self.inputs[input].is_asserted = is_asserted;
    }

    /// Whether an input is still on its way to the counter.
    fn is_input_busy(&self, at: usize) -> bool {
        let input = &self.inputs[at];
        let taken = self.sampled(at);
        let filtered = if self.config.inputs[at].is_filtered { input.filtered } else { taken };
        // A pulse that the filter is about to drop has left its samples.
        taken != filtered
            || input.samples != 0
            || input.stages.iter().any(|&stage| stage != filtered)
    }

    /// Whether the event of `input` is active and not blanked. Only input A can
    /// be.
    fn sampled(&self, input: usize) -> bool {
        let is_blanked = input == 0 && self.values.delay == Delay::Blanking && self.delay.is_some();
        self.inputs[input].is_asserted && !is_blanked
    }

    /// The ticks after which it next does something that others can tell, if an
    /// input has it do nothing before.
    pub fn quiet(&self) -> Option<u32> {
        if (0..2).any(|input| self.is_input_busy(input)) {
            return Some(1);
        }
        let pulses = self.pulses.iter().copied().filter(|&left| left != 0);
        let counts = (self.pause == Pause::None).then(|| {
            if self.wraps.is_some() {
                return 1;
            }
            let distance = |at: usize| {
                let (value, count) = (self.effective(at), self.count);
                let distance =
                    if self.is_down { count.checked_sub(value) } else { value.checked_sub(count) };
                distance.filter(|&distance| distance != 0)
            };
            let turn = self.is_down.then_some(self.count + 1);
            let is_top = self.config.mode == Mode::DualSlope
                && !self.is_down
                && self.count == self.effective(BCLR);
            let end = is_top.then_some(1);
            let distances = self.relevant().iter().filter_map(|&at| distance(at));
            distances.chain(turn).chain(end).min().unwrap_or(1)
        });
        let counts = counts.map(|counts| u32::from(counts) * self.config.division - self.prescaler);
        pulses.chain(self.delay).chain(counts).min()
    }

    /// Let `ticks` pass, fewer than [`Counter::quiet`] says.
    pub fn skip(&mut self, ticks: u64) {
        let (all, division) = (u64::from(self.prescaler) + ticks, u64::from(self.config.division));
        self.prescaler = (all % division) as u32;
        if self.pause == Pause::None {
            let counts = (all / division) as u16;
            self.count = if self.is_down { self.count - counts } else { self.count + counts };
        }
        let ticks = u32::try_from(ticks).unwrap_or(u32::MAX);
        self.delay = self.delay.map(|left| left - ticks);
        for left in &mut self.pulses {
            *left = left.saturating_sub(ticks);
        }
    }

    /// Have a tick.
    pub fn tick(&mut self) -> Result<Outcome, PeripheralFault> {
        let mut outcome = Outcome::default();
        self.prescaler += 1;
        let counts = self.prescaler == self.config.division;
        if counts {
            self.prescaler = 0;
        }
        for input in 0..2 {
            let mut taken = self.sampled(input);
            let is_filtered = self.config.inputs[input].is_filtered;
            let input_state = &mut self.inputs[input];
            if is_filtered {
                if counts {
                    let differs = taken != input_state.filtered;
                    input_state.samples = if differs { input_state.samples + 1 } else { 0 };
                    if input_state.samples == FILTER_SAMPLES {
                        input_state.filtered = taken;
                        input_state.samples = 0;
                    }
                }
                taken = input_state.filtered;
            }
            let was_active = input_state.is_active();
            input_state.stages.rotate_right(1);
            input_state.stages[0] = taken;
            if input_state.is_active() && !was_active {
                outcome.triggered |= 1 << input;
            }
        }
        for left in &mut self.pulses {
            *left = left.saturating_sub(1);
        }
        if let Some(left) = self.delay.take() {
            match left - 1 {
                0 if self.values.delay == Delay::Event => self.pulses[3] = 1,
                0 => {}
                left => self.delay = Some(left),
            }
        }
        if counts && self.pause == Pause::None {
            self.step(&mut outcome);
            self.compare();
        }
        outcome.count = self.count;
        self.react(outcome.triggered)?;
        Ok(outcome)
    }

    /// The inputs that are active, one bit each.
    fn active(&self) -> u8 {
        (0..2).filter(|&input| self.inputs[input].is_active()).fold(0, |all, at| all | 1 << at)
    }

    /// Have the inputs act, of which those of `triggered` have just become
    /// active. Section 22.3.3.4.5.
    fn react(&mut self, mut triggered: u8) -> Result<(), PeripheralFault> {
        let active = self.active();
        for output in 0..2 {
            let bit = 1 << output;
            let action = self.config.inputs[output].action;
            let blocks = match action {
                Action::EdgeTriggerFrequency => triggered & bit != 0 && self.outputs[output],
                Action::LevelTriggerFrequency => active & bit != 0,
                _ => false,
            };
            self.blocked[output] = blocks || self.blocked[output] && self.outputs[output];
        }
        for _ in 0..ROUNDS {
            match self.pause {
                Pause::Inputs(waited) if waited & active != 0 => return Ok(()),
                Pause::Restart => return Ok(()),
                Pause::Inputs(_) => {
                    self.pause = Pause::None;
                    self.enter(self.phase);
                    self.compare();
                }
                Pause::None => {}
            }
            let flows = [0, 1].map(|input| self.flow(input, active, triggered));
            triggered = 0;
            let (inputs, flow) = match flows {
                [None, None] => return Ok(()),
                [Some(flow), None] => (0b01, flow),
                [None, Some(flow)] => (0b10, flow),
                [Some(flow), Some(other)] if flow == other => (0b11, flow),
                _ => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "inputs A and B that each have the counter go elsewhere at once \
                               (TCD.INPUTCTRLA and INPUTCTRLB)",
                    });
                }
            };
            match flow {
                Flow::Jump(phase) => {
                    self.enter(phase);
                    self.compare();
                }
                Flow::Wait(phase) => {
                    self.enter(phase);
                    self.pause = Pause::Inputs(inputs);
                }
                Flow::Stop => {
                    self.enter(Phase::DeadA);
                    self.pause = Pause::Restart;
                }
            }
        }
        // Compare values of 0 can have it go round without a count.
        Err(PeripheralFault::Undefined {
            what: "an input event that has the counter skip states without end (TCD.INPUTCTRLx)",
        })
    }

    /// What `input` has the counter do now.
    fn flow(&mut self, input: usize, active: u8, triggered: u8) -> Option<Flow> {
        let (is_active, is_new) = (active >> input & 1 != 0, triggered >> input & 1 != 0);
        let is_own = self.phase.output() == input;
        let opposite = Phase::dead(1 - input);
        let next = Phase::dead(1 - self.phase.output());
        match self.config.inputs[input].action {
            Action::JumpWait if is_active && is_own => Some(Flow::Wait(opposite)),
            Action::ExecuteWait if is_own => {
                let was_executed = std::mem::replace(&mut self.executed[input], false);
                if !is_active {
                    return None;
                }
                if was_executed {
                    return Some(Flow::Wait(Phase::dead(input)));
                }
                self.executed[input] = true;
                Some(Flow::Jump(opposite))
            }
            Action::ExecuteFault if is_active && is_own => Some(Flow::Jump(opposite)),
            Action::ExecuteDeadTime if is_active && self.phase.is_on() => Some(Flow::Jump(next)),
            Action::Wait if is_active && self.phase.is_on() => Some(Flow::Wait(next)),
            Action::WaitSoftware if is_active => Some(Flow::Stop),
            Action::EdgeTrigger if is_new && is_own && self.phase.is_on() => {
                Some(Flow::Jump(opposite))
            }
            _ => None,
        }
    }

    /// Whether an input has the output `output` be off.
    pub fn is_stopped(&self, output: usize) -> bool {
        let is_early = |input: usize| {
            // "The outputs have direct override while the counter flow will be
            // changed when the event is synchronized" (section 22.3.3.4.3).
            let Input { is_asserted, .. } = self.inputs[input];
            let is_own = self.phase.output() == input;
            self.config.inputs[input].is_asynchronous
                && is_asserted
                && !self.inputs[input].is_active()
                && match self.config.inputs[input].action {
                    Action::None => false,
                    Action::JumpWait | Action::ExecuteWait | Action::ExecuteFault => {
                        input == output && is_own
                    }
                    Action::Frequency
                    | Action::ExecuteDeadTime
                    | Action::Wait
                    | Action::WaitSoftware => true,
                    Action::EdgeTrigger | Action::EdgeTriggerFrequency => {
                        input == output && self.outputs[output]
                    }
                    Action::LevelTriggerFrequency => input == output,
                }
        };
        let is_off = |input: usize| {
            self.inputs[input].is_active() && self.config.inputs[input].action == Action::Frequency
        };
        self.blocked[output] || (0..2).any(|input| is_early(input) || is_off(input))
    }
}

#[cfg(test)]
mod tests;
