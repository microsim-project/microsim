//! The slave mode controller: what the trigger input TRGI does to the counter
//! (RM0490 rev 6 sections 18.3.3, 18.3.18, 18.3.19 and 18.4.3), and the
//! external trigger input ETR.
//!
//! TS in TIMx_SMCR selects TRGI: TRGO of another timer, or OC1 of one without a
//! TRGO, as [`Capabilities::triggers`] names them, or the timer's own TI1 or
//! TI2, with the polarity of CCxP and CCxNP, or each edge of TI1 (TI1F_ED), or
//! ETR. SMS selects what it does. An OC1 whose output is off reads as low
//! (figure 144).
//!
//! In reset mode a rising edge of TRGI does what UG does. In trigger mode it
//! sets CEN, and in the combined reset and trigger mode both. In gated mode the
//! counter counts while CEN is set and TRGI is high. In external clock mode 1
//! the rising edges are CK_PSC, which the prescaler counts while CEN is set.
//! Each such edge sets TIF, except in gated mode, where it is each start and
//! stop by TRGI, and in encoder mode too, where it does nothing else. An edge
//! acts after the counter's tick at the same cycle, and after the capture that
//! it causes, so that a capture takes the count before the reset.
//!
//! TI1, TI2 and ETR go through their filters (see `timer/filter.rs`).
//!
//! ETR is the signal `<TIMx>_ETR`, or the source that the chip selects (see
//! [`external_trigger_of`]), inverted by ETP. ETPS lets every rising edge
//! through, or every second, fourth or eighth, as ETRF, whose edges are TRGI's
//! or, with ECE set, CK_PSC: external clock mode 2, which works beside the
//! reset, gated, trigger and combined modes. Edges of the prescaled signal that
//! come faster than a quarter of the timer clock are a finding (section
//! 18.4.3).
//!
//! ETRF also clears OCxREF, with OCCS and the channel's OCxCE set (section
//! 18.3.12). OCxREF goes low as ETRF goes high, and stays low until ETRF is low
//! and the comparison makes it active again, in the next PWM cycle, or with a
//! duty of 100% until the next overflow. The forced modes take no notice. With
//! OCCS clear another input does the same, on a chip that has one and a model
//! for it (see [`Capabilities::clear_input`]). The STM32F4 has no OCCS, and
//! only ETRF (RM0383 rev 4 section 13.3.11). As ES0568 rev 4 section 2.6.3
//! and ES0418 rev 6 section 2.8.3 have it, a reset mode that restarts the
//! counter before the comparison has made OCxREF inactive leaves it low for
//! another cycle.
// TODO: measure on hardware whether OCREF clear works on a channel in frozen
// mode, which the manual does not name (the model: it does), and whether PWM
// mode 2 with CCRx = 0, also a duty of 100%, returns at the overflow as PWM mode
// 1 with CCRx above ARR does (the model: yes).
//!
//! The model has no delay between TRGI and its effect. MSM, which delays the
//! effect so that the slaves of this timer keep in step with it, therefore
//! changes nothing.
// TODO: measure on hardware: how many cycles TRGI takes to act, which the
// manuals put down to "the resynchronization circuit" without a number, how
// many more with MSM, and whether a capture by the edge that resets the counter
// takes CNT from before or after the tick at that edge (the model: after);
// whether TIF is set in gated mode as CEN starts the counter with TRGI high
// already (the model: no); whether a write of CCxP that changes the level of
// TRGI is an edge (the model: no); and what an edge does that comes while RCC
// has the timer's clock off (the model: nothing).
//!
//! In encoder mode 3 every edge of TI1 and TI2 is a cycle of CK_PSC, and gives
//! the direction, as table 84 has it: the counter counts up while TI1 leads.
//! TI1 and TI2 changing at the same cycle, which the table assumes they do not,
//! is a finding. Encoder modes 1 and 2, which count the edges of one input, are
//! a fault, as the manuals disagree on which: with SMS = 001 it is TI2 in
//! section 18.3.15, and TI1 in section 18.4.3.
// TODO: measure on hardware which input encoder modes 1 and 2 count, and
// whether DIR follows the inputs while CEN is clear (the model: yes, as "The
// DIR bit is calculated at each transition on any input").
//!
//! The second generation has them, and more encoder modes: with one count per
//! period, with a clock and a direction, and with a clock for each direction
//! (RM0456 rev 7 section 54.3.25). A change of direction sets DIRF there, and
//! both inputs of a quadrature encoder changing at once TERRF too. MMS = 1000
//! has each count pulse TRGO. With SMSPE set, SMS waits for the next overflow
//! that makes an update event. The manual does not say whether another update
//! event ends the wait, so that one is a fault then.
//!
//! In reset mode the manuals disagree on URS. Section 18.3.18 has the update
//! event itself only with URS clear, section 18.4.1 the update interrupt alone.
//! The model follows the second, as for UG.
//!
//! OCxFE, on a channel in PWM mode 1 or 2, makes an edge of TRGI in the reset,
//! trigger and combined modes act "like a compare match" on OCxREF, which takes
//! the level that it has after the match (sections 17.3.20 and 17.4.8). It sets
//! no flag. In the other slave modes OCxFE is a fault, as the manuals do not
//! say what it does there.
//!
//! In combined reset and trigger mode with OPM and MSM set, a trigger that
//! comes while the counter is at ARR gives no pulse (ES0568 rev 4 section 2.6.1
//! and ES0418 rev 6 section 2.8.1), which is a finding. With it allowed, the
//! model gives the pulse.
//!
//! ES0418 rev 6 section 2.8.5, a trigger from TIM1 or TIM15 that a slave with a
//! slower clock misses, cannot arise, as the model's timers share one clock.

use super::filter::{Filter, Sampling};
use super::*;

/// SMS values, section 18.4.3.
pub mod sms {
    pub const DISABLED: u32 = 0b0000;
    pub const ENCODER_1: u32 = 0b0001;
    pub const ENCODER_2: u32 = 0b0010;
    pub const ENCODER_3: u32 = 0b0011;
    pub const RESET: u32 = 0b0100;
    pub const GATED: u32 = 0b0101;
    pub const TRIGGER: u32 = 0b0110;
    pub const EXTERNAL_CLOCK: u32 = 0b0111;
    pub const RESET_TRIGGER: u32 = 0b1000;
    pub const GATED_RESET: u32 = 0b1001;
    pub const CLOCK_DIRECTION_X2: u32 = 0b1010;
    pub const CLOCK_DIRECTION_X1: u32 = 0b1011;
    pub const DIRECTIONAL_CLOCK_X2: u32 = 0b1100;
    pub const DIRECTIONAL_CLOCK_X1: u32 = 0b1101;
    pub const ENCODER_1_X1: u32 = 0b1110;
    pub const ENCODER_2_X1: u32 = 0b1111;

    /// Whether `mode` has an encoder at TI1 and TI2.
    pub fn is_encoder(mode: u32) -> bool {
        matches!(mode, ENCODER_1..=ENCODER_3 | CLOCK_DIRECTION_X2..=ENCODER_2_X1)
    }

    /// Whether `mode` has a quadrature encoder.
    pub fn is_quadrature(mode: u32) -> bool {
        matches!(mode, ENCODER_1..=ENCODER_3 | ENCODER_1_X1 | ENCODER_2_X1)
    }
}

/// TS values, section 18.4.3. Those below are ITR0 to ITR3.
pub mod ts {
    pub const TI1F_ED: u32 = 0b00100;
    pub const TI1FP1: u32 = 0b00101;
    pub const TI2FP2: u32 = 0b00110;
    pub const ETRF: u32 = 0b00111;
}

/// What a timer reads ETR for, in findings.
const ETR: &str = "a timer's external trigger input ETR";

/// What a one-pulse timer in the combined mode with MSM runs into.
const LOST_PULSE: &str = "a one-pulse timer in combined reset and trigger mode with MSM, whose \
                          trigger comes at CNT = ARR (ES0568 rev 4 section 2.6.1, ES0418 rev 6 \
                          section 2.8.1)";

/// What refuses an update event that SMSPE may or may not wait for.
pub(super) const UNCLEAR_SMS: &str = "an update event other than by the counter with a preloaded \
                                      slave mode waiting (TIMx_SMCR SMSPE)";

/// Both parts of SMS.
const SMS_ALL: u32 = SMS | SMS_3;

/// Whether the SMS of `smcr`, a TIMx_SMCR, resets the counter at a trigger, or
/// has an encoder turn it.
pub(super) fn restarts(smcr: u32) -> bool {
    let mode = sms_of(smcr);
    matches!(mode, sms::RESET | sms::RESET_TRIGGER) || sms::is_encoder(mode)
}

/// The SMS of `smcr`, a TIMx_SMCR.
pub(super) fn sms_of(smcr: u32) -> u32 {
    smcr & SMS | (smcr & SMS_3) >> 13
}

/// The TS of `smcr`.
pub(super) fn ts_of(smcr: u32) -> u32 {
    (smcr & TS) >> 4 & 0b111 | (smcr & TS) >> 17
}

/// An input of the slave mode controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Source {
    /// ITRx.
    Internal(usize),
    /// TI1 or TI2, by index from 0.
    Channel(usize),
    /// ETR.
    External,
    /// The signal that clears OCxREF with OCCS clear (see
    /// [`ClearInput::Signal`]).
    Clear,
}

/// An input of the slave mode controller, and how far its changes are seen.
#[derive(Clone)]
pub(super) struct Input {
    pub(super) source: Source,
    pub(super) line: Line,
    /// Whether the settings use it, so that the timer follows its changes.
    pub(super) used: bool,
    pub(super) filter: Filter,
    high: bool,
}

impl Input {
    pub(super) fn new(source: Source, net: NetId) -> Self {
        let filter = Filter::new(Level::Low);
        Input { source, line: Line::new(&[net]), used: false, filter, high: false }
    }

    /// The net that it reads, if it is ETR.
    pub(super) fn external_net(&self) -> Option<NetId> {
        self.line.net().filter(|_| self.source == Source::External)
    }

    /// Its changes up to cycle `now` that pass its filter, by cycle.
    pub(super) fn changes(
        &mut self,
        ti: [Sampling; 4],
        etr: Sampling,
        now: u64,
        cx: &BusCx,
    ) -> Vec<(u64, Level)> {
        let sampling = match self.source {
            Source::Internal(_) | Source::Clear => Sampling::DIRECT,
            Source::Channel(index) => ti[index],
            Source::External => etr,
        };
        let changes = self.line.changes(cx.clock.time_of_edge(now), cx).into_iter();
        let changes = changes.map(|(time, level)| (cx.clock.edge_at_or_after(time), level));
        self.filter.follow(changes, now, sampling, cx.clock_started())
    }

    /// The finding for `level` at `time`, if it is unclear. An internal trigger
    /// that nothing drives is one whose output is off.
    fn unclear(&self, level: Level, time: Time, cx: &BusCx) -> Option<Finding<()>> {
        let by = match self.source {
            Source::Internal(_) => return None,
            Source::Channel(_) => "a timer's trigger input",
            Source::External => ETR,
            Source::Clear => "a timer's OCREF clear input",
        };
        self.line.unclear(level, time, by, cx)
    }
}

/// The state of the slave mode controller besides TIMx_SMCR.
#[derive(Clone)]
pub(super) struct Controller {
    pub(super) inputs: Vec<Input>,
    /// The signals of [`ClearInput::Selected`], by OCRSEL in TIMx_AF2.
    clear_sources: Vec<NetId>,
    /// The input of the last edge in encoder mode, TI1 or TI2 by index from 0,
    /// and its cycle.
    encoder_edge: Option<(usize, u64)>,
    divider: Divider,
    /// TIMx_SMCR as it was written, whose SMS waits for an update event with
    /// SMSPE.
    pub(super) smcr_preload: u32,
    /// Whether an overflow has made an update event, which SMSPE waits for.
    pub(super) sms_due: bool,
}

impl Controller {
    pub(super) fn new(inputs: Vec<Input>, clear_sources: Vec<NetId>) -> Self {
        Controller {
            inputs,
            clear_sources,
            encoder_edge: None,
            divider: Divider::default(),
            smcr_preload: 0,
            sms_due: false,
        }
    }
}

/// The divider of ETPS.
#[derive(Clone, Default)]
struct Divider {
    /// Rising edges of ETR since the last that it let through.
    edges: u32,
    /// The cycle of the last edge that it let through, until ETPS changes.
    last: Option<u64>,
}

impl Regs {
    pub(super) fn slave_mode(&self) -> u32 {
        sms_of(self.smcr)
    }

    /// Whether the slave mode controller is in encoder mode.
    pub(super) fn encoding(&self) -> bool {
        sms::is_encoder(self.slave_mode())
    }

    /// Where TRGI comes from, if the slave mode controller is on or TRGI is to
    /// give commutation events.
    fn trigger_source(&self) -> Option<Source> {
        if self.slave_mode() == sms::DISABLED && !commutates(self.cr2) {
            return None;
        }
        match ts_of(self.smcr) {
            ts::TI1F_ED | ts::TI1FP1 => Some(Source::Channel(0)),
            ts::TI2FP2 => Some(Source::Channel(1)),
            ts::ETRF => Some(Source::External),
            internal => trigger_index(internal).map(Source::Internal),
        }
    }

    /// Where TRC comes from, if a channel captures from it: the internal
    /// trigger or TI1F_ED that TS selects, in any slave mode and in none
    /// (figure 85).
    fn capture_source(&self) -> Option<Source> {
        if !captures_trc(self.ccmr, self.ccer) {
            return None;
        }
        match ts_of(self.smcr) {
            ts::TI1F_ED => Some(Source::Channel(0)),
            internal if trigger_index(internal).is_some() => {
                trigger_index(internal).map(Source::Internal)
            }
            _ => unreachable!("the model refuses TRC from the other triggers"),
        }
    }

    /// Whether a channel or the slave mode controller follows TI1.
    pub(super) fn follows_ti1(&self) -> bool {
        self.capturing().any(|index| self.ti_of(index) == Some(0))
            || self
                .slave
                .inputs
                .iter()
                .any(|input| input.used && input.source == Source::Channel(0))
    }

    /// Whether the counter is enabled, CNT_EN: "a logic AND between the CEN
    /// control bit and the trigger input when configured in Gated mode"
    /// (section 17.4.2).
    pub(super) fn counting(&self) -> bool {
        self.running() && (self.slave_mode() != sms::GATED || self.trigger_level())
    }

    /// The level of TRGI, for gated mode.
    fn trigger_level(&self) -> bool {
        let source = self.trigger_source();
        let input = self.slave.inputs.iter().find(|input| Some(input.source) == source);
        input.is_some_and(|input| match input.source {
            Source::Internal(_) | Source::Clear => input.high,
            Source::Channel(index) => self.filtered(index, input.high),
            Source::External => input.high != (self.smcr & ETP != 0),
        })
    }

    /// The level of TI1FP1 or TI2FP2, by index from 0, with its input `high` or
    /// low: "inverted" by CCxP (section 18.4.11).
    fn filtered(&self, index: usize, high: bool) -> bool {
        high != (self.ccer & ccp(index + 1) != 0)
    }

    /// Whether the prescaler counts edges of an input rather than the timer
    /// clock.
    fn clocked_externally(&self) -> bool {
        self.smcr & ECE != 0 || self.slave_mode() == sms::EXTERNAL_CLOCK || self.encoding()
    }

    /// Start or stop counting the timer clock at `cx`'s cycle, as the settings
    /// and TRGI have it now.
    pub(super) fn clock_follow(&mut self, cx: &BusCx) {
        let cycle = cx.cycle;
        self.clock_follow_at(cycle, cx);
    }

    fn clock_follow_at(&mut self, cycle: u64, cx: &BusCx) {
        match (self.next_tick, self.counting() && !self.clocked_externally()) {
            (None, true) => {
                self.ck_psc = self.timer_clock(cx);
                // Section 18.3.1: "the actual counter enable signal CNT_EN is
                // set 1 clock cycle after CEN".
                let left = u64::from(self.psc_now) + 1 - self.prescaled;
                self.next_tick = Some(cycle + self.ck_psc * left);
            }
            (Some(next), false) => {
                let last = next - self.period();
                self.prescaled = (cycle - last) / self.ck_psc;
                self.next_tick = None;
            }
            _ => {}
        }
    }

    /// Set or clear CEN.
    pub(super) fn enable(&mut self, on: bool, cx: &mut BusCx) {
        if on == self.running() {
            return;
        }
        if on && let Err(fault) = self.reload_check(self.dither.arr, self.cr1) {
            cx.fault(fault);
        }
        self.cr1 = if on { self.cr1 | CEN } else { self.cr1 & !CEN };
        self.clock_hold(cx);
    }

    /// Have the clock tree keep the timer's clock while CEN is set, which an
    /// update event clears in one-pulse mode.
    pub(super) fn clock_hold(&mut self, cx: &mut BusCx) {
        let on = self.running();
        if std::mem::replace(&mut self.held, on) == on {
            return;
        }
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.pclk_hold(on);
        // ES0418 rev 6 section 2.8.6: the timer is "fully functional as long as
        // the SYSCLK-to-PCLK frequency ratio remains smaller than or equal to
        // four".
        if on && self.caps.on_sysclk && shared.hpre * shared.clocks.apb_divider() > 4 {
            cx.report(Finding::erratum(cx.time(), TOO_SLOW_A_PCLK));
        }
    }

    /// Tell the clock tree what stopping the timer's clock would do to it now,
    /// if that changed.
    ///
    /// The inputs of a timer that captures or follows a trigger are sampled
    /// with its clock (section 18.3.5).
    pub(super) fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = self.hold(cx);
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn hold(&self, cx: &BusCx) -> Hold {
        let running = self.running();
        let unit = self.timer_clock(cx);
        let filtered = |brk: &Break| {
            brk.source.sampling(self.bdtr, self.cr1, unit) != Sampling::DIRECT
                && self.break_setting(brk.source, u64::MAX).0
        };
        let bidirectional = |which| self.is_bidirectional(which, u64::MAX);
        let requests = |request: &Request| request.raised && self.dier & request.enables != 0;
        if self.capturing().next().is_some() {
            Hold::Unstoppable("stopping the clock of a timer with a channel that captures")
        } else if running && self.slave.inputs.iter().any(|input| input.used) {
            Hold::Unstoppable("stopping the clock of a running timer that follows a trigger")
        } else if self.bdtr & MOE != 0 && self.breaks.iter().any(filtered) {
            Hold::Unstoppable("stopping the clock of a timer with a filter on its break input")
        } else if self.bdtr & MOE != 0 && (0..self.breaks.len()).any(bidirectional) {
            Hold::Unstoppable("stopping the clock of a timer with a bidirectional break input")
        } else if self.requests.iter().any(requests) {
            Hold::Unstoppable("stopping the clock of a timer that requests a DMA transfer")
        } else if running && unit > 1 {
            // The prescaler runs on, so that PCLK's edges need not come where
            // the timer's cycles go on.
            Hold::Unstoppable("stopping the clock of a running timer with an APB prescaler above 2")
        } else if running {
            Hold::Working("a timer")
        } else {
            Hold::Idle
        }
    }

    /// An active edge of the external clock at `cycle`: one cycle of CK_PSC.
    fn clock_edge(&mut self, cycle: u64) {
        if !self.counting() {
            return;
        }
        self.prescaled += 1;
        if self.prescaled > u64::from(self.psc_now) {
            self.prescaled = 0;
            self.tick(cycle);
        }
    }

    /// Whether ETRF is what clears OCxREF with `smcr`, by OCCS or as the timer
    /// has no other.
    fn cleared_by_etr(&self, smcr: u32) -> bool {
        smcr & OCCS != 0 || self.caps.clear_input == ClearInput::ExternalTrigger
    }

    /// What clears OCxREF, as OCCS selects it, if a channel has OCxCE.
    fn clear_source(&self) -> Option<Source> {
        let source = if self.cleared_by_etr(self.smcr) { Source::External } else { Source::Clear };
        (1..=6).any(|n| clearable(self.ccmr, n)).then_some(source)
    }

    /// Whether what clears OCxREF is high.
    pub(super) fn clearing(&self) -> bool {
        let source = self.clear_source();
        let input = self.slave.inputs.iter().find(|input| Some(input.source) == source);
        input.is_some_and(|input| {
            let inverted = input.source == Source::External && self.smcr & ETP != 0;
            input.used && input.high != inverted
        })
    }

    /// Hold OCxREF low on the channels with OCxCE while what clears it is
    /// high.
    pub(super) fn outputs_clear(&mut self) {
        if !self.clearing() {
            return;
        }
        for index in self.outputs() {
            let forced = matches!(self.mode(index), mode::FORCE_ACTIVE | mode::FORCE_INACTIVE);
            if clearable(self.ccmr, index + 1) && !forced {
                self.channels[index].ocref = false;
            }
        }
    }

    /// The counter overflowed: OCxREF of a channel with OCxCE and a duty of
    /// 100%, which no comparison would make active again, "is enabled again"
    /// (section 18.3.12).
    pub(super) fn full_outputs_enable(&mut self) {
        for index in self.outputs() {
            let ccr = self.channels[index].ccr_now;
            let full = match self.pwm2(index) {
                Some(false) => ccr > self.arr_now,
                Some(true) => ccr == 0 && !self.down && !self.centre(),
                None => false,
            };
            if full && clearable(self.ccmr, index + 1) {
                self.channels[index].ocref = true;
            }
        }
    }

    /// Follow the inputs that the settings use now, from `cx`'s cycle on, and
    /// no others. An unclear input is a finding, and reads as low.
    pub(super) fn triggers_follow(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        let (trigger, encoding) = (self.trigger_source(), self.encoding());
        let (capture, clear) = (self.capture_source(), self.clear_source());
        let lines: Vec<_> =
            (0..self.inputs.len().min(2)).map(|index| self.line_of(index)).collect();
        for input in &mut self.slave.inputs {
            let encoder = encoding && matches!(input.source, Source::Channel(_));
            let external = self.smcr & ECE != 0 && input.source == Source::External;
            let used = encoder
                || external
                || clear == Some(input.source)
                || trigger == Some(input.source)
                || capture == Some(input.source);
            if used && !input.used {
                if let Source::Channel(index) = input.source {
                    input.line = lines[index].clone();
                }
                input.line.follow_from(now, cx);
                let level = input.line.level();
                if let Some(finding) = input.unclear(level, now, cx) {
                    cx.report(finding);
                }
                input.high = level == Level::High;
                input.filter = Filter::new(level);
            }
            input.used = used;
        }
    }

    /// Have ETR read the source that `etrsel`, ETRSEL in TIMx_AF1, selects.
    pub(super) fn etr_select(&mut self, etrsel: u32) -> Result<(), PeripheralFault> {
        let source = self.etr_sources.iter().find(|&&(value, _)| value == etrsel);
        let etr = self.slave.inputs.iter_mut().find(|input| input.source == Source::External);
        let (Some(&(_, net)), Some(etr)) = (source, etr) else {
            unreachable!("only a timer with ETR has ETRSEL")
        };
        if etr.used {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of a timer's ETR source (TIMx_AF1 ETRSEL) while the timer uses ETR",
            });
        }
        etr.line = Line::new(&[net]);
        Ok(())
    }

    /// Have OCREF clear read the source that `ocrsel`, OCRSEL in TIMx_AF2,
    /// selects.
    pub(super) fn clear_select(&mut self, ocrsel: u32) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let net = self.slave.clear_sources.get(ocrsel as usize).copied();
        let clear = self.slave.inputs.iter_mut().find(|input| input.source == Source::Clear);
        let (Some(net), Some(clear)) = (net, clear) else {
            return refuse("a reserved TIMx_AF2 OCRSEL value");
        };
        if clear.used {
            return refuse(
                "a change of the source of a timer's OCREF clear (TIMx_AF2 OCRSEL) in use",
            );
        }
        clear.line = Line::new(&[net]);
        Ok(())
    }

    /// Input `which` of the slave mode controller changed to `level` at `time`,
    /// the edge of `cycle`.
    pub(super) fn slave_input_changed(
        &mut self,
        which: usize,
        level: Level,
        time: Time,
        cycle: u64,
        cx: &mut BusCx,
    ) {
        let input = &mut self.slave.inputs[which];
        if let Some(finding) = input.unclear(level, time, cx) {
            cx.report(finding);
        }
        let high = level == Level::High;
        let changed = std::mem::replace(&mut input.high, high) != high;
        let source = input.source;
        if !changed || !self.gate.is_on(cx) {
            return;
        }
        if let Source::Channel(index) = source
            && self.encoding()
        {
            self.encoder_edge(index, time, cycle, cx);
        }
        if matches!(source, Source::External | Source::Clear) {
            self.compare();
        }
        if source == Source::Clear {
            return;
        }
        if self.capture_source() == Some(source) && self.is_trigger_edge(source, high) {
            for index in 0..self.channels.len() {
                if self.selection(index) == 0b11 && self.ccer & cce(index + 1) != 0 {
                    self.capture_event(index, cycle, None);
                }
            }
        }
        let edge = match source {
            Source::External => self.external_edge(high, time, cycle, cx),
            _ => self.is_trigger_edge(source, high),
        };
        if source == Source::External && edge && self.smcr & ECE != 0 {
            self.clock_edge(cycle);
        }
        if self.trigger_source() != Some(source) {
            return;
        }
        // The rising edge of TRGI, whose level gated mode follows.
        let rises = if self.slave_mode() == sms::GATED { self.trigger_level() } else { edge };
        if self.slave_mode() == sms::GATED {
            if self.running() {
                self.raise(TIF, cycle);
            }
            self.clock_follow_at(cycle, cx);
        } else if edge && self.slave_mode() != sms::DISABLED {
            self.triggered(cycle, cx);
        }
        if rises && commutates(self.cr2) {
            self.commute(cycle, cx);
        }
    }

    /// TI1 or TI2, by index from 0, changed at `time`, the edge of `cycle`, in
    /// encoder mode: count up or down as table 84 has it, and tables 549 and
    /// 550 of RM0456 rev 7.
    ///
    /// Of a directional clock, table 550 gives the levels before the polarity,
    /// with the idle level high for CCxP = 0 and low for CCxP = 1. After it, a
    /// clock idles high in both cases.
    // TODO: measure on hardware whether DIR follows TI1 at once in the modes
    // with a clock and a direction (the model: yes, as in the others), and what
    // the counter does at a transition error (the model takes one input after
    // the other).
    fn encoder_edge(&mut self, index: usize, time: Time, cycle: u64, cx: &mut BusCx) {
        if self.slave.encoder_edge.is_some_and(|(other, at)| other != index && at == cycle) {
            if self.caps.generation == Generation::Second && sms::is_quadrature(self.slave_mode()) {
                self.raise(TERRF, cycle);
            }
            let net = self.inputs[index];
            cx.report(Finding::setup_time(net, time, "TI1 and TI2 of a timer in encoder mode"));
        }
        self.slave.encoder_edge = Some((index, cycle));
        let level = |of: usize| {
            let input = self.slave.inputs.iter().find(|input| input.source == Source::Channel(of));
            input.is_some_and(|input| self.filtered(of, input.high))
        };
        let (own, other) = (level(index), level(1 - index));
        let (down, counts) = match self.slave_mode() {
            sms::CLOCK_DIRECTION_X2 => (!level(0), index == 1),
            sms::CLOCK_DIRECTION_X1 => (!level(0), index == 1 && own),
            sms::DIRECTIONAL_CLOCK_X2 | sms::DIRECTIONAL_CLOCK_X1 if !other => (self.down, false),
            sms::DIRECTIONAL_CLOCK_X2 => (index == 0, true),
            sms::DIRECTIONAL_CLOCK_X1 => (index == 0, !own),
            mode => {
                let counts = match mode {
                    sms::ENCODER_1 => index == 0,
                    sms::ENCODER_2 => index == 1,
                    sms::ENCODER_1_X1 => index == 0 && other,
                    sms::ENCODER_2_X1 => index == 1 && other,
                    _ => true,
                };
                // TI1 that now differs from TI2 leads it, and so does TI1 that
                // TI2 now equals.
                ((own != other) != (index == 0), counts)
            }
        };
        if std::mem::replace(&mut self.down, down) != down
            && self.caps.generation == Generation::Second
        {
            self.raise(DIRF, cycle);
        }
        self.compare();
        if !counts {
            return;
        }
        if self.cr2 & MMS_3 != 0 && !self.running() {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a timer's encoder clock as its trigger output (TIMx_CR2 MMS) while the \
                       counter is off",
            });
        }
        self.pulse_trigger(mms::ENCODER_CLOCK, cycle);
        self.clock_edge(cycle);
    }

    /// Whether an SMS that was written waits for an update event.
    pub(super) fn sms_waits(&self) -> bool {
        (self.smcr ^ self.slave.smcr_preload) & SMS_ALL != 0
    }

    /// Have the SMS that waits act, if the counter has made an update event:
    /// "the transfer is triggered by the update event (UEV) occurring when the
    /// counter overflows when upcounting, and underflows when downcounting"
    /// (RM0456 rev 7 section 54.3.25).
    pub(super) fn sms_take(&mut self, cx: &mut BusCx) {
        if !std::mem::take(&mut self.slave.sms_due) || !self.sms_waits() {
            return;
        }
        self.smcr = self.slave.smcr_preload;
        for (ccmr, ccer) in self.compare_controls() {
            if let Err(fault) = self.slave_check(self.control(), self.cr2, self.smcr, ccmr, ccer) {
                cx.fault(fault);
            }
        }
        self.triggers_follow(cx);
        self.clock_follow(cx);
        self.compare();
    }

    /// ETR became `high`, or low, at `time`, the edge of `cycle`: whether that
    /// is a rising edge of ETRF.
    fn external_edge(&mut self, high: bool, time: Time, cycle: u64, cx: &mut BusCx) -> bool {
        if high == (self.smcr & ETP != 0) {
            return false;
        }
        self.slave.divider.edges += 1;
        if self.slave.divider.edges >> ((self.smcr & ETPS) >> 12) == 0 {
            return false;
        }
        self.slave.divider.edges = 0;
        let last = self.slave.divider.last.replace(cycle);
        // Section 18.4.3: "External trigger signal ETRP frequency must be at
        // most 1/4 of CK_INT frequency." OCREF clear is by the level.
        let clocks = self.smcr & ECE != 0 || self.trigger_source() == Some(Source::External);
        if clocks && last.is_some_and(|last| cycle - last < 4 * self.timer_clock(cx)) {
            let etr = self.slave.inputs.iter().find(|input| input.source == Source::External);
            let net = etr.and_then(|input| input.line.nets().next()).expect("ETR changed");
            cx.report(Finding::clock_frequency(net, time, ETR));
        }
        true
    }

    /// Whether `source`, which TRGI comes from, gives TRGI a rising edge as it
    /// becomes `high`, or low.
    fn is_trigger_edge(&self, source: Source, high: bool) -> bool {
        match source {
            Source::Internal(_) => high,
            // Section 18.4.3: "TI1F_ED outputs 1 pulse for each transition on
            // TI1F".
            Source::Channel(_) if ts_of(self.smcr) == ts::TI1F_ED => true,
            Source::Channel(index) => self.is_active_edge(index, high),
            Source::External | Source::Clear => {
                unreachable!("ETR has a divider, and TRGI is not the clear input")
            }
        }
    }

    /// A rising edge of TRGI at `cycle`, in a slave mode other than gated.
    fn triggered(&mut self, cycle: u64, cx: &mut BusCx) {
        self.raise(TIF, cycle);
        let mode = self.slave_mode();
        if mode == sms::RESET_TRIGGER
            && self.running()
            && self.cr1 & OPM != 0
            && self.smcr & MSM != 0
            && self.cnt == self.arr_now
        {
            cx.report(Finding::erratum(cx.clock.time_of_edge(cycle), LOST_PULSE));
        }
        if matches!(mode, sms::RESET | sms::RESET_TRIGGER) {
            if self.sms_waits() && self.cr1 & UDIS == 0 {
                cx.fault(PeripheralFault::Unmodelled { what: UNCLEAR_SMS });
            }
            self.update_generate(cycle);
        }
        if mode == sms::RESET_TRIGGER {
            // After the update event of the reset, which ends a pulse.
            self.pulsing = true;
            self.compare();
        }
        if matches!(mode, sms::TRIGGER | sms::RESET_TRIGGER) {
            self.enable(true, cx);
            self.clock_follow_at(cycle, cx);
        }
        if mode == sms::EXTERNAL_CLOCK {
            self.clock_edge(cycle);
        } else {
            self.match_fast_outputs();
        }
    }

    /// Give OCxREF of the channels with OCxFE in a PWM mode the level that it
    /// has after a match: that of CNT = CCRx, which is not below CCRx counting
    /// up.
    fn match_fast_outputs(&mut self) {
        for index in self.outputs() {
            let level = match self.mode(index) {
                mode::PWM1 => self.down,
                mode::PWM2 => !self.down,
                // Section 17.4.8: OCxFE "acts only if the channel is configured
                // in PWM1 or PWM2 mode".
                _ => continue,
            };
            if fast(self.ccmr, index + 1) {
                self.channels[index].ocref = level;
            }
        }
        self.outputs_clear();
    }

    /// Take a write of TIMx_SMCR.
    pub(super) fn smcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.smcr, "a reserved bit of TIMx_SMCR")?;
        let written = value;
        let mut value = value;
        if written & SMSPE != 0 {
            if self.slave.smcr_preload & SMSPE == 0 && (self.smcr ^ written) & SMS_ALL != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "setting TIMx_SMCR SMSPE and changing SMS at once",
                });
            }
            value = written & !SMS_ALL | self.smcr & SMS_ALL;
        }
        let modes = [self.smcr, value].map(sms_of);
        let captures = |(ccmr, ccer)| captures_trc(ccmr, ccer);
        let used = !modes.contains(&sms::DISABLED)
            || commutates(self.cr2)
            || self.compare_controls().into_iter().any(captures);
        if ts_of(self.smcr) != ts_of(value) && used {
            // Section 18.4.3: TS "must be changed only when they are not used
            // (e.g. when SMS=000)".
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_SMCR TS while the timer uses the trigger",
            });
        }
        for (ccmr, ccer) in self.compare_controls() {
            self.slave_check(self.control(), self.cr2, value, ccmr, ccer)?;
            self.slave_check(self.control(), self.cr2, written, ccmr, ccer)?;
        }
        if (self.smcr ^ value) & ETPS != 0 {
            self.slave.divider = Divider::default();
        }
        (self.smcr, self.slave.smcr_preload) = (value, written);
        self.triggers_follow(cx);
        self.clock_follow(cx);
        self.compare();
        Ok(())
    }

    /// OCxREF of channel `index` in a retriggerable one-pulse mode: during a
    /// pulse, that of PWM with CCRx as section 17.3.21 asks for, and before and
    /// after it the other level.
    pub(super) fn retriggered(&self, index: usize) -> Option<bool> {
        match self.mode(index) {
            mode::RETRIGGERABLE_1 => Some(self.pulsing == self.down),
            mode::RETRIGGERABLE_2 => Some(self.pulsing),
            _ => None,
        }
    }

    /// Whether `ccmr` and `ccer` have channel `index` drive a pin in a
    /// retriggerable one-pulse mode.
    pub(super) fn pulses(&self, index: usize, ccmr: [u32; 3], ccer: u32) -> bool {
        let output = ccmr[index / 2] >> ccmr_shift(index + 1) & CC1S == 0;
        output
            && matches!(mode_of(ccmr, index), mode::RETRIGGERABLE_1 | mode::RETRIGGERABLE_2)
            && ccer & (CC1E | CC1NE) << (4 * index) != 0
    }

    /// Whether the channels in a retriggerable one-pulse mode can have ARR at
    /// `arr`, with TIMx_CR1 at `cr1`.
    pub(super) fn pulses_check(&self, cr1: u32, arr: u32) -> Result<(), PeripheralFault> {
        for (ccmr, ccer) in self.compare_controls() {
            for (index, channel) in self.channels.iter().enumerate() {
                if self.pulses(index, ccmr, ccer) {
                    pulse_check(channel.ccr, cr1 & DIR != 0, arr)?;
                }
            }
        }
        Ok(())
    }

    /// Whether the channels that `ccmr` and `ccer` have in a retriggerable
    /// one-pulse mode can work with `cr1` and `smcr`.
    fn check_retriggerable(
        &self,
        cr1: u32,
        smcr: u32,
        ccmr: [u32; 3],
        ccer: u32,
    ) -> Result<(), PeripheralFault> {
        let down = cr1 & DIR != 0;
        for (index, channel) in self.channels.iter().enumerate() {
            if !self.pulses(index, ccmr, ccer) {
                continue;
            }
            // Section 17.3.21: "The timer must be in Slave mode, with the bits
            // SMS[3:0] = ‘1000’". With SMS = 0000, no trigger comes.
            let what = if !matches!(sms_of(smcr), sms::DISABLED | sms::RESET_TRIGGER) {
                "timer retriggerable one-pulse mode without combined reset and trigger mode"
            } else if cr1 & CMS != 0 {
                "timer retriggerable one-pulse mode with centre-aligned counting (TIMx_CR1 CMS)"
            } else if down && mode_of(ccmr, index) == mode::RETRIGGERABLE_2 {
                "timer retriggerable one-pulse mode 2 counting down"
            } else if (self.cleared_by_etr(smcr)
                || matches!(self.caps.clear_input, ClearInput::Signal | ClearInput::Selected(_)))
                && clearable(ccmr, index + 1)
            {
                "OCREF clear of a timer channel in retriggerable one-pulse mode (OCxCE)"
            } else {
                pulse_check(channel.ccr, down, self.arr)?;
                continue;
            };
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// Whether the channels with OCxCE can be cleared as `smcr` and `ccmr`
    /// would have it.
    fn clear_check(&self, smcr: u32, ccmr: [u32; 3]) -> Result<(), PeripheralFault> {
        if !(1..=6).any(|n| clearable(ccmr, n)) {
            return Ok(());
        }
        let what = if !self.cleared_by_etr(smcr) {
            match self.caps.clear_input {
                ClearInput::Unmodelled(what) => what,
                ClearInput::Unconnected
                | ClearInput::Signal
                | ClearInput::Named(_)
                | ClearInput::Selected(_)
                | ClearInput::ExternalTrigger => return Ok(()),
            }
        } else if self.caps.smcr & ECE == 0 {
            "OCREF clear by ETR, which the timer does not have (TIMx_SMCR OCCS)"
        } else if smcr & (ECE | ETPS) != 0 {
            // Section 18.3.12: "The external trigger prescaler should be kept
            // off", and "The external clock mode 2 must be disabled".
            "OCREF clear by ETR with its prescaler or external clock mode 2 (TIMx_SMCR ETPS, ECE)"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Whether the slave mode controller can work as `cr1`, `cr2`, `smcr`,
    /// `ccmr` and `ccer` would have it.
    pub(super) fn slave_check(
        &self,
        cr1: u32,
        cr2: u32,
        smcr: u32,
        ccmr: [u32; 3],
        ccer: u32,
    ) -> Result<(), PeripheralFault> {
        self.dither_check(cr1, smcr, ccmr)?;
        let (mode, trigger) = (sms_of(smcr), ts_of(smcr));
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        self.clear_check(smcr, ccmr)?;
        self.check_retriggerable(cr1, smcr, ccmr, ccer)?;
        if smcr & ECE != 0 || (mode != sms::DISABLED || commutates(cr2)) && trigger == ts::ETRF {
            check_external(cr1, smcr)?;
        }
        if captures_trc(ccmr, ccer) {
            match trigger {
                0..4 if self.caps.trigger(trigger).is_none() => {
                    return refuse("capture from an internal trigger that the timer does not have");
                }
                // Section 18.4.7: TRC "is working only if an internal trigger
                // input is selected through TS bit". Section 17.3.25 also has
                // it with TI1F_ED.
                0..=ts::TI1F_ED => {}
                _ if self.caps.trigger(trigger).is_some() => {}
                _ => return refuse("timer input capture from TRC (CCxS = 11) with TS above 00100"),
            }
            if trigger == ts::TI1F_ED {
                input_check(0, ccmr, 0)?;
            }
        }
        if (sms::is_encoder(mode) || matches!(mode, sms::GATED | sms::EXTERNAL_CLOCK))
            && (1..=6).any(|n| fast(ccmr, n))
        {
            return refuse(
                "a timer's fast output (OCxFE) in gated, external clock or encoder mode",
            );
        }
        if self.caps.generation == Generation::Second {
            if mode == sms::GATED_RESET {
                // RM0456 rev 7 section 54.3.30: "The counter stops and is
                // reset) as soon as the trigger becomes low", which leaves open
                // whether the reset makes an update event.
                return refuse("timer combined gated and reset mode (TIMx_SMCR SMS)");
            }
            if cr2 & MMS_3 != 0 && mode != sms::DISABLED && !sms::is_encoder(mode) {
                // Section 54.3.25: "Any other SMS\[3:0\] code is not allowed".
                return refuse(
                    "a timer's encoder clock as its trigger output (TIMx_CR2 MMS) without an \
                     encoder mode",
                );
            }
        }
        let second = self.caps.generation == Generation::Second;
        match mode {
            sms::DISABLED if !commutates(cr2) => return Ok(()),
            sms::DISABLED => {}
            sms::ENCODER_1 | sms::ENCODER_2 if self.caps.up_down && !second => {
                return refuse("timer encoder modes 1 and 2 (TIMx_SMCR SMS)");
            }
            _ if sms::is_encoder(mode)
                && self.caps.up_down
                && (second || mode == sms::ENCODER_3) =>
            {
                encoder_check(cr1, ccmr, ccer)?;
                // An internal trigger that is not there sets no TIF.
                if trigger < 4 && !commutates(cr2) {
                    return Ok(());
                }
            }
            sms::RESET..=sms::RESET_TRIGGER => {}
            _ => return refuse("a reserved TIMx_SMCR SMS value"),
        }
        match trigger {
            0..4 if self.caps.trigger(trigger).is_none() => {
                refuse("an internal trigger that the timer does not have (TIMx_SMCR TS)")
            }
            0..4 => Ok(()),
            // Section 18.4.3: "The gated mode must not be used if TI1F_ED is
            // selected as the trigger input".
            ts::TI1F_ED if mode == sms::GATED => {
                refuse("timer gated mode with TI1F_ED as the trigger (TIMx_SMCR SMS, TS)")
            }
            ts::TI1F_ED => input_check(0, ccmr, 0),
            ts::TI1FP1 | ts::TI2FP2 => {
                let index = (trigger - ts::TI1FP1) as usize;
                input_check(index, ccmr, ccer)?;
                // Section 18.3.18: both edges do "not have any effect in gated
                // mode", which leaves the level open.
                if mode == sms::GATED && ccer & ccnp(index + 1) != 0 {
                    return refuse("timer gated mode with both edges of its trigger (CCxNP)");
                }
                Ok(())
            }
            ts::ETRF if self.caps.smcr & ECE != 0 => Ok(()),
            _ if self.caps.trigger(trigger).is_some() => Ok(()),
            _ => refuse("a reserved TIMx_SMCR TS value"),
        }
    }
}

/// Whether a channel captures from TRC, with CCxS = 11 and CCxE set.
fn captures_trc(ccmr: [u32; 3], ccer: u32) -> bool {
    (1..=4).any(|n| ccmr[(n - 1) / 2] >> ccmr_shift(n) & CC1S == 0b11 && ccer & cce(n) != 0)
}

/// Whether channel `n` is an output with OCxCE set in `ccmr`, the TIMx_CCMRx.
fn clearable(ccmr: [u32; 3], n: usize) -> bool {
    let channel = ccmr[(n - 1) / 2] >> ccmr_shift(n);
    channel & CC1S == 0 && channel & OC1CE != 0
}

/// Whether channel `n` is an output with OCxFE set in `ccmr`, the TIMx_CCMRx.
fn fast(ccmr: [u32; 3], n: usize) -> bool {
    let channel = ccmr[(n - 1) / 2] >> ccmr_shift(n);
    channel & CC1S == 0 && channel & OC1FE != 0
}

/// Whether ETR can clock or trigger the counter with `cr1` and `smcr`.
fn check_external(cr1: u32, smcr: u32) -> Result<(), PeripheralFault> {
    let (mode, triggers) = (sms_of(smcr), ts_of(smcr) == ts::ETRF);
    let what = if smcr & ETPS != 0 && (smcr & ETF != 0 || cr1 & CKD != 0) {
        // The filter comes after the prescaler, whose output's level is
        // unknown.
        "the timer's ETR with its prescaler and a filter or CKD (TIMx_SMCR ETPS, ETF)"
    } else if smcr & ECE != 0
        && (mode == sms::EXTERNAL_CLOCK
            || sms::is_encoder(mode)
            || mode != sms::DISABLED && triggers)
    {
        // Section 18.4.3: "It is possible to simultaneously use external clock
        // mode 2 with the following slave modes: reset mode, gated mode and
        // trigger mode. Nevertheless, TRGI must not be connected to ETRF".
        "timer external clock mode 2 with another external clock or ETRF as the trigger"
    } else if mode == sms::GATED && triggers && smcr & ETPS != 0 {
        "timer gated mode with a prescaled ETR (TIMx_SMCR ETPS)"
    } else {
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}

/// Whether TI1 and TI2 can go to an encoder with `cr1`, `ccmr` and `ccer`.
fn encoder_check(cr1: u32, ccmr: [u32; 3], ccer: u32) -> Result<(), PeripheralFault> {
    input_check(0, ccmr, ccer)?;
    input_check(1, ccmr, ccer)?;
    // Section 18.3.15: "CC1NP and CC2NP must be kept cleared", and "the counter
    // just counts continuously between 0 and the auto-reload value".
    let what = if ccer & (ccnp(1) | ccnp(2)) != 0 {
        "timer encoder mode with TIMx_CCER CC1NP or CC2NP set"
    } else if cr1 & CMS != 0 {
        "timer encoder mode with centre-aligned counting (TIMx_CR1 CMS)"
    } else {
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}

/// Whether TIx, of channel `index`, can go to the slave mode controller, with
/// CCxP and CCxNP as in `ccer`. A channel that captures is checked for that too
/// (see [`Regs::channels_check`]).
fn input_check(index: usize, ccmr: [u32; 3], ccer: u32) -> Result<(), PeripheralFault> {
    let n = index + 1;
    let channel = ccmr[0] >> ccmr_shift(n);
    let what = if channel & CC1S == 0 && channel & (0xFF | OC1M_3) != 0 {
        // The filter of TIx has the bits of OCxM and OCxCE.
        "a timer's trigger from the input of a channel set up as an output (TIMx_CCMR1)"
    } else if ccer & ccnp(n) != 0 && ccer & ccp(n) == 0 {
        "the reserved TIMx_CCER CCxNP, CCxP value 10"
    } else {
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}
