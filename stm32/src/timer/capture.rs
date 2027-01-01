//! Captures at the edges of a clock, such as one of RCC's on TI1.
//!
//! A clock has more edges than there is anything to do at. The timer counts
//! them when it catches up, and of the captures since then it makes the ones
//! that leave a trace: the first, which sets CCxIF, the second, which sets
//! CCxOF, and the last, which CCRx keeps. It wakes at an edge only if the
//! capture there requests the interrupt or the DMA, or pulses TRGO.
//!
//! A filter needs each edge, so with ICxF or CKD set the channel follows the
//! clock as it follows a pin.

use super::line::Stretch;
use super::*;

/// The fault of a clock that is too fast to capture. The manuals have the input
/// resynchronised to the timer's clock (RM0490 rev 6 section 18.3.4), which
/// then does not see each level.
const TOO_FAST: PeripheralFault = PeripheralFault::Unmodelled {
    what: "a timer's input capture of a clock whose half period is shorter than a cycle of the \
           timer's clock",
};

impl Regs {
    /// Whether channel `index`, which captures, takes the changes of its input
    /// as they come.
    fn is_unfiltered(&self, index: usize) -> bool {
        self.ti_of(index).is_some_and(|ti| self.sampling_of(ti, 1) == Sampling::DIRECT)
    }

    /// Whether channel `index`, which captures, counts the edges of its input
    /// while that is a clock, rather than wake at each.
    pub(super) fn counts_edges(&self, index: usize, cx: &BusCx) -> bool {
        let Some(net) = self.channels[index].line.net() else { return false };
        let wave = cx.nets.wave(net);
        self.is_unfiltered(index) && (wave.clock().is_none() || wave.edges().is_some())
    }

    /// Whether every capture of channel `index` does something, and not only
    /// the first until CCxIF is clear again.
    fn acts_at_each_capture(&self, index: usize) -> bool {
        let pulses = |trigger: &TriggerOutput| trigger.mode(self.cr2) == mms::COMPARE_PULSE;
        self.dier & ccde(index + 1) != 0 || index == 0 && self.triggers.iter().any(pulses)
    }

    /// The edges of `wave` that channel `index` counts, if it is a clock.
    fn active_edges(&self, index: usize, wave: Wave) -> Option<Edges> {
        match [true, false].map(|high| self.is_active_edge(index, high)) {
            [true, true] => wave.edges(),
            [rises, _] => wave.edges_to(if rises { Level::High } else { Level::Low }),
        }
    }

    /// Count the edges that channel `index`'s input has had up to `now`, if it
    /// was a clock, and return the captures to make: when, and whether the edge
    /// rises.
    pub(super) fn count_edges(&mut self, index: usize, now: Time, cx: &BusCx) -> Vec<(Time, bool)> {
        if !self.is_unfiltered(index) {
            return Vec::new();
        }
        let stretch = self.channels[index].line.clock_pass(now, cx);
        let Some(Stretch { wave, from, to }) = stretch else { return Vec::new() };
        let edges = self.active_edges(index, wave).expect("a clock between clear levels");
        let every = u64::from(self.capture_prescaler(index));
        // With CAPOV a capture depends on when the one before it was.
        let each = self.acts_at_each_capture(index) || self.cr1 & CAPOV != 0;
        let channel = &mut self.channels[index];
        let before = u64::from(channel.events);
        let counted = before + edges.between(from, to);
        channel.events = (counted % every) as u32;
        channel.high = wave.at(to) == Level::High;
        channel.filter = Filter::new(wave.at(to));
        let captures = counted / every;
        let first = if each { captures } else { captures.min(2) };
        (1..=first)
            .chain((captures > first).then_some(captures))
            .filter_map(|capture| {
                let time = edges.nth_after(from, capture * every - before)?;
                Some((time, wave.at(time) == Level::High))
            })
            .collect()
    }

    /// The clock that channel `index`, which captures, counts the edges of now.
    fn counted_clock(&self, index: usize, cx: &BusCx) -> Option<Wave> {
        let wave = cx.nets.wave(self.channels[index].line.net()?);
        (self.is_unfiltered(index) && wave.edges().is_some()).then_some(wave)
    }

    /// Whether a channel counts the edges of a clock.
    pub(super) fn captures_a_clock(&self, cx: &BusCx) -> bool {
        self.capturing().any(|index| self.counted_clock(index, cx).is_some())
    }

    /// Fault if a channel captures at the edges of a clock that is too fast.
    pub(super) fn captured_clocks_check(&self, cx: &mut BusCx) {
        // The half period is rounded down to the picosecond too.
        let cycle =
            u128::from(self.timer_clock(cx)) * 1_000_000_000_000 / u128::from(cx.clock.hz());
        let clocks = self.capturing().filter_map(|index| self.counted_clock(index, cx)?.clock());
        if clocks.into_iter().any(|clock| u128::from(clock.half_period().as_ps()) < cycle) {
            cx.fault(TOO_FAST);
        }
    }

    /// The cycle of the next capture at an edge of a clock that requests
    /// something.
    pub(super) fn next_capture(&self, cx: &BusCx) -> Option<u64> {
        let requests = |index: usize| {
            let n = index + 1;
            self.dier & ccie(n) != 0 && self.sr & ccif(n) == 0 || self.acts_at_each_capture(index)
        };
        let captures = self.capturing().filter(|&index| requests(index)).filter_map(|index| {
            let edges = self.active_edges(index, self.counted_clock(index, cx)?)?;
            let left = self.capture_prescaler(index) - self.channels[index].events;
            edges.nth_after(cx.time(), left.into())
        });
        captures.min().map(|time| cx.clock.edge_at_or_after(time))
    }

    /// Refuse a write that `changes` the source of TIx, by `index` from 0,
    /// while a channel captures from it or the slave mode controller uses it.
    /// The manuals do not say what the change does to the capture.
    ///
    /// A revision B STM32G071 takes a change of TIMx_TISEL as a change of the
    /// input: from COMP1's output, low, to PA6, high, TIM3 captures at a rising
    /// edge, and back at a falling one. The model refuses the change still, as
    /// most of the other sources are clocks, with which it was not measured.
    pub(super) fn ti_free_check(&self, index: usize, changes: bool) -> Result<(), PeripheralFault> {
        if !changes {
            return Ok(());
        }
        let what = if self.capturing().any(|channel| self.ti_of(channel) == Some(index)) {
            match index {
                0 => {
                    "a change of a timer's TI1 source (TIMx_TISEL or TIMx_OR) while a channel \
                     captures from it"
                }
                _ => {
                    "a change of a timer's TI2 to TI4 source (TIMx_TISEL) while a channel captures \
                     from it"
                }
            }
        } else if self
            .slave
            .inputs
            .iter()
            .any(|input| input.used && input.source == slave::Source::Channel(index))
        {
            "a change of a timer's TIx source (TIMx_TISEL or TIMx_OR) while the slave mode \
             controller uses it"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }
}
