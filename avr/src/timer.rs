//! What the 8-bit and 16-bit Timer/Counters share: the counter and its
//! waveform generation modes, the prescaler, the interrupt flags, the
//! compare outputs and the external clock on pin Tn.
//!
//! The 8-bit Timer/Counter0 (DS40002061B chapter 15) and the 16-bit
//! Timer/Counter1 (chapter 16) differ in the width of the counter, the
//! modes WGM selects, the place of the WGM and FOC bits, the input capture
//! and the 16-bit registers. The rest is described in the same words, and
//! is here: [`Timer`] does the counting, and `timer8.rs` and `timer16.rs`
//! put registers around it.
//!
//! The timer is not stepped every cycle. It records the cycle up to which
//! it has counted, catches up when a register is accessed, and can say at
//! which cycle it will next raise an interrupt flag or change a compare
//! output. A count from Tn catches up the same way, from the history of the
//! pin. Where Tn carries a clock, its edges are counted by arithmetic, and
//! the timer has nothing to do at each.
//!
//! The timing follows the timing diagrams of sections 15.8 and 16.10: a flag
//! is raised by the count that leaves the value that raises it. A compare
//! flag is raised by the count after the match, TOVn by the count from MAX,
//! from TOP or from BOTTOM as the mode says. The compare registers take
//! their buffers with the count from TOP or BOTTOM. Writing TCNTn blocks a
//! compare match, and the match with TOP, on the count that follows
//! (sections 15.5.2 and 16.7.2), as reset does. A compare match changes OCnx
//! on the count that raises its flag. A flag raised at one clock edge is
//! seen by the interrupt logic from the next edge on.
//!
//! Where the datasheet says nothing, the model follows Microchip's simulator
//! core for the ATmega168P (see the `microsim-mchp` crate): reset blocks a
//! compare match on the first count, as a write to TCNTn does. With OCRnx at
//! its reset value of 0, starting the timer raises no compare flag until the
//! counter comes round to 0 again. Stopping and restarting the timer does
//! not block one.
// TODO: confirm on hardware.

use std::collections::VecDeque;
use std::ops::Bound;

use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::net::{Change, Drive, DriverId, Edges, InputId, Level, NetId};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use crate::adc::Trigger;
use crate::gpio::sample_time;
use crate::{Shared, power};

// Bits of TIFRn and TIMSKn, sections 15.9.6 and 16.11.9, and Atmel-7766J
// section 14.10.19.
pub const TOV: u8 = 1 << 0;
pub const OCFA: u8 = 1 << 1;
pub const OCFB: u8 = 1 << 2;
pub const OCFC: u8 = 1 << 3;
pub const ICF: u8 = 1 << 5;

/// The clock select bits, CSn2:0, in TCCRnB.
pub const CS: u8 = 0b111;

/// What a value of CSn2:0 selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockSelect {
    /// No clock: the counter stands still.
    Stopped,
    /// The prescaler's output, a count every so many cycles.
    Divided(u64),
    /// The edges of Tn, the rising ones or the falling ones.
    Tn { rising: bool },
}

/// The clocks of Timer/Counter0 and the 16-bit timers, tables 15-9 and
/// 16-5.
pub const SYNCHRONOUS_CLOCKS: [ClockSelect; 8] = {
    use ClockSelect::*;
    [
        Stopped,
        Divided(1),
        Divided(8),
        Divided(64),
        Divided(256),
        Divided(1024),
        Tn { rising: false },
        Tn { rising: true },
    ]
};

/// The clocks of Timer/Counter2, from its own prescaler, table 18-9.
pub const TIMER2_CLOCKS: [ClockSelect; 8] = {
    use ClockSelect::*;
    [
        Stopped,
        Divided(1),
        Divided(8),
        Divided(32),
        Divided(64),
        Divided(128),
        Divided(256),
        Divided(1024),
    ]
};

/// What GTCCR tells a timer whose prescaler is held in reset from
/// [`BusCx::cycle`] on (TSM).
pub(crate) const HOLD_PRESCALER: Signal = Signal { number: 2, data: [0; 2] };
/// What it tells one whose prescaler starts again from 0 then: it was reset, or
/// is held no longer.
pub(crate) const RESET_PRESCALER: Signal = Signal { number: 3, data: [0; 2] };

/// The cycles of the CPU's clock from the first edge that sees a count of an
/// asynchronous timer to the one from which the CPU reads what the count did,
/// in TIFRn and TCNTn. Its interrupt logic sees a flag from the edge after.
///
/// DS40002211A section 20.8 and DS40002061B section 18.9: "the
/// synchronization of the Interrupt Flags for the asynchronous timer takes
/// three processor cycles plus one timer cycle". The timer cycle is that of the
/// count after the one that matches, which raises a compare flag in any timer.
/// That TCNTn takes as long is the model's: the datasheets say only that it is
/// read "through a register synchronized to the internal I/O clock domain".
pub const SYNCHRONISED_AFTER: u64 = 3;

/// The clock that an asynchronous timer counts, clkT2S from TOSC1, and the
/// time after which its prescaler counts the rising edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tosc {
    pub rises: Edges,
    pub prescaler_from: Time,
}

/// The edges from the one at which the synchroniser sees an edge on Tn to
/// the count it makes.
///
/// Section 17.3: Tn is sampled as ICPn is, and "the synchronization and
/// edge detector logic introduces a delay of 2.5 to 3.5 system clock cycles
/// from an edge has been applied to the T1/T0 pin to the counter is
/// updated". From the synchroniser's sample, half a cycle before an edge,
/// that is two edges more. DS40002211A section 18.3 says the same of the
/// ATmega2560's Tn.
const COUNT_DELAY: u64 = 2;

/// A timer that counts Tn while GTCCR halts it.
// TODO: measure on hardware whether it counts.
const HALTED_TN: PeripheralFault = PeripheralFault::Undefined {
    what: "a timer that counts Tn while GTCCR halts it (TSM, TCCRnB CSn)",
};

/// What reports Tn at an unclear level.
const BY_TN: &str = "a timer's external clock";

/// Where the counter's TOP comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Top {
    /// MAX: normal mode.
    Max,
    /// 0x00FF, 0x01FF or 0x03FF: the PWM modes of 8, 9 and 10 bits.
    Fixed(u16),
    /// OCRnA.
    OcrA,
    /// ICRn, where the input capture is off.
    Icr,
}

/// How the counter counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slope {
    /// Up to TOP, then from BOTTOM again.
    Single,
    /// Up to TOP and down to BOTTOM: the phase correct modes.
    Dual,
}

/// When the compare registers take the values in their buffers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Update {
    /// They are not buffered: the modes other than PWM.
    Immediate,
    /// With the count that leaves TOP.
    Top,
    /// With the count that leaves BOTTOM, or that clears the counter from
    /// TOP in fast PWM mode.
    Bottom,
}

/// Where TOVn is set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Overflow {
    /// With the count from MAX to 0.
    Max,
    /// With the count from TOP to BOTTOM.
    Top,
    /// With the count that leaves BOTTOM.
    Bottom,
}

/// A waveform generation mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mode {
    pub top: Top,
    pub slope: Slope,
    pub update: Update,
    pub overflow: Overflow,
    /// Whether COMnA1:0 = 1 toggles OCnA on a compare match in this PWM
    /// mode, where TOP is not fixed (tables 15-3, 15-4, 16-2 and 16-3).
    pub toggles_a: bool,
}

impl Mode {
    /// Normal mode, mode 0 of either width.
    pub const NORMAL: Mode = Mode {
        top: Top::Max,
        slope: Slope::Single,
        update: Update::Immediate,
        overflow: Overflow::Max,
        toggles_a: false,
    };

    /// The mode WGM02:0 of an 8-bit timer selects (table 15-8). Modes 4 and
    /// 6 are reserved.
    pub fn of_8_bits(wgm: u8) -> Result<Mode, PeripheralFault> {
        use Overflow as O;
        use Slope::*;
        use Top::*;
        use Update as U;
        let (top, slope, update, overflow) = match wgm {
            0 => (Max, Single, U::Immediate, O::Max),
            1 => (Fixed(0xFF), Dual, U::Top, O::Bottom),
            2 => (OcrA, Single, U::Immediate, O::Max),
            // TOP is MAX: the overflow comes with the count from both.
            3 => (Fixed(0xFF), Single, U::Bottom, O::Top),
            5 => (OcrA, Dual, U::Top, O::Bottom),
            7 => (OcrA, Single, U::Bottom, O::Top),
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved waveform generation mode of an 8-bit timer (WGMn2:0)",
                });
            }
        };
        Ok(Mode { top, slope, update, overflow, toggles_a: matches!(wgm, 5 | 7) })
    }

    /// The mode WGMn3:0 of a 16-bit timer selects (table 16-4). Mode 13 is
    /// reserved.
    pub fn of_16_bits(wgm: u8) -> Result<Mode, PeripheralFault> {
        use Overflow as O;
        use Slope::*;
        use Top::*;
        use Update as U;
        let fixed = |bits: u8| Fixed((1u16 << bits) - 1);
        let (top, slope, update, overflow) = match wgm {
            0 => (Max, Single, U::Immediate, O::Max),
            1..=3 => (fixed(7 + wgm), Dual, U::Top, O::Bottom),
            4 => (OcrA, Single, U::Immediate, O::Max),
            5..=7 => (fixed(3 + wgm), Single, U::Bottom, O::Top),
            8 => (Icr, Dual, U::Bottom, O::Bottom),
            9 => (OcrA, Dual, U::Bottom, O::Bottom),
            10 => (Icr, Dual, U::Top, O::Bottom),
            11 => (OcrA, Dual, U::Top, O::Bottom),
            12 => (Icr, Single, U::Immediate, O::Max),
            14 => (Icr, Single, U::Bottom, O::Top),
            15 => (OcrA, Single, U::Bottom, O::Top),
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "the reserved waveform generation mode 13 (WGMn)",
                });
            }
        };
        Ok(Mode { top, slope, update, overflow, toggles_a: matches!(wgm, 9 | 11 | 14 | 15) })
    }

    /// Whether this is a PWM mode, with the compare registers buffered.
    pub fn pwm(self) -> bool {
        self.update != Update::Immediate
    }
}

// What a count does besides raising flags, in the bits above them.
/// The count clears the counter from TOP in fast PWM mode, which sets or
/// clears the outputs (tables 15-3 and 16-2).
const BOTTOM: u16 = 1 << 8;
/// The count goes down.
const DOWN: u16 = 1 << 9;
/// The counter of a PWM mode, past TOP, wrapped from MAX to 0.
const WRAPPED: u16 = 1 << 10;
/// The counter of a dual-slope mode is at BOTTOM where TOP is 0 too.
const TOP_AT_BOTTOM: u16 = 1 << 11;
/// The counter reaches TOP in OCRnA while compare unit A is off.
const TOP_UNCOMPARED: u16 = 1 << 12;

/// The counter itself, separate from the bookkeeping, so that the same code
/// advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
pub struct Counter {
    pub tcnt: u16,
    /// MAX: 0xFF or 0xFFFF.
    pub max: u16,
    /// The compare registers the counter is compared with.
    pub ocr: [u16; 3],
    /// The compare registers' buffers, which the CPU writes in PWM modes.
    pub buffer: [u16; 3],
    /// The compare units there are.
    pub channels: usize,
    pub icr: u16,
    pub mode: Mode,
    /// The counter counts down.
    pub down: bool,
    /// TCNTn was written, or the timer reset, so the next count ignores
    /// compare matches. It does not ignore BOTTOM, as in Microchip's
    /// simulator.
    pub block_compare: bool,
    /// The compare units whose compare function is off, one bit each, as
    /// Timer/Counter2's are while a write of OCR2x or TCNT2 waits for TOSC1
    /// (DS40002211A section 20.8).
    pub compares_off: u8,
}

impl Counter {
    /// TOP, where it is not MAX.
    fn top(&self) -> Option<u16> {
        match self.mode.top {
            Top::Max => None,
            Top::Fixed(top) => Some(top),
            Top::OcrA => Some(self.ocr[0]),
            Top::Icr => Some(self.icr),
        }
    }

    /// Count once and return what the count does: the flags it raises, and
    /// [`BOTTOM`], [`DOWN`] and [`WRAPPED`].
    fn tick(&mut self) -> u16 {
        let value = self.tcnt;
        let compare = !std::mem::take(&mut self.block_compare);
        let mut events = 0;
        if compare {
            for (x, &ocr) in self.ocr[..self.channels].iter().enumerate() {
                if value == ocr && self.compares_off & 1 << x == 0 {
                    events |= u16::from(OCFA << x);
                }
            }
        }
        let at_top = compare && self.top() == Some(value);
        if at_top && self.mode.top == Top::OcrA && self.compares_off & 1 != 0 {
            events |= TOP_UNCOMPARED;
        }
        if at_top && self.mode.top == Top::Icr {
            events |= u16::from(ICF);
        }
        let mode = self.mode;
        let up = if value == self.max { 0 } else { value + 1 };
        let mut update = false;
        match mode.slope {
            Slope::Single => {
                self.tcnt = if at_top { 0 } else { up };
                if at_top && mode.pwm() {
                    events |= BOTTOM;
                    update = mode.update == Update::Bottom;
                    if mode.overflow == Overflow::Top {
                        events |= u16::from(TOV);
                    }
                }
            }
            Slope::Dual => {
                if value == 0 {
                    if self.top() == Some(0) {
                        events |= TOP_AT_BOTTOM;
                    }
                    self.down = false;
                    events |= u16::from(TOV);
                    update = mode.update == Update::Bottom;
                } else if !self.down && at_top {
                    self.down = true;
                    update = mode.update == Update::Top;
                }
                self.tcnt = if self.down { value - 1 } else { up };
                if self.down {
                    events |= DOWN;
                }
            }
        }
        if update {
            self.ocr = self.buffer;
        }
        if value == self.max && self.tcnt == 0 {
            if mode.overflow == Overflow::Max {
                events |= u16::from(TOV);
            } else if !at_top {
                events |= WRAPPED;
            }
        }
        events
    }

    /// Counts until the counter holds a value at which the following count
    /// does something other than add or take away one.
    fn quiet(&self) -> u64 {
        let value = self.tcnt;
        // BOTTOM, in the dual-slope modes, counts in either direction.
        if self.block_compare || value == 0 && self.mode.slope == Slope::Dual {
            return 0;
        }
        // TOP counts too on the way down, from past it, where ICRn is TOP
        // and raises ICFn there.
        let targets = self.ocr[..self.channels].iter().copied().chain(self.top());
        let quiet = if self.down {
            let below = targets.filter(|&target| target <= value).map(|target| value - target);
            below.fold(value, u16::min)
        } else {
            let above = targets.filter(|&target| target >= value).map(|target| target - value);
            above.fold(self.max.saturating_sub(value), u16::min)
        };
        u64::from(quiet)
    }

    /// Count `ticks` times, calling `act(events, n)` for the n-th count
    /// (starting at 1) whenever it does more than count. Stops early when
    /// `act` returns false. Runs of counts where nothing happens are
    /// skipped in one step.
    fn advance(&mut self, ticks: u64, mut act: impl FnMut(u16, u64) -> bool) {
        let mut done = 0;
        while done < ticks {
            let quiet = self.quiet();
            if quiet > 0 {
                let skip = quiet.min(ticks - done);
                if self.down {
                    self.tcnt -= skip as u16;
                } else {
                    self.tcnt += skip as u16;
                }
                done += skip;
            } else {
                let events = self.tick();
                done += 1;
                if events & !DOWN != 0 && !act(events, done) {
                    return;
                }
            }
        }
    }
}

/// Counts from Tn that its edge detector has seen and that are yet to come.
#[derive(Clone, Copy, Debug)]
enum Counts {
    /// One, at an edge of the CPU's clock.
    One(u64),
    /// Those of the first `count` edges after `after` of a clock on Tn.
    Clock { edges: Edges, after: Time, count: u64 },
}

impl Counts {
    /// How many there are.
    fn count(self) -> u64 {
        match self {
            Counts::One(_) => 1,
            Counts::Clock { count, .. } => count,
        }
    }

    /// How many are at or before `cycle`.
    fn due(self, cycle: u64, clock: &Clock) -> u64 {
        match self {
            Counts::One(at) => u64::from(at <= cycle),
            Counts::Clock { edges, after, count } => {
                let seen = cycle.checked_sub(COUNT_DELAY);
                let until = seen.map_or(Time::ZERO, |edge| sample_time(clock, edge));
                edges.between(after, until).min(count)
            }
        }
    }

    /// The cycle of the `n`-th, counting from 1.
    fn nth(self, n: u64, clock: &Clock) -> u64 {
        match self {
            Counts::One(at) => at,
            Counts::Clock { edges, after, .. } => {
                let time = edges.nth_after(after, n).expect("the edge detector saw the edge");
                edge_seeing(clock, time) + COUNT_DELAY
            }
        }
    }

    /// What is left after the first `n`, if anything is.
    fn skip(self, n: u64) -> Option<Counts> {
        match self {
            Counts::Clock { edges, after, count } if n < count => {
                let after = edges.nth_after(after, n)?;
                Some(Counts::Clock { edges, after, count: count - n })
            }
            _ => None,
        }
    }
}

/// What a timer's compare matches A clock, such as the USI.
#[derive(Clone, Copy, Debug)]
struct Matches {
    /// The net that changes at each match, and the one that is high while
    /// something counts them.
    wired: Trigger,
    /// Whether the first net is high.
    high: bool,
    /// The edge of the next match, as of when the timer last looked.
    next: Option<u64>,
}

/// The counting part of a Timer/Counter of either width: the counter, its
/// clock, its interrupt flags, its compare outputs and its external clock.
#[derive(Clone, Debug)]
pub struct Timer {
    pub counter: Counter,
    /// TCCRnA: COMnx in bits 7 to 2, two bits a unit, and the low WGM bits.
    pub tccra: u8,
    /// CSn2:0.
    pub cs: u8,
    /// What each value of CSn2:0 selects.
    clocks: &'static [ClockSelect; 8],
    /// Whether the prescaler is the timer's own, which stands while the timer
    /// is stopped, rather than one that runs freely from reset.
    own_prescaler: bool,
    /// The cycle from which the prescaler counts: of clkI/O where the timer
    /// shares it, and of the timer's own clock where it does not.
    prescaler_from: u64,
    /// Whether GTCCR holds the prescaler in reset, which halts the timer.
    held: bool,
    /// How many cycles the prescaler has counted that the timer has not, whose
    /// clock a power reduction register stopped.
    prescaler_lead: u64,
    /// Whether a power reduction register has stopped the timer's clock.
    stopped: bool,
    pub timsk: u8,
    pub tifr: u8,
    /// The flags there are, which are TIMSKn's bits too.
    pub flags: u8,
    /// The COMnx bits there are in TCCRnA.
    pub com: u8,
    /// For each bit of TIFRn, the cycle at which its flag was raised.
    pub raised_at: [u64; 6],
    /// The cycle up to which the counter has been advanced.
    pub synced: u64,
    /// The OCnx registers, one bit per compare unit (sections 15.6 and
    /// 16.8).
    oc: u8,
    /// The driver of each compare unit's net to its pin, for those that
    /// have a pin.
    outputs: [Option<DriverId>; 3],
    /// What each output's driver was last asked to do.
    driven: [Drive; 3],
    /// What the counter did that the datasheet does not cover, for the next
    /// catch-up to fault with.
    pub undefined: Option<PeripheralFault>,
    /// The input that reads Tn, the external clock pin, where the chip has
    /// one.
    tn: Option<InputId>,
    /// Tn's level as its edge detector last saw it, at edge `tn_detected`.
    tn_high: bool,
    /// When the chip went into a sleep mode that stops clkI/O, while it is in
    /// one.
    slept: Option<Time>,
    /// When it last woke from one.
    woken: Time,
    /// The edge up to which Tn's edge detector has run.
    tn_detected: u64,
    /// The counts from Tn that are due, in order.
    tn_counts: VecDeque<Counts>,
    /// The flags that trigger the ADC, each with what it is wired to.
    triggers: Vec<(u8, Trigger)>,
    /// The flags whose trigger is driven high.
    triggering: u8,
    /// What counts the compare matches A, if anything can.
    matches: Option<Matches>,
    /// The clock of an asynchronous timer, Timer/Counter2 with AS2 set, while
    /// it has one.
    pub tosc: Option<Tosc>,
    /// For an asynchronous timer, the edge from which the CPU reads the last
    /// count in TCNTn, and what it read before it.
    shown: Option<(u64, u16)>,
    /// For an asynchronous timer, the edge until which the CPU reads TCNTn as
    /// it was before a sleep mode, and that value.
    frozen: Option<(u64, u16)>,
    /// An asynchronous timer runs in a sleep mode that stops clkI/O, in which
    /// a flag requests its interrupt only after the following rise of TOSC1.
    pub tosc_asleep: bool,
}

impl Timer {
    /// A timer at reset, in normal mode, counting up to `max` from the
    /// `clocks` CSn2:0 selects, with `channels` compare units, the input
    /// capture flag where `capture` says, its external clock read by `tn`
    /// where it has one and its compare outputs driven by `outputs`.
    pub fn new(
        max: u16,
        clocks: &'static [ClockSelect; 8],
        channels: usize,
        capture: bool,
        tn: Option<InputId>,
        outputs: [Option<DriverId>; 3],
    ) -> Self {
        let counter = Counter {
            tcnt: 0,
            max,
            ocr: [0; 3],
            buffer: [0; 3],
            channels,
            icr: 0,
            mode: Mode::NORMAL,
            down: false,
            block_compare: true,
            compares_off: 0,
        };
        let compare_flags = (0..channels).fold(0, |flags, x| flags | OCFA << x);
        Timer {
            counter,
            tccra: 0,
            cs: 0,
            clocks,
            own_prescaler: false,
            prescaler_from: 0,
            held: false,
            prescaler_lead: 0,
            stopped: false,
            timsk: 0,
            tifr: 0,
            flags: TOV | if capture { ICF } else { 0 } | compare_flags,
            com: (0..channels).fold(0, |com, x| com | 0b11 << (6 - 2 * x)),
            raised_at: [0; 6],
            synced: 0,
            slept: None,
            woken: Time::ZERO,
            oc: 0,
            outputs,
            driven: [Drive::HighZ; 3],
            undefined: None,
            tn,
            tn_high: false,
            tn_detected: 0,
            tn_counts: VecDeque::new(),
            triggers: Vec::new(),
            triggering: 0,
            matches: None,
            tosc: None,
            shown: None,
            frozen: None,
            tosc_asleep: false,
        }
    }

    /// The timer with `triggers`, flags that trigger the ADC, each with what
    /// it is wired to.
    pub fn with_triggers(mut self, triggers: Vec<(u8, Trigger)>) -> Self {
        self.triggers = triggers;
        self
    }

    /// The timer with `matches`, what its compare matches A clock.
    pub fn with_matches(mut self, matches: Option<Trigger>) -> Self {
        self.matches = matches.map(|wired| Matches { wired, high: false, next: None });
        self
    }

    /// The net that says whether something counts the compare matches A.
    pub fn matches_selected(&self) -> Option<NetId> {
        self.matches.map(|matches| matches.wired.selected)
    }

    /// Change the net of the compare matches A if one has come, and look for
    /// the next while something counts them. The timer wakes at each.
    ///
    /// The timer must have caught up to `cx.cycle`.
    pub fn matches_drive(&mut self, cx: &mut BusCx) {
        let Some(Matches { wired, high, next }) = self.matches else { return };
        let came = next.is_some_and(|at| at <= self.synced);
        if came {
            cx.drive(wired.driver, if high { Drive::Low } else { Drive::High });
        }
        let counted = cx.nets.level(wired.selected) == Level::High;
        let next = counted.then(|| self.next_raise(u16::from(OCFA), cx)).flatten();
        self.matches = Some(Matches { wired, high: high != came, next });
    }

    /// Whether the ADC follows `flag` and it is clear, so that its rise
    /// matters at the cycle it comes.
    pub fn awaits_trigger(&self, flag: u8, cx: &BusCx) -> bool {
        let followed = |trigger: &Trigger| cx.nets.level(trigger.selected) == Level::High;
        let mut triggers = self.triggers.iter();
        triggers.any(|(trigger, wired)| *trigger == flag && followed(wired))
            && self.tifr & flag == 0
    }

    /// The nets that say whether the ADC follows each of the timer's triggers.
    pub fn trigger_selects(&self) -> impl Iterator<Item = NetId> + '_ {
        self.triggers.iter().map(|(_, wired)| wired.selected)
    }

    /// Drive the nets of the ADC's triggers as their flags are now.
    pub fn triggers_drive(&mut self, cx: &mut BusCx) {
        for &(flag, wired) in &self.triggers {
            let set = self.tifr & flag != 0;
            if set != (self.triggering & flag != 0) {
                cx.drive(wired.driver, if set { Drive::High } else { Drive::Low });
                self.triggering ^= flag;
            }
        }
    }

    /// The timer with a prescaler of its own, Timer/Counter2's (DS40002211A
    /// section 20.9), which stands while the timer is stopped and starts as
    /// a clock is selected.
    ///
    /// Section 20.9 does not say that it runs freely, as section 18.2 does of
    /// the prescaler of the other timers. On an ATmega2560 on an Elegoo Mega
    /// 2560 board (`tests/firmware/timing.c`) the first count at clk/1024
    /// comes 1024 cycles after the clock is selected, however long the timer
    /// was stopped before. Whether the prescaler starts again as one divided
    /// clock is changed for another is not measured, so that faults.
    // TODO: measure on hardware a change from one divided clock to another.
    pub fn with_own_prescaler(mut self) -> Self {
        self.own_prescaler = true;
        self
    }

    /// What CSn2:0 selects.
    fn clock(&self) -> ClockSelect {
        self.clocks[usize::from(self.cs & CS)]
    }

    /// Whether the counter counts edges on Tn.
    pub fn external(&self) -> bool {
        matches!(self.clock(), ClockSelect::Tn { .. })
    }

    /// Tn's net, while the counter counts its edges.
    pub fn tn_net(&self, cx: &BusCx) -> Option<NetId> {
        self.tn.filter(|_| self.external()).map(|tn| cx.nets.input_net(tn))
    }

    /// The edges of Tn that count from now on, if it reads a clock whose edges
    /// follow from here.
    fn tn_clock(&self, cx: &BusCx) -> Option<Edges> {
        let tn = self.tn.filter(|_| self.external())?;
        let (times, _) = cx.nets.reading_wave_at(tn, sample_time(cx.clock, self.tn_detected));
        // What the edge detector has yet to see may be another wave already.
        if times.end == Time::MAX { self.tn_edges(tn, self.tn_detected, cx) } else { None }
    }

    /// The edge at which the edge detector sees the next change of Tn, if there
    /// is one: one that it has yet to see, or that a clock is to have.
    fn tn_seen(&self, cx: &BusCx) -> Option<u64> {
        let tn = self.tn.filter(|_| self.external())?;
        let after = Bound::Excluded(sample_time(cx.clock, self.tn_detected));
        let change = cx.nets.reading_changes_in(tn, (after, Bound::Unbounded)).next()?;
        // A clock that has stopped has no time yet for its next edge.
        let stopped = cx.clock.stopped().is_some();
        Some(if stopped { self.tn_detected + 1 } else { edge_seeing(cx.clock, change.time) })
    }

    /// The edges that count of the clock Tn reads at edge `tn_detected`, if the
    /// edge detector sees every one up to edge `to` that the clock has by then.
    ///
    /// Each half period has to be longer than every cycle, as section 17.3
    /// says. The clock has to have run for one, as what Tn read before may have
    /// changed just before its first edge.
    fn tn_edges(&self, tn: InputId, to: u64, cx: &BusCx) -> Option<Edges> {
        let from = self.tn_detected;
        let (times, wave) = cx.nets.reading_wave_at(tn, sample_time(cx.clock, from));
        let half = wave.clock()?.half_period();
        let settled = sample_time(cx.clock, from).as_ps() - times.start.as_ps() >= half.as_ps();
        let sampled = half > cx.clock.longest_cycle(from.saturating_sub(1), to + 1);
        let rising = self.clock() == ClockSelect::Tn { rising: true };
        let level = if rising { Level::High } else { Level::Low };
        wave.edges_to(level).filter(|_| settled && sampled)
    }

    /// CPU cycles per count, or `None` while the timer is stopped, halted,
    /// counts Tn or counts TOSC1.
    fn division(&self) -> Option<u64> {
        match self.clock() {
            ClockSelect::Divided(division) if !self.held && self.tosc.is_none() => Some(division),
            _ => None,
        }
    }

    /// The rising edges of TOSC1 per count and the clock, while an
    /// asynchronous timer counts them.
    fn tosc_division(&self) -> Option<(u64, Tosc)> {
        match self.clock() {
            ClockSelect::Divided(division) => self.tosc.map(|tosc| (division, tosc)),
            _ => None,
        }
    }

    /// The counts of an asynchronous timer, `division` rising edges of TOSC1
    /// each, that the edge `cycle` has seen.
    fn tosc_counts(tosc: Tosc, division: u64, cycle: u64, clock: &Clock) -> u64 {
        tosc.rises.between(tosc.prescaler_from, sample_time(clock, cycle)) / division
    }

    /// The edge that sees the `n`-th count of an asynchronous timer, counting
    /// from 1, at which it changes the outputs.
    fn tosc_count_at(tosc: Tosc, division: u64, n: u64, clock: &Clock) -> u64 {
        let time = tosc.rises.nth_after(tosc.prescaler_from, n * division);
        edge_seeing(clock, time.expect("a count before the end of time"))
    }

    /// TCNTn as the CPU reads it at the edge `cycle`: for an asynchronous
    /// timer, without a count that it does not see yet.
    pub fn tcnt_read(&self, cycle: u64) -> u16 {
        if let Some((_, value)) = self.frozen.filter(|&(until, _)| cycle < until) {
            return value;
        }
        match self.shown {
            Some((from, before)) if cycle < from => before,
            _ => self.counter.tcnt,
        }
    }

    /// TIFRn as the CPU reads it at the edge `cycle`: for an asynchronous
    /// timer, without the flags that it does not see yet.
    pub fn tifr_read(&self, cycle: u64) -> u8 {
        let unseen = (0..6).filter(|&bit| self.tifr & 1 << bit != 0 && self.raised_at[bit] > cycle);
        self.tifr & !unseen.fold(0, |all, bit| all | 1 << bit)
    }

    /// Have the CPU read TCNTn as `value` until the edge `until`.
    pub fn freeze_tcnt(&mut self, until: u64, value: u16) {
        self.frozen = Some((until, value));
    }

    /// Start the prescaler of an asynchronous timer from `time`, an edge of
    /// TOSC1, after which it counts the rising ones.
    pub fn tosc_prescaler_start(&mut self, time: Time) {
        if let Some(tosc) = &mut self.tosc {
            tosc.prescaler_from = time;
        }
    }

    /// The cycles that the prescaler has counted by `cycle`.
    fn prescaled(&self, cycle: u64) -> u64 {
        cycle + self.prescaler_lead - self.prescaler_from
    }

    /// Catch up with every count at or before `cycle`: those of the
    /// prescaler, or those from Tn that are due.
    pub fn count(&mut self, cycle: u64, clock: &Clock) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        if let Some(division) = self.division() {
            let (from, lead) = (self.prescaler_from, self.prescaler_lead);
            let first = self.prescaled(self.synced) / division;
            let ticks = self.prescaled(cycle) / division - first;
            self.advance(ticks, |n| from + (first + n) * division - lead);
        }
        if let Some((division, tosc)) = self.tosc_division() {
            let first = Self::tosc_counts(tosc, division, self.synced, clock);
            let ticks = Self::tosc_counts(tosc, division, cycle, clock) - first;
            let seen = |n| Self::tosc_count_at(tosc, division, first + n, clock);
            // Asleep, a flag requests its interrupt after the next rise.
            let late = u64::from(self.tosc_asleep);
            let raised = |n: u64| {
                let rise = tosc.rises.nth_after(tosc.prescaler_from, (first + n) * division + late);
                edge_seeing(clock, rise.expect("a rise before the end of time"))
                    + SYNCHRONISED_AFTER
            };
            if ticks > 0 {
                self.advance(ticks - 1, raised);
                let before = self.counter.tcnt;
                self.advance(1, |_| raised(ticks));
                self.shown = Some((seen(ticks) + SYNCHRONISED_AFTER, before));
            }
        }
        while let Some(counts) = self.tn_counts.pop_front() {
            let due = counts.due(cycle, clock);
            self.advance(due, |n| counts.nth(n, clock));
            if let Some(left) = if due == 0 { Some(counts) } else { counts.skip(due) } {
                self.tn_counts.push_front(left);
                break;
            }
        }
        self.synced = cycle;
    }

    /// Count `ticks` times, the n-th time at cycle `at(n)`.
    fn advance(&mut self, ticks: u64, at: impl Fn(u64) -> u64) {
        let (tifr, raised_at, oc) = (&mut self.tifr, &mut self.raised_at, &mut self.oc);
        let undefined = &mut self.undefined;
        let (tccra, mode, channels) = (self.tccra, self.counter.mode, self.counter.channels);
        self.counter.advance(ticks, |events, n| {
            let raised = events as u8;
            for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                if raised & !*tifr & (1 << bit) != 0 {
                    *raised_at = at(n);
                }
            }
            *tifr |= raised;
            for x in 0..channels {
                *oc = compare_output(mode, tccra, x, *oc, events);
            }
            if events & WRAPPED != 0 {
                undefined.get_or_insert(PeripheralFault::Undefined {
                    what: "a timer's PWM counter wrapping from MAX past TOP",
                });
            }
            if events & TOP_AT_BOTTOM != 0 {
                undefined.get_or_insert(PeripheralFault::Undefined {
                    what: "a timer counting up and down with TOP at 0",
                });
            }
            if events & TOP_UNCOMPARED != 0 {
                undefined.get_or_insert(PeripheralFault::Undefined {
                    what: "the Timer/Counter reaching TOP in OCRnA while a write of OCRnA or TCNTn \
                           waits for TOSC1 (ASSR)",
                });
            }
            true
        });
    }

    /// Raise `flag` at the edge `at`, as a capture does.
    pub fn raise(&mut self, flag: u8, at: u64) {
        if self.tifr & flag == 0 {
            self.raised_at[flag.trailing_zeros() as usize] = at;
        }
        self.tifr |= flag;
    }

    /// Run Tn's edge detector for every edge up to `to` while the counter
    /// counts its edges, and note the counts it makes.
    ///
    /// Section 17.3: "Each half period of the external clock applied must
    /// be longer than one system clock cycle to ensure correct sampling."
    /// A shorter one is a finding: the sampling may miss it.
    pub fn tn_detect(&mut self, to: u64, cx: &mut BusCx) {
        let Some(tn) = self.tn.filter(|_| self.external()) else {
            self.tn_detected = self.tn_detected.max(to);
            return;
        };
        while self.tn_detected < to {
            let from = self.tn_detected;
            let since = sample_time(cx.clock, from);
            let (times, _) = cx.nets.reading_wave_at(tn, since);
            // The first edge that sees what comes after a wave.
            let ends = times.end <= sample_time(cx.clock, to);
            let next = if ends { edge_seeing(cx.clock, times.end) } else { to + 1 };
            match self.tn_edges(tn, to.min(next - 1), cx) {
                Some(edges) if next - 1 > from => {
                    let last = sample_time(cx.clock, next - 1);
                    let count = edges.between(since, last);
                    if count > 0 {
                        self.tn_counts.push_back(Counts::Clock { edges, after: since, count });
                    }
                    self.tn_high = cx.nets.reading_at(tn, last) == Level::High;
                    self.tn_detected = next - 1;
                }
                _ => self.changes_detect(tn, self.settles(tn, cx).min(next).min(to), cx),
            }
        }
    }

    /// Run Tn's edge detector up to `to` for each change on its own.
    fn changes_detect(&mut self, tn: InputId, to: u64, cx: &mut BusCx) {
        let net = cx.nets.input_net(tn);
        let since = sample_time(cx.clock, self.tn_detected);
        let until = sample_time(cx.clock, to);
        let window = (Bound::Excluded(since), Bound::Included(until));
        let (mut before, _) = cx.nets.reading_stretch_at(tn, since);
        for Change { time, .. } in cx.nets.reading_changes_in(tn, window) {
            let edge = cx.clock.edge_at_or_after(time);
            let period =
                cx.clock.time_of_edge(edge + 1).as_ps() - cx.clock.time_of_edge(edge).as_ps();
            // `Timer::sleep` reports the pulses that a sleep mode loses.
            if time > self.woken && time.as_ps() - before.as_ps() <= period {
                cx.report(Finding::pulse_duration(net, time, BY_TN));
            }
            before = time;
        }
        let rising = self.clock() == ClockSelect::Tn { rising: true };
        for edge in edges_seen(cx, tn, self.tn_detected, to) {
            let time = sample_time(cx.clock, edge);
            let level = cx.nets.reading_at(tn, time);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY_TN) {
                cx.report(finding);
            }
            let high = level == Level::High;
            if high != self.tn_high {
                self.tn_high = high;
                if high == rising {
                    self.tn_counts.push_back(Counts::One(edge + COUNT_DELAY));
                }
            }
        }
        self.tn_detected = to;
    }

    /// The edge from which a clock on Tn has had half a period to settle.
    fn settles(&self, tn: InputId, cx: &BusCx) -> u64 {
        let (times, wave) = cx.nets.reading_wave_at(tn, sample_time(cx.clock, self.tn_detected));
        let half = wave.clock().map(|clock| clock.half_period().as_ps());
        let settled = half.and_then(|half| times.start.as_ps().checked_add(half));
        let edge = settled.map(|ps| edge_seeing(cx.clock, Time::from_ps(ps)));
        edge.filter(|&edge| edge > self.tn_detected).unwrap_or(u64::MAX)
    }

    /// Select the clock CSn2:0 at `cx.cycle`, switching to Tn or from it.
    ///
    /// Section 17.3: "Enabling and disabling of the clock input must be done
    /// when T1/T0 has been stable for at least one system clock cycle,
    /// otherwise it is a risk that a false Timer/Counter clock pulse is
    /// generated." A change of Tn in the cycle before is a finding. The
    /// datasheet does not say whether a count already on its way from Tn
    /// still comes after the switch, so that is a fault.
    pub fn clock_select(&mut self, cs: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let to = self.clocks[usize::from(cs & CS)];
        let to_tn = matches!(to, ClockSelect::Tn { .. });
        if to_tn && self.held {
            return Err(HALTED_TN);
        }
        if to_tn != self.external() {
            self.tn_switch(to_tn, cx)?;
        }
        // While the prescaler is held in reset, it stands at 0 for any clock.
        if self.own_prescaler && !self.held {
            match (self.clock(), to) {
                (ClockSelect::Stopped, _) => self.prescaler_from = cx.cycle,
                (from, to) if from == to || to == ClockSelect::Stopped => {}
                _ => {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the Timer/Counter's clock from one division to another \
                               (TCCRnB CSn)",
                    });
                }
            }
        }
        self.cs = cs;
        Ok(())
    }

    /// The chip enters a sleep mode at `cx.cycle`, up to which the timer has
    /// caught up, or wakes with `None`.
    ///
    /// A mode that stops clkI/O stops the synchroniser and the edge detector of
    /// Tn, whose registers it clocks (section 17.3, figure 17-1). So they see
    /// Tn as it is once clkI/O runs again: a level other than the last is one
    /// edge, and a pulse that came and went is lost, which is a finding. The
    /// model does not have the clamping of the inputs in the modes that stop
    /// the main clock (section 14.2.5) make an edge, as for the edges of INTn
    /// that clkI/O detects.
    // TODO: measure on hardware whether Tn counts once if it is high throughout
    // power-down mode, as its input is clamped to ground.
    pub fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) {
        let now = cx.time();
        if let Some(slept) = self.slept.take() {
            self.woken = now;
            if let Some(tn) = self.tn.filter(|_| self.external()) {
                let asleep = (Bound::Excluded(slept), Bound::Included(now));
                let lost = cx.nets.reading_changes_in(tn, asleep).nth(1).map(|change| change.time);
                if let Some(time) = lost {
                    cx.report(Finding::pulse_duration(cx.nets.input_net(tn), time, BY_TN));
                }
            }
        }
        if crate::sleep::stops_io(mode) {
            self.slept = Some(now);
        }
    }

    /// Take a signal at `cx.cycle`, up to which the timer has caught up.
    ///
    /// GTCCR resets the prescaler, or holds it in reset ([`HOLD_PRESCALER`],
    /// [`RESET_PRESCALER`]). TSM with the prescaler's bit "ensures that the
    /// corresponding Timer/Counters are halted" (DS40002061B section 17.4.1).
    /// That is one at clk/1 too in Microchip's simulator core for the
    /// ATmega168P, although figure 17-2 has clk/1 pass the prescaler. TSM alone
    /// halts none there. The model does the same. Whether the edges of Tn are
    /// counted meanwhile the datasheets do not say, so that faults.
    ///
    /// A power reduction register stops the timer's clock from the next edge,
    /// or lets it run. "When the Timer/Counter1 is enabled, operation will
    /// continue like before the shutdown" (DS40002061B section 10.11.3). What
    /// becomes of Tn's edges meanwhile the datasheets do not say.
    pub fn signal(&mut self, signal: Signal, cx: &BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && self.external() {
            return Err(PeripheralFault::Undefined {
                what: "stopping the clock of a timer that counts Tn (PRR, TCCRnB CSn)",
            });
        }
        if signal == HOLD_PRESCALER && self.external() {
            return Err(HALTED_TN);
        }
        if [power::STOP, power::START].contains(&signal) {
            self.stopped = signal == power::STOP;
        }
        self.prescaler_follow(cx);
        if [HOLD_PRESCALER, RESET_PRESCALER].contains(&signal) {
            self.held = signal == HOLD_PRESCALER;
            self.prescaler_from = cx.cycle + self.prescaler_lead;
        }
        Ok(())
    }

    /// Fault an access of the CPU to TIFRn or TIMSKn while a power reduction
    /// register stops the timer's clock, unless it is `harmless`.
    ///
    /// The chip lets the CPU access no register of a stopped peripheral, but
    /// one that timers share is still the other's. "The I/O registers can not
    /// be read or written" (DS40002061B section 10.9) leaves open what this
    /// timer's bits then read as and whether a write changes them. An access is
    /// harmless where that makes no difference: a read while its bits are 0,
    /// and a write that leaves them as they are.
    pub fn stopped_check(&self, harmless: bool, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.stopped && !harmless && !cx.outside() {
            return Err(PeripheralFault::Undefined { what: power::STOPPED_ACCESS });
        }
        Ok(())
    }

    /// The timer after a reset of the chip, where `initial` is the timer as it
    /// was built.
    ///
    /// A prescaler that others share runs on, also where the timer's own clock
    /// was stopped. One that GTCCR held in reset starts, as GTCCR is clear.
    pub fn after_reset(&self, initial: &Timer, cx: &BusCx) -> Timer {
        let mut timer = initial.clone();
        timer.prescaler_follow(cx);
        if !self.own_prescaler {
            let now = cx.cycle + timer.prescaler_lead;
            timer.prescaler_from = if self.held { now } else { self.prescaler_from };
        }
        timer
    }

    /// Count from the prescaler that the timer shares with others as it is
    /// now, also after the timer's own clock was stopped.
    ///
    /// DS40002061B section 17.2: "The prescaler is free running, i.e.,
    /// operates independently of the Clock Select logic of the
    /// Timer/Counter, and it is shared by Timer/Counter1 and
    /// Timer/Counter0." So the model has it run on while a power reduction
    /// register stops one of them, and all of them. The datasheets do not say
    /// so. Microchip's simulator core for the ATmega168P does it with one.
    // TODO: measure on hardware whether the prescaler counts on.
    fn prescaler_follow(&mut self, cx: &BusCx) {
        let io = cx.shared::<Shared>().io_clock.filter(|_| !self.own_prescaler);
        if let Some(io) = io {
            self.prescaler_lead = cx.cycle_of(io) - cx.cycle;
        }
    }

    fn tn_switch(&mut self, to_tn: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(tn) = self.tn else {
            return Err(PeripheralFault::Undefined {
                what: "the external clock of a timer whose pin Tn the chip does not have",
            });
        };
        if !to_tn && !self.tn_counts.is_empty() {
            return Err(PeripheralFault::Undefined {
                what: "switching a timer from Tn while a count from it is on its way",
            });
        }
        let net = cx.nets.input_net(tn);
        let stable_from = cx.clock.time_of_edge(cx.cycle.saturating_sub(1));
        let recent = (Bound::Excluded(stable_from), Bound::Included(cx.time()));
        if let Some(change) = cx.nets.reading_changes_in(tn, recent).next_back() {
            cx.report(Finding::setup_time(net, change.time, BY_TN));
        }
        if to_tn {
            let time = sample_time(cx.clock, cx.cycle);
            let level = cx.nets.reading_at(tn, time);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY_TN) {
                cx.report(finding);
            }
            self.tn_high = level == Level::High;
            self.tn_detected = cx.cycle;
        }
        Ok(())
    }

    /// Set the waveform generation mode, with TCCRnA. A single-slope mode
    /// counts up.
    pub fn mode_set(&mut self, mode: Mode, tccra: u8) {
        self.counter.mode = mode;
        if mode.slope == Slope::Single {
            self.counter.down = false;
        }
        self.tccra = tccra;
    }

    /// Write TCNTn, which blocks a compare match on the next count.
    pub fn tcnt_write(&mut self, value: u16) {
        self.counter.tcnt = value;
        self.shown = None;
        self.frozen = None;
        self.counter.block_compare = true;
    }

    /// The value of OCRnx as the CPU reads it: the buffer where the mode
    /// has one (sections 15.5 and 16.7).
    pub fn ocr(&self, x: usize) -> u16 {
        let counter = &self.counter;
        if counter.mode.pwm() { counter.buffer[x] } else { counter.ocr[x] }
    }

    /// Write OCRnx of unit `x`. In a PWM mode the write goes to the buffer,
    /// and the compare register takes it at TOP or BOTTOM as the mode says.
    /// "When using fixed TOP values the unused bits are masked to zero when
    /// any of the OCR1x Registers are written" (section 16.9.3).
    pub fn ocr_write(&mut self, x: usize, mut value: u16) {
        let counter = &mut self.counter;
        if let Top::Fixed(top) = counter.mode.top {
            value &= top;
        }
        counter.buffer[x] = value;
        if !counter.mode.pwm() {
            counter.ocr[x] = value;
        }
    }

    /// Force a compare on each unit whose bit is set in `units`. Sections
    /// 15.6.1 and 16.7.1: a forced compare changes OCnx as COMnx says,
    /// without a flag or clearing the counter, in the modes other than PWM.
    pub fn force(&mut self, units: u8) {
        if self.counter.mode.pwm() {
            return;
        }
        for x in (0..self.counter.channels).filter(|x| units & 1 << x != 0) {
            let matched = u16::from(OCFA << x);
            self.oc = compare_output(self.counter.mode, self.tccra, x, self.oc, matched);
        }
    }

    /// COMnx for compare unit x, in bits 7 to 2 of TCCRnA (sections 15.9.1
    /// and 16.11.1).
    fn com_mode(&self, x: usize) -> u8 {
        self.tccra >> (6 - 2 * x) & 0b11
    }

    /// Whether COMnx connects unit x's output to its pin: not where it is 0,
    /// nor where it is 1 in a PWM mode, except for OCnA in the modes that
    /// toggle it (tables 15-2 to 15-4 and 16-1 to 16-3).
    fn connects(&self, x: usize) -> bool {
        let mode = self.counter.mode;
        match self.com_mode(x) {
            0 => false,
            1 => !mode.pwm() || x == 0 && mode.toggles_a,
            _ => true,
        }
    }

    /// Drive each output pin with OCnx while COMnx connects it, and leave it
    /// to the port otherwise (sections 15.6 and 16.8). The change is at
    /// `cx.cycle`.
    pub fn outputs_drive(&mut self, cx: &mut BusCx) {
        for x in 0..self.counter.channels {
            let Some(driver) = self.outputs[x] else { continue };
            let drive = match (self.connects(x), self.oc & 1 << x != 0) {
                (false, _) => Drive::HighZ,
                (true, true) => Drive::High,
                (true, false) => Drive::Low,
            };
            if drive != self.driven[x] {
                self.driven[x] = drive;
                cx.drive(driver, drive);
            }
        }
    }

    /// Move Tn and the compare outputs to other pins at `cx.cycle`. An output
    /// that COMnx connects drives the new one from now on.
    pub fn pins_move(
        &mut self,
        tn: Option<InputId>,
        outputs: [Option<DriverId>; 3],
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.external() {
            return Err(PeripheralFault::Undefined {
                what: "moving Tn of a timer that counts it (GTCCR REMAP, TCCRnB CSn)",
            });
        }
        self.tn = tn;
        for (driver, driven) in self.outputs.iter().zip(&mut self.driven) {
            if let Some(driver) = driver.filter(|_| *driven != Drive::HighZ) {
                cx.drive(driver, Drive::HighZ);
                *driven = Drive::HighZ;
            }
        }
        self.outputs = outputs;
        self.outputs_drive(cx);
        Ok(())
    }

    /// The events of a count that can change an output on a pin, or that the
    /// timer has to fault for: the compare matches of the units connected
    /// to a pin, the clearing of a fast PWM counter, and a PWM counter's
    /// wrap.
    fn watched(&self) -> u16 {
        let connected = |&x: &usize| self.outputs[x].is_some() && self.connects(x);
        let matches = (0..self.counter.channels).filter(connected).map(|x| u16::from(OCFA << x));
        let matches = matches.fold(0, |events, x| events | x);
        let mode = self.counter.mode;
        let bottom = if matches != 0 && mode.slope == Slope::Single { BOTTOM } else { 0 };
        let undefined = if mode.pwm() { WRAPPED | TOP_AT_BOTTOM } else { 0 };
        let uncompared = if self.counter.compares_off & 1 != 0 { TOP_UNCOMPARED } else { 0 };
        matches | bottom | undefined | uncompared
    }

    /// The cycle at which a count next does one of the `wanted` events,
    /// assuming that no register is written before then, and that Tn goes on as
    /// it is.
    fn next_raise(&self, wanted: u16, cx: &BusCx) -> Option<u64> {
        if wanted == 0 || self.held || self.clock() == ClockSelect::Stopped {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        // Any event that can happen at all happens within two trips around
        // the counter, after it has come back from past TOP.
        let trip = u64::from(self.counter.max) + 1;
        counter.advance(3 * trip, |events, n| {
            if events & wanted != 0 {
                found = Some(n);
            }
            found.is_none()
        });
        self.cycle_of(found?, cx)
    }

    /// The cycle of the `n`-th count from now, counting from 1, if it is known.
    fn cycle_of(&self, mut n: u64, cx: &BusCx) -> Option<u64> {
        if let Some((division, tosc)) = self.tosc_division() {
            let counted = Self::tosc_counts(tosc, division, self.synced, cx.clock);
            return Some(Self::tosc_count_at(tosc, division, counted + n, cx.clock));
        }
        if let Some(division) = self.division() {
            let (from, lead) = (self.prescaler_from, self.prescaler_lead);
            let counts = self.prescaled(self.synced) / division + n;
            return Some(from + counts * division - lead);
        }
        for counts in &self.tn_counts {
            if n <= counts.count() {
                return Some(counts.nth(n, cx.clock));
            }
            n -= counts.count();
        }
        // The edges to come of a clock on Tn, unless the CPU's has stopped.
        let edges = self.tn_clock(cx)?;
        let time = edges.nth_after(sample_time(cx.clock, self.tn_detected), n)?;
        cx.clock.stopped().is_none().then(|| edge_seeing(cx.clock, time) + COUNT_DELAY)
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector, from each flag's bit with its vector.
    pub fn interrupts(&self, cycle: u64, by_flag: impl Iterator<Item = (u8, u32)>) -> u64 {
        let pending = self.tifr & self.timsk;
        let visible =
            |bit: u8| pending & bit != 0 && self.raised_at[bit.trailing_zeros() as usize] < cycle;
        let vectors = by_flag.filter(|&(bit, _)| visible(bit));
        vectors.fold(0, |lines, (_, vector)| lines | 1 << vector)
    }

    /// The cycles after `cycle` at which an interrupt request or an output
    /// can change without a register access, or at which Tn's edge detector
    /// has a change still to take in. The timer must have caught up to
    /// `cycle`.
    pub fn wakes(&self, cycle: u64, cx: &BusCx) -> Vec<u64> {
        debug_assert_eq!(self.synced, cycle);
        let enabled = self.timsk & self.flags;
        // Flags already raised but not yet visible.
        let pending = (0..6)
            .filter(|&bit| self.tifr & enabled & (1 << bit) != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        // An asynchronous timer's CPU sees a flag later than the count.
        let seen = if self.tosc.is_some() { SYNCHRONISED_AFTER } else { 0 };
        let upcoming =
            self.next_raise(u16::from(enabled & !self.tifr), cx).map(|raised| raised + seen + 1);
        // A match changes a connected output at the count itself, and a flag
        // that triggers the ADC does so as it is raised.
        let output = self.next_raise(self.watched(), cx);
        let triggers = self.triggers.iter().map(|&(flag, _)| flag);
        let awaited =
            triggers.filter(|&flag| self.awaits_trigger(flag, cx)).fold(0, |all, f| all | f);
        let trigger = self.next_raise(u16::from(awaited), cx);
        let matched = self.matches.and_then(|matches| matches.next);
        let mut wakes: Vec<u64> =
            pending.chain(upcoming).chain(output).chain(trigger).chain(matched).collect();
        // The edge detector has to see each change of Tn, unless it is one of a
        // clock whose edges it can count.
        if self.tn_clock(cx).is_none() {
            wakes.extend(self.tn_seen(cx));
        }
        wakes
    }
}

/// The edge at which the synchroniser of a pin first sees a change at
/// `time`: the one whose sample, half a cycle before it, is at or after
/// `time`.
pub fn edge_seeing(clock: &Clock, time: Time) -> u64 {
    let edge = clock.edge_at_or_after(time);
    if time <= sample_time(clock, edge) { edge } else { edge + 1 }
}

/// The edges after `after`, up to `to`, at which the synchroniser of `input`
/// can see a change, in order.
pub fn edges_seen(cx: &BusCx, input: InputId, after: u64, to: u64) -> Vec<u64> {
    let window = sampled_between(cx, after, to);
    let changes = cx.nets.reading_changes_in(input, window);
    edges_of(cx, changes.map(|change| change.time), after, to)
}

/// [`edges_seen`] of a net of the chip's own, which has a level rather than a
/// reading.
pub fn net_edges_seen(cx: &BusCx, net: NetId, after: u64, to: u64) -> Vec<u64> {
    let changes = cx.nets.changes_in(net, sampled_between(cx, after, to));
    edges_of(cx, changes.map(|change| change.time), after, to)
}

/// The times after the synchroniser's sample for the edge `after`, up to and
/// with that for `to`.
fn sampled_between(cx: &BusCx, after: u64, to: u64) -> (Bound<Time>, Bound<Time>) {
    let [since, until] = [after, to].map(|edge| sample_time(cx.clock, edge));
    (Bound::Excluded(since), Bound::Included(until))
}

/// The edges after `after`, up to `to`, that see the changes at `times`, in
/// order.
fn edges_of(cx: &BusCx, times: impl Iterator<Item = Time>, after: u64, to: u64) -> Vec<u64> {
    let mut edges = Vec::new();
    for time in times {
        let edge = edge_seeing(cx.clock, time);
        if edge > after && edge <= to && edges.last() != Some(&edge) {
            edges.push(edge);
        }
    }
    edges
}

/// Whether `input` has changed after the synchroniser's sample for `cycle`, so
/// that a later edge has the change still to see.
///
/// The edges to come of a clock are not changes yet: what waits for the net to
/// change wakes at each.
pub fn changed_since(cx: &BusCx, input: InputId, cycle: u64) -> bool {
    let after = (Bound::Excluded(sample_time(cx.clock, cycle)), Bound::Included(cx.time()));
    cx.nets.reading_changes_in(input, after).next().is_some()
}

/// [`changed_since`] of a net of the chip's own.
pub fn net_changed_since(cx: &BusCx, net: NetId, cycle: u64) -> bool {
    let after = (Bound::Excluded(sample_time(cx.clock, cycle)), Bound::Included(cx.time()));
    cx.nets.changes_in(net, after).next().is_some()
}

/// The OCnx bits `oc` after a count that did `events`, for unit `x` with
/// its COMnx bits in `tccra`, in `mode`.
///
/// Outside PWM a compare match toggles, clears or sets OCnx (tables 15-2 and
/// 16-1). In fast PWM mode COMnx = 2 clears it on a match and sets it at
/// BOTTOM, and 3 the other way round (tables 15-3 and 16-2). In the
/// dual-slope modes 2 clears it on a match counting up and sets it on one
/// counting down, and 3 the other way round (tables 15-4 and 16-3). There
/// COMnx = 1 toggles OCnA on a match where [`Mode::toggles_a`] says.
///
/// A match acts in the direction of the count that leaves the matched
/// value, and a fast PWM counter's set or clear at BOTTOM comes after the
/// match. That gives the special cases of sections 15.7.3, 15.7.4, 16.9.3
/// and 16.9.4: in fast PWM OCRnx at TOP gives a constant output, and in the
/// dual-slope modes OCRnx at BOTTOM gives a constant low output and at TOP a
/// constant high one, for COMnx = 2.
fn compare_output(mode: Mode, tccra: u8, x: usize, oc: u8, events: u16) -> u8 {
    let bit = 1 << x;
    let to = |oc: u8, high: bool| if high { oc | bit } else { oc & !bit };
    let matched = events & u16::from(OCFA << x) != 0;
    match (mode.pwm(), tccra >> (6 - 2 * x) & 0b11) {
        #[expect(clippy::match_same_arms, reason = "the arms are in order of precedence")]
        (_, 0) => oc,
        (false, 1) if matched => oc ^ bit,
        (false, 2) if matched => oc & !bit,
        (false, 3) if matched => oc | bit,
        (false, _) => oc,
        (true, 1) if matched && x == 0 && mode.toggles_a => oc ^ bit,
        (true, 1) => oc,
        (true, com) => {
            let inverting = com == 3;
            match mode.slope {
                Slope::Single => {
                    let oc = if matched { to(oc, inverting) } else { oc };
                    if events & BOTTOM != 0 { to(oc, !inverting) } else { oc }
                }
                Slope::Dual if matched => to(oc, (events & DOWN != 0) != inverting),
                Slope::Dual => oc,
            }
        }
    }
}

#[cfg(test)]
mod tests;
