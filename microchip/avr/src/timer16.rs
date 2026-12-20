//! The 16-bit Timer/Counters: Timer/Counter1 of the ATmega328P (DS40002061B
//! chapter 16), and Timer/Counter1 and 3 of the ATmega32U4 (Atmel-7766J
//! chapter 14), which have a third compare unit, C.
//!
//! As Timer/Counter0 (`timer0.rs`), the timer is not stepped every cycle. It
//! records the cycle up to which it has counted, catches up when a register
//! is accessed, and can say at which cycle it will next raise an interrupt
//! flag. Its `async` function waits for that cycle, and for each count that
//! changes a compare output on its pin. The input capture catches up the
//! same way, from the history of the ICPn pin.
//!
//! Modelled: every waveform generation mode of table 16-4, with the compare
//! registers buffered in the PWM modes, the internal prescaler, the 16-bit
//! registers through the shared TEMP byte, the compare outputs with their
//! forced compares, the input capture from the ICPn pin, and the interrupt
//! flags, and the external clock on pin Tn. Not modelled, and a fault when
//! selected: the input capture's noise canceler.
//!
//! A compare output reaches its pin through a net of the chip's own, which
//! the timer drives with OCnx while COMnx is not 0 and leaves alone
//! otherwise. The port follows it as `gpio::Takeover::PortValue` says.
//!
//! The timing follows Timer/Counter0's, from the timing diagrams of section
//! 16.10: a flag is raised by the count that leaves the value that raises
//! it. A compare flag is raised by the count after the match, TOVn by the
//! count from MAX, from TOP or from BOTTOM as table 16-4 says, and ICFn,
//! where ICRn is TOP, by the count from TOP. The compare registers take their
//! buffers with the count from TOP or BOTTOM. Writing TCNTn blocks a compare
//! match, and the match with TOP, on the count that follows (section
//! 16.7.2), as reset does. A compare match changes OCnx on the count that
//! raises its flag.
//!
//! Where the datasheet says nothing, the model follows Microchip's simulator
//! core for the ATmega168P (see the `microsim-mchp` crate), as noted where it
//! does.
// TODO: confirm on hardware.

use std::iter;

use crate::gpio::sample_time;
use crate::layout::{Layout, ModelledRegister};
use microsim_core::Finding;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level};

// Data-space addresses, of Timer/Counter1 on the ATmega328P. OCR1C is where
// the ATmega32U4 has it.
pub const TIFR1: u16 = 0x36;
pub const TIMSK1: u16 = 0x6F;
pub const TCCR1A: u16 = 0x80;
pub const TCCR1B: u16 = 0x81;
pub const TCCR1C: u16 = 0x82;
pub const TCNT1L: u16 = 0x84;
pub const TCNT1H: u16 = 0x85;
pub const ICR1L: u16 = 0x86;
pub const ICR1H: u16 = 0x87;
pub const OCR1AL: u16 = 0x88;
pub const OCR1AH: u16 = 0x89;
pub const OCR1BL: u16 = 0x8A;
pub const OCR1BH: u16 = 0x8B;
pub const OCR1CL: u16 = 0x8C;
pub const OCR1CH: u16 = 0x8D;

// Bits of TIFRn and TIMSKn, section 16.11.9 and Atmel-7766J section
// 14.10.19.
pub const TOV: u8 = 1 << 0;
pub const OCFA: u8 = 1 << 1;
pub const OCFB: u8 = 1 << 2;
pub const OCFC: u8 = 1 << 3;
pub const ICF: u8 = 1 << 5;

// Bits of TCCRnB, section 16.11.2.
const ICNC: u8 = 1 << 7;
const ICES: u8 = 1 << 6;
const CS: u8 = 0b111;

/// The registers the model implements: those of two compare units, and
/// OCRnC for a third.
pub const REGISTERS: [ModelledRegister; 10] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR1], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK1], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR1A], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR1B], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}C", bytes: &[TCCR1C], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT1L, TCNT1H], reset: Some(0) },
    ModelledRegister { name: "ICR{n}", bytes: &[ICR1L, ICR1H], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR1AL, OCR1AH], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR1BL, OCR1BH], reset: Some(0) },
    ModelledRegister { name: "OCR{n}C", bytes: &[OCR1CL, OCR1CH], reset: Some(0) },
];

/// The registers of a timer with `channels` compare units, two or three.
pub fn registers(channels: usize) -> &'static [ModelledRegister] {
    &REGISTERS[..7 + channels]
}

/// The interrupt vector numbers of a timer on a device. A timer with two
/// compare units has no `compc`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub capt: u32,
    pub compa: u32,
    pub compb: u32,
    pub compc: Option<u32>,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors on the ATmega328P, DS40002061B table 12-6, counted from
    /// 0.
    pub fn as_on_the_atmega328p() -> Self {
        Vectors { capt: 10, compa: 11, compb: 12, compc: None, ovf: 13 }
    }

    /// Each flag's bit in TIFRn with its vector.
    fn by_flag(self) -> impl Iterator<Item = (u8, u32)> {
        let Vectors { capt, compa, compb, compc, ovf } = self;
        let fixed = [(TOV, ovf), (OCFA, compa), (OCFB, compb), (ICF, capt)];
        fixed.into_iter().chain(compc.map(|compc| (OCFC, compc)))
    }
}

/// Edges from the one at which the input capture's edge detector sees a
/// change of ICPn to the one at which it copies TCNTn to ICRn and raises
/// ICFn.
///
/// Section 16.6.1 has ICPn "sampled using the same technique as for the T1
/// pin", which section 17.3 has updating the counter 2.5 to 3.5 cycles after
/// the pin's edge. From the synchroniser's sample, half a cycle before an
/// edge, that is two edges more.
const CAPTURE_DELAY: u64 = 2;

/// The edges from the one at which the synchroniser sees an edge on Tn to
/// the count it makes.
///
/// Section 17.3: Tn is sampled as ICPn is, and "the synchronization and
/// edge detector logic introduces a delay of 2.5 to 3.5 system clock cycles
/// from an edge has been applied to the T1/T0 pin to the counter is
/// updated". From the synchroniser's sample, half a cycle before an edge,
/// that is two edges more, as [`CAPTURE_DELAY`]. DS40002211A section 18.3
/// says the same of the ATmega2560's Tn.
const COUNT_DELAY: u64 = 2;

/// Where the counter's TOP comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Top {
    /// MAX, 0xFFFF: normal mode.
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
enum Slope {
    /// Up to TOP, then from BOTTOM again.
    Single,
    /// Up to TOP and down to BOTTOM: the phase correct modes.
    Dual,
}

/// When the compare registers take the values in their buffers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Update {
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
enum Overflow {
    /// With the count from MAX to 0.
    Max,
    /// With the count from TOP to BOTTOM.
    Top,
    /// With the count that leaves BOTTOM.
    Bottom,
}

/// A waveform generation mode, a row of table 16-4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Mode {
    /// WGMn3:0.
    wgm: u8,
    top: Top,
    slope: Slope,
    update: Update,
    overflow: Overflow,
}

impl Mode {
    /// The mode WGMn3:0 selects (table 16-4). Mode 13 is reserved.
    fn of(wgm: u8) -> Result<Mode, PeripheralFault> {
        use {Overflow as O, Slope::*, Top::*, Update as U};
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
        Ok(Mode { wgm, top, slope, update, overflow })
    }

    /// Whether this is a PWM mode, with the compare registers buffered.
    fn pwm(self) -> bool {
        self.update != Update::Immediate
    }

    /// Whether COMnA1:0 = 1 toggles OCnA on a compare match in this PWM
    /// mode, where TOP is not fixed (tables 16-2 and 16-3).
    fn toggles_a(self) -> bool {
        matches!(self.wgm, 9 | 11 | 14 | 15)
    }
}

// What a count does besides raising flags, in the bits above them.
/// The count clears the counter from TOP in fast PWM mode, which sets or
/// clears the outputs (table 16-2).
const BOTTOM: u16 = 1 << 8;
/// The count goes down.
const DOWN: u16 = 1 << 9;
/// The counter of a PWM mode, past TOP, wrapped from MAX to 0.
const WRAPPED: u16 = 1 << 10;
/// The counter of a dual-slope mode is at BOTTOM where TOP is 0 too.
const TOP_AT_BOTTOM: u16 = 1 << 11;

/// The counter itself, separate from the bookkeeping, so that the same code
/// advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    tcnt: u16,
    /// The compare registers the counter is compared with.
    ocr: [u16; 3],
    /// The compare registers' buffers, which the CPU writes in PWM modes.
    buffer: [u16; 3],
    /// The compare units there are.
    channels: usize,
    icr: u16,
    mode: Mode,
    /// The counter counts down.
    down: bool,
    /// TCNTn was written, or the timer reset, so the next count ignores
    /// compare matches. It does not ignore BOTTOM, as in Microchip's
    /// simulator.
    block_compare: bool,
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
                if value == ocr {
                    events |= u16::from(OCFA << x);
                }
            }
        }
        let at_top = compare && self.top() == Some(value);
        if at_top && self.mode.top == Top::Icr {
            events |= u16::from(ICF);
        }
        let mode = self.mode;
        let mut update = false;
        match mode.slope {
            Slope::Single => {
                self.tcnt = if at_top { 0 } else { value.wrapping_add(1) };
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
                self.tcnt = if self.down { value.wrapping_sub(1) } else { value.wrapping_add(1) };
                if self.down {
                    events |= DOWN;
                }
            }
        }
        if update {
            self.ocr = self.buffer;
        }
        if value == 0xFFFF && self.tcnt == 0 {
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
        let ocr = self.ocr[..self.channels].iter().copied();
        let quiet = if self.down {
            let below = ocr.filter(|&target| target <= value).map(|target| value - target);
            below.fold(value, u16::min)
        } else {
            let targets = ocr.chain(self.top());
            let above = targets.filter(|&target| target >= value).map(|target| target - value);
            above.fold(0xFFFF - value, u16::min)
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

#[derive(Clone, Debug)]
pub struct Timer16 {
    counter: Counter,
    tccra: u8,
    tccrb: u8,
    timsk: u8,
    tifr: u8,
    /// The high byte of a 16-bit access, section 16.3.
    temp: u8,
    /// The flags there are, which are TIMSKn's bits too.
    flags: u8,
    /// The COMnx bits there are in TCCRnA.
    com: u8,
    /// For each bit of TIFRn, the cycle at which its flag was raised.
    raised_at: [u64; 6],
    /// The cycle up to which the counter has been advanced.
    synced: u64,
    /// The OCnx registers, one bit per compare unit (section 16.8).
    oc: u8,
    /// The driver of each compare unit's net to its pin, for those that
    /// have a pin.
    outputs: [Option<DriverId>; 3],
    /// What each output's driver was last asked to do.
    driven: [Drive; 3],
    /// What the counter did that the datasheet does not cover, for the next
    /// catch-up to fault with.
    undefined: Option<PeripheralFault>,
    /// The input that reads the input capture pin.
    icp: InputId,
    /// ICPn's level as the edge detector last saw it, at edge `detected`.
    icp_high: bool,
    /// The edge up to which the edge detector has run.
    detected: u64,
    /// The edges at which captures are due.
    captures: Vec<u64>,
    /// The input that reads Tn, the external clock pin, where the chip has
    /// one.
    tn: Option<InputId>,
    /// Tn's level as its edge detector last saw it, at edge `tn_detected`.
    tn_high: bool,
    /// The edge up to which Tn's edge detector has run.
    tn_detected: u64,
    /// The edges at which counts from Tn are due, in order.
    tn_counts: Vec<u64>,
    layout: Layout,
    vectors: Vectors,
}

impl Timer16 {
    /// A timer with `channels` compare units, its registers and vectors
    /// where a device has them, its input capture read by `icp`, its
    /// external clock by `tn` where it has one, and its compare outputs
    /// driven by `outputs`.
    pub fn placed(
        layout: Layout,
        vectors: Vectors,
        channels: usize,
        icp: InputId,
        tn: Option<InputId>,
        outputs: [Option<DriverId>; 3],
    ) -> Self {
        assert!(matches!(channels, 2 | 3), "a 16-bit timer has two or three compare units");
        let counter = Counter {
            tcnt: 0,
            ocr: [0; 3],
            buffer: [0; 3],
            channels,
            icr: 0,
            mode: Mode::of(0).expect("mode 0 is normal mode"),
            down: false,
            block_compare: true,
        };
        let compare_flags = (0..channels).fold(0, |flags, x| flags | OCFA << x);
        Timer16 {
            counter,
            tccra: 0,
            tccrb: 0,
            timsk: 0,
            tifr: 0,
            temp: 0,
            flags: TOV | ICF | compare_flags,
            com: (0..channels).fold(0, |com, x| com | 0b11 << (6 - 2 * x)),
            raised_at: [0; 6],
            synced: 0,
            oc: 0,
            outputs,
            driven: [Drive::HighZ; 3],
            undefined: None,
            icp,
            icp_high: false,
            detected: 0,
            captures: Vec::new(),
            tn,
            tn_high: false,
            tn_detected: 0,
            tn_counts: Vec::new(),
            layout,
            vectors,
        }
    }

    /// Whether the counter counts edges on Tn: CSn2:0 = 6 for falling ones
    /// and 7 for rising ones (table 16-5).
    fn external(&self) -> bool {
        self.tccrb & CS >= 6
    }

    /// CPU cycles per count, or `None` while the timer is stopped.
    fn division(&self) -> Option<u64> {
        match self.tccrb & CS {
            1 => Some(1),
            2 => Some(8),
            3 => Some(64),
            4 => Some(256),
            5 => Some(1024),
            _ => None,
        }
    }

    /// Catch up with every count at or before `cycle`: those of the
    /// prescaler, or those from Tn that are due.
    fn count(&mut self, cycle: u64) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        let due = self.tn_counts.partition_point(|&at| at <= cycle);
        let from_tn: Vec<u64> = self.tn_counts.drain(..due).collect();
        let (ticks, at): (u64, Box<dyn Fn(u64) -> u64>) = match self.division() {
            Some(division) => {
                let first = self.synced / division;
                (cycle / division - first, Box::new(move |n| (first + n) * division))
            }
            None => (from_tn.len() as u64, Box::new(|n| from_tn[n as usize - 1])),
        };
        if ticks > 0 {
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
                        what: "a 16-bit timer's PWM counter wrapping from MAX past TOP",
                    });
                }
                if events & TOP_AT_BOTTOM != 0 {
                    undefined.get_or_insert(PeripheralFault::Undefined {
                        what: "a 16-bit timer counting up and down with TOP at 0",
                    });
                }
                true
            });
        }
        self.synced = cycle;
    }

    /// Whether ICPn's edges are captured: not where ICRn is TOP (section
    /// 16.11.2).
    fn capturing(&self) -> bool {
        self.counter.mode.top != Top::Icr
    }

    /// The first edge at which the synchroniser has what an input read at
    /// `time`.
    fn edge_seeing(cx: &BusCx, time: microsim_core::sim::Time) -> u64 {
        let edge = cx.clock.edge_at_or_after(time);
        if time <= sample_time(cx.clock, edge) { edge } else { edge + 1 }
    }

    /// The edges after `after`, up to `to`, at which the synchroniser of
    /// `input` can see a change, in order.
    fn edges_seen(cx: &BusCx, input: InputId, after: u64, to: u64) -> Vec<u64> {
        let since = sample_time(cx.clock, after);
        let history = cx.nets.readings(input);
        let changes = history.iter().rev().take_while(|&&(time, _)| time > since);
        let mut edges: Vec<u64> = changes.map(|&(time, _)| Self::edge_seeing(cx, time)).collect();
        edges.sort_unstable();
        edges.dedup();
        edges.retain(|&edge| edge > after && edge <= to);
        edges
    }

    /// Run Tn's edge detector for every edge up to `to` while the counter
    /// counts its edges, and note the counts it makes.
    ///
    /// Section 17.3: "Each half period of the external clock applied must
    /// be longer than one system clock cycle to ensure correct sampling."
    /// A shorter one is a finding: the sampling may miss it.
    fn detect_tn(&mut self, to: u64, cx: &mut BusCx) {
        let Some(tn) = self.tn.filter(|_| self.external()) else {
            self.tn_detected = self.tn_detected.max(to);
            return;
        };
        if to <= self.tn_detected {
            return;
        }
        let net = cx.nets.input_net(tn);
        let since = sample_time(cx.clock, self.tn_detected);
        let until = sample_time(cx.clock, to);
        let history = cx.nets.readings(tn);
        let recent = history.windows(2).rev().take_while(|pair| pair[1].0 > since);
        for pair in recent.filter(|pair| pair[1].0 <= until) {
            let (before, time) = (pair[0].0, pair[1].0);
            let edge = cx.clock.edge_at_or_after(time);
            let period =
                cx.clock.time_of_edge(edge + 1).as_ps() - cx.clock.time_of_edge(edge).as_ps();
            if time.as_ps() - before.as_ps() <= period {
                cx.report(Finding::pulse_duration(net, time, BY_TN));
            }
        }
        let rising = self.tccrb & CS == 7;
        for edge in Self::edges_seen(cx, tn, self.tn_detected, to) {
            let time = sample_time(cx.clock, edge);
            let level = cx.nets.reading_at(tn, time);
            if let Some(finding) = Finding::unclear_input(level, net, time, BY_TN) {
                cx.report(finding);
            }
            let high = level == Level::High;
            if high != self.tn_high {
                self.tn_high = high;
                if high == rising {
                    self.tn_counts.push(edge + COUNT_DELAY);
                }
            }
        }
        self.tn_detected = to;
    }

    /// Switch the counter's clock to Tn, or from it, at `cx.cycle`.
    ///
    /// Section 17.3: "Enabling and disabling of the clock input must be done
    /// when T1/T0 has been stable for at least one system clock cycle,
    /// otherwise it is a risk that a false Timer/Counter clock pulse is
    /// generated." A change of Tn in the cycle before is a finding. The
    /// datasheet does not say whether a count already on its way from Tn
    /// still comes after the switch, so that is a fault.
    fn switch_tn(&mut self, to_tn: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(tn) = self.tn else {
            return Err(PeripheralFault::Undefined {
                what: "the external clock of a 16-bit timer whose pin Tn the chip does not have",
            });
        };
        if !to_tn && !self.tn_counts.is_empty() {
            return Err(PeripheralFault::Undefined {
                what: "switching a 16-bit timer from Tn while a count from it is on its way",
            });
        }
        let net = cx.nets.input_net(tn);
        let stable_from = cx.clock.time_of_edge(cx.cycle.saturating_sub(1));
        let history = cx.nets.readings(tn);
        if let Some(&(time, _)) = history.last().filter(|&&(time, _)| time > stable_from) {
            cx.report(Finding::setup_time(net, time, BY_TN));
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

    /// Run the edge detector for every edge up to `to`, and note the
    /// captures it starts.
    ///
    /// The edge detector runs only while the chip does: it starts from the
    /// level ICPn has as the chip comes out of reset.
    fn detect(&mut self, to: u64, cx: &mut BusCx) {
        let level_at = |edge| cx.nets.reading_at(self.icp, sample_time(cx.clock, edge));
        let running = cx.running_since().filter(|&running| running <= to);
        let Some(running) = running else {
            self.detected = self.detected.max(to);
            return;
        };
        // The edge after the one the chip runs from sees what the reset
        // did to the pins, as ICPn's port letting it go.
        if running >= self.detected {
            self.detected = running + 1;
            self.icp_high = level_at(self.detected) == Level::High;
        }
        if to <= self.detected {
            return;
        }
        for edge in Self::edges_seen(cx, self.icp, self.detected, to) {
            let time = sample_time(cx.clock, edge);
            let level = cx.nets.reading_at(self.icp, time);
            if self.timsk & ICF != 0 {
                let net = cx.nets.input_net(self.icp);
                let matters = level != Level::Floating || cx.nets.driver_count(net) > 1;
                if let Some(finding) = Finding::unclear_input(level, net, time, BY_ICP)
                    && matters
                {
                    cx.report(finding);
                }
            }
            let high = level == Level::High;
            if high != self.icp_high {
                self.icp_high = high;
                let rising = self.tccrb & ICES != 0;
                if self.capturing() && high == rising {
                    self.captures.push(edge + CAPTURE_DELAY);
                }
            }
        }
        self.detected = to;
    }

    /// Catch up with everything at or before `cycle`: the edge detector,
    /// the counts and the captures, in their order.
    ///
    /// Two things the datasheet does not cover are faults. The counter of a
    /// PWM mode that passes TOP counts on to MAX and wraps to 0 (section
    /// 16.9.3), but the datasheet does not say what the flags and outputs
    /// do then. And the dual-slope modes take a TOP of 3 at least (sections
    /// 16.9.4 and 16.9.5): with TOP at 0 the counter turns at TOP and at
    /// BOTTOM at once. That happens where OCRnA is TOP and was written in a
    /// PWM mode, into its buffer, before the timer started.
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.detect(cycle, cx);
        self.detect_tn(cycle, cx);
        let mut captures = std::mem::take(&mut self.captures);
        captures.retain(|&at| {
            if at > cycle {
                return true;
            }
            self.count(at);
            self.counter.icr = self.counter.tcnt;
            if self.tifr & ICF == 0 {
                self.raised_at[5] = at;
            }
            self.tifr |= ICF;
            false
        });
        self.captures = captures;
        self.count(cycle);
        self.drive_outputs(cx);
        self.undefined.take().map_or(Ok(()), Err)
    }

    /// Bits 7 to 2 of TCCRnA: COMnx for each compare unit x (section
    /// 16.11.1).
    fn com_mode(&self, x: usize) -> u8 {
        self.tccra >> (6 - 2 * x) & 0b11
    }

    /// Whether COMnx connects unit x's output to its pin: not where it is 0,
    /// nor where it is 1 in a PWM mode, except for OCnA in the modes that
    /// toggle it (tables 16-1 to 16-3).
    fn connects(&self, x: usize) -> bool {
        let mode = self.counter.mode;
        match self.com_mode(x) {
            0 => false,
            1 => !mode.pwm() || x == 0 && mode.toggles_a(),
            _ => true,
        }
    }

    /// Drive each output pin with OCnx while COMnx connects it, and leave it
    /// to the port otherwise (section 16.8). The change is at `cx.cycle`.
    fn drive_outputs(&mut self, cx: &mut BusCx) {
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
        matches | bottom | undefined
    }

    /// The cycle at which a count next does one of the `wanted` events,
    /// assuming no register is written before then.
    fn next_raise(&self, wanted: u16) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        // Any event that can happen at all happens within two trips around
        // the counter, after it has come back from past TOP.
        counter.advance(3 << 16, |events, n| {
            if events & wanted != 0 {
                found = Some((self.synced / division + n) * division);
            }
            found.is_none()
        });
        found
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. A flag raised at one clock edge is seen
    /// by the interrupt logic from the next edge on, as Timer/Counter0's.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let pending = self.tifr & self.timsk;
        let visible =
            |bit: u8| pending & bit != 0 && self.raised_at[bit.trailing_zeros() as usize] < cycle;
        let vectors = self.vectors.by_flag().filter(|&(bit, _)| visible(bit));
        vectors.fold(0, |lines, (_, vector)| lines | 1 << vector)
    }

    /// The next cycle after `cycle` at which [`Timer16::interrupts`] can
    /// change without a register access, or at which the edge detector has
    /// a change of ICPn still to take in. The timer must have caught up to
    /// `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        debug_assert_eq!(self.synced, cycle);
        let enabled = self.timsk & self.flags;
        // Flags already raised but not yet visible.
        let pending = (0..6)
            .filter(|&bit| self.tifr & enabled & (1 << bit) != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        let upcoming = self.next_raise(u16::from(enabled & !self.tifr)).map(|raised| raised + 1);
        // A match changes a connected output at the count itself.
        let output = self.next_raise(self.watched());
        let mut wakes: Vec<u64> = pending.chain(upcoming).chain(output).collect();
        // A count from Tn can raise a flag or change an output, and a change
        // of Tn is still to reach the edge detector.
        if let Some(tn) = self.tn.filter(|_| self.external()) {
            wakes.extend(self.tn_counts.first());
            let sampled = sample_time(cx.clock, cycle);
            let history = cx.nets.readings(tn);
            if history.last().is_some_and(|&(time, _)| time > sampled) {
                wakes.push(cycle + 1);
            }
        }
        if enabled & ICF != 0 {
            wakes.extend(self.captures.iter().map(|&at| at + 1));
            let sampled = sample_time(cx.clock, cycle);
            let history = cx.nets.readings(self.icp);
            if history.last().is_some_and(|&(time, _)| time > sampled) {
                wakes.push(cycle + 1);
            }
        }
        wakes.into_iter().min()
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().find(|&(_, v)| v == vector) {
            self.tifr &= !bit;
        }
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        // Section 16.7: "When the double buffering is enabled, the CPU has
        // access to the OCR1x Buffer Register".
        let counter = &self.counter;
        let [ocr_a, ocr_b, ocr_c] = if counter.mode.pwm() { counter.buffer } else { counter.ocr };
        Ok(match self.layout.model(addr) {
            TIFR1 => self.tifr,
            TIMSK1 => self.timsk,
            TCCR1A => self.tccra,
            TCCR1B => self.tccrb,
            // The force output compare bits are strobes, which read as 0.
            TCCR1C => 0,
            // Reading the low byte of TCNTn or ICRn copies its high byte to
            // TEMP, which a read of the high byte reads (section 16.3).
            TCNT1L => self.low(self.counter.tcnt),
            ICR1L => self.low(self.counter.icr),
            TCNT1H | ICR1H => self.temp,
            // "Reading the OCR1A/B 16-bit registers does not involve using
            // the temporary register."
            OCR1AL => ocr_a as u8,
            OCR1AH => (ocr_a >> 8) as u8,
            OCR1BL => ocr_b as u8,
            OCR1BH => (ocr_b >> 8) as u8,
            OCR1CL => ocr_c as u8,
            OCR1CH => (ocr_c >> 8) as u8,
            _ => unreachable!("not a 16-bit timer register: {addr:#x}"),
        })
    }

    /// The low byte of `value`, with its high byte copied to TEMP.
    fn low(&mut self, value: u16) -> u8 {
        self.temp = (value >> 8) as u8;
        value as u8
    }

    /// The 16-bit value of a write to a low byte, with the high byte from
    /// TEMP.
    fn word(&self, low: u8) -> u16 {
        u16::from(self.temp) << 8 | u16::from(low)
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cx.cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNTn wins over it (section 16.5).
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them.
            TIFR1 => self.tifr &= !(value & self.flags),
            TIMSK1 => self.timsk = value & self.flags,
            // Reserved COMnx bits, of a compare unit there is not, read as
            // 0.
            TCCR1A => self.set_mode(value & (self.com | 0b11), self.tccrb)?,
            TCCR1B => {
                if value & ICNC != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the input capture noise canceler (ICNCn)",
                    });
                }
                let to_tn = value & CS >= 6;
                if to_tn != self.external() {
                    self.switch_tn(to_tn, cx)?;
                }
                // Bit 5 is reserved and reads as 0.
                self.set_mode(self.tccra, value & !(1 << 5))?;
            }
            // Section 16.7.1: a forced compare changes OCnx as COMnx says,
            // without a flag or clearing the counter, in the modes other than
            // PWM (section 16.11.3). Its bits are strobes.
            TCCR1C if !self.counter.mode.pwm() => {
                for x in (0..self.counter.channels).filter(|x| value & 0x80 >> x != 0) {
                    let matched = u16::from(OCFA << x);
                    self.oc = compare_output(self.counter.mode, self.tccra, x, self.oc, matched);
                }
            }
            TCCR1C => {}
            TCNT1H | ICR1H | OCR1AH | OCR1BH | OCR1CH => self.temp = value,
            TCNT1L => {
                self.counter.tcnt = self.word(value);
                self.counter.block_compare = true;
            }
            ICR1L => self.write_icr(value)?,
            OCR1AL => self.write_ocr(0, value),
            OCR1BL => self.write_ocr(1, value),
            OCR1CL => self.write_ocr(2, value),
            _ => unreachable!("not a 16-bit timer register: {addr:#x}"),
        }
        self.drive_outputs(cx);
        Ok(())
    }

    /// Write OCRnx of unit `x`, with its high byte from TEMP. In a PWM mode
    /// the write goes to the buffer, and the compare register takes it at
    /// TOP or BOTTOM as table 16-4 says (section 16.7). "When using fixed TOP
    /// values the unused bits are masked to zero when any of the OCR1x
    /// Registers are written" (section 16.9.3).
    fn write_ocr(&mut self, x: usize, low: u8) {
        let counter = &mut self.counter;
        let mut value = u16::from(self.temp) << 8 | u16::from(low);
        if let Top::Fixed(top) = counter.mode.top {
            value &= top;
        }
        counter.buffer[x] = value;
        if !counter.mode.pwm() {
            counter.ocr[x] = value;
        }
    }

    /// Section 16.6: "The ICR1 Register can only be written when using a
    /// Waveform Generation mode that utilizes the ICR1 Register for defining
    /// the counter’s TOP value."
    fn write_icr(&mut self, low: u8) -> Result<(), PeripheralFault> {
        if !self.capturing() {
            self.counter.icr = self.word(low);
            return Ok(());
        }
        Err(PeripheralFault::Undefined { what: "writing ICRn where it does not set TOP" })
    }

    /// SBI or CBI, which reach TIFRn only. There only setting a bit does
    /// anything.
    pub fn write_bit(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(self.layout.model(addr), TIFR1, "SBI and CBI reach TIFRn only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }

    /// Set the waveform generation mode from WGMn3:0 in TCCRnA and TCCRnB
    /// (table 16-4). A single-slope mode counts up.
    fn set_mode(&mut self, tccra: u8, tccrb: u8) -> Result<(), PeripheralFault> {
        let wgm = tccra & 0b11 | (tccrb >> 1) & 0b1100;
        let mode = Mode::of(wgm)?;
        self.counter.mode = mode;
        if mode.slope == Slope::Single {
            self.counter.down = false;
        }
        self.tccra = tccra;
        self.tccrb = tccrb;
        Ok(())
    }
}

/// The OCnx bits `oc` after a count that did `events`, for unit `x` with
/// its COMnx bits in `tccra`, in `mode`.
///
/// Outside PWM a compare match toggles, clears or sets OCnx (table 16-1).
/// In fast PWM mode COMnx = 2 clears it on a match and sets it at BOTTOM,
/// and 3 the other way round (table 16-2). In the dual-slope modes 2 clears
/// it on a match counting up and sets it on one counting down, and 3 the
/// other way round (table 16-3). There COMnx = 1 toggles OCnA on a match
/// where [`Mode::toggles_a`] says.
///
/// A match acts in the direction of the count that leaves the matched
/// value, and a fast PWM counter's set or clear at BOTTOM comes after the
/// match. That gives the special cases of sections 16.9.3 and 16.9.4: in
/// fast PWM OCRnx at TOP gives a constant output, and in the dual-slope
/// modes OCRnx at BOTTOM gives a constant low output and at TOP a constant
/// high one, for COMnx = 2.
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
        (true, 1) if matched && x == 0 && mode.toggles_a() => oc ^ bit,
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

/// What reports ICPn at an unclear level.
const BY_ICP: &str = "an input capture";
/// What reports Tn at an unclear level.
const BY_TN: &str = "a 16-bit timer's external clock";

/// A 16-bit timer with `channels` compare units, placed where a device has it.
///
/// Its registers and vectors are where `layout` and `vectors` put them. It
/// reads its input capture from `icp` and its external clock from `tn`, where
/// it has one, and drives its compare outputs through `outputs`.
pub fn placed(
    layout: Layout,
    vectors: Vectors,
    channels: usize,
    icp: InputId,
    tn: Option<InputId>,
    outputs: [Option<DriverId>; 3],
) -> Async<Timer16> {
    Async::new(Timer16::placed(layout, vectors, channels, icp, tn, outputs), behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count
/// that changes a connected output, after a write or a handler entry, which
/// can move those cycles, while the capture interrupt is enabled, when ICPn
/// changes, and while the counter counts Tn's edges, when Tn changes.
///
/// The work itself is in [`Timer16::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer16>) {
    loop {
        let (wake, icp, tn) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let icp = (timer.timsk & ICF != 0).then(|| bus.nets.input_net(timer.icp));
            let tn = timer.tn.filter(|_| timer.external()).map(|tn| bus.nets.input_net(tn));
            (timer.next_wake(cycle, bus), icp, tn)
        });
        let waits = iter::once(cx.written())
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(icp.map(|net| cx.changed(net)))
            .chain(tn.map(|net| cx.changed(net)));
        first(waits).await;
    }
}

impl MemoryMapped for Timer16 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer16::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer16::write(self, addr as u16, value as u8, cx)
    }

    fn write_bit(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer16::write_bit(self, addr as u16, bit, value, cx)
    }
}

impl Registers for Timer16 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer16::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.synced), cx) {
            cx.fault(fault);
        }
        let before = self.tifr;
        Timer16::acknowledge(self, vector);
        self.tifr != before
    }
}

#[cfg(test)]
mod tests;
