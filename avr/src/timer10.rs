//! The 10-bit high speed timer: Timer/Counter4 of the ATmega16U4 and
//! ATmega32U4, Atmel-7766J chapter 15, and Timer/Counter1 of the ATtiny261A,
//! 461A and 861A, doc8197C chapter 12.
//!
//! The sections below are Atmel-7766J's. What the ATtinys' timer has otherwise
//! is under its own heading.
//!
//! As the 16-bit timers (`timer16.rs`), the timer is not stepped every
//! cycle. It records the cycle up to which it has counted, catches up when
//! a register is accessed, and can say at which cycle it will next raise
//! an interrupt flag. Its `async` function waits for that cycle.
//!
//! Modelled: normal mode, fast PWM, phase and frequency correct PWM and
//! PWM6, counting to TOP in OCR4C through the timer's own prescaler from
//! the system clock CK or from the PLL's PCK. The 10-bit registers through
//! TC4H, buffered in the PWM modes, the compare matches of units A, B and
//! D, their outputs OC4A, OC4B and OC4D with their forced compares, the
//! complementary outputs /OC4A, /OC4B and /OC4D with the dead time
//! generators, and the overflow and compare interrupt flags.
//!
//! Not modelled, and a fault when selected: the ATmega32U4's fault protection
//! unit (TCCR4D), and the register update lock and enhanced mode (TCCR4E).
//!
//! TOV4, OCF4A, OCF4B and OCF4D trigger the ADC (section 24.9.4), as the flags
//! of the other timers do: see [`crate::adc`].
//!
//! An output reaches its pin through a net of the chip's own, which the
//! timer drives while it connects the output and leaves alone otherwise.
//! The port follows it as `gpio::Takeover::PortValue` says.
//!
//! Each unit's dead time generator (section 15.5) delays the rising edge of
//! OC4x by DT4H and that of /OC4x by DT4L, counted on the timer's clock CK
//! or PCK divided by DTPS4, from the edge of OC4x a count after OCW4x. An
//! edge of OCW4x within the dead time starts it again, so a pulse shorter
//! than it is lost. Section 15.5 and figure 15-6 have the dead time
//! prescaler divide "the Timer/Counter4 clock (PCK or CK)", and figure 15-9
//! has the generators clocked by clkT4, after the timer's prescaler. The
//! model follows the text.
//!
//! The PLL's PLLTM selects the clock (section 15.3), which the system model
//! has. It shares the choice as a [`TimerClock`], and the timer takes it up
//! when it next catches up: the chip polls every peripheral when what they
//! share changes. On PCK the counts fall on PCK's edges, and a flag raised
//! by one is seen from the CPU's edge at or after it.
//!
//! The timing follows the 16-bit timers', from the timing diagrams of
//! section 15.9: a flag is raised by the count that leaves the value that
//! raises it. A compare flag is raised by the count after the match
//! (section 15.4 and figure 15-18), and TOV4 by the count from TOP to
//! BOTTOM (figure 15-16). Writing TCNT4 blocks the compare matches, the
//! match with TOP among them, on the count that follows (section 15.4.2).
//!
//! Section 15.2.4 has the registers pass through synchronisers, which
//! delay a write to TCNT4 by "one and half CPU clock cycles in synchronous
//! mode" (section 15.12.6) and the read back of TCNT4, TC4H and the flags.
//! The model leaves the delays out: a register acts at the cycle it is
//! accessed, as the 16-bit timers' do.
// TODO: measure the synchronisers' delays on hardware.
//!
//! # On the ATtiny261A, 461A and 861A
//!
//! - PCKE of PLLCSR selects PCK, of 64 or 32 MHz ([`crate::fast_pll`]).
//! - The flags and their masks are in TIFR and TIMSK, which Timer/Counter0
//!   shares.
//! - A write of the shadow bits in TCCR1C changes COM1A and COM1B, as doc8197C
//!   section 12.12.3 says.
//! - It has neither the update lock nor the enhanced mode. Their bits are
//!   reserved.
//! - TOV1 alone triggers the ADC (doc8197C table 15-6).
//! - The fault protection unit is modelled.
//!
//! The fault protection unit is an [`EdgeDetector`] on INT0 or, with FPAC1 set,
//! on the analog comparator's ACO (doc8197C section 12.10). An edge while FPEN1
//! is set clears FPEN1 and the COM1x bits, so that the port has the pins again,
//! and sets FPF1, which requests an interrupt with FPIE1 set. Figure 12-19 has
//! FPEN1 between the detector and all the rest, so that an edge does nothing
//! while it is clear.
//!
//! DT1's description has the dead time as "a number of the prescaled
//! timer/counter clocks" (section 12.12.15), and section 12.12.2 has DTPS1
//! divide "the Timer/Counter1 clock (PCK or CK)". The model follows the second,
//! as for the ATmega32U4.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, first};

use super::Shared;
use crate::adc::Trigger;
use crate::edge_detector::{EdgeDetector, Select, Source};
use crate::fast_pll::{Edges, FastClock};
use crate::layout::{Layout, ModelledRegister};
use crate::pll::TimerClock;
use crate::{power, sleep};

// Data-space addresses, of Timer/Counter4 on the ATmega32U4. The ATmega328P
// has no such timer.
pub const TIFR4: u16 = 0x39;
pub const TIMSK4: u16 = 0x72;
pub const TCNT4: u16 = 0xBE;
pub const TC4H: u16 = 0xBF;
pub const TCCR4A: u16 = 0xC0;
pub const TCCR4B: u16 = 0xC1;
pub const TCCR4C: u16 = 0xC2;
pub const TCCR4D: u16 = 0xC3;
pub const TCCR4E: u16 = 0xC4;
pub const OCR4A: u16 = 0xCF;
pub const OCR4B: u16 = 0xD0;
pub const OCR4C: u16 = 0xD1;
pub const OCR4D: u16 = 0xD2;
pub const DT4: u16 = 0xD4;

// Bits of TIFR4 and TIMSK4, sections 15.12.12 and 15.12.13.
pub const TOV: u8 = 1 << 2;
pub const OCFB: u8 = 1 << 5;
pub const OCFA: u8 = 1 << 6;
pub const OCFD: u8 = 1 << 7;
/// The flags there are, which are TIMSK4's bits too.
const FLAGS: u8 = OCFD | OCFA | OCFB | TOV;

// Bits of TCCR4A, section 15.12.1: COM4A and COM4B, FOC4A and FOC4B, and
// PWM4A and PWM4B.
const TCCR4A_FOC_A: u8 = 1 << 3;
const TCCR4A_FOC_B: u8 = 1 << 2;
const TCCR4A_FOC: u8 = TCCR4A_FOC_A | TCCR4A_FOC_B;
const TCCR4A_PWM_A: u8 = 1 << 1;
const TCCR4A_PWM_B: u8 = 1 << 0;

// Bits of TCCR4B, section 15.12.2.
const TCCR4B_PWM4X: u8 = 1 << 7;
const TCCR4B_PSR: u8 = 1 << 6;
const TCCR4B_DTPS: u8 = 0b11 << 4;
const TCCR4B_CS: u8 = 0b1111;

// Bits of TCCR4C, section 15.12.3: the shadows of COM4A and COM4B, then
// COM4D, FOC4D and PWM4D.
const TCCR4C_SHADOWS: u8 = 0b1111 << 4;
const TCCR4C_COM_D: u8 = 0b11 << 2;
const TCCR4C_FOC: u8 = 1 << 1;
const TCCR4C_PWM: u8 = 1;

// Bits of TCCR4D, section 15.12.4: those of the fault protection unit, its
// flag FPF4, and WGM41:40.
const TCCR4D_FAULT_PROTECTION: u8 = 0b1111_1000;
const TCCR4D_FPIE: u8 = 1 << 7;
const TCCR4D_FPEN: u8 = 1 << 6;
const TCCR4D_FPNC: u8 = 1 << 5;
const TCCR4D_FPES: u8 = 1 << 4;
const TCCR4D_FPAC: u8 = 1 << 3;
const TCCR4D_FPF: u8 = 1 << 2;
const TCCR4D_WGM41: u8 = 1 << 1;
const TCCR4D_WGM40: u8 = 1;

// Bits of TCCR4E, section 15.12.5: TLOCK4 and ENHC4. The other bits are
// OC4OE5:0.
const TCCR4E_LOCK_ENHANCED: u8 = 0b11 << 6;

/// TC4H's bits TC49 and TC48, section 15.12.7. TC410 is for enhanced mode.
const TC4H_BITS: u8 = 0b11;

/// The largest value of the 10-bit counter, MAX of section 15.2.5.
const MAX: u16 = 0x3FF;

/// OCR4C after reset, section 15.12.10.
const OCR4C_RESET: u16 = 0xFF;

/// The registers the model implements, sections 15.12.1 to 15.12.14.
pub const REGISTERS: [ModelledRegister; 14] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR4], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK4], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT4], reset: Some(0) },
    ModelledRegister { name: "TC{n}H", bytes: &[TC4H], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR4A], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR4B], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}C", bytes: &[TCCR4C], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}D", bytes: &[TCCR4D], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}E", bytes: &[TCCR4E], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR4A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR4B], reset: Some(0) },
    ModelledRegister { name: "OCR{n}C", bytes: &[OCR4C], reset: Some(OCR4C_RESET as u32) },
    ModelledRegister { name: "OCR{n}D", bytes: &[OCR4D], reset: Some(0) },
    ModelledRegister { name: "DT{n}", bytes: &[DT4], reset: Some(0) },
];

/// What the timer's fault protection unit is wired to, on a chip whose unit is
/// modelled.
#[derive(Clone, Copy, Debug)]
pub struct Protection {
    pub vector: u32,
    /// INT0, and the comparator's ACO.
    pub source: Source,
}

/// Which chip's the timer is.
#[derive(Clone, Copy, Debug)]
pub enum Kind {
    /// The ATmega32U4's Timer/Counter4.
    Atmega16u4,
    /// The ATtiny861A's Timer/Counter1.
    Attiny261(Protection),
}

/// The interrupt vector numbers of the timer on a device, but for the fault
/// protection's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub compd: u32,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors on the ATmega32U4, table 9-1, counted from 0.
    #[cfg(test)]
    pub fn as_on_the_atmega32u4() -> Self {
        Vectors { compa: 38, compb: 39, compd: 40, ovf: 41 }
    }

    /// Each flag's bit in TIFR4 with its vector.
    fn by_flag(self) -> [(u8, u32); 4] {
        let Vectors { compa, compb, compd, ovf } = self;
        [(TOV, ovf), (OCFA, compa), (OCFB, compb), (OCFD, compd)]
    }
}

/// The compare units, A, B, C and D, by their index in [`Counter::ocr`].
const A: usize = 0;
const B: usize = 1;
const C: usize = 2;
const D: usize = 3;

/// The compare units that raise a flag, with it. Unit C sets TOP instead.
const FLAGGED: [(usize, u8); 3] = [(A, OCFA), (B, OCFB), (D, OCFD)];

// What a count does besides raising flags, in the bits above them.
/// The counter, past TOP, wrapped from MAX to 0.
const WRAPPED: u32 = 1 << 8;
/// The shift of the bits that say which units' OC4x the count raised, one
/// per unit.
const ROSE: u32 = 9;
/// The shift of the bits that say which units' OC4x the count lowered.
const FELL: u32 = 13;
/// The count changed an output, OC4x.
const OUTPUT: u32 = 0xFF << ROSE;

/// How the counter counts, which PWM4x and WGM41:40 select (table 15-18).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// No PWM4x is set: from BOTTOM to TOP, with the compare registers not
    /// buffered (section 15.8.1).
    Normal,
    /// From BOTTOM to TOP, taking the buffers and setting TOV4 at TOP
    /// (section 15.8.2), as in single-slope PWM6 mode (section 15.8.4).
    FastPwm,
    /// Up from BOTTOM to TOP and down again, taking the buffers and setting
    /// TOV4 at BOTTOM (section 15.8.3), as in dual-slope PWM6 mode (section
    /// 15.8.4).
    PhaseAndFrequencyCorrect,
}

/// The counter and its waveform outputs, separate from the bookkeeping, so
/// that the same code advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    /// TCNT4, of 10 bits.
    tcnt: u16,
    /// OCR4A to OCR4D, of 10 bits, as the counter compares with them. OCR4C
    /// is TOP.
    ocr: [u16; 4],
    /// The compare registers as last written, which a buffered register
    /// takes at TOP or BOTTOM (section 15.4).
    buffer: [u16; 4],
    mode: Mode,
    /// For each compare unit, whether its PWM4x bit is set: whether it
    /// makes a PWM waveform, from a buffered compare register. OCR4C is
    /// buffered in the PWM modes.
    pwm: [bool; 4],
    /// COM4x of each compare unit but C.
    com: [u8; 4],
    /// The counter counts down.
    down: bool,
    /// TCNT4 was written, or the timer reset, so the next count ignores
    /// compare matches, as the 16-bit timers' do.
    block_compare: bool,
    /// The waveform outputs OCW4x, one bit per compare unit.
    ocw: u8,
    /// The outputs of the dead time generators, OC4x, one bit per compare
    /// unit: OCW4x a count later (section 15.6).
    oc: u8,
}

impl Counter {
    /// Whether compare register `x` is buffered.
    fn buffered(&self, x: usize) -> bool {
        self.mode != Mode::Normal && (x == C || self.pwm[x])
    }

    /// Count once and return what the count does: the flags it raises, and
    /// [`WRAPPED`] and [`OUTPUT`].
    ///
    /// Section 15.8.1 to 15.8.3: the counter counts from BOTTOM to TOP, in
    /// OCR4C, then restarts from BOTTOM, or in phase and frequency correct
    /// mode counts down again. A counter past TOP counts on to MAX, as the
    /// 10-bit counter it is, and wraps to 0.
    ///
    /// Section 15.12.13: TOV4 is set "at the same clock cycle when the
    /// counter is reset to BOTTOM", or in phase and frequency correct mode
    /// "at the same clock cycle when zero is clocked to the counter". Figures
    /// 15-13 and 15-14 have the buffers taken with it.
    fn tick(&mut self) -> u32 {
        let value = self.tcnt;
        let compare = !std::mem::take(&mut self.block_compare);
        let mut events = 0;
        // Section 15.6: "the Output Compare (OC4x) is delayed from the
        // Waveform Output (OCW4x) by one timer clock cycle".
        let (rose, fell) = (self.ocw & !self.oc, self.oc & !self.ocw);
        events |= u32::from(rose) << ROSE | u32::from(fell) << FELL;
        self.oc = self.ocw;
        let mut matched = 0u8;
        if compare {
            for (x, flag) in FLAGGED {
                if value == self.ocr[x] {
                    events |= u32::from(flag);
                    matched |= 1 << x;
                }
            }
        }
        let at_top = compare && value == self.ocr[C];
        let mut bottom = false;
        if self.mode == Mode::PhaseAndFrequencyCorrect {
            if value == 0 {
                self.down = false;
            } else if at_top && !self.down {
                self.down = true;
            }
        }
        if self.down {
            self.tcnt = value - 1;
            bottom = self.tcnt == 0;
        } else if at_top && self.mode != Mode::PhaseAndFrequencyCorrect {
            self.tcnt = 0;
            bottom = true;
        } else if value == MAX {
            self.tcnt = 0;
            events |= WRAPPED;
        } else {
            self.tcnt = value + 1;
        }
        if bottom {
            events |= u32::from(TOV);
            if self.mode != Mode::Normal {
                for x in 0..4 {
                    if self.buffered(x) {
                        self.ocr[x] = self.buffer[x];
                    }
                }
            }
        }
        for (x, _) in FLAGGED {
            self.ocw = self.waveform(x, matched & 1 << x != 0, bottom);
        }
        events
    }

    /// OCW4x after a count, for unit `x` where the count leaves a match or
    /// reaches BOTTOM.
    ///
    /// Outside PWM a match toggles, clears or sets OCW4x (table 15-5). In
    /// fast PWM COM4x = 2 clears it on a match and sets it at BOTTOM, and 3
    /// the other way round (table 15-6). In phase and frequency correct mode
    /// 2 clears it on a match counting up and sets it on one counting down,
    /// and 3 the other way round (table 15-7).
    ///
    /// A match acts in the direction of the count that leaves the matched
    /// value, and the set or clear at BOTTOM of fast PWM comes after the
    /// match, as on the 16-bit timers. In fast PWM OCR4x at 0 gives a spike
    /// of one count, and at TOP a constant output, as section 15.8.2 has
    /// for "BOTTOM" and "MAX". In phase and frequency correct mode OCR4x at
    /// BOTTOM gives a constant low output and at TOP a constant high one,
    /// for COM4x = 2, as section 15.8.3 says.
    fn waveform(&self, x: usize, matched: bool, bottom: bool) -> u8 {
        let bit = 1 << x;
        let to = |high: bool| if high { self.ocw | bit } else { self.ocw & !bit };
        match (self.pwm[x], self.com[x]) {
            #[expect(clippy::match_same_arms, reason = "the arms are in order of precedence")]
            (_, 0) => self.ocw,
            (false, 1) if matched => self.ocw ^ bit,
            (false, 2) if matched => to(false),
            (false, 3) if matched => to(true),
            (false, _) => self.ocw,
            (true, com) => {
                let inverting = com == 3;
                match self.mode {
                    Mode::PhaseAndFrequencyCorrect if matched => to(self.down != inverting),
                    Mode::PhaseAndFrequencyCorrect => self.ocw,
                    _ if bottom => to(!inverting),
                    _ if matched => to(inverting),
                    _ => self.ocw,
                }
            }
        }
    }

    /// Counts until the counter holds a value at which the following count
    /// does something other than add or take away one.
    fn quiet(&self) -> u64 {
        let value = self.tcnt;
        // BOTTOM, in phase and frequency correct mode, turns the counter.
        let turns = self.mode == Mode::PhaseAndFrequencyCorrect && value == 0;
        if self.block_compare || self.oc != self.ocw || turns {
            return 0;
        }
        let ocr = [self.ocr[A], self.ocr[B], self.ocr[D]];
        let quiet = if self.down {
            // The count from 1 reaches BOTTOM.
            let below = ocr.into_iter().chain([1]).filter(|&target| target <= value);
            below.map(|target| value - target).fold(value, u16::min)
        } else {
            let above = ocr.into_iter().chain([self.ocr[C]]).filter(|&target| target >= value);
            above.map(|target| target - value).fold(MAX - value, u16::min)
        };
        u64::from(quiet)
    }

    /// Count `ticks` times, calling `act(events, n)` for the n-th count
    /// (starting at 1) whenever it does more than count. Stops early when
    /// `act` returns false. Runs of counts where nothing happens are
    /// skipped in one step.
    fn advance(&mut self, ticks: u64, mut act: impl FnMut(u32, u64) -> bool) {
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
                if events != 0 && !act(events, done) {
                    return;
                }
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct Timer10 {
    counter: Counter,
    tccra: u8,
    tccrb: u8,
    tccrc: u8,
    tccrd: u8,
    tccre: u8,
    timsk: u8,
    tifr: u8,
    /// The high bits of a 10-bit access, section 15.11.
    tc4h: u8,
    dt: u8,
    /// For each bit of TIFR4, the cycle at which its flag was raised.
    raised_at: [u64; 8],
    /// The cycle up to which the counter has been advanced.
    synced: u64,
    /// The clock the timer counts on, as it last took it up.
    clock: FastClock,
    /// The edge of that clock from which the prescaler counts, where PSR4
    /// or a change of clock last reset it.
    prescaled_from: u64,
    /// What the counter did that the datasheet does not cover, for the next
    /// catch-up to fault with.
    undefined: Option<PeripheralFault>,
    /// PWM6 mode is selected: OCW4A makes the waveform of every output
    /// (section 15.8.4).
    pwm6: bool,
    /// For each compare unit, the edge of the timer's clock at which its
    /// dead time generator's dead time ends, from the last edge of OC4x.
    settles_at: [Option<u64>; 4],
    /// The driver of the net to the pin of each output, in the order of
    /// [`PINS`], for those that have a pin.
    outputs: [Option<DriverId>; 6],
    /// What each output's driver was last asked to do.
    driven: [Drive; 6],
    /// The flags that trigger the ADC, each with what it is wired to.
    triggers: Vec<(u8, Trigger)>,
    /// The flags whose trigger is driven high.
    triggering: u8,
    kind: Kind,
    /// The fault protection unit's, where it is modelled.
    detector: Option<EdgeDetector>,
    /// The cycle at which FPF1 was raised.
    protected_at: u64,
    /// Whether a power reduction register has stopped the timer's clock.
    stopped: bool,
    layout: Layout,
    vectors: Vectors,
}

/// The compare units with an output.
const OUTPUTS: [usize; 3] = [A, B, D];

/// The outputs, as the bits OC4OE0 to OC4OE5 of TCCR4E name them (section
/// 15.12.5): /OC4A, OC4A, /OC4B, OC4B, /OC4D and OC4D, each by its compare
/// unit and whether it is the complementary output.
pub const PINS: [(usize, bool); 6] =
    [(A, true), (A, false), (B, true), (B, false), (D, true), (D, false)];

impl Timer10 {
    /// The timer of `kind` as after reset, with its registers and vectors
    /// where a device has them, and its outputs, in the order of [`PINS`],
    /// driven by `outputs`.
    pub fn placed(
        kind: Kind,
        layout: Layout,
        vectors: Vectors,
        outputs: [Option<DriverId>; 6],
    ) -> Self {
        let detector = match kind {
            Kind::Atmega16u4 => None,
            Kind::Attiny261(protection) => {
                Some(EdgeDetector::new(protection.source, "a timer's fault protection"))
            }
        };
        let ocr = [0, 0, OCR4C_RESET, 0];
        let counter = Counter {
            tcnt: 0,
            ocr,
            buffer: ocr,
            mode: Mode::Normal,
            pwm: [false; 4],
            com: [0; 4],
            down: false,
            block_compare: true,
            ocw: 0,
            oc: 0,
        };
        Timer10 {
            pwm6: false,
            settles_at: [None; 4],
            outputs,
            driven: [Drive::HighZ; 6],
            triggers: Vec::new(),
            triggering: 0,
            counter,
            tccra: 0,
            tccrb: 0,
            tccrc: 0,
            tccrd: 0,
            tccre: 0,
            timsk: 0,
            tifr: 0,
            tc4h: 0,
            dt: 0,
            raised_at: [0; 8],
            synced: 0,
            clock: FastClock::System,
            prescaled_from: 0,
            undefined: None,
            kind,
            detector,
            protected_at: 0,
            stopped: false,
            layout,
            vectors,
        }
    }

    /// The timer with `triggers`, flags that trigger the ADC, each with what
    /// it is wired to (section 24.9.4).
    pub fn with_triggers(mut self, triggers: Vec<(u8, Trigger)>) -> Self {
        self.triggers = triggers;
        self
    }

    /// The flags that are clear and that the ADC follows, so that their rise
    /// matters at the cycle it comes.
    fn awaited(&self, nets: &Nets) -> u8 {
        let followed = |trigger: &Trigger| nets.level(trigger.selected) == Level::High;
        let flags = self.triggers.iter().filter(|(_, wired)| followed(wired));
        flags.fold(0, |all, (flag, _)| all | flag) & !self.tifr
    }

    /// Drive the nets of the ADC's triggers as their flags are now.
    fn triggers_drive(&mut self, cx: &mut BusCx) {
        for &(flag, wired) in &self.triggers {
            let set = self.tifr & flag != 0;
            if set != (self.triggering & flag != 0) {
                cx.drive(wired.driver, if set { Drive::High } else { Drive::Low });
                self.triggering ^= flag;
            }
        }
    }

    /// Edges of the timer's clock per count, or `None` while the timer is
    /// stopped. Table 15-14: CS43:0 from 1 to 15 divide CK or PCK by 1 to
    /// 16384.
    fn division(&self) -> Option<u64> {
        match self.tccrb & TCCR4B_CS {
            0 => None,
            cs => Some(1 << (cs - 1)),
        }
    }

    /// The clock that the PLL selects for the timer, of what the chip's
    /// peripherals share.
    fn clock_selected(&self, shared: &Shared) -> FastClock {
        match (self.kind, shared.timer_clock) {
            (Kind::Attiny261(_), _) => shared.fast_clock,
            (Kind::Atmega16u4, TimerClock::System) => FastClock::System,
            (Kind::Atmega16u4, TimerClock::Pll(None)) => FastClock::Stopped,
            (Kind::Atmega16u4, TimerClock::Pll(Some(pck))) => {
                FastClock::Pck { from: pck.from, edges: Edges::Free(pck) }
            }
        }
    }

    /// Catch up with every count at or before `cycle`. The counts fall on
    /// the edges of the timer's clock a whole number of divisions after the
    /// prescaler's reset.
    fn count(&mut self, cycle: u64, clock: &Clock) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        let ticking = self.clock != FastClock::Stopped;
        if let Some(division) = self.division().filter(|_| ticking) {
            let from = self.prescaled_from;
            let first = (self.clock.edges_by(self.synced, clock) - from) / division;
            let ticks = (self.clock.edges_by(cycle, clock) - from) / division - first;
            let (dt, dead_time_division) = (self.dt, self.dead_time_division());
            let (tifr, raised_at) = (&mut self.tifr, &mut self.raised_at);
            let (undefined, settles_at) = (&mut self.undefined, &mut self.settles_at);
            let timer_clock = self.clock;
            self.counter.advance(ticks, |events, n| {
                let raised = events as u8;
                let edge = from + (first + n) * division;
                // Section 15.5: the dead time counter "is loaded with a
                // 4-bit DT4H or DT4L value from DT4 I/O register, depending
                // on the edge of the Waveform Output (OCW4x)".
                for (x, settles_at) in settles_at.iter_mut().enumerate() {
                    let dead_time =
                        match (events >> (ROSE + x as u32) & 1, events >> (FELL + x as u32) & 1) {
                            (1, _) => dt >> 4,
                            (_, 1) => dt & 0xF,
                            _ => continue,
                        };
                    *settles_at = Some(edge + u64::from(dead_time) * dead_time_division);
                }
                for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                    if raised & !*tifr & (1 << bit) != 0 {
                        *raised_at = timer_clock.cycle_of(edge, clock);
                    }
                }
                *tifr |= raised;
                if events & WRAPPED != 0 {
                    undefined.get_or_insert(PeripheralFault::Undefined {
                        what: "a 10-bit timer's counter wrapping from MAX past TOP (OCRnC)",
                    });
                }
                true
            });
        }
        self.synced = cycle;
    }

    /// Catch up with every count and every trigger of the fault protection at
    /// or before `cycle`, then take up the clock that the PLL selects.
    ///
    /// The datasheet does not cover a counter past TOP. In normal mode it
    /// reaches TOP and "restarts from BOTTOM" (section 15.8.1), but where
    /// TCNT4 was written past OCR4C, or OCR4C below TCNT4, it does not say
    /// what the counter does. The model counts on to MAX and faults as the
    /// counter wraps.
    ///
    /// Nor does it say what changing the clock does to a running timer.
    /// Section 15.3.1 sets PLLTM up before the timer starts. The model
    /// faults, and restarts the prescaler on the new clock of a stopped
    /// timer.
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.protect(cycle, cx);
        self.count(cycle, cx.clock);
        let selected = self.clock_selected(cx.shared::<Shared>());
        if selected != self.clock {
            let continues = selected.continues(&self.clock);
            self.clock = selected;
            if !continues {
                if self.division().is_some() {
                    let what = match self.kind {
                        Kind::Atmega16u4 => {
                            "changing Timer/Counter4's clock while it counts (PLLFRQ PLLTM)"
                        }
                        Kind::Attiny261(_) => {
                            "changing Timer/Counter1's clock while it counts (PLLCSR)"
                        }
                    };
                    self.undefined.get_or_insert(PeripheralFault::Unmodelled { what });
                }
                self.prescaled_from = self.clock.edges_by(cycle, cx.clock);
                self.settles_at = [None; 4];
            }
        }
        if self.division().is_some() {
            self.clock_check(cycle, cx.clock);
        }
        self.outputs_drive(cx);
        self.triggers_drive(cx);
        self.undefined.take().map_or(Ok(()), Err)
    }

    /// Trigger the fault protection at the first edge of its source at or
    /// before `cycle` that finds FPEN1 set, which it clears.
    ///
    /// doc8197C section 12.10: "the COM1x bits are cleared, Output Comparators
    /// are disconnected from the PWM output pins and PORTB register bits are
    /// connected to the PWM output pins".
    fn protect(&mut self, cycle: u64, cx: &mut BusCx) {
        let is_enabled = self.tccrd & TCCR4D_FPEN != 0;
        let Some(detector) = &mut self.detector else { return };
        let found = detector.run(cycle, is_enabled, cx);
        let Some(&at) = found.first().filter(|_| is_enabled) else { return };
        self.count(at, cx.clock);
        self.tccra &= !TCCR4C_SHADOWS;
        self.tccrc &= !TCCR4C_COM_D;
        self.counter.com = [0; 4];
        if self.tccrd & TCCR4D_FPF == 0 {
            self.protected_at = at;
        }
        self.tccrd = self.tccrd & !TCCR4D_FPEN | TCCR4D_FPF;
    }

    /// Edges of the timer's clock per count of the dead time generators.
    /// Table 15-13: DTPS41:40 divide the clock by 1, 2, 4 or 8.
    fn dead_time_division(&self) -> u64 {
        1 << ((self.tccrb & TCCR4B_DTPS) >> 4)
    }

    /// Whether unit `x`'s dead time generator inserts dead times: in a PWM
    /// mode with COM4x = 1, which connects the complementary outputs
    /// (section 15.5).
    fn inserts_dead_time(&self, x: usize) -> bool {
        self.counter.pwm[x] && self.counter.com[x] == 1
    }

    /// The outputs of unit `x`'s dead time generator, OC4x and /OC4x, at
    /// edge `edge` of the timer's clock.
    ///
    /// Section 15.5: each follows OC4x, with its rising edge delayed by the
    /// dead time where the generator inserts one (figure 15-8). PWM4X
    /// inverts both, which "will also cause both outputs to be high during
    /// the dead time" (section 15.12.2), for a unit in a PWM mode.
    fn generator(&self, x: usize, edge: u64) -> (bool, bool) {
        let high = self.counter.oc & 1 << x != 0;
        let settled = !self.inserts_dead_time(x) || self.settles_at[x].is_none_or(|at| edge >= at);
        let inverted = self.tccrb & TCCR4B_PWM4X != 0 && self.counter.pwm[x];
        ((high && settled) != inverted, (!high && settled) != inverted)
    }

    /// What drives output `i` of [`PINS`] where the timer connects it: the
    /// dead time generator of a compare unit, and whether its
    /// complementary output.
    ///
    /// Tables 15-2, 15-3 and 15-5: OC4x is connected while COM4x is not 0,
    /// and /OC4x with COM4x = 1 in a PWM mode. Table 15-4: in PWM6 mode
    /// generator A drives every output whose OC4OEn is set while COM4x is
    /// not 0, its /OC4A the complementary output where COM4x = 1 and its
    /// OC4A otherwise. Its rows of unit D repeat the names of unit A's, with
    /// OC4OE4 and OC4OE5, which are those of /OC4D and OC4D (section
    /// 15.12.5).
    fn source(&self, i: usize) -> Option<(usize, bool)> {
        let (x, complementary) = PINS[i];
        let com = self.counter.com[x];
        if com == 0 {
            None
        } else if self.pwm6 {
            (self.tccre & 1 << i != 0).then_some((A, complementary && com == 1))
        } else if complementary {
            self.inserts_dead_time(x).then_some((x, true))
        } else {
            Some((x, false))
        }
    }

    /// Drive each output's pin with what the timer connects to it, and leave
    /// it to the port otherwise (section 15.6). The change is at the cycle
    /// the timer has caught up to.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let edge = self.clock.edges_by(self.synced, cx.clock);
        for i in 0..PINS.len() {
            let Some(driver) = self.outputs[i] else { continue };
            let drive = match self.source(i) {
                None => Drive::HighZ,
                Some((x, complementary)) => {
                    let (oc, oc_complement) = self.generator(x, edge);
                    let high = if complementary { oc_complement } else { oc };
                    if high { Drive::High } else { Drive::Low }
                }
            };
            if drive != self.driven[i] {
                self.driven[i] = drive;
                cx.drive(driver, drive);
            }
        }
    }

    /// The events of a count that the timer has to wake for besides the
    /// flags: a change of an output connected to a pin, and a wrap past
    /// TOP, which faults.
    fn watched(&self) -> u32 {
        let connected =
            (0..PINS.len()).any(|i| self.outputs[i].is_some() && self.source(i).is_some());
        if connected { OUTPUT | WRAPPED } else { WRAPPED }
    }

    /// Fault where the timer counts on a PCK the datasheet does not
    /// cover: one that does not run, one from a PLL that has not locked, and
    /// one too slow for the system clock.
    fn clock_check(&mut self, cycle: u64, clock: &Clock) {
        let what = match (self.kind, self.clock) {
            (_, FastClock::System) => None,
            // doc8197C section 12.2.4: "The system clock frequency must be
            // lower than half of the PCK frequency".
            (Kind::Attiny261(_), selected) => selected.unusable(2, cycle, clock),
            (Kind::Atmega16u4, FastClock::Pck { from, edges: Edges::Free(pck) }) => {
                if clock.time_of_edge(cycle) < from {
                    // Section 15.3.1: firmware polls PLOCK before it selects
                    // PCK.
                    Some("Timer/Counter4 counting on the PLL before it locks (PLLCSR PLOCK)")
                } else if !pck.outruns(clock.nominal_hz()) {
                    // Section 15.2.4: "The system clock frequency must be lower
                    // than half of the PCK frequency ... If the frequency of
                    // the system clock is too high, it is a risk that data or
                    // control values are lost."
                    Some(
                        "Timer/Counter4 on a PCK not faster than twice the system clock (PLLFRQ \
                         PLLTM)",
                    )
                } else {
                    None
                }
            }
            (Kind::Atmega16u4, _) => {
                Some("Timer/Counter4 counting on the PLL while it is disabled (PLLCSR PLLE)")
            }
        };
        if let Some(what) = what {
            self.undefined.get_or_insert(PeripheralFault::Undefined { what });
        }
    }

    /// The cycle at which a count next raises one of the `wanted` flags or
    /// wraps, assuming no register is written before then.
    fn next_raise(&self, wanted: u32, clock: &Clock) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 || self.clock == FastClock::Stopped {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        let from = self.prescaled_from;
        let first = (self.clock.edges_by(self.synced, clock) - from) / division;
        // Any event that can happen at all happens within two trips around
        // the counter.
        counter.advance(2 << 10, |events, n| {
            if events & wanted != 0 {
                found = Some(from + (first + n) * division);
            }
            found.is_none()
        });
        found.map(|edge| self.clock.cycle_of(edge, clock))
    }

    /// Whether the fault protection requests its interrupt.
    fn is_protecting(&self) -> bool {
        self.tccrd & (TCCR4D_FPIE | TCCR4D_FPF) == TCCR4D_FPIE | TCCR4D_FPF
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. A flag raised at one clock edge is seen
    /// by the interrupt logic from the next edge on, as the other timers'.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let pending = self.tifr & self.timsk;
        let visible =
            |bit: u8| pending & bit != 0 && self.raised_at[bit.trailing_zeros() as usize] < cycle;
        let vectors = self.vectors.by_flag().into_iter().filter(|&(bit, _)| visible(bit));
        let lines = vectors.fold(0, |lines, (_, vector)| lines | 1 << vector);
        match self.kind {
            Kind::Attiny261(Protection { vector, .. })
                if self.is_protecting() && self.protected_at < cycle =>
            {
                lines | 1 << vector
            }
            _ => lines,
        }
    }

    /// The next cycle after `cycle` at which [`Timer10::interrupts`] or an
    /// output can change without a register access, at which one of the flags
    /// `awaited` triggers the ADC, or at which the counter wraps past TOP,
    /// which faults. The timer must have caught up to `cycle`.
    fn next_wake(&self, cycle: u64, awaited: u8, cx: &BusCx) -> Option<u64> {
        debug_assert_eq!(self.synced, cycle);
        let clock = cx.clock;
        let enabled = self.timsk & FLAGS;
        // Flags already raised but not yet visible.
        let pending = (0..8)
            .filter(|&bit| self.tifr & enabled & (1 << bit) != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        let upcoming =
            self.next_raise(u32::from(enabled & !self.tifr), clock).map(|raised| raised + 1);
        let wrap = self.next_raise(self.watched() | u32::from(awaited), clock);
        let edge = self.clock.edges_by(cycle, clock);
        let settles = (0..4)
            .filter(|&x| self.inserts_dead_time(x))
            .filter_map(|x| self.settles_at[x].filter(|&at| at > edge))
            .map(|at| self.clock.cycle_of(at, clock));
        let detector = self.detector.iter().filter(|_| self.tccrd & TCCR4D_FPEN != 0);
        let triggers = detector.filter_map(|detector| detector.next_wake(cycle, cx));
        let protected =
            Some(self.protected_at + 1).filter(|&visible| self.is_protecting() && visible > cycle);
        pending.chain(upcoming).chain(wrap).chain(settles).chain(triggers).chain(protected).min()
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().into_iter().find(|&(_, v)| v == vector) {
            self.tifr &= !bit;
        }
        if matches!(self.kind, Kind::Attiny261(protection) if protection.vector == vector) {
            self.tccrd &= !TCCR4D_FPF;
        }
    }

    /// Fault an access of the CPU to TIFR or TIMSK, which Timer/Counter0
    /// shares, while the timer's clock is stopped, unless it is `harmless`, as
    /// [`Timer::stopped_check`](crate::timer::Timer::stopped_check) says.
    fn stopped_check(&self, harmless: bool, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.stopped && !harmless && !cx.outside() {
            return Err(PeripheralFault::Undefined { what: power::STOPPED_ACCESS });
        }
        Ok(())
    }

    /// The low byte of the 10-bit `value`, with its high bits copied to
    /// TC4H. Section 15.11: "When the low byte of a 10-bit register is read
    /// by the CPU, the high byte of the 10-bit register is copied into the
    /// TC4H register in the same clock cycle as the low byte is read."
    fn low(&mut self, value: u16) -> u8 {
        self.tc4h = (value >> 8) as u8;
        value as u8
    }

    /// The 10-bit value of a write to a low byte, with the high bits from
    /// TC4H (section 15.11).
    fn word(&self, low: u8) -> u16 {
        u16::from(self.tc4h) << 8 | u16::from(low)
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        // Section 15.4: "the most recently written value always will read
        // out of OCR4A, OCR4B, OCR4C, or OCR4D".
        let ocr = self.counter.buffer;
        Ok(match self.layout.model(addr) {
            TIFR4 => {
                self.stopped_check(self.tifr == 0, cx)?;
                self.layout.flags_read(self.tifr)
            }
            TIMSK4 => {
                self.stopped_check(self.timsk == 0, cx)?;
                self.layout.flags_read(self.timsk)
            }
            TCNT4 => self.low(self.counter.tcnt),
            TC4H => self.tc4h,
            // The force output compare bits are strobes, which read as 0,
            // as PSR4 does (sections 15.12.1 to 15.12.3).
            TCCR4A => self.tccra,
            TCCR4B => self.tccrb,
            TCCR4C => self.tccra & TCCR4C_SHADOWS | self.tccrc,
            TCCR4D => self.tccrd,
            TCCR4E => self.tccre,
            OCR4A => self.low(ocr[A]),
            OCR4B => self.low(ocr[B]),
            OCR4C => self.low(ocr[C]),
            OCR4D => self.low(ocr[D]),
            DT4 => self.dt,
            _ => unreachable!("not a Timer/Counter4 register: {addr:#x}"),
        })
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cx.cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNT4 wins over it (section 15.3: "A CPU write overrides
    /// (has priority over) all counter clear or count operations").
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        let is_tiny = matches!(self.kind, Kind::Attiny261(_));
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them (section 15.12.13).
            TIFR4 => {
                let value = self.layout.flags_written(value) & FLAGS;
                self.stopped_check(value & self.tifr == 0, cx)?;
                self.tifr &= !value;
            }
            TIMSK4 => {
                let value = self.layout.flags_written(value) & FLAGS;
                self.stopped_check(value == self.timsk, cx)?;
                self.timsk = value;
            }
            // Section 15.12.6: "the Timer/Counter4 always starts counting up
            // after writing the TCNT4 register".
            TCNT4 => {
                self.counter.tcnt = self.word(value);
                self.counter.block_compare = true;
                self.counter.down = false;
            }
            TC4H => {
                if !is_tiny && value & !TC4H_BITS & 0b111 != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "Timer/Counter4's enhanced mode (TC4H TC410)",
                    });
                }
                self.tc4h = value & TC4H_BITS;
            }
            register @ (TCCR4A | TCCR4B | TCCR4C | TCCR4D | TCCR4E) => {
                self.control_write(register, value, cx)?;
            }
            OCR4A => self.ocr_write(A, self.word(value)),
            OCR4B => self.ocr_write(B, self.word(value)),
            // Section 15.12.10: "if a smaller value than three is written
            // to the Output Compare Register C, the value is automatically
            // replaced by three".
            OCR4C => self.ocr_write(C, self.word(value).max(3)),
            OCR4D => self.ocr_write(D, self.word(value)),
            DT4 => self.dt = value,
            _ => unreachable!("not a Timer/Counter4 register: {addr:#x}"),
        }
        // Section 15.4.3: "Changing the COM4x1:0 bits will take effect
        // immediately."
        self.outputs_drive(cx);
        self.triggers_drive(cx);
        Ok(())
    }

    /// Write a control register, TCCR4A to TCCR4E.
    fn control_write(
        &mut self,
        register: u16,
        value: u8,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_tiny = matches!(self.kind, Kind::Attiny261(_));
        match register {
            TCCR4A => {
                let (tccrb, tccrc, tccrd) = (self.tccrb, self.tccrc, self.tccrd);
                self.configure(value & !TCCR4A_FOC, tccrb, tccrc, tccrd)?;
                self.force(value & TCCR4A_FOC_A != 0, A);
                self.force(value & TCCR4A_FOC_B != 0, B);
            }
            TCCR4B => {
                let (tccra, tccrc, tccrd) = (self.tccra, self.tccrc, self.tccrd);
                // Section 15.12.2: the prescaler reset "will always read as
                // zero".
                self.configure(tccra, value & !TCCR4B_PSR, tccrc, tccrd)?;
                if value & TCCR4B_PSR != 0 {
                    self.prescaled_from = self.clock.edges_by(cx.cycle, cx.clock);
                }
            }
            // Section 15.12.3: bits 7 to 4 are "the shadow bits" of COM4A and
            // COM4B. The datasheet does not say whether writing them changes
            // TCCR4A, so the model faults where a write would.
            TCCR4C if !is_tiny && value & TCCR4C_SHADOWS != self.tccra & TCCR4C_SHADOWS => {
                return Err(PeripheralFault::Unmodelled {
                    what: "writing COM4A and COM4B through their shadow bits in TCCR4C",
                });
            }
            TCCR4C => {
                let tccra = self.tccra & !TCCR4C_SHADOWS | value & TCCR4C_SHADOWS;
                let (tccrb, tccrd) = (self.tccrb, self.tccrd);
                self.configure(tccra, tccrb, value & (TCCR4C_COM_D | TCCR4C_PWM), tccrd)?;
                self.force(value & TCCR4C_FOC != 0, D);
            }
            TCCR4D => {
                if !is_tiny && value & TCCR4D_FAULT_PROTECTION != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "Timer/Counter4's fault protection unit (TCCR4D)",
                    });
                }
                // FPF4 is a flag that only the unit raises.
                let flag = self.tccrd & !value & TCCR4D_FPF;
                let (tccra, tccrb, tccrc) = (self.tccra, self.tccrb, self.tccrc);
                self.configure(tccra, tccrb, tccrc, value & !TCCR4D_FPF | flag)?;
                if let Some(detector) = &mut self.detector {
                    detector.select(Select {
                        comparator: value & TCCR4D_FPAC != 0,
                        rising: value & TCCR4D_FPES != 0,
                        cancels_noise: value & TCCR4D_FPNC != 0,
                    });
                }
            }
            // The ATtinys' other bits are reserved.
            TCCR4E if is_tiny => self.tccre = value & !TCCR4E_LOCK_ENHANCED,
            TCCR4E => {
                if value & TCCR4E_LOCK_ENHANCED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "Timer/Counter4's register update lock and enhanced mode \
                               (TCCR4E TLOCK4, ENHC4)",
                    });
                }
                // OC4OE5:0 connect the pins in the PWM6 modes only.
                self.tccre = value;
            }
            _ => unreachable!("not a control register of Timer/Counter4: {register:#x}"),
        }
        Ok(())
    }

    /// Write OCR4x of unit `x`. In a PWM mode the write goes to the buffer,
    /// and the compare register takes it at TOP or BOTTOM as table 15-18
    /// says (section 15.4).
    fn ocr_write(&mut self, x: usize, value: u16) {
        let counter = &mut self.counter;
        counter.buffer[x] = value;
        if !counter.buffered(x) {
            counter.ocr[x] = value;
        }
    }

    /// Section 15.4.1: a forced compare, where `forced`, changes OCW4x of
    /// unit `x` as COM4x says, without a flag or clearing the counter. It
    /// is "only active" outside PWM (section 15.12.1).
    fn force(&mut self, forced: bool, x: usize) {
        if forced && !self.counter.pwm[x] {
            self.counter.ocw = self.counter.waveform(x, true, false);
        }
    }

    /// Take up the mode and the compare output modes of TCCR4A to TCCR4D:
    /// PWM4x and WGM41:40 select the mode (table 15-18), and COM4x what unit
    /// x does with its output.
    ///
    /// What the datasheet does not cover faults: a unit outside PWM with its
    /// output connected while another makes the counter count for PWM,
    /// PWM4X, which inverts the dead time generator's outputs, with an
    /// output connected outside PWM, where the generator is "working like a
    /// synchronizer" (section 15.6), and in PWM6 mode, which section 15.8.4
    /// has with PWM4A set and COM4A selecting OCW4A's waveform (tables 15-8
    /// and 15-9), PWM4A clear, outputs of OCW4A with COM4A at 0, and the
    /// complementary output /OC4A of COM4B or COM4D = 1 without COM4A = 1,
    /// which inserts its dead times.
    fn configure(
        &mut self,
        tccra: u8,
        tccrb: u8,
        tccrc: u8,
        tccrd: u8,
    ) -> Result<(), PeripheralFault> {
        let pwm = [tccra & TCCR4A_PWM_A != 0, tccra & TCCR4A_PWM_B != 0, false, tccrc & 1 != 0];
        let com = [tccra >> 6 & 0b11, tccra >> 4 & 0b11, 0, tccrc >> 2 & 0b11];
        let mode = match (pwm.contains(&true), tccrd & TCCR4D_WGM40 != 0) {
            (false, _) => Mode::Normal,
            (true, false) => Mode::FastPwm,
            (true, true) => Mode::PhaseAndFrequencyCorrect,
        };
        let pwm6 = mode != Mode::Normal && tccrd & TCCR4D_WGM41 != 0;
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        if pwm6 {
            if !pwm[A] {
                return undefined("a 10-bit timer's PWM6 mode without PWMnA (TCCRnD WGMn1)");
            }
            for x in [B, D] {
                match com[x] {
                    0 => {}
                    _ if com[A] == 0 => {
                        return undefined(
                            "a 10-bit timer's output of OCWnA in PWM6 mode with COMnA at 0 \
                             (COMnB, COMnD)",
                        );
                    }
                    1 if com[A] != 1 => {
                        return undefined(
                            "a 10-bit timer's /OCnA in PWM6 mode without COMnA = 1 \
                             (COMnB, COMnD)",
                        );
                    }
                    _ => {}
                }
            }
        } else {
            for x in OUTPUTS {
                match (pwm[x], com[x]) {
                    (false, 1..) if mode != Mode::Normal => {
                        return undefined(
                            "a 10-bit timer's compare output outside PWM while the counter \
                             counts for PWM (PWMnx, COMnx)",
                        );
                    }
                    (false, 1..) if tccrb & TCCR4B_PWM4X != 0 => {
                        return undefined(
                            "PWMnX with a 10-bit timer's compare output outside PWM (TCCRnB)",
                        );
                    }
                    _ => {}
                }
            }
        }
        let counter = &mut self.counter;
        counter.mode = mode;
        counter.pwm = pwm;
        counter.com = com;
        if mode != Mode::PhaseAndFrequencyCorrect {
            counter.down = false;
        }
        self.pwm6 = pwm6;
        (self.tccra, self.tccrb, self.tccrc, self.tccrd) = (tccra, tccrb, tccrc, tccrd);
        Ok(())
    }

    /// SBI or CBI, which reach TIFR4 only. There only setting a bit does
    /// anything.
    pub fn bit_write(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(self.layout.model(addr), TIFR4, "SBI and CBI reach TIFR4 only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }
}

/// The timer of `kind` with its registers and vectors where a device has them,
/// and its outputs, in the order of [`PINS`], driven by `outputs`. The flags
/// in `triggers` trigger the ADC through what they are wired to.
pub fn placed(
    kind: Kind,
    layout: Layout,
    vectors: Vectors,
    outputs: [Option<DriverId>; 6],
    triggers: Vec<(u8, Trigger)>,
) -> Async<Timer10> {
    let timer = Timer10::placed(kind, layout, vectors, outputs).with_triggers(triggers);
    Async::new(timer, behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change, or the counter wraps past TOP: at the cycle a flag that is
/// enabled becomes visible, at a count that changes a connected output, as
/// a dead time ends, at a flag that triggers the ADC, and after a write, a
/// handler entry or a choice of the ADC's trigger, which can move those
/// cycles, and while the fault protection is enabled as its source changes.
///
/// The work itself is in [`Timer10::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer10>) {
    loop {
        let (wake, nets) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let mut nets: Vec<NetId> =
                timer.triggers.iter().map(|(_, wired)| wired.selected).collect();
            if timer.tccrd & TCCR4D_FPEN != 0 {
                nets.extend(timer.detector.iter().flat_map(|detector| detector.watched(bus)));
            }
            (timer.next_wake(cycle, timer.awaited(bus.nets), bus), nets)
        });
        let waits = std::iter::once(cx.written())
            .chain(nets.into_iter().map(|net| cx.changed(net)))
            .chain(wake.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

impl MemoryMapped for Timer10 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer10::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer10::write(self, addr as u16, value as u8, cx)
    }

    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer10::bit_write(self, addr as u16, bit, value, cx)
    }
}

impl Registers for Timer10 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer10::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.synced), cx) {
            cx.fault(fault);
        }
        let before = (self.tifr, self.tccrd);
        Timer10::acknowledge(self, vector);
        self.triggers_drive(cx);
        (self.tifr, self.tccrd) != before
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        let running = self.tccrb & TCCR4B_CS != 0;
        if sleep::stops_io(mode) && running && self.clock != FastClock::System {
            return Err(PeripheralFault::Unmodelled {
                what: match self.kind {
                    Kind::Atmega16u4 => {
                        "a sleep mode with Timer/Counter4 running from the PLL (PLLFRQ PLLTM)"
                    }
                    Kind::Attiny261(_) => {
                        "a sleep mode with Timer/Counter1 running from the PLL (PLLCSR PCKE)"
                    }
                },
            });
        }
        Ok(false)
    }

    /// Its prescaler is its own, so it stands with it.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let running = self.tccrb & TCCR4B_CS != 0;
        if signal == power::STOP && running && self.clock != FastClock::System {
            return Err(PeripheralFault::Unmodelled {
                what: match self.kind {
                    Kind::Atmega16u4 => {
                        "stopping the clock of Timer/Counter4 while it runs from the PLL (PRR1, \
                         PLLFRQ PLLTM)"
                    }
                    Kind::Attiny261(_) => {
                        "stopping the clock of Timer/Counter1 while it runs from the PLL (PRR, \
                         PLLCSR PCKE)"
                    }
                },
            });
        }
        if [power::STOP, power::START].contains(&signal) {
            self.stopped = signal == power::STOP;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
