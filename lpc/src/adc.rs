//! The analog-to-digital converter, ADC0: UM11126 rev 2.8 chapter 38.
//!
//! A trigger, by software or a rising edge of a hardware source, starts the
//! sequence of commands that its TCTRLn names. The one with the highest
//! priority goes first, and of equal ones the one with the lowest number, as
//! NXP's `fsl_lpadc.h` says. A trigger that comes again while its sequence runs
//! waits for the next, or is the one that a command with WAIT_TRIG waits for.
//! One with a higher priority interrupts a sequence where TPRICTRL says.
//!
//! A trigger with RSYNC has no sequence. It aborts the one of the trigger that
//! its TCMD names, and clears the FIFOs of that (section 38.7.5.2), here at
//! once. The manual has it happen "after some synchronization delay".
//!
//! A result is the nearest one to the voltage over VREFH, of which 0x10000 is
//! the whole. An average is rounded down. VDDA and VREFP are one net here, the
//! chip's supply.
//!
//! # Calibration
//!
//! The converter has no offset and is linear, so that OFSTRIM and the codes in
//! CAL_GARn and CAL_GBRn calibrate to 0, and other values in them do nothing.
//! Its gain is off by the 24 LSB that the data sheet, LPC55S6x rev 2.5 table
//! 42, has for an uncalibrated one. GAIN_CAL has that, and GCRn corrects it. A
//! conversion before the calibration is a finding.
//!
//! STAT.CAL_RDY is set with the RDY bits of both GCRn, also without a
//! calibration: NXP's `LPADC_SetCalibrationValue` puts an old one back so.
//!
//! # Timing
//!
//! The ADC works at the edges of its clock, which ADCCLKSEL and ADCCLKDIV of
//! SYSCON give. A sample takes STS and [`CONVERSION`], with which the 24 MHz
//! and the STS of 3 of the data sheet's table 42, note 4, give its 1 Msample/s.
//! The half clock of the sample time is counted with the conversion. The manual
//! does not say how long a calibration takes, which is that of its conversions
//! here. TDLY is 2 to its power of clocks, which only `fsl_lpadc.h` has.
//!
//! # Errata
//!
//! ES_LPC55S6x rev 2.9:
//!
//! - ADC.1, section 3.13: resuming an interrupted sequence, which TRES asks
//!   for, is a fault.
//! - ADC.2, section 3.14: on revision 0A CALOFS is only cleared if a register
//!   of the ADC is accessed as the calibration ends. Here that is within
//!   [`POLLED`] clocks. Otherwise it starts again, which is a finding.
//! - ADC.3, section 3.15: averages of a negative offset, which there is none
//!   of.
//!
//! # What is a fault
//!
//! The temperature sensor, the triggers of the core's events and the pattern
//! match, a software trigger within 3 clocks of ADCEN, changing what controls a
//! conversion under way, and a resynchronization with TRES, which restarts the
//! sequence (erratum ADC.1). Those of the SCTimer can be enabled, but never
//! come, as an access to it is a fault.
//!
//! A conversion without the 1 V reference (PDEN_AUXBIAS and VREF1VENABLE),
//! which the manual says "must be" on, is a finding, and gives what it would
//! with it.
// TODO: measure on hardware: how long a conversion takes for either MODE, how
// long the calibrations take and what GAIN_CAL is, the rounding of an average,
// what becomes of a trigger that comes again while its sequence runs, whether
// CAL_REQ clears the RDY bits of GCRn, how many bus clocks ADC.2 has, whether a
// resynchronization sets TEXC_INT, which it does not here, how long it takes,
// what a conversion gives without the 1 V reference, and whether section
// 38.7.1.1 is needed, by which PWREN has to be 0 until the ADC is enabled,
// where table 720 has CFG ignore writes from then on.

use std::array::from_fn;
use std::collections::VecDeque;
use std::future::poll_fn;
use std::ops::RangeInclusive;
use std::pin::{Pin, pin};
use std::task::Poll;

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::sim::{first, join};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::anactrl::VREF1VENABLE;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::{Function, clock_watch, is_clocked};
use crate::fifos::check;
use crate::pads::{LineId, Lines, analog_net};
use crate::pmc::PDEN_AUXBIAS;
use crate::signals::{ADC_FIFOS, Request, Signals, Trigger, Wire};

const VERID: u32 = 0x00;
const PARAM: u32 = 0x04;
const CTRL: u32 = 0x10;
const STAT: u32 = 0x14;
const IE: u32 = 0x18;
const DE: u32 = 0x1C;
const CFG: u32 = 0x20;
const PAUSE: u32 = 0x24;
const SWTRIG: u32 = 0x34;
const TSTAT: u32 = 0x38;
const OFSTRIM: u32 = 0x40;
const TCTRL: u32 = 0xA0;
const TCTRL_LAST: u32 = 0xDC;
const FCTRL: u32 = 0xE0;
const FCTRL_LAST: u32 = 0xE4;
const GCC: u32 = 0xF0;
const GCC_LAST: u32 = 0xF4;
const GCR: u32 = 0xF8;
const GCR_LAST: u32 = 0xFC;
/// CMDL1 and CMDH1, with those of the other commands behind them.
const CMD: u32 = 0x100;
const CMD_LAST: u32 = 0x174;
const CV: u32 = 0x200;
const CV_LAST: u32 = 0x20C;
const RESFIFO: u32 = 0x300;
const RESFIFO_LAST: u32 = 0x304;
const CAL_GAR: u32 = 0x400;
const CAL_GAR_LAST: u32 = 0x480;
const CAL_GBR: u32 = 0x500;
const CAL_GBR_LAST: u32 = 0x580;

/// Tables 714 and 715.
const VERSION: u32 = 0x0200_2C0B;
const PARAMETERS: u32 = 0x0F04_1010;

/// Registers with numbers, each `$step` bytes behind the one before.
macro_rules! numbered {
    ($name:literal, $at:expr, $step:literal, $first:literal, [$($n:literal)*]) => {
        &[$(Modelled {
            name: concat!($name, $n),
            offset: $at + $step * ($n - $first),
            reset: Some(0),
        }),*]
    };
}

/// Table 713.
pub(crate) const REGISTERS: &[&[Modelled]] = &[
    &[
        Modelled { name: "VERID", offset: VERID, reset: Some(VERSION) },
        Modelled { name: "PARAM", offset: PARAM, reset: Some(PARAMETERS) },
        Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
        Modelled { name: "STAT", offset: STAT, reset: Some(0) },
        Modelled { name: "IE", offset: IE, reset: Some(0) },
        Modelled { name: "DE", offset: DE, reset: Some(0) },
        Modelled { name: "CFG", offset: CFG, reset: Some(CFG_RESET) },
        Modelled { name: "PAUSE", offset: PAUSE, reset: Some(0) },
        Modelled { name: "SWTRIG", offset: SWTRIG, reset: Some(0) },
        Modelled { name: "TSTAT", offset: TSTAT, reset: Some(0) },
        Modelled { name: "OFSTRIM", offset: OFSTRIM, reset: Some(0) },
    ],
    numbered!("TCTRL", TCTRL, 4, 0, [0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15]),
    numbered!("FCTRL", FCTRL, 4, 0, [0 1]),
    numbered!("GCC", GCC, 4, 0, [0 1]),
    numbered!("GCR", GCR, 4, 0, [0 1]),
    numbered!("CMDL", CMD, 8, 1, [1 2 3 4 5 6 7 8 9 10 11 12 13 14 15]),
    numbered!("CMDH", CMD + 4, 8, 1, [1 2 3 4 5 6 7 8 9 10 11 12 13 14 15]),
    numbered!("CV", CV, 4, 1, [1 2 3 4]),
    numbered!("RESFIFO", RESFIFO, 4, 0, [0 1]),
    numbered!("CAL_GAR", CAL_GAR, 4, 0, [
        0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32
    ]),
    numbered!("CAL_GBR", CAL_GBR, 4, 0, [
        0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32
    ]),
];

/// CTRL (table 716).
const ADCEN: u32 = 1 << 0;
const RST: u32 = 1 << 1;
const DOZEN: u32 = 1 << 2;
const CAL_REQ: u32 = 1 << 3;
const CALOFS: u32 = 1 << 4;
const RSTFIFO_AT: usize = 8;
const RSTFIFO: u32 = 3 << RSTFIFO_AT;
const CAL_AVGS_AT: u32 = 16;
const CTRL_BITS: u32 = ADCEN | RST | DOZEN | CAL_REQ | CALOFS | RSTFIFO | 7 << CAL_AVGS_AT;
/// STAT (table 717), of which RDYn and FOFn are two bits for each FIFO, from
/// RDY0 in bit 0.
const FOF: u32 = 1 << 1;
const FOFS: u32 = FOF | FOF << 2;
const TEXC_INT: u32 = 1 << 8;
const TCOMP_INT: u32 = 1 << 9;
const CAL_RDY: u32 = 1 << 10;
const ADC_ACTIVE: u32 = 1 << 11;
const TRGACT_AT: usize = 16;
const CMDACT_AT: usize = 24;
/// IE (table 718): the bits of STAT, and one for each trigger.
const TCOMP_IE_AT: usize = 16;
const IE_BITS: u32 = 0xF | TEXC_INT | 0xFFFF << TCOMP_IE_AT;
/// CFG (table 720). PWRSEL has only 0 there, but the data sheet gives its
/// figures for 1 and 3 too, in the notes to table 42.
const TPRICTRL: u32 = 3;
const REFSEL_AT: u32 = 6;
const TRES: u32 = 1 << 8;
const HPT_EXDI: u32 = 1 << 10;
const PUDLY_AT: u32 = 16;
const PWREN: u32 = 1 << 28;
const CFG_BITS: u32 = 0x10FF_07F3;
const CFG_RESET: u32 = 0x0080_0000;
/// PAUSE (table 721).
const PAUSEDLY: u32 = 0x1FF;
const PAUSEEN: u32 = 1 << 31;
/// TSTAT (table 723).
const TCOMP_FLAG_AT: usize = 16;
/// OFSTRIM (table 724).
const OFSTRIM_BITS: u32 = 0x1F_001F;
/// TCTRLn (table 725).
const HTEN: u32 = 1 << 0;
const FIFO_SEL_AT: usize = 1;
const TPRI_AT: u32 = 8;
const RSYNC: u32 = 1 << 15;
const TDLY_AT: u32 = 16;
const TCMD_AT: u32 = 24;
const TCTRL_BITS: u32 = 0x0F0F_8F07;
/// FCTRLn (table 726).
const FCOUNT: u32 = 0x1F;
const FWMARK_AT: u32 = 16;
const FCTRL_BITS: u32 = 0xF << FWMARK_AT | FCOUNT;
/// The least FWMARK with a DMA (section 38.6.6).
const DMA_FWMARK: u32 = 2;
/// GCCn and GCRn (tables 727 and 728). NXP's driver writes its gain with the 1
/// in front of the fraction, in bit 16, which is reserved.
const VALID_GAIN: u32 = 1 << 24;
const GCALR: u32 = 0xFFFF;
const GCR_BITS: u32 = VALID_GAIN | 1 << 16 | GCALR;
/// CMDLn (table 729).
const ADCH: u32 = 0x1F;
const CTYPE_AT: u32 = 5;
const MODE: u32 = 1 << 7;
const CMDL_BITS: u32 = 0xFF;
/// CMDHn (table 730).
const CMPEN: u32 = 3;
const WAIT_TRIG: u32 = 1 << 2;
const LWI: u32 = 1 << 7;
const STS_AT: u32 = 8;
const AVGS_AT: u32 = 12;
const LOOP_AT: u32 = 16;
const NEXT_AT: u32 = 24;
const CMDH_BITS: u32 = 0x0F0F_7784;
/// RESFIFOn (table 733).
const VALID: u32 = 1 << 31;

const TRIGGERS: usize = 16;
/// The triggers of the SCTimer (table 738).
const SCTIMER: RangeInclusive<usize> = 2..=4;
const COMMANDS: usize = 15;
const COMPARES: usize = 4;
const FIFO_SIZE: usize = 16;
/// The elements of a side's calibration, and how many bits they have (table
/// 741).
const CODES: usize = 33;
const CODE_BITS: [u32; CODES] = [
    11, 12, 13, 13, 14, 14, 14, 14, 15, 15, 15, 15, 15, 15, 15, 15, 16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 11,
];

/// The pins of the channels 0 to 4, for the sides A and B (table 710), counted
/// through both ports.
const PINS: [[usize; 2]; 5] = [[23, 16], [10, 11], [15, 12], [31, 32], [40, 41]];
/// The channels inside the chip (table 712), which are on side A.
const VDDA: u32 = 12;
const BANDGAP: u32 = 13;
const TEMPERATURE: u32 = 26;
const BANDGAP_VOLTS: f64 = 1.0;

/// The clocks of a sample with an STS of 0, up to where the input is taken, and
/// those of a conversion after that.
const SAMPLE: u64 = 4;
const CONVERSION: u64 = 12;
/// The clocks that a comparison before a repetition adds (section 38.7.9).
const COMPARISON: u64 = 5;
/// The clocks until a software trigger "can be accepted" (section 38.6.9).
const START: u64 = 3;
/// How close to the end of an offset calibration an access has to be for
/// erratum ADC.2, in clocks: such that any loop that polls STAT does it.
const POLLED: u64 = 64;

/// GAIN_CAL: the gain is off by this in 0x20000.
const GAIN_CAL: u32 = 48;
/// The highest frequency of its clock (table 737).
const MAX_HZ: u64 = 24_000_000;
/// tADCSTUP (data sheet table 42).
const START_UP_US: u64 = 5;

const NAME: &str = "ADC0";

/// Why a sequence of commands ended.
enum End {
    Complete,
    /// A trigger with a higher priority came.
    Interrupted,
    /// A trigger with RSYNC came for it.
    Resynchronized,
    /// A FIFO had no room for a result.
    Overflow,
}

/// What the ADC does next.
#[derive(Clone, Copy)]
enum Next {
    OffsetCalibration,
    Calibration,
    Trigger(usize),
}

/// A command, by its registers.
#[derive(Clone, Copy, Default)]
struct Command {
    low: u32,
    high: u32,
}

impl Command {
    /// CTYPE.
    fn is_differential(self) -> bool {
        self.low >> CTYPE_AT & 3 == 2
    }

    /// The number of the command after it.
    fn next(self) -> usize {
        (self.high >> NEXT_AT & 0xF) as usize
    }
}

/// Whether `result` compares true with CVn, by table 740.
///
/// That is the same for results with a sign: either way, those between CVH and
/// CVL are true, counting up from CVH and around.
fn is_true(result: u16, cv: u32) -> bool {
    let (low, high) = (cv as u16, (cv >> 16) as u16);
    let (below, above) = (result < low, result > high);
    if low > high { below && above } else { below || above }
}

/// The registers, and what the ADC is at.
#[derive(Clone)]
struct State {
    ctrl: u32,
    interrupts: u32,
    dmas: u32,
    cfg: u32,
    pause: u32,
    /// FOFn, TEXC_INT, TCOMP_INT and CAL_RDY.
    flags: u32,
    tstat: u32,
    offset_trim: u32,
    triggers: [u32; TRIGGERS],
    /// By their numbers less one.
    commands: [Command; COMMANDS],
    compares: [u32; COMPARES],
    watermarks: [u32; ADC_FIFOS],
    fifos: [VecDeque<u32>; ADC_FIFOS],
    /// GCCn have their values.
    is_measured: bool,
    /// GCRn.
    gains: [u32; 2],
    /// CAL_GARn and CAL_GBRn.
    codes: [[u32; CODES]; 2],
    /// The triggers that wait, one bit each.
    pending: u32,
    /// The trigger whose sequence runs, and its command, once it has begun.
    active: Option<(usize, usize)>,
    /// The sequence waits for its trigger to come again.
    is_waiting: bool,
    /// The sequence has begun its last conversion.
    is_last: bool,
    /// A trigger with RSYNC has come for the sequence.
    is_resynchronized: bool,
    is_calibrating: bool,
    /// The clock at which the analog circuits have powered up, if they are on.
    ready_at: Option<u64>,
    /// The clock at which ADCEN was set.
    enabled_at: u64,
}

impl State {
    /// As after a reset, but for CTRL.
    fn new(ctrl: u32) -> State {
        State {
            ctrl,
            interrupts: 0,
            dmas: 0,
            cfg: CFG_RESET,
            pause: 0,
            flags: 0,
            tstat: 0,
            offset_trim: 0,
            triggers: [0; TRIGGERS],
            commands: [Command::default(); COMMANDS],
            compares: [0; COMPARES],
            watermarks: [0; ADC_FIFOS],
            fifos: [VecDeque::new(), VecDeque::new()],
            is_measured: false,
            gains: [0; 2],
            codes: [[0; CODES]; 2],
            pending: 0,
            active: None,
            is_waiting: false,
            is_last: false,
            is_resynchronized: false,
            is_calibrating: false,
            ready_at: None,
            enabled_at: 0,
        }
    }

    fn is_enabled(&self) -> bool {
        self.ctrl & (ADCEN | RST) == ADCEN
    }

    /// Whether the FIFO `n` has more than its watermark.
    fn is_ready(&self, n: usize) -> bool {
        self.fifos[n].len() > self.watermarks[n] as usize
    }

    fn stat(&self) -> u32 {
        let (trigger, command) = self.active.unwrap_or_default();
        let ready: u32 = (0..ADC_FIFOS).map(|n| u32::from(self.is_ready(n)) << (2 * n)).sum();
        let is_active = self.active.is_some() || self.is_calibrating || self.pending != 0;
        self.flags
            | ready
            | if is_active { ADC_ACTIVE } else { 0 }
            | (trigger << TRGACT_AT) as u32
            | (command << CMDACT_AT) as u32
    }

    fn is_requesting(&self) -> bool {
        self.stat() & self.interrupts & (0xF | TEXC_INT) != 0
            || self.flags & TCOMP_INT != 0 && self.interrupts >> TCOMP_IE_AT != 0
    }

    /// TPRI of a trigger, of which 0 is the highest.
    fn priority(&self, trigger: usize) -> u32 {
        self.triggers[trigger] >> TPRI_AT & 0xF
    }

    fn next(&self) -> Option<Next> {
        if self.ctrl & CALOFS != 0 {
            return Some(Next::OffsetCalibration);
        }
        if self.ctrl & CAL_REQ != 0 {
            return Some(Next::Calibration);
        }
        let waiting = (0..TRIGGERS).filter(|&trigger| self.pending >> trigger & 1 != 0);
        waiting.min_by_key(|&trigger| (self.priority(trigger), trigger)).map(Next::Trigger)
    }

    /// Whether a trigger waits that is to interrupt the sequence of `trigger`,
    /// which is where TPRICTRL is `at` least.
    fn is_exceeded(&self, trigger: usize, at: u32) -> bool {
        let next = self.next();
        self.cfg & HPT_EXDI == 0
            && self.cfg & TPRICTRL <= at
            && matches!(next, Some(Next::Trigger(other))
                if self.priority(other) < self.priority(trigger))
    }

    /// Have the trigger `n` end the sequence of `target`, if that runs with a
    /// lower priority and has "at least one conversion left to begin" (section
    /// 38.7.5.2). If not, the trigger "will be ignored".
    fn resynchronize(&mut self, n: usize, target: usize) {
        let runs = self.active.is_some_and(|(trigger, _)| trigger == target);
        if runs && !self.is_last && self.priority(n) < self.priority(target) {
            self.is_resynchronized = true;
        }
    }

    /// Have the analog circuits power up at `now`, if they are off.
    fn power_up(&mut self, now: u64) {
        let delay = 4 * u64::from(self.cfg >> PUDLY_AT & 0xFF);
        self.ready_at.get_or_insert(now + delay);
    }

    /// Take the trigger that waits out, if it does.
    fn trigger_take(&mut self, trigger: usize) -> Option<()> {
        let waits = self.pending >> trigger & 1 != 0;
        self.pending &= !(1 << trigger);
        waits.then_some(())
    }

    /// Whether a register that a write at `offset` changes controls what the
    /// ADC does.
    fn is_controlling(&self, offset: u32) -> bool {
        let Some((trigger, command)) = self.active else { return false };
        let command = (command as u32).wrapping_sub(1);
        match offset {
            TCTRL..=TCTRL_LAST => (offset - TCTRL) / 4 == trigger as u32,
            CMD..=CMD_LAST => (offset - CMD) / 8 == command,
            CV..=CV_LAST => (offset - CV) / 4 == command,
            _ => false,
        }
    }

    /// Put the `result` of the loop `count` of the active command into the FIFO
    /// that its trigger has for `side`. Whether there was room.
    fn result_put(&mut self, side: usize, count: u32, result: u16) -> bool {
        let (trigger, command) = self.active.unwrap_or_default();
        let n = (self.triggers[trigger] >> (FIFO_SEL_AT + side) & 1) as usize;
        if self.fifos[n].len() == FIFO_SIZE {
            self.flags |= FOF << (2 * n);
            return false;
        }
        let source = (command << 24 | trigger << 16) as u32;
        self.fifos[n].push_back(VALID | source | count << 20 | u32::from(result));
        true
    }

    /// The code of `volts` on the reference `full` for `side`, as the bits D of
    /// a result.
    fn code(&self, volts: f64, full: f64, side: usize, command: Command) -> i32 {
        let gain = 1.0 - f64::from(GAIN_CAL) / 131_072.0;
        let corrected = match self.gains[side] & VALID_GAIN {
            0 => gain,
            _ => gain * (1.0 + f64::from(self.gains[side] & GCALR) / 65_536.0),
        };
        // The lowest three bits are 0 but in high resolution, and the 12 bits
        // of a single side leave the highest at 0 (table 732).
        let is_high = command.low & MODE != 0;
        let shift = if is_high { 0 } else { 3 };
        let steps = match (command.is_differential(), is_high) {
            (true, true) => 1 << 15,
            (false, true) => 1 << 16,
            (_, false) => 1 << 12,
        };
        let least = if command.is_differential() { -steps } else { 0 };
        let code = (volts / full * corrected * f64::from(steps)).round() as i32;
        code.clamp(least, steps - 1) << shift
    }
}

#[derive(Clone)]
pub(crate) struct Adc {
    /// Its interrupt.
    irq: u32,
    rails: Rails,
    /// CALOFS is only cleared by an access (erratum ADC.2).
    has_adc2: bool,
    /// The nets of the hardware triggers that have a model.
    sources: [Option<NetId>; TRIGGERS],
    /// The nets of its requests to the DMAs, and whether they are high.
    wires: [Wire; ADC_FIFOS],
    requested: [bool; ADC_FIFOS],
    /// The clock of the last access to a register.
    accessed_at: u64,
    /// Changes as the ADC is enabled, disabled or reset.
    epoch: u64,
    state: State,
}

/// The nets of the hardware triggers (table 738).
fn sources(lines: &Lines, signals: &Signals) -> [Option<NetId>; TRIGGERS] {
    from_fn(|trigger| match trigger {
        0 | 1 => Some(signals.trigger(Trigger::Pin(trigger)).net),
        5..=9 => Some(lines.line(LineId::matching(trigger - 5, 3)).out.0),
        10 => Some(signals.trigger(Trigger::Comparator).net),
        _ => None,
    })
}

impl Adc {
    /// The ADC with the interrupt `irq` on the supply `rails`, which has
    /// erratum ADC.2 if `has_adc2`.
    pub fn new(irq: u32, rails: Rails, has_adc2: bool, lines: &Lines, signals: &Signals) -> Adc {
        Adc {
            irq,
            rails,
            has_adc2,
            sources: sources(lines, signals),
            wires: from_fn(|n| signals.request(Request::Adc(n))),
            requested: [false; ADC_FIFOS],
            accessed_at: 0,
            epoch: 0,
            state: State::new(0),
        }
    }

    /// Its name, if it is using its clock.
    fn at_work(&self) -> Option<&'static str> {
        let has_work = self.state.stat() & ADC_ACTIVE != 0 || self.state.next().is_some();
        (self.state.is_enabled() && has_work).then_some(NAME)
    }

    /// Drive the requests to the DMAs. "The ADC FIFO watermark level must be
    /// set to a minimum value of 2" with them.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        for n in 0..ADC_FIFOS {
            let requests = self.state.dmas >> n & 1 != 0 && self.state.is_ready(n);
            if requests == self.requested[n] {
                continue;
            }
            self.requested[n] = requests;
            self.wires[n].drive(requests, cx);
            if requests && self.state.watermarks[n] < DMA_FWMARK {
                let (kind, time) = (FindingKind::Overrun, cx.time());
                let by = "the ADC's DMA request with a watermark below 2 (FWMARK)";
                cx.report(Finding { kind, net: None, time, by, component: () });
            }
        }
    }

    /// The trigger `n` comes.
    fn trigger(&mut self, n: usize, cx: &mut BusCx) {
        let state = &mut self.state;
        let command = state.triggers[n] >> TCMD_AT & 0xF;
        // "No new triggers are detected until the overflow flag is cleared."
        if !state.is_enabled() || state.flags & FOFS != 0 {
            return;
        }
        if state.triggers[n] & RSYNC != 0 {
            state.resynchronize(n, command as usize);
            return;
        }
        // "Trigger event is ignored."
        if command == 0 {
            return;
        }
        state.pending |= 1 << n;
        clock_need(cx);
    }

    fn ctrl_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        check(value, CTRL_BITS, &[])?;
        let before = self.state.is_enabled();
        for (n, fifo) in self.state.fifos.iter_mut().enumerate() {
            if value >> (RSTFIFO_AT + n) & 1 != 0 {
                fifo.clear();
            }
        }
        // CAL_REQ and CALOFS stay until the ADC has seen to them.
        let requests = self.state.ctrl & (CAL_REQ | CALOFS);
        self.state.ctrl = value & !RSTFIFO | requests;
        if value & RST != 0 {
            // NXP's driver has "Reset all internal logic and registers, except
            // the Control Register".
            self.state = State::new(value & !(RSTFIFO | CAL_REQ | CALOFS));
            self.epoch += 1;
        } else if value & CAL_REQ != 0 {
            self.state.is_measured = false;
            self.state.flags &= !CAL_RDY;
            self.state.gains = self.state.gains.map(|gain| gain & !VALID_GAIN);
        }
        if self.state.is_enabled() != before {
            self.epoch += 1;
            let state = &mut self.state;
            (state.pending, state.active, state.ready_at) = (0, None, None);
            (state.is_waiting, state.is_calibrating) = (false, false);
            state.enabled_at = cx.cycle;
            if state.is_enabled() && state.cfg & PWREN != 0 {
                state.power_up(cx.cycle);
            }
        }
        if self.at_work().is_some() {
            clock_need(cx);
        }
        Ok(())
    }

    fn trigger_control_write(&mut self, n: usize, value: u32) -> Result<(), Refused> {
        check(value, TCTRL_BITS, &[])?;
        let has_source = self.sources[n].is_some() || SCTIMER.contains(&n);
        if value & HTEN != 0 && !has_source {
            return Err(Refused::Unmodelled(match n {
                11 => "a trigger of the ADC by the core's events",
                12 => "a trigger of the ADC by the pattern match",
                _ => "a hardware trigger of the ADC without a source",
            }));
        }
        self.state.triggers[n] = value;
        Ok(())
    }

    fn command_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let n = ((offset - CMD) / 8) as usize;
        if offset.is_multiple_of(8) {
            check(value, CMDL_BITS, &[])?;
            self.state.commands[n].low = value;
            return Ok(());
        }
        // Only the commands with a compare value have CMPEN.
        let compares = if n < COMPARES { CMPEN } else { 0 };
        check(value, CMDH_BITS | compares, &[])?;
        if value & CMPEN == 1 {
            return Err(Refused::Unmodelled("the reserved CMPEN of the ADC"));
        }
        self.state.commands[n].high = value;
        Ok(())
    }

    /// The element of the calibration at `offset`, which can only be accessed
    /// while the ADC is disabled.
    fn code(&mut self, offset: u32) -> Result<(&mut u32, u32), Refused> {
        if self.state.ctrl & ADCEN != 0 {
            return Err(Refused::Unmodelled(
                "an access to the ADC's calibration while it is enabled (CAL_GARn, CAL_GBRn)",
            ));
        }
        let side = usize::from(offset >= CAL_GBR);
        let n = (offset % 0x100 / 4) as usize;
        Ok((&mut self.state.codes[side][n], CODE_BITS[n]))
    }

    fn register_read(&mut self, offset: u32) -> Result<u32, Refused> {
        let state = &mut self.state;
        let n = |first: u32| ((offset - first) / 4) as usize;
        Ok(match offset {
            VERID => VERSION,
            PARAM => PARAMETERS,
            CTRL => state.ctrl,
            STAT => state.stat(),
            IE => state.interrupts,
            DE => state.dmas,
            CFG => state.cfg,
            PAUSE => state.pause,
            SWTRIG => return Err(Refused::Unmodelled("a read of a register that is only written")),
            TSTAT => state.tstat,
            OFSTRIM => state.offset_trim,
            TCTRL..=TCTRL_LAST => state.triggers[n(TCTRL)],
            FCTRL..=FCTRL_LAST => {
                let n = n(FCTRL);
                state.watermarks[n] << FWMARK_AT | state.fifos[n].len() as u32
            }
            GCC..=GCC_LAST if state.is_measured => VALID_GAIN | GAIN_CAL,
            GCC..=GCC_LAST => 0,
            GCR..=GCR_LAST => state.gains[n(GCR)],
            CMD..=CMD_LAST => {
                let command = state.commands[((offset - CMD) / 8) as usize];
                if offset.is_multiple_of(8) { command.low } else { command.high }
            }
            CV..=CV_LAST => state.compares[n(CV)],
            // An empty one "provides an undefined data word" without VALID.
            RESFIFO..=RESFIFO_LAST => state.fifos[n(RESFIFO)].pop_front().unwrap_or(0),
            CAL_GAR..=CAL_GAR_LAST | CAL_GBR..=CAL_GBR_LAST => *self.code(offset)?.0,
            _ => return Err(Refused::NoModel),
        })
    }

    fn register_write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if self.state.is_controlling(offset) {
            return Err(Refused::Unmodelled(
                "a change of a trigger, a command or a compare value that the ADC is using",
            ));
        }
        if self.state.ctrl & RST != 0 && offset != CTRL {
            return Err(Refused::Unmodelled("a write to the ADC while RST holds it in reset"));
        }
        let n = |first: u32| ((offset - first) / 4) as usize;
        match offset {
            CTRL => self.ctrl_write(value, cx)?,
            STAT => self.state.flags &= !(value & (FOFS | TEXC_INT | TCOMP_INT)),
            IE => {
                check(value, IE_BITS, &[])?;
                self.state.interrupts = value;
            }
            DE => {
                check(value, 3, &[])?;
                self.state.dmas = value;
            }
            // "Writes to CFG while ADCEN is set are ignored".
            CFG if self.state.ctrl & ADCEN != 0 => {}
            CFG => {
                check(value, CFG_BITS, &[])?;
                if value & TPRICTRL == 3 {
                    return Err(Refused::Unmodelled("the reserved TPRICTRL of the ADC"));
                }
                self.state.cfg = value;
            }
            PAUSE if self.state.ctrl & ADCEN != 0 => {
                return Err(Refused::Unmodelled("a write to PAUSE while the ADC is enabled"));
            }
            PAUSE => {
                check(value, PAUSEEN | PAUSEDLY, &[])?;
                self.state.pause = value;
            }
            SWTRIG => self.software_trigger(value, cx)?,
            TSTAT => self.state.tstat &= !value,
            OFSTRIM => {
                check(value, OFSTRIM_BITS, &[])?;
                self.state.offset_trim = value;
            }
            TCTRL..=TCTRL_LAST => self.trigger_control_write(n(TCTRL), value)?,
            FCTRL..=FCTRL_LAST => {
                check(value, FCTRL_BITS, &[])?;
                self.state.watermarks[n(FCTRL)] = value >> FWMARK_AT;
            }
            GCR..=GCR_LAST => {
                check(value, GCR_BITS, &[])?;
                self.state.gains[n(GCR)] = value;
                self.calibration_end();
            }
            CMD..=CMD_LAST => self.command_write(offset, value)?,
            CV..=CV_LAST => self.state.compares[n(CV)] = value,
            CAL_GAR..=CAL_GAR_LAST | CAL_GBR..=CAL_GBR_LAST => {
                let (code, bits) = self.code(offset)?;
                check(value, (1 << bits) - 1, &[])?;
                *code = value;
            }
            VERID | PARAM | GCC..=GCC_LAST | RESFIFO..=RESFIFO_LAST => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Set CAL_RDY if the program has given both gains, and no calibration is
    /// yet to measure them.
    fn calibration_end(&mut self) {
        let state = &mut self.state;
        let is_measuring = state.ctrl & CAL_REQ != 0 || state.is_calibrating && !state.is_measured;
        if !is_measuring && state.gains.iter().all(|gain| gain & VALID_GAIN != 0) {
            state.flags |= CAL_RDY;
        }
    }

    fn software_trigger(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        check(value, 0xFFFF, &[])?;
        // "Writes to SWTRIG register are ignored while CTRL[ADCEN] is clear."
        if value != 0 && self.state.is_enabled() && cx.cycle < self.state.enabled_at + START {
            return Err(Refused::Unmodelled(
                "a software trigger of the ADC within 3 of its clocks after ADCEN",
            ));
        }
        for n in (0..TRIGGERS).filter(|n| value >> n & 1 != 0) {
            self.trigger(n, cx);
        }
        Ok(())
    }

    /// Whether what a sequence of conversions needs is there, as it begins.
    fn sequence_check(&self, cx: &mut BusCx) -> Result<(), &'static str> {
        let (shared, time) = (cx.shared::<Shared>(), cx.time());
        let is_biased =
            shared.aux_bias & VREF1VENABLE != 0 && shared.clocks.powered_down & PDEN_AUXBIAS == 0;
        if !matches!(self.state.cfg >> REFSEL_AT & 3, 1 | 2) {
            return Err("a conversion of the ADC with a reserved REFSEL");
        }
        let clock = shared.clocks.function(Function::Adc, time);
        let hz = clock.map_or(0, |(rate, _)| rate.nominal_hz);
        let mut report = |kind, by| {
            cx.report(Finding { kind, net: None, time, by, component: () });
        };
        if !is_biased {
            let by = "a conversion of the ADC without its 1 V reference (PDEN_AUXBIAS of \
                      PDRUNCFG0, VREF1VENABLE of AUX_BIAS)";
            report(FindingKind::UnknownVoltage, by);
        }
        if hz > MAX_HZ {
            report(FindingKind::SpeedGrade, "a clock of the ADC above 24 MHz");
        }
        // "PUDLY * 4 * ADCclock > tADCSTUP", where the manual's example is
        // equal.
        let delay = 4 * u64::from(self.state.cfg >> PUDLY_AT & 0xFF);
        if delay * 1_000_000 < START_UP_US * hz {
            let by = "a conversion of the ADC before its analog circuits have started (PUDLY)";
            report(FindingKind::SetupTime, by);
        }
        if self.state.gains.iter().any(|gain| gain & VALID_GAIN == 0) {
            let by = "a conversion of the ADC before its calibration (CAL_REQ, GCRn)";
            report(FindingKind::SetupTime, by);
        }
        Ok(())
    }

    /// The voltage of the input of `channel` on `side`, if it has one that is
    /// known.
    fn input(
        &self,
        channel: u32,
        side: usize,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, &'static str> {
        let net = match (channel, side) {
            (VDDA, 0) => self.rails.vcc,
            (BANDGAP, 0) => return Ok(Some(BANDGAP_VOLTS)),
            (TEMPERATURE, _) => return Err("the temperature sensor of the ADC"),
            _ => match PINS.get(channel as usize) {
                Some(pins) => {
                    let (net, is_connected) = analog_net(cx, pins[side])?;
                    if !is_connected {
                        let (kind, time) = (FindingKind::InputDisabled, cx.time());
                        cx.report(Finding { kind, net: Some(net), time, by: NAME, component: () });
                        return Ok(None);
                    }
                    net
                }
                None => return Err("a channel of the ADC without an input (ADCH, CTYPE)"),
            },
        };
        let volts = cx.nets.voltage(net, self.rails.gnd);
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), NAME),
                _ => Finding::unknown_input(net, cx.time(), NAME),
            });
        }
        Ok(volts)
    }

    /// Take what `channel` has at its inputs, as `command` says: the codes of
    /// the results that it has. An input that nobody knows gives 0.
    fn sample(
        &self,
        channel: u32,
        command: Command,
        cx: &mut BusCx,
    ) -> Result<[Option<i32>; 2], &'static str> {
        let Some(full) = cx.nets.voltage(self.rails.vcc, self.rails.gnd) else {
            cx.report(Finding::unknown_input(self.rails.vcc, cx.time(), "the reference of ADC0"));
            return Ok([Some(0), Some(0)]);
        };
        let mut code = |side| {
            let volts = self.input(channel, side, cx)?;
            Ok(Some(volts.map_or(0, |volts| self.state.code(volts, full, side, command))))
        };
        Ok(match command.low >> CTYPE_AT & 3 {
            0 => [code(0)?, None],
            1 => [code(1)?, None],
            3 => [code(0)?, code(1)?],
            _ => {
                let inputs = (self.input(channel, 0, cx)?, self.input(channel, 1, cx)?);
                let (Some(a), Some(b)) = inputs else { return Ok([Some(0), None]) };
                [Some(self.state.code(a - b, full, 0, command)), None]
            }
        })
    }

    /// Take in how the sequence of `trigger` ended.
    fn sequence_end(&mut self, trigger: usize, end: &End) -> Result<(), &'static str> {
        let state = &mut self.state;
        (state.active, state.is_waiting) = (None, false);
        match end {
            End::Complete if state.interrupts >> (TCOMP_IE_AT + trigger) & 1 != 0 => {
                state.tstat |= 1 << (TCOMP_FLAG_AT + trigger);
                state.flags |= TCOMP_INT;
            }
            End::Complete => {}
            End::Interrupted if state.cfg & TRES != 0 => {
                return Err(
                    "the ADC resuming an interrupted sequence (TRES), which erratum ADC.1 \
                            says is not supported",
                );
            }
            End::Interrupted => {
                state.tstat |= 1 << trigger;
                state.flags |= TEXC_INT;
            }
            End::Resynchronized if state.cfg & TRES != 0 => {
                return Err("the ADC restarting a resynchronized sequence (TRES), which erratum \
                            ADC.1 says is not supported");
            }
            End::Resynchronized => {
                for side in 0..2 {
                    let fifo = state.triggers[trigger] >> (FIFO_SEL_AT + side) & 1;
                    state.fifos[fifo as usize].clear();
                }
            }
            // "All pending trigger events are discarded."
            End::Overflow => state.pending = 0,
        }
        Ok(())
    }
}

/// Report the ADC having work without a clock.
fn clock_need(cx: &mut BusCx) {
    if !is_clocked(Function::Adc, cx) {
        cx.report(Finding::clock_stopped(cx.time(), NAME));
    }
}

/// What the ADC does over time, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Adc>>) {
    let clock = clock_watch(&cx, Function::Adc, Adc::at_work);
    let work = join(triggers_watch(&cx), conversions(&cx));
    let mut work = pin!(join(clock, work));
    // The requests to the DMAs follow whatever it does.
    poll_fn(|context| {
        let done = work.as_mut().poll(context);
        cx.access(|bus, cx| bus.block.requests_drive(cx));
        done
    })
    .await;
}

/// Have each rising edge of a hardware trigger that is enabled be one. The edge
/// is seen at the next clock, where the manual wants a pulse of 1.5 clocks.
async fn triggers_watch(cx: &Cx<Bus<Adc>>) {
    let sources = cx.regs(|bus| bus.block.sources);
    let levels = || sources.map(|net| net.is_some_and(|net| cx.level(net) == Level::High));
    let mut before = levels();
    loop {
        first(sources.iter().flatten().map(|&net| cx.changed(net))).await;
        let now = levels();
        for n in (0..TRIGGERS).filter(|&n| now[n] && !before[n]) {
            cx.access(|bus, cx| {
                if bus.block.state.triggers[n] & HTEN != 0 {
                    bus.block.trigger(n, cx);
                }
            });
        }
        before = now;
    }
}

type Task<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// Convert while the ADC is enabled, and from anew once it is enabled again.
async fn conversions(cx: &Cx<Bus<Adc>>) {
    loop {
        let (epoch, is_enabled) = cx.regs(|bus| (bus.block.epoch, bus.block.state.is_enabled()));
        let over = async {
            while cx.regs(|bus| bus.block.epoch) == epoch {
                cx.written().await;
            }
        };
        if is_enabled {
            let tasks: [Task<()>; 2] = [Box::pin(serve(cx)), Box::pin(over)];
            first(tasks).await;
        } else {
            over.await;
        }
    }
}

/// Wait until the state gives something, which a write or a trigger can have it
/// do.
async fn state_give<T>(cx: &Cx<Bus<Adc>>, give: impl Fn(&mut State) -> Option<T>) -> T {
    let mut written = cx.written();
    poll_fn(|context| {
        loop {
            if let Some(given) = cx.regs(|bus| give(&mut bus.block.state)) {
                return Poll::Ready(given);
            }
            if Pin::new(&mut written).poll(context).is_pending() {
                return Poll::Pending;
            }
            written = cx.written();
        }
    })
    .await
}

/// See to the calibrations and triggers that come, one after the other.
async fn serve(cx: &Cx<Bus<Adc>>) {
    loop {
        let next = cx.regs(|bus| {
            let state = &mut bus.block.state;
            let next = state.next();
            // "ADC analog circuits are only enabled while conversions are
            // active" without PWREN.
            if next.is_none() && state.cfg & PWREN == 0 {
                state.ready_at = None;
            }
            next
        });
        let next = match next {
            Some(next) => next,
            None => state_give(cx, |state| state.next()).await,
        };
        let done = match next {
            Next::OffsetCalibration => {
                offset_calibrate(cx).await;
                Ok(())
            }
            Next::Calibration => {
                calibrate(cx).await;
                Ok(())
            }
            Next::Trigger(trigger) => trigger_serve(cx, trigger).await,
        };
        if let Err(what) = done {
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
    }
}

/// The clocks of the conversions that a calibration averages, for one value.
fn calibration_clocks(state: &State) -> u64 {
    (SAMPLE + CONVERSION) << (state.ctrl >> CAL_AVGS_AT & 7)
}

/// Section 38.7.5.3: "When the CALOFS routine is completed, the STAT[CAL_RDY]
/// bit will be set".
async fn offset_calibrate(cx: &Cx<Bus<Adc>>) {
    let clocks = cx.regs(|bus| {
        bus.block.state.is_calibrating = true;
        calibration_clocks(&bus.block.state)
    });
    loop {
        cx.clocks(clocks).await;
        let is_done = cx.access(|bus, cx| {
            let adc = &mut bus.block;
            adc.state.offset_trim = 0;
            adc.state.flags |= CAL_RDY;
            let is_cleared = !adc.has_adc2 || cx.cycle - adc.accessed_at <= POLLED;
            if is_cleared {
                adc.state.ctrl &= !CALOFS;
                adc.state.is_calibrating = false;
            } else {
                let by = "erratum ADC.2: an offset calibration that starts again (CALOFS)";
                cx.report(Finding::erratum(cx.time(), by));
            }
            is_cleared
        });
        if is_done {
            return;
        }
    }
}

/// Measure the gain, and wait for the program to calculate GCRn from it.
async fn calibrate(cx: &Cx<Bus<Adc>>) {
    let clocks = cx.regs(|bus| {
        let state = &mut bus.block.state;
        state.ctrl &= !CAL_REQ;
        (state.is_calibrating, state.is_measured) = (true, false);
        CODES as u64 * calibration_clocks(state)
    });
    cx.clocks(clocks).await;
    cx.regs(|bus| {
        let state = &mut bus.block.state;
        (state.is_measured, state.codes) = (true, [[0; CODES]; 2]);
        bus.block.calibration_end();
    });
    state_give(cx, |state| (state.flags & CAL_RDY != 0).then_some(())).await;
    cx.regs(|bus| bus.block.state.is_calibrating = false);
}

/// Run the sequence of `trigger`, until it is complete or another one
/// interrupts it.
async fn trigger_serve(cx: &Cx<Bus<Adc>>, trigger: usize) -> Result<(), &'static str> {
    let now = cx.now();
    cx.access(|bus, cx| {
        let state = &mut bus.block.state;
        state.trigger_take(trigger);
        state.active = Some((trigger, 0));
        (state.is_last, state.is_resynchronized) = (false, false);
        state.power_up(now);
        bus.block.sequence_check(cx)
    })?;
    let interrupted = async {
        // A sequence that waits for its trigger is between two commands.
        let come = |state: &mut State| {
            let at = if state.is_waiting { TPRICTRL } else { 0 };
            state.is_exceeded(trigger, at).then_some(())
        };
        state_give(cx, come).await;
        Ok(End::Interrupted)
    };
    let resynchronized = async {
        state_give(cx, |state| state.is_resynchronized.then_some(())).await;
        Ok(End::Resynchronized)
    };
    let tasks: [Task<Result<End, &'static str>>; 3] =
        [Box::pin(sequence(cx, trigger)), Box::pin(resynchronized), Box::pin(interrupted)];
    let (_, end) = first(tasks).await;
    let end = end?;
    cx.regs(|bus| bus.block.sequence_end(trigger, &end))
}

/// Run the commands of `trigger`, as figure 142 has them.
async fn sequence(cx: &Cx<Bus<Adc>>, trigger: usize) -> Result<End, &'static str> {
    let (control, ready_at) = cx.regs(|bus| {
        let state = &bus.block.state;
        (state.triggers[trigger], state.ready_at)
    });
    cx.until(ready_at.unwrap_or(0)).await;
    match control >> TDLY_AT & 0xF {
        0 => {}
        power => cx.clocks(1 << power).await,
    }
    let mut number = (control >> TCMD_AT & 0xF) as usize;
    loop {
        let command = cx.regs(|bus| {
            let state = &mut bus.block.state;
            state.active = Some((trigger, number));
            state.is_waiting = state.commands[number - 1].high & WAIT_TRIG != 0;
            state.commands[number - 1]
        });
        if command.high & WAIT_TRIG != 0 {
            state_give(cx, |state| state.trigger_take(trigger)).await;
            cx.regs(|bus| bus.block.state.is_waiting = false);
        }
        if let Some(end) = command_run(cx, trigger, number, command).await? {
            return Ok(end);
        }
        number = command.next();
    }
}

/// Run the `command` with that `number`, and wait the pause after it. Returns
/// how the sequence ends, if it does with it.
async fn command_run(
    cx: &Cx<Bus<Adc>>,
    trigger: usize,
    number: usize,
    command: Command,
) -> Result<Option<End>, &'static str> {
    let loops = command.high >> LOOP_AT & 0xF;
    let mut count = 0;
    loop {
        let offset = if command.high & LWI != 0 { count } else { 0 };
        let repeats = command.high & CMPEN == 3;
        let ends = count == loops && command.next() == 0 && !repeats;
        let results = convert(cx, (command.low & ADCH) + offset, command, ends).await?;
        if repeats {
            cx.clocks(COMPARISON).await;
        }
        let (is_stored, has_room) = cx.regs(|bus| {
            let state = &mut bus.block.state;
            // "Only the A side channels will be used for the comparison."
            let is_stored = command.high & CMPEN == 0
                || results[0].is_some_and(|result| is_true(result, state.compares[number - 1]));
            let mut stored = results.iter().enumerate().filter(|_| is_stored);
            let has_room = stored.all(|(side, result)| {
                result.is_none_or(|result| state.result_put(side, count, result))
            });
            (is_stored, has_room)
        });
        if !has_room {
            return Ok(Some(End::Overflow));
        }
        let is_last = count == loops && (is_stored || !repeats);
        if is_last && command.next() == 0 {
            return Ok(Some(End::Complete));
        }
        let boundary = if is_last { 2 } else { 1 };
        let (is_exceeded, pause) = cx.regs(|bus| {
            let state = &bus.block.state;
            let pause = if state.pause & PAUSEEN != 0 { state.pause & PAUSEDLY } else { 0 };
            (state.is_exceeded(trigger, boundary), 4 * u64::from(pause))
        });
        if is_exceeded {
            return Ok(Some(End::Interrupted));
        }
        cx.clocks(pause).await;
        if is_last {
            return Ok(None);
        }
        count += u32::from(is_stored || !repeats);
    }
}

/// Convert `channel`, as often as AVGS says: the results, as the bits D of
/// RESFIFOn. The sequence `ends` with it.
async fn convert(
    cx: &Cx<Bus<Adc>>,
    channel: u32,
    command: Command,
    ends: bool,
) -> Result<[Option<u16>; 2], &'static str> {
    let averages = command.high >> AVGS_AT & 7;
    let sample = SAMPLE
        + match command.high >> STS_AT & 7 {
            0 => 0,
            power => 1 << power,
        };
    let mut sums = [None; 2];
    for left in (0..1 << averages).rev() {
        cx.regs(|bus| bus.block.state.is_last = ends && left == 0);
        cx.clocks(sample).await;
        let codes = cx.access(|bus, cx| bus.block.sample(channel, command, cx))?;
        for (sum, code) in sums.iter_mut().zip(codes) {
            *sum = code.map(|code| sum.unwrap_or(0) + code);
        }
        cx.clocks(CONVERSION).await;
    }
    // The bits that are 0 in standard resolution stay 0.
    let mask = if command.low & MODE != 0 { !0 } else { !7 };
    Ok(sums.map(|sum| sum.map(|sum| (sum >> averages & mask) as u16)))
}

impl Block for Adc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.accessed_at = cx.cycle;
        let value = self.register_read(offset);
        self.requests_drive(cx);
        value
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.accessed_at = cx.cycle;
        self.register_write(offset, value, cx)?;
        self.requests_drive(cx);
        Ok(())
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        self.state = State::new(0);
        self.epoch += 1;
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        self.state = State::new(0);
        self.epoch += 1;
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        if self.state.is_requesting() { 1 << self.irq } else { 0 }
    }
}
