//! The micro-tick timer, UTICK: UM11126 rev 2.8 chapter 25.
//!
//! It counts the 1 MHz FRO down from DELAYVAL to 0, which takes DELAYVAL + 1
//! clocks, and requests its interrupt as it gets there. Then it stops, or
//! starts again with REPEAT.
//!
//! By section 25.3 the clock is enabled by bit 4 of CLOCK_CTRL. By table 140
//! that is the frequency measurement's, and bit 2 is the FRO 1 MHz clock "for
//! Micro-tick timer module", which this follows. Starting the timer without it
//! is a finding.
//!
//! A selected edge of an input loads its capture register, unless that has a
//! value that CAPCLR has not cleared. The value is "1 lower than the actual
//! value of the Micro-tick Timer at the moment of the capture event". The timer
//! compares samples of an input at two clock edges, so that it does not see a
//! shorter pulse.
//!
//! Not modelled, and faults: reading what a capture at 0 took, such as one of a
//! stopped timer, as the manual does not say what is below that.
// TODO: measure on hardware: which bit of CLOCK_CTRL enables the clock, and
// whether FRO1MHZ_CLK_ENA has to be set too (the model: bit 2 alone), the
// clocks from the write of CTRL to INTR and to ACTIVE (the model: DELAYVAL + 1
// and none), what a capture at 0 takes, whether a second edge changes a capture
// register that is valid, whether a pulse shorter than a clock is captured, and
// whether a write of CTRL clears INTR (the model: no).

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};

use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Function, RESERVED, is_clocked};
use crate::inputs::{INPUTS, Inputs};
use crate::pads::LineId;

const CTRL: u32 = 0x00;
const STAT: u32 = 0x04;
const CFG: u32 = 0x08;
const CAPCLR: u32 = 0x0C;
const CAP0: u32 = 0x10;

/// Table 553.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "STAT", offset: STAT, reset: Some(0) },
    Modelled { name: "CFG", offset: CFG, reset: Some(0) },
    Modelled { name: "CAPCLR", offset: CAPCLR, reset: None },
    Modelled { name: "CAP0", offset: CAP0, reset: Some(0) },
    Modelled { name: "CAP1", offset: CAP0 + 0x4, reset: Some(0) },
    Modelled { name: "CAP2", offset: CAP0 + 0x8, reset: Some(0) },
    Modelled { name: "CAP3", offset: CAP0 + 0xC, reset: Some(0) },
];

/// CTRL (table 554): DELAYVAL and REPEAT.
const DELAYVAL: u32 = 0x7FFF_FFFF;
const REPEAT: u32 = 1 << 31;
/// STAT (table 555).
const INTR: u32 = 1 << 0;
const ACTIVE: u32 = 1 << 1;
/// CFG (table 556): CAPENn, and CAPPOLn from bit 8 on.
const CAPEN: u32 = 0xF;
const CAPPOL_AT: u32 = 8;
const CFG_BITS: u32 = CAPEN | CAPEN << CAPPOL_AT;
/// CAPn (table 558).
const VALID: u32 = 1 << 31;

const NAME: &str = "UTICK0";
const LINES: [Option<LineId>; INPUTS] = {
    let line = LineId::tick_capture;
    [Some(line(0)), Some(line(1)), Some(line(2)), Some(line(3))]
};

pub(crate) struct Utick {
    irq: u32,
    /// The cycle that the rest is of.
    cycle: u64,
    control: u32,
    config: u32,
    flag: bool,
    /// The cycle in which the timer is at 0 next, if it counts.
    zero_at: Option<u64>,
    captures: [Option<Capture>; INPUTS],
    inputs: Inputs,
    /// The inputs that were high at the last clock edge.
    sampled: u32,
}

/// What a capture register took.
#[derive(Clone, Copy)]
enum Capture {
    Value(u32),
    /// The timer was at 0.
    AtZero,
}

impl Utick {
    /// A timer that requests the interrupt `irq`, as after a reset at `cycle`.
    pub fn new(irq: u32, cycle: u64) -> Utick {
        Utick {
            irq,
            cycle,
            control: 0,
            config: 0,
            flag: false,
            zero_at: None,
            captures: [None; INPUTS],
            inputs: Inputs::default(),
            sampled: 0,
        }
    }

    /// The clocks from the start to 0.
    fn delay(&self) -> u64 {
        u64::from(self.control & DELAYVAL) + 1
    }

    /// Take in the clock edges up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        if cycle == self.cycle {
            return;
        }
        // The inputs have been as they are since the first of the edges.
        let rises_wanted = !(self.config >> CAPPOL_AT);
        let edges = (self.inputs.high ^ self.sampled) & !(self.inputs.high ^ rises_wanted);
        // It is at 0 also before the first edge after its start, and after it
        // got there with REPEAT, until it has DELAYVAL again.
        let count = self.zero_at.map(|zero_at| zero_at - self.cycle);
        let count = count.filter(|&count| count < self.delay());
        let capture = count.map_or(Capture::AtZero, |count| Capture::Value(count as u32 - 1));
        for input in (0..INPUTS).filter(|input| edges & self.config & CAPEN & 1 << input != 0) {
            self.captures[input].get_or_insert(capture);
        }
        self.sampled = self.inputs.high;
        self.cycle = cycle;
        if let Some(zero_at) = self.zero_at.filter(|&zero_at| zero_at <= cycle) {
            self.flag = true;
            let delay = self.delay();
            let more = (cycle - zero_at) / delay + 1;
            self.zero_at = (self.control & REPEAT != 0).then(|| zero_at + more * delay);
        }
    }
}

impl Block for Utick {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.advance(cx.cycle);
        Ok(match offset {
            CTRL => self.control,
            STAT => {
                let active = if self.zero_at.is_some() { ACTIVE } else { 0 };
                active | if self.flag { INTR } else { 0 }
            }
            CFG => self.config,
            CAPCLR => {
                return Err(Refused::Unmodelled("a read of a register that is only written"));
            }
            _ => match self.captures.get((offset - CAP0) as usize / 4).ok_or(Refused::NoModel)? {
                None => 0,
                Some(Capture::Value(value)) => VALID | value,
                Some(Capture::AtZero) => {
                    return Err(Refused::Unmodelled("a capture of a timer that is at 0"));
                }
            },
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.advance(cx.cycle);
        match offset {
            CTRL => {
                self.control = value;
                let runs = value & DELAYVAL != 0;
                self.zero_at = runs.then(|| cx.cycle + self.delay());
                if runs && !is_clocked(Function::Utick, cx) {
                    cx.report(Finding::clock_stopped(cx.time(), NAME));
                }
            }
            STAT => self.flag = false,
            CFG if value & !CFG_BITS != 0 => return Err(Refused::Unmodelled(RESERVED)),
            CFG => self.config = value,
            CAPCLR if value & !CAPEN != 0 => return Err(Refused::Unmodelled(RESERVED)),
            CAPCLR => {
                for (input, capture) in self.captures.iter_mut().enumerate() {
                    *capture = capture.filter(|_| value >> input & 1 == 0);
                }
            }
            _ if offset < CAP0 + 4 * INPUTS as u32 => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        *self = Utick::new(self.irq, cx.cycle);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.advance(cx.cycle);
        let new = self.inputs.take(self.config & CAPEN, &LINES, NAME, cx);
        self.sampled = self.sampled & !new | self.inputs.high & new;
    }

    fn waits(&self, cx: &BusCx) -> Vec<WaitFor> {
        let zero = self.zero_at.filter(|_| !self.flag).map(WaitFor::Cycle);
        self.inputs.waits(&LINES, cx).into_iter().chain(zero).collect()
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.flag) << self.irq
    }
}
