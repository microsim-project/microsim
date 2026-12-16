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
//! Modelled: normal mode and the two CTC modes, the internal prescaler, the
//! 16-bit registers through the shared TEMP byte, the compare outputs with
//! their forced compares, the input capture from the ICPn pin, and the
//! interrupt flags. Not modelled, and a fault when selected: the PWM modes,
//! the input capture's noise canceler, and the external clock input.
//!
//! A compare output reaches its pin through a net of the chip's own, which
//! the timer drives with OCnx while COMnx is not 0 and leaves alone
//! otherwise. The port follows it as `gpio::Takeover::PortValue` says.
//!
//! The timing follows Timer/Counter0's, from the timing diagrams of section
//! 16.10: a compare flag is raised by the count after the match, the
//! overflow flag by the count from MAX to 0, and ICFn, where ICRn is TOP, by
//! the count from TOP to 0. Writing TCNTn blocks a compare match, and the
//! match with TOP, on the count that follows (section 16.7.2), as reset
//! does. A compare match changes OCnx on the count that raises its flag.
//!
//! Where the datasheet says nothing, the model follows Microchip's simulator
//! core for the ATmega168P (see the `microsim-mchp` crate), as noted where it
//! does.
// TODO: confirm on hardware.

use std::iter;

use super::Fault;
use crate::gpio::sample_time;
use crate::layout::{Layout, ModelledRegister};
use microsim_core::Finding;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};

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

/// Which value the counter counts up to before it starts again from 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Top {
    /// MAX, 0xFFFF: normal mode.
    Max,
    /// OCRnA: CTC mode 4.
    OcrA,
    /// ICRn: CTC mode 12, where the input capture is off.
    Icr,
}

/// The counter itself, separate from the bookkeeping, so that the same code
/// advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    tcnt: u16,
    ocr: [u16; 3],
    /// The compare units there are.
    channels: usize,
    icr: u16,
    top: Top,
    /// TCNTn was written, so the next count ignores compare matches.
    block_compare: bool,
}

impl Counter {
    /// TOP, where it is not MAX.
    fn top(&self) -> Option<u16> {
        match self.top {
            Top::Max => None,
            Top::OcrA => Some(self.ocr[0]),
            Top::Icr => Some(self.icr),
        }
    }

    /// Count once and return the flags this count raises.
    fn tick(&mut self) -> u8 {
        let value = self.tcnt;
        let compare = !std::mem::take(&mut self.block_compare);
        let mut raised = 0;
        if compare {
            for (x, &ocr) in self.ocr[..self.channels].iter().enumerate() {
                if value == ocr {
                    raised |= OCFA << x;
                }
            }
        }
        let at_top = compare && self.top() == Some(value);
        if at_top && self.top == Top::Icr {
            raised |= ICF;
        }
        if value == 0xFFFF {
            raised |= TOV;
        }
        self.tcnt = if at_top { 0 } else { value.wrapping_add(1) };
        raised
    }

    /// Counts until the counter holds a value at which the following count
    /// does something other than add one.
    fn quiet(&self) -> u64 {
        if self.block_compare {
            return 0;
        }
        let value = self.tcnt;
        let targets = self.ocr[..self.channels].iter().copied().chain(self.top());
        let quiet = targets.filter(|&target| target >= value).map(|target| target - value);
        u64::from(quiet.fold(0xFFFF - value, u16::min))
    }

    /// Count `ticks` times, calling `raise(flags, n)` for the n-th count
    /// (starting at 1) whenever it raises flags. Stops early when `raise`
    /// returns false. Runs of counts where nothing happens are skipped in
    /// one step.
    fn advance(&mut self, ticks: u64, mut raise: impl FnMut(u8, u64) -> bool) {
        let mut done = 0;
        while done < ticks {
            let quiet = self.quiet();
            if quiet > 0 {
                let skip = quiet.min(ticks - done);
                self.tcnt += skip as u16;
                done += skip;
            } else {
                let raised = self.tick();
                done += 1;
                if raised != 0 && !raise(raised, done) {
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
    /// The input capture pin.
    icp: NetId,
    /// ICPn's level as the edge detector last saw it, at edge `detected`.
    icp_high: bool,
    /// The edge up to which the edge detector has run.
    detected: u64,
    /// The edges at which captures are due.
    captures: Vec<u64>,
    layout: Layout,
    vectors: Vectors,
}

impl Timer16 {
    /// A timer with `channels` compare units, its registers and vectors
    /// where a device has them, its input capture on `icp`, and its compare
    /// outputs driven by `outputs`.
    pub fn placed(
        layout: Layout,
        vectors: Vectors,
        channels: usize,
        icp: NetId,
        outputs: [Option<DriverId>; 3],
    ) -> Self {
        assert!(matches!(channels, 2 | 3), "a 16-bit timer has two or three compare units");
        let counter =
            Counter { tcnt: 0, ocr: [0; 3], channels, icr: 0, top: Top::Max, block_compare: true };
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
            icp,
            icp_high: false,
            detected: 0,
            captures: Vec::new(),
            layout,
            vectors,
        }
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

    /// Catch up with every count at or before `cycle`.
    fn count(&mut self, cycle: u64) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        if let Some(division) = self.division() {
            let first = self.synced / division;
            let ticks = cycle / division - first;
            let (tifr, raised_at, oc) = (&mut self.tifr, &mut self.raised_at, &mut self.oc);
            let tccra = self.tccra;
            self.counter.advance(ticks, |raised, n| {
                for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                    if raised & !*tifr & (1 << bit) != 0 {
                        *raised_at = (first + n) * division;
                    }
                }
                *tifr |= raised;
                for x in (0..3).filter(|x| raised & OCFA << x != 0) {
                    *oc = compare_output(tccra, x, *oc);
                }
                true
            });
        }
        self.synced = cycle;
    }

    /// Whether ICPn's edges are captured: not where ICRn is TOP (section
    /// 16.11.2).
    fn capturing(&self) -> bool {
        self.counter.top != Top::Icr
    }

    /// The first edge at which the synchroniser has the level a net took at
    /// `time`.
    fn edge_seeing(cx: &BusCx, time: microsim_core::sim::Time) -> u64 {
        let edge = cx.clock.edge_at_or_after(time);
        if time <= sample_time(cx.clock, edge) { edge } else { edge + 1 }
    }

    /// Run the edge detector for every edge up to `to`, and note the
    /// captures it starts.
    ///
    /// The edge detector runs only while the chip does: it starts from the
    /// level ICPn has as the chip comes out of reset.
    fn detect(&mut self, to: u64, cx: &mut BusCx) {
        let level_at = |edge| cx.nets.level_at(self.icp, sample_time(cx.clock, edge));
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
        let since = sample_time(cx.clock, self.detected);
        let history = cx.nets.history(self.icp);
        let changes = history.iter().rev().take_while(|&&(time, _)| time > since);
        let mut edges: Vec<u64> = changes.map(|&(time, _)| Self::edge_seeing(cx, time)).collect();
        edges.sort_unstable();
        edges.dedup();
        let detected = self.detected;
        for edge in edges.into_iter().filter(|&edge| edge > detected && edge <= to) {
            let time = sample_time(cx.clock, edge);
            let level = cx.nets.level_at(self.icp, time);
            if self.timsk & ICF != 0 {
                let matters = level != Level::Floating || cx.nets.driver_count(self.icp) > 1;
                if let Some(finding) = Finding::unclear_input(level, self.icp, time, BY_ICP)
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
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) {
        self.detect(cycle, cx);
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
    }

    /// Bits 7 to 2 of TCCRnA: COMnx for each compare unit x (section
    /// 16.11.1).
    fn com_mode(&self, x: usize) -> u8 {
        self.tccra >> (6 - 2 * x) & 0b11
    }

    /// Drive each output pin with OCnx while COMnx connects it, and leave it
    /// to the port otherwise (section 16.8). The change is at `cx.cycle`.
    fn drive_outputs(&mut self, cx: &mut BusCx) {
        for x in 0..self.counter.channels {
            let Some(driver) = self.outputs[x] else { continue };
            let drive = match (self.com_mode(x), self.oc & 1 << x != 0) {
                (0, _) => Drive::HighZ,
                (_, true) => Drive::High,
                (_, false) => Drive::Low,
            };
            if drive != self.driven[x] {
                self.driven[x] = drive;
                cx.drive(driver, drive);
            }
        }
    }

    /// The compare flags whose matches change an output on a pin: those of
    /// the units whose COMnx is not 0.
    fn connected(&self) -> u8 {
        let connected = |&x: &usize| self.outputs[x].is_some() && self.com_mode(x) != 0;
        (0..self.counter.channels).filter(connected).fold(0, |flags, x| flags | OCFA << x)
    }

    /// The cycle at which a flag in `wanted` is next raised by a count,
    /// assuming no register is written before then.
    fn next_raise(&self, wanted: u8) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        // Any flag that can be raised at all is raised within two trips
        // around the counter.
        counter.advance(2 << 16, |raised, n| {
            if raised & wanted != 0 {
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
        let upcoming = self.next_raise(enabled & !self.tifr).map(|raised| raised + 1);
        // A match changes a connected output at the count itself.
        let output = self.next_raise(self.connected());
        let mut wakes: Vec<u64> = pending.chain(upcoming).chain(output).collect();
        if enabled & ICF != 0 {
            wakes.extend(self.captures.iter().map(|&at| at + 1));
            let sampled = sample_time(cx.clock, cycle);
            let history = cx.nets.history(self.icp);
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
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> u8 {
        self.catch_up(cx.cycle, cx);
        let [ocr_a, ocr_b, ocr_c] = self.counter.ocr;
        match self.layout.model(addr) {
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
        }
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
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        self.catch_up(cx.cycle, cx);
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them.
            TIFR1 => self.tifr &= !(value & self.flags),
            TIMSK1 => self.timsk = value & self.flags,
            // Reserved COMnx bits, of a compare unit there is not, read as
            // 0.
            TCCR1A => self.set_mode(value & (self.com | 0b11), self.tccrb)?,
            TCCR1B => {
                if value & ICNC != 0 {
                    return Err(Fault::Unmodelled {
                        what: "the input capture noise canceler (ICNCn)",
                    });
                }
                if value & CS > 5 {
                    return Err(Fault::Unmodelled {
                        what: "the 16-bit timer's external clock on pin Tn",
                    });
                }
                // Bit 5 is reserved and reads as 0.
                self.set_mode(self.tccra, value & !(1 << 5))?;
            }
            // Section 16.7.1: a forced compare changes OCnx as COMnx says,
            // without a flag or clearing the counter. Its bits are strobes.
            TCCR1C => {
                for x in (0..self.counter.channels).filter(|x| value & 0x80 >> x != 0) {
                    self.oc = compare_output(self.tccra, x, self.oc);
                }
            }
            TCNT1H | ICR1H | OCR1AH | OCR1BH | OCR1CH => self.temp = value,
            TCNT1L => {
                self.counter.tcnt = self.word(value);
                self.counter.block_compare = true;
            }
            ICR1L => self.write_icr(value)?,
            OCR1AL => self.counter.ocr[0] = self.word(value),
            OCR1BL => self.counter.ocr[1] = self.word(value),
            OCR1CL => self.counter.ocr[2] = self.word(value),
            _ => unreachable!("not a 16-bit timer register: {addr:#x}"),
        }
        self.drive_outputs(cx);
        Ok(())
    }

    /// Section 16.6: "The ICR1 Register can only be written when using a
    /// Waveform Generation mode that utilizes the ICR1 Register for defining
    /// the counter’s TOP value."
    fn write_icr(&mut self, low: u8) -> Result<(), Fault> {
        if !self.capturing() {
            self.counter.icr = self.word(low);
            return Ok(());
        }
        Err(Fault::Undefined { what: "writing ICRn where it does not set TOP" })
    }

    /// SBI or CBI, which reach TIFRn only. There only setting a bit does
    /// anything.
    pub fn write_bit(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        debug_assert_eq!(self.layout.model(addr), TIFR1, "SBI and CBI reach TIFRn only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }

    /// Table 16-4: WGMn 0 is normal mode, 4 and 12 are CTC with TOP from
    /// OCRnA and ICRn, 13 is reserved, and the others are PWM modes.
    fn set_mode(&mut self, tccra: u8, tccrb: u8) -> Result<(), Fault> {
        let wgm = tccra & 0b11 | (tccrb >> 1) & 0b1100;
        self.counter.top = match wgm {
            0 => Top::Max,
            4 => Top::OcrA,
            12 => Top::Icr,
            13 => {
                return Err(Fault::Undefined {
                    what: "the reserved waveform generation mode 13 (WGMn)",
                });
            }
            _ => return Err(Fault::Unmodelled { what: "the 16-bit timer's PWM modes (WGMn)" }),
        };
        self.tccra = tccra;
        self.tccrb = tccrb;
        Ok(())
    }
}

/// The OCnx bits `oc` after a compare match of unit `x`, as its COMnx bits
/// in `tccra` say in a mode other than PWM: no change, toggle, clear or set
/// (table 16-1).
fn compare_output(tccra: u8, x: usize, oc: u8) -> u8 {
    let bit = 1 << x;
    match tccra >> (6 - 2 * x) & 0b11 {
        0 => oc,
        1 => oc ^ bit,
        2 => oc & !bit,
        _ => oc | bit,
    }
}

/// What reports ICPn at an unclear level.
const BY_ICP: &str = "an input capture";

/// A 16-bit timer with `channels` compare units, its registers and vectors
/// where a device has them, its input capture on `icp`, and its compare
/// outputs driven by `outputs`.
pub fn placed(
    layout: Layout,
    vectors: Vectors,
    channels: usize,
    icp: NetId,
    outputs: [Option<DriverId>; 3],
) -> Async<Timer16> {
    Async::new(Timer16::placed(layout, vectors, channels, icp, outputs), behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count
/// that changes a connected output, after a write or a handler entry, which
/// can move those cycles, and, while the capture interrupt is enabled, when
/// ICPn changes.
///
/// The work itself is in [`Timer16::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer16>) {
    loop {
        let (wake, icp) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.synced);
            timer.catch_up(cycle, bus);
            let icp = (timer.timsk & ICF != 0).then_some(timer.icp);
            (timer.next_wake(cycle, bus), icp)
        });
        let waits = iter::once(cx.written())
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(icp.map(|net| cx.changed(net)));
        first(waits).await;
    }
}

impl Registers for Timer16 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(Timer16::read(self, addr as u16, cx)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer16::write(self, addr as u16, value as u8, cx)
    }

    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, cx: &mut BusCx) -> Result<(), Fault> {
        Timer16::write_bit(self, addr as u16, bit, value, cx)
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        Timer16::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        self.catch_up(cx.cycle.max(self.synced), cx);
        let before = self.tifr;
        Timer16::acknowledge(self, vector);
        self.tifr != before
    }
}

#[cfg(test)]
mod tests;
