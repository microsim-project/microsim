//! The 16-bit Timer/Counters: Timer/Counter1 of the ATmega328P (DS40002061B
//! chapter 16), and Timer/Counter1 and 3 of the ATmega32U4 (Atmel-7766J
//! chapter 14), which have a third compare unit, C.
//!
//! The counting is that of all the timers, in `timer.rs`, which this puts
//! the 16-bit registers and the input capture around. The input capture
//! catches up as the counter does, from the history of the ICPn pin.
//!
//! Modelled: every waveform generation mode of table 16-4, with the compare
//! registers buffered in the PWM modes, the internal prescaler, the 16-bit
//! registers through the shared TEMP byte, the compare outputs with their
//! forced compares, the input capture from the ICPn pin, and the interrupt
//! flags, and the external clock on pin Tn. Not modelled, and a fault when
//! selected: the input capture's noise canceler.
//!
//! With ACIC set, Timer/Counter1 captures the analog comparator's ACO in
//! place of ICP1 (DS40002211A section 17.6.1, DS40002061B section 16.6.1),
//! through nets of the chip's own that the comparator drives with ACO and
//! ACIC. Both are "sampled using the same technique as for the Tn pin", so
//! that the edge detector sees ACO as it sees the pin. A change of ACIC that
//! changes the level it sees is an edge too, as "changing trigger source can
//! trigger a capture". An ATmega2560 on an Elegoo Mega 2560 board
//! (`tests/firmware/analog-edges.c`) captures ACO in the cycle in which ACSR
//! first reads it changed, which the comparator's net gives:
//! see [`crate::comparator::Capture`].
//!
//! The ATtiny102's Timer/Counter0 has a second set of pins, which REMAP in
//! GTCCR selects (doc42505D section 17.14.10). REMAP is in the overriding
//! signals of the compare outputs (tables 14-5 to 14-10), so that one that is
//! connected moves at once. The edge detector of ICPn sees the other pin from
//! then on, and a level other than the last is an edge, as with ACIC. Moving Tn
//! while the timer counts it is a fault.
//!
//! A compare output reaches its pin through a net of the chip's own, which
//! the timer drives with OCnx while COMnx is not 0 and leaves alone
//! otherwise. The port follows it as `gpio::Takeover::PortValue` says.
//!
//! The timing is that of `timer.rs`, from the timing diagrams of section
//! 16.10. ICFn, where ICRn is TOP, is raised by the count from TOP.
// TODO: confirm on hardware, and measure whether moving ICP0 to a pin of
// another level captures.

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{DriverId, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::adc::Trigger;
use crate::gpio::sample_time;
use crate::layout::{Layout, ModelledRegister};
use crate::remap;
use crate::timer::{
    CS, Mode, SYNCHRONOUS_CLOCKS, Timer, Top, changed_since, edges_seen, net_changed_since,
    net_edges_seen,
};
pub use crate::timer::{ICF, OCFA, OCFB, OCFC, TOV};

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

// Bits of TCCRnB, section 16.11.2.
const ICNC: u8 = 1 << 7;
const ICES: u8 = 1 << 6;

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
    #[cfg(test)]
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

/// The nets through which Timer/Counter1's input capture follows the analog
/// comparator: high while ACIC is set, and while ACO is.
#[derive(Clone, Copy, Debug)]
pub struct Comparator {
    pub acic: NetId,
    pub aco: NetId,
}

/// A set of pins of a timer: the inputs that read ICPn and Tn, where it has
/// one, and the drivers of its compare outputs.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub icp: InputId,
    pub tn: Option<InputId>,
    pub outputs: [Option<DriverId>; 3],
}

#[derive(Clone, Debug)]
pub struct Timer16 {
    /// The counter, its clock, flags and outputs.
    base: Timer,
    tccrb: u8,
    /// The high byte of a 16-bit access, section 16.3.
    temp: u8,
    /// The input that reads the input capture pin.
    icp: InputId,
    /// ICPn's level as the edge detector last saw it, at edge `detected`.
    icp_high: bool,
    /// The edge up to which the edge detector has run.
    detected: u64,
    /// The edges at which captures are due.
    captures: Vec<u64>,
    /// The analog comparator, which it captures in place of ICPn while ACIC
    /// is set, where it can.
    comparator: Option<Comparator>,
    /// The sets of pins that REMAP selects from, where it can.
    sets: Option<[Pins; 2]>,
    /// The first edge at which the edge detector sees the pin that REMAP last
    /// moved ICPn to.
    moved: Option<u64>,
    layout: Layout,
    vectors: Vectors,
}

impl Timer16 {
    /// A timer with `channels` compare units, placed where a device has it.
    ///
    /// Its registers and vectors are where `layout` and `vectors` put them.
    /// It has the pins `pins`.
    pub fn placed(
        layout: Layout,
        vectors: Vectors,
        channels: usize,
        Pins { icp, tn, outputs }: Pins,
    ) -> Self {
        assert!(matches!(channels, 2 | 3), "a 16-bit timer has two or three compare units");
        Timer16 {
            base: Timer::new(0xFFFF, &SYNCHRONOUS_CLOCKS, channels, true, tn, outputs),
            tccrb: 0,
            temp: 0,
            icp,
            icp_high: false,
            detected: 0,
            captures: Vec::new(),
            comparator: None,
            sets: None,
            moved: None,
            layout,
            vectors,
        }
    }

    /// The timer, capturing `comparator` in place of ICPn while ACIC is set.
    pub fn with_comparator(mut self, comparator: Option<Comparator>) -> Self {
        self.comparator = comparator;
        self
    }

    /// The timer, which REMAP moves from the first of `sets` to the second,
    /// where it has two.
    pub fn with_sets(mut self, sets: Option<[Pins; 2]>) -> Self {
        self.sets = sets;
        self
    }

    /// The timer, with its flags in `triggers` triggering the ADC through
    /// their drivers.
    pub fn with_triggers(mut self, triggers: Vec<(u8, Trigger)>) -> Self {
        self.base = self.base.with_triggers(triggers);
        self
    }

    /// The level that the edge detector sees at `time`, of ACO while ACIC is
    /// set and of ICPn otherwise, and whether it is ICPn's.
    fn source_at(&self, time: Time, cx: &BusCx) -> (Level, bool) {
        let acic = |comparator: &Comparator| cx.nets.level_at(comparator.acic, time) == Level::High;
        match self.comparator.filter(acic) {
            Some(comparator) => (cx.nets.level_at(comparator.aco, time), false),
            None => (cx.nets.reading_at(self.icp, time), true),
        }
    }

    /// The edges after `after`, up to `to`, at which the edge detector can see
    /// a change, in order.
    fn edges_seen(&self, cx: &BusCx, after: u64, to: u64) -> Vec<u64> {
        let mut edges = edges_seen(cx, self.icp, after, to);
        if let Some(moved) = self.moved.filter(|&moved| after < moved && moved <= to) {
            edges.push(moved);
            edges.sort_unstable();
            edges.dedup();
        }
        if let Some(Comparator { acic, aco }) = self.comparator {
            edges.extend(net_edges_seen(cx, acic, after, to));
            edges.extend(net_edges_seen(cx, aco, after, to));
            edges.sort_unstable();
            edges.dedup();
        }
        edges
    }

    /// Whether what the edge detector looks at has changed after the
    /// synchroniser's sample for `cycle`.
    fn changed_since(&self, cx: &BusCx, cycle: u64) -> bool {
        let nets = self.comparator.into_iter().flat_map(|c| [c.acic, c.aco]);
        changed_since(cx, self.icp, cycle)
            || self.moved.is_some_and(|moved| cycle < moved)
            || nets.into_iter().any(|net| net_changed_since(cx, net, cycle))
    }

    /// The nets the edge detector looks at.
    fn watched(&self, cx: &BusCx) -> Vec<NetId> {
        let nets = self.comparator.into_iter().flat_map(|c| [c.acic, c.aco]);
        iter::once(cx.nets.input_net(self.icp)).chain(nets).collect()
    }

    /// REMAP moves the timer to its other set of pins if `other`, and back
    /// otherwise, at `cx.cycle`, up to which it has caught up.
    fn pins_move(&mut self, other: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(sets) = self.sets else { return Ok(()) };
        let pins = sets[usize::from(other)];
        self.base.pins_move(pins.tn, pins.outputs, cx)?;
        self.icp = pins.icp;
        self.moved = Some(cx.cycle + 1);
        Ok(())
    }

    /// Whether ICPn's edges are captured: not where ICRn is TOP (section
    /// 16.11.2).
    fn capturing(&self) -> bool {
        self.base.counter.mode.top != Top::Icr
    }

    /// Run the edge detector for every edge up to `to`, and note the
    /// captures it starts.
    ///
    /// The edge detector runs only while the chip does: it starts from the
    /// level ICPn has as the chip comes out of reset.
    fn detect(&mut self, to: u64, cx: &mut BusCx) {
        let running = cx.running_since().filter(|&running| running <= to);
        let Some(running) = running else {
            self.detected = self.detected.max(to);
            return;
        };
        // The edge after the one the chip runs from sees what the reset
        // did to the pins, as ICPn's port letting it go.
        if running >= self.detected {
            self.detected = running + 1;
            let (level, _) = self.source_at(sample_time(cx.clock, self.detected), cx);
            self.icp_high = level == Level::High;
        }
        if to <= self.detected {
            return;
        }
        for edge in self.edges_seen(cx, self.detected, to) {
            let time = sample_time(cx.clock, edge);
            let (level, pin) = self.source_at(time, cx);
            if self.base.timsk & ICF != 0 && pin {
                let net = cx.nets.input_net(self.icp);
                let matters = level != Level::Floating || cx.nets.is_shared(net);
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
                // Section 16.6.1 has ICPn "sampled using the same technique
                // as for the T1 pin", which section 17.3 has updating the
                // counter 2.5 to 3.5 cycles after the pin's edge. An ATmega2560
                // on an Elegoo Mega 2560 board
                // (`tests/firmware/analog-edges.c`) captures sooner, at the
                // edge whose sample sees the change: of a pin that SBI sets,
                // ICR1 gets the count of the first cycle in which PINx reads it
                // set. Its ICF1 was not timed, and is taken to come with ICR1.
                if self.capturing() && high == rising {
                    self.captures.push(edge);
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
        self.base.tn_detect(cycle, cx);
        let mut captures = std::mem::take(&mut self.captures);
        captures.retain(|&at| {
            if at > cycle {
                return true;
            }
            self.base.count(at, cx.clock);
            self.base.counter.icr = self.base.counter.tcnt;
            self.base.raise(ICF, at);
            false
        });
        self.captures = captures;
        self.base.count(cycle, cx.clock);
        self.base.outputs_drive(cx);
        self.base.triggers_drive(cx);
        self.base.undefined.take().map_or(Ok(()), Err)
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. A flag raised at one clock edge is seen
    /// by the interrupt logic from the next edge on, as Timer/Counter0's.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        self.base.interrupts(cycle, self.vectors.by_flag())
    }

    /// The next cycle after `cycle` at which [`Timer16::interrupts`] can
    /// change without a register access, or at which the edge detector has
    /// a change of ICPn still to take in. The timer must have caught up to
    /// `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let mut wakes = self.base.wakes(cycle, cx);
        // A capture that triggers the ADC does so as ICFn is raised.
        let trigger = self.base.awaits_trigger(ICF, cx);
        if self.base.timsk & ICF != 0 || trigger {
            let late = u64::from(!trigger);
            wakes.extend(self.captures.iter().map(|&at| at + late));
            if self.changed_since(cx, cycle) {
                wakes.push(cycle + 1);
            }
        }
        wakes.into_iter().min()
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().find(|&(_, v)| v == vector) {
            self.base.tifr &= !bit;
        }
    }

    /// Read the register at `addr` during `cx.cycle`.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        // Section 16.7: "When the double buffering is enabled, the CPU has
        // access to the OCR1x Buffer Register".
        let [ocr_a, ocr_b, ocr_c] = [0, 1, 2].map(|x| self.base.ocr(x));
        Ok(match self.layout.model(addr) {
            TIFR1 => {
                self.base.stopped_check(self.base.tifr == 0, cx)?;
                self.layout.flags_read(self.base.tifr)
            }
            TIMSK1 => {
                self.base.stopped_check(self.base.timsk == 0, cx)?;
                self.layout.flags_read(self.base.timsk)
            }
            TCCR1A => self.base.tccra,
            TCCR1B => self.tccrb,
            // The force output compare bits are strobes, which read as 0.
            TCCR1C => 0,
            // Reading the low byte of TCNTn or ICRn copies its high byte to
            // TEMP, which a read of the high byte reads (section 16.3).
            TCNT1L => self.low(self.base.counter.tcnt),
            ICR1L => self.low(self.base.counter.icr),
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
            TIFR1 => {
                let value = self.layout.flags_written(value);
                self.base.stopped_check(value & self.base.tifr == 0, cx)?;
                self.base.tifr &= !(value & self.base.flags);
            }
            TIMSK1 => {
                let value = self.layout.flags_written(value) & self.base.flags;
                self.base.stopped_check(value == self.base.timsk, cx)?;
                self.base.timsk = value;
            }
            // Reserved COMnx bits, of a compare unit there is not, read as
            // 0.
            TCCR1A => self.mode_set(value & (self.base.com | 0b11), self.tccrb)?,
            TCCR1B => {
                if value & ICNC != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the input capture noise canceler (ICNCn)",
                    });
                }
                // Bit 5 is reserved and reads as 0.
                let value = value & !(1 << 5);
                let mode = Self::mode(self.base.tccra, value)?;
                self.base.clock_select(value & CS, cx)?;
                self.base.mode_set(mode, self.base.tccra);
                self.tccrb = value;
            }
            // FOCnA, FOCnB and FOCnC, in bits 7 to 5, are strobes (section
            // 16.11.3).
            TCCR1C => self.base.force(value.reverse_bits() & 0b111),
            TCNT1H | ICR1H | OCR1AH | OCR1BH | OCR1CH => self.temp = value,
            TCNT1L => self.base.tcnt_write(self.word(value)),
            ICR1L => self.icr_write(value)?,
            OCR1AL => self.ocr_write(0, value),
            OCR1BL => self.ocr_write(1, value),
            OCR1CL => self.ocr_write(2, value),
            _ => unreachable!("not a 16-bit timer register: {addr:#x}"),
        }
        self.base.outputs_drive(cx);
        self.base.triggers_drive(cx);
        Ok(())
    }

    /// Write OCRnx of unit `x`, with its high byte from TEMP. In a PWM mode
    /// the write goes to the buffer, and the compare register takes it at
    /// TOP or BOTTOM as table 16-4 says (section 16.7). "When using fixed TOP
    /// values the unused bits are masked to zero when any of the OCR1x
    /// Registers are written" (section 16.9.3).
    fn ocr_write(&mut self, x: usize, low: u8) {
        self.base.ocr_write(x, self.word(low));
    }

    /// Section 16.6: "The ICR1 Register can only be written when using a
    /// Waveform Generation mode that utilizes the ICR1 Register for defining
    /// the counter’s TOP value."
    fn icr_write(&mut self, low: u8) -> Result<(), PeripheralFault> {
        if !self.capturing() {
            self.base.counter.icr = self.word(low);
            return Ok(());
        }
        Err(PeripheralFault::Undefined { what: "writing ICRn where it does not set TOP" })
    }

    /// SBI or CBI, which reach TIFRn only. There only setting a bit does
    /// anything.
    pub fn bit_write(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(self.layout.model(addr), TIFR1, "SBI and CBI reach TIFRn only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }

    /// The waveform generation mode WGMn3:0 selects, from TCCRnA and TCCRnB
    /// (table 16-4).
    fn mode(tccra: u8, tccrb: u8) -> Result<Mode, PeripheralFault> {
        Mode::of_16_bits(tccra & 0b11 | (tccrb >> 1) & 0b1100)
    }

    /// Write TCCRnA, which sets COMnx and the low WGM bits.
    fn mode_set(&mut self, tccra: u8, tccrb: u8) -> Result<(), PeripheralFault> {
        let mode = Self::mode(tccra, tccrb)?;
        self.base.mode_set(mode, tccra);
        Ok(())
    }
}

/// What reports ICPn at an unclear level.
const BY_ICP: &str = "an input capture";

/// `timer` as a peripheral.
pub fn placed(timer: Timer16) -> Async<Timer16> {
    Async::new(timer, behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count
/// that changes a connected output, after a write or a handler entry, which
/// can move those cycles, while the capture interrupt is enabled, when ICPn
/// changes, and while the counter counts Tn's edges, when Tn changes. A clock
/// on Tn does so when it starts, ends or becomes another, and its counts come
/// at other cycles once the CPU's clock changes.
///
/// The work itself is in [`Timer16::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer16>) {
    loop {
        let (wake, icp, tn, selects) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.base.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let watched = timer.base.timsk & ICF != 0 || timer.base.awaits_trigger(ICF, bus);
            let icp = if watched { timer.watched(bus) } else { Vec::new() };
            let tn = timer.base.tn_net(bus);
            let selects: Vec<NetId> = timer.base.trigger_selects().collect();
            (timer.next_wake(cycle, bus), icp, tn, selects)
        });
        let waits = iter::once(cx.written())
            .chain(selects.into_iter().map(|net| cx.changed(net)))
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(icp.into_iter().map(|net| cx.changed(net)))
            .chain(tn.into_iter().flat_map(|net| [cx.wave_changed(net), cx.clock_changed()]));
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

    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer16::bit_write(self, addr as u16, bit, value, cx)
    }
}

impl Registers for Timer16 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer16::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.base.synced), cx) {
            cx.fault(fault);
        }
        let before = self.base.tifr;
        Timer16::acknowledge(self, vector);
        self.base.triggers_drive(cx);
        self.base.tifr != before
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        self.base.sleep(mode, cx);
        Ok(false)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        let base = self.base.after_reset(&initial.base, cx);
        *self = Timer16 { base, ..initial.clone() };
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        if let Some(other) = remap::moved(signal) {
            return self.pins_move(other, cx);
        }
        self.base.signal(signal, cx)
    }
}

#[cfg(test)]
mod tests;
