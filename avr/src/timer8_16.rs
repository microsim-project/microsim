//! Timer/Counter0 of the ATtiny261A, 461A and 861A, of 8 or 16 bits, doc8197C
//! chapter 11, and Timer/Counter1 of the ATtiny40, doc8263B chapter 12. The
//! sections below are doc8197C's.
//!
//! The counting is that of all the timers, in `timer.rs`. TCW0 makes the
//! counter one of 16 bits, with OCR0A and OCR0B the bytes of one compare
//! register, and ICEN0 makes OCR0A, or in 16 bits both, the input capture
//! register ICR0 (table 11-3). It has no compare outputs and no PWM modes. Its
//! prescaler is its own and runs freely (section 11.3.1.1), and TCCR0B has the
//! bits TSM and PSR0 that other chips have in GTCCR.
//!
//! The input capture is an [`EdgeDetector`] on ICP0 or, with ACIC0 set, on the
//! analog comparator's ACO. It captures only with ICEN0 set.
//!
//! In 16 bits the high bytes go through TEMP (section 11.9): TCNT0H and OCR0B
//! are written to it and TCNT0H is read from it. OCR0A and OCR0B read without
//! it, but for ICR0 in the input capture mode.
//!
//! Timer/Counter1 of the ATtiny40 is the same timer with its clock select in
//! TCCR1A, where CTC1 has the place of ACIC0 (section 12.10.1). The comparator
//! has ACIC, and Timer/Counter0, whose prescaler it shares, TSM and PSR
//! (chapter 13).
//!
//! The datasheets have TCNTnH for the 16-bit modes alone. In the 8-bit ones an
//! access of it is a fault, but for a read or write of 0 while TEMP and the
//! high byte are 0, which does the same whatever it reaches. Nor does they say
//! what becomes of a high byte other than 0 in an 8-bit mode, so that a change
//! back to 16 bits is a fault then.
//!
//! Section 11.10.7 has TICIE0 as read-only, and section 11.10.8 ICF0. Sections
//! 12.12.13 and 12.12.14, of the same registers, have them as R/W, and so do
//! the texts of both. The model follows those.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{InputId, NetId};

use crate::adc::Trigger;
use crate::edge_detector::{EdgeDetector, Select, Source};
use crate::layout::{Layout, ModelledRegister};
use crate::timer::{
    CS, HOLD_PRESCALER, Mode, Overflow, RESET_PRESCALER, SYNCHRONOUS_CLOCKS, Slope, Timer, Top,
    Update,
};
pub use crate::timer::{ICF, OCFA, OCFB, TOV};

// Data-space addresses, as on the ATtiny861A (chapter 22).
pub const OCR0B: u16 = 0x32;
pub const OCR0A: u16 = 0x33;
pub const TCNT0H: u16 = 0x34;
pub const TCCR0A: u16 = 0x35;
pub const TCNT0L: u16 = 0x52;
pub const TCCR0B: u16 = 0x53;
pub const TIFR: u16 = 0x58;
pub const TIMSK: u16 = 0x59;

// Bits of TCCR0A, section 11.10.1.
const TCW: u8 = 1 << 7;
const ICEN: u8 = 1 << 6;
const ICNC: u8 = 1 << 5;
const ICES: u8 = 1 << 4;
const ACIC: u8 = 1 << 3;
const CTC: u8 = 1 << 0;

/// CTC1 in the ATtiny40's TCCR1A, doc8263B section 12.10.1.
const CTC_40: u8 = 1 << 3;

// Bits of TCCR0B, section 11.10.2.
const TSM: u8 = 1 << 4;
const PSR: u8 = 1 << 3;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 8] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR0A], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}L", bytes: &[TCNT0L], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}H", bytes: &[TCNT0H], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR0B], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR0B], reset: Some(0) },
];

/// Which chip's timer one is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Timer/Counter0 of the ATtiny261A, 461A and 861A.
    Attiny261,
    /// Timer/Counter1 of the ATtiny40, without TCCRnB.
    Attiny40,
}

impl Kind {
    /// The registers of such a timer.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Attiny261 => &REGISTERS,
            Kind::Attiny40 => &REGISTERS[..7],
        }
    }

    /// The bits of TCCRnA.
    fn tccra(self) -> u8 {
        match self {
            Kind::Attiny261 => TCW | ICEN | ICNC | ICES | ACIC | CTC,
            Kind::Attiny40 => TCW | ICEN | ICNC | ICES | CTC_40 | CS,
        }
    }

    /// The bit of TCCRnA that selects CTC mode.
    fn ctc(self) -> u8 {
        if self == Kind::Attiny40 { CTC_40 } else { CTC }
    }
}

/// Clear timer on compare match, section 11.7.2.
const CTC_MODE: Mode = Mode {
    top: Top::OcrA,
    slope: Slope::Single,
    update: Update::Immediate,
    overflow: Overflow::Max,
    toggles_a: false,
};

/// Compare unit A, whose register is ICR0 too, and B, as bits.
const UNIT_A: u8 = 1 << 0;
const UNIT_B: u8 = 1 << 1;

/// The interrupt vector numbers of the timer on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub ovf: u32,
    pub capt: u32,
}

impl Vectors {
    /// Each flag's bit, as the model has it, with its vector.
    fn by_flag(self) -> [(u8, u32); 4] {
        let Vectors { compa, compb, ovf, capt } = self;
        [(OCFA, compa), (OCFB, compb), (TOV, ovf), (ICF, capt)]
    }
}

/// What the timer is wired to.
#[derive(Clone, Debug)]
pub struct Wires {
    /// T0, where the part's package has it.
    pub tn: Option<InputId>,
    /// ICP0, and the comparator's ACO.
    pub capture: Source,
    /// The flags that trigger the ADC, each with what it is wired to.
    pub triggers: Vec<(u8, Trigger)>,
    /// What counts the compare matches A.
    pub matches: Option<Trigger>,
}

#[derive(Clone, Debug)]
pub struct Timer8Or16 {
    kind: Kind,
    /// The counter, its clock and its flags. Its compare registers have what
    /// the counter is compared with.
    base: Timer,
    tccra: u8,
    /// TSM and PSR0, while TSM keeps it.
    sync: u8,
    /// OCR0A and OCR0B, the low and the high byte in the 16-bit modes.
    ocr: [u8; 2],
    temp: u8,
    /// Whether the high byte of the counter is one that nobody knows, since an
    /// 8-bit mode took over with it.
    is_high_lost: bool,
    detector: EdgeDetector,
    layout: Layout,
    vectors: Vectors,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Timer8Or16 {
    fn is_wide(&self) -> bool {
        self.tccra & TCW != 0
    }

    fn is_capturing(&self) -> bool {
        self.tccra & ICEN != 0
    }

    /// Catch up with everything at or before `cycle`: the counts and the
    /// captures, in their order.
    fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let found = self.detector.run(cycle, self.is_capturing(), cx);
        self.base.tn_detect(cycle, cx);
        let found = if self.is_capturing() { found } else { Vec::new() };
        for at in found {
            self.base.count(at, cx.clock);
            // Section 11.5: "The Input Capture Flag (ICF0) is set at the same
            // system clock as the TCNT0 value is copied into Input Capture
            // Register".
            let [low, high] = self.base.counter.tcnt.to_le_bytes();
            self.ocr[0] = low;
            if self.is_wide() {
                self.ocr[1] = high;
            }
            self.base.raise(ICF, at);
        }
        self.base.count(cycle, cx.clock);
        self.base.triggers_drive(cx);
        self.base.matches_drive(cx);
        self.base.undefined.take().map_or(Ok(()), Err)
    }

    /// Have the counter compare with the registers as the mode has them (table
    /// 11-3 and section 11.10.8): in 16 bits with one register, and not with
    /// what is ICR0.
    fn compares_set(&mut self) {
        let [a, b] = self.ocr;
        let (ocr, off) = match (self.is_wide(), self.is_capturing()) {
            (false, false) => ([a.into(), b.into(), 0], 0),
            (false, true) => ([0, b.into(), 0], UNIT_A),
            (true, false) => ([u16::from_le_bytes([a, b]), 0, 0], UNIT_B),
            (true, true) => ([0; 3], UNIT_A | UNIT_B),
        };
        self.base.counter.ocr = ocr;
        self.base.counter.buffer = ocr;
        self.base.counter.compares_off = off;
    }

    /// Write TCCR0A (section 11.10.1). The ATtiny40's has the clock select too.
    fn tccra_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let was_wide = self.is_wide();
        if self.kind == Kind::Attiny40 {
            self.base.clock_select(value & CS, cx)?;
        }
        self.tccra = value & self.kind.tccra();
        let is_wide = self.is_wide();
        let counter = &mut self.base.counter;
        if was_wide && !is_wide {
            self.is_high_lost = counter.tcnt > 0xFF;
            counter.tcnt &= 0xFF;
        } else if !was_wide && is_wide && self.is_high_lost {
            return undefined(
                "the Timer/Counter back in a 16-bit mode after an 8-bit one took over with TCNTnH \
                 not 0 (TCCRnA TCWn)",
            );
        }
        counter.max = if is_wide { 0xFFFF } else { 0xFF };
        let ctc = self.kind.ctc();
        let is_ctc = self.tccra & (TCW | ICEN | ctc) == ctc;
        counter.mode = if is_ctc { CTC_MODE } else { Mode::NORMAL };
        self.compares_set();
        self.detector.select(Select {
            comparator: self.kind == Kind::Attiny261 && self.tccra & ACIC != 0,
            rising: self.tccra & ICES != 0,
            cancels_noise: self.tccra & ICNC != 0,
        });
        Ok(())
    }

    /// Write TCCR0B (section 11.10.2). PSR0 stays set only while TSM is, and
    /// keeps the prescaler in reset, which halts the timer.
    fn tccrb_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let was_held = self.sync & PSR != 0;
        let is_held = value & (TSM | PSR) == TSM | PSR;
        self.sync = value & TSM | if is_held { PSR } else { 0 };
        if was_held && !is_held {
            self.base.signal(RESET_PRESCALER, cx)?;
        }
        self.base.clock_select(value & CS, cx)?;
        if is_held && !was_held {
            self.base.signal(HOLD_PRESCALER, cx)?;
        } else if !is_held && value & PSR != 0 {
            self.base.signal(RESET_PRESCALER, cx)?;
        }
        Ok(())
    }

    /// Fault an access of TCNT0H in an 8-bit mode, unless it is one of 0 that
    /// does the same whatever TCNT0H is then.
    fn high_check(&self, value: u8) -> Result<(), PeripheralFault> {
        if self.is_wide() || value == 0 && self.temp == 0 && !self.is_high_lost {
            return Ok(());
        }
        undefined("an access of TCNTnH in an 8-bit mode of the Timer/Counter (TCCRnA TCWn)")
    }

    fn register_read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        let is_icr = self.is_wide() && self.is_capturing();
        Ok(match self.layout.model(addr) {
            TIFR => {
                self.base.stopped_check(self.base.tifr == 0, cx)?;
                self.layout.flags_read(self.base.tifr)
            }
            TIMSK => {
                self.base.stopped_check(self.base.timsk == 0, cx)?;
                self.layout.flags_read(self.base.timsk)
            }
            TCCR0A => self.tccra,
            TCCR0B => self.sync | self.base.cs,
            TCNT0L => {
                let [low, high] = self.base.counter.tcnt.to_le_bytes();
                if self.is_wide() {
                    self.temp = high;
                }
                low
            }
            TCNT0H => {
                self.high_check(0)?;
                self.temp
            }
            OCR0A if is_icr => {
                self.temp = self.ocr[1];
                self.ocr[0]
            }
            OCR0B if is_icr => self.temp,
            OCR0A => self.ocr[0],
            OCR0B => self.ocr[1],
            _ => unreachable!("not a register of an 8 or 16-bit timer: {addr:#x}"),
        })
    }

    fn register_write(
        &mut self,
        addr: u16,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        match self.layout.model(addr) {
            TIFR => {
                let value = self.layout.flags_written(value);
                self.base.stopped_check(value & self.base.tifr == 0, cx)?;
                self.base.tifr &= !(value & self.base.flags);
            }
            TIMSK => {
                let value = self.layout.flags_written(value) & self.base.flags;
                self.base.stopped_check(value == self.base.timsk, cx)?;
                self.base.timsk = value;
            }
            TCCR0A => self.tccra_write(value, cx)?,
            TCCR0B => self.tccrb_write(value, cx)?,
            TCNT0L if self.is_wide() => {
                self.base.tcnt_write(u16::from_le_bytes([value, self.temp]));
            }
            TCNT0L => self.base.tcnt_write(value.into()),
            TCNT0H => {
                self.high_check(value)?;
                self.temp = value;
            }
            OCR0B if self.is_wide() => self.temp = value,
            OCR0A => {
                self.ocr[0] = value;
                if self.is_wide() {
                    self.ocr[1] = self.temp;
                }
                self.compares_set();
            }
            OCR0B => {
                self.ocr[1] = value;
                self.compares_set();
            }
            _ => unreachable!("not a register of an 8 or 16-bit timer: {addr:#x}"),
        }
        self.base.triggers_drive(cx);
        self.base.matches_drive(cx);
        Ok(())
    }

    /// Whether a capture matters at the cycle it comes: it requests an
    /// interrupt or triggers the ADC.
    fn awaits_capture(&self, cx: &BusCx) -> bool {
        self.is_capturing() && (self.base.timsk & ICF != 0 || self.base.awaits_trigger(ICF, cx))
    }

    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let mut wakes = self.base.wakes(cycle, cx);
        if self.awaits_capture(cx) {
            wakes.extend(self.detector.next_wake(cycle, cx));
        }
        wakes.into_iter().min()
    }
}

/// The timer at reset, with its registers and vectors where a device has them.
pub fn placed(kind: Kind, layout: Layout, vectors: Vectors, wires: Wires) -> Async<Timer8Or16> {
    let Wires { tn, capture, triggers, matches } = wires;
    let base = Timer::new(0xFF, &SYNCHRONOUS_CLOCKS, 2, true, tn, [None; 3])
        .with_triggers(triggers)
        .with_matches(matches);
    let timer = Timer8Or16 {
        kind,
        base,
        tccra: 0,
        sync: 0,
        ocr: [0; 2],
        temp: 0,
        is_high_lost: false,
        detector: EdgeDetector::new(capture, "an input capture"),
        layout,
        vectors,
    };
    Async::new(timer, behaviour)
}

/// Catch up, and again whenever an interrupt request, a trigger of the ADC or a
/// match that the USI counts can come, as the other timers do.
async fn behaviour(cx: Cx<Timer8Or16>) {
    loop {
        let (wake, nets, tn) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.base.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            let mut nets: Vec<NetId> = timer.base.trigger_selects().collect();
            nets.extend(timer.base.matches_selected());
            if timer.awaits_capture(bus) {
                nets.extend(timer.detector.watched(bus));
            }
            (timer.next_wake(cycle, bus), nets, timer.base.tn_net(bus))
        });
        let waits = iter::once(cx.written())
            .chain(nets.into_iter().map(|net| cx.changed(net)))
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(tn.into_iter().flat_map(|net| [cx.wave_changed(net), cx.clock_changed()]));
        first(waits).await;
    }
}

impl MemoryMapped for Timer8Or16 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.register_read(addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.register_write(addr as u16, value as u8, cx)
    }
}

impl Registers for Timer8Or16 {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.base.interrupts(cycle, self.vectors.by_flag().into_iter())
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.base.synced), cx) {
            cx.fault(fault);
        }
        let before = self.base.tifr;
        if let Some((bit, _)) = self.vectors.by_flag().into_iter().find(|&(_, v)| v == vector) {
            self.base.tifr &= !bit;
        }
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
        *self = Timer8Or16 { base, ..initial.clone() };
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        self.base.signal(signal, cx)
    }
}

#[cfg(test)]
mod tests;
