//! The 8-bit Timer/Counters, around the counting the timers share.
//!
//! These are Timer/Counter0 (DS40002061B chapter 15, DS40002211A chapter 16)
//! and Timer/Counter2 (DS40002061B chapter 18, DS40002211A chapter 20). The
//! counting is in `timer.rs`.
//!
//! Modelled: every waveform generation mode of table 15-8, with the compare
//! registers buffered in the PWM modes, the internal prescaler, the compare
//! outputs with their forced compares, the external clock on pin Tn, and the
//! interrupt flags. The timing is that of `timer.rs`.
//!
//! Timer/Counter0 of the ATtiny48 and 88 has no compare outputs and no PWM,
//! only normal mode and CTC mode, which CTC0 selects next to the clock in its
//! one control register, TCCR0A (doc8008H chapter 11).
//!
//! Timer/Counter2 is the same timer, with a prescaler of its own that has
//! other divisions (table 18-9), no Tn, and ASSR for its asynchronous
//! operation from TOSC1 (section 18.9): from a watch crystal between TOSC1
//! and TOSC2, or with EXCLK from a clock on TOSC1. It then counts in a clock
//! domain of its own, which the CPU's clock samples. Writes of TCNT2, OCR2x
//! and TCCR2x wait for TOSC1, and the CPU sees counts and flags late. It runs
//! in ADC noise reduction, power-save and extended standby mode and wakes the
//! chip from them, and stops in power-down and standby mode, after which its
//! registers are lost. Not modelled, and a fault when used: PSRASY and TSM
//! with the asynchronous timer, and a clock on TOSC1 that changes while the
//! timer counts it. In a silicon revision whose oscillator is inaccurate, a
//! crystal is a finding, and counts as it is.
//!
//! Timer/Counter0 of the ATtiny87 and 167 is that timer with one compare unit,
//! without a mode that has OCR0A as TOP but CTC (DS40002167A chapter 10). TOSC1
//! and TOSC2 are XTAL1 and XTAL2, which it can have while the chip runs from
//! another source: otherwise AS0 is "forced to 0" (section 10.11.5).
//!
//! Timer/Counter0 of the ATtiny40 has the bits TSM and PSR, which other chips
//! have in GTCCR, in its TCCR0B (doc8263B section 13.3.1). It resets the
//! prescaler that Timer/Counter1 shares, and tells that timer.
//!
//! A compare output reaches its pin through a net of the chip's own, which
//! the timer drives with OCnx while COMnx connects it and leaves alone
//! otherwise. The port follows it as `gpio::Takeover::PortValue` says.

use std::iter;

use microsim_core::chip::oscillator::{self, crystal_circuit, external_clock};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Square};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::adc::Trigger;
use crate::layout::{Layout, ModelledRegister};
use crate::timer::{
    CS, HOLD_PRESCALER, Mode, RESET_PRESCALER, SYNCHRONOUS_CLOCKS, TIMER2_CLOCKS, Timer, Tosc,
};
pub use crate::timer::{OCFA, OCFB, TOV};
use crate::{Shared, power, sleep};

// Data-space addresses, of Timer/Counter0 on the ATmega328P.
pub const TIFR0: u16 = 0x35;
pub const TCCR0A: u16 = 0x44;
pub const TCCR0B: u16 = 0x45;
pub const TCNT0: u16 = 0x46;
pub const OCR0A: u16 = 0x47;
pub const OCR0B: u16 = 0x48;
pub const TIMSK0: u16 = 0x6E;
/// ASSR, of Timer/Counter2 on the ATmega328P.
pub const ASSR: u16 = 0xB6;

// Bits of TCCRnA and TCCRnB, sections 15.9.1 and 15.9.2.
const COMB: u8 = 0b11 << 4;
const WGM2: u8 = 1 << 3;

/// TSM and PSR in TCCR0B of the ATtiny40, doc8263B section 13.3.1.
pub(crate) const TSM: u8 = 1 << 5;
pub(crate) const PSR: u8 = 1 << 4;

/// CTC0 in TCCR0A of a timer that is [`Kind::CompareOnly`], doc8008H section
/// 11.8.1.
const CTC: u8 = 1 << 3;

// Bits of ASSR, DS40002211A section 20.10.6. Each busy flag is that of a
// register that waits for TOSC1, in this order from bit 4 down.
const EXCLK: u8 = 1 << 6;
const AS2: u8 = 1 << 5;
const BUSY: [u16; 5] = [TCCR0B, TCCR0A, OCR0B, OCR0A, TCNT0];

/// What findings call TOSC1.
const BY_TOSC1: &str = "TOSC1";

/// Timer/Counter2's oscillator on the chip.
#[derive(Clone, Copy, Debug)]
pub struct Oscillator {
    /// TOSC1, TOSC2 and the chip's ground.
    pub nets: oscillator::Pins,
    /// What reads TOSC1, for a clock with EXCLK.
    pub tosc1: InputId,
    /// The driver of the net that detaches TOSC1 and TOSC2 from their port for
    /// a crystal, and that of the one that detaches TOSC1 for a clock.
    pub crystal: DriverId,
    pub external: DriverId,
    /// The net that is high while a source of the chip's clock has TOSC1, on a
    /// chip where that is XTAL1.
    pub clocked: Option<NetId>,
    /// Whether a crystal's count is inaccurate, DS80000855C section 2.2.1.
    pub inaccurate: bool,
}

/// What a timer has for asynchronous operation.
#[derive(Clone, Copy, Debug)]
pub enum OscillatorPins {
    /// Nothing: Timer/Counter0, or a timer on its own.
    Absent,
    /// TOSC1 and TOSC2 are XTAL1 and XTAL2, which the chip's clock uses.
    Clock,
    Free(Oscillator),
}

/// A write that waits for TOSC1.
#[derive(Clone, Copy, Debug)]
struct Pending {
    value: u8,
    /// The edge that sees the rising edge of TOSC1 that latches it, and the
    /// time of that edge.
    at: u64,
    time: Time,
}

/// The registers the model implements, and ASSR for a timer that has it.
pub const REGISTERS: [ModelledRegister; 8] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR0], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR0A], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR0B], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT0], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR0B], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK0], reset: Some(0) },
    ModelledRegister { name: "ASSR", bytes: &[ASSR], reset: Some(0) },
];

/// The registers of a timer with one compare unit and ASSR.
const ONE_UNIT_REGISTERS: [ModelledRegister; 7] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR0], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR0A], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}B", bytes: &[TCCR0B], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT0], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK0], reset: Some(0) },
    ModelledRegister { name: "ASSR", bytes: &[ASSR], reset: Some(0) },
];

/// The registers of a timer without PWM. Its TCCR0A has the clock where
/// TCCRnB of the others does, and the model takes it for that.
const COMPARE_ONLY_REGISTERS: [ModelledRegister; 6] = [
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR0], reset: Some(0) },
    ModelledRegister { name: "TCCR{n}A", bytes: &[TCCR0B], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT0], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR0A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR0B], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK0], reset: Some(0) },
];

/// Which of the 8-bit timers one is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Timer/Counter0, with PWM.
    Pwm,
    /// Timer/Counter2, with PWM, ASSR and a prescaler of its own.
    Asynchronous,
    /// Timer/Counter0 of the ATtiny87 and 167: [`Kind::Asynchronous`] with one
    /// compare unit.
    AsynchronousOneUnit,
    /// Timer/Counter0 of the ATtiny48 and 88, without compare outputs or PWM.
    CompareOnly,
}

impl Kind {
    /// The registers of such a timer.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Pwm => &REGISTERS[..7],
            Kind::Asynchronous => &REGISTERS,
            Kind::AsynchronousOneUnit => &ONE_UNIT_REGISTERS,
            Kind::CompareOnly => &COMPARE_ONLY_REGISTERS,
        }
    }

    /// Whether it has ASSR and a prescaler of its own.
    pub fn is_asynchronous(self) -> bool {
        matches!(self, Kind::Asynchronous | Kind::AsynchronousOneUnit)
    }

    /// How many compare units it has.
    pub fn units(self) -> usize {
        if self == Kind::AsynchronousOneUnit { 1 } else { 2 }
    }

    /// The bits that TCCRnA has.
    fn tccra(self) -> u8 {
        if self == Kind::AsynchronousOneUnit { 0b1100_0011 } else { 0b1111_0011 }
    }

    /// The bits of TCCRnB that read back.
    fn tccrb(self) -> u8 {
        if self == Kind::AsynchronousOneUnit { CS } else { WGM2 | CS }
    }

    /// The registers that a switch of AS2 may corrupt, by their busy flags'
    /// bits.
    fn corruptible(self) -> u8 {
        let all = (1 << BUSY.len()) - 1;
        if self == Kind::AsynchronousOneUnit { all & !(1 << 2) } else { all }
    }
}

/// The interrupt vector numbers of the timer on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    /// On a timer with two compare units.
    pub compb: Option<u32>,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors of Timer/Counter0 on the ATmega328P, DS40002061B table
    /// 12-6, counted from 0.
    #[cfg(test)]
    pub fn as_on_the_atmega328p() -> Self {
        Vectors { compa: 14, compb: Some(15), ovf: 16 }
    }

    /// Each flag's bit in TIFRn with its vector.
    fn by_flag(self) -> impl Iterator<Item = (u8, u32)> {
        let Vectors { compa, compb, ovf } = self;
        [(TOV, ovf), (OCFA, compa)].into_iter().chain(compb.map(|compb| (OCFB, compb)))
    }
}

#[derive(Clone, Debug)]
pub struct Timer8 {
    /// The counter, its clock, flags and outputs.
    base: Timer,
    /// WGMn2 and CSn2:0, the bits of TCCRnB that read back, or CTC0 and CS02:0.
    tccrb: u8,
    /// TSM and PSR, while TSM keeps it, where TCCRnB has them.
    sync: u8,
    /// The other timers of the prescaler that TCCRnB's PSR resets, each by the
    /// address of one of its registers, where it has the bit.
    sharing: Option<Vec<u16>>,
    kind: Kind,
    layout: Layout,
    vectors: Vectors,
    /// What Timer/Counter2 has for its oscillator.
    oscillator: OscillatorPins,
    /// EXCLK and AS2.
    assr: u8,
    /// The writes that wait for TOSC1, by their busy flag's bit in ASSR.
    pending: [Option<Pending>; 5],
    /// The registers that a switch of AS2 may have corrupted and that have not
    /// been written since, by their busy flag's bit.
    corrupt: u8,
    /// The flags that a switch of AS2 may have set and that have not been
    /// cleared since.
    unsure: u8,
    /// The clock on TOSC1 that the timer counts with EXCLK.
    external: Option<Square>,
    /// Whether PRTIM2 stops the timer's clock.
    reduced: bool,
    /// The sleep mode the chip is in.
    asleep: Option<sleep::Mode>,
    /// TCNT2 as the CPU read it as the chip went to sleep.
    slept_with: u16,
    /// When Timer/Counter2's interrupt last woke the chip from a mode in which
    /// it runs asynchronously.
    woke: Option<Time>,
    /// Whether the timer's own clock domain was last opened, where it has one.
    running: bool,
}

impl Timer8 {
    /// A timer placed where a device has it.
    ///
    /// Its registers and vectors are where `layout` and `vectors` put them.
    /// It reads its external clock from `tn`, where it has one, and drives its
    /// compare outputs through `outputs`.
    pub fn placed(
        layout: Layout,
        vectors: Vectors,
        kind: Kind,
        tn: Option<InputId>,
        outputs: [Option<DriverId>; 2],
    ) -> Self {
        let [a, b] = outputs;
        let asynchronous = kind.is_asynchronous();
        let clocks = if asynchronous { &TIMER2_CLOCKS } else { &SYNCHRONOUS_CLOCKS };
        let base = Timer::new(0xFF, clocks, kind.units(), false, tn, [a, b, None]);
        let base = if asynchronous { base.with_own_prescaler() } else { base };
        Timer8 {
            base,
            tccrb: 0,
            sync: 0,
            sharing: None,
            kind,
            layout,
            vectors,
            oscillator: OscillatorPins::Absent,
            assr: 0,
            pending: [None; 5],
            corrupt: 0,
            unsure: 0,
            external: None,
            reduced: false,
            asleep: None,
            slept_with: 0,
            woke: None,
            running: true,
        }
    }

    /// The timer with `oscillator` for its asynchronous operation.
    #[must_use]
    pub fn with_oscillator(mut self, oscillator: OscillatorPins) -> Self {
        self.oscillator = oscillator;
        self
    }

    /// Whether it is Timer/Counter2.
    fn is_asynchronous(&self) -> bool {
        self.kind.is_asynchronous()
    }

    /// Whether AS2 clocks the timer from TOSC1.
    fn counts_tosc1(&self) -> bool {
        self.assr & AS2 != 0
    }

    /// The bit of the busy flag in ASSR of the register at its model's address
    /// `reg`, if it has one.
    fn busy_bit(reg: u16) -> Option<usize> {
        BUSY.iter().position(|&busy| busy == reg)
    }

    /// Open or close the timer's own clock domain, where it has one, as it runs
    /// or stops: Timer/Counter2's, which PRTIM2 stops, and a sleep mode that
    /// stops clkI/O.
    fn gate(&mut self, cx: &mut BusCx) {
        let Some(domain) = cx.shared::<Shared>().timer2_clock.filter(|_| self.is_asynchronous())
        else {
            return;
        };
        let asleep = match self.asleep {
            Some(mode) if self.counts_tosc1() => !Self::runs_asynchronously_in(mode),
            mode => mode.is_some_and(sleep::Mode::stops_io),
        };
        let runs = !self.reduced && !asleep;
        if runs != self.running {
            self.running = runs;
            cx.gate(domain, runs);
        }
    }

    /// Whether the asynchronous timer runs in `mode`. DS40002211A section 20.8:
    /// "the 32.768kHz Oscillator for Timer/Counter2 is always running, except
    /// in Power-down and Standby modes".
    fn runs_asynchronously_in(mode: sleep::Mode) -> bool {
        !matches!(mode, sleep::Mode::PowerDown | sleep::Mode::Standby)
    }

    /// The asynchronous timer goes to sleep in `mode` at `cx.cycle`.
    ///
    /// DS40002211A section 20.8: in power-save and ADC noise reduction mode
    /// "the MCU will enter sleep mode before the changes are effective" of a
    /// write that waits, and "the device will never receive a compare match
    /// interrupt" if it is of OCR2x. That faults where an interrupt is enabled
    /// to wake the chip. TCNT2 then reads "as the previous value (before
    /// entering sleep) until the next rising TOSC1 edge" after the wake.
    ///
    /// Re-entering one of those modes less than a cycle of TOSC1 after the
    /// timer woke the chip from one, "the interrupt will not occur, and the
    /// device will fail to wake up" in DS40002211A, while in DS40002061B
    /// section 18.9 "the interrupt will immediately occur and the device wake
    /// up again". That faults. Extended standby is power-save with the main
    /// oscillator running, and is taken as one of them.
    ///
    /// In power-down and standby mode the oscillator stops, and "the contents
    /// of all Timer/Counter2 Registers must be considered lost after a
    /// wake-up". The timer stops, and its registers are as after a switch of
    /// AS2 (see [`Timer8::assr_write`]). What becomes of a write that waits, or
    /// of an enabled interrupt, the datasheet does not say: either faults.
    fn fall_asleep(&mut self, mode: sleep::Mode, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if mode == sleep::Mode::Idle {
            return Ok(());
        }
        if !Self::runs_asynchronously_in(mode) {
            if self.base.timsk != 0 || self.busy() != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "power-down or standby mode, which stop the Timer/Counter's oscillator, \
                           with its interrupts enabled or a write waiting for TOSC1 (ASSR ASn, \
                           TIMSKn)",
                });
            }
            self.base.clock_select(0, cx)?;
            self.tccrb &= !CS;
            self.corrupt = self.kind.corruptible();
            self.unsure = self.base.flags;
            return Ok(());
        }
        if self.base.timsk != 0 && self.busy() != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a sleep mode that the Timer/Counter is to wake the chip from while a write of \
                       it waits for TOSC1 (ASSR, TIMSKn)",
            });
        }
        if let Some(woke) = self.woke.take() {
            let rises = self.base.tosc.expect("the timer counts TOSC1").rises;
            let next = |n| rises.nth_after(woke, n).expect("a rise before the end of time");
            if cx.time() < woke + (next(2) - next(1)) {
                return Err(PeripheralFault::Undefined {
                    what: "a sleep mode less than a cycle of TOSC1 after the Timer/Counter woke the \
                           chip from one (ASSR ASn)",
                });
            }
        }
        self.slept_with = self.base.tcnt_read(cx.cycle);
        self.base.tosc_asleep = true;
        Ok(())
    }

    /// The asynchronous timer wakes with the chip at `cx.cycle`.
    ///
    /// After power-down and standby mode the oscillator starts again: a
    /// crystal from its start-up time, as when AS2 is set.
    fn wake(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(mode) = self.asleep.filter(|&mode| mode != sleep::Mode::Idle) else {
            return Ok(());
        };
        let OscillatorPins::Free(oscillator) = self.oscillator else {
            unreachable!("an asynchronous timer has its pins");
        };
        if !Self::runs_asynchronously_in(mode) {
            let clock = self.tosc1_clock(oscillator, self.assr & EXCLK != 0, cx)?;
            self.base.tosc = Some(Tosc { rises: clock.rises(), prescaler_from: cx.time() });
            return Ok(());
        }
        let woken = self.interrupts(cx.cycle + 1) != 0;
        self.woke = woken.then(|| cx.time());
        self.base.tosc_asleep = false;
        let rises = self.base.tosc.expect("the timer counts TOSC1").rises;
        let rise = rises.nth_after(cx.time(), 1).expect("a rise before the end of time");
        let until = crate::timer::edge_seeing(cx.clock, rise) + crate::timer::SYNCHRONISED_AFTER;
        self.base.freeze_tcnt(until, self.slept_with);
        Ok(())
    }

    /// TOSC1's net, while the timer counts a clock on it with EXCLK.
    fn external_net(&self) -> Option<NetId> {
        match self.oscillator {
            OscillatorPins::Free(oscillator) if self.external.is_some() => {
                Some(oscillator.nets.input)
            }
            _ => None,
        }
    }

    /// The busy flags that are set.
    fn busy(&self) -> u8 {
        let bits = self.pending.iter().enumerate().filter(|(_, pending)| pending.is_some());
        bits.fold(0, |busy, (bit, _)| busy | 1 << bit)
    }

    /// Catch up with every count at or before `cycle`.
    ///
    /// What the datasheet does not cover is a fault, as for the 16-bit
    /// timers: a PWM counter that is past TOP, as after a write to TCNTn,
    /// and wraps from MAX, and a dual-slope counter with TOP at 0.
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.follow_external(cx)?;
        while let Some((at, bit)) = self.latched_by(cycle) {
            self.base.count(at, cx.clock);
            let pending = self.pending[bit].take().expect("the write waits");
            self.compares_switch();
            self.apply(BUSY[bit], pending.value, Some(pending.time), cx)?;
            if let Some(fault) = self.base.undefined.take() {
                return Err(fault);
            }
        }
        self.base.tn_detect(cycle, cx);
        self.base.count(cycle, cx.clock);
        self.base.outputs_drive(cx);
        self.base.triggers_drive(cx);
        self.base.undefined.take().map_or(Ok(()), Err)
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        self.base.interrupts(cycle, self.vectors.by_flag())
    }

    /// The next cycle after `cycle` at which [`Timer8::interrupts`] or an
    /// output can change without a register access, or at which Tn has a
    /// change still to reach the counter. The timer must have caught up to
    /// `cycle`.
    fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let latches = self.pending.iter().flatten().map(|pending| pending.at);
        self.base.wakes(cycle, cx).into_iter().chain(latches.filter(|&at| at > cycle)).min()
    }

    /// The first write that waits for TOSC1 and is latched at or before
    /// `cycle`, by the edge that latches it and its busy flag's bit.
    fn latched_by(&self, cycle: u64) -> Option<(u64, usize)> {
        let pending = self.pending.iter().enumerate();
        let latched = pending.filter_map(|(bit, pending)| Some((pending.as_ref()?.at, bit)));
        latched.filter(|&(at, _)| at <= cycle).min()
    }

    /// Switch the compare function of each unit off while a write of its
    /// OCR2x or of TCNT2 waits for TOSC1, and on again after.
    ///
    /// DS40002211A section 20.8 and DS40002061B section 18.9: "the Output
    /// Compare function is disabled during writing to OCR2x or TCNT2". Which
    /// units a write of TCNT2 disables they do not say. The model has it
    /// disable both.
    fn compares_switch(&mut self) {
        let waits = |reg| Self::busy_bit(reg).is_some_and(|bit| self.pending[bit].is_some());
        let tcnt = if waits(TCNT0) { 0b11 } else { 0 };
        let a = u8::from(waits(OCR0A));
        let b = u8::from(waits(OCR0B)) << 1;
        self.base.counter.compares_off = tcnt | a | b;
    }

    /// Fault if the clock on TOSC1 that the timer counts with EXCLK has
    /// changed or gone.
    fn follow_external(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (Some(clock), OscillatorPins::Free(oscillator)) = (self.external, self.oscillator)
        else {
            return Ok(());
        };
        if external_clock(cx.nets, oscillator.tosc1).map(|found| found.clock) != Some(clock) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the clock on TOSC1 while the Timer/Counter counts it (ASSR EXCLK)",
            });
        }
        Ok(())
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().find(|&(_, v)| v == vector) {
            self.base.tifr &= !bit;
        }
    }

    /// Read the register at `addr` during `cx.cycle`.
    ///
    /// DS40002211A section 20.10.6: with AS2 set, the CPU reads TCNT2 "the
    /// actual timer value", which it sees 3 cycles late, and OCR2x and TCCR2x
    /// from their temporary registers, which hold what was last written.
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        let reg = self.layout.model(addr);
        if Self::busy_bit(reg).is_some_and(|bit| self.corrupt & 1 << bit != 0) {
            return Err(PeripheralFault::Undefined {
                what: "a read of a register of the Timer/Counter that a switch of ASn may have \
                       corrupted, before it is written (ASSR)",
            });
        }
        if reg == TIFR0 && self.unsure != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a read of TIFRn after a switch of ASn, before its flags are cleared (ASSR)",
            });
        }
        let waiting = Self::busy_bit(reg).and_then(|bit| self.pending[bit]);
        Ok(match reg {
            _ if reg != TCNT0 && waiting.is_some() => waiting.expect("it waits").value,
            TIFR0 => {
                self.base.stopped_check(self.base.tifr == 0, cx)?;
                self.layout.flags_read(self.base.tifr_read(cx.cycle))
            }
            TCCR0A => self.base.tccra,
            // FOCnA and FOCnB always read as 0 (section 15.9.2).
            TCCR0B => self.sync | self.tccrb,
            TCNT0 => self.base.tcnt_read(cx.cycle) as u8,
            // In a PWM mode the CPU reads OCRnx's buffer (section 15.5.2).
            OCR0A => self.base.ocr(0) as u8,
            OCR0B => self.base.ocr(1) as u8,
            TIMSK0 => {
                self.base.stopped_check(self.base.timsk == 0, cx)?;
                self.layout.flags_read(self.base.timsk)
            }
            ASSR => self.assr | self.busy(),
            _ => unreachable!("not an 8-bit timer register: {addr:#x}"),
        })
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cx.cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNTn wins over it.
    ///
    /// DS40002211A section 20.8: with AS2 set, a write of TCNT2, OCR2x or
    /// TCCR2x goes to a temporary register, "latched after two positive edges
    /// on TOSC1", until which its busy flag in ASSR is set. It takes effect at
    /// the edge of the CPU's clock that sees the second, and FOC2x then. A
    /// write while the flag is set "might get corrupted and cause an
    /// unintentional interrupt to occur" (section 20.10.6), which faults.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        let reg = self.layout.model(addr);
        let bit = Self::busy_bit(reg);
        if let Some(bit) = bit {
            self.corrupt &= !(1 << bit);
        }
        match (reg, bit) {
            (ASSR, _) => self.assr_write(value, cx)?,
            (_, Some(bit)) if self.counts_tosc1() => {
                if self.pending[bit].is_some() {
                    return Err(PeripheralFault::Undefined {
                        what: "a write of a register of the Timer/Counter while its update busy flag \
                               is set (ASSR)",
                    });
                }
                let rises = self.base.tosc.expect("the timer counts TOSC1").rises;
                let time = rises.nth_after(cx.time(), 2).expect("an edge before the end of time");
                let at = crate::timer::edge_seeing(cx.clock, time);
                self.pending[bit] = Some(Pending { value, at, time });
                self.compares_switch();
            }
            _ => self.apply(reg, value, None, cx)?,
        }
        self.base.outputs_drive(cx);
        self.base.triggers_drive(cx);
        Ok(())
    }

    /// Write the register at its model's address `reg` now, or as TOSC1's edge
    /// at `latched` latches it.
    fn apply(
        &mut self,
        reg: u16,
        value: u8,
        latched: Option<Time>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match reg {
            // Flags are cleared by writing 1 to them (section 15.9.7).
            TIFR0 => {
                let value = self.layout.flags_written(value);
                self.base.stopped_check(value & self.base.tifr == 0, cx)?;
                self.base.tifr &= !(value & self.base.flags);
                self.unsure &= !value;
            }
            TIMSK0 => {
                let value = self.layout.flags_written(value);
                self.base.stopped_check(value & self.base.flags == self.base.timsk, cx)?;
                if value & self.unsure != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "enabling an interrupt of the Timer/Counter after a switch of ASn, \
                               before its flag is cleared (ASSR, TIMSKn)",
                    });
                }
                self.base.timsk = value & self.base.flags;
            }
            // The reserved bits read as 0.
            TCCR0A => {
                let tccra = value & self.kind.tccra();
                let mode = Self::mode(tccra, self.tccrb)?;
                self.base.mode_set(mode, tccra);
            }
            TCCR0B => {
                // Bits 5 and 4 are reserved and read as 0. FOCnA and FOCnB,
                // in bits 7 and 6, are strobes that act in the new mode.
                let tccrb = value & self.kind.tccrb();
                if tccrb & CS != 0 && self.corrupt != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "starting the Timer/Counter after a switch of ASn before TCNTn, OCRnx \
                               and TCCRnx are written (ASSR)",
                    });
                }
                let mode = match self.kind {
                    Kind::CompareOnly => Mode::of_8_bits(if tccrb & CTC != 0 { 2 } else { 0 })?,
                    _ => Self::mode(self.base.tccra, tccrb)?,
                };
                let starts = self.base.cs & CS == 0 && tccrb & CS != 0;
                let reset = self.sync_write(value, cx)?;
                self.base.clock_select(tccrb & CS, cx)?;
                if let Some(signal) = reset {
                    self.prescaler_signal(signal, cx)?;
                }
                if let Some(time) = latched.filter(|_| starts) {
                    self.base.tosc_prescaler_start(time);
                }
                self.base.mode_set(mode, self.base.tccra);
                self.tccrb = tccrb;
                // A timer without outputs has no strobes either.
                if self.kind != Kind::CompareOnly {
                    self.base.force(value.reverse_bits() & ((1 << self.kind.units()) - 1));
                }
            }
            TCNT0 => self.base.tcnt_write(u16::from(value)),
            OCR0A => self.base.ocr_write(0, u16::from(value)),
            OCR0B => self.base.ocr_write(1, u16::from(value)),
            _ => unreachable!("not an 8-bit timer register: {reg:#x}"),
        }
        Ok(())
    }

    /// Write TSM and PSR, where TCCRnB has them, and return what to tell the
    /// timers once the clock is selected.
    ///
    /// Doc8263B section 13.3.1: PSR "is normally cleared immediately by
    /// hardware, except if the TSM bit is set". With both set the prescaler is
    /// held in reset, which halts the timers.
    fn sync_write(&mut self, value: u8, cx: &mut BusCx) -> Result<Option<Signal>, PeripheralFault> {
        if self.sharing.is_none() {
            return Ok(None);
        }
        let was_held = self.sync & PSR != 0;
        let is_held = value & (TSM | PSR) == TSM | PSR;
        self.sync = value & TSM | if is_held { PSR } else { 0 };
        if was_held && !is_held {
            self.prescaler_signal(RESET_PRESCALER, cx)?;
        }
        Ok(match (is_held, was_held) {
            (true, false) => Some(HOLD_PRESCALER),
            (false, false) if value & PSR != 0 => Some(RESET_PRESCALER),
            _ => None,
        })
    }

    /// Give this timer and those that share its prescaler `signal`.
    fn prescaler_signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for &timer in self.sharing.iter().flatten() {
            cx.peripheral_signal(u32::from(timer), signal);
        }
        self.base.signal(signal, cx)
    }

    /// Write ASSR: EXCLK and AS2 select TOSC1 (section 20.10.6). The rest read
    /// only.
    ///
    /// Section 20.8: switching AS2 may corrupt TCNT2, OCR2x and TCCR2x, so
    /// reading one of them before it is written faults, and so does starting
    /// the timer before all are. The timer stands until then. It may set the
    /// interrupt flags too: reading TIFR2 or enabling an interrupt faults until
    /// they are cleared. The safe procedure there has the interrupts disabled
    /// first, so a switch with one enabled faults, and so does one while a
    /// write waits for TOSC1. EXCLK "should be done before asynchronous
    /// operation is selected": a change of it with AS2 set, or in the write
    /// that sets AS2, faults.
    fn assr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let assr = value & (EXCLK | AS2);
        let oscillator = match self.oscillator {
            _ if assr == 0 && self.assr == 0 => return Ok(()),
            OscillatorPins::Free(oscillator)
                if oscillator.clocked.is_none_or(|net| cx.nets.level(net) != Level::High) =>
            {
                oscillator
            }
            OscillatorPins::Absent => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the Timer/Counter's asynchronous operation from TOSC1 without its pins \
                           (EXCLK, ASn)",
                });
            }
            // DS40002167A section 10.11.5: "After setting AS0, if the switching
            // is available, AS0 remains to 1, else it is forced to 0."
            _ if self.kind == Kind::AsynchronousOneUnit => {
                self.assr = assr & EXCLK;
                return Ok(());
            }
            OscillatorPins::Free(_) | OscillatorPins::Clock => {
                return Err(PeripheralFault::Undefined {
                    what: "the Timer/Counter's asynchronous operation on a chip that runs from \
                           XTAL1 and XTAL2, which are TOSC1 and TOSC2 (ASSR, CKSEL)",
                });
            }
        };
        let changed = assr ^ self.assr;
        if changed & EXCLK != 0 && (assr | self.assr) & AS2 != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of EXCLK with ASn set, or as it is set (ASSR)",
            });
        }
        if changed & AS2 != 0 {
            if self.base.timsk != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "a switch of the Timer/Counter's clock with its interrupts enabled \
                           (ASSR ASn, TIMSKn)",
                });
            }
            if self.busy() != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "a switch of the Timer/Counter's clock while a write waits for TOSC1 \
                           (ASSR ASn)",
                });
            }
            self.base.clock_select(0, cx)?;
            self.tccrb &= !CS;
            self.external = None;
            self.base.tosc = None;
            if assr & AS2 != 0 {
                let clock = self.tosc1_clock(oscillator, assr & EXCLK != 0, cx)?;
                self.base.tosc = Some(Tosc { rises: clock.rises(), prescaler_from: cx.time() });
            }
            self.corrupt = self.kind.corruptible();
            self.unsure = self.base.flags;
        }
        self.assr = assr;
        let detached = |exclk: bool| assr & AS2 != 0 && (assr & EXCLK != 0) == exclk;
        let level = |on: bool| if on { Drive::High } else { Drive::Low };
        cx.drive(oscillator.crystal, level(detached(false)));
        cx.drive(oscillator.external, level(detached(true)));
        Ok(())
    }

    /// The clock that AS2 selects: a clock on TOSC1 with EXCLK, and the
    /// oscillator of the crystal between TOSC1 and TOSC2 otherwise.
    ///
    /// The crystal oscillates from its start-up time on, where it gives one,
    /// and at once otherwise, as the chip's own crystal oscillator does.
    /// Sections 10.11 and 20.8 have "a 32.768kHz watch crystal or a external
    /// clock source", and "the CPU main clock frequency must be more than four
    /// times the Oscillator frequency": a clock that is not faults.
    // TODO: measure on hardware how long a watch crystal takes to start.
    fn tosc1_clock(
        &mut self,
        oscillator: Oscillator,
        exclk: bool,
        cx: &mut BusCx,
    ) -> Result<Square, PeripheralFault> {
        let clock = if exclk {
            let Some(found) = external_clock(cx.nets, oscillator.tosc1) else {
                return Err(PeripheralFault::Undefined {
                    what: "the Timer/Counter's asynchronous operation without a clock on TOSC1 \
                           (ASSR EXCLK)",
                });
            };
            if let Some(finding) = found.levels_check(oscillator.nets.input, cx.time(), BY_TOSC1) {
                cx.report(finding);
            }
            self.external = Some(found.clock);
            found.clock
        } else {
            let circuit = match crystal_circuit(cx.nets, oscillator.nets) {
                Ok(Some(circuit)) => circuit,
                Ok(None) => {
                    return Err(PeripheralFault::Undefined {
                        what: "the Timer/Counter's asynchronous operation without a crystal between \
                               TOSC1 and TOSC2 (ASSR ASn)",
                    });
                }
                Err(_) => {
                    return Err(PeripheralFault::Undefined {
                        what: "the Timer/Counter's asynchronous operation with TOSC1 and TOSC2 in a \
                               circuit that is not a crystal oscillator's (ASSR ASn)",
                    });
                }
            };
            if oscillator.inaccurate {
                let (kind, time) = (FindingKind::Erratum, cx.time());
                let by = "the Timer/Counter's crystal oscillator, which is inaccurate in this \
                          silicon revision (ASSR ASn)";
                let net = Some(oscillator.nets.input);
                cx.report(Finding { kind, net, time, by, component: () });
            }
            let start_up = circuit.crystal.start_up.unwrap_or(Time::ZERO);
            Square::new(circuit.crystal.frequency, cx.time() + start_up)
        };
        let fast_enough = clock.hz().is_some_and(|hz| cx.clock.nominal_hz() > 4 * hz);
        if !fast_enough {
            return Err(PeripheralFault::Undefined {
                what: "the Timer/Counter's oscillator with the CPU's clock not above four times its \
                       frequency (ASSR ASn)",
            });
        }
        Ok(clock)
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
        debug_assert_eq!(self.layout.model(addr), TIFR0, "SBI and CBI reach TIFRn only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }

    /// The waveform generation mode WGMn2:0 selects, from TCCRnA and TCCRnB
    /// (table 15-8), with the COMnx bits TCCRnA has for it.
    ///
    /// Tables 15-6 and 15-7: COMnB = 1 is reserved in the PWM modes.
    fn mode(tccra: u8, tccrb: u8) -> Result<Mode, PeripheralFault> {
        let mode = Mode::of_8_bits(tccra & 0b11 | (tccrb & WGM2) >> 1)?;
        if mode.pwm() && tccra & COMB == 1 << 4 {
            return Err(PeripheralFault::Undefined {
                what: "the reserved COMnB = 1 of an 8-bit timer in a PWM mode",
            });
        }
        Ok(mode)
    }
}

/// What an 8-bit timer is wired to, besides the pins of its oscillator.
pub struct Wires {
    /// The input of Tn, where the chip has it.
    pub tn: Option<InputId>,
    /// The drivers of the compare outputs.
    pub outputs: [Option<DriverId>; 2],
    /// The flags that trigger the ADC, with their nets.
    pub triggers: Vec<(u8, Trigger)>,
    /// What the compare matches A clock, which is the USI.
    pub matches: Option<Trigger>,
    /// The other timers of the prescaler that TCCRnB's PSR resets, each by the
    /// address of one of its registers, where it has the bit.
    pub sharing: Option<Vec<u16>>,
}

/// An 8-bit timer placed where a device has it, as [`Timer8::placed`] says,
/// on `wires`, with `oscillator` for its asynchronous operation.
pub fn placed(
    layout: Layout,
    vectors: Vectors,
    kind: Kind,
    wires: Wires,
    oscillator: OscillatorPins,
) -> Async<Timer8> {
    let Wires { tn, outputs, triggers, matches, sharing } = wires;
    let mut timer = Timer8::placed(layout, vectors, kind, tn, outputs);
    timer.base = timer.base.with_triggers(triggers).with_matches(matches);
    timer.sharing = sharing;
    Async::new(timer.with_oscillator(oscillator), behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count
/// that changes a connected output, after a write or a handler entry, which
/// can move those cycles, and while the counter counts Tn's edges, when Tn
/// changes. A clock on Tn does so when it starts, ends or becomes another, and
/// its counts come at other cycles once the CPU's clock changes. So does one on
/// TOSC1 that the timer counts with EXCLK.
///
/// The work itself is in [`Timer8::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer8>) {
    loop {
        let (wake, tn, selects) = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.base.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            timer.base.matches_drive(bus);
            let selects: Vec<NetId> =
                timer.base.trigger_selects().chain(timer.base.matches_selected()).collect();
            let tn = timer.base.tn_net(bus).or_else(|| timer.external_net());
            (timer.next_wake(cycle, bus), tn, selects)
        });
        let waits = iter::once(cx.written())
            .chain(selects.into_iter().map(|net| cx.changed(net)))
            .chain(wake.map(|cycle| cx.until(cycle)))
            .chain(tn.into_iter().flat_map(|net| [cx.wave_changed(net), cx.clock_changed()]));
        first(waits).await;
    }
}

impl MemoryMapped for Timer8 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer8::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer8::write(self, addr as u16, value as u8, cx)
    }

    fn bit_write(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Timer8::bit_write(self, addr as u16, bit, value, cx)
    }
}

impl Registers for Timer8 {
    fn interrupts(&self, cycle: u64) -> u64 {
        Timer8::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.base.synced), cx) {
            cx.fault(fault);
        }
        let before = self.base.tifr;
        Timer8::acknowledge(self, vector);
        self.base.triggers_drive(cx);
        self.base.tifr != before
    }

    /// DS40002061B section 10.6: Timer/Counter2 keeps running in power-save
    /// mode, and "even if the synchronous clock is running in Power-save, this
    /// clock is only available for Timer/Counter2".
    ///
    /// Timer/Counter2 stops its clock domain itself in a sleep mode that stops
    /// clkI/O, as the others' stops with clkI/O, unless it runs asynchronously
    /// in it.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        let entered = mode.and_then(sleep::Mode::of);
        if self.counts_tosc1() {
            match entered {
                Some(mode) => self.fall_asleep(mode, cx)?,
                None => self.wake(cx)?,
            }
        } else if self.is_asynchronous()
            && self.base.cs != 0
            && entered.is_some_and(sleep::Mode::runs_timer2)
        {
            return Err(PeripheralFault::Unmodelled {
                what: "the Timer/Counter running synchronously in power-save or extended standby \
                       mode",
            });
        }
        self.asleep = entered;
        self.gate(cx);
        self.base.sleep(mode, cx);
        Ok(false)
    }

    /// The registers as after a reset, which clears AS2 (DS40002211A section
    /// 20.10.6) and starts the timer's clock again.
    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        let base = self.base.after_reset(&initial.base, cx);
        let running = self.running;
        *self = Timer8 { base, running, ..initial.clone() };
        if let OscillatorPins::Free(oscillator) = self.oscillator {
            cx.drive(oscillator.crystal, Drive::Low);
            cx.drive(oscillator.external, Drive::Low);
        }
        self.gate(cx);
    }

    /// PRR's signals stop and start Timer/Counter2's clock, as the chip's
    /// gates stop and start the others'. DS40002211A section 11.10.2: PRTIM2
    /// "shuts down the Timer/Counter2 module in synchronous mode (AS2 is 0)".
    /// What it does with AS2 set the datasheet does not say, so that faults.
    ///
    /// GTCCR's PSRASY with AS2 set waits for TOSC1: "the bit will remain one
    /// until the prescaler has been reset" (section 21.4.1). When that is the
    /// datasheet does not say, so that faults, and TSM's hold too.
    // TODO: measure on hardware when PSRASY resets an asynchronous prescaler.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle.max(self.base.synced), cx)?;
        let async_only = self.is_asynchronous() && self.counts_tosc1();
        if async_only && [power::STOP, power::START].contains(&signal) {
            return Err(PeripheralFault::Undefined {
                what: "PRTIMn with the Timer/Counter asynchronous (PRR, ASSR ASn)",
            });
        }
        if async_only && [HOLD_PRESCALER, RESET_PRESCALER].contains(&signal) {
            return Err(PeripheralFault::Unmodelled {
                what: "a prescaler reset or TSM with the Timer/Counter asynchronous, whose prescaler they \
                       reset after edges of TOSC1 (GTCCR, ASSR ASn)",
            });
        }
        if self.is_asynchronous() && [power::STOP, power::START].contains(&signal) {
            self.reduced = signal == power::STOP;
            self.gate(cx);
        }
        self.base.signal(signal, cx)
    }
}

#[cfg(test)]
mod tests;
