//! The 10-bit high speed Timer/Counter4 of the ATmega16U4 and ATmega32U4,
//! Atmel-7766J chapter 15.
//!
//! As the 16-bit timers (`timer16.rs`), the timer is not stepped every
//! cycle. It records the cycle up to which it has counted, catches up when
//! a register is accessed, and can say at which cycle it will next raise
//! an interrupt flag. Its `async` function waits for that cycle.
//!
//! Modelled: normal mode, counting from BOTTOM to TOP in OCR4C, through
//! the timer's own prescaler from the system clock CK or from the PLL's
//! PCK. The 10-bit registers through TC4H, the compare matches of units A,
//! B and D, and the overflow and compare interrupt flags.
//!
//! Not modelled, and a fault when selected: the PWM modes (PWM4x), the
//! compare outputs (COM4x), the fault protection unit (TCCR4D), and the
//! register update lock and enhanced mode (TCCR4E).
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

use super::{Fault, Shared};
use crate::layout::Layout;
use crate::layout::ModelledRegister;
use crate::pll::TimerClock;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::{Clock, first};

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

// Bits of TCCR4A, section 15.12.1.
const TCCR4A_COM: u8 = 0b1111 << 4;
const TCCR4A_FOC: u8 = 0b11 << 2;
const TCCR4A_PWM: u8 = 0b11;

// Bits of TCCR4B, section 15.12.2.
const TCCR4B_PSR: u8 = 1 << 6;
const TCCR4B_CS: u8 = 0b1111;

// Bits of TCCR4C, section 15.12.3: the shadows of COM4A and COM4B, then
// COM4D, FOC4D and PWM4D.
const TCCR4C_COM: u8 = 0b11_1111 << 2;
const TCCR4C_FOC: u8 = 1 << 1;
const TCCR4C_PWM: u8 = 1;

// Bits of TCCR4D, section 15.12.4: those of the fault protection unit, its
// flag FPF4, and WGM41:40.
const TCCR4D_FAULT_PROTECTION: u8 = 0b1111_1000;
const TCCR4D_FPF: u8 = 1 << 2;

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

/// The interrupt vector numbers of the timer on a device. The fault
/// protection interrupt has none here, as the unit is not modelled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub compd: u32,
    pub ovf: u32,
}

impl Vectors {
    /// The vectors on the ATmega32U4, table 9-1, counted from 0.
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

/// What a count does besides raising flags, in the bit above them: the
/// counter, past TOP, wrapped from MAX to 0.
const WRAPPED: u16 = 1 << 8;

/// The counter itself, separate from the bookkeeping, so that the same code
/// advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    /// TCNT4, of 10 bits.
    tcnt: u16,
    /// OCR4A to OCR4D, of 10 bits. OCR4C is TOP.
    ocr: [u16; 4],
    /// TCNT4 was written, or the timer reset, so the next count ignores
    /// compare matches, as the 16-bit timers' do.
    block_compare: bool,
}

impl Counter {
    /// Count once in normal mode and return what the count does: the flags
    /// it raises, and [`WRAPPED`].
    ///
    /// Section 15.8.1: "the counter counts from BOTTOM to TOP (defined as
    /// OCR4C) then restarts from BOTTOM". A counter past TOP counts on to
    /// MAX, as the 10-bit counter it is, and wraps to 0.
    fn tick(&mut self) -> u16 {
        let value = self.tcnt;
        let compare = !std::mem::take(&mut self.block_compare);
        let mut events = 0;
        if compare {
            for (x, flag) in FLAGGED {
                if value == self.ocr[x] {
                    events |= u16::from(flag);
                }
            }
        }
        if compare && value == self.ocr[C] {
            self.tcnt = 0;
            events |= u16::from(TOV);
        } else if value == MAX {
            self.tcnt = 0;
            events |= WRAPPED;
        } else {
            self.tcnt = value + 1;
        }
        events
    }

    /// Counts until the counter holds a value at which the following count
    /// does something other than add one.
    fn quiet(&self) -> u64 {
        let value = self.tcnt;
        if self.block_compare {
            return 0;
        }
        let above = self.ocr.iter().filter(|&&target| target >= value).map(|&t| t - value);
        u64::from(above.fold(MAX - value, u16::min))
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
                self.tcnt += skip as u16;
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
    clock: TimerClock,
    /// The edge of that clock from which the prescaler counts, where PSR4
    /// or a change of clock last reset it.
    prescaled_from: u64,
    /// What the counter did that the datasheet does not cover, for the next
    /// catch-up to fault with.
    undefined: Option<Fault>,
    layout: Layout,
    vectors: Vectors,
}

impl Timer10 {
    /// The timer as after reset, with its registers and vectors where a
    /// device has them.
    pub fn placed(layout: Layout, vectors: Vectors) -> Self {
        let counter = Counter { tcnt: 0, ocr: [0, 0, OCR4C_RESET, 0], block_compare: true };
        Timer10 {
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
            clock: TimerClock::System,
            prescaled_from: 0,
            undefined: None,
            layout,
            vectors,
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

    /// The edges of the timer's clock up to and including the CPU's edge
    /// `cycle`: the CPU's own on CK, PCK's since it started on PCK.
    fn edges_by(&self, cycle: u64, clock: &Clock) -> u64 {
        match self.clock {
            TimerClock::System => cycle,
            TimerClock::Pll(Some(pck)) => pck.edges_by(clock.time_of_edge(cycle)),
            TimerClock::Pll(None) => 0,
        }
    }

    /// The CPU's edge at or after edge `edge` of the timer's clock.
    fn cycle_of(timer_clock: TimerClock, edge: u64, clock: &Clock) -> u64 {
        match timer_clock {
            TimerClock::System => edge,
            TimerClock::Pll(Some(pck)) => clock.edge_at_or_after(pck.time_of(edge)),
            TimerClock::Pll(None) => unreachable!("PCK has no edges while the PLL is disabled"),
        }
    }

    /// Catch up with every count at or before `cycle`. The counts fall on
    /// the edges of the timer's clock a whole number of divisions after the
    /// prescaler's reset.
    fn count(&mut self, cycle: u64, clock: &Clock) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        let ticking = self.clock != TimerClock::Pll(None);
        if let Some(division) = self.division().filter(|_| ticking) {
            let from = self.prescaled_from;
            let first = (self.edges_by(self.synced, clock) - from) / division;
            let ticks = (self.edges_by(cycle, clock) - from) / division - first;
            let (tifr, raised_at) = (&mut self.tifr, &mut self.raised_at);
            let undefined = &mut self.undefined;
            let timer_clock = self.clock;
            self.counter.advance(ticks, |events, n| {
                let raised = events as u8;
                let edge = from + (first + n) * division;
                for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                    if raised & !*tifr & (1 << bit) != 0 {
                        *raised_at = Self::cycle_of(timer_clock, edge, clock);
                    }
                }
                *tifr |= raised;
                if events & WRAPPED != 0 {
                    undefined.get_or_insert(Fault::Undefined {
                        what: "Timer/Counter4's counter wrapping from MAX past TOP (OCR4C)",
                    });
                }
                true
            });
        }
        self.synced = cycle;
    }

    /// Catch up with every count at or before `cycle`, then take up the
    /// clock the PLL's PLLTM selects.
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
    pub fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), Fault> {
        self.count(cycle, cx.clock);
        let timer_clock = cx.shared::<Shared>().timer_clock;
        if timer_clock != self.clock {
            if self.division().is_some() {
                self.undefined.get_or_insert(Fault::Unmodelled {
                    what: "changing Timer/Counter4's clock while it counts (PLLFRQ PLLTM)",
                });
            }
            self.clock = timer_clock;
            self.prescaled_from = self.edges_by(cycle, cx.clock);
        }
        if self.division().is_some() {
            self.check_clock(cycle, cx.clock);
        }
        self.undefined.take().map_or(Ok(()), Err)
    }

    /// Fault where the timer counts on a PCK the datasheet does not cover:
    /// one that does not run, one from a PLL that has not locked, and one
    /// too slow for the system clock.
    fn check_clock(&mut self, cycle: u64, clock: &Clock) {
        let TimerClock::Pll(pck) = self.clock else { return };
        let what = match pck {
            None => "Timer/Counter4 counting on the PLL while it is disabled (PLLCSR PLLE)",
            // Section 15.3.1: firmware polls PLOCK before it selects PCK.
            Some(pck) if clock.time_of_edge(cycle) < pck.from => {
                "Timer/Counter4 counting on the PLL before it locks (PLLCSR PLOCK)"
            }
            // Section 15.2.4: "The system clock frequency must be lower
            // than half of the PCK frequency ... If the frequency of the
            // system clock is too high, it is a risk that data or control
            // values are lost."
            Some(pck) if !pck.outruns(clock.hz()) => {
                "Timer/Counter4 on a PCK not faster than twice the system clock (PLLFRQ PLLTM)"
            }
            Some(_) => return,
        };
        self.undefined.get_or_insert(Fault::Undefined { what });
    }

    /// The cycle at which a count next raises one of the `wanted` flags or
    /// wraps, assuming no register is written before then.
    fn next_raise(&self, wanted: u16, clock: &Clock) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 || self.clock == TimerClock::Pll(None) {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        let from = self.prescaled_from;
        let first = (self.edges_by(self.synced, clock) - from) / division;
        // Any event that can happen at all happens within two trips around
        // the counter.
        counter.advance(2 << 10, |events, n| {
            if events & wanted != 0 {
                found = Some(from + (first + n) * division);
            }
            found.is_none()
        });
        found.map(|edge| Self::cycle_of(self.clock, edge, clock))
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. A flag raised at one clock edge is seen
    /// by the interrupt logic from the next edge on, as the other timers'.
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let pending = self.tifr & self.timsk;
        let visible =
            |bit: u8| pending & bit != 0 && self.raised_at[bit.trailing_zeros() as usize] < cycle;
        let vectors = self.vectors.by_flag().into_iter().filter(|&(bit, _)| visible(bit));
        vectors.fold(0, |lines, (_, vector)| lines | 1 << vector)
    }

    /// The next cycle after `cycle` at which [`Timer10::interrupts`] can
    /// change without a register access, or at which the counter wraps
    /// past TOP, which faults. The timer must have caught up to `cycle`.
    fn next_wake(&self, cycle: u64, clock: &Clock) -> Option<u64> {
        debug_assert_eq!(self.synced, cycle);
        let enabled = self.timsk & FLAGS;
        // Flags already raised but not yet visible.
        let pending = (0..8)
            .filter(|&bit| self.tifr & enabled & (1 << bit) != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        let upcoming =
            self.next_raise(u16::from(enabled & !self.tifr), clock).map(|raised| raised + 1);
        let wrap = self.next_raise(WRAPPED, clock);
        pending.chain(upcoming).chain(wrap).min()
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    pub fn acknowledge(&mut self, vector: u32) {
        if let Some((bit, _)) = self.vectors.by_flag().into_iter().find(|&(_, v)| v == vector) {
            self.tifr &= !bit;
        }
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
    pub fn read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, Fault> {
        self.catch_up(cx.cycle, cx)?;
        let ocr = self.counter.ocr;
        Ok(match self.layout.model(addr) {
            TIFR4 => self.tifr,
            TIMSK4 => self.timsk,
            TCNT4 => self.low(self.counter.tcnt),
            TC4H => self.tc4h,
            // The force output compare bits are strobes, which read as 0,
            // as PSR4 does (sections 15.12.1 to 15.12.3).
            TCCR4A => self.tccra,
            TCCR4B => self.tccrb,
            TCCR4C => self.tccrc,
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
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        self.catch_up(cx.cycle, cx)?;
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them (section 15.12.13).
            TIFR4 => self.tifr &= !(value & FLAGS),
            TIMSK4 => self.timsk = value & FLAGS,
            TCNT4 => {
                self.counter.tcnt = self.word(value);
                self.counter.block_compare = true;
            }
            TC4H => {
                if value & !TC4H_BITS & 0b111 != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's enhanced mode (TC4H TC410)",
                    });
                }
                self.tc4h = value & TC4H_BITS;
            }
            TCCR4A => {
                if value & TCCR4A_PWM != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's PWM modes (TCCR4A PWM4A, PWM4B)",
                    });
                }
                if value & TCCR4A_COM != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's compare outputs (TCCR4A COM4A, COM4B)",
                    });
                }
                // A forced compare with COM4x at 0 does nothing (section
                // 15.6.1).
                self.tccra = value & !TCCR4A_FOC;
            }
            TCCR4B => {
                if value & TCCR4B_PSR != 0 {
                    self.prescaled_from = self.edges_by(cx.cycle, cx.clock);
                }
                // Section 15.12.2: the prescaler reset "will always read as
                // zero".
                self.tccrb = value & !TCCR4B_PSR;
            }
            TCCR4C => {
                if value & TCCR4C_PWM != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's PWM modes (TCCR4C PWM4D)",
                    });
                }
                if value & TCCR4C_COM != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's compare outputs (TCCR4C COM4A, COM4B, COM4D)",
                    });
                }
                self.tccrc = value & !TCCR4C_FOC;
            }
            TCCR4D => {
                if value & TCCR4D_FAULT_PROTECTION != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's fault protection unit (TCCR4D)",
                    });
                }
                // FPF4 is a flag that only the unmodelled unit raises.
                self.tccrd = value & !TCCR4D_FPF;
            }
            TCCR4E => {
                if value & TCCR4E_LOCK_ENHANCED != 0 {
                    return Err(Fault::Unmodelled {
                        what: "Timer/Counter4's register update lock and enhanced mode \
                               (TCCR4E TLOCK4, ENHC4)",
                    });
                }
                // OC4OE5:0 connect the pins in the PWM6 modes only.
                self.tccre = value;
            }
            OCR4A => self.counter.ocr[A] = self.word(value),
            OCR4B => self.counter.ocr[B] = self.word(value),
            // Section 15.12.10: "if a smaller value than three is written
            // to the Output Compare Register C, the value is automatically
            // replaced by three".
            OCR4C => self.counter.ocr[C] = self.word(value).max(3),
            OCR4D => self.counter.ocr[D] = self.word(value),
            DT4 => self.dt = value,
            _ => unreachable!("not a Timer/Counter4 register: {addr:#x}"),
        }
        Ok(())
    }

    /// SBI or CBI, which reach TIFR4 only. There only setting a bit does
    /// anything.
    pub fn write_bit(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        debug_assert_eq!(self.layout.model(addr), TIFR4, "SBI and CBI reach TIFR4 only");
        self.write(addr, if value { 1 << bit } else { 0 }, cx)
    }
}

/// Timer/Counter4 with its registers and vectors where a device has them.
pub fn placed(layout: Layout, vectors: Vectors) -> Async<Timer10> {
    Async::new(Timer10::placed(layout, vectors), behaviour)
}

/// Catch up, and again whenever an interrupt request can change or the
/// counter wraps past TOP: at the cycle a flag that is enabled becomes
/// visible, and after a write or a handler entry, which can move it.
///
/// The work itself is in [`Timer10::catch_up`], which the registers also
/// run before each access, as an access comes before this runs.
async fn behaviour(cx: Cx<Timer10>) {
    loop {
        let wake = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            timer.next_wake(cycle, bus.clock)
        });
        let waits = std::iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

impl Registers for Timer10 {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer10::read(self, addr as u16, cx).map(u32::from)
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Timer10::write(self, addr as u16, value as u8, cx)
    }

    fn write_bit(&mut self, addr: u32, bit: u8, value: bool, cx: &mut BusCx) -> Result<(), Fault> {
        Timer10::write_bit(self, addr as u16, bit, value, cx)
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        Timer10::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.synced), cx) {
            cx.fault(fault);
        }
        let before = self.tifr;
        Timer10::acknowledge(self, vector);
        self.tifr != before
    }
}

#[cfg(test)]
mod tests;
