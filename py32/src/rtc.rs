//! The real-time clock, RTC: PY32F030 Reference Manual V1.6 ("RM") chapter 24.
//! Its registers are laid out as the STM32F1's: a 32-bit counter with a 20-bit
//! prescaler and an alarm, not a calendar.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], which catch the counter up before every access, and the
//! function wakes at each event.
//!
//! # Counting
//!
//! RTCCLK is the LSI, the LSE or HSE / 128, as RCC_BDCR selects and enables it
//! (see [`crate::rcc`]). The RTC counts from the first edge of RTCCLK after
//! RTCEN is set. RTC_DIV counts down from RTC_PRL to 0, and the edge after that
//! loads it again and steps RTC_CNT. The edge at which RTC_DIV becomes 0 sets
//! SECF. It sets ALRF too if RTC_CNT equals RTC_ALR, and OWF if RTC_CNT is
//! about to wrap (section 24.3.5, figures 24-2 and 24-3). A flag requests the
//! interrupt from the HCLK cycle after, while its enable in RTC_CRH is set.
// TODO: check on hardware what RTC_DIV reads around the step. Figures 24-2 and
// 24-3 have it at RTC_PRL for the cycle in which RTC_Second is high, and RTC_CNT
// step at the end of that. They do not show a load of RTC_PRL. The model has it
// at 0 for that cycle.
//!
//! # Calibration
//!
//! CAL in BKP_RTCCR keeps that number of RTCCLK's edges in every 2²⁰ from the
//! RTC (section 24.4.11). In the model they are spread evenly from when CAL was
//! written, the first of them as late as that allows.
// TODO: check on hardware which of RTCCLK's edges the calibration drops. Figure
// 24-4 only shows one missing.
//!
//! # RTC_OUT
//!
//! With CCO, the signal `<name>_OUT` has RTCCLK divided by 64, from before the
//! calibration (figure 24-4). With ASOE it has a pulse of one cycle of RTCCLK
//! for each second, from when SECF is set until RTC_CNT steps, or without ASOS
//! for the alarm, from when ALRF is (figure 24-2). It is at a level nobody
//! knows with neither, as no document gives one.
// TODO: check on hardware the phase of RTCCLK / 64 (the model: a rising edge at
// each edge 64n + 32 since RTCCLK started), and the level of RTC_OUT with CCO
// and ASOE clear.
//!
//! # Configuration
//!
//! RTC_PRL, RTC_CNT and RTC_ALR take writes only while CNF is set. Clearing CNF
//! sends them to the counter, which takes them at the fourth edge of RTCCLK
//! after it, as "at least 3 RTC_CLK cycles are required" (section 24.3.4).
//! RTOFF reads as 0 until then. A new RTC_PRL or RTC_CNT loads RTC_DIV
//! (sections 24.4.5 and 24.4.7). The registers ignore writes while PWR_CR1's
//! DBP is clear.
// TODO: check on hardware: how long RTOFF stays low, and how soon it falls.
// Puya's HAL waits for it to fall first, for up to 4 ms.
//!
//! RTC_PRL and RTC_ALR are "write only" in section 24.4, but section 24.3.3 has
//! software read RTC_ALR, and Puya's HAL does so to move the alarm with the
//! time. The model reads what they hold.
// TODO: check on hardware what RTC_PRL and RTC_ALR read.
//!
//! # Reading after a reset
//!
//! Only a power reset and RCC_BDCR's BDRST reset the RTC. It counts on through
//! any other reset and keeps its registers (section 24.3.2). The APB side has
//! to synchronise with it again, until which RTC_CNT and RTC_DIV "usually" read
//! 0 (section 24.3.3). Firmware clears RSF and waits for it to be set, which
//! happens at the next edge of RTCCLK. A read of the two before that is a
//! finding, and gives 0.
//!
//! As the LSE fails, RCC may have the LSI go on with RTCCLK (see
//! [`crate::rcc::css`]). The counter and RTC_DIV go on from where they are.
// TODO: check on hardware: whether a system reset clears RTC_CRH. Section 24.4.1
// has "all interrupts are masked after system reset", against section 24.3.2.
//!
//! # Without the bus clock
//!
//! RTCAPBEN stops the clock of the registers alone, as the RTC core and that
//! clock "are completely independent" (section 24.3.3). The RTC counts on, and
//! RTC_OUT goes on with it. As after a reset, RTC_CNT and RTC_DIV cannot be
//! read until RSF was cleared and set again (section 24.4.2). Closing the gate
//! is a fault while an interrupt is enabled, as no document says whether it is
//! requested then, and while CNF is set or RTOFF clear.
// TODO: check on hardware that the flags rise without the bus clock (the model:
// yes, as in Stop mode).
//!
//! # Stop mode
//!
//! The RTC counts on, and its interrupt wakes the chip through EXTI's line 19,
//! or line 20 on the PY32F032 (PY32F032 Reference Manual (Chinese) V0.3 section
//! 12.2.7).
//! It refuses Stop mode with ALRF set, or a flag whose interrupt is enabled,
//! which keep the chip out of it (table 6-5), and with an interrupt enabled
//! that EXTI masks.
// TODO: check on hardware two things of Puya's application note AN1065 V1.6: that
// a flag that wakes the chip can still read 0 in its handler (the model: it
// reads 1), and what goes wrong if the chip goes back into Stop mode within a
// period of RTCCLK, with HPRE and PPRE at 0 (the model: nothing).
//!
//! # Not modelled
//!
//! A write while RTOFF is 0 is a finding, and is ignored. A fault: CCO together
//! with ASOE, an RTC_PRL of 0, with which the flags
//! "cannot be generated correctly", clearing CNF without RTCCLK, PCLK not above
//! four times RTCCLK (section 24.2), reserved bits outside RTC_CRL, accesses
//! narrower than a word, and accesses with RTCAPBEN clear or BDRST set. RCC
//! refuses to stop RTCCLK while the RTC counts.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::exti::DirectLine;
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::oscillator::Oscillator;
use microsim_stm32::rcc::RtcClock;
use microsim_stm32::{
    Context, Direction, ModelledRegister, Names, PeripheralDescription, Shared, mco,
};

use crate::{Description, exti};

pub mod l090;

pub mod reg {
    pub const CRH: u32 = 0x00;
    pub const CRL: u32 = 0x04;
    pub const PRLH: u32 = 0x08;
    pub const PRLL: u32 = 0x0C;
    pub const DIVH: u32 = 0x10;
    pub const DIVL: u32 = 0x14;
    pub const CNTH: u32 = 0x18;
    pub const CNTL: u32 = 0x1C;
    pub const ALRH: u32 = 0x20;
    pub const ALRL: u32 = 0x24;
    pub const RTCCR: u32 = 0x2C;
}

// RTC_CRL, section 24.4.2. RTC_CRH has the enables of the first three at the
// same bits (section 24.4.1).
pub const SECF: u32 = 1 << 0;
pub const ALRF: u32 = 1 << 1;
pub const OWF: u32 = 1 << 2;
pub const RSF: u32 = 1 << 3;
pub const CNF: u32 = 1 << 4;
pub const RTOFF: u32 = 1 << 5;
const FLAGS: u32 = SECF | ALRF | OWF;

// BKP_RTCCR, section 24.4.11.
pub const CAL: u32 = 0x7F;
pub const CCO: u32 = 1 << 7;
pub const ASOE: u32 = 1 << 8;
pub const ASOS: u32 = 1 << 9;
const RTCCR_BITS: u32 = CAL | CCO | ASOE | ASOS;

/// The edges of RTCCLK of which CAL is a part (section 24.4.11).
const CALIBRATED: u64 = 1 << 20;

/// What RCC divides the HSE by for the RTC, section 8.6.18.
const HSE_DIVIDER: u64 = 128;

/// RTC_PRL after reset, sections 24.4.3 and 24.4.4.
const PRL_RESET: u32 = 0x8000;

/// The edges of RTCCLK from the first one after CNF is cleared until the
/// counter takes the registers.
const UPDATE: u64 = 3;

/// The registers of the RTC, with their power-on values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CRH", offset: reg::CRH, reset: Some(0) },
    ModelledRegister { name: "CRL", offset: reg::CRL, reset: Some(RTOFF) },
    ModelledRegister { name: "PRLH", offset: reg::PRLH, reset: Some(0) },
    ModelledRegister { name: "PRLL", offset: reg::PRLL, reset: Some(PRL_RESET) },
    ModelledRegister { name: "DIVH", offset: reg::DIVH, reset: Some(0) },
    ModelledRegister { name: "DIVL", offset: reg::DIVL, reset: Some(PRL_RESET) },
    ModelledRegister { name: "CNTH", offset: reg::CNTH, reset: Some(0) },
    ModelledRegister { name: "CNTL", offset: reg::CNTL, reset: Some(0) },
    ModelledRegister { name: "ALRH", offset: reg::ALRH, reset: Some(0xFFFF) },
    ModelledRegister { name: "ALRL", offset: reg::ALRL, reset: Some(0xFFFF) },
    ModelledRegister { name: "RTCCR", offset: reg::RTCCR, reset: Some(0) },
];

/// The signals of the RTC.
pub const SIGNALS: &[(&str, Direction)] = &[("OUT", Direction::Out)];

/// Add the RTC, with its output `<name>_OUT`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the RTC has one interrupt") };
    let out = cx.signal(&format!("{}_OUT", description.name));
    let regs = Regs {
        out: cx.sim.driver_add(out, Electrical::PLACEHOLDER),
        driven: None,
        rtcclk: cx.signal(mco::RTCCLK),
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        line: DirectLine::new(exti::rtc_line(chip)),
        state: State::default(),
        reset_at: Time::ZERO,
        openings: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, again at each event, after a write, and when the chip's clock
/// changes, which moves the cycle at which an edge of RTCCLK falls.
async fn behaviour(cx: Cx<Regs>) {
    let rtcclk = cx.regs(|regs| regs.rtcclk);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus);
            regs.drive_out(bus);
            regs.tell_gate(bus);
            regs.line.follow(regs.interrupts(bus.cycle) != 0, bus);
            regs.next_wake(bus)
        });
        // RTCCLK becomes another as the LSE fails.
        let waits = [cx.written(), cx.clock_changed(), cx.wave_changed(rtcclk)].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// RTCCLK: every `divider`th edge of an oscillator.
///
/// Its edges are numbered through a change to another oscillator.
#[derive(Clone, Debug)]
struct Rtcclk {
    source: RtcClock,
    oscillator: Oscillator,
    divider: u64,
    /// The edge of RTCCLK that is the oscillator's first, less any before the
    /// change to it.
    first: i64,
}

impl Rtcclk {
    fn number(&self, k: u64) -> u64 {
        k.checked_add_signed(self.first).expect("RTCCLK does not count back")
    }

    fn edge(&self, k: u64) -> Option<Time> {
        self.oscillator.edge(k.checked_add_signed(-self.first)? * self.divider)
    }

    fn edge_at_or_before(&self, time: Time) -> Option<u64> {
        match self.oscillator.edge_at_or_before(time) {
            Some(k) => Some(self.number(k / self.divider)),
            // The last of the oscillator before it, while this one starts.
            None => u64::try_from(self.first).ok()?.checked_sub(1),
        }
    }

    fn edge_at_or_after(&self, time: Time) -> Option<u64> {
        Some(self.number(self.oscillator.edge_at_or_after(time)?.div_ceil(self.divider)))
    }

    /// RTCCLK from `time` on, when `next` takes over from this oscillator: its
    /// first edge from then is the one after this one's last.
    fn followed_by(&self, next: Rtcclk, time: Time) -> Rtcclk {
        let last = self.edge_at_or_before(time).map_or(0, |edge| edge + 1);
        let from = next.edge_at_or_after(time).unwrap_or(0);
        Rtcclk { first: last.cast_signed() - from.cast_signed(), ..next }
    }
}

/// The clock that the calibration makes of RTCCLK, since CAL was last written.
#[derive(Clone, Copy, Debug, Default)]
struct Calibration {
    cal: u32,
    /// The edge of RTCCLK at which it was written, and the calibrated edge
    /// then.
    from: u64,
    edges: u64,
}

impl Calibration {
    /// The calibrated edges until RTCCLK's edge `k`.
    fn calibrated(self, k: u64) -> u64 {
        let since = k.saturating_sub(self.from);
        self.edges + since - since * u64::from(self.cal) / CALIBRATED
    }

    /// RTCCLK's edge that is the calibrated edge `k`.
    fn edge(self, k: u64) -> u64 {
        // The first that has let through as many as that.
        let kept = CALIBRATED - u64::from(self.cal);
        let since = |edges: u64| (edges - 1) * CALIBRATED / kept + 1;
        self.from + k.checked_sub(self.edges).filter(|&edges| edges != 0).map_or(0, since)
    }
}

/// The counter, since RTC_CNT last changed. Edges are the calibrated clock's.
#[derive(Clone, Copy, Debug)]
struct Counter {
    count: u32,
    /// The edge that loaded RTC_DIV with RTC_PRL.
    from: u64,
    /// The edge at which RTC_DIV became 0 has set the flags.
    flagged: bool,
    /// ALRF was one of them.
    alarm: bool,
}

/// What CNF lets firmware write, on its way to the counter.
#[derive(Clone, Copy, Debug)]
struct Update {
    prl: u32,
    alr: u32,
    /// RTC_CNT, and its bits that were written.
    count: u32,
    count_mask: u32,
    /// RTC_PRL or RTC_CNT was written, so RTC_DIV is loaded.
    loads: bool,
}

/// What happens next. Of those at one edge, the first happens first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Event {
    Flags,
    Step,
    Update,
}

/// What a reset of the RTC resets.
#[derive(Clone, Debug)]
struct State {
    /// RTCCLK as RCC last had it, while it runs.
    clock: Option<Rtcclk>,
    /// RTC_CRH.
    enables: u32,
    /// SECF, ALRF and OWF.
    flags: u32,
    /// The HCLK cycle at which each of them last rose.
    raised_at: [u64; 3],
    /// BKP_RTCCR.
    rtccr: u32,
    calibration: Calibration,
    prl: u32,
    alr: u32,
    /// The counter, once RTCCLK runs.
    counter: Option<Counter>,
    /// What was written since CNF was set, while it is.
    config: Option<Update>,
    /// What the counter takes at an edge to come, while RTOFF is 0.
    update: Option<(u64, Update)>,
    rsf: bool,
    /// The edge at which RSF is set, once it was cleared.
    rsf_from: u64,
    /// The APB side was reset, and has not synchronised with the counter since.
    stale: bool,
}

impl Default for State {
    fn default() -> State {
        State {
            clock: None,
            enables: 0,
            flags: 0,
            raised_at: [0; 3],
            rtccr: 0,
            calibration: Calibration::default(),
            prl: PRL_RESET,
            alr: u32::MAX,
            counter: None,
            config: None,
            update: None,
            rsf: false,
            rsf_from: 0,
            stale: false,
        }
    }
}

impl State {
    /// The next event, and its edge.
    fn next_event(&self) -> Option<(u64, Event)> {
        let counter = self.counter?;
        // RTC_PRL is never 0, so that the flags come first.
        let zero = counter.from + u64::from(self.prl);
        let step = if counter.flagged { (zero + 1, Event::Step) } else { (zero, Event::Flags) };
        let update = self.update.map(|(at, _)| (at, Event::Update));
        Some(update.map_or(step, |update| update.min(step)))
    }

    /// RTC_DIV at `edge`, at or after the last event.
    fn divider(&self, edge: Option<u64>) -> u32 {
        match (self.counter, edge) {
            (Some(counter), Some(edge)) => self.prl - edge.saturating_sub(counter.from) as u32,
            _ => self.prl,
        }
    }

    /// The counter takes what was written with CNF set, at `edge`.
    fn take(&mut self, update: Update, edge: u64) {
        (self.prl, self.alr) = (update.prl, update.alr);
        if let Some(counter) = &mut self.counter
            && update.loads
        {
            let count = counter.count & !update.count_mask | update.count;
            *counter = Counter { count, from: edge, flagged: false, alarm: false };
        }
    }
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The line in EXTI that the interrupt request is on.
    line: DirectLine,
    state: State,
    /// The last reset by RCC that was seen.
    reset_at: Time,
    /// How often RCC has started the bus clock, as last seen.
    openings: u64,
    /// The signal of RTCCLK.
    rtcclk: NetId,
    /// The driver of RTC_OUT, and what it drives: None before the first time.
    out: DriverId,
    driven: Option<Drive>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// The clock that RCC gives the RTC, whose oscillator it keeps running
    /// meanwhile.
    fn given(cx: &BusCx) -> Option<Rtcclk> {
        let shared = cx.shared::<Shared>();
        let source = shared.rtc.source?;
        let (oscillator, divider) = match source {
            RtcClock::Lsi => (&shared.lsi, 1),
            RtcClock::Lse => (shared.lse.as_ref()?, 1),
            RtcClock::Hse => (shared.hse.as_ref()?, HSE_DIVIDER),
        };
        Some(Rtcclk { source, oscillator: oscillator.clone(), divider, first: 0 })
    }

    /// The last edge of RTCCLK at or before the cycle being processed.
    fn rtcclk_edge(&self, cx: &BusCx) -> Option<u64> {
        self.state.clock.as_ref()?.edge_at_or_before(cx.clock.time_of_edge(cx.cycle))
    }

    /// The last calibrated edge at or before the cycle being processed.
    fn edge(&self, cx: &BusCx) -> Option<u64> {
        Some(self.state.calibration.calibrated(self.rtcclk_edge(cx)?))
    }

    /// The first calibrated edge after the cycle being processed.
    fn next_edge(&self, cx: &BusCx) -> u64 {
        self.edge(cx).map_or(0, |edge| edge + 1)
    }

    /// The HCLK cycle at which the chip sees an edge of RTCCLK.
    fn cycle_of(clock: Option<&Rtcclk>, edge: u64, cx: &BusCx) -> u64 {
        let time = clock.and_then(|clock| clock.edge(edge));
        cx.clock.edge_at_or_after(time.expect("RCC keeps RTCCLK running"))
    }

    /// Catch up with RCC and with every event by the cycle being processed.
    fn sync(&mut self, cx: &mut BusCx) {
        let domain = cx.shared::<Shared>().rtc;
        if domain.reset_at != self.reset_at {
            self.reset_at = domain.reset_at;
            self.state = State::default();
        }
        if domain.held {
            return;
        }
        self.clock_follow(domain.enabled_at, cx);
        let openings = cx.shared::<Shared>().gates.openings(self.gate);
        if std::mem::replace(&mut self.openings, openings) != openings
            && self.state.counter.is_some()
        {
            self.state.stale = true;
            self.state.rsf_from = self.state.rsf_from.max(self.next_edge(cx));
        }
        let clocked = self.gate.is_on(cx);
        let state = &mut self.state;
        if state.counter.is_none()
            && let Some(clock) = &state.clock
        {
            let from = clock.edge_at_or_after(domain.enabled_at).expect("RCC keeps RTCCLK running");
            let from = state.calibration.calibrated(from);
            state.counter = Some(Counter { count: 0, from, flagged: false, alarm: false });
            state.rsf_from = state.rsf_from.max(from);
        }
        let Some(now) = self.rtcclk_edge(cx) else { return };
        self.count_to(now, cx);
        let state = &mut self.state;
        let now = state.calibration.calibrated(now);
        if clocked && !state.rsf && now >= state.rsf_from && state.counter.is_some() {
            (state.rsf, state.stale) = (true, false);
        }
    }

    /// Take the clock that RCC gives the RTC. If that is another than before,
    /// which it became at `since`, the counter goes on from where it was.
    fn clock_follow(&mut self, since: Time, cx: &BusCx) {
        let given = Regs::given(cx);
        let clock = match (self.state.clock.take(), given) {
            (Some(old), Some(new)) if old.source == new.source => {
                Some(Rtcclk { first: old.first, ..new })
            }
            (Some(old), Some(new)) if self.state.counter.is_some() => {
                let last = old.edge_at_or_before(since);
                let new = old.followed_by(new, since);
                self.state.clock = Some(old);
                if let Some(last) = last {
                    self.count_to(last, cx);
                }
                Some(new)
            }
            (_, given) => given,
        };
        self.state.clock = clock;
    }

    /// Do every event by RTCCLK's edge `now`.
    fn count_to(&mut self, now: u64, cx: &BusCx) {
        let state = &mut self.state;
        let now = state.calibration.calibrated(now);
        while let Some((at, event)) = state.next_event()
            && at <= now
        {
            let counter = state.counter.as_mut().expect("the counter has events");
            match event {
                Event::Flags => {
                    counter.flagged = true;
                    let alarm = if counter.count == state.alr { ALRF } else { 0 };
                    let wraps = if counter.count == u32::MAX { OWF } else { 0 };
                    counter.alarm = alarm != 0;
                    let raised = SECF | alarm | wraps;
                    for bit in (0..3).filter(|bit| raised & !state.flags & 1 << bit != 0) {
                        let edge = state.calibration.edge(at);
                        state.raised_at[bit] = Regs::cycle_of(state.clock.as_ref(), edge, cx);
                    }
                    state.flags |= raised;
                }
                Event::Step => {
                    let count = counter.count.wrapping_add(1);
                    *counter = Counter { count, from: at, flagged: false, alarm: false };
                }
                Event::Update => {
                    let (_, update) = state.update.take().expect("an update was on its way");
                    state.take(update, at);
                }
            }
        }
    }

    /// Tell the gate what closing it does to the RTC from now on.
    fn tell_gate(&self, cx: &mut BusCx) {
        let State { enables, config, update, .. } = &self.state;
        let hold = if *enables != 0 {
            Hold::Unstoppable("stopping the RTC's bus clock with an interrupt enabled in RTC_CRH")
        } else if config.is_some() || update.is_some() {
            Hold::Unstoppable("stopping the RTC's bus clock with CNF set or RTOFF clear in RTC_CRL")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    /// What RTC_OUT has, as BKP_RTCCR selects it.
    fn output(&self, cx: &BusCx) -> Drive {
        let State { rtccr, counter, .. } = &self.state;
        let high = if rtccr & CCO != 0 {
            self.rtcclk_edge(cx).map(|edge| edge / 32 % 2 != 0)
        } else if rtccr & ASOE != 0 {
            let pulse = |counter: Counter| counter.flagged && (rtccr & ASOS != 0 || counter.alarm);
            counter.map(pulse)
        } else {
            None
        };
        high.map_or(Drive::Unknown, |high| if high { Drive::High } else { Drive::Low })
    }

    /// Drive RTC_OUT, if that changed.
    fn drive_out(&mut self, cx: &mut BusCx) {
        let drive = self.output(cx);
        if self.driven.replace(drive) != Some(drive) {
            cx.drive(self.out, drive);
        }
    }

    /// When to wake next: at the next event, at the next change of RTC_OUT with
    /// CCO, and at the cycle after a flag rose, when it requests the interrupt.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let edge = |(edge, _)| self.state.calibration.edge(edge);
        let event = self.state.next_event().map(edge);
        let clock = self.state.clock.as_ref();
        let turn = clock.filter(|_| self.state.rtccr & CCO != 0);
        let turn = turn.map(|_| self.rtcclk_edge(cx).map_or(0, |edge| (edge / 32 + 1) * 32));
        let event = event.into_iter().chain(turn).min().map(|edge| Regs::cycle_of(clock, edge, cx));
        let requests = (0..3).filter(|bit| self.state.flags & 1 << bit != 0);
        let requests = requests.map(|bit| self.state.raised_at[bit] + 1);
        event.into_iter().chain(requests.filter(|&cycle| cycle > cx.cycle)).min()
    }

    // ---- registers ----

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the RTC with its clock disabled in RCC_APBENR1 (RTCAPBEN)");
        }
        if cx.shared::<Shared>().rtc.held {
            return refused("an access to the RTC while RCC_BDCR's BDRST holds it in reset");
        }
        if size != Size::Word {
            return refused("an access to the RTC narrower than a word");
        }
        let clocks = &cx.shared::<Shared>().clocks;
        let pclk = clocks.hclk() / clocks.apb_divider();
        let slow = |clock: Rtcclk| pclk * clock.divider <= 4 * clock.oscillator.hz();
        if Regs::given(cx).is_some_and(slow) {
            return refused("the RTC with PCLK not above four times RTCCLK");
        }
        Ok(())
    }

    /// RTC_CNT or RTC_DIV, `value`, once it is synchronised.
    fn synchronised(&self, value: u32, cx: &mut BusCx) -> u32 {
        if self.state.stale {
            cx.report(Finding::undefined_register(
                cx.time(),
                "RTC_CNT or RTC_DIV, read after a reset before RSF was cleared and set again",
            ));
            return 0;
        }
        value
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let state = &self.state;
        let bit = |on: bool, bit: u32| if on { bit } else { 0 };
        let count = state.counter.map_or(0, |counter| counter.count);
        let divider = state.divider(self.edge(cx));
        Ok(match offset {
            reg::CRH => state.enables,
            reg::CRL => {
                state.flags
                    | bit(state.rsf, RSF)
                    | bit(state.config.is_some(), CNF)
                    | bit(state.update.is_none(), RTOFF)
            }
            reg::PRLH => state.prl >> 16,
            reg::PRLL => state.prl & 0xFFFF,
            reg::DIVH => self.synchronised(divider >> 16, cx),
            reg::DIVL => self.synchronised(divider & 0xFFFF, cx),
            reg::CNTH => self.synchronised(count >> 16, cx),
            reg::CNTL => self.synchronised(count & 0xFFFF, cx),
            reg::ALRH => state.alr >> 16,
            reg::ALRL => state.alr & 0xFFFF,
            reg::RTCCR => state.rtccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Write RTC_CRL.
    ///
    /// Its reserved bits are ignored. Puya's HAL clears a flag by writing its
    /// complement, which sets them all, and CNF with them.
    fn crl_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let next_edge = self.next_edge(cx);
        let state = &mut self.state;
        match (state.config, value & CNF != 0) {
            (None, true) => {
                let (prl, alr) = (state.prl, state.alr);
                let config = Update { prl, alr, count: 0, count_mask: 0, loads: false };
                state.config = Some(config);
            }
            (Some(update), false) => {
                if update.prl == 0 {
                    return refused("an RTC_PRL of 0, which section 24.4.3 advises against");
                }
                if state.counter.is_none() {
                    return refused("clearing RTC_CRL's CNF without RTCCLK");
                }
                state.config = None;
                state.update = Some((next_edge + UPDATE, update));
            }
            _ => {}
        }
        state.flags &= value;
        if value & RSF == 0 {
            (state.rsf, state.rsf_from) = (false, next_edge);
        }
        Ok(())
    }

    /// Write BKP_RTCCR.
    fn rtccr_write(&mut self, value: u32, cx: &BusCx) {
        let from = self.rtcclk_edge(cx).unwrap_or(0);
        let state = &mut self.state;
        if (value ^ state.rtccr) & CAL != 0 {
            let edges = state.calibration.calibrated(from);
            state.calibration = Calibration { cal: value & CAL, from, edges };
        }
        state.rtccr = value;
    }

    /// Write one half of RTC_PRL, RTC_CNT or RTC_ALR, which takes it only while
    /// CNF is set.
    fn configure(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        if value > if offset == reg::PRLH { 0xF } else { 0xFFFF } {
            return refused("a reserved bit of RTC_PRL, RTC_CNT or RTC_ALR");
        }
        let Some(config) = &mut self.state.config else { return Ok(()) };
        let shift = if matches!(offset, reg::PRLH | reg::CNTH | reg::ALRH) { 16 } else { 0 };
        let mask = 0xFFFF << shift;
        let field = match offset {
            reg::PRLH | reg::PRLL => &mut config.prl,
            reg::CNTH | reg::CNTL => {
                config.count_mask |= mask;
                &mut config.count
            }
            _ => &mut config.alr,
        };
        *field = *field & !mask | value << shift;
        config.loads |= !matches!(offset, reg::ALRH | reg::ALRL);
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !REGISTERS.iter().any(|register| register.offset == offset) {
            return Err(self.names.no_model(offset));
        }
        if !cx.shared::<Shared>().dbp {
            return Ok(());
        }
        if self.state.update.is_some() {
            cx.report(Finding::busy(cx.time(), "the RTC, written with RTC_CRL's RTOFF clear"));
            return Ok(());
        }
        match offset {
            reg::CRH if value & !FLAGS != 0 => return refused("a reserved bit of RTC_CRH"),
            reg::CRH => self.state.enables = value,
            reg::CRL => self.crl_write(value, cx)?,
            // Read-only.
            reg::DIVH | reg::DIVL => {}
            reg::RTCCR if value & !RTCCR_BITS != 0 => {
                return refused("a reserved bit of BKP_RTCCR");
            }
            reg::RTCCR if value & (CCO | ASOE) == CCO | ASOE => {
                return refused("RTC_OUT with both CCO and ASOE set (BKP_RTCCR)");
            }
            reg::RTCCR => self.rtccr_write(value, cx),
            _ => self.configure(offset, value)?,
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx);
        self.register_read(addr - self.base, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx);
        let result = self.register_write(addr - self.base, value, cx);
        self.tell_gate(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let State { flags, enables, raised_at, .. } = &self.state;
        let requests = |bit: usize| flags & enables & 1 << bit != 0 && raised_at[bit] < cycle;
        if (0..3).any(requests) { 1 << self.irq } else { 0 }
    }

    /// Section 24.3.2: only a power reset, and RCC's BDRST, reset the RTC.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        self.sync(cx);
        let State { flags, enables, counter, .. } = &self.state;
        if flags & (enables | ALRF) != 0 {
            return refused(
                "Stop mode with ALRF or a pending interrupt in RTC_CRL, which keeps the chip out \
                 of it",
            );
        }
        let masked = !self.line.wakes(cx);
        if *enables != 0 && counter.is_some() && masked {
            return refused(
                "Stop mode with an interrupt of the RTC on and its line of EXTI masked in EXTI_IMR and EXTI_EMR, so \
                 that it does not wake the chip",
            );
        }
        Ok(false)
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if cause == Reset::PowerOn {
            self.clone_from(initial);
        } else {
            self.state.stale = true;
        }
        (self.driven, self.openings) = (None, 0);
    }
}

#[cfg(test)]
mod tests;
