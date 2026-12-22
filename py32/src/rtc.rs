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
//! RTCCLK is the LSI or the LSE, as RCC_BDCR selects and enables it (see
//! [`crate::rcc`]). The RTC counts from the first edge of RTCCLK after RTCEN is
//! set. RTC_DIV counts down from RTC_PRL to 0, and the edge after that loads it
//! again and steps RTC_CNT. The edge at which RTC_DIV becomes 0 sets SECF. It
//! sets ALRF too if RTC_CNT equals RTC_ALR, and OWF if RTC_CNT is about to wrap
//! (section 24.3.5, figures 24-2 and 24-3). A flag requests the interrupt from
//! the HCLK cycle after, while its enable in RTC_CRH is set.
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
// TODO: check on hardware: whether a system reset clears RTC_CRH. Section 24.4.1
// has "all interrupts are masked after system reset", against section 24.3.2.
//!
//! # Stop mode
//!
//! The RTC counts on, and its interrupt wakes the chip through EXTI's line 19.
//! It refuses Stop mode with ALRF set, or a flag whose interrupt is enabled,
//! which keep the chip out of it (table 6-5), and with an interrupt enabled
//! that line 19 masks.
// TODO: check on hardware two things of Puya's application note AN1065 V1.6: that
// a flag that wakes the chip can still read 0 in its handler (the model: it
// reads 1), and what goes wrong if the chip goes back into Stop mode within a
// period of RTCCLK, with HPRE and PPRE at 0 (the model: nothing).
//!
//! # Not modelled
//!
//! A write while RTOFF is 0 is a finding, and is ignored. A fault: calibration
//! and the output RTC_OUT (BKP_RTCCR), an RTC_PRL of 0, with which the flags
//! "cannot be generated correctly", clearing CNF without RTCCLK, PCLK not above
//! four times RTCCLK (section 24.2), reserved bits outside RTC_CRL, accesses
//! narrower than a word, and accesses with RTCAPBEN clear or BDRST set. RCC
//! refuses to stop RTCCLK or the RTC's gate while the RTC counts.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::gate::Gate;
use microsim_stm32::oscillator::Oscillator;
use microsim_stm32::rcc::RtcClock;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;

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

/// The RTC's line in EXTI, by its bit in EXTI_IMR (section 12.3.8).
const EXTI_LINE: u32 = 1 << 19;

/// BKP_RTCCR's ASOS, section 24.4.11, which matters only with ASOE.
const ASOS: u32 = 1 << 9;
const RTCCR_BITS: u32 = 0x3FF;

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

/// Add the RTC.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the RTC has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        state: State::default(),
        reset_at: Time::ZERO,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, again at each event, after a write, and when the chip's clock
/// changes, which moves the cycle at which an edge of RTCCLK falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus);
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The counter, since RTC_CNT last changed. Edges are RTCCLK's.
#[derive(Clone, Copy, Debug)]
struct Counter {
    count: u32,
    /// The edge that loaded RTC_DIV with RTC_PRL.
    from: u64,
    /// The edge at which RTC_DIV became 0 has set the flags.
    flagged: bool,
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
    /// RTC_CRH.
    enables: u32,
    /// SECF, ALRF and OWF.
    flags: u32,
    /// The HCLK cycle at which each of them last rose.
    raised_at: [u64; 3],
    asos: bool,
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
            enables: 0,
            flags: 0,
            raised_at: [0; 3],
            asos: false,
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
            *counter = Counter { count, from: edge, flagged: false };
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
    state: State,
    /// The last reset by RCC that was seen.
    reset_at: Time,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// RTCCLK's oscillator, which RCC keeps running while it reaches the RTC.
    fn rtcclk<'a>(cx: &'a BusCx) -> Option<&'a Oscillator> {
        let shared = cx.shared::<Shared>();
        match shared.rtc.source? {
            RtcClock::Lsi => Some(&shared.lsi),
            RtcClock::Lse => shared.lse.as_ref(),
        }
    }

    /// The last edge of RTCCLK at or before the cycle being processed.
    fn edge(cx: &BusCx) -> Option<u64> {
        Regs::rtcclk(cx)?.edge_at_or_before(cx.clock.time_of_edge(cx.cycle))
    }

    /// The first edge of RTCCLK after the cycle being processed.
    fn next_edge(cx: &BusCx) -> u64 {
        Regs::edge(cx).map_or(0, |edge| edge + 1)
    }

    /// The HCLK cycle at which the chip sees an edge of RTCCLK.
    fn cycle_of(edge: u64, cx: &BusCx) -> u64 {
        let time = Regs::rtcclk(cx).and_then(|clock| clock.edge(edge));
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
        let state = &mut self.state;
        if state.counter.is_none()
            && let Some(clock) = Regs::rtcclk(cx)
        {
            let from = clock.edge_at_or_after(domain.enabled_at).expect("RCC keeps RTCCLK running");
            state.counter = Some(Counter { count: 0, from, flagged: false });
            state.rsf_from = state.rsf_from.max(from);
        }
        if state.counter.is_some() && self.gate.is_on(cx) {
            cx.shared_mut::<Shared>().gates.hold(self.gate, true);
        }
        let Some(now) = Regs::edge(cx) else { return };
        while let Some((at, event)) = state.next_event()
            && at <= now
        {
            let counter = state.counter.as_mut().expect("the counter has events");
            match event {
                Event::Flags => {
                    counter.flagged = true;
                    let alarm = if counter.count == state.alr { ALRF } else { 0 };
                    let wraps = if counter.count == u32::MAX { OWF } else { 0 };
                    let raised = SECF | alarm | wraps;
                    for bit in (0..3).filter(|bit| raised & !state.flags & 1 << bit != 0) {
                        state.raised_at[bit] = Regs::cycle_of(at, cx);
                    }
                    state.flags |= raised;
                }
                Event::Step => {
                    let count = counter.count.wrapping_add(1);
                    *counter = Counter { count, from: at, flagged: false };
                }
                Event::Update => {
                    let (_, update) = state.update.take().expect("an update was on its way");
                    state.take(update, at);
                }
            }
        }
        if !state.rsf && now >= state.rsf_from && state.counter.is_some() {
            (state.rsf, state.stale) = (true, false);
        }
    }

    /// When to wake next: at the next event, and at the cycle after a flag
    /// rose, when it requests the interrupt.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let event = self.state.next_event().map(|(edge, _)| Regs::cycle_of(edge, cx));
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
        if Regs::rtcclk(cx).is_some_and(|clock| pclk <= 4 * clock.hz()) {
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

    fn read_register(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let state = &self.state;
        let bit = |on: bool, bit: u32| if on { bit } else { 0 };
        let count = state.counter.map_or(0, |counter| counter.count);
        let divider = state.divider(Regs::edge(cx));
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
            reg::RTCCR => bit(state.asos, ASOS),
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Write RTC_CRL.
    ///
    /// Its reserved bits are ignored. Puya's HAL clears a flag by writing its
    /// complement, which sets them all, and CNF with them.
    fn write_crl(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
                state.update = Some((Regs::next_edge(cx) + UPDATE, update));
            }
            _ => {}
        }
        state.flags &= value;
        if value & RSF == 0 {
            (state.rsf, state.rsf_from) = (false, Regs::next_edge(cx));
        }
        Ok(())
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

    fn write_register(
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
            reg::CRL => self.write_crl(value, cx)?,
            // Read-only.
            reg::DIVH | reg::DIVL => {}
            reg::RTCCR if value & !RTCCR_BITS != 0 => {
                return refused("a reserved bit of BKP_RTCCR");
            }
            reg::RTCCR if value & !ASOS != 0 => {
                return refused("the RTC's calibration or its output RTC_OUT (BKP_RTCCR)");
            }
            reg::RTCCR => self.state.asos = value & ASOS != 0,
            _ => self.configure(offset, value)?,
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx);
        self.read_register(addr - self.base, cx)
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
        self.write_register(addr - self.base, value, cx)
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
        let masked = cx.shared::<Shared>().exti_lines & EXTI_LINE == 0;
        if *enables != 0 && counter.is_some() && masked {
            return refused(
                "Stop mode with an interrupt of the RTC on and its line 19 masked in EXTI_IMR, so \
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
    }
}

#[cfg(test)]
mod tests;
