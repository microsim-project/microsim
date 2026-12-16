//! TIM2 and TIM3, the 16-bit general purpose timers. RM0016 rev 14,
//! chapter 18, which refers to TIM1's chapter 17 for the details.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which catch up in [`Regs::sync`] before every
//! access, and the function wakes at each event of the counter, drives the
//! channels' outputs, and watches the inputs that capture.
//!
//! # Time base
//!
//! As TIM4's (see [`crate::tim4`]): the prescaler counts fMASTER, and the
//! counter starts one cycle after CEN is set (section 17.3) and steps once
//! every 2^PSC cycles, from 0 to the auto-reload value and back to 0, the
//! overflow. PSC has four bits (section 18.2). An update event, at an
//! overflow unless UDIS is set or by UG, sets UIF (unless URS is set, for
//! UG) and loads the active PSC, ARR with preload (ARPE) and CCRi with
//! preload (OCiPE) from their registers.
//!
//! The 16-bit registers take two writes, the high byte first: a write of the
//! high byte holds back the update of the active register until the low byte
//! is written (sections 17.3.2 and 17.5.1). A read of CNTRH buffers CNTRL
//! until CNTRL is read (section 17.3.1), and so does a read of CCRiH in
//! capture mode, which leaves CCRi as it is until CCRiL is read (section
//! 17.5). The counter takes each write at once.
//!
//! # Channels
//!
//! TIM2 has three channels and TIM3 two (section 18.1). A channel's output,
//! OCi, is OCiREF, inverted if CCiP is set, while CCiE is set. It is driven
//! on a net of its own, named like `TIM2.CH1`, which the port of its pin
//! routes (see [`crate::gpio`]). With CCiE clear the timer leaves the net
//! undriven, and the pin is the port's. OCiREF follows OCiM (section
//! 18.6.8): it keeps its level, goes active, inactive or toggles when the
//! counter matches CCRi, is forced, or follows the comparison in PWM mode
//! 1 (active while CNT < CCRi) or 2. A match sets CCiIF in any output mode.
//!
//! In input mode, a channel captures the counter in CCRi at the edges of its
//! input that CCiP selects, every 2^ICiPSC edges, once CCiE is set (section
//! 17.5.3). CC1 and CC2 read their own pin or each other's (CCiS). An edge
//! is seen at the first cycle of fMASTER after it, as there is no filter.
//! A capture sets CCiIF, and CCiOF if CCiIF was already set. Reading CCRiL
//! clears CCiIF.
// TODO: measure on hardware: how many cycles an edge takes to be captured,
// which the input's synchroniser adds; how long after UG the counter steps;
// and at which cycle a channel's output changes against the counter.
//!
//! A flag raised at one cycle requests its interrupt from the next cycle
//! on: the update interrupt for UIF & UIE, and the capture/compare one for
//! any CCiIF & CCiIE.
//!
//! The registers work only while the gate in CLK_PCKENR1 is open, and the
//! gate stays open while the counter runs: see [`crate::gate`].
//!
//! Not modelled, and a fault when selected: OPM, which the timers lack but
//! whose bit stops the counter (section 18.6.1), the input filters, a
//! counter or CCRi written while the other byte's write makes it pass ARR,
//! ARR written below the counter without preload, ARR = 0, which blocks the
//! counter, changing CCiS while CCiE is set, which the hardware does not
//! take, writing CCRi in capture mode, where it is read-only, a capture
//! from a channel without a pin, and reserved bits and values.

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first};
use microsim_core::{Fault, Finding};

use crate::description::ModelledRegister;
use crate::gate::Gate;
use crate::tim4::Layout;

/// A register of the timers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Cr1,
    Ier,
    Sr1,
    Sr2,
    Egr,
    /// CCMR1 to CCMR3, by channel.
    Ccmr(usize),
    Ccer1,
    Ccer2,
    Cntrh,
    Cntrl,
    Pscr,
    Arrh,
    Arrl,
    /// CCR1H to CCR3H, by channel.
    Ccrh(usize),
    Ccrl(usize),
}

use Register::*;

/// TIM2's registers in the compact layout, by offset. RM0016 rev 14 table
/// 40.
const TIM2: [(&str, Register, u8); 21] = [
    ("CR1", Cr1, 0x00),
    ("IER", Ier, 0x00),
    ("SR1", Sr1, 0x00),
    ("SR2", Sr2, 0x00),
    ("EGR", Egr, 0x00),
    ("CCMR1", Ccmr(0), 0x00),
    ("CCMR2", Ccmr(1), 0x00),
    ("CCMR3", Ccmr(2), 0x00),
    ("CCER1", Ccer1, 0x00),
    ("CCER2", Ccer2, 0x00),
    ("CNTRH", Cntrh, 0x00),
    ("CNTRL", Cntrl, 0x00),
    ("PSCR", Pscr, 0x00),
    ("ARRH", Arrh, 0xFF),
    ("ARRL", Arrl, 0xFF),
    ("CCR1H", Ccrh(0), 0x00),
    ("CCR1L", Ccrl(0), 0x00),
    ("CCR2H", Ccrh(1), 0x00),
    ("CCR2L", Ccrl(1), 0x00),
    ("CCR3H", Ccrh(2), 0x00),
    ("CCR3L", Ccrl(2), 0x00),
];

/// TIM3's registers, by offset. RM0016 rev 14 table 41.
const TIM3: [(&str, Register, u8); 17] = [
    ("CR1", Cr1, 0x00),
    ("IER", Ier, 0x00),
    ("SR1", Sr1, 0x00),
    ("SR2", Sr2, 0x00),
    ("EGR", Egr, 0x00),
    ("CCMR1", Ccmr(0), 0x00),
    ("CCMR2", Ccmr(1), 0x00),
    ("CCER1", Ccer1, 0x00),
    ("CNTRH", Cntrh, 0x00),
    ("CNTRL", Cntrl, 0x00),
    ("PSCR", Pscr, 0x00),
    ("ARRH", Arrh, 0xFF),
    ("ARRL", Arrl, 0xFF),
    ("CCR1H", Ccrh(0), 0x00),
    ("CCR1L", Ccrl(0), 0x00),
    ("CCR2H", Ccrh(1), 0x00),
    ("CCR2L", Ccrl(1), 0x00),
];

/// The modelled registers of a table of registers by offset, with the
/// offsets after CR1 moved up by `gap`.
const fn modelled<const N: usize>(
    table: [(&'static str, Register, u8); N],
    gap: u32,
) -> [ModelledRegister; N] {
    let mut registers = [ModelledRegister { name: "", offset: 0, reset: None }; N];
    let mut index = 0;
    while index < N {
        let (name, _, reset) = table[index];
        let offset = if index == 0 { 0 } else { index as u32 + gap };
        registers[index] = ModelledRegister { name, offset, reset: Some(reset) };
        index += 1;
    }
    registers
}

const TIM2_COMPACT: [ModelledRegister; 21] = modelled(TIM2, 0);
const TIM2_SPACED: [ModelledRegister; 21] = modelled(TIM2, 2);
const TIM3_REGISTERS: [ModelledRegister; 17] = modelled(TIM3, 0);

/// Which of the timers, and where its registers are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// TIM2, whose registers after CR1 are two bytes further on in the
    /// spaced layout, as TIM4's: "In some STM8S and STM8AF devices, TIM2
    /// register locations at offset 0x01 and 0x02 are reserved" (RM0016 rev
    /// 14 section 18.6). A variant of the kind file names the layout.
    Tim2(Layout),
    /// TIM3, without TIM2's third channel.
    Tim3,
}

impl Kind {
    /// The kind of the kind file `kind` with variant `variant`.
    pub fn of(kind: &str, variant: Option<&str>) -> Option<Kind> {
        match kind {
            "tim2" => Layout::of(variant).map(Kind::Tim2),
            "tim3" => Some(Kind::Tim3),
            _ => None,
        }
    }

    /// The registers the model implements, where the kind has them.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Tim2(Layout::Compact) => &TIM2_COMPACT,
            Kind::Tim2(Layout::Spaced) => &TIM2_SPACED,
            Kind::Tim3 => &TIM3_REGISTERS,
        }
    }

    /// The number of channels. RM0016 rev 14 section 18.1.
    pub fn channels(self) -> usize {
        match self {
            Kind::Tim2(_) => 3,
            Kind::Tim3 => 2,
        }
    }

    /// The name of channel `index`'s signal, such as `"TIM2.CH1"`, for the
    /// timer named `timer`.
    pub fn signal(timer: &str, index: usize) -> String {
        format!("{timer}.CH{}", index + 1)
    }

    /// The register at `offset`.
    fn register(self, offset: u32) -> Option<Register> {
        let (table, gap): (&[(&str, Register, u8)], u32) = match self {
            Kind::Tim2(Layout::Compact) => (&TIM2, 0),
            Kind::Tim2(Layout::Spaced) => (&TIM2, 2),
            Kind::Tim3 => (&TIM3, 0),
        };
        let index = match offset {
            0 => 0,
            _ => usize::try_from(offset.checked_sub(gap)?).ok().filter(|&index| index > 0)?,
        };
        table.get(index).map(|&(_, register, _)| register)
    }
}

// TIMx_CR1's bits. Section 18.6.1.
const ARPE: u8 = 1 << 7;
const OPM: u8 = 1 << 3;
const URS: u8 = 1 << 2;
const UDIS: u8 = 1 << 1;
const CEN: u8 = 1 << 0;
/// UIE, UIF and UG, bit 0 of TIMx_IER, TIMx_SR1 and TIMx_EGR. Sections
/// 18.6.4, 18.6.5 and 18.6.7.
const UPDATE: u8 = 1 << 0;

/// CCiIE, CCiIF, CCiOF and CCiG: bit i + 1 of TIMx_IER, TIMx_SR1, TIMx_SR2
/// and TIMx_EGR for channel i from 0.
const fn channel_bit(channel: usize) -> u8 {
    1 << (channel + 1)
}

// TIMx_CCMRi's fields. Section 18.6.8.
const CCS: u8 = 0b11;
const OCM: u8 = 0b111 << 4;
const OCPE: u8 = 1 << 3;
const ICPSC: u8 = 0b11 << 2;
const ICF: u8 = 0b1111 << 4;

// OCiM's modes. Section 18.6.8.
const FROZEN: u8 = 0b000;
const ACTIVE_ON_MATCH: u8 = 0b001;
const INACTIVE_ON_MATCH: u8 = 0b010;
const TOGGLE: u8 = 0b011;
const FORCE_INACTIVE: u8 = 0b100;
const FORCE_ACTIVE: u8 = 0b101;
const PWM1: u8 = 0b110;
const PWM2: u8 = 0b111;

// CCiE and CCiP, in TIMx_CCER1 for channels 1 and 2 and in TIMx_CCER2 for
// channel 3. Sections 18.6.11 and 18.6.12.
const CCE: u8 = 1 << 0;
const CCP: u8 = 1 << 1;

/// What a finding of the input capture names as having noticed it.
const BY: &str = "a timer's input capture";

/// A capture/compare channel.
#[derive(Clone, Debug)]
struct Channel {
    ccmr: u8,
    /// CCiE and CCiP, as bits 0 and 1.
    ccer: u8,
    /// CCRi as firmware reads and writes it: the preload register.
    ccr: u16,
    /// The active register, which the counter is compared with, and which
    /// a capture fills.
    ccr_now: u16,
    /// The high byte of a write of CCRi, until the low byte comes.
    ccr_high: Option<u8>,
    /// CCRiH was read in capture mode, and CCRi waits for CCRiL to be read.
    frozen: bool,
    /// OCiREF.
    reference: bool,
    /// Edges counted by the input prescaler.
    edges: u32,
    /// The driver on the net of the channel's output.
    driver: DriverId,
    driven: Drive,
}

impl Channel {
    fn output(&self) -> bool {
        self.ccmr & CCS == 0
    }

    fn mode(&self) -> u8 {
        (self.ccmr & OCM) >> 4
    }

    fn enabled(&self) -> bool {
        self.ccer & CCE != 0
    }

    /// What the channel drives on its output's net.
    fn drive(&self) -> Drive {
        match self.output() && self.enabled() {
            true if self.reference != (self.ccer & CCP != 0) => Drive::High,
            true => Drive::Low,
            false => Drive::HighZ,
        }
    }

    /// OCiREF in PWM mode, or as it is.
    fn compare(&mut self, cnt: u16) {
        match self.mode() {
            PWM1 => self.reference = cnt < self.ccr_now,
            PWM2 => self.reference = cnt >= self.ccr_now,
            _ => {}
        }
    }
}

/// The timer's registers and counter.
#[derive(Clone, Debug)]
pub struct Regs {
    kind: Kind,
    base: u32,
    gate: Gate,
    /// The update and the capture/compare IRQs.
    irqs: [u32; 2],
    cr1: u8,
    ier: u8,
    sr1: u8,
    sr2: u8,
    cnt: u16,
    /// CNTRL as the read of CNTRH buffered it.
    cnt_low: Option<u8>,
    /// The preload registers, as firmware reads and writes them.
    psc: u8,
    arr: u16,
    /// The high byte of a write of ARR, until the low byte comes.
    arr_high: Option<u8>,
    /// The active registers, which the counter uses.
    psc_now: u8,
    arr_now: u16,
    channels: Vec<Channel>,
    /// The pins of TI1 to TI3, which the channels' inputs read.
    pins: [Option<NetId>; 3],
    /// The cycle at which each flag of TIMx_SR1 was last set.
    raised_at: [u64; 4],
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped.
    prescaled: u64,
    /// The cycle up to which the inputs' edges were looked at.
    seen: u64,
    /// When an input was last found unclear, for a finding once.
    unclear: Option<Time>,
}

pub type Timer = Async<Regs>;

/// The timer `kind` at `base`, behind `gate`, requesting the update and
/// capture/compare IRQs `irqs`. It drives `drivers`, one on the net of each
/// channel's output, and reads `pins`, those of the channels' pins.
pub fn new(
    kind: Kind,
    base: u32,
    gate: Gate,
    irqs: [u32; 2],
    drivers: &[DriverId],
    pins: [Option<NetId>; 3],
) -> Timer {
    assert_eq!(drivers.len(), kind.channels(), "a driver for each channel");
    let channel = |&driver| Channel {
        ccmr: 0,
        ccer: 0,
        ccr: 0,
        ccr_now: 0,
        ccr_high: None,
        frozen: false,
        reference: false,
        edges: 0,
        driver,
        driven: Drive::HighZ,
    };
    let regs = Regs {
        kind,
        base,
        gate,
        irqs,
        cr1: 0,
        ier: 0,
        sr1: 0,
        sr2: 0,
        cnt: 0,
        cnt_low: None,
        psc: 0,
        arr: 0xFFFF,
        arr_high: None,
        psc_now: 0,
        arr_now: 0xFFFF,
        channels: drivers.iter().map(channel).collect(),
        pins,
        raised_at: [0; 4],
        next_tick: None,
        prescaled: 0,
        seen: 0,
        unclear: None,
    };
    Async::new(regs, behaviour)
}

/// Wake at each event of the counter, at each change of an input that
/// captures, and when a raised flag starts to request its interrupt. Drive
/// the channels' outputs as they are then.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (wake, inputs, drives) = cx.access(|regs, bus| {
            regs.sync(bus.cycle, bus.nets, bus.clock);
            (regs.next_wake(bus.cycle), regs.inputs(), regs.drives())
        });
        for (driver, drive) in drives {
            cx.drive(driver, drive);
        }
        for &net in &inputs {
            let (time, level) = cx.nets(|nets, _| *nets.history(net).last().unwrap());
            if cx.regs(|regs| regs.unclear.is_none_or(|seen| seen < time))
                && let Some(finding) = Finding::unclear_input(level, net, time, BY)
            {
                cx.regs(|regs| regs.unclear = Some(time));
                cx.report(finding);
            }
        }
        let changes = inputs.into_iter().map(|net| cx.changed(net));
        let waits = iter::once(cx.written()).chain(changes);
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// Cycles per counter tick.
    fn period(&self) -> u64 {
        1 << self.psc_now
    }

    // ---- counting ----

    /// The next event of the counter: the cycle of the tick, and the ticks
    /// to it from the next. It is the overflow, or a match of a channel in
    /// output mode.
    fn next_event(&self) -> Option<(u64, u64)> {
        let next = self.next_tick?;
        let overflow = u64::from(self.arr_now.saturating_sub(self.cnt)) + 1;
        let matches = self
            .channels
            .iter()
            .filter(|c| c.output() && c.ccr_now > self.cnt && c.ccr_now <= self.arr_now)
            .map(|c| u64::from(c.ccr_now - self.cnt));
        let ticks = matches.chain(iter::once(overflow)).min().expect("the overflow is one");
        Some((next + (ticks - 1) * self.period(), ticks))
    }

    /// Count the ticks up to `cycle`, which comes before the next event.
    fn advance(&mut self, cycle: u64) {
        if let Some(next) = self.next_tick
            && next <= cycle
        {
            let ticks = (cycle - next) / self.period() + 1;
            self.cnt += ticks as u16;
            self.next_tick = Some(next + ticks * self.period());
        }
    }

    /// Catch up with every event of the counter and every edge of an input
    /// at or before `cycle`, in the order they came.
    pub fn sync(&mut self, cycle: u64, nets: &Nets, clock: &Clock) {
        loop {
            let event = self.next_event().filter(|&(at, _)| at <= cycle);
            let edges = self.next_edges(nets, clock, cycle);
            match (event, edges) {
                (Some((at, ticks)), None) => self.tick(at, ticks),
                (Some((at, ticks)), Some((edge, _))) if at <= edge => self.tick(at, ticks),
                (_, Some((at, edges))) => {
                    self.advance(at);
                    for (channel, count) in edges.into_iter().enumerate() {
                        for _ in 0..count {
                            self.edge(channel, at);
                        }
                    }
                    self.seen = at;
                }
                (None, None) => {
                    self.advance(cycle);
                    self.seen = cycle;
                    return;
                }
            }
        }
    }

    /// The tick at `cycle` that is an event, `ticks` ticks from the next.
    fn tick(&mut self, cycle: u64, ticks: u64) {
        let overflow = u64::from(self.arr_now.saturating_sub(self.cnt)) + 1;
        if ticks == overflow {
            self.cnt = 0;
            if self.cr1 & UDIS == 0 {
                self.update();
                self.raise(UPDATE, cycle);
            }
        } else {
            self.cnt += ticks as u16;
        }
        self.next_tick = Some(cycle + self.period());
        let cnt = self.cnt;
        for index in 0..self.channels.len() {
            let channel = &mut self.channels[index];
            if !channel.output() {
                continue;
            }
            if cnt == channel.ccr_now {
                match channel.mode() {
                    ACTIVE_ON_MATCH => channel.reference = true,
                    INACTIVE_ON_MATCH => channel.reference = false,
                    TOGGLE => channel.reference = !channel.reference,
                    _ => {}
                }
                self.raise(channel_bit(index), cycle);
            }
            self.channels[index].compare(cnt);
        }
    }

    /// An update event: the active registers take the preload values, but
    /// those whose high byte waits for its low byte. Without preload, ARR
    /// and CCRi hold theirs already.
    fn update(&mut self) {
        self.psc_now = self.psc;
        if self.arr_high.is_none() {
            self.arr_now = self.arr;
        }
        for channel in &mut self.channels {
            if channel.output() && channel.ccr_high.is_none() {
                channel.ccr_now = channel.ccr;
            }
        }
    }

    fn raise(&mut self, flag: u8, cycle: u64) {
        self.sr1 |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    // ---- inputs ----

    /// The pin channel `index` captures from, while it captures.
    fn input(&self, index: usize) -> Option<Option<NetId>> {
        let channel = &self.channels[index];
        if channel.output() || !channel.enabled() {
            return None;
        }
        // CCiS = 01 maps ICi on its own TIi, and 10 CC1 on TI2 and CC2 on
        // TI1. Section 18.6.8.
        let pin = match channel.ccmr & CCS {
            0b01 => index,
            _ => 1 - index,
        };
        Some(self.pins[pin])
    }

    /// The nets of the inputs that capture.
    fn inputs(&self) -> Vec<NetId> {
        let nets = (0..self.channels.len()).filter_map(|index| self.input(index).flatten());
        let mut nets: Vec<_> = nets.collect();
        nets.dedup();
        nets
    }

    /// The first cycle after the edges seen and at or before `cycle` at
    /// which a capturing input has an edge of its polarity, with the edges
    /// of each channel then.
    fn next_edges(&self, nets: &Nets, clock: &Clock, cycle: u64) -> Option<(u64, Vec<u32>)> {
        // An edge at a time from that of cycle `seen` on is seen after it,
        // and one before the time of `cycle` by then.
        let (from, to) = (clock.time_of_edge(self.seen), clock.time_of_edge(cycle));
        let edges = |index: usize| {
            let net = self.input(index).flatten()?;
            let falling = self.channels[index].ccer & CCP != 0;
            let history = nets.history(net);
            let start = history.partition_point(|&(time, _)| time < from).max(1);
            let edges = history[start..].iter().zip(&history[start - 1..]);
            let edges = edges.take_while(|((time, _), _)| *time < to);
            let wanted =
                if falling { (Level::High, Level::Low) } else { (Level::Low, Level::High) };
            let cycles =
                edges.filter(move |&(&(_, level), &(_, before))| (before, level) == wanted);
            Some(cycles.map(move |((time, _), _)| clock.edge_at_or_after(*time + Time::from_ps(1))))
        };
        let earliest = (0..self.channels.len()).filter_map(|i| edges(i)?.next()).min()?;
        let counts = (0..self.channels.len())
            .map(|index| match edges(index) {
                Some(cycles) => cycles.filter(|&at| at == earliest).count() as u32,
                None => 0,
            })
            .collect();
        Some((earliest, counts))
    }

    /// An edge of channel `index`'s input at `cycle`, which the input
    /// prescaler counts.
    fn edge(&mut self, index: usize, cycle: u64) {
        let channel = &mut self.channels[index];
        channel.edges += 1;
        let every = 1 << ((channel.ccmr & ICPSC) >> 2);
        if channel.edges.is_multiple_of(every) {
            self.capture(index, cycle);
        }
    }

    /// Capture the counter in CCRi of channel `index` at `cycle`.
    fn capture(&mut self, index: usize, cycle: u64) {
        let bit = channel_bit(index);
        if self.sr1 & bit != 0 {
            self.sr2 |= bit;
        }
        let channel = &mut self.channels[index];
        channel.ccr_now = self.cnt;
        if !channel.frozen {
            channel.ccr = self.cnt;
        }
        self.raise(bit, cycle);
    }

    // ---- waking ----

    /// The cycle after `cycle` at which something happens without a
    /// register access: the counter's next event, or a raised flag that
    /// starts to request its interrupt. The counter must be synced to
    /// `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let enabled = self.sr1 & self.ier;
        let pending = (0..4)
            .filter(|&bit| enabled & 1 << bit != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        self.next_event().map(|(at, _)| at).into_iter().chain(pending).min()
    }

    /// The channels' drivers whose drive changes, with the new drive.
    fn drives(&mut self) -> Vec<(DriverId, Drive)> {
        let mut changed = Vec::new();
        for channel in &mut self.channels {
            let drive = channel.drive();
            if drive != channel.driven {
                channel.driven = drive;
                changed.push((channel.driver, drive));
            }
        }
        changed
    }

    // ---- registers ----

    fn unmodelled(&self, what: &'static str) -> Result<(), Fault> {
        Err(Fault::Unmodelled { what })
    }

    /// Fault if `value` sets a bit outside `bits`.
    fn reserved(&self, value: u8, bits: u8) -> Result<(), Fault> {
        match value & !bits {
            0 => Ok(()),
            _ => self.unmodelled("setting a reserved bit of TIM2 or TIM3"),
        }
    }

    /// The bits of the channels' flags in TIMx_SR1 and TIMx_SR2.
    fn channel_bits(&self) -> u8 {
        (0..self.channels.len()).map(channel_bit).fold(0, |bits, bit| bits | bit)
    }

    fn write_register(
        &mut self,
        register: Register,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        match register {
            Cr1 => {
                self.reserved(value, ARPE | OPM | URS | UDIS | CEN)?;
                if value & OPM != 0 {
                    return self.unmodelled("TIM2 and TIM3's one-pulse mode bit (OPM)");
                }
                self.write_cr1(value, cx)?;
            }
            Ier => {
                self.reserved(value, UPDATE | self.channel_bits())?;
                self.ier = value;
            }
            // rc_w0: writing 0 clears a flag. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            Sr1 => self.sr1 &= value | !(UPDATE | self.channel_bits()),
            Sr2 => self.sr2 &= value | !self.channel_bits(),
            Egr => {
                self.reserved(value, UPDATE | self.channel_bits())?;
                if value & UPDATE != 0 {
                    self.generate_update(cx.cycle);
                }
                for index in 0..self.channels.len() {
                    if value & channel_bit(index) != 0 {
                        self.generate_capture_compare(index, cx.cycle);
                    }
                }
            }
            Ccmr(index) => self.write_ccmr(index, value)?,
            Ccer1 => {
                self.reserved(value, CCE | CCP | (CCE | CCP) << 4)?;
                self.write_ccer(0, value & 0b11);
                self.write_ccer(1, value >> 4);
            }
            Ccer2 => {
                self.reserved(value, CCE | CCP)?;
                self.write_ccer(2, value);
            }
            Cntrh => self.write_cnt(u16::from(value) << 8 | self.cnt & 0xFF)?,
            Cntrl => self.write_cnt(self.cnt & 0xFF00 | u16::from(value))?,
            Pscr => {
                // RM0016 rev 14 section 18.6.15 gives PSC[3:0] and calls bits
                // 7:3 reserved. Section 18.2 has four bits, to divide by up to
                // 32768.
                self.reserved(value, 0x0F)?;
                self.psc = value;
            }
            Arrh => self.arr_high = Some(value),
            Arrl => {
                let high = self.arr_high.take().unwrap_or((self.arr >> 8) as u8);
                let arr = u16::from(high) << 8 | u16::from(value);
                if arr == 0 {
                    return self.unmodelled("an auto-reload value of 0, which blocks the counter");
                }
                self.arr = arr;
                if self.cr1 & ARPE == 0 {
                    self.load_arr()?;
                }
            }
            Ccrh(index) => {
                if !self.channels[index].output() {
                    return self.unmodelled("writing CCRi of a timer channel in capture mode");
                }
                self.channels[index].ccr_high = Some(value);
            }
            Ccrl(index) => {
                let cnt = self.cnt;
                let channel = &mut self.channels[index];
                if !channel.output() {
                    return self.unmodelled("writing CCRi of a timer channel in capture mode");
                }
                let high = channel.ccr_high.take().unwrap_or((channel.ccr >> 8) as u8);
                channel.ccr = u16::from(high) << 8 | u16::from(value);
                if channel.ccmr & OCPE == 0 {
                    channel.ccr_now = channel.ccr;
                    channel.compare(cnt);
                }
            }
        }
        Ok(())
    }

    /// ARR without preload: the active register takes it at once.
    fn load_arr(&mut self) -> Result<(), Fault> {
        if self.arr < self.cnt {
            return self.unmodelled("a timer's ARR set below its counter without preload");
        }
        self.arr_now = self.arr;
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        if value & ARPE == 0 && self.arr != self.arr_now {
            self.load_arr()?;
        }
        let old = std::mem::replace(&mut self.cr1, value);
        let cycle = cx.cycle;
        match (old & CEN != 0, value & CEN != 0) {
            (false, true) => {
                self.gate.hold(cx, true);
                // Section 17.3: the counter starts one CK_PSC cycle after
                // CEN.
                self.next_tick = Some(cycle + self.period() - self.prescaled);
            }
            (true, false) => {
                self.gate.hold(cx, false);
                let next = self.next_tick.take().expect("a running counter has a next tick");
                self.prescaled = cycle + self.period() - next;
            }
            _ => {}
        }
        Ok(())
    }

    fn write_cnt(&mut self, cnt: u16) -> Result<(), Fault> {
        if cnt > self.arr_now {
            return self.unmodelled("a timer's counter set above its ARR");
        }
        self.cnt = cnt;
        Ok(())
    }

    fn write_ccmr(&mut self, index: usize, value: u8) -> Result<(), Fault> {
        let cnt = self.cnt;
        let channel = &self.channels[index];
        if channel.enabled() && value & CCS != channel.ccmr & CCS {
            return self.unmodelled("changing a timer channel's CCiS while CCiE is set");
        }
        match value & CCS {
            0b00 => self.reserved(value, OCM | OCPE | CCS)?,
            _ if value & ICF != 0 => return self.unmodelled("a timer channel's input filter"),
            0b01 => {}
            0b10 if index < 2 => {}
            _ => return self.unmodelled("a reserved CCiS of a timer channel"),
        }
        let channel = &mut self.channels[index];
        channel.ccmr = value;
        if channel.output() {
            if value & OCPE == 0 {
                channel.ccr_now = channel.ccr;
            }
            match channel.mode() {
                FORCE_INACTIVE => channel.reference = false,
                FORCE_ACTIVE => channel.reference = true,
                FROZEN | ACTIVE_ON_MATCH | INACTIVE_ON_MATCH | TOGGLE => {}
                PWM1 | PWM2 => channel.compare(cnt),
                _ => unreachable!("OCiM has three bits"),
            }
        }
        Ok(())
    }

    /// CCiE and CCiP of channel `index`, if it has one. Clearing CCiE resets
    /// the input prescaler (section 18.6.8).
    fn write_ccer(&mut self, index: usize, bits: u8) {
        let Some(channel) = self.channels.get_mut(index) else { return };
        channel.ccer = bits & (CCE | CCP);
        if !channel.enabled() {
            channel.edges = 0;
        }
    }

    /// UG: clear the counter and the prescaler, with an update event unless
    /// UDIS is set, which sets UIF unless URS is set too. Sections 18.6.1
    /// and 18.6.7.
    fn generate_update(&mut self, cycle: u64) {
        if self.cr1 & UDIS == 0 {
            self.update();
            if self.cr1 & URS == 0 {
                self.raise(UPDATE, cycle);
            }
        }
        self.cnt = 0;
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
        for channel in &mut self.channels {
            if channel.output() {
                channel.compare(0);
            }
        }
    }

    /// CCiG: set CCiIF, and capture the counter in input mode. Section
    /// 18.6.7.
    fn generate_capture_compare(&mut self, index: usize, cycle: u64) {
        if self.channels[index].output() {
            self.raise(channel_bit(index), cycle);
        } else {
            self.capture(index, cycle);
        }
    }

    fn read_register(&mut self, register: Register) -> u8 {
        match register {
            Cr1 => self.cr1,
            Ier => self.ier,
            Sr1 => self.sr1,
            Sr2 => self.sr2,
            Egr => 0,
            Ccmr(index) => self.channels[index].ccmr,
            Ccer1 => self.channels[0].ccer | self.channels[1].ccer << 4,
            Ccer2 => self.channels[2].ccer,
            Cntrh => {
                self.cnt_low = Some(self.cnt as u8);
                (self.cnt >> 8) as u8
            }
            Cntrl => self.cnt_low.take().unwrap_or(self.cnt as u8),
            Pscr => self.psc,
            Arrh => self.arr_high.unwrap_or((self.arr >> 8) as u8),
            Arrl => self.arr as u8,
            Ccrh(index) => {
                let channel = &mut self.channels[index];
                if !channel.output() {
                    channel.frozen = true;
                }
                channel.ccr_high.unwrap_or((channel.ccr >> 8) as u8)
            }
            Ccrl(index) => {
                let channel = &mut self.channels[index];
                let low = channel.ccr as u8;
                if !channel.output() {
                    channel.frozen = false;
                    channel.ccr = channel.ccr_now;
                    self.sr1 &= !channel_bit(index);
                }
                low
            }
        }
    }

    /// The register at `addr`, after checking the access.
    fn register(&self, addr: u32, size: Size, cx: &BusCx) -> Result<Register, Fault> {
        if size != Size::Byte {
            return Err(Fault::Unmodelled { what: "an access to TIM2 or TIM3 wider than a byte" });
        }
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled {
                what: "TIM2 or TIM3 with its clock gated off in CLK_PCKENR1",
            });
        }
        self.kind.register(addr - self.base).ok_or(Fault::BadDataAddress { addr })
    }

    /// The pin a channel that captures reads, which it must have.
    fn check_pins(&self) -> Result<(), Fault> {
        match (0..self.channels.len()).any(|index| self.input(index) == Some(None)) {
            true => self.unmodelled("a capture from a timer channel without a pin"),
            false => Ok(()),
        }
    }
}

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        let register = self.register(addr, size, cx)?;
        self.sync(cx.cycle, cx.nets, cx.clock);
        Ok(self.read_register(register).into())
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let register = self.register(addr, size, cx)?;
        self.sync(cx.cycle, cx.nets, cx.clock);
        self.write_register(register, value as u8, cx)?;
        self.check_pins()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = |bits: u8| {
            let pending = self.sr1 & self.ier & bits;
            (0..4).any(|bit| pending & 1 << bit != 0 && self.raised_at[bit] < cycle)
        };
        let [update, capture_compare] = self.irqs;
        let update = if requested(UPDATE) { 1 << update } else { 0 };
        let channels = if requested(self.channel_bits()) { 1 << capture_compare } else { 0 };
        update | channels
    }
}

#[cfg(test)]
mod tests;
