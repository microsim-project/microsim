//! The independent watchdog, IWDG, as on the STM32C0: RM0490 rev 6 section 22.
//! A 12-bit downcounter, clocked by the LSI through a prescaler, that resets
//! the chip unless firmware reloads it in time.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter from the LSI's edges
//! (see [`crate::lsi`]), and the function wakes when the counter runs out
//! and when an update of the prescaler, reload or window value completes.
//!
//! Writing 0xCCCC to IWDG_KR starts the watchdog, and the option IWDG_SW = 0
//! starts it at power-on (section 22.3.3) and, in the model, at every reset.
//! Either forces the LSI on (section 6.2.12), and the counter counts down
//! from 0xFFF once the LSI is ready, one step every PR's divider of LSI
//! edges. Writing 0xAAAA reloads it with IWDG_RLR at the next LSI edge. When
//! it would go below 0, the watchdog resets the chip: a reload value RL gives
//! (RL + 1) × divider LSI periods (DS13867 rev 4 table 59). A reload while
//! the counter is above IWDG_WINR resets the chip too, and a change of the
//! window reloads the counter (section 22.3.2). The reset sets IWDGRSTF
//! (section 6.4.23), and shows on NRST as a software reset does (see
//! [`crate::reset`]).
//!
//! IWDG_PR, IWDG_RLR and IWDG_WINR take writes only after 0x5555 in
//! IWDG_KR, until the next other key, as on the chip: other writes do
//! nothing (section 22.3.4). A write starts an update, which IWDG_SR shows
//! until it completes at the fifth LSI edge after the write for the
//! prescaler, and at the edge five counter steps on for the others (section
//! 22.4.4). On the STM32F3 and F4 each takes 6 LSI edges: see [`Updates`].
//! Until then the watchdog works with the old value, and the registers read it.
//!
//! A system reset stops a watchdog that software started. On a revision Y
//! STM32F303RET6 neither a software reset nor the IWDG's own reset leaves it
//! running.
// TODO: measure on hardware: where the prescaler starts counting after a
// reload and after a new prescaler value (the model: from the next LSI edge,
// and from the update's edge), and whether a system reset restarts the
// counter of a hardware watchdog, as the model does, when section 22.4.1
// gives IWDG_KR's reset value as "reset by Standby mode".
//!
//! The STM32F4's has no window (RM0383 rev 4 chapter 15). An update there while
//! PCLK1 is below twice the LSI's frequency is a finding (ES0287 rev 6 sections
//! 2.7.3 and 2.7.4). It takes writes of IWDG_PR and IWDG_RLR before 0xCCCC in
//! IWDG_KR too. Their updates wait for the watchdog to start, with PVU and RVU
//! set, as on an STM32F411RET6.
//!
//! The STM32U5's has a model of its own: see [`u5`].
//!
//! The PY32L090's has an interrupt and no window: see [`early_interrupt_add`].
//!
//! Not modelled, and a fault: writing IWDG_PR, IWDG_RLR or IWDG_WINR before
//! the watchdog is started, when the LSI need not run, but on the STM32F4, or
//! while the update of a value before is under way, which section 22.4.4 rules
//! out, and byte accesses, which section 22.4 rules out.
//!
//! The options IWDG_STOP and IWDG_STDBY have to be as shipped, with which the
//! watchdog runs on in Stop and Standby mode, and resets the chip there too
//! (sections 4.7.6 and 5.3). It stops in Shutdown, whose end resets it. Going
//! into either while an update is under way is a fault: section 22.4.4 has
//! firmware wait for it "in case of low-power mode entry".
//!
//! On a chip whose options can freeze the counter in Stop mode (see
//! [`crate::LoadedOptions::watchdog_freezes`]), it goes on after it from where
//! it was, to the period of the LSI.
// TODO: measure on hardware whether the prescaler starts over then.
//!
//! The manual contradicts itself on what Standby does to the registers.
//! Section 6.1.1 says that those of the IWDG "are not impacted", and sections
//! 22.4.3 and 22.4.5 give the reset values of IWDG_RLR and IWDG_WINR as "reset
//! by Standby mode". So after Standby, reading or using one that did not have
//! its reset value is a fault, until an update writes it. The prescaler is
//! kept, which no section contradicts, and so is the counter. The unlock key
//! is forgotten, as section 22.4.1 has it.
// TODO: measure on hardware: IWDG_RLR and IWDG_WINR after Standby, and what a
// reload loads then.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::exti::DirectLine;
use crate::oscillator::{Oscillator, Requester};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

#[cfg(feature = "stm32u5")]
pub mod u5;

pub mod reg {
    pub const KR: u32 = 0x00;
    pub const PR: u32 = 0x04;
    pub const RLR: u32 = 0x08;
    pub const SR: u32 = 0x0C;
    pub const WINR: u32 = 0x10;
    /// The PY32L090's, as is the next.
    pub const ICNTR: u32 = 0x10;
    pub const ICR: u32 = 0x14;
}

// Keys, section 22.4.1.
pub const START: u32 = 0xCCCC;
pub const UNLOCK: u32 = 0x5555;
pub const RELOAD: u32 = 0xAAAA;

// IWDG_SR, section 22.4.4.
pub const PVU: u32 = 1 << 0;
pub const RVU: u32 = 1 << 1;
pub const WVU: u32 = 1 << 2;
/// The PY32L090's: the update of IWDG_ICNTR, and the interrupt's flag.
pub const IVU: u32 = 1 << 3;
pub const IF: u32 = 1 << 4;

// IWDG_ICR, of the PY32L090.
pub const IER: u32 = 1 << 0;
pub const ICR: u32 = 1 << 1;

/// The counter's value when the watchdog starts (section 22.3.1), and the
/// reset value of IWDG_RLR and IWDG_WINR.
const FULL: u32 = 0xFFF;

/// How long an update of IWDG_PR, IWDG_RLR or IWDG_WINR takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Updates {
    /// Five LSI edges for the prescaler, and five counter steps for the
    /// others: "up to five" (RM0490 rev 6 section 22.4.4).
    CounterSteps,
    /// These LSI edges for each, whatever the prescaler.
    ///
    /// RM0316 rev 10 section 25.4.4 gives "up to five RC 40 kHz cycles" for
    /// each. A revision Y STM32F303RET6 takes 6 periods of its LSI, at PR /4
    /// and /16 alike. RM0383 rev 4 section 15.4.4 has the same words, and an
    /// STM32F411RET6 takes 147 to 171 µs, 5 to 6 periods, by where in a period
    /// the write is.
    Lsi(u64),
}

/// An erratum of the STM32F411. The model completes the update all the same.
const SLOW_APB: &str = "an update of IWDG_PR or IWDG_RLR with the APB clock below twice the \
                        LSI's frequency, which the hardware never completes (ES0287 rev 6 \
                        sections 2.7.3 and 2.7.4)";

/// The LSI edges or counter steps an update takes on the C0 and the G0: "up
/// to five" (RM0490 rev 6 section 22.4.4).
const UPDATE_CYCLES: u64 = 5;

/// The registers of the IWDG, with the reset values of section 22.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "KR", offset: reg::KR, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "RLR", offset: reg::RLR, reset: Some(FULL) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "WINR", offset: reg::WINR, reset: Some(FULL) },
];

/// Add the IWDG.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, true, Updates::CounterSteps);
}

/// The registers of the STM32F4's IWDG, which has no window, with the reset
/// values of RM0383 rev 4 section 15.4.
pub const F4_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "KR", offset: reg::KR, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "RLR", offset: reg::RLR, reset: Some(FULL) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

/// Add the IWDG of the STM32F4, without a window, whose updates take 6 LSI
/// edges: see [`Updates::Lsi`].
pub fn f4_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let mut regs = Regs::new(description, false, Updates::Lsi(6));
    regs.needs_fast_apb = true;
    regs.waits_for_start = true;
    regs_add(description, cx, regs);
}

/// Add the IWDG of the STM32F3, whose updates take 6 LSI edges: see
/// [`Updates::Lsi`].
pub fn f3_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(description, cx, true, Updates::Lsi(6));
}

/// Add an IWDG without a window that firmware may set up before it starts it.
///
/// The updates of IWDG_PR and IWDG_RLR, which take `updates`, then wait for the
/// start. A reload before the start is what the counter starts from.
pub fn early_add(description: &PeripheralDescription, cx: &mut Context, updates: Updates) {
    let mut regs = Regs::new(description, false, updates);
    regs.waits_for_start = true;
    regs.reloads_early = true;
    regs_add(description, cx, regs);
}

/// Add an IWDG that has IWDG_WINR, or one that does not, and so no window,
/// with updates that take `updates`.
pub fn add_with(
    description: &PeripheralDescription,
    cx: &mut Context,
    window: bool,
    updates: Updates,
) {
    regs_add(description, cx, Regs::new(description, window, updates));
}

/// Add an IWDG without a window that can interrupt instead of resetting the
/// chip, as the PY32L090's does.
///
/// With IER set in IWDG_ICR, the counter goes back to IWDG_RLR as it reaches
/// IWDG_ICNTR, and sets IF in IWDG_SR, which ICR clears. The interrupt wakes
/// the chip from Stop mode through the line `line` of EXTI.
///
/// A counter that starts at or below IWDG_ICNTR goes past it, and with IER set
/// its end is a fault, as the chip's manual does not say what it does.
pub fn early_interrupt_add(
    description: &PeripheralDescription,
    cx: &mut Context,
    updates: Updates,
    line: u32,
) {
    let &[irq] = description.interrupts.as_slice() else { panic!("this IWDG has an interrupt") };
    let line = DirectLine::new(line);
    let mut regs = Regs::new(description, false, updates);
    regs.early = Some(Early { irq, line, count: 0, enabled: false, raised_at: None });
    regs_add(description, cx, regs);
}

fn regs_add(description: &PeripheralDescription, cx: &mut Context, regs: Regs) {
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, and reset the chip when the counter runs out. Wake for that,
/// for an update to complete, after a write, and when the chip's clock
/// changes, which moves the cycle at which an LSI edge falls.
///
/// Shutdown stops the LSI, so a hardware watchdog starts once the chip has left
/// it: RM0490 rev 6 table 27.
async fn behaviour(cx: Cx<Regs>) {
    if let Some((Reset::Shutdown, _)) = cx.last_reset() {
        cx.running().await;
    }
    cx.access(Regs::start_hardware);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.sync(bus);
            if regs.expired(bus) {
                if regs.early.is_some_and(|early| early.enabled) {
                    bus.fault(PeripheralFault::Unmodelled {
                        what: "the IWDG's counter running out with IER set in IWDG_ICR, from a \
                               value not above IWDG_ICNTR",
                    });
                    return None;
                }
                bus.hold_in_reset(Reset::Watchdog);
                return None;
            }
            regs.apb_check(bus);
            regs.line_follow(bus);
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// Which value an update is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Value {
    Prescaler,
    Reload,
    Window,
    /// IWDG_ICNTR.
    Early,
}

/// The interrupt that comes before the counter runs out.
#[derive(Clone, Copy)]
struct Early {
    irq: u32,
    /// The line in EXTI that it is on.
    line: DirectLine,
    /// IWDG_ICNTR.
    count: u32,
    /// IER.
    enabled: bool,
    /// The HCLK cycle at which IF was set, while it is.
    raised_at: Option<u64>,
}

impl Value {
    fn bit(self) -> u32 {
        match self {
            Value::Prescaler => PVU,
            Value::Reload => RVU,
            Value::Window => WVU,
            Value::Early => IVU,
        }
    }
}

/// The registers and the counter.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    /// Whether it has IWDG_WINR.
    window: bool,
    /// The interrupt of one that has it.
    early: Option<Early>,
    /// How long an update takes.
    timing: Updates,
    /// Whether an update needs PCLK at twice the LSI's frequency: see
    /// [`SLOW_APB`].
    needs_fast_apb: bool,
    /// Whether IWDG_PR and IWDG_RLR take writes before the watchdog is started,
    /// whose updates then wait for that.
    waits_for_start: bool,
    /// Whether a reload before the watchdog is started sets `first`. It does
    /// nothing otherwise.
    reloads_early: bool,
    /// What the counter starts from when software starts the watchdog.
    first: u32,
    started: bool,
    /// 0x5555 was the last key: IWDG_PR, IWDG_RLR and IWDG_WINR take writes.
    unlocked: bool,
    /// The values the watchdog works with.
    pr: u32,
    rlr: u32,
    winr: u32,
    /// The updates under way: the value, the new value, and the LSI edge at
    /// which the update completes, or `None` while it waits for the watchdog to
    /// start.
    updates: Vec<(Value, u32, Option<u64>)>,
    /// The values that Standby may have reset: see the module's documentation.
    doubtful: Vec<Value>,
    /// The counter's value at LSI edge `from.0`, from which it steps down
    /// every divider edges. `None` until a started watchdog is placed.
    from: Option<(u64, u32)>,
    /// Since when the LSI runs for a watchdog that Standby, or for a hardware
    /// watchdog any reset, leaves running.
    lsi_since: Option<Time>,
    /// The first LSI edge that the counter does not see, while Stop mode has it
    /// frozen.
    frozen: Option<u64>,
}

impl Regs {
    fn new(description: &PeripheralDescription, window: bool, timing: Updates) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            window,
            early: None,
            timing,
            needs_fast_apb: false,
            waits_for_start: false,
            reloads_early: false,
            first: FULL,
            started: false,
            unlocked: false,
            pr: 0,
            rlr: FULL,
            winr: FULL,
            updates: Vec::new(),
            doubtful: Vec::new(),
            from: None,
            lsi_since: None,
            frozen: None,
        }
    }

    /// Freeze the counter for Stop mode, or let it go on after it. Returns
    /// whether that changed anything.
    fn freeze(&mut self, stop: bool, cx: &BusCx) -> bool {
        if stop {
            let shared = cx.shared::<Shared>();
            let is_stop = shared.standby.is_none();
            let freezes = shared.loaded.watchdog_freezes && is_stop && self.started;
            self.frozen = freezes.then(|| Regs::next_edge(cx));
            return freezes;
        }
        let Some(since) = self.frozen.take() else { return false };
        if let Some((from, _)) = &mut self.from {
            *from += Regs::next_edge(cx) - since.max(*from);
        }
        true
    }

    /// Start the watchdog after a reset, with the LSI, if the options make it a
    /// hardware watchdog.
    ///
    /// The LSI runs from the first such reset, and the next ones leave it
    /// running.
    fn start_hardware(&mut self, cx: &mut BusCx) {
        let now = Regs::now(cx);
        let shared = cx.shared_mut::<Shared>();
        if !shared.loaded.hardware_watchdog {
            self.lsi_since = self.lsi_since.filter(|_| self.started);
            return;
        }
        self.started = true;
        match self.lsi_since {
            Some(since) => shared.lsi.resume(Requester::Iwdg, since),
            None => shared.lsi.request(Requester::Iwdg, true, now),
        }
        self.lsi_since = shared.lsi.started();
    }

    /// The prescaler's division (section 22.4.2).
    fn divider(&self) -> u64 {
        4 << self.pr.min(6)
    }

    fn lsi<'a>(cx: &'a BusCx) -> &'a Oscillator {
        &cx.shared::<Shared>().lsi
    }

    fn now(cx: &BusCx) -> Time {
        cx.clock.time_of_edge(cx.cycle)
    }

    /// The first LSI edge after the cycle being processed, whose own edges
    /// have been seen: edge 0 while the LSI starts.
    fn next_edge(cx: &BusCx) -> u64 {
        let lsi = Regs::lsi(cx);
        assert!(lsi.ready_at().is_some(), "a started watchdog has the LSI");
        lsi.edge_at_or_before(Regs::now(cx)).map_or(0, |edge| edge + 1)
    }

    /// The counter at LSI edge `edge`.
    fn count_at(&self, edge: u64) -> Option<u32> {
        let (from, count) = self.from?;
        let steps = edge.saturating_sub(from) / self.divider();
        Some(count.saturating_sub(u32::try_from(steps).unwrap_or(u32::MAX)))
    }

    /// The LSI edge at which the counter would go below 0.
    fn timeout(&self) -> Option<u64> {
        let (from, count) = self.from?;
        Some(from + (u64::from(count) + 1) * self.divider())
    }

    /// The LSI edge at which the counter reaches IWDG_ICNTR, with IER set.
    fn interrupts_at(&self) -> Option<u64> {
        let (from, count) = self.from?;
        let early = self.early.filter(|early| early.enabled && early.count < count)?;
        Some(from + u64::from(count - early.count) * self.divider())
    }

    /// Have the core see the interrupt's event, if EXTI lets it through.
    fn line_follow(&mut self, cx: &mut BusCx) {
        let requested = Registers::interrupts(self, cx.cycle) != 0;
        if let Some(early) = &mut self.early {
            early.line.follow(requested, cx);
        }
    }

    /// Place a hardware watchdog's counter, which counts from the last reset.
    fn place(&mut self, cx: &BusCx) {
        if self.started && self.from.is_none() {
            let reset = cx.last_reset().map_or(0, |(_, cycle)| cycle);
            let lsi = Regs::lsi(cx);
            let edge = lsi.edge_at_or_after(cx.clock.time_of_edge(reset));
            self.from = Some((edge.expect("a hardware watchdog has the LSI"), FULL));
        }
    }

    /// Complete the updates that are due by the cycle being processed.
    fn sync(&mut self, cx: &BusCx) {
        self.place(cx);
        if self.frozen.is_some() {
            return;
        }
        let Some(now) = Regs::lsi(cx).edge_at_or_before(Regs::now(cx)) else { return };
        self.updates.sort_by_key(|&(_, _, edge)| edge);
        self.updates_sync(now, cx);
        self.early_sync(now, cx);
    }

    /// Set IF and reload the counter each time that it has reached IWDG_ICNTR
    /// by the LSI's edge `now`.
    fn early_sync(&mut self, now: u64, cx: &BusCx) {
        while let Some(edge) = self.interrupts_at().filter(|&edge| edge <= now) {
            self.from = Some((edge, self.rlr));
            let time = Regs::lsi(cx).edge(edge).expect("a started watchdog has the LSI");
            let early = self.early.as_mut().expect("it interrupts");
            early.raised_at.get_or_insert(cx.clock.edge_at_or_after(time));
        }
    }

    /// Complete the updates that are due by the LSI's edge `now`.
    fn updates_sync(&mut self, now: u64, cx: &BusCx) {
        while let Some(&(value, new, Some(edge))) = self.updates.first()
            && edge <= now
        {
            self.updates.remove(0);
            self.doubtful.retain(|&doubtful| doubtful != value);
            self.early_sync(edge - 1, cx);
            match value {
                Value::Prescaler => {
                    let count = self.count_at(edge).expect("a started watchdog is placed");
                    self.from = Some((edge, count));
                    self.pr = new;
                }
                Value::Reload => self.rlr = new,
                Value::Early => self.early.as_mut().expect("it has IWDG_ICNTR").count = new,
                Value::Window => {
                    // Section 22.3.2: "As soon as the window value is
                    // changed, a reload operation is performed".
                    self.winr = new;
                    self.from = Some((edge, self.rlr));
                }
            }
        }
    }

    /// Whether the counter has run out by the cycle being processed.
    fn expired(&self, cx: &BusCx) -> bool {
        if self.frozen.is_some() {
            return false;
        }
        let lsi = Regs::lsi(cx);
        let timeout = self.timeout().and_then(|edge| lsi.edge(edge));
        timeout.is_some_and(|timeout| timeout <= Regs::now(cx))
    }

    /// Report updates under way while PCLK is too slow for them.
    fn apb_check(&self, cx: &mut BusCx) {
        if !self.needs_fast_apb || self.updates.iter().all(|&(.., edge)| edge.is_none()) {
            return;
        }
        let shared = cx.shared::<Shared>();
        let pclk = shared.clocks.hclk() / shared.clocks.apb_divider();
        if pclk < 2 * shared.lsi.hz() {
            let time = Regs::now(cx);
            cx.report(Finding::erratum(time, SLOW_APB));
        }
    }

    /// The cycle at which the counter runs out or the next update completes.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        if self.frozen.is_some() {
            return None;
        }
        let lsi = Regs::lsi(cx);
        let updates = self.updates.iter().filter_map(|&(.., edge)| edge);
        let edge = updates.chain(self.timeout()).chain(self.interrupts_at()).min();
        let event = edge.and_then(|edge| Some(cx.clock.edge_at_or_after(lsi.edge(edge)?)));
        // A flag requests the interrupt from the cycle after it rises.
        let raised = self.early.and_then(|early| early.raised_at).map(|cycle| cycle + 1);
        event.into_iter().chain(raised.filter(|&cycle| cycle > cx.cycle)).min()
    }

    // ---- registers ----

    fn sr(&self) -> u32 {
        let raised = self.early.is_some_and(|early| early.raised_at.is_some());
        let sr = if raised { IF } else { 0 };
        self.updates.iter().fold(sr, |sr, &(value, ..)| sr | value.bit())
    }

    /// Refuse to use `value` if Standby may have reset it.
    fn settled(&self, value: Value) -> Result<(), PeripheralFault> {
        if !self.doubtful.contains(&value) {
            return Ok(());
        }
        Err(PeripheralFault::Unmodelled {
            what: match value {
                Value::Prescaler => "IWDG_PR as Standby left it",
                Value::Reload => {
                    "IWDG_RLR as Standby left it, on which the manual is not clear: write it again \
                     first"
                }
                Value::Early => "IWDG_ICNTR as Standby left it: write it again first",
                Value::Window => {
                    "IWDG_WINR as Standby left it, on which the manual is not clear: write it again \
                     first"
                }
            },
        })
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        match offset {
            reg::RLR => self.settled(Value::Reload)?,
            reg::WINR => self.settled(Value::Window)?,
            _ => {}
        }
        Ok(match offset {
            // Section 22.4.1: "write only, read 0x0000".
            reg::KR => 0,
            reg::PR => self.pr,
            reg::RLR => self.rlr,
            reg::SR => self.sr(),
            reg::WINR if self.window => self.winr,
            reg::ICNTR if self.early.is_some() => {
                self.settled(Value::Early)?;
                self.early.map_or(0, |early| early.count)
            }
            reg::ICR if self.early.is_some() => {
                u32::from(self.early.is_some_and(|early| early.enabled))
            }
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn kr_write(&mut self, key: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Section 22.3.4: a key other than 0x5555 "breaks the sequence".
        self.unlocked = key == UNLOCK;
        match key {
            START if !self.started => {
                self.started = true;
                let now = Regs::now(cx);
                let lsi = &mut cx.shared_mut::<Shared>().lsi;
                lsi.request(Requester::Iwdg, true, now);
                self.lsi_since = lsi.started();
                self.from = Some((Regs::next_edge(cx), self.first));
                for i in 0..self.updates.len() {
                    self.updates[i].2 = Some(self.update_end(self.updates[i].0, cx));
                }
            }
            RELOAD if !self.started && self.reloads_early => {
                let new = self.updates.iter().find(|(value, ..)| *value == Value::Reload);
                self.first = new.map_or(self.rlr, |&(_, new, _)| new);
            }
            RELOAD if self.started => {
                self.settled(Value::Window)?;
                self.settled(Value::Reload)?;
                let now = Regs::lsi(cx).edge_at_or_before(Regs::now(cx));
                let count = now.and_then(|now| self.count_at(now));
                // Section 22.3.2: "If the reload operation is performed while
                // the counter is greater than the value stored in the IWDG
                // window register (IWDG_WINR), a reset is provided."
                if count.is_some_and(|count| count > self.winr) {
                    cx.hold_in_reset(Reset::Watchdog);
                    return Ok(());
                }
                self.from = Some((Regs::next_edge(cx), self.rlr));
            }
            _ => {}
        }
        Ok(())
    }

    /// The LSI edge at which an update of `value` that starts now completes.
    fn update_end(&self, value: Value, cx: &BusCx) -> u64 {
        let edges = match (self.timing, value) {
            (Updates::Lsi(edges), _) => edges,
            (Updates::CounterSteps, Value::Prescaler) => UPDATE_CYCLES,
            (Updates::CounterSteps, Value::Reload | Value::Window | Value::Early) => {
                UPDATE_CYCLES * self.divider()
            }
        };
        Regs::next_edge(cx) + edges - 1
    }

    /// Start the update of `value` to `new`.
    fn update(&mut self, value: Value, new: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !self.unlocked {
            // Section 22.3.4: the register is write-protected.
            return Ok(());
        }
        if !self.started && !self.waits_for_start {
            return Err(PeripheralFault::Unmodelled {
                what: "configuring the IWDG before starting it with 0xCCCC in IWDG_KR",
            });
        }
        if self.updates.iter().any(|&(under_way, ..)| under_way == value) {
            return Err(PeripheralFault::Unmodelled {
                what: match value {
                    Value::Prescaler => "writing IWDG_PR while PVU is set",
                    Value::Reload => "writing IWDG_RLR while RVU is set",
                    Value::Window => "writing IWDG_WINR while WVU is set",
                    Value::Early => "writing IWDG_ICNTR while IVU is set",
                },
            });
        }
        let edge = self.started.then(|| self.update_end(value, cx));
        let reloads = |&(under_way, _, by): &_| under_way == Value::Reload && by <= edge;
        if value == Value::Window && !self.updates.iter().any(reloads) {
            // The new window reloads the counter from IWDG_RLR.
            self.settled(Value::Reload)?;
        }
        self.updates.push((value, new, edge));
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        match offset {
            reg::KR => {
                reserved(0xFFFF, "a reserved bit of IWDG_KR")?;
                self.kr_write(value, cx)?;
            }
            reg::PR => {
                reserved(0b111, "a reserved bit of IWDG_PR")?;
                self.update(Value::Prescaler, value, cx)?;
            }
            reg::RLR => {
                reserved(FULL, "a reserved bit of IWDG_RLR")?;
                self.update(Value::Reload, value, cx)?;
            }
            // Read-only.
            reg::SR => {}
            reg::WINR if self.window => {
                reserved(FULL, "a reserved bit of IWDG_WINR")?;
                self.update(Value::Window, value, cx)?;
            }
            reg::ICNTR if self.early.is_some() => {
                reserved(FULL, "a reserved bit of IWDG_ICNTR")?;
                self.update(Value::Early, value, cx)?;
            }
            reg::ICR if self.early.is_some() => {
                reserved(IER | ICR, "a reserved bit of IWDG_ICR")?;
                self.settled(Value::Early)?;
                let early = self.early.as_mut().expect("it has IWDG_ICR");
                early.enabled = value & IER != 0;
                if value & ICR != 0 {
                    early.raised_at = None;
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn size_check(size: Size) -> Result<(), PeripheralFault> {
        // Section 22.4: "The peripheral registers can be accessed by
        // half-words (16-bit) or words (32-bit)."
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "a byte access to an IWDG register" });
        }
        Ok(())
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        Regs::size_check(size)?;
        self.sync(cx);
        let offset = addr - self.base;
        let value = self.register(offset & !3)? >> (8 * (offset & 3));
        Ok(if size == Size::Half { value & 0xFFFF } else { value })
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Regs::size_check(size)?;
        self.sync(cx);
        let offset = addr - self.base;
        if offset & 2 != 0 {
            // The upper half of every register is reserved.
            if value != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved bit of an IWDG register",
                });
            }
            return Ok(());
        }
        let value = if size == Size::Half { value & 0xFFFF } else { value };
        self.register_write(offset, value, cx)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_sized(addr, size, value, cx)
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requesting = self.early.filter(|early| {
            early.enabled && early.raised_at.is_some_and(|raised_at| raised_at < cycle)
        });
        requesting.map_or(0, |early| 1 << early.irq)
    }

    /// Section 22.4.4: it is "not necessary to wait until RVU or PVU or WVU is
    /// reset before continuing code execution except in case of low-power mode
    /// entry". The model takes that for deep sleep, as in Sleep mode the
    /// updates complete as they do while the core runs.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.sync(cx);
        if mode.is_some() && !self.updates.is_empty() {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop, Standby or Shutdown mode while IWDG_SR shows an update under way",
            });
        }
        if mode.is_some()
            && let Some(early) = self.early.filter(|early| early.enabled)
        {
            let in_standby = cx.shared::<Shared>().standby.is_some();
            let refused = [
                (
                    in_standby,
                    "Standby mode with IER set in IWDG_ICR, which has the IWDG not reset the chip",
                ),
                (
                    early.raised_at.is_some(),
                    "Stop mode with IF and IER of the IWDG set, which keeps the chip out of it",
                ),
                (
                    !early.line.wakes(cx),
                    "Stop mode with the IWDG's interrupt on and its line of EXTI masked in \
                     EXTI_IMR and EXTI_EMR, so that it does not wake the chip",
                ),
            ];
            if let Some(&(_, what)) = refused.iter().find(|&&(refused, _)| refused) {
                return Err(PeripheralFault::Unmodelled { what });
            }
        }
        let frozen = self.freeze(mode.is_some(), cx);
        if mode.is_some() && self.started && !frozen && cx.shared::<Shared>().deep_stop {
            return Err(PeripheralFault::Unmodelled {
                what: "Deep_stop mode while the watchdog counts the LSI",
            });
        }
        Ok(frozen)
    }

    /// The registers go back to their reset values. The LSI runs on for a
    /// hardware watchdog, unless the power was off.
    ///
    /// Standby leaves the watchdog and its LSI running (RM0490 rev 6 table 27),
    /// but may have reset the values: see the module's documentation.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        if cause == Reset::Standby {
            self.unlocked = false;
            let count = self.early.map_or(0, |early| early.count);
            for (value, now, reset) in [
                (Value::Reload, self.rlr, FULL),
                (Value::Window, self.winr, FULL),
                (Value::Early, count, 0),
            ] {
                if now != reset && !self.doubtful.contains(&value) {
                    self.doubtful.push(value);
                }
            }
            if let Some(since) = self.lsi_since {
                cx.shared_mut::<Shared>().lsi.resume(Requester::Iwdg, since);
            }
            return;
        }
        let lsi_since =
            self.lsi_since.filter(|_| !matches!(cause, Reset::PowerOn | Reset::Shutdown));
        *self = Regs { lsi_since, ..initial.clone() };
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
