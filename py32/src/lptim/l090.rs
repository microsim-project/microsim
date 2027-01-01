//! The PY32L090's low-power timers: PY32L090 Reference Manual (Chinese) V0.2
//! chapter 24.
//!
//! LPTIM1 counts with 32 bits and LPTIM2 with 16 (section 24.1). Beside what
//! the other chips' has, each has a compare register with an output,
//! `<name>_OUT`, external triggers, an encoder mode, and can count the edges of
//! its Input1 without any other clock.
//!
//! # Timing model
//!
//! RCC_CCIPR's LPTIMxSEL selects the kernel clock: PCLK, the LSI or the LSE.
//! With CKSEL set it is the active edges of Input1. The counter clock is the
//! kernel clock divided by PRESC. The LPTIM is enabled three counter clocks
//! after ENABLE is set (section 24.3.11).
//!
//! A start by software takes three counter clocks (section 24.3.6), COUNTRST
//! three kernel clocks (section 24.3.12.2), and a write of LPTIM_ARR or
//! LPTIM_CMP "a certain delay", which is three kernel clocks in the model, as
//! on the STM32G0. It sets ARROK or CMPOK as it arrives. None arrives before
//! the LPTIM is enabled.
//!
//! The counter starts at 0 and steps once each counter clock. CMPM is set as it
//! reaches LPTIM_CMP, and ARRM as it reaches LPTIM_ARR. A counter clock later
//! it goes back to 0, where an LPTIM_ARR written with PRELOAD takes effect, and
//! where it stops in single mode. An LPTIM_CMP takes effect as it arrives, as
//! PRELOAD is for LPTIM_ARR alone (section 24.6.4).
//!
//! The output is high while the counter is above LPTIM_CMP, and WAVPOL inverts
//! it, also with the LPTIM off (section 24.3.8). In set-once mode (WAVE) it
//! stays high.
// Section 24.3.8 has the output reset "once a match occurs" between LPTIM_ARR
// and LPTIM_CNT, as RM0444 has it of the STM32G0, whose output stays set while
// the two are equal (see `microsim_stm32::lptim`). Only that gives the output
// at half the clock's frequency that the same section promises.
// TODO: measure on hardware: the output at LPTIM_ARR, what LPTIM_CNT reads after
// a single count, which is 0 as in section 24.3.7.1, and the delays of
// LPTIM_ARR and LPTIM_CMP.
//!
//! # The inputs
//!
//! The kernel clock samples Input1, Input2 and the trigger, which has to keep a
//! new level for as many samples as CKFLT or TRGFLT says (section 24.3.4).
//! Without a filter, any edge of a trigger counts. The counter starts two
//! counter clocks after it (section 24.3.6). The triggers are the pin ETR, the
//! RTC's alarms, the tamper flag and the comparators (section 24.6.4).
//!
//! In encoder mode the counter counts the active edges of Input1 and Input2
//! between 0 and LPTIM_ARR, up or down as the table of section 24.3.13 has it.
//! A change of the direction sets UP or DOWN. CMPM and ARRM are set as it
//! reaches their values from either side (section 24.5). An input faster than a
//! quarter of the kernel clock is a finding.
//!
//! With CKSEL set, all of the delays above are in active edges of Input1.
//!
//! LPTIM_OR selects between the pin and a comparator for Input1 and Input2.
//! Most pads that carry IN1 carry OUT too, on the same alternate function. The
//! LPTIM drives OUT whatever its mode, so that a signal from outside on such a
//! pad is a contention.
// TODO: check on hardware whether the pad is an input in encoder mode and with
// CKSEL set.
//!
//! # The interrupt
//!
//! A flag requests the interrupt from the cycle after it rises while its enable
//! is set. An enable set while the flag is already set does not request it
//! until the flag rises again (section 24.5). CMPM, ARRM, UP and DOWN also wake
//! the chip from Stop mode, through line 27 of EXTI for LPTIM1 and 28 for
//! LPTIM2 (section 10.2.4.3).
//!
//! In Stop mode the LPTIM runs on from the LSI, the LSE or Input1. It refuses
//! Stop mode while it uses PCLK, while a flag requests its interrupt, which
//! keeps the chip out of it, and with its line of EXTI masked while an
//! interrupt that wakes is enabled.
//!
//! # Findings
//!
//! - a second change of LPTIM_CFGR within three kernel clocks of the last
//!   (section 24.6.4)
//! - SNGSTRT or CNTSTRT within five kernel clocks of a change of TRIGEN
//!   (section 24.3.15)
//! - ENC cleared with UP or DOWN set, by section 4 of Puya's application note
//!   AN1112 V1.1
//!
//! # Not modelled, and a fault
//!
//! - CKPOL at 10, which the manual reserves, while its figure 24-6 and Puya's
//!   HAL have it for both edges
//! - EXTTRIGIE, whose flag LPTIM_ISR does not have, nor Puya's header
//! - RSTARE but with CKSEL set, as it may only reset the counter while no
//!   kernel clock runs (section 24.3.12.1)
//! - an encoder that counts down from 0 with a new LPTIM_ARR waiting
//! - Input1 and Input2 of the encoder changing at one edge of the kernel clock
//! - an LPTIM_ARR that is not above LPTIM_CMP while it counts (section 24.3.8)
//! - what the manual rules out, such as a write of LPTIM_ARR before the last
//!   one has arrived

use std::collections::BTreeMap;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::exti::DirectLine;
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::lptim::inputs::{Input, Passed, Role, Wanted};
use microsim_stm32::rtc::{ALARM_TRIGGERS, output};
use microsim_stm32::{Context, Direction, ModelledRegister, Names, PeripheralDescription, Shared};

use super::{ARRM, ARROK, CNTSTRT, COUNTRST, ENABLE, PRELOAD, PRESC, RSTARE, SNGSTRT, refused};
use crate::kernel::Kernel;
use crate::{Description, comp};

pub mod reg {
    pub use super::super::reg::*;

    pub const CMP: u32 = 0x14;
    pub const OR: u32 = 0x20;
}

// LPTIM_ISR, LPTIM_ICR and LPTIM_IER beside ARRM and ARROK (sections 24.6.1 to
// 24.6.3).
pub const CMPM: u32 = 1 << 0;
pub const CMPOK: u32 = 1 << 3;
pub const UP: u32 = 1 << 5;
pub const DOWN: u32 = 1 << 6;
const FLAGS: u32 = CMPM | ARRM | CMPOK | ARROK | UP | DOWN;
/// The flags that wake the chip (section 24.5).
const WAKES: u32 = CMPM | ARRM | UP | DOWN;
/// In LPTIM_IER alone.
const EXTTRIGIE: u32 = 1 << 2;

// LPTIM_CFGR beside PRESC and PRELOAD (section 24.6.4).
pub const CKSEL: u32 = 1 << 0;
pub const CKPOL: u32 = 0b11 << 1;
pub const CKFLT: u32 = 0b11 << 3;
pub const TRGFLT: u32 = 0b11 << 6;
pub const TRIGSEL: u32 = 0b111 << 13;
pub const TRIGEN: u32 = 0b11 << 17;
pub const WAVE: u32 = 1 << 20;
pub const WAVPOL: u32 = 1 << 21;
pub const ENC: u32 = 1 << 24;
const CFGR_BITS: u32 =
    CKSEL | CKPOL | CKFLT | TRGFLT | PRESC | TRIGSEL | TRIGEN | WAVE | WAVPOL | PRELOAD | ENC;

/// IN1 and IN2 of LPTIM_OR: bit 0 of each, and the lowest of the other two
/// (section 24.6.9).
const OR_FIELDS: [(u32, u32); 2] = [(0, 2), (1, 4)];

/// The clocks that ENABLE and a software start take, of the counter, and those
/// that a write and COUNTRST do, of the kernel.
const DELAY: u64 = 3;
/// The counter clocks between an external trigger and the start.
const TRIGGER_DELAY: u64 = 2;
/// The kernel clocks between two changes of LPTIM_CFGR, and from one of TRIGEN
/// until SNGSTRT or CNTSTRT.
const CFGR_SETTLES: u64 = 3;
const TRIGEN_SETTLES: u64 = 5;
/// The least kernel clocks in a period of an encoder's input.
const ENCODER_PERIOD: u64 = 4;

/// The registers of an LPTIM, with the reset values of section 24.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CMP", offset: reg::CMP, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(1) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "OR", offset: reg::OR, reset: Some(0) },
];

/// The signals between an LPTIM and the pins.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("IN1", Direction::In),
    ("IN2", Direction::In),
    ("ETR", Direction::In),
    ("OUT", Direction::Out),
];

/// Add an LPTIM of the PY32L090.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("an LPTIM has one interrupt") };
    // LPTIMxSEL in RCC_CCIPR, section 6.4.17, and the line, section 10.2.4.3.
    let (most, select, line) = match name.as_str() {
        "LPTIM1" => (u32::MAX, 16, 27),
        "LPTIM2" => (0xFFFF, 18, 28),
        _ => panic!("the PY32L090 has no {name}"),
    };
    let pins = [(Role::Input1, "IN1"), (Role::Input2, "IN2"), (Role::Trigger, "ETR")];
    let mut sources = BTreeMap::new();
    for (role, signal) in pins {
        sources.insert((role, 0), cx.signal(&format!("{name}_{signal}")));
    }
    let comparators = [0, 1].map(|which| cx.signal(comp::timer_input_of(which)));
    let triggers = [ALARM_TRIGGERS[0], ALARM_TRIGGERS[1], output::TAMPER_FLAGS];
    let triggers = triggers.map(|signal| cx.signal(signal)).into_iter().chain(comparators);
    sources.extend((1..).zip(triggers).map(|(select, net)| ((Role::Trigger, select), net)));
    for role in [Role::Input1, Role::Input2] {
        sources.extend((1..).zip(comparators).map(|(select, net)| ((role, select), net)));
    }
    let out = cx.signal(&format!("{name}_OUT"));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        line: DirectLine::new(line),
        most,
        select,
        sources,
        out: cx.sim.driver_add(out, Electrical::PLACEHOLDER),
        driven: None,
        isr: 0,
        ier: 0,
        muted: 0,
        raised_at: [0; 7],
        cfgr: 0,
        or: 0,
        rstare: false,
        settled: [Time::ZERO; 2],
        enabled: None,
        arr: 1,
        cmp: 0,
        arr_written: 1,
        cmp_written: 0,
        preload: None,
        arr_arrives: None,
        cmp_arrives: None,
        start: None,
        reset: None,
        run: None,
        high: false,
        inputs: Vec::new(),
        due: Vec::new(),
        armed: None,
        spent: false,
        phases: [false; 2],
        rises: [None; 2],
        up: true,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the output, again at each event, after a write, when an
/// input changes, and when the chip's clock changes, which moves the cycle at
/// which an edge of the kernel clock falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (wake, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.sync(bus) {
                bus.fault(fault);
                return (None, Vec::new());
            }
            regs.show(bus);
            regs.line.follow(regs.requests(WAKES, bus.cycle), bus);
            let inputs: Vec<_> = regs.inputs.iter().map(|input| input.net).collect();
            (regs.next_wake(bus), inputs)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let inputs = inputs.into_iter().map(|net| cx.changed(net));
        first(waits.chain(wake.map(|cycle| cx.until(cycle))).chain(inputs)).await;
    }
}

/// The kernel clock, whose edges count what happens.
#[derive(Clone, Copy)]
enum Clock {
    Internal(Kernel),
    /// Input1, by the number of its active edges so far.
    Input1(u64),
}

impl Clock {
    /// The last edge by the cycle being processed, if there was one.
    fn now(self, cx: &BusCx) -> Option<u64> {
        match self {
            Clock::Internal(kernel) => kernel.now(cx),
            Clock::Input1(edges) => Some(edges),
        }
    }

    /// The `n`th edge after the cycle being processed.
    fn after(self, n: u64, cx: &BusCx) -> u64 {
        match self {
            Clock::Internal(kernel) => kernel.after(n, cx),
            Clock::Input1(edges) => edges + n,
        }
    }

    /// The first edge after `time`, which samples what changed then.
    fn after_time(self, time: Time, cx: &BusCx) -> u64 {
        match self {
            Clock::Internal(kernel) => kernel.at_or_after(time + Time::from_ps(1), cx),
            Clock::Input1(edges) => edges + 1,
        }
    }

    /// The HCLK cycle at which the chip sees an edge. That of Input1 is seen as
    /// it comes.
    fn cycle_of(self, edge: u64, cx: &BusCx) -> Option<u64> {
        match self {
            Clock::Internal(kernel) => Some(kernel.cycle_of(edge, cx)),
            Clock::Input1(_) => None,
        }
    }

    fn hold(self, running: bool, cx: &mut BusCx) {
        if let Clock::Internal(kernel) = self {
            kernel.hold(running, cx);
        }
    }
}

/// The counter, while it runs.
#[derive(Clone, Copy)]
struct Run {
    /// The kernel edge at which it was 0.
    origin: u64,
    /// The counter in encoder mode, which the kernel clock does not step.
    stepped: Option<u32>,
    one_shot: bool,
    /// What has happened since it was 0: it reached LPTIM_CMP, passed it, and
    /// reached LPTIM_ARR.
    compared: bool,
    passed: bool,
    matched: bool,
}

impl Run {
    fn new(origin: u64, one_shot: bool, stepped: bool) -> Run {
        let stepped = stepped.then_some(0);
        Run { origin, stepped, one_shot, compared: false, passed: false, matched: false }
    }
}

/// What happens next. Of those at one edge, the first happens first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Event {
    /// The counter goes from LPTIM_ARR to 0.
    End,
    /// An input becomes high, or low, after its filter.
    Input(Role, bool),
    ArrArrives,
    CmpArrives,
    Reset,
    /// A start by software arrives.
    Start,
    /// The counter starts by an external trigger.
    Begin,
    Compare,
    Match,
    /// The counter passes LPTIM_CMP.
    Pass,
}

/// The registers and the counter. Edges are the kernel clock's.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The line in EXTI that wakes the chip.
    line: DirectLine,
    /// The most that the counter reaches.
    most: u32,
    /// The lowest bit of its field in RCC_CCIPR.
    select: u32,
    /// The nets that an input can follow, by the value that selects them.
    sources: BTreeMap<(Role, u32), NetId>,
    out: DriverId,
    /// What the output last drove: None before the first time.
    driven: Option<bool>,
    isr: u32,
    ier: u32,
    /// Enabled flags that request nothing until they rise again.
    muted: u32,
    /// The HCLK cycle at which each flag last rose, by bit.
    raised_at: [u64; 7],
    cfgr: u32,
    or: u32,
    rstare: bool,
    /// From when LPTIM_CFGR may change again, and from when a start may come.
    settled: [Time; 2],
    /// The kernel clock, and its edge from which the LPTIM is enabled, while
    /// ENABLE is set.
    enabled: Option<(Clock, u64)>,
    /// The values that the counter works with, and those last written.
    arr: u32,
    cmp: u32,
    arr_written: u32,
    cmp_written: u32,
    /// An LPTIM_ARR that has arrived with PRELOAD, for when the counter goes
    /// back to 0.
    preload: Option<u32>,
    /// The edges at which writes arrive.
    arr_arrives: Option<u64>,
    cmp_arrives: Option<u64>,
    /// A start on its way: its edge, and whether it is in single mode.
    start: Option<(u64, bool)>,
    /// COUNTRST on its way.
    reset: Option<u64>,
    run: Option<Run>,
    /// The output before WAVPOL.
    high: bool,
    /// The inputs in use while the LPTIM is enabled.
    inputs: Vec<Input>,
    /// What the inputs lead to, with the edges.
    due: Vec<(u64, Event)>,
    /// An external trigger may start the counter: whether in single mode.
    armed: Option<bool>,
    /// The one start of set-once mode has been.
    spent: bool,
    /// The encoder's inputs, the edges that sampled their last rises, and
    /// whether the counter last counted up.
    phases: [bool; 2],
    rises: [Option<u64>; 2],
    up: bool,
}

/// The field `mask` of `register`.
fn field(register: u32, mask: u32) -> u32 {
    (register & mask) >> mask.trailing_zeros()
}

impl Regs {
    /// Kernel edges per counter clock (section 24.3.5).
    fn prescaler(&self) -> u64 {
        1 << field(self.cfgr, PRESC)
    }

    /// The counter at the kernel edge `edge`, at or after the last event.
    fn count_at(&self, edge: u64) -> u32 {
        let since = |run: Run| ((edge - run.origin) / self.prescaler()) as u32;
        self.run.map_or(0, |run| run.stepped.unwrap_or_else(|| since(run)))
    }

    /// The edge at which what takes `clocks` to arrive does, sent now.
    fn arrival(&self, clocks: u64, cx: &BusCx) -> u64 {
        let (clock, from) = self.enabled.expect("enabled");
        clock.after(clocks, cx).max(from + clocks)
    }

    fn raise(&mut self, flag: u32, edge: u64, cx: &BusCx) {
        let (clock, _) = self.enabled.expect("enabled");
        self.isr |= flag;
        self.muted &= !flag;
        self.raised_at[flag.trailing_zeros() as usize] =
            clock.cycle_of(edge, cx).unwrap_or(cx.cycle);
    }

    /// Whether one of `flags` requests the interrupt at `cycle`.
    fn requests(&self, flags: u32, cycle: u64) -> bool {
        let requesting = self.isr & self.ier & !self.muted & flags;
        (0..7).any(|bit| requesting & 1 << bit != 0 && self.raised_at[bit] < cycle)
    }

    // ---- the inputs ----

    /// The source that LPTIM_OR selects for Input1 or Input2, by its index.
    fn input_source(or: u32, index: usize) -> u32 {
        let (from_comparator, which) = OR_FIELDS[index];
        if or >> from_comparator & 1 == 0 { 0 } else { 1 + (or >> which & 0b11) }
    }

    /// The inputs that the settings use.
    fn inputs_wanted(&self) -> Vec<Wanted> {
        let set = |bits: u32| self.cfgr & bits != 0;
        let mut roles = Vec::new();
        let filter = field(self.cfgr, CKFLT);
        if set(CKSEL | ENC) {
            roles.push((Role::Input1, Regs::input_source(self.or, 0), filter));
        }
        if set(ENC) {
            roles.push((Role::Input2, Regs::input_source(self.or, 1), filter));
        }
        if set(TRIGEN) {
            roles.push((Role::Trigger, field(self.cfgr, TRIGSEL), field(self.cfgr, TRGFLT)));
        }
        let wanted = roles.into_iter().map(|(role, select, filter)| Wanted {
            role,
            net: self.sources[&(role, select)],
            // A comparator that is off drives nothing.
            driven: select == 0,
            samples: 1 << filter,
        });
        wanted.collect()
    }

    /// An input has a new level at the kernel edge `edge`, after its filter.
    fn input_change(
        &mut self,
        role: Role,
        high: bool,
        edge: u64,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if role == Role::Trigger {
            // TRIGEN has 01 for rising and 10 for falling.
            if high == (field(self.cfgr, TRIGEN) == 0b01) {
                self.trigger(edge);
            }
            return Ok(());
        }
        let encoder = |event| matches!(event, Event::Input(Role::Input1 | Role::Input2, _));
        if self.due.iter().any(|&(at, event)| at == edge && encoder(event)) {
            return refused(
                "Input1 and Input2 of an LPTIM's encoder changing at one edge of its kernel \
                 clock, which gives no direction",
            );
        }
        let index = usize::from(role == Role::Input2);
        self.phases[index] = high;
        if high == (field(self.cfgr, CKPOL) == 0b00) {
            // The table of section 24.3.13.
            let up = (high == self.phases[1 - index]) == (role == Role::Input2);
            self.step(up, edge, cx)?;
        }
        Ok(())
    }

    /// An active edge of the external trigger at the kernel edge `edge`.
    fn trigger(&mut self, edge: u64) {
        let begins = self.due.iter().any(|&(_, event)| event == Event::Begin);
        // Section 24.3.6: one that comes while the timer runs is ignored.
        if self.armed.is_some() && self.run.is_none() && !begins && !self.spent {
            self.due.push((edge + TRIGGER_DELAY * self.prescaler(), Event::Begin));
        }
    }

    /// The encoder counts up or down.
    fn step(&mut self, up: bool, edge: u64, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some(Run { stepped: Some(count), .. }) = self.run else { return Ok(()) };
        if std::mem::replace(&mut self.up, up) != up {
            self.raise(if up { UP } else { DOWN }, edge, cx);
        }
        if up && count == self.arr {
            return self.end(edge, cx);
        }
        if !up && count == 0 && self.preload.is_some() {
            return refused("an LPTIM's encoder counting down from 0 with a new LPTIM_ARR waiting");
        }
        let count = match (up, count) {
            (true, _) => count + 1,
            (false, 0) => self.arr,
            (false, _) => count - 1,
        };
        self.run.as_mut().expect("running").stepped = Some(count);
        self.reached(count, edge, cx);
        Ok(())
    }

    /// The encoder's counter is at `count`.
    fn reached(&mut self, count: u32, edge: u64, cx: &BusCx) {
        if count == self.cmp {
            self.raise(CMPM, edge, cx);
        }
        if count == self.arr {
            self.raise(ARRM, edge, cx);
        }
        self.high = count > self.cmp || self.high && self.cfgr & WAVE != 0;
    }

    // ---- the counter ----

    /// The next event, and its edge.
    fn next_event(&self) -> Option<(u64, Event)> {
        let counting = self.run.filter(|run| run.stepped.is_none());
        let counting = counting.into_iter().flat_map(|run| {
            let tick = |count: u64| run.origin + count * self.prescaler();
            let (arr, cmp) = (u64::from(self.arr), u64::from(self.cmp));
            [
                (!run.compared).then(|| (tick(cmp), Event::Compare)),
                (!run.passed).then(|| (tick(cmp + 1), Event::Pass)),
                (!run.matched).then(|| (tick(arr), Event::Match)),
                Some((tick(arr + 1), Event::End)),
            ]
        });
        let sent = [
            self.arr_arrives.map(|at| (at, Event::ArrArrives)),
            self.cmp_arrives.map(|at| (at, Event::CmpArrives)),
            self.reset.map(|at| (at, Event::Reset)),
            self.start.map(|(at, _)| (at, Event::Start)),
        ];
        let due = self.due.iter().copied();
        counting.chain(sent).flatten().chain(due).min()
    }

    /// Catch up with every event by the cycle being processed.
    fn sync(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.enabled.is_none() {
            return Ok(());
        }
        let mut changes = Vec::new();
        for (index, input) in self.inputs.iter_mut().enumerate() {
            let new = input.changes(cx.time(), cx);
            changes.extend(new.into_iter().map(|(time, high)| (time, index, high)));
        }
        changes.sort();
        let mut passed = Vec::new();
        for (time, index, high) in changes {
            let (clock, _) = self.enabled.as_mut().expect("enabled");
            let role = self.inputs[index].role;
            if let Clock::Input1(edges) = clock
                && role == Role::Input1
            {
                if high == (field(self.cfgr, CKPOL) == 0b00) {
                    *edges += 1;
                    let last = *edges;
                    self.advance(last, &mut passed, cx)?;
                }
                continue;
            }
            let edge = clock.after_time(time, cx);
            if high && role != Role::Trigger {
                self.rise_check(index, edge, time, cx);
            }
            self.inputs[index].change(edge, high, &mut passed);
        }
        match self.enabled.expect("enabled").0.now(cx) {
            Some(last) => self.advance(last, &mut passed, cx),
            None => Ok(()),
        }
    }

    /// Section 24.3.13: the encoder's inputs may not be faster than a quarter
    /// of the kernel clock. The input `index` rises before the edge `edge`.
    fn rise_check(&mut self, index: usize, edge: u64, time: Time, cx: &mut BusCx) {
        let last = self.rises[index].replace(edge);
        if last.is_some_and(|last| edge < last + ENCODER_PERIOD) {
            let by = "an input of an LPTIM's encoder above a quarter of its kernel clock";
            cx.report(Finding::clock_frequency(self.inputs[index].net, time, by));
        }
    }

    /// Handle every event up to the kernel edge `last`, with what has `passed`
    /// the filters of the inputs.
    fn advance(
        &mut self,
        last: u64,
        passed: &mut Vec<Passed>,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        for input in &mut self.inputs {
            input.pass(last, passed);
        }
        let passed = passed.drain(..);
        self.due.extend(passed.map(|Passed { edge, role, high }| (edge, Event::Input(role, high))));
        while let Some((edge, event)) = self.next_event()
            && edge <= last
        {
            self.handle(edge, event, cx)?;
        }
        Ok(())
    }

    fn handle(&mut self, edge: u64, event: Event, cx: &BusCx) -> Result<(), PeripheralFault> {
        if let Some(index) = self.due.iter().position(|&due| due == (edge, event)) {
            self.due.remove(index);
        }
        match event {
            Event::End => self.end(edge, cx)?,
            Event::Input(role, high) => self.input_change(role, high, edge, cx)?,
            Event::ArrArrives => {
                self.arr_arrives = None;
                self.raise(ARROK, edge, cx);
                self.arr_take(edge)?;
            }
            Event::CmpArrives => {
                self.cmp_arrives = None;
                self.raise(CMPOK, edge, cx);
                self.cmp_take(edge)?;
            }
            Event::Reset => {
                self.reset = None;
                if let Some(run) = self.run {
                    self.begin(edge, run.one_shot, cx);
                }
            }
            Event::Start => {
                let (_, one_shot) = self.start.take().expect("a start is due");
                if self.cfgr & TRIGEN == 0 {
                    self.values_check()?;
                    self.begin(edge, one_shot, cx);
                } else {
                    (self.armed, self.spent) = (Some(one_shot), false);
                }
            }
            Event::Begin => {
                let one_shot = self.armed.expect("a trigger starts an LPTIM that is armed");
                // Figure 24-3: with WAVE, the triggers after the first are
                // discarded.
                self.spent = one_shot && self.cfgr & WAVE != 0;
                self.values_check()?;
                self.begin(edge, one_shot, cx);
            }
            Event::Compare => {
                self.raise(CMPM, edge, cx);
                self.run.as_mut().expect("running").compared = true;
            }
            Event::Match => {
                self.raise(ARRM, edge, cx);
                self.run.as_mut().expect("running").matched = true;
            }
            Event::Pass => {
                self.high = true;
                self.run.as_mut().expect("running").passed = true;
            }
        }
        Ok(())
    }

    /// The counter is at 0 and counts from there.
    fn begin(&mut self, edge: u64, one_shot: bool, cx: &BusCx) {
        self.lower();
        let stepped = self.cfgr & ENC != 0;
        self.run = Some(Run::new(edge, one_shot, stepped));
        if stepped {
            self.reached(0, edge, cx);
        }
    }

    /// The counter goes from LPTIM_ARR to 0, and stops there in single mode.
    fn end(&mut self, edge: u64, cx: &BusCx) -> Result<(), PeripheralFault> {
        let run = self.run.take().expect("running");
        self.arr = self.preload.take().unwrap_or(self.arr);
        self.lower();
        if !run.one_shot {
            self.values_check()?;
            self.begin(edge, false, cx);
        }
        Ok(())
    }

    /// The output goes back to its inactive level, but not in set-once mode.
    fn lower(&mut self) {
        self.high &= self.cfgr & WAVE != 0;
    }

    /// Section 24.3.8: the waveforms want an LPTIM_ARR above LPTIM_CMP.
    fn values_check(&self) -> Result<(), PeripheralFault> {
        if self.arr <= self.cmp {
            return refused("an LPTIM counting with LPTIM_ARR not above LPTIM_CMP");
        }
        Ok(())
    }

    /// Take the LPTIM_ARR that has arrived at `edge` (section 24.3.9).
    fn arr_take(&mut self, edge: u64) -> Result<(), PeripheralFault> {
        if self.run.is_some() && self.cfgr & PRELOAD != 0 {
            self.preload = Some(self.arr_written);
            return Ok(());
        }
        let count = self.count_at(edge);
        if self.arr_written < count {
            return refused("an LPTIM_ARR that LPTIM_CNT has passed, without PRELOAD");
        }
        self.arr = self.arr_written;
        if let Some(run) = &mut self.run {
            run.matched = false;
            self.values_check()?;
        }
        Ok(())
    }

    /// The same of LPTIM_CMP, which PRELOAD does not hold back.
    fn cmp_take(&mut self, edge: u64) -> Result<(), PeripheralFault> {
        let count = self.count_at(edge);
        self.cmp = self.cmp_written;
        if let Some(run) = &mut self.run {
            (run.compared, run.passed) = (self.cmp < count, self.cmp < count);
            self.high = self.cmp < count || self.high && self.cfgr & WAVE != 0;
            self.values_check()?;
        }
        Ok(())
    }

    // ---- what the rest of the chip sees ----

    /// Drive the output, and tell the gate what closing it does from now on.
    fn show(&mut self, cx: &mut BusCx) {
        let level = self.high != (self.cfgr & WAVPOL != 0);
        if self.driven.replace(level) != Some(level) {
            cx.drive(self.out, if level { Drive::High } else { Drive::Low });
        }
        let hold = match self.enabled {
            None => Hold::Idle,
            Some((Clock::Input1(_) | Clock::Internal(Kernel::Lsi | Kernel::Lse), _)) => {
                Hold::Unstoppable("stopping the clock of an LPTIM that is on, on another than PCLK")
            }
            Some(_) if !self.inputs.is_empty() => {
                Hold::Unstoppable("stopping the clock of an LPTIM that is on and uses an input")
            }
            Some((Clock::Internal(Kernel::Pclk { divider: 2.., .. }), _)) => Hold::Unstoppable(
                "stopping the clock of an LPTIM that is on, with an APB prescaler above 1",
            ),
            Some(_) if self.next_event().is_none() => Hold::Idle,
            Some(_) => Hold::Working("an LPTIM"),
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    /// When to wake next: at the next event, and at the cycle after a flag
    /// rose, when it requests the interrupt.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let filters = self.inputs.iter().filter_map(Input::due);
        let edge = self.next_event().map(|(edge, _)| edge).into_iter().chain(filters).min();
        let event = edge.zip(self.enabled).and_then(|(edge, (clock, _))| clock.cycle_of(edge, cx));
        let requests = self.raised_at.iter().map(|at| at + 1).filter(|&cycle| cycle > cx.cycle);
        event.into_iter().chain(requests).min()
    }

    /// Refuse Stop mode if it stops the counter, or if the interrupt could not
    /// wake the chip (section 24.4).
    fn stop(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.sync(cx)?;
        if self.isr & self.ier & !self.muted != 0 {
            return refused(
                "Stop mode with a flag of LPTIM_ISR set that requests its interrupt, which keeps \
                 the chip out of it",
            );
        }
        let Some((clock, _)) = self.enabled else { return Ok(()) };
        let waits = self.next_event().is_some() || !self.inputs.is_empty();
        if waits && matches!(clock, Clock::Internal(Kernel::Pclk { .. })) {
            return refused("Stop mode while an LPTIM uses PCLK, which it stops");
        }
        let arrives = [(self.arr_arrives, ARROK), (self.cmp_arrives, CMPOK)];
        if arrives.iter().any(|&(at, flag)| at.is_some() && self.ier & flag != 0) {
            return refused(
                "Stop mode with the interrupt of ARROK or CMPOK of an LPTIM to come, which does \
                 not wake the chip",
            );
        }
        if waits && self.ier & WAKES != 0 && !self.line.wakes(cx) {
            return refused(
                "Stop mode with an interrupt of an LPTIM on and its line of EXTI masked in \
                 EXTI_IMR and EXTI_EMR, so that it does not wake the chip",
            );
        }
        Ok(())
    }

    // ---- registers ----

    /// The clock that the settings select, from the cycle being processed.
    fn clock(&self, cx: &BusCx) -> Result<Clock, PeripheralFault> {
        if self.cfgr & CKSEL != 0 {
            return Ok(Clock::Input1(0));
        }
        let kernel = match cx.shared::<Shared>().ccipr >> self.select & 0b11 {
            0b00 => Kernel::pclk(cx),
            0b01 => Kernel::Lsi,
            0b11 => Kernel::Lse,
            _ => unreachable!("RCC refuses the reserved value"),
        };
        if !kernel.is_running(cx) {
            return refused("enabling an LPTIM while the oscillator that clocks it is off");
        }
        Ok(Clock::Internal(kernel))
    }

    /// Section 24.6.4.
    fn cfgr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let set = |bits: u32| value & bits != 0;
        if set(!CFGR_BITS) {
            return refused("a reserved bit of LPTIM_CFGR");
        }
        if field(value, CKPOL) > 0b01 {
            return refused("LPTIM_CFGR CKPOL at 10 or 11, which the manual reserves");
        }
        if field(value, TRIGEN) == 0b11 {
            return refused("LPTIM_CFGR TRIGEN at 11, which the manual reserves");
        }
        if set(TRIGEN) && field(value, TRIGSEL) > 5 {
            return refused("a reserved trigger of an LPTIM (LPTIM_CFGR TRIGSEL)");
        }
        // Section 24.3.4.
        if set(CKSEL) && set(CKFLT | TRGFLT) {
            return refused("a filter of an LPTIM without an internal clock (LPTIM_CFGR CKSEL)");
        }
        // Section 24.3.13.
        if set(ENC) && set(CKSEL | PRESC) {
            return refused("the encoder mode of an LPTIM with LPTIM_CFGR's CKSEL or PRESC");
        }
        let changed = value ^ self.cfgr;
        if changed == 0 {
            return Ok(());
        }
        // Section 24.3.11.
        if self.enabled.is_some() {
            return refused("changing LPTIM_CFGR while ENABLE is set");
        }
        if cx.time() < self.settled[0] {
            let by = "LPTIM_CFGR, changed again within 3 kernel clocks";
            cx.report(Finding::busy(cx.time(), by));
        }
        // AN1112 V1.1 section 4.
        if changed & !value & ENC != 0 && self.isr & (UP | DOWN) != 0 {
            let by = "leaving an LPTIM's encoder mode with UP or DOWN set (AN1112 section 4)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.cfgr = value;
        if let Ok(Clock::Internal(kernel)) = self.clock(cx) {
            let time = |clocks: u64| {
                let cycle = kernel.cycle_of(kernel.after(clocks, cx), cx);
                cx.clock.time_of_edge(cycle)
            };
            self.settled[0] = time(CFGR_SETTLES);
            if changed & TRIGEN != 0 {
                self.settled[1] = time(TRIGEN_SETTLES);
            }
        }
        Ok(())
    }

    fn cr(&self) -> u32 {
        let bit = |on: bool, bit: u32| if on { bit } else { 0 };
        let start = self.start.map_or(0, |(_, single)| if single { SNGSTRT } else { CNTSTRT });
        bit(self.enabled.is_some(), ENABLE)
            | start
            | bit(self.reset.is_some(), COUNTRST)
            | bit(self.rstare, RSTARE)
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(ENABLE | SNGSTRT | CNTSTRT | COUNTRST | RSTARE) != 0 {
            return refused("a reserved bit of LPTIM_CR");
        }
        let starts = value & (SNGSTRT | CNTSTRT);
        match (self.enabled, value & ENABLE != 0) {
            (None, _) if value & (COUNTRST | RSTARE) != 0 => {
                refused("setting LPTIM_CR's COUNTRST or RSTARE while ENABLE is clear")
            }
            // Section 24.3.6: while the timer is off, hardware discards a write
            // of SNGSTRT and CNTSTRT.
            (None, false) => Ok(()),
            (None, true) if starts != 0 => refused("setting LPTIM_CR's ENABLE and a start at once"),
            (None, true) => self.enable(cx),
            (Some((clock, _)), false) => {
                if self.arr_arrives.is_some() || self.cmp_arrives.is_some() {
                    return refused(
                        "clearing ENABLE before a write of LPTIM_ARR or LPTIM_CMP has arrived",
                    );
                }
                self.arr = self.preload.take().unwrap_or(self.arr);
                (self.enabled, self.start, self.reset, self.run) = (None, None, None, None);
                (self.high, self.rstare, self.armed) = (false, false, None);
                (self.spent, self.up, self.rises) = (false, true, [None; 2]);
                self.inputs.clear();
                self.due.clear();
                clock.hold(false, cx);
                Ok(())
            }
            (Some(_), true) => self.command(value, cx),
        }
    }

    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let clock = self.clock(cx)?;
        self.enabled = Some((clock, clock.after(DELAY * self.prescaler(), cx)));
        clock.hold(true, cx);
        let wanted = self.inputs_wanted().into_iter();
        self.inputs = wanted.map(|wanted| Input::new(wanted, cx)).collect();
        for input in &self.inputs {
            match input.role {
                Role::Input1 => self.phases[0] = input.is_high(),
                Role::Input2 => self.phases[1] = input.is_high(),
                _ => {}
            }
        }
        Ok(())
    }

    /// LPTIM_CR written while ENABLE is set and stays so.
    fn command(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // What a read-modify-write writes back is not set again.
        let new = value & !self.cr();
        let starts = new & (SNGSTRT | CNTSTRT);
        if starts == SNGSTRT | CNTSTRT {
            return refused("setting SNGSTRT and CNTSTRT of LPTIM_CR at once");
        }
        if value & COUNTRST != 0 && self.reset.is_some() {
            return refused("setting LPTIM_CR's COUNTRST before the last reset has arrived");
        }
        if value & RSTARE != 0 && self.cfgr & CKSEL == 0 {
            return refused(
                "LPTIM_CR RSTARE with a kernel clock that runs, which the manual rules out",
            );
        }
        let single = starts == SNGSTRT;
        if single && self.cfgr & ENC != 0 {
            // Section 24.3.13: it must be in continuous mode.
            return refused("the encoder mode of an LPTIM in single mode (LPTIM_CR SNGSTRT)");
        }
        if starts != 0 && cx.time() < self.settled[1] {
            let by = "an LPTIM started within 5 kernel clocks of a change of LPTIM_CFGR's TRIGEN";
            cx.report(Finding::busy(cx.time(), by));
        }
        self.rstare = value & RSTARE != 0;
        if new & COUNTRST != 0 {
            self.reset = Some(self.arrival(DELAY, cx));
        }
        if starts != 0 {
            if let Some(run) = &mut self.run {
                // Section 24.3.7.2: the mode changes on the fly.
                run.one_shot = single;
                self.armed = self.armed.map(|_| single);
            } else {
                let on_its_way = self.start.map(|(at, _)| at);
                let clocks = DELAY * self.prescaler();
                self.start = Some((on_its_way.unwrap_or_else(|| self.arrival(clocks, cx)), single));
            }
        }
        Ok(())
    }

    /// A write of LPTIM_ARR or LPTIM_CMP, whose last one arrives at `arrives`.
    fn send(&self, value: u32, arrives: Option<u64>, cx: &BusCx) -> Result<u64, PeripheralFault> {
        if value > self.most {
            return refused("a reserved bit of LPTIM_ARR or LPTIM_CMP");
        }
        // Sections 24.6.6 and 24.6.7: they can only change while the LPTIM is
        // enabled.
        if self.enabled.is_none() {
            return refused("writing LPTIM_ARR or LPTIM_CMP while ENABLE is clear");
        }
        // Section 24.3.9: that has unpredictable results.
        if arrives.is_some() {
            return refused(
                "writing LPTIM_ARR or LPTIM_CMP before the last write to it has arrived (ARROK \
                 and CMPOK)",
            );
        }
        Ok(self.arrival(DELAY, cx))
    }

    /// LPTIM_CNT, which a read resets with RSTARE.
    fn cnt_read(&mut self, cx: &BusCx) -> u32 {
        let now = self.enabled.and_then(|(clock, _)| clock.now(cx));
        let Some((edge, run)) = now.zip(self.run) else { return 0 };
        let count = self.count_at(edge);
        if self.rstare {
            self.begin(edge, run.one_shot, cx);
        }
        count
    }

    fn or_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !0b11_1111 != 0 {
            return refused("a reserved bit of LPTIM_OR");
        }
        if [0, 1].iter().any(|&index| Regs::input_source(value, index) > 2) {
            return refused("a reserved input of an LPTIM (LPTIM_OR)");
        }
        if self.enabled.is_some() && value != self.or {
            return refused("changing LPTIM_OR while ENABLE is set");
        }
        self.or = value;
        Ok(())
    }

    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an LPTIM with its clock disabled in RCC_APBENR1");
        }
        if size != Size::Word {
            return refused("an access to an LPTIM narrower than a word");
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        Ok(match addr - self.base {
            reg::ISR => self.isr,
            // Write-only.
            reg::ICR => 0,
            reg::IER => self.ier,
            reg::CFGR => self.cfgr,
            reg::CR => self.cr(),
            reg::CMP => self.cmp_written,
            reg::ARR => self.arr_written,
            reg::CNT => self.cnt_read(cx),
            reg::OR => self.or,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        match addr - self.base {
            // Read-only.
            reg::ISR | reg::CNT => {}
            reg::ICR if value & !FLAGS != 0 => return refused("a reserved bit of LPTIM_ICR"),
            reg::ICR => self.isr &= !value,
            reg::IER if value & EXTTRIGIE != 0 => {
                return refused("LPTIM_IER EXTTRIGIE, whose flag LPTIM_ISR does not have");
            }
            reg::IER if value & !FLAGS != 0 => return refused("a reserved bit of LPTIM_IER"),
            // Section 24.3.11.
            reg::IER if self.enabled.is_some() && value != self.ier => {
                return refused("changing LPTIM_IER while ENABLE is set");
            }
            reg::IER => {
                // Section 24.5.
                self.muted = (self.muted | !self.ier & self.isr) & value;
                self.ier = value;
            }
            reg::CFGR => self.cfgr_write(value, cx)?,
            reg::CR => self.cr_write(value, cx)?,
            reg::CMP => {
                self.cmp_arrives = Some(self.send(value, self.cmp_arrives, cx)?);
                self.cmp_written = value;
            }
            reg::ARR => {
                self.arr_arrives = Some(self.send(value, self.arr_arrives, cx)?);
                self.arr_written = value;
            }
            reg::OR => self.or_write(value)?,
            offset => return Err(self.names.no_model(offset)),
        }
        self.show(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        if self.requests(FLAGS, cycle) { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        // Standby mode resets it (section 24.4).
        if mode.is_some() && cx.shared::<Shared>().standby.is_none() {
            self.stop(cx)?;
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some((clock, _)) = self.enabled {
            clock.hold(false, cx);
        }
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
