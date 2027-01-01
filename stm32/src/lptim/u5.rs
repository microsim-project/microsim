//! The low-power timers LPTIM1 to LPTIM4 of the STM32U5: RM0456 rev 7 chapter
//! 58.
//!
//! Those of the STM32G0 with a repetition counter, an update event, and a write
//! of the interrupt enables that takes its time to arrive. LPTIM1 to LPTIM3
//! have two channels, each with a compare register and an output of its own,
//! the signals `<name>_CH1` and `<name>_CH2`. LPTIM4 has the single output
//! `<name>_OUT` (table 599).
//!
//! # Timing model
//!
//! The kernel clock is the one that RCC selects: the LSI, the HSI16, the LSE,
//! or PCLK1 for LPTIM2 and MSIK for the others, as after a reset. The model
//! counts its edges, and what an edge does shows at the first edge of HCLK at
//! or after it. The counter clock is the
//! kernel clock divided by PRESC (section 58.4.6). The LPTIM is enabled two
//! counter clocks after ENABLE is set (section 58.4.13).
//!
//! What the registers send to the kernel arrives at the third kernel edge after
//! the write: a software start (section 58.4.7), COUNTRST (section 58.4.14) and
//! a write of LPTIM_ARR, LPTIM_CCRx, LPTIM_RCR or LPTIM_DIER, which sets its OK
//! flag when it arrives. None arrives before the LPTIM is enabled. LPTIM_RCR
//! takes "four APB clock cycles plus three LPTIM kernel clock cycles" (section
//! 58.4.16).
// TODO: measure on hardware: the delay of LPTIM_ARR, LPTIM_CCRx and LPTIM_DIER,
// which the manual does not give. The model takes that of the STM32G071, where
// ARROK and CMPOK rise at the third kernel edge.
//!
//! The counter goes from 0 to LPTIM_ARR. "The compare match, auto-reload match,
//! and the update event flags are set one LPTIM counter cycle later after the
//! corresponding event", as is the output (section 58.4.19): CCxIF and OCxREF
//! rise when the counter leaves LPTIM_CCRx, and ARRM is set and OCxREF falls
//! when it leaves LPTIM_ARR for 0. If the repetition counter is at 0 there,
//! that is an update event: it sets UE, loads the repetition counter from
//! LPTIM_RCR, takes what was written with PRELOAD set, and stops the counter in
//! one-shot mode. Otherwise the repetition counter goes down by 1.
//!
//! Without PRELOAD, or while the counter stands, a write takes effect when it
//! arrives. A new LPTIM_CCRx may then change OCxREF at once (section 58.4.19).
//! In set-once mode (WAVE), OCxREF stays high once it is (section 58.4.10).
//!
//! An output of a channel follows OCxREF, inverted by CCxP, while CCxE is set,
//! and is not driven otherwise. LPTIM4's follows its comparison, inverted by
//! WAVPOL.
// TODO: measure on hardware: what the pin of a channel does with CCxE clear. The
// manual has "Off - OC1 is not active".
//!
//! Changing a bit of LPTIM_DIER clears its flag in LPTIM_ISR (ES0587 rev 6
//! section 2.12.3), when the write arrives.
//!
//! In Stop 0 to Stop 2, an LPTIM on the LSI or the LSE counts on, and its
//! interrupt wakes the chip (table 614). LPTIM2 has to be disabled before Stop
//! 2, and every LPTIM before Stop 3 (table 100). For the others to wake the
//! chip, RCC_SRDAMR's LPTIMxAMEN has to be set (section 11.8.45).
//!
//! # The inputs
//!
//! An external trigger is detected at the first kernel edge after its edge, or
//! at the last sample that its filter wants, and sets EXTTRIG there. The
//! counter starts two counter clocks later (section 58.4.7). The triggers are
//! the pin ETR, the RTC's alarms and the transfer complete events of the DMAs
//! (table 604).
//!
//! With COUNTMODE set, or in encoder mode, the counter counts at the kernel
//! edge that samples Input1 or Input2 with the new level, or with the last
//! sample that the filter wants. The flags and the output are those of the
//! counter as above, a count after the match. The encoder's also change as it
//! counts down, and it goes from 0 to LPTIM_ARR.
// TODO: measure on hardware: how many kernel edges after an edge of Input1 the
// counter counts; whether EXTTRIG is set by a trigger before SNGSTRT or CNTSTRT
// is (the model: yes); whether UP is set as an encoder starts to count up (the
// model: no); and the flags of an encoder that counts down.
//!
//! With CKSEL set, the active edges of Input1 are the kernel clock, whose
//! delays above lose "the first five active edges" (section 58.4.12). No other
//! clock is needed, in Stop 0 to Stop 2 either.
//!
//! An input capture takes the count that the counter had at the input's edge
//! plus the latency of table 613, once the counter has that.
//!
//! # The DMA requests
//!
//! With CCxDE set, a capture requests the DMA until LPTIM_CCRx is read, and
//! with UEDE set an update event does until LPTIM_ARR is written (section
//! 58.4.21). The latter is a request for a block, which the DMA has to be set
//! up for.
//!
//! # Not modelled, and a fault
//!
//! - the triggers from TAMP
//! - the filters of the inputs of an LPTIM clocked by Input1
//! - an update event of an encoder that counts down from 0, which the manual
//!   does not describe, and Input1 and Input2 changing at once
//! - Stop mode while it is enabled on another clock than the LSI, the LSE and
//!   Input1
//! - Stop mode with a bit of LPTIM_DIER set and LPTIMxAMEN clear
//! - RSTARE, which "must be triggered within a timeframe in which no LPTIM core
//!   clock is provided" (section 58.4.14)
//! - LPTIM_RCR written without PRELOAD while the counter runs, of which the
//!   manual does not say whether it changes the repetition counter at once
//! - one-shot counting that may miss flags by ES0587 rev 6 section 2.12.2
//!
//! ES0587 rev 6 section 2.12.1 has clearing ENABLE "within a
//! small time window around one LPTIM interrupt occurrence" keep the chip out
//! of Stop mode. It does not say how small, and the model has none.

use std::collections::BTreeMap;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::inputs::{Input, Passed, Role, Wanted};
use super::{
    ARRM, ARROK, CKPOL, CKSEL, CNTSTRT, COUNTMODE, COUNTRST, ENABLE, ENC, EXTTRIG, INTERNAL,
    PRELOAD, PRESC, RSTARE, SNGSTRT, TIMOUT, TRIGEN, WAVE, WAVPOL,
};
use crate::clocks::Apb;
use crate::comp::{COMP1, COMP2};
use crate::gate::{Gate, Hold};
use crate::oscillator::Oscillator;
use crate::rcc::u5::kernels::{self, Selection, Source};
use crate::rtc::ALARM_TRIGGERS;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    dmamux, input_signal, mco,
};

pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const ICR: u32 = 0x04;
    pub const DIER: u32 = 0x08;
    pub const CFGR: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const CCR1: u32 = 0x14;
    pub const ARR: u32 = 0x18;
    pub const CNT: u32 = 0x1C;
    pub const CFGR2: u32 = 0x24;
    pub const RCR: u32 = 0x28;
    pub const CCMR1: u32 = 0x2C;
    pub const CCR2: u32 = 0x34;
}

// LPTIM_ISR, LPTIM_ICR and LPTIM_DIER (sections 58.7.1 to 58.7.9), in output
// compare mode, beside those that the STM32G0 has.
pub const CC1IF: u32 = 1 << 0;
pub const CMP1OK: u32 = 1 << 3;
/// Of the encoder.
pub const UP: u32 = 1 << 5;
pub const DOWN: u32 = 1 << 6;
pub const UE: u32 = 1 << 7;
pub const REPOK: u32 = 1 << 8;
pub const CC2IF: u32 = 1 << 9;
pub const CMP2OK: u32 = 1 << 19;
/// It has no enable in LPTIM_DIER.
pub const DIEROK: u32 = 1 << 24;
/// Of input capture.
pub const CC1OF: u32 = 1 << 12;
pub const CC2OF: u32 = 1 << 13;
/// The enables of the DMA requests, in LPTIM_DIER only.
pub const CC1DE: u32 = 1 << 16;
pub const UEDE: u32 = 1 << 23;
pub const CC2DE: u32 = 1 << 25;

/// PWR_CR1's LPMS for Stop 2 mode.
const STOP_2: u32 = 0b010;

// LPTIM_CFGR's fields beside those that the STM32G0's model uses (section
// 58.7.10), by their lowest bits.
const CKFLT: u32 = 3;
const TRGFLT: u32 = 6;
const TRIGSEL: u32 = 13;

/// LPTIM_CFGR's bits but ENC and WAVPOL (section 58.7.10).
const CFGR_BITS: u32 = 0x00DE_EEDF;

// LPTIM_CCMR1 (section 58.7.17), for channel 1. Channel 2's are 16 bits up.
pub const CC1SEL: u32 = 1 << 0;
pub const CC1E: u32 = 1 << 1;
pub const CC1P: u32 = 1 << 2;
/// CC1P as a field, of two bits for an input.
const IC1P: u32 = 0b11 << 2;
pub const IC1PSC: u32 = 0b11 << 8;
pub const IC1F: u32 = 0b11 << 12;

/// The latency of an input capture in counter clocks, by PRESC and ICxF: table
/// 613.
const CAPTURE_LATENCY: [[u64; 4]; 8] =
    [[2, 7, 9, 13], [3, 5, 6, 8], [2, 3, 4, 5], [2, 2, 3, 3], [2; 4], [2; 4], [2; 4], [2; 4]];

/// The triggers with a model but the pin: the LPTIM, TRIGSEL and the signal
/// (table 604). Each has the RTC's alarms as triggers 1 and 2 too.
const TRIGGERS: &[(&str, u32, &str)] = &[
    ("LPTIM1", 5, "LPDMA1_CH2_TC"),
    ("LPTIM2", 4, "GPDMA1_CH0_TC"),
    ("LPTIM2", 5, "GPDMA1_CH4_TC"),
    ("LPTIM3", 4, "LPDMA1_CH1_TC"),
    ("LPTIM4", 3, "LPDMA1_CH0_TC"),
];

/// The clocks that channel 2 can capture: the LPTIM, IC2SEL and the signal
/// (tables 608 to 610).
///
/// Section 16.3.7 has the MSI's at LPTIM3 instead, whose table has them as
/// reserved. The model follows the table.
const CLOCK_CAPTURES: &[(&str, u32, &str)] = &[
    ("LPTIM1", 1, mco::LSI),
    ("LPTIM1", 2, mco::LSE),
    ("LPTIM2", 1, mco::HSI_256),
    ("LPTIM2", 2, mco::MSI_1024),
    ("LPTIM2", 3, mco::MSI_4),
];

/// The registers that every LPTIM has.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(1) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
];

/// The signals between the LPTIMs and the pins.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("OUT", Direction::Out),
    ("IN1", Direction::In),
    ("IN2", Direction::In),
    ("ETR", Direction::In),
];

/// Whether the LPTIM `name` has the encoder and with it Input2 (table 599).
fn has_encoder(name: &str) -> bool {
    matches!(name, "LPTIM1" | "LPTIM2")
}

/// Add an LPTIM of the STM32U5.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("an LPTIM has one interrupt") };
    let signals: &[&str] = if name == "LPTIM4" { &["OUT"] } else { &["CH1", "CH2"] };
    let outputs = signals.iter().map(|signal| {
        let net = cx.signal(&format!("{name}_{signal}"));
        Output { driver: cx.sim.driver_add(net, INTERNAL), driven: None }
    });
    let outputs = outputs.collect();
    let mut pins = vec![(Role::Input1, "IN1".to_owned()), (Role::Trigger, "ETR".to_owned())];
    if has_encoder(name) {
        pins.push((Role::Input2, "IN2".to_owned()));
    }
    if name != "LPTIM4" {
        pins.push((Role::Capture(0), input_signal("CH1")));
        pins.push((Role::Capture(1), input_signal("CH2")));
    }
    let pins = pins.into_iter();
    let pins = pins.map(|(role, signal)| ((role, 0), cx.signal(&format!("{name}_{signal}"))));
    let mut sources: BTreeMap<_, _> = pins.collect();
    // Tables 604 to 607. LPTIM4 has no captures.
    sources.insert((Role::Trigger, 6), cx.signal(COMP1));
    sources.insert((Role::Input1, 1), cx.signal(COMP1));
    if name != "LPTIM4" {
        sources.insert((Role::Capture(0), 1), cx.signal(COMP1));
    }
    if let Some(second) = cx.signal_of_chip(COMP2) {
        sources.insert((Role::Trigger, 7), second);
        if has_encoder(name) {
            sources.insert((Role::Input2, 1), second);
        }
        if name != "LPTIM4" {
            sources.insert((Role::Capture(0), 2), second);
        }
    }
    for (select, signal) in (1..).zip(ALARM_TRIGGERS) {
        sources.insert((Role::Trigger, select), cx.signal(signal));
    }
    for (_, select, signal) in TRIGGERS.iter().filter(|(lptim, ..)| lptim == name) {
        sources.insert((Role::Trigger, *select), cx.signal(signal));
    }
    for (_, select, signal) in CLOCK_CAPTURES.iter().filter(|(lptim, ..)| lptim == name) {
        sources.insert((Role::Capture(1), *select), cx.signal(signal));
    }
    let apb = crate::clocks::apb_of(chip, name).expect("an LPTIM is on an APB");
    let mut regs = Regs::new(description, irq, apb, cx.gate(name), outputs, sources);
    if name != "LPTIM4" {
        let requests = [("IC1", CC1IF, CC1DE), ("IC2", CC2IF, CC2DE), ("UE", UE, UEDE)];
        regs.requests = requests
            .map(|(source, flag, enable)| {
                let net = cx.signal(&dmamux::request_of(name, source));
                let driver = cx.sim.driver_add(net, INTERNAL);
                Request { flag, enable, driver, made: false, driven: None }
            })
            .to_vec();
    }
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the outputs, again at each event, whenever a register is
/// written or an input changes, and when the chip's clock changes, which moves
/// the cycle at which an edge of the kernel clock falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (wake, inputs) = cx.access(|regs, bus| {
            if let Err(fault) = regs.sync(bus) {
                bus.fault(fault);
            }
            regs.show(bus);
            let inputs: Vec<_> = regs.inputs.iter().map(|input| input.net).collect();
            (regs.next_wake(bus), inputs)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let inputs = inputs.into_iter().map(|net| cx.changed(net));
        first(waits.chain(wake.map(|cycle| cx.until(cycle))).chain(inputs)).await;
    }
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The kernel clock.
#[derive(Clone)]
enum Kernel {
    /// PCLK, by its HCLK cycles. Its edges are at the multiples of them.
    Pclk(u64),
    Own(Source, Oscillator),
    /// Input1, by the number of its active edges so far.
    Input1(u64),
}

impl Kernel {
    /// The first edge after the edge `cycle` of HCLK.
    fn after(&self, cycle: u64, cx: &BusCx) -> u64 {
        match self {
            Kernel::Pclk(divider) => cycle / divider + 1,
            Kernel::Own(_, clock) => {
                clock.edge_at_or_before(cx.clock.time_of_edge(cycle)).map_or(0, |edge| edge + 1)
            }
            Kernel::Input1(edges) => edges + 1,
        }
    }

    /// The first edge after `time`, which is not in the future.
    fn after_time(&self, time: Time, cx: &BusCx) -> u64 {
        match self {
            Kernel::Pclk(_) => {
                let cycle = cx.clock.edge_at_or_after(time);
                let before = u64::from(cx.clock.time_of_edge(cycle) > time);
                self.after(cycle - before, cx)
            }
            Kernel::Own(_, clock) => clock.edge_at_or_before(time).map_or(0, |edge| edge + 1),
            Kernel::Input1(edges) => edges + 1,
        }
    }

    /// The first edge of HCLK at or after the edge `edge`, if that is known.
    fn cycle(&self, edge: u64, cx: &BusCx) -> Option<u64> {
        match self {
            Kernel::Pclk(divider) => Some(edge * divider),
            Kernel::Own(_, clock) => {
                let time = clock.edge(edge).expect("RCC keeps the clock on");
                Some(cx.clock.edge_at_or_after(time))
            }
            Kernel::Input1(_) => None,
        }
    }
}

/// A register whose writes take their time to arrive at the kernel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Value {
    Arr,
    /// LPTIM_CCR1 or LPTIM_CCR2, by its index.
    Ccr(usize),
    Rcr,
    Dier,
}

impl Value {
    /// The flag that says that a write has arrived.
    fn ok(self) -> u32 {
        match self {
            Value::Arr => ARROK,
            Value::Ccr(0) => CMP1OK,
            Value::Ccr(_) => CMP2OK,
            Value::Rcr => REPOK,
            Value::Dier => DIEROK,
        }
    }

    /// The faults of a reserved bit, of a write while ENABLE is clear, and of
    /// one before the last has arrived.
    fn faults(self) -> [&'static str; 3] {
        match self {
            Value::Arr => [
                "a reserved bit of LPTIM_ARR",
                "writing LPTIM_ARR while ENABLE is clear",
                "writing LPTIM_ARR before the last write to it has arrived (ARROK)",
            ],
            Value::Ccr(_) => [
                "a reserved bit of LPTIM_CCRx",
                "writing LPTIM_CCRx while ENABLE is clear",
                "writing LPTIM_CCRx before the last write to it has arrived (CMPxOK)",
            ],
            Value::Rcr => [
                "a reserved bit of LPTIM_RCR",
                "writing LPTIM_RCR while ENABLE is clear",
                "writing LPTIM_RCR before the last write to it has arrived (REPOK)",
            ],
            Value::Dier => [
                "a reserved bit of LPTIM_DIER",
                "writing LPTIM_DIER while ENABLE is clear",
                "writing LPTIM_DIER before the last write to it has arrived (DIEROK)",
            ],
        }
    }
}

/// A write on its way to the kernel.
#[derive(Clone, Copy, Debug)]
struct Pending {
    register: Value,
    value: u32,
    /// The kernel edge at which it arrives.
    edge: u64,
}

/// The values that the counter works with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Values {
    arr: u32,
    ccr: [u32; 2],
    rcr: u32,
}

impl Values {
    /// Section 58.7.13: ARR resets to 1.
    const RESET: Values = Values { arr: 1, ccr: [0; 2], rcr: 0 };

    fn set(&mut self, register: Value, value: u32) {
        match register {
            Value::Arr => self.arr = value,
            Value::Ccr(index) => self.ccr[index] = value,
            Value::Rcr => self.rcr = value,
            Value::Dier => unreachable!("the counter does not use LPTIM_DIER"),
        }
    }
}

/// The counter, while it runs.
#[derive(Clone, Copy, Debug)]
struct Run {
    /// The kernel edge at which the counter was last 0.
    origin: u64,
    /// The counter, if it counts the edges of inputs that the kernel clock
    /// samples.
    stepped: Option<u32>,
    one_shot: bool,
    /// The repetition counter.
    repetitions: u32,
    /// The kernel edges at which the comparisons next set CCxIF, if they do in
    /// this period.
    compares: [Option<u64>; 2],
}

/// What happens next. Of what falls on one edge, the first here comes first.
///
/// A write that arrives as the counter overflows comes after that, so with
/// PRELOAD it waits for the next update event.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Event {
    Compare(usize),
    Overflow,
    /// An input becomes high, or low, after its filter.
    Input(Role, bool),
    /// The counter starts by an external trigger.
    Begin,
    Arrival(Value),
    Reset,
    Start,
    /// A channel captures the counter.
    Capture(usize),
}

/// An output, and what it last drove: None before the first time.
#[derive(Clone, Copy)]
struct Output {
    driver: DriverId,
    driven: Option<Drive>,
}

/// A DMA request (section 58.4.21).
#[derive(Clone, Copy)]
struct Request {
    /// The flag of the event that makes it, and its enable in LPTIM_DIER.
    flag: u32,
    enable: u32,
    driver: DriverId,
    /// The event has been, and the DMA has yet to answer.
    made: bool,
    driven: Option<bool>,
}

/// The registers and the counter.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    apb: Apb,
    /// Which kernel clock RCC selects.
    selection: &'static Selection,
    /// Its bit in RCC_SRDAMR, if it is in the SmartRun domain: LPTIM2 is not.
    autonomous: Option<u32>,
    gate: Gate,
    /// What the gate was last told.
    told: Hold,
    /// The two channels, or LPTIM4's only output.
    outputs: Vec<Output>,
    /// The DMA requests, which LPTIM4 does not have.
    requests: Vec<Request>,
    /// LPTIM1 and LPTIM2 have the encoder.
    encoder: bool,
    /// The sources with a model, by what they are for and the value that
    /// selects them. Those with the value 0 are pins.
    sources: BTreeMap<(Role, u32), NetId>,
    isr: u32,
    /// LPTIM_DIER as it reads, and as it has arrived.
    dier_written: u32,
    dier: u32,
    cfgr: u32,
    cfgr2: u32,
    ccmr1: u32,
    /// The cycle from which LPTIM_CCMR1 takes another write.
    ccmr1_from: u64,
    /// The same for an LPTIM clocked by Input1, as a kernel edge.
    ccmr1_from_edge: u64,
    /// The kernel clock and the edge from which the LPTIM is enabled, while
    /// ENABLE is set.
    enabled: Option<(Kernel, u64)>,
    /// The values as they read, as the counter uses them, and as it will from
    /// the next update event on.
    written: Values,
    active: Values,
    preloaded: Values,
    pending: Vec<Pending>,
    /// A software start on its way: its edge, and whether it is one-shot.
    start: Option<(u64, bool)>,
    /// COUNTRST on its way.
    reset: Option<u64>,
    run: Option<Run>,
    /// OCxREF.
    high: [bool; 2],
    /// The inputs in use while it is enabled.
    inputs: Vec<Input>,
    /// What the inputs lead to, with the kernel edges.
    due: Vec<(u64, Event)>,
    /// SNGSTRT or CNTSTRT has arrived and an external trigger starts the
    /// counter: whether that is one-shot.
    armed: Option<bool>,
    /// The one start of set-once mode has been.
    spent: bool,
    /// The encoder's inputs, and whether it last counted up.
    phases: [bool; 2],
    up: bool,
    /// The edges of each input capture since its last capture (ICxPSC).
    captures: [u32; 2],
}

const ARR_TOO_LOW: &str = "an LPTIM counting with LPTIM_ARR not above LPTIM_CCRx";

impl Regs {
    fn new(
        description: &PeripheralDescription,
        irq: u32,
        apb: Apb,
        gate: Gate,
        outputs: Vec<Output>,
        sources: BTreeMap<(Role, u32), NetId>,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            irq,
            apb,
            selection: kernels::lptim(&description.name),
            // LPTIM1AMEN, LPTIM3AMEN and LPTIM4AMEN, section 11.8.45.
            autonomous: match description.name.as_str() {
                "LPTIM1" => Some(1 << 11),
                "LPTIM3" => Some(1 << 12),
                "LPTIM4" => Some(1 << 13),
                _ => None,
            },
            gate,
            told: Hold::Idle,
            outputs,
            requests: Vec::new(),
            encoder: has_encoder(&description.name),
            sources,
            isr: 0,
            dier_written: 0,
            dier: 0,
            cfgr: 0,
            cfgr2: 0,
            ccmr1: 0,
            ccmr1_from: 0,
            ccmr1_from_edge: 0,
            enabled: None,
            written: Values::RESET,
            active: Values::RESET,
            preloaded: Values::RESET,
            pending: Vec::new(),
            start: None,
            reset: None,
            run: None,
            high: [false; 2],
            inputs: Vec::new(),
            due: Vec::new(),
            armed: None,
            spent: false,
            phases: [false; 2],
            up: true,
            captures: [0; 2],
        }
    }

    /// Whether it has channels, unlike LPTIM4.
    fn has_channels(&self) -> bool {
        self.outputs.len() == 2
    }

    /// The kernel clock that RCC selects, if it is ready, or Input1.
    fn kernel(&self, cx: &BusCx) -> Option<Kernel> {
        if self.cfgr & CKSEL != 0 {
            return Some(Kernel::Input1(0));
        }
        let shared = cx.shared::<Shared>();
        let source = self.selection.source(&shared.u5.counted.ccipr)?;
        if source == Source::Pclk {
            return Some(Kernel::Pclk(shared.clocks.divider(self.apb)));
        }
        let clock = kernels::counted(source, cx.time(), shared)?;
        Some(Kernel::Own(source, clock.clone()))
    }

    /// Kernel cycles per counter clock (section 58.4.6).
    fn prescaler(&self) -> u64 {
        1 << ((self.cfgr & PRESC) >> 9)
    }

    /// The edge at which something sent to the kernel at `cycle` arrives.
    fn arrival(&self, cycle: u64, cx: &BusCx) -> u64 {
        let (kernel, from) = self.enabled.as_ref().expect("enabled");
        kernel.after(cycle, cx).max(from + 1) + 2
    }

    /// The counter at the kernel edge `edge`, at or after the last event.
    fn count_at(&self, edge: u64) -> u32 {
        let since = |run: Run| ((edge - run.origin) / self.prescaler()) as u32;
        self.run.map_or(0, |run| run.stepped.unwrap_or_else(|| since(run)))
    }

    /// Whether the counter counts the edges of sampled inputs, not those of
    /// the kernel clock (section 58.4.12).
    fn is_stepped(&self) -> bool {
        self.cfgr & CKSEL == 0 && self.cfgr & (COUNTMODE | ENC) != 0
    }

    /// Whether the channel `index` captures its input.
    fn is_capture(&self, index: usize) -> bool {
        self.ccmr1 & CC1SEL << (16 * index) != 0
    }

    // ---- the inputs ----

    /// The inputs that the settings use.
    fn inputs_wanted(&self) -> Result<Vec<Wanted>, PeripheralFault> {
        let field = |register: u32, lowest: u32| register >> lowest & 0b11;
        let mut roles = Vec::new();
        if self.cfgr & (CKSEL | COUNTMODE | ENC) != 0 {
            roles.push((Role::Input1, field(self.cfgr2, 0), field(self.cfgr, CKFLT)));
        }
        if self.cfgr & ENC != 0 {
            roles.push((Role::Input2, field(self.cfgr2, 4), field(self.cfgr, CKFLT)));
        }
        if self.cfgr & TRIGEN != 0 {
            let select = self.cfgr >> TRIGSEL & 0b111;
            roles.push((Role::Trigger, select, field(self.cfgr, TRGFLT)));
        }
        for index in 0..2 {
            if self.is_capture(index) && self.ccmr1 & CC1E << (16 * index) != 0 {
                let filter = field(self.ccmr1, 12 + 16 * index as u32);
                let select = field(self.cfgr2, 16 + 4 * index as u32);
                roles.push((Role::Capture(index), select, filter));
            }
        }
        let wanted = roles.into_iter().map(|(role, select, filter)| {
            let Some(&net) = self.sources.get(&(role, select)) else {
                return refused(match role {
                    Role::Trigger => {
                        "a trigger of an LPTIM that is reserved or from TAMP (LPTIM_CFGR TRIGSEL)"
                    }
                    _ => {
                        "a reserved input of an LPTIM (LPTIM_CFGR2 IN1SEL, IN2SEL, IC1SEL and \
                         IC2SEL)"
                    }
                });
            };
            if self.cfgr & CKSEL != 0 && filter != 0 {
                return refused(
                    "the digital filter of an input of an LPTIM clocked through Input1 \
                     (LPTIM_CFGR CKSEL)",
                );
            }
            // A clock that is off is as unclear as a pin that floats.
            let driven = select == 0 || matches!(role, Role::Capture(_));
            Ok(Wanted { role, net, driven, samples: 1 << filter })
        });
        wanted.collect()
    }

    /// Follow the inputs that the settings use, while enabled. One that is new
    /// has its level now for long.
    fn inputs_select(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wanted = if self.enabled.is_some() { self.inputs_wanted()? } else { Vec::new() };
        let mut inputs = Vec::new();
        for wanted in wanted {
            let known = self.inputs.iter().find(|input| input.is(&wanted)).cloned();
            inputs.push(known.unwrap_or_else(|| Input::new(wanted, cx)));
        }
        self.inputs = inputs;
        Ok(())
    }

    /// Whether an input that becomes `high`, or low, makes an edge that
    /// `polarity` selects: 0 for rising, 1 for falling and else both.
    fn is_active(polarity: u32, high: bool) -> bool {
        match polarity {
            0b00 => high,
            0b01 => !high,
            _ => true,
        }
    }

    /// An input has a new level at the kernel edge `edge`, after its filter.
    fn input_change(&mut self, role: Role, high: bool, edge: u64) -> Result<(), PeripheralFault> {
        let polarity = (self.cfgr & CKPOL) >> 1;
        match role {
            Role::Input1 | Role::Input2 if self.cfgr & ENC != 0 => {
                if self.due.iter().any(|&(at, event)| {
                    at == edge && matches!(event, Event::Input(Role::Input1 | Role::Input2, _))
                }) {
                    return refused(
                        "Input1 and Input2 of an LPTIM's encoder changing at one edge of its \
                         kernel clock, which gives no direction",
                    );
                }
                let index = usize::from(role == Role::Input2);
                self.phases[index] = high;
                if Self::is_active(polarity, high) {
                    // Table 612.
                    let up = (high == self.phases[1 - index]) == (role == Role::Input2);
                    self.step(up, edge)?;
                }
            }
            Role::Input1 | Role::Input2 => {
                if Self::is_active(polarity, high) {
                    self.step(true, edge)?;
                }
            }
            Role::Trigger => {
                // TRIGEN has 01 for rising and 10 for falling.
                let trigen = (self.cfgr & TRIGEN) >> 17;
                if Self::is_active(trigen - 1, high) {
                    self.trigger(edge);
                }
            }
            Role::Capture(index) => {
                let ccmr = self.ccmr1 >> (16 * index);
                if Self::is_active((ccmr & IC1P) >> 2, high) {
                    self.capture(index, edge);
                }
            }
        }
        Ok(())
    }

    /// An external trigger, two counter clocks before the counter starts
    /// (section 58.4.7).
    fn trigger(&mut self, edge: u64) {
        let started = self.run.is_some()
            || self.due.iter().any(|&(_, event)| event == Event::Begin)
            || self.spent;
        if started && self.cfgr & TIMOUT == 0 {
            return;
        }
        self.isr |= EXTTRIG;
        if self.armed.is_some() || self.run.is_some() {
            self.due.retain(|&(_, event)| event != Event::Begin);
            self.due.push((edge + 2 * self.prescaler(), Event::Begin));
        }
    }

    /// An active edge of the input capture `index` has passed its filter at
    /// `edge`. The counter is captured the latency of table 613 after its
    /// value at the edge of the input.
    fn capture(&mut self, index: usize, edge: u64) {
        let ccmr = self.ccmr1 >> (16 * index);
        self.captures[index] += 1;
        if self.captures[index] < 1 << ((ccmr & IC1PSC) >> 8) {
            return;
        }
        self.captures[index] = 0;
        let filter = (ccmr & IC1F) >> 12;
        let presc = (self.cfgr & PRESC) >> 9;
        // The last kernel edge before the input changed.
        let before = edge.saturating_sub(1 << filter);
        // The counter clock begins at an edge that is a multiple of PRESC
        // from where the counter was 0.
        let into = self.run.map_or(0, |run| {
            let prescaler = self.prescaler();
            (before + prescaler - run.origin % prescaler) % prescaler
        });
        let latency = CAPTURE_LATENCY[presc as usize][filter as usize] * self.prescaler();
        self.due.push((before - into.min(before) + latency, Event::Capture(index)));
    }

    /// The counter counts an edge of a sampled input, up or down.
    fn step(&mut self, up: bool, edge: u64) -> Result<(), PeripheralFault> {
        let Some(Run { stepped: Some(count), .. }) = self.run else { return Ok(()) };
        if std::mem::replace(&mut self.up, up) != up {
            self.isr |= if up { UP } else { DOWN };
        }
        let Values { arr, ccr, .. } = self.active;
        for index in 0..self.outputs.len() {
            if !self.is_capture(index) && count == ccr[index] {
                self.isr |= [CC1IF, CC2IF][index];
            }
        }
        if up && count == arr {
            return self.overflow(edge);
        }
        if count == arr {
            self.isr |= ARRM;
        }
        if !up && count == 0 {
            let update = self.active.rcr != 0 || self.preloaded != self.active;
            if update || self.dier & UE != 0 {
                return refused(
                    "the update event of an LPTIM whose encoder counts down from 0 (UEIE, \
                     LPTIM_RCR and PRELOAD)",
                );
            }
        }
        let count = match (up, count) {
            (true, _) => count + 1,
            (false, 0) => arr,
            (false, _) => count - 1,
        };
        self.run.as_mut().expect("running").stepped = Some(count);
        for index in 0..self.outputs.len() {
            let high = !self.is_capture(index) && count > ccr[index];
            self.high[index] = high || self.high[index] && self.cfgr & WAVE != 0;
        }
        Ok(())
    }

    // ---- the counter ----

    /// The next event, and its kernel edge.
    fn next_event(&self) -> Option<(u64, Event)> {
        let pending = self.pending.iter();
        let arrivals = pending.map(|pending| (pending.edge, Event::Arrival(pending.register)));
        let reset = self.reset.map(|edge| (edge, Event::Reset));
        let start = self.start.map(|(edge, _)| (edge, Event::Start));
        let due = self.due.iter().copied();
        let counting = self.run.filter(|run| run.stepped.is_none());
        let counting = counting.into_iter().flat_map(|run| {
            let overflow = run.origin + (u64::from(self.active.arr) + 1) * self.prescaler();
            let compare = |index: usize| Some((run.compares[index]?, Event::Compare(index)));
            [Some((overflow, Event::Overflow)), compare(0), compare(1)]
        });
        arrivals.chain(reset).chain(start).chain(due).chain(counting.flatten()).min()
    }

    /// Catch up with every event up to the cycle being processed.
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
            let (kernel, _) = self.enabled.as_mut().expect("enabled");
            if let Kernel::Input1(edges) = kernel
                && self.inputs[index].role == Role::Input1
            {
                if Self::is_active((self.cfgr & CKPOL) >> 1, high) {
                    *edges += 1;
                    let last = *edges;
                    self.advance(last, &mut passed)?;
                }
                continue;
            }
            let edge = kernel.after_time(time, cx);
            self.inputs[index].change(edge, high, &mut passed);
        }
        // Before the first edge there is none to handle.
        match self.enabled.as_ref().expect("enabled").0.after(cx.cycle, cx).checked_sub(1) {
            Some(last) => self.advance(last, &mut passed),
            None => Ok(()),
        }
    }

    /// Handle every event up to the kernel edge `last`, with what has `passed`
    /// the filters of the inputs.
    fn advance(&mut self, last: u64, passed: &mut Vec<Passed>) -> Result<(), PeripheralFault> {
        for input in &mut self.inputs {
            input.pass(last, passed);
        }
        let passed = passed.drain(..);
        self.due.extend(passed.map(|Passed { edge, role, high }| (edge, Event::Input(role, high))));
        while let Some((edge, event)) = self.next_event()
            && edge <= last
        {
            self.handle(edge, event)?;
        }
        Ok(())
    }

    fn handle(&mut self, edge: u64, event: Event) -> Result<(), PeripheralFault> {
        if let Some(index) = self.due.iter().position(|&due| due == (edge, event)) {
            self.due.remove(index);
        }
        match event {
            Event::Input(role, high) => self.input_change(role, high, edge)?,
            Event::Begin => {
                let one_shot = self.armed.or(self.run.map(|run| run.one_shot));
                // Without either, a one-shot has ended since the trigger.
                let Some(one_shot) = one_shot else { return Ok(()) };
                if one_shot && self.cfgr & WAVE != 0 {
                    // Figure 740: the triggers after the first are discarded.
                    (self.armed, self.spent) = (None, true);
                }
                self.start(edge, one_shot)?;
            }
            Event::Capture(index) => {
                let count = self.count_at(edge);
                for values in [&mut self.written, &mut self.active, &mut self.preloaded] {
                    values.ccr[index] = count;
                }
                let (flag, over) = [(CC1IF, CC1OF), (CC2IF, CC2OF)][index];
                self.isr |= if self.isr & flag != 0 { over } else { flag };
                self.request(flag);
            }
            Event::Arrival(register) => {
                let index = self.pending.iter().position(|pending| pending.register == register);
                let Pending { value, .. } = self.pending.remove(index.expect("it is on its way"));
                self.isr |= register.ok();
                self.arrive(register, value, edge)?;
            }
            Event::Reset => {
                self.reset = None;
                if let Some(run) = self.run {
                    self.begin(Run { origin: edge, ..run });
                }
            }
            Event::Start => {
                let (_, one_shot) = self.start.take().expect("a start is due");
                if self.cfgr & TRIGEN == 0 {
                    self.start(edge, one_shot)?;
                } else {
                    (self.armed, self.spent) = (Some(one_shot), false);
                }
            }
            Event::Compare(index) => {
                self.run.as_mut().expect("running").compares[index] = None;
                self.isr |= [CC1IF, CC2IF][index];
                self.high[index] = true;
            }
            Event::Overflow => self.overflow(edge)?,
        }
        Ok(())
    }

    /// The counter starts from 0, as does the repetition counter.
    fn start(&mut self, edge: u64, one_shot: bool) -> Result<(), PeripheralFault> {
        self.values_check()?;
        let repetitions = self.active.rcr;
        let compares = [None; 2];
        self.begin(Run { origin: edge, stepped: None, one_shot, repetitions, compares });
        Ok(())
    }

    /// The counter goes from LPTIM_ARR to 0 (section 58.4.16).
    fn overflow(&mut self, edge: u64) -> Result<(), PeripheralFault> {
        let run = self.run.take().expect("running");
        self.isr |= ARRM;
        if let Some(repetitions) = run.repetitions.checked_sub(1) {
            self.begin(Run { origin: edge, repetitions, ..run });
            return Ok(());
        }
        self.isr |= UE;
        self.request(UE);
        self.active = self.preloaded;
        if run.one_shot {
            self.lower();
            return Ok(());
        }
        self.values_check()?;
        self.begin(Run { origin: edge, repetitions: self.active.rcr, ..run });
        Ok(())
    }

    /// An event sets `flag`, and makes its DMA request if that is enabled.
    fn request(&mut self, flag: u32) {
        let dier = self.dier;
        let requests = self.requests.iter_mut();
        for request in requests.filter(|request| request.flag == flag) {
            request.made |= dier & request.enable != 0;
        }
    }

    /// Drive the DMA requests. One ends with its flag, which the access that it
    /// asks for clears, with its enable, and with the LPTIM.
    fn requests_drive(&mut self, cx: &mut BusCx) {
        for request in &mut self.requests {
            request.made &= self.enabled.is_some()
                && self.isr & request.flag != 0
                && self.dier & request.enable != 0;
            if request.driven.replace(request.made) != Some(request.made) {
                cx.drive(request.driver, if request.made { Drive::High } else { Drive::Low });
            }
        }
    }

    /// Count from 0.
    fn begin(&mut self, run: Run) {
        self.lower();
        let prescaler = self.prescaler();
        let compare = |ccr: u32| run.origin + (u64::from(ccr) + 1) * prescaler;
        let mut compares = self.active.ccr.map(|ccr| Some(compare(ccr)));
        for (index, compare) in compares.iter_mut().enumerate() {
            if index >= self.outputs.len() || self.is_capture(index) {
                *compare = None;
            }
        }
        let stepped = self.is_stepped().then_some(0);
        self.run = Some(Run { stepped, compares, ..run });
    }

    /// OCxREF falls, but not in set-once mode.
    fn lower(&mut self) {
        if self.cfgr & WAVE == 0 {
            self.high = [false; 2];
        }
    }

    /// Section 58.4.10: the waveforms "require the LPTIM_ARR register value to
    /// be strictly greater than the LPTIM_CCRx register value".
    fn values_check(&self) -> Result<(), PeripheralFault> {
        let Values { arr, ccr, .. } = self.active;
        let mut compares = (0..2).filter(|&index| !self.is_capture(index));
        if compares.any(|index| arr <= ccr[index]) { refused(ARR_TOO_LOW) } else { Ok(()) }
    }

    /// A write arrives. With PRELOAD it waits for the update event while the
    /// counter runs. Otherwise it takes effect now.
    fn arrive(&mut self, register: Value, value: u32, edge: u64) -> Result<(), PeripheralFault> {
        if register == Value::Dier {
            self.isr &= !(value ^ self.dier);
            self.dier = value;
            return Ok(());
        }
        self.preloaded.set(register, value);
        let old = self.active;
        if self.run.is_none() {
            self.active = self.preloaded;
            return Ok(());
        }
        if self.cfgr & PRELOAD != 0 {
            return Ok(());
        }
        self.active = self.preloaded;
        self.values_check()?;
        let count = self.count_at(edge);
        match register {
            Value::Arr if value < count => {
                return refused("lowering LPTIM_ARR below LPTIM_CNT without PRELOAD");
            }
            Value::Rcr => {
                return refused("LPTIM_RCR changing without PRELOAD while the counter runs");
            }
            Value::Ccr(index) => self.compare_with(index, value, old.ccr[index], count),
            _ => {}
        }
        Ok(())
    }

    /// LPTIM_CCRx changes from `old` to `new` while the counter is at `count`,
    /// without PRELOAD (section 58.4.19). A match with `old` that has happened
    /// but does not show yet still sets CCxIF.
    fn compare_with(&mut self, index: usize, new: u32, old: u32, count: u32) {
        let prescaler = self.prescaler();
        let run = self.run.as_mut().expect("running");
        if new >= count {
            run.compares[index] = Some(run.origin + (u64::from(new) + 1) * prescaler);
        } else if old != count {
            run.compares[index] = None;
        }
        if new <= count && old > count {
            self.high[index] = true;
        } else if new > count && old <= count && self.cfgr & WAVE == 0 {
            self.high[index] = false;
        }
    }

    // ---- what the rest of the chip sees ----

    /// What the output `index` drives.
    fn drive(&self, index: usize) -> Drive {
        let inverted = if self.has_channels() {
            let ccmr = self.ccmr1 >> (16 * index);
            if ccmr & CC1E == 0 || ccmr & CC1SEL != 0 {
                return Drive::HighZ;
            }
            ccmr & CC1P != 0
        } else {
            self.cfgr & WAVPOL != 0
        };
        if self.high[index] != inverted { Drive::High } else { Drive::Low }
    }

    /// Drive the outputs, and tell the gate what closing it would do now.
    fn show(&mut self, cx: &mut BusCx) {
        self.requests_drive(cx);
        for index in 0..self.outputs.len() {
            let drive = self.drive(index);
            let output = &mut self.outputs[index];
            if output.driven.replace(drive) != Some(drive) {
                cx.drive(output.driver, drive);
            }
        }
        let hold = match (&self.enabled, self.next_event()) {
            // The edges of the kernel clock go on behind a closed gate.
            (Some((Kernel::Own(..) | Kernel::Input1(_), _)), _) => Hold::Unstoppable(
                "stopping the clock of an enabled LPTIM whose kernel clock is not PCLK",
            ),
            (Some(_), _) if !self.inputs.is_empty() => {
                Hold::Unstoppable("stopping the clock of an enabled LPTIM that uses an input")
            }
            (None, _) | (_, None) => Hold::Idle,
            (Some((Kernel::Pclk(1), _)), _) => Hold::Working("an LPTIM"),
            _ => Hold::Unstoppable(
                "stopping the clock of a running LPTIM with an APB prescaler above 1",
            ),
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// The cycle of the next event.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let (kernel, _) = self.enabled.as_ref()?;
        let filters = self.inputs.iter().filter_map(Input::due);
        let edge = self.next_event().map(|(edge, _)| edge).into_iter().chain(filters).min()?;
        kernel.cycle(edge, cx)
    }

    // ---- registers ----

    /// The flags of LPTIM_ISR in output compare and input capture mode.
    fn flags(&self) -> u32 {
        let common = CC1IF | ARRM | EXTTRIG | CMP1OK | ARROK | UE | REPOK | DIEROK;
        let channels = if self.has_channels() { CC2IF | CMP2OK | CC1OF | CC2OF } else { 0 };
        common | channels | if self.encoder { UP | DOWN } else { 0 }
    }

    /// Section 58.7.10: LPTIM_CFGR "must only be modified when the LPTIM is
    /// disabled".
    fn cfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let polarity = if self.has_channels() { 0 } else { WAVPOL };
        let bits = CFGR_BITS | polarity | if self.encoder { ENC } else { 0 };
        if value & !bits != 0 {
            return refused("a reserved bit of LPTIM_CFGR");
        }
        if value & CKPOL == CKPOL {
            return refused("LPTIM_CFGR CKPOL = 11, which RM0456 rev 7 does not allow");
        }
        if self.enabled.is_some() && value != self.cfgr {
            return refused("changing LPTIM_CFGR while ENABLE is set");
        }
        self.cfgr = value;
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(ENABLE | SNGSTRT | CNTSTRT | COUNTRST | RSTARE) != 0 {
            return refused("a reserved bit of LPTIM_CR");
        }
        let commands = value & !ENABLE;
        match (self.enabled.is_some(), value & ENABLE != 0) {
            // Section 58.4.7: "Any write on these bits when the timer is
            // disabled is discarded by hardware." Section 58.7.11 says the same
            // of COUNTRST and RSTARE.
            (false, false) => Ok(()),
            (false, true) if commands != 0 => {
                refused("setting LPTIM_CR's ENABLE together with another of its bits")
            }
            (false, true) => self.enable(cx),
            (true, false) => self.disable(cx),
            (true, true) => self.command(commands, cx),
        }
    }

    /// The settings of LPTIM_CFGR that do not go together.
    fn cfgr_check(&self) -> Result<(), PeripheralFault> {
        let set = |bits: u32| self.cfgr & bits != 0;
        if set(CKSEL) && self.cfgr & CKPOL == 0b10 << 1 {
            // Section 58.4.12 has "not on both rising and falling edges" of a
            // clock at Input1, while section 58.4.4 has it with an internal
            // clock beside it.
            return refused(
                "an LPTIM clocked by both edges of Input1 (LPTIM_CFGR CKSEL and CKPOL)",
            );
        }
        // Sections 58.4.12 and 58.4.15.
        if self.is_stepped() && set(PRESC) {
            return refused(
                "an LPTIM counting the edges of its inputs with a prescaler (LPTIM_CFGR PRESC)",
            );
        }
        if set(ENC) && set(CKSEL | COUNTMODE) {
            return refused("the LPTIM encoder mode with LPTIM_CFGR's CKSEL or COUNTMODE");
        }
        Ok(())
    }

    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cfgr_check()?;
        self.inputs_wanted()?;
        let Some(kernel) = self.kernel(cx) else {
            return refused(
                "enabling an LPTIM while its kernel clock (RCC_CCIPR) is off or not ready",
            );
        };
        // The last of the two counter clocks.
        let from = kernel.after(cx.cycle, cx) + 2 * self.prescaler() - 1;
        let shared = cx.shared_mut::<Shared>();
        match &kernel {
            Kernel::Pclk(_) => shared.clocks.pclk_hold(true),
            Kernel::Own(source, _) => shared.u5.counted.user_add(self.gate, *source),
            Kernel::Input1(_) => {}
        }
        self.enabled = Some((kernel, from));
        self.inputs_select(cx)?;
        for input in &self.inputs {
            match input.role {
                Role::Input1 => self.phases[0] = input.is_high(),
                Role::Input2 => self.phases[1] = input.is_high(),
                _ => {}
            }
        }
        Ok(())
    }

    /// ENABLE clears, and RCC need no longer keep the kernel clock as it is.
    fn kernel_release(&mut self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.enabled.take() {
            Some((Kernel::Pclk(_), _)) => shared.clocks.pclk_hold(false),
            Some((Kernel::Own(..), _)) => shared.u5.counted.user_remove(self.gate),
            Some((Kernel::Input1(_), _)) | None => {}
        }
    }

    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.pending.is_empty() || self.reset.is_some() {
            return refused("clearing LPTIM_CR's ENABLE before a write of a register has arrived");
        }
        self.kernel_release(cx);
        self.active = self.preloaded;
        (self.start, self.run, self.high) = (None, None, [false; 2]);
        self.due.clear();
        (self.armed, self.spent, self.up) = (None, false, true);
        (self.captures, self.ccmr1_from_edge) = ([0; 2], 0);
        self.inputs_select(cx)
    }

    /// SNGSTRT, CNTSTRT, COUNTRST and RSTARE, written while enabled.
    fn command(&mut self, commands: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if commands & RSTARE != 0 {
            return refused(
                "resetting LPTIM_CNT by reading it (LPTIM_CR RSTARE) while the LPTIM has a clock",
            );
        }
        if commands & COUNTRST != 0 && self.reset.is_some() {
            // Section 58.7.11: "COUNTRST must never be set to '1' by software
            // before it is already cleared to '0' by hardware."
            return refused("setting LPTIM_CR's COUNTRST before it has cleared");
        }
        let start = commands & (SNGSTRT | CNTSTRT);
        if start == SNGSTRT | CNTSTRT {
            return refused("setting LPTIM_CR's SNGSTRT and CNTSTRT together");
        }
        if start == SNGSTRT && self.cfgr & ENC != 0 {
            // Section 58.4.15: "The LPTIM must first be configured in
            // Continuous mode."
            return refused("the LPTIM encoder mode in one-shot mode (LPTIM_CR SNGSTRT)");
        }
        if start == SNGSTRT && self.misses_flags(cx) {
            return refused(
                "one-shot counting on an APB clock so slow that ARRM and CCxIF may not be set \
                 (ES0587 rev 6 section 2.12.2)",
            );
        }
        if commands & COUNTRST != 0 {
            self.reset = Some(self.arrival(cx.cycle, cx));
        }
        if start != 0 {
            let one_shot = start == SNGSTRT;
            if let Some(run) = &mut self.run {
                run.one_shot = one_shot;
                if self.cfgr & TRIGEN != 0 {
                    self.armed = Some(one_shot);
                }
            } else {
                let on_its_way = self.start.map(|(edge, _)| edge);
                let edge = on_its_way.unwrap_or_else(|| self.arrival(cx.cycle, cx));
                self.start = Some((edge, one_shot));
            }
        }
        Ok(())
    }

    /// ES0587 rev 6 section 2.12.2: in one-shot mode, with an odd REP, ARRM and
    /// CCxIF may be missing unless "{ARR, CMP} ≥ KER_CLK / (2* APB_CLK)". The
    /// comparisons that count are those that drive a pin or interrupt.
    fn misses_flags(&self, cx: &BusCx) -> bool {
        let Some((Kernel::Own(_, kernel), _)) = &self.enabled else { return false };
        let clocks = &cx.shared::<Shared>().clocks;
        let enough = |value: u32| {
            2 * u64::from(value) * clocks.hclk() >= kernel.hz() * clocks.divider(self.apb)
        };
        let used = |index: usize| {
            let interrupts = self.dier & [CC1IF, CC2IF][index] != 0;
            !self.is_capture(index) && (self.drive(index) != Drive::HighZ || interrupts)
        };
        let mut compares = (0..self.outputs.len()).filter(|&index| used(index));
        let slow = clocks.hclk() < kernel.hz() * clocks.divider(self.apb);
        slow && self.written.rcr % 2 == 1
            && !(enough(self.written.arr) && compares.all(|index| enough(self.written.ccr[index])))
    }

    /// Send `value` to the kernel.
    fn send(&mut self, register: Value, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let bits = match register {
            Value::Arr | Value::Ccr(_) => 0xFFFF,
            Value::Rcr => 0xFF,
            Value::Dier if self.has_channels() => self.flags() & !DIEROK | CC1DE | CC2DE | UEDE,
            Value::Dier => self.flags() & !DIEROK,
        };
        if matches!(register, Value::Ccr(index) if self.is_capture(index)) {
            return refused("writing LPTIM_CCRx of a channel that captures its input");
        }
        let [reserved, disabled, early] = register.faults();
        if value & !bits != 0 {
            return refused(reserved);
        }
        if self.enabled.is_none() {
            return refused(disabled);
        }
        if self.pending.iter().any(|pending| pending.register == register) {
            return refused(early);
        }
        let mut cycle = cx.cycle;
        match register {
            Value::Dier => self.dier_written = value,
            _ => self.written.set(register, value),
        }
        if register == Value::Rcr {
            cycle += 4 * cx.shared::<Shared>().clocks.divider(self.apb);
        }
        // Sections 58.4.21 and 58.7.2: a write of LPTIM_ARR clears UE, which
        // section 58.7.1 does not say of LPTIM4.
        if register == Value::Arr && self.has_channels() {
            self.isr &= !UE;
        }
        let edge = self.arrival(cycle, cx);
        self.pending.push(Pending { register, value, edge });
        Ok(())
    }

    fn dier_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        // Sections 58.7.8 and 58.7.9: only the register of input capture mode
        // has CCxDE.
        let capture = |index: usize, enable: u32| value & enable != 0 && !self.is_capture(index);
        if self.has_channels() && (capture(0, CC1DE) || capture(1, CC2DE)) {
            return refused("a DMA request of a channel of an LPTIM that is an output (CCxDE)");
        }
        self.send(Value::Dier, value, cx)
    }

    /// Section 58.7.17.
    fn ccmr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let channel = CC1SEL | CC1E | IC1P | IC1PSC | IC1F;
        if value & !(channel | channel << 16) != 0 {
            return refused("a reserved bit of LPTIM_CCMR1");
        }
        // "After a write to the LPTIM_CCMRx register, a new write operation to
        // the same register can only be performed after a delay that must be
        // equal or greater than the value of (PRESC × 3) kernel clock cycles".
        let edges = match self.enabled {
            Some((Kernel::Input1(edges), _)) => edges,
            _ => u64::MAX,
        };
        if cx.cycle < self.ccmr1_from || edges < self.ccmr1_from_edge {
            // ST's `HAL_LPTIM_PWM_Start` sets CC1E right after
            // `HAL_LPTIM_OC_ConfigChannel` wrote the register.
            cx.report(Finding::busy(cx.time(), CCMR1_TOO_SOON));
        }
        for shift in [0, 16] {
            let changes = (value ^ self.ccmr1) >> shift & channel & !CC1E;
            if self.ccmr1 >> shift & CC1E != 0 && changes != 0 {
                return refused("changing a channel in LPTIM_CCMR1 while its CCxE is set");
            }
            if (value ^ self.ccmr1) >> shift & CC1SEL != 0 && self.run.is_some() {
                return refused(
                    "changing a channel between input and output (LPTIM_CCMR1 CCxSEL) while the \
                     counter runs",
                );
            }
            if value >> shift & (CC1SEL | IC1P) == CC1SEL | 0b10 << 2 {
                return refused("LPTIM_CCMR1 CCxP = 10 for an input, which is reserved");
            }
        }
        if self.cfgr & CKSEL == 0 {
            if let Some(kernel) = self.kernel(cx) {
                let next = kernel.after(cx.cycle, cx);
                let from = kernel.cycle(next - 1 + 3 * self.prescaler(), cx);
                self.ccmr1_from = from.expect("a kernel clock with a known frequency");
            }
        } else if self.enabled.is_some() {
            self.ccmr1_from_edge = edges + 3 * self.prescaler();
        }
        let old = std::mem::replace(&mut self.ccmr1, value);
        for index in 0..2 {
            if old & CC1E << (16 * index) != 0 && value & CC1E << (16 * index) == 0 {
                self.captures[index] = 0;
                let event = |event: Event| {
                    matches!(event, Event::Capture(i) | Event::Input(Role::Capture(i), _)
                        if i == index)
                };
                self.due.retain(|&(_, due)| !event(due));
                self.request_forget([CC1IF, CC2IF][index]);
                if value & (CC1E | CC1E << 16) == 0 {
                    self.request_forget(UE);
                }
            }
        }
        self.inputs_select(cx)
    }

    /// The DMA request of `flag` ends as CCxE clears: that of the channel, and
    /// that of the update event with the last channel (section 58.4.21).
    fn request_forget(&mut self, flag: u32) {
        let requests = self.requests.iter_mut();
        requests.filter(|request| request.flag == flag).for_each(|request| request.made = false);
    }

    fn cfgr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // IN1SEL, IN2SEL, IC1SEL and IC2SEL (section 58.7.15).
        let captures = if self.has_channels() { 0b11 << 16 | 0b11 << 20 } else { 0 };
        let bits = 0b11 | captures | if self.encoder { 0b11 << 4 } else { 0 };
        if value & !bits != 0 {
            return refused("a reserved bit of LPTIM_CFGR2");
        }
        self.cfgr2 = value;
        self.inputs_select(cx)
    }

    /// Reading a captured value clears CCxIF (section 58.7.3).
    fn ccr_read(&mut self, index: usize, cx: &mut BusCx) -> u32 {
        if self.is_capture(index) {
            self.isr &= ![CC1IF, CC2IF][index];
            self.requests_drive(cx);
        }
        self.written.ccr[index]
    }

    fn access_check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an LPTIM with its clock disabled in RCC");
        }
        // Section 58.7: "The peripheral registers can only be accessed by words
        // (32-bit)."
        if size != Size::Word {
            return refused("an access to an LPTIM register that is not of a word");
        }
        Ok(())
    }
}

/// LPTIM4 has no LPTIM_CCMR1 and no LPTIM_CCR2 (sections 58.7.17 and 58.7.18).
const CCMR1_TOO_SOON: &str = "LPTIM_CCMR1, written again within PRESC × 3 kernel clock cycles (RM0456 rev 7 section 58.7.17)";

const NO_CHANNELS: &str = "a register of the channels, which LPTIM4 does not have";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(size, cx)?;
        self.sync(cx)?;
        Ok(match addr - self.base {
            reg::ISR => self.isr,
            reg::ICR => 0,
            reg::DIER => self.dier_written,
            reg::CFGR => self.cfgr,
            reg::CR => {
                let start =
                    self.start.map_or(0, |(_, one_shot)| if one_shot { SNGSTRT } else { CNTSTRT });
                let reset = if self.reset.is_some() { COUNTRST } else { 0 };
                u32::from(self.enabled.is_some()) | start | reset
            }
            reg::CCMR1 | reg::CCR2 if !self.has_channels() => return refused(NO_CHANNELS),
            reg::CCR1 => self.ccr_read(0, cx),
            reg::ARR => self.written.arr,
            reg::CNT => match &self.enabled {
                Some((kernel, _)) if self.run.is_some() => {
                    self.count_at(kernel.after(cx.cycle, cx) - 1)
                }
                _ => 0,
            },
            reg::CFGR2 => self.cfgr2,
            reg::RCR => self.written.rcr,
            reg::CCMR1 => self.ccmr1,
            reg::CCR2 => self.ccr_read(1, cx),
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
        self.access_check(size, cx)?;
        self.sync(cx)?;
        match addr - self.base {
            // Read-only.
            reg::ISR | reg::CNT => {}
            reg::ICR if value & !self.flags() != 0 => {
                return refused("a reserved bit of LPTIM_ICR");
            }
            reg::ICR => self.isr &= !value,
            reg::DIER => self.dier_write(value, cx)?,
            reg::CFGR => self.cfgr_write(value)?,
            reg::CR => self.cr_write(value, cx)?,
            reg::CCMR1 | reg::CCR2 if !self.has_channels() => return refused(NO_CHANNELS),
            reg::CCR1 => self.send(Value::Ccr(0), value, cx)?,
            reg::ARR => self.send(Value::Arr, value, cx)?,
            reg::CFGR2 => self.cfgr2_write(value, cx)?,
            reg::RCR => self.send(Value::Rcr, value, cx)?,
            reg::CCMR1 => self.ccmr1_write(value, cx)?,
            reg::CCR2 => self.send(Value::Ccr(1), value, cx)?,
            offset => return Err(self.names.no_model(offset)),
        }
        self.show(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.isr & self.dier != 0 { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let Some((kernel, _)) = &self.enabled else { return Ok(false) };
        if mode.is_none() || shared.standby.is_some() {
            return Ok(false);
        }
        let last = if self.autonomous.is_some() { STOP_2 } else { STOP_2 - 1 };
        if shared.lpms > last {
            return refused(
                "a Stop mode in which the LPTIM has no function with LPTIM_CR's ENABLE set: Stop \
                 3, and for LPTIM2 Stop 2",
            );
        }
        if !matches!(kernel, Kernel::Own(Source::Lse | Source::Lsi, _) | Kernel::Input1(_)) {
            return refused(
                "Stop mode with an LPTIM enabled on another clock than the LSI, the LSE and \
                 Input1, for which it may ask there",
            );
        }
        if self.dier_written != 0 && self.autonomous.is_some_and(|bit| shared.srdamr & bit == 0) {
            return refused(
                "Stop mode with an interrupt or a DMA request of an LPTIM on and its LPTIMxAMEN \
                 in RCC_SRDAMR clear, so that it does nothing there",
            );
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.kernel_release(cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
