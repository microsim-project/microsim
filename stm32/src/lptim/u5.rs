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
//! # Not modelled, and a fault
//!
//! - the external clock and the counting of Input1's edges, the encoder,
//!   external triggers and the timeout function
//! - input capture and DMA requests
//! - Stop mode while it is enabled on another clock than the LSI and the LSE
//! - Stop mode with an interrupt enabled in LPTIM_DIER and LPTIMxAMEN clear
//! - RSTARE, which "must be triggered within a timeframe in which no LPTIM core
//!   clock is provided" (section 58.4.14)
//! - LPTIM_RCR written without PRELOAD while the counter runs, of which the
//!   manual does not say whether it changes the repetition counter at once
//! - one-shot counting that may miss flags by ES0587 rev 6 section 2.12.2
//!
//! The selectors, filters and polarities of the inputs are kept, as they act
//! only on those. ES0587 rev 6 section 2.12.1 has clearing ENABLE "within a
//! small time window around one LPTIM interrupt occurrence" keep the chip out
//! of Stop mode. It does not say how small, and the model has none.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId};

use super::{
    ARRM, ARROK, CKPOL, CKSEL, CNTSTRT, COUNTMODE, COUNTRST, ENABLE, ENC, EXTTRIG, INTERNAL,
    PRELOAD, PRESC, RSTARE, SNGSTRT, TIMOUT, TRIGEN, WAVE, WAVPOL,
};
use crate::clocks::Apb;
use crate::gate::{Gate, Hold};
use crate::oscillator::Oscillator;
use crate::rcc::u5::kernels::{self, Selection, Source};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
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
/// UP and DOWN, of the encoder.
const DIRECTION: u32 = 0b11 << 5;
pub const UE: u32 = 1 << 7;
pub const REPOK: u32 = 1 << 8;
pub const CC2IF: u32 = 1 << 9;
pub const CMP2OK: u32 = 1 << 19;
/// It has no enable in LPTIM_DIER.
pub const DIEROK: u32 = 1 << 24;
/// CC1OF and CC2OF, of input capture.
const OVERCAPTURE: u32 = 0b11 << 12;
/// CC1DE, UEDE and CC2DE in LPTIM_DIER.
const DMA: u32 = 1 << 16 | 1 << 23 | 1 << 25;

/// PWR_CR1's LPMS for Stop 2 mode.
const STOP_2: u32 = 0b010;

/// LPTIM_CFGR's bits but ENC and WAVPOL (section 58.7.10).
const CFGR_BITS: u32 = 0x00DE_EEDF;

// LPTIM_CCMR1 (section 58.7.17), for channel 1. Channel 2's are 16 bits up.
pub const CC1SEL: u32 = 1 << 0;
pub const CC1E: u32 = 1 << 1;
pub const CC1P: u32 = 1 << 2;
/// CC1P's second bit, IC1PSC and IC1F, which act on an input only.
const INPUT_ONLY: u32 = 1 << 3 | 0b11 << 8 | 0b11 << 12;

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

/// The signals that the model drives.
pub const SIGNALS: &[(&str, Direction)] =
    &[("CH1", Direction::Out), ("CH2", Direction::Out), ("OUT", Direction::Out)];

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
    let apb = crate::clocks::apb_of(chip, name).expect("an LPTIM is on an APB");
    let regs = Regs::new(description, irq, apb, cx.gate(name), outputs);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up and drive the outputs, again at each event, whenever a register is
/// written, and when the chip's clock changes, which moves the cycle at which
/// an edge of the kernel clock falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            if let Err(fault) = regs.sync(bus) {
                bus.fault(fault);
            }
            regs.show(bus);
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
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
}

impl Kernel {
    /// The first edge after the edge `cycle` of HCLK.
    fn after(&self, cycle: u64, cx: &BusCx) -> u64 {
        match self {
            Kernel::Pclk(divider) => cycle / divider + 1,
            Kernel::Own(_, clock) => {
                clock.edge_at_or_before(cx.clock.time_of_edge(cycle)).map_or(0, |edge| edge + 1)
            }
        }
    }

    /// The first edge of HCLK at or after the edge `edge`.
    fn cycle(&self, edge: u64, cx: &BusCx) -> u64 {
        match self {
            Kernel::Pclk(divider) => edge * divider,
            Kernel::Own(_, clock) => {
                cx.clock.edge_at_or_after(clock.edge(edge).expect("RCC keeps the clock on"))
            }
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
    Arrival(Value),
    Reset,
    Start,
}

/// An output, and what it last drove: None before the first time.
#[derive(Clone, Copy)]
struct Output {
    driver: DriverId,
    driven: Option<Drive>,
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
    /// LPTIM1 and LPTIM2 have the encoder.
    encoder: bool,
    isr: u32,
    /// LPTIM_DIER as it reads, and as it has arrived.
    dier_written: u32,
    dier: u32,
    cfgr: u32,
    cfgr2: u32,
    ccmr1: u32,
    /// The cycle from which LPTIM_CCMR1 takes another write.
    ccmr1_from: u64,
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
}

const ARR_TOO_LOW: &str = "an LPTIM counting with LPTIM_ARR not above LPTIM_CCRx";

impl Regs {
    fn new(
        description: &PeripheralDescription,
        irq: u32,
        apb: Apb,
        gate: Gate,
        outputs: Vec<Output>,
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
            encoder: matches!(description.name.as_str(), "LPTIM1" | "LPTIM2"),
            isr: 0,
            dier_written: 0,
            dier: 0,
            cfgr: 0,
            cfgr2: 0,
            ccmr1: 0,
            ccmr1_from: 0,
            enabled: None,
            written: Values::RESET,
            active: Values::RESET,
            preloaded: Values::RESET,
            pending: Vec::new(),
            start: None,
            reset: None,
            run: None,
            high: [false; 2],
        }
    }

    /// Whether it has channels, unlike LPTIM4.
    fn has_channels(&self) -> bool {
        self.outputs.len() == 2
    }

    /// The kernel clock that RCC selects, if it is ready.
    fn kernel(&self, cx: &BusCx) -> Option<Kernel> {
        let shared = cx.shared::<Shared>();
        let source = self.selection.source(&shared.counted.ccipr)?;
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
        self.run.map_or(0, |run| ((edge - run.origin) / self.prescaler()) as u32)
    }

    // ---- the counter ----

    /// The next event, and its kernel edge.
    fn next_event(&self) -> Option<(u64, Event)> {
        let pending = self.pending.iter();
        let arrivals = pending.map(|pending| (pending.edge, Event::Arrival(pending.register)));
        let reset = self.reset.map(|edge| (edge, Event::Reset));
        let start = self.start.map(|(edge, _)| (edge, Event::Start));
        let counting = self.run.into_iter().flat_map(|run| {
            let overflow = run.origin + (u64::from(self.active.arr) + 1) * self.prescaler();
            let compare = |index: usize| Some((run.compares[index]?, Event::Compare(index)));
            [Some((overflow, Event::Overflow)), compare(0), compare(1)]
        });
        arrivals.chain(reset).chain(start).chain(counting.flatten()).min()
    }

    /// Catch up with every event up to the cycle being processed.
    fn sync(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        while let (Some((kernel, _)), Some((edge, event))) = (&self.enabled, self.next_event())
            && edge < kernel.after(cx.cycle, cx)
        {
            self.handle(edge, event)?;
        }
        Ok(())
    }

    fn handle(&mut self, edge: u64, event: Event) -> Result<(), PeripheralFault> {
        match event {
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
                self.values_check()?;
                let repetitions = self.active.rcr;
                self.begin(Run { origin: edge, one_shot, repetitions, compares: [None; 2] });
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

    /// The counter goes from LPTIM_ARR to 0 (section 58.4.16).
    fn overflow(&mut self, edge: u64) -> Result<(), PeripheralFault> {
        let run = self.run.take().expect("running");
        self.isr |= ARRM;
        if let Some(repetitions) = run.repetitions.checked_sub(1) {
            self.begin(Run { origin: edge, repetitions, ..run });
            return Ok(());
        }
        self.isr |= UE;
        self.active = self.preloaded;
        if run.one_shot {
            self.lower();
            return Ok(());
        }
        self.values_check()?;
        self.begin(Run { origin: edge, repetitions: self.active.rcr, ..run });
        Ok(())
    }

    /// Count from 0.
    fn begin(&mut self, run: Run) {
        self.lower();
        let prescaler = self.prescaler();
        let compare = |ccr: u32| run.origin + (u64::from(ccr) + 1) * prescaler;
        let mut compares = self.active.ccr.map(|ccr| Some(compare(ccr)));
        if !self.has_channels() {
            compares[1] = None;
        }
        self.run = Some(Run { compares, ..run });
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
        if ccr.iter().any(|&ccr| arr <= ccr) { refused(ARR_TOO_LOW) } else { Ok(()) }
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
            if ccmr & CC1E == 0 {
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
        for index in 0..self.outputs.len() {
            let drive = self.drive(index);
            let output = &mut self.outputs[index];
            if output.driven.replace(drive) != Some(drive) {
                cx.drive(output.driver, drive);
            }
        }
        let hold = match (&self.enabled, self.next_event()) {
            // The edges of the kernel clock go on behind a closed gate.
            (Some((Kernel::Own(..), _)), _) => Hold::Unstoppable(
                "stopping the clock of an enabled LPTIM whose kernel clock is not PCLK",
            ),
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
        Some(kernel.cycle(self.next_event()?.0, cx))
    }

    // ---- registers ----

    /// The flags of LPTIM_ISR in output compare mode.
    fn flags(&self) -> u32 {
        let common = CC1IF | ARRM | EXTTRIG | CMP1OK | ARROK | UE | REPOK | DIEROK;
        let channels = if self.has_channels() { CC2IF | CMP2OK } else { 0 };
        common | channels | if self.encoder { DIRECTION } else { 0 }
    }

    /// Section 58.7.10: LPTIM_CFGR "must only be modified when the LPTIM is
    /// disabled".
    fn cfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let polarity = if self.has_channels() { 0 } else { WAVPOL };
        let bits = CFGR_BITS | polarity | if self.encoder { ENC } else { 0 };
        let what = [
            (!bits, "a reserved bit of LPTIM_CFGR"),
            (CKSEL, "an LPTIM clocked through Input1 (LPTIM_CFGR CKSEL)"),
            (COUNTMODE, "an LPTIM counting the edges of Input1 (LPTIM_CFGR COUNTMODE)"),
            (ENC, "the LPTIM encoder mode (LPTIM_CFGR ENC)"),
            (TRIGEN, "an LPTIM started by an external trigger (LPTIM_CFGR TRIGEN)"),
            (TIMOUT, "the LPTIM timeout function (LPTIM_CFGR TIMOUT)"),
        ];
        if let Some(&(_, what)) = what.iter().find(|&&(field, _)| value & field != 0) {
            return refused(what);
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

    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
            Kernel::Own(source, _) => shared.counted.user_add(self.gate, *source),
        }
        self.enabled = Some((kernel, from));
        Ok(())
    }

    /// ENABLE clears, and RCC need no longer keep the kernel clock as it is.
    fn kernel_release(&mut self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        match self.enabled.take() {
            Some((Kernel::Pclk(_), _)) => shared.clocks.pclk_hold(false),
            Some((Kernel::Own(..), _)) => shared.counted.user_remove(self.gate),
            None => {}
        }
    }

    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.pending.is_empty() || self.reset.is_some() {
            return refused("clearing LPTIM_CR's ENABLE before a write of a register has arrived");
        }
        self.kernel_release(cx);
        self.active = self.preloaded;
        (self.start, self.run, self.high) = (None, None, [false; 2]);
        Ok(())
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
            self.drive(index) != Drive::HighZ || self.dier & [CC1IF, CC2IF][index] != 0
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
            Value::Dier => self.flags() & !DIEROK,
        };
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
        if self.has_channels() && value & DMA != 0 {
            return refused("a DMA request of an LPTIM (LPTIM_DIER UEDE, CC1DE and CC2DE)");
        }
        if self.has_channels() && value & OVERCAPTURE != 0 {
            return refused("input capture of an LPTIM (LPTIM_DIER CC1OIE and CC2OIE)");
        }
        self.send(Value::Dier, value, cx)
    }

    /// Section 58.7.17.
    fn ccmr1_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let channel = CC1SEL | CC1E | CC1P | INPUT_ONLY;
        if value & !(channel | channel << 16) != 0 {
            return refused("a reserved bit of LPTIM_CCMR1");
        }
        if value & (CC1SEL | CC1SEL << 16) != 0 {
            return refused("input capture of an LPTIM (LPTIM_CCMR1 CC1SEL and CC2SEL)");
        }
        // "After a write to the LPTIM_CCMRx register, a new write operation to
        // the same register can only be performed after a delay that must be
        // equal or greater than the value of (PRESC × 3) kernel clock cycles".
        if cx.cycle < self.ccmr1_from {
            return refused("writing LPTIM_CCMR1 again within PRESC × 3 kernel clock cycles");
        }
        for shift in [0, 16] {
            let changes = (value ^ self.ccmr1) >> shift & channel & !CC1E;
            if self.ccmr1 >> shift & CC1E != 0 && changes != 0 {
                return refused("changing a channel in LPTIM_CCMR1 while its CCxE is set");
            }
        }
        if let Some(kernel) = self.kernel(cx) {
            let next = kernel.after(cx.cycle, cx);
            self.ccmr1_from = kernel.cycle(next - 1 + 3 * self.prescaler(), cx);
        }
        self.ccmr1 = value;
        Ok(())
    }

    fn cfgr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        // IN1SEL, IN2SEL, IC1SEL and IC2SEL (section 58.7.15).
        let captures = if self.has_channels() { 0b11 << 16 | 0b11 << 20 } else { 0 };
        let bits = 0b11 | captures | if self.encoder { 0b11 << 4 } else { 0 };
        if value & !bits != 0 {
            return refused("a reserved bit of LPTIM_CFGR2");
        }
        self.cfgr2 = value;
        Ok(())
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
            reg::CCR1 => self.written.ccr[0],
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
            reg::CCR2 => self.written.ccr[1],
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
            reg::CFGR2 => self.cfgr2_write(value)?,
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
        if !matches!(kernel, Kernel::Own(Source::Lse | Source::Lsi, _)) {
            return refused(
                "Stop mode with an LPTIM enabled on another clock than the LSI and the LSE, for \
                 which it may ask there",
            );
        }
        if self.dier_written != 0 && self.autonomous.is_some_and(|bit| shared.srdamr & bit == 0) {
            return refused(
                "Stop mode with an interrupt of an LPTIM on and its LPTIMxAMEN in RCC_SRDAMR \
                 clear, so that it does not wake the chip",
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
