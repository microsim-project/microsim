//! The 12-bit differential analog to digital converter of the tinyAVR 2-series,
//! and its programmable gain amplifier. DS40002234B chapter 30.
//!
//! # Timing
//!
//! A conversion starts with the access or the event that triggers it. The
//! modules that it uses are initialised first, all at once (table 30-5), in the
//! microseconds that TIMEBASE gives in cycles. The samples follow by the
//! equations of sections 30.3.3.6.1 to 30.3.3.6.6, in cycles of CLK_ADC from
//! there:
//!
//! - Without the amplifier, the first sample is ready after SAMPDUR + 15, and
//!   the next ones of a burst each SAMPDUR + 14 later.
//! - With it, after SAMPDUR + ADCPGASAMPDUR + 15.5, and each SAMPDUR +
//!   ADCPGASAMPDUR + 2 later.
//! - At 8 bits, 4 cycles sooner.
//!
//! The result of an accumulation is ready a cycle of CLK_PER after its last
//! sample. In free-running mode the next conversion starts with the result of
//! the last. The input is taken SAMPDUR + 1/2 cycles after the start of its
//! sampling, or SAMPDUR + 1 with the amplifier, which then holds it.
//!
//! In Microchip's simulator bursts take the same time, but a single conversion
//! half a cycle of CLK_ADC and two cycles of CLK_PER more.
//!
//! With LOWLAT the modules are initialised as the settings select them, and
//! stay on.
//!
//! # Result
//!
//! Section 30.3.3.3. The codes are rounded down. Neither the ADC nor the
//! amplifier has an error, and its input has no resistance or capacitance. The
//! [temperature sensor](super::sensor) is converted against any reference, but
//! its calibration is for 1.024 V.
//!
//! A sample or a result that is replaced sets its overwrite flag unless its
//! lowest byte has been read. Clearing the ready flag does not count as a read,
//! as in Microchip's simulator.
//!
//! # Silicon errata
//!
//! Every chip has that of DS80000902F section 2.3.1, and DS80000955D section
//! 2.3.1: a conversion in free-running mode goes on in standby mode without
//! RUNSTDBY too, and with FREERUN or LOWLAT the ADC does not interrupt while
//! the chip is in standby or power-down mode.
//!
//! Some have [`Erratum::AdcLowLatency`] and [`Erratum::AdcAmplifierDelay`]. A
//! conversion that starts before what it uses has is a finding then.
//!
//! # Sleep
//!
//! In standby mode with RUNSTDBY the clock is taken to run on while the ADC
//! converts or waits for events. Power-down mode aborts a conversion.
//!
//! # Not modelled
//!
//! What no document says, or a model cannot know, faults:
//!
//! - Standby mode without RUNSTDBY during a conversion. The ADC finishes it
//!   first, but not how the chip then sleeps.
//! - DACREF0 as an input while the comparator is disabled.
// TODO: measure on an ATtiny1627 when the flags are set, how long the
// initialisation takes, whether DACREF0 needs the comparator and how the chip
// falls asleep during a conversion.

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::description::ModelledRegister;
use super::errata::{Errata, Erratum};
use super::events::{Generators, USED};
use super::pins::Shared;
use super::sensor::{self, Sensor};
use super::slpctrl::Mode;
use super::vref::{Levels, References, Source, User};

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const CTRLC: u32 = 0x02;
const CTRLD: u32 = 0x03;
const INTCTRL: u32 = 0x04;
const INTFLAGS: u32 = 0x05;
const STATUS: u32 = 0x06;
const DBGCTRL: u32 = 0x07;
const CTRLE: u32 = 0x08;
const CTRLF: u32 = 0x09;
const COMMAND: u32 = 0x0A;
const PGACTRL: u32 = 0x0B;
const MUXPOS: u32 = 0x0C;
const MUXNEG: u32 = 0x0D;
const RESULT: u32 = 0x10;
const SAMPLE: u32 = 0x14;
const TEMP: u32 = 0x18;
const WINLT: u32 = 0x1C;
const WINHT: u32 = 0x1E;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 30.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("CTRLC", CTRLC),
    zeroed("CTRLD", CTRLD),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("STATUS", STATUS),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("CTRLE", CTRLE),
    zeroed("CTRLF", CTRLF),
    zeroed("COMMAND", COMMAND),
    ModelledRegister { name: "PGACTRL", offset: PGACTRL, reset: Some(2 << ADCPGASAMPDUR_SHIFT) },
    zeroed("MUXPOS", MUXPOS),
    zeroed("MUXNEG", MUXNEG),
    zeroed("RESULT0", RESULT),
    zeroed("RESULT1", RESULT + 1),
    zeroed("RESULT2", RESULT + 2),
    zeroed("RESULT3", RESULT + 3),
    zeroed("SAMPLE", SAMPLE),
    zeroed("TEMP0", TEMP),
    zeroed("TEMP1", TEMP + 1),
    zeroed("TEMP2", TEMP + 2),
    zeroed("WINLT", WINLT),
    zeroed("WINHT", WINHT),
];

/// The bits of CTRLA. Section 30.5.1.
const RUNSTDBY: u8 = 1 << 7;
const LOWLAT: u8 = 1 << 5;
const ENABLE: u8 = 1 << 0;

/// What PRESC divides CLK_PER by. Section 30.5.2.
const DIVISIONS: [u64; 16] = [2, 4, 6, 8, 10, 12, 14, 16, 20, 24, 28, 32, 40, 48, 56, 64];

/// The fields of CTRLC. Section 30.5.3.
const TIMEBASE_SHIFT: u8 = 3;
const REFSEL: u8 = 0b111;
const VDD: u8 = 0;
const VREFA: u8 = 2;
/// The first of the internal references, which are in the order of VREF's.
const INTERNAL: u8 = 4;

/// The fields of CTRLD. Section 30.5.4.
const WINSRC: u8 = 1 << 3;
const WINCM: u8 = 0b111;

/// The bits of INTFLAGS and INTCTRL. Section 30.5.6.
const TRIGOVR: u8 = 1 << 5;
const SAMPOVR: u8 = 1 << 4;
const RESOVR: u8 = 1 << 3;
const WCMP: u8 = 1 << 2;
const SAMPRDY: u8 = 1 << 1;
const RESRDY: u8 = 1 << 0;

/// The fields of CTRLF. Section 30.5.10.
const FREERUN: u8 = 1 << 5;
const LEFTADJ: u8 = 1 << 4;
const SAMPNUM: u8 = 0b1111;
const MOST_SAMPNUM: u8 = 0xA;

/// The fields of COMMAND. Section 30.5.11.
const DIFF: u8 = 1 << 7;
const MODE_SHIFT: u8 = 4;
const START: u8 = 0b111;
const STOP: u8 = 0;
const IMMEDIATE: u8 = 1;
const MUXPOS_WRITE: u8 = 2;
const MUXNEG_WRITE: u8 = 3;
const EVENT_TRIGGER: u8 = 4;

/// The fields of PGACTRL. Section 30.5.12.
const GAIN_SHIFT: u8 = 5;
const PGABIASSEL_SHIFT: u8 = 3;
const ADCPGASAMPDUR_SHIFT: u8 = 1;
const PGAEN: u8 = 1 << 0;
/// By PGABIASSEL and ADCPGASAMPDUR: the highest frequency of CLK_ADC, and the
/// cycles of the latter.
const BIAS_HZ: [u64; 4] = [6_000_000, 4_000_000, 2_500_000, 1_250_000];
const HOLDS: [(u64, u64); 3] = [(6, 1_250_000), (15, 5_000_000), (20, 6_000_000)];

/// The fields of MUXPOS and MUXNEG. Section 30.5.13.
const VIA: u8 = 0b11 << 6;
const VIA_PGA: u8 = 1 << 6;
const MUX: u8 = 0b11_1111;
const TEMPSENSE: u8 = 0x32;
const DACREF0: u8 = 0x33;

/// The pins of the ADC, from AIN0 on, which it does not have.
pub const PINS: usize = 16;

/// The modules that take their time to initialise, by their bits, with that in
/// microseconds. Table 30-5. The first takes at least [`LEAST_CYCLES`].
const MODULES: [u64; 5] = [10, 20, 60, 35, 35];
const CONVERTER: u8 = 1 << 0;
const AMPLIFIER: u8 = 1 << 1;
const REFERENCE: u8 = 1 << 2;
const DIVIDER: u8 = 1 << 3;
const SENSOR: u8 = 1 << 4;

/// The cycles of CLK_PER that the ADC takes below 2 MHz. Table 30-5.
const LEAST_CYCLES: u64 = 20;

/// The least SAMPDUR of a burst with the amplifier. Section 30.3.3.6.6, where
/// section 30.3.3.6 has 12.
const LEAST_BURST_SAMPDUR: u64 = 11;

/// What reads the input, in findings.
const BY: &str = "the ADC";

/// What the ADC is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    pub rails: Rails,
    /// The pins, those that the package has.
    pub pins: [Option<NetId>; PINS],
    pub vrefa: Option<NetId>,
    /// What it gets from the event system.
    pub event: NetId,
    /// Its events: a result, a sample and a match of the window comparator.
    pub generators: Generators,
}

/// The vectors.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub error: u32,
    pub result: u32,
    pub sample: u32,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    interrupts: Interrupts,
    wires: Wires,
    /// Its own references, and that of DACREF.
    levels: Levels,
    dacref: Levels,
    sensor: Sensor,
    ctrla: u8,
    ctrlb: u8,
    ctrlc: u8,
    ctrld: u8,
    intctrl: u8,
    intflags: u8,
    /// The cycle in which a flag was set last, and the events of that.
    raised: (u64, u32),
    dbgctrl: u8,
    ctrle: u8,
    ctrlf: u8,
    command: u8,
    pgactrl: u8,
    /// MUXPOS and MUXNEG, without VIA.
    inputs: [u8; 2],
    via: u8,
    temp: [u8; 3],
    /// RESULT and SAMPLE, unless nobody knows them.
    result: Option<u32>,
    sample: Option<u16>,
    /// Whether the two have been replaced since they were read.
    unread: [bool; 2],
    low: u16,
    high: u16,
    /// The samples of an accumulation, and how many they are.
    sum: Option<i32>,
    count: u32,
    /// From which cycle a conversion was asked for.
    requested: Option<u64>,
    is_converting: bool,
    /// How often a conversion was cut short.
    cuts: u32,
    /// The modules that LOWLAT keeps on, and from which cycle each is.
    since: [Option<u64>; MODULES.len()],
    errata: Errata,
    /// Of those, the ones whose initialisation is not waited for:
    /// [`Erratum::AdcLowLatency`].
    hasty: u8,
    /// The level of the event, and how often it had changed.
    event: (bool, u64),
    asleep: Option<u32>,
}

pub type Adc = Async<Regs>;

/// The ADC at `base`, with the references `levels`, and `dacref` for the
/// comparator's.
pub fn new(
    base: u16,
    interrupts: Interrupts,
    wires: Wires,
    levels: Levels,
    dacref: Levels,
    sensor: Sensor,
    errata: Errata,
) -> Adc {
    let regs = Regs {
        base: base.into(),
        interrupts,
        wires,
        levels,
        dacref,
        sensor,
        ctrla: 0,
        ctrlb: 0,
        ctrlc: 0,
        ctrld: 0,
        intctrl: 0,
        intflags: 0,
        raised: (0, 0),
        dbgctrl: 0,
        ctrle: 0,
        ctrlf: 0,
        command: 0,
        pgactrl: 2 << ADCPGASAMPDUR_SHIFT,
        inputs: [0; 2],
        via: 0,
        temp: [0; 3],
        result: Some(0),
        sample: Some(0),
        unread: [false; 2],
        low: 0,
        high: 0,
        sum: Some(0),
        count: 0,
        requested: None,
        is_converting: false,
        cuts: 0,
        since: [None; MODULES.len()],
        errata,
        hasty: 0,
        event: (false, 0),
        asleep: None,
    };
    Async::new(regs, behaviour)
}

/// A conversion was cut short.
struct Cut;

/// When the samples of a conversion are taken and ready, in halves of a cycle
/// of CLK_ADC from its start.
#[derive(Clone, Copy, Debug)]
struct Plan {
    /// The cycles of CLK_PER of a half.
    half: u64,
    start: u64,
    taken: u64,
    ready: u64,
    period: u64,
    samples: u64,
}

impl Plan {
    /// The cycle in which the sample `number` is taken, and that in which it is
    /// ready.
    fn taken(&self, number: u64) -> u64 {
        self.start + self.half * (self.taken + number * self.period)
    }

    fn ready(&self, number: u64) -> u64 {
        self.start + self.half * (self.ready + number * self.period)
    }
}

/// Convert as asked.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        step(&cx, None).await;
        if let Some(from) = cx.regs(|regs| regs.requested.take()) {
            // A cut leaves nothing to do.
            let _ = convert(&cx, from).await;
        }
    }
}

/// Wait until something happens, or `at`. Returns at once if a conversion is
/// requested and there is no such time.
async fn step(cx: &Cx<Regs>, at: Option<u64>) {
    let event = cx.regs(|regs| regs.wires.event);
    let pulse = cx.access(Regs::follow);
    if at.is_none() && cx.regs(|regs| regs.requested.is_some()) {
        return;
    }
    let mut waits: Vec<Wait<_>> = vec![cx.written(), cx.changed(event)];
    waits.extend(pulse.into_iter().chain(at).min().map(|at| cx.until(at)));
    first(waits).await;
    cx.access(Regs::follow);
}

/// Wait for the cycle `at`, unless the conversion is cut short: `cuts` was as
/// it began.
async fn until(cx: &Cx<Regs>, at: u64, cuts: u32) -> Result<(), Cut> {
    while cx.now() < at {
        step(cx, Some(at)).await;
        if cx.regs(|regs| regs.cuts) != cuts {
            return Err(Cut);
        }
    }
    Ok(())
}

/// Convert from the cycle `from` on, until there is no conversion any more.
async fn convert(cx: &Cx<Regs>, from: u64) -> Result<(), Cut> {
    let cuts = cx.regs(|regs| regs.cuts);
    let fault = |fault| {
        cx.fault(fault);
        Cut
    };
    let mut plan = cx.access(|regs, bus| regs.plan(from, bus)).map_err(fault)?;
    loop {
        cx.regs(Regs::begin);
        let mut next = None;
        for number in 0..plan.samples {
            let code = match next.take() {
                Some(code) => code,
                None => {
                    until(cx, plan.taken(number), cuts).await?;
                    cx.access(Regs::convert).map_err(fault)?
                }
            };
            let ready = plan.ready(number);
            // The amplifier can have the next before this one is ready.
            if number + 1 < plan.samples && plan.taken(number + 1) < ready {
                until(cx, plan.taken(number + 1), cuts).await?;
                next = Some(cx.access(Regs::convert).map_err(fault)?);
            }
            until(cx, ready, cuts).await?;
            cx.access(|regs, bus| regs.sample_put(code, ready, bus));
        }
        let mut at = plan.ready(plan.samples - 1);
        if cx.regs(|regs| regs.is_accumulating()) {
            at += 1;
            until(cx, at, cuts).await?;
        }
        if !cx.access(|regs, bus| regs.complete(at, bus)) {
            return Ok(());
        }
        plan.start = at;
    }
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    fn is_enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn mode(&self) -> u8 {
        self.command >> MODE_SHIFT & 0b111
    }

    fn is_differential(&self) -> bool {
        self.command & DIFF != 0
    }

    fn is_accumulating(&self) -> bool {
        self.mode() >= 2
    }

    fn is_series(&self) -> bool {
        matches!(self.mode(), 2 | 3)
    }

    fn has_scaling(&self) -> bool {
        matches!(self.mode(), 3 | 5)
    }

    /// FREERUN, which "has no effect for Series accumulations". Section
    /// 30.3.3.2.
    fn is_free_running(&self) -> bool {
        self.ctrlf & FREERUN != 0 && !self.is_series()
    }

    fn sampnum(&self) -> u8 {
        self.ctrlf & SAMPNUM
    }

    fn uses_amplifier(&self) -> bool {
        self.via == VIA_PGA
    }

    /// Whether `input` is one of those that the next conversion takes.
    fn has_input(&self, input: u8) -> bool {
        self.inputs[0] == input || self.is_differential() && self.inputs[1] == input
    }

    fn is_standby(&self) -> bool {
        self.asleep == Some(Mode::Standby.code())
    }

    /// Whether the ADC goes on in the sleep mode `mode`. Section 30.3.6, and
    /// DS80000902F section 2.3.1.
    fn runs_in(&self, mode: Option<u32>) -> bool {
        let runs_on = self.is_converting && self.is_free_running();
        match mode {
            None => true,
            Some(mode) if mode == Mode::Idle.code() => true,
            Some(mode) if mode == Mode::Standby.code() => self.ctrla & RUNSTDBY != 0 || runs_on,
            Some(_) => false,
        }
    }

    /// The modules that the settings select, as the bits of [`MODULES`].
    fn modules(&self) -> u8 {
        let is_internal = self.ctrlc & REFSEL >= INTERNAL;
        CONVERTER
            | if self.uses_amplifier() { AMPLIFIER } else { 0 }
            | if is_internal { REFERENCE } else { 0 }
            | if self.has_input(DACREF0) { DIVIDER } else { 0 }
            | if self.has_input(TEMPSENSE) { SENSOR } else { 0 }
    }

    /// The cycles that the module `module` takes to initialise.
    fn initialisation(&self, module: usize, cx: &BusCx) -> u64 {
        if module == 0 && cx.clock.nominal_hz() < 2_000_000 {
            return LEAST_CYCLES;
        }
        MODULES[module] * u64::from(self.ctrlc >> TIMEBASE_SHIFT)
    }

    /// Have the modules on that LOWLAT keeps on. The amplifier is one by PGAEN,
    /// also if it is not selected. Section 30.5.12.
    fn modules_follow(&mut self, cx: &mut BusCx) {
        let keeps = self.ctrla & (LOWLAT | ENABLE) == LOWLAT | ENABLE;
        let amplifier = if self.pgactrl & PGAEN != 0 { AMPLIFIER } else { 0 };
        let wanted = if keeps { self.modules() & !AMPLIFIER | amplifier } else { 0 };
        for (module, since) in self.since.iter_mut().enumerate() {
            let is_wanted = wanted >> module & 1 != 0;
            *since = is_wanted.then(|| since.unwrap_or(cx.cycle));
        }
        self.hasty &= if self.ctrla & LOWLAT != 0 { self.modules() | amplifier } else { 0 };
        let uses = self.is_enabled()
            && self.has_input(DACREF0)
            && (self.is_converting || wanted & DIVIDER != 0);
        References::request(Source::Dac(0), User::Converter, uses, cx);
    }

    /// Take in the event, and have those of the ADC last a cycle. That in which
    /// one ends.
    fn follow(&mut self, cx: &mut BusCx) -> Option<u64> {
        let net = self.wires.event;
        let (was_high, before) = self.event;
        let changes = cx.nets.changes(net) - before;
        let is_high = cx.nets.level(net).bit() == Some(true);
        self.event = (is_high, before + changes);
        let has_risen = if was_high { changes >= 2 } else { changes >= 1 };
        let is_heard = self.command & START == EVENT_TRIGGER && self.runs_in(self.asleep);
        if has_risen && is_heard {
            self.trigger(cx);
        }
        let (at, events) = self.raised;
        let events = if at == cx.cycle { events } else { 0 };
        self.wires.generators.drive(events, cx);
        (self.wires.generators.high() != 0).then_some(cx.cycle + 1)
    }

    /// Start a conversion. Section 30.3.3.2.
    fn trigger(&mut self, cx: &mut BusCx) {
        if !self.is_enabled() {
            return;
        }
        if self.is_converting {
            self.raise(TRIGOVR, cx.cycle, cx);
            return;
        }
        (self.requested, self.is_converting) = (Some(cx.cycle), true);
        self.modules_follow(cx);
    }

    /// Set `flags` in the cycle `at`, with their events. Table 30-8.
    fn raise(&mut self, flags: u8, at: u64, cx: &mut BusCx) {
        self.intflags |= flags;
        let bit = |flag: u8, event: u32| if flags & flag != 0 { event } else { 0 };
        let others = if self.raised.0 == at { self.raised.1 } else { 0 };
        self.raised = (at, others | bit(RESRDY, 1) | bit(SAMPRDY, 2) | bit(WCMP, 4));
        self.wires.generators.drive(self.raised.1, cx);
    }

    /// Check the settings of a conversion that was triggered in the cycle
    /// `from`, and say when its samples are taken.
    fn plan(&mut self, from: u64, cx: &mut BusCx) -> Result<Plan, PeripheralFault> {
        let uses_amplifier = self.uses_amplifier();
        let sampdur = u64::from(self.ctrle);
        let is_burst = self.is_accumulating() && !self.is_series();
        if uses_amplifier && self.pgactrl & PGAEN == 0 {
            return undefined("a conversion through the amplifier with PGAEN clear (ADC.PGACTRL)");
        }
        if uses_amplifier && is_burst && sampdur < LEAST_BURST_SAMPDUR {
            return undefined(
                "a burst through the amplifier with SAMPDUR below 11 (ADC.CTRLE.SAMPDUR)",
            );
        }
        let division = DIVISIONS[usize::from(self.ctrlb)];
        let hold = HOLDS[usize::from(self.pgactrl >> ADCPGASAMPDUR_SHIFT & 0b11)];
        self.clock_check(cx.clock.nominal_hz(), division, hold.1, cx);
        let modules = (0..MODULES.len()).filter(|&module| self.modules() >> module & 1 != 0);
        let mut hasty = self.hasty;
        if self.ctrla & LOWLAT == 0 && self.errata.has(Erratum::AdcAmplifierDelay) {
            hasty |= AMPLIFIER;
        }
        let (mut start, mut late) = (from, from);
        for module in modules {
            let at = self.since[module].unwrap_or(from) + self.initialisation(module, cx);
            let end = if hasty >> module & 1 != 0 { &mut late } else { &mut start };
            *end = at.max(*end);
        }
        if late > start {
            let by = match self.ctrla & LOWLAT {
                0 => {
                    "a conversion through the ADC's amplifier, which does not wait for its start \
                     without LOWLAT,"
                }
                _ => {
                    "a conversion of the ADC, which does not wait for what was selected before \
                     LOWLAT,"
                }
            };
            let (kind, time) = (FindingKind::Erratum, cx.time());
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        let (taken, ready) = (
            if uses_amplifier { 2 * sampdur + 2 } else { 2 * sampdur + 1 },
            if uses_amplifier { 2 * (sampdur + hold.0) + 31 } else { 2 * sampdur + 30 },
        );
        // Section 30.3.3.7.
        let half = division / 2;
        if self.inputs[0] == TEMPSENSE && sensor::is_short(half * taken, cx.clock.nominal_hz()) {
            let (kind, time) = (FindingKind::SetupTime, cx.time());
            let by = "a sample of the temperature sensor of less than 32 us";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        Ok(Plan {
            half,
            start,
            taken,
            ready: if self.mode() == 0 { ready - 8 } else { ready },
            period: if uses_amplifier { 2 * (sampdur + hold.0) + 4 } else { 2 * sampdur + 28 },
            samples: if is_burst { 1 << self.sampnum() } else { 1 },
        })
    }

    /// Report CLK_ADC, CLK_PER at `hz` divided by `division`, if it is out of
    /// its range (table 33-25), or too fast for the amplifier, which samples up
    /// to `hold_hz` (section 30.5.12), and a TIMEBASE of less than a
    /// microsecond.
    fn clock_check(&self, hz: u64, division: u64, hold_hz: u64, cx: &mut BusCx) {
        let mut report = |kind, by| {
            let time = cx.time();
            cx.report(Finding { kind, net: None, time, by, component: () });
        };
        let clk_adc = hz / division;
        let is_internal = self.ctrlc & REFSEL >= INTERNAL;
        let bias_hz = BIAS_HZ[usize::from(self.pgactrl >> PGABIASSEL_SHIFT & 0b11)];
        if clk_adc < 300_000 {
            report(FindingKind::ClockFrequency, "the ADC's clock, below 300 kHz");
        } else if is_internal && clk_adc > 3_000_000 {
            report(
                FindingKind::ClockFrequency,
                "the ADC's clock, above 3 MHz with an internal reference",
            );
        } else if clk_adc > 6_000_000 {
            report(FindingKind::ClockFrequency, "the ADC's clock, above 6 MHz");
        } else if self.uses_amplifier() && clk_adc > bias_hz {
            report(
                FindingKind::ClockFrequency,
                "the ADC's clock, above what the amplifier's PGABIASSEL is for",
            );
        } else if self.uses_amplifier() && clk_adc > hold_hz {
            report(FindingKind::ClockFrequency, "the ADC's clock, above what ADCPGASAMPDUR is for");
        }
        if u64::from(self.ctrlc >> TIMEBASE_SHIFT) * 1_000_000 < hz {
            report(FindingKind::SetupTime, "an ADC conversion with a TIMEBASE of less than 1 us");
        }
    }

    fn supply(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let Rails { vcc, gnd } = self.wires.rails;
        let volts = cx.nets.voltage(vcc, gnd);
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VDD" })
    }

    /// The voltage of `net`, if it is known, and a finding if it is not.
    fn voltage(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = cx.nets.voltage(net, self.wires.rails.gnd);
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// The reference that REFSEL selects. Section 30.5.3.
    fn reference(&self, cx: &mut BusCx) -> Result<Option<f64>, PeripheralFault> {
        Ok(match self.ctrlc & REFSEL {
            VDD => Some(self.supply(cx)?),
            VREFA => {
                let net = self.wires.vrefa.expect("every chip of the series has PA5");
                self.voltage(net, cx)
            }
            internal => {
                let level = usize::from(internal - INTERNAL);
                if self.supply(cx)? < self.levels.supply[level] {
                    return undefined("a reference that VDD is too low for (ADC.CTRLC.REFSEL)");
                }
                Some(self.levels.volts[level])
            }
        })
    }

    /// The voltage of the input that `input` selects, if it is known. Sections
    /// 30.5.13 and 30.5.14.
    fn input(
        &self,
        input: u8,
        is_negative: bool,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        Ok(match input {
            0x00 | 0x30 => Some(0.0),
            0x01..=0x0F if input < 8 || !is_negative => {
                let Some(net) = self.wires.pins[usize::from(input)] else {
                    return undefined(
                        "an input of the ADC that the package has no pin for (ADC.MUXPOS or \
                         MUXNEG)",
                    );
                };
                self.voltage(net, cx)
            }
            0x31 => Some(self.supply(cx)? / 10.0),
            // The formula is for the ten upper bits of a result against 1.024
            // V.
            TEMPSENSE if !is_negative => Some(self.sensor.volts(self.levels.volts[0], cx)?),
            DACREF0 => {
                let Some(dacref) = cx.shared::<Shared>().dacref else {
                    return Err(PeripheralFault::Unmodelled {
                        what: "DACREF0 as an input of the ADC while AC0 is disabled (ADC.MUXPOS \
                               or MUXNEG)",
                    });
                };
                let (volts, _) = self.dacref.voltage(Source::Dac(0), self.wires.rails, cx)?;
                Some(volts * f64::from(dacref) / 256.0)
            }
            _ => return undefined("a reserved input of the ADC (ADC.MUXPOS or MUXNEG)"),
        })
    }

    /// Take the input, and return its code of 12 bits, or 8, if the voltages
    /// are known. Section 30.3.3.3.
    fn convert(&mut self, cx: &mut BusCx) -> Result<Option<i32>, PeripheralFault> {
        let reference = self.reference(cx)?;
        let positive = self.input(self.inputs[0], false, cx)?;
        let negative = match self.is_differential() {
            true => self.input(self.inputs[1], true, cx)?,
            false => Some(0.0),
        };
        let gain = match self.uses_amplifier() {
            true => f64::from(1 << (self.pgactrl >> GAIN_SHIFT)),
            false => 1.0,
        };
        let (steps, least) = if self.is_differential() { (2048.0, -2048.0) } else { (4096.0, 0.0) };
        let code =
            positive.zip(negative).zip(reference).map(|((positive, negative), reference)| {
                // Within a microvolt, as the voltages of sources are given.
                let volts = (positive - negative) * gain + 1e-7;
                (volts * steps / reference).floor().clamp(least, least + 4095.0) as i32
            });
        Ok(code.map(|code| if self.mode() == 0 { code >> 4 } else { code }))
    }

    /// Start the accumulator again with a burst, or after the last series.
    /// Section 30.3.3.1.
    fn begin(&mut self) {
        if !self.is_series() || self.count == 0 {
            (self.sum, self.count) = (Some(0), 0);
        }
    }

    /// Whether the window comparator matches `output`, 16 bits of a sample or a
    /// result. Section 30.5.4.
    fn is_match(&self, output: Option<u16>) -> bool {
        let value = |bits: u16| match self.is_differential() {
            true => i32::from(bits as i16),
            false => i32::from(bits),
        };
        let (low, high) = (value(self.low), value(self.high));
        output.map(value).is_some_and(|output| match self.ctrld & WINCM {
            1 => output < low,
            2 => output > high,
            3 => low < output && output < high,
            4 => output < low || output > high,
            _ => false,
        })
    }

    /// Have `code` in SAMPLE in the cycle `at`, and in the accumulator. Table
    /// 30-4.
    fn sample_put(&mut self, code: Option<i32>, at: u64, cx: &mut BusCx) {
        self.sum = self.sum.zip(code).map(|(sum, code)| sum + code);
        self.count += 1;
        self.sample = code.map(|code| self.adjusted(code) as u16);
        let mut flags = SAMPRDY;
        if std::mem::replace(&mut self.unread[1], true) {
            flags |= SAMPOVR;
        }
        if self.ctrld & WINSRC != 0 && self.is_match(self.sample) {
            flags |= WCMP;
        }
        self.raise(flags, at, cx);
    }

    /// `code` as LEFTADJ has it, which has no effect at 8 bits.
    fn adjusted(&self, code: i32) -> i32 {
        if self.ctrlf & LEFTADJ != 0 && self.mode() != 0 { code << 4 } else { code }
    }

    /// End a conversion in the cycle `at`. Whether another follows.
    fn complete(&mut self, at: u64, cx: &mut BusCx) -> bool {
        if !self.is_series() || self.count >= 1 << self.sampnum() {
            self.result_put(at, cx);
            self.count = 0;
        }
        self.is_converting = self.is_free_running();
        if !self.is_converting {
            self.end();
            // An interrupt wakes the chip while the clock still runs.
            if self.interrupts(at + 1) == 0 {
                self.clock_follow(cx);
            }
        }
        self.modules_follow(cx);
        self.is_converting
    }

    /// Have the sum in RESULT in the cycle `at`. Tables 30-2 and 30-3.
    fn result_put(&mut self, at: u64, cx: &mut BusCx) {
        let is_left = self.ctrlf & LEFTADJ != 0;
        let result = self.sum.map(|sum| match self.sampnum() {
            _ if !self.is_accumulating() => self.adjusted(sum),
            number @ 5.. if self.has_scaling() => sum >> (number - 4),
            number if self.has_scaling() && is_left => sum << (4 - number),
            _ => sum,
        });
        self.result = result.map(i32::cast_unsigned);
        let mut flags = RESRDY;
        if std::mem::replace(&mut self.unread[0], true) {
            flags |= RESOVR;
        }
        if self.ctrld & WINSRC == 0 && self.is_match(self.result.map(|result| result as u16)) {
            flags |= WCMP;
        }
        self.raise(flags, at, cx);
    }

    /// IMMEDIATE goes back to STOP as a conversion ends. Section 30.5.11.
    fn end(&mut self) {
        if self.command & START == IMMEDIATE {
            self.command &= !START;
        }
    }

    fn cut(&mut self) {
        self.cuts = self.cuts.wrapping_add(1);
        (self.requested, self.is_converting) = (None, false);
        self.end();
    }

    /// Refuse a write that gives `register` another value, `value`, during a
    /// conversion that depends on it. Section 30.3.3.5.
    fn still(&self, register: u8, value: u8) -> Result<(), PeripheralFault> {
        if self.is_converting && register != value {
            return undefined("a change of the ADC's settings during a conversion");
        }
        Ok(())
    }

    /// Refuse the same between the samples of a series.
    fn series_still(&self, register: u8, value: u8) -> Result<(), PeripheralFault> {
        if self.count != 0 && self.is_series() && register != value {
            return undefined("a change of SAMPNUM or DIFF within a series of the ADC");
        }
        Ok(())
    }

    fn ctrla_write(&mut self, value: u8, cx: &mut BusCx) {
        if value & !self.ctrla & LOWLAT != 0 && self.errata.has(Erratum::AdcLowLatency) {
            let amplifier = if self.pgactrl & PGAEN != 0 { AMPLIFIER } else { 0 };
            self.hasty = self.modules() | amplifier;
            if self.ctrlc >> TIMEBASE_SHIFT == 0 {
                self.hasty &= !CONVERTER;
            }
        }
        self.ctrla = value & (RUNSTDBY | LOWLAT | ENABLE);
        if !self.is_enabled() {
            self.cut();
        }
        self.modules_follow(cx);
    }

    fn ctrlc_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.still(self.ctrlc, value)?;
        if matches!(value & REFSEL, 1 | 3) {
            return undefined("a reserved reference of the ADC (ADC.CTRLC.REFSEL)");
        }
        if (self.ctrlc ^ value) & REFSEL != 0 {
            // "Changing to one of the internal references".
            self.since[REFERENCE.trailing_zeros() as usize] = None;
            self.hasty &= !REFERENCE;
        }
        self.ctrlc = value;
        self.modules_follow(cx);
        Ok(())
    }

    fn ctrlf_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let value = value & (FREERUN | LEFTADJ | SAMPNUM);
        self.still(self.ctrlf & !FREERUN, value & !FREERUN)?;
        self.series_still(self.sampnum(), value & SAMPNUM)?;
        if value & SAMPNUM > MOST_SAMPNUM {
            return undefined("a reserved number of samples (ADC.CTRLF.SAMPNUM)");
        }
        self.ctrlf = value;
        Ok(())
    }

    fn command_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = value & (DIFF | 0b111 << MODE_SHIFT | START);
        if value >> MODE_SHIFT & 0b111 > 5 {
            return undefined("a reserved mode of the ADC (ADC.COMMAND.MODE)");
        }
        if value & START > EVENT_TRIGGER {
            return undefined("a reserved start of a conversion (ADC.COMMAND.START)");
        }
        if value & START == STOP {
            if self.is_converting {
                self.cut();
            }
        } else {
            self.still(self.command & !START, value & !START)?;
        }
        if value >> MODE_SHIFT & 0b111 < 2 {
            self.count = 0;
        }
        self.series_still(self.command & DIFF, value & DIFF)?;
        self.command = value;
        if value & START == IMMEDIATE {
            self.trigger(cx);
            if !self.is_enabled() {
                self.command &= !START;
            }
        }
        self.modules_follow(cx);
        Ok(())
    }

    fn pgactrl_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.still(self.pgactrl, value)?;
        if value >> GAIN_SHIFT > 4 {
            return undefined("a reserved gain of the ADC's amplifier (ADC.PGACTRL.GAIN)");
        }
        if value >> ADCPGASAMPDUR_SHIFT & 0b11 == 3 {
            return undefined("a reserved ADC.PGACTRL.ADCPGASAMPDUR");
        }
        self.pgactrl = value;
        self.modules_follow(cx);
        Ok(())
    }

    /// Write MUXPOS, or MUXNEG if `which` is 1.
    fn mux_write(
        &mut self,
        which: usize,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.still(self.inputs[which] | self.via, value)?;
        if value & VIA > VIA_PGA {
            return undefined("a reserved way to the ADC (ADC.MUXPOS or MUXNEG, VIA)");
        }
        (self.inputs[which], self.via) = (value & MUX, value & VIA);
        self.modules_follow(cx);
        if self.command & START == [MUXPOS_WRITE, MUXNEG_WRITE][which] {
            self.trigger(cx);
        }
        Ok(())
    }

    /// Keep the main clock running in standby mode while the ADC needs it.
    fn clock_follow(&self, cx: &mut BusCx) {
        // The TCBs have the first two, and the ADCs of the 1-series these.
        let bit = 1 << 2;
        let waits = self.ctrla & RUNSTDBY != 0 && self.command & START == EVENT_TRIGGER;
        let is_needed = self.is_standby() && self.is_enabled() && (self.is_converting || waits);
        let users = cx.shared::<Shared>().clock_users;
        let new = if is_needed { users | bit } else { users & !bit };
        if new != users {
            cx.shared_mut::<Shared>().clock_users = new;
        }
    }

    /// The 16-bit register at `offset`.
    fn threshold(&mut self, offset: u32) -> &mut u16 {
        if offset & !1 == WINLT { &mut self.low } else { &mut self.high }
    }

    /// Report that the program reads the unknown `what`.
    fn unknown_report(what: &'static str, cx: &mut BusCx) {
        cx.report(Finding::undefined_register(cx.time(), what));
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let value = match offset {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            CTRLC => self.ctrlc,
            CTRLD => self.ctrld,
            INTCTRL => self.intctrl,
            INTFLAGS => self.intflags,
            STATUS => {
                let mut since = self.since.iter().enumerate();
                let settles = since.any(|(module, since)| {
                    let is_waited_for = self.hasty >> module & 1 == 0;
                    is_waited_for
                        && since
                            .is_some_and(|since| since + self.initialisation(module, cx) > cx.cycle)
                });
                (self.is_converting || settles).into()
            }
            DBGCTRL => self.dbgctrl,
            CTRLE => self.ctrle,
            CTRLF => self.ctrlf,
            COMMAND => self.command,
            PGACTRL => self.pgactrl,
            MUXPOS | MUXNEG => self.inputs[(offset - MUXPOS) as usize] | self.via,
            // Section 30.5.6. The low byte keeps the others in TEMP.
            RESULT => {
                self.intflags &= !RESRDY;
                self.unread[0] = false;
                if self.result.is_none() {
                    Regs::unknown_report("RESULT of the ADC after an unknown voltage", cx);
                }
                let [low, others @ ..] = self.result.unwrap_or(0).to_le_bytes();
                self.temp = others;
                low
            }
            SAMPLE => {
                self.intflags &= !SAMPRDY;
                self.unread[1] = false;
                if self.sample.is_none() {
                    Regs::unknown_report("SAMPLE of the ADC after an unknown voltage", cx);
                }
                let [low, high] = self.sample.unwrap_or(0).to_le_bytes();
                self.temp[0] = high;
                low
            }
            WINLT | WINHT => {
                let [low, high] = self.threshold(offset).to_le_bytes();
                self.temp[0] = high;
                low
            }
            0x11..=0x13 => self.temp[(offset - RESULT - 1) as usize],
            0x15 | 0x1D | 0x1F => self.temp[0],
            TEMP..=0x1A => self.temp[(offset - TEMP) as usize],
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (offset, value) = (addr - self.base, value as u8);
        match offset {
            CTRLA => self.ctrla_write(value, cx),
            CTRLB => {
                self.still(self.ctrlb, value & 0b1111)?;
                self.ctrlb = value & 0b1111;
            }
            CTRLC => self.ctrlc_write(value, cx)?,
            CTRLD => {
                if value & WINCM > 4 {
                    return undefined("a reserved window comparator mode (ADC.CTRLD.WINCM)");
                }
                self.ctrld = value & (WINSRC | WINCM);
            }
            INTCTRL => self.intctrl = value & 0b11_1111,
            INTFLAGS => self.intflags &= !value,
            STATUS => return undefined("a write of the ADC's status (ADC.STATUS)"),
            DBGCTRL => self.dbgctrl = value & 1,
            CTRLE => {
                self.still(self.ctrle, value)?;
                self.ctrle = value;
            }
            CTRLF => self.ctrlf_write(value)?,
            COMMAND => self.command_write(value, cx)?,
            PGACTRL => self.pgactrl_write(value, cx)?,
            MUXPOS => self.mux_write(0, value, cx)?,
            MUXNEG => self.mux_write(1, value, cx)?,
            RESULT..TEMP => return undefined("a write of the ADC's result (ADC.RESULT or SAMPLE)"),
            TEMP..=0x1A => self.temp[(offset - TEMP) as usize] = value,
            WINLT | WINHT => self.temp[0] = value,
            0x1D | 0x1F => *self.threshold(offset) = u16::from_le_bytes([self.temp[0], value]),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        // DS80000902F section 2.3.1.
        let is_deep = self.asleep.is_some_and(|mode| mode != Mode::Idle.code());
        let is_mute = is_deep && (self.ctrla & LOWLAT != 0 || self.ctrlf & FREERUN != 0);
        if self.raised.0 >= cycle || is_mute {
            return 0;
        }
        let due = self.intflags & self.intctrl;
        let (result, sample) = match self.ctrld & WINSRC {
            0 => (RESRDY | WCMP, SAMPRDY),
            _ => (RESRDY, SAMPRDY | WCMP),
        };
        u64::from(due & (TRIGOVR | SAMPOVR | RESOVR) != 0) << self.interrupts.error
            | u64::from(due & result != 0) << self.interrupts.result
            | u64::from(due & sample != 0) << self.interrupts.sample
    }

    /// Which of its events a channel has.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number == USED {
            self.wires.generators.use_only(signal);
        }
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if self.is_converting && !self.runs_in(mode) {
            if mode == Some(Mode::Standby.code()) {
                return Err(PeripheralFault::Unmodelled {
                    what: "standby mode during a conversion of the ADC without RUNSTDBY, which \
                           finishes it first",
                });
            }
            self.cut();
        }
        self.asleep = mode;
        self.modules_follow(cx);
        self.clock_follow(cx);
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.wires.generators.drive(0, cx);
        self.clone_from(initial);
        self.event = (false, cx.nets.changes(self.wires.event));
    }
}

#[cfg(test)]
mod tests;
