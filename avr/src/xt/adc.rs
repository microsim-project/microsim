//! The analog to digital converter. DS40002204A chapter 30.
//!
//! # Timing
//!
//! The prescaler starts with a conversion, whose first cycle of CLK_ADC comes
//! PRESC / 2 + 2 cycles after the write of STCONV (section 30.3.2.2). INITDLY
//! follows for the first conversion after the ADC is enabled, after it gets an
//! internal reference, and after standby mode. A sample then takes 2 cycles of
//! CLK_ADC and those of SAMPDLY and SAMPLEN, at whose end the input is taken,
//! and the conversion is over 11 later (section 30.3.2.3). The samples that are
//! accumulated follow each other, as do the conversions in free-running mode.
//! In Microchip's simulator the flag is set PRESC / 4 + 1 cycles later, and
//! INITDLY is two cycles of CLK_ADC shorter.
//!
//! An event starts a conversion as a write of STCONV would at the edge after
//! it. One that comes during a conversion does nothing.
//!
//! # Result
//!
//! Section 30.3.2.5 has 1023 · VIN / VREF, but section 30.2.2.1 has the ADC
//! convert "in 2^n steps", with the highest code read as 2^n - 1. The model
//! takes the latter, VIN · 1024 / VREF, as with the classic chips, and has
//! neither the half step by which figure 30-2 shifts the transitions nor the
//! offset error of table 36-27. Its input has no resistance or capacitance.
//!
//! # Silicon errata
//!
//! Every chip has those of DS80000886C sections 2.4.3, 2.4.4 and 2.4.7. CLK_ADC
//! above 1.5 MHz is a finding with DUTYCYC set or VDD below 2.7 V, and clearing
//! FREERUN during a conversion faults.
//!
//! [`Errata`] has the others. SAMPLEN together with SAMPDLY or ASDV faults, and
//! so does disabling the ADC during a conversion that an event started, and a
//! write of CTRLB, CTRLC, SAMPCTRL, MUXPOS, WINLT or WINHT in free-running
//! mode. The flags are cleared by a read of RESH, not of RESL.
//!
//! # Sleep
//!
//! In standby mode with RUNSTBY the clock is taken to run on while the ADC
//! converts or waits for events. A conversion as the chip goes to a sleep mode
//! that stops it faults, as its result is invalid.
//!
//! # Not modelled
//!
//! Changes of what else a conversion in progress depends on, and a conversion
//! of the [temperature sensor](super::sensor) against another reference than
//! 1.1 V. Both fault.
// TODO: measure on an ATtiny1614 when RESRDY is set, where the codes change,
// and how long INITDLY takes.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::description::ModelledRegister;
use super::errata::{Errata, Erratum};
use super::pins::Shared;
use super::sensor::{self, Sensor};
use super::slpctrl::Mode;
use super::temp::Temp;
use super::vref::{Levels, References, Source, User};

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const CTRLC: u32 = 0x02;
const CTRLD: u32 = 0x03;
const CTRLE: u32 = 0x04;
const SAMPCTRL: u32 = 0x05;
const MUXPOS: u32 = 0x06;
const COMMAND: u32 = 0x08;
const EVCTRL: u32 = 0x09;
const INTCTRL: u32 = 0x0A;
const INTFLAGS: u32 = 0x0B;
const DBGCTRL: u32 = 0x0C;
const TEMP: u32 = 0x0D;
const RES: u32 = 0x10;
const WINLT: u32 = 0x12;
const WINHT: u32 = 0x14;
const CALIB: u32 = 0x16;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 30.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("CTRLC", CTRLC),
    zeroed("CTRLD", CTRLD),
    zeroed("CTRLE", CTRLE),
    zeroed("SAMPCTRL", SAMPCTRL),
    zeroed("MUXPOS", MUXPOS),
    zeroed("COMMAND", COMMAND),
    zeroed("EVCTRL", EVCTRL),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("TEMP", TEMP),
    zeroed("RES", RES),
    zeroed("WINLT", WINLT),
    zeroed("WINHT", WINHT),
    ModelledRegister { name: "CALIB", offset: CALIB, reset: Some(1) },
];

/// The bits of CTRLA. Section 30.5.1.
const RUNSTBY: u8 = 1 << 7;
const RESSEL: u8 = 1 << 2;
const FREERUN: u8 = 1 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of CTRLC. Section 30.5.3.
const SAMPCAP: u8 = 1 << 6;
const REFSEL: u8 = 0b11 << 4;
const INTERNAL: u8 = 0 << 4;
const VDD: u8 = 1 << 4;
const VREFA: u8 = 2 << 4;
const PRESC: u8 = 0b111;

/// The bits of CTRLD. Section 30.5.4.
const INITDLY_SHIFT: u8 = 5;
const ASDV: u8 = 1 << 4;
const SAMPDLY: u8 = 0b1111;

/// The bits of INTFLAGS and INTCTRL. Section 30.5.11.
const WCMP: u8 = 1 << 1;
const RESRDY: u8 = 1 << 0;

/// The pins of an ADC.
pub const PINS: usize = 12;

/// The cycles of CLK_ADC that a sample takes at least, and those from its end
/// to the result. Section 30.3.2.3.
const SAMPLING: u64 = 2;
const CONVERTING: u64 = 11;

/// MUXPOS for the temperature sensor of ADC0, and the setting of the reference
/// that it needs, 1.1 V. Sections 30.5.7 and 18.5.1.
const TEMPSENSE: u8 = 0x1E;
const INT11V: u8 = 1;

/// What reads the input, in findings.
const BY: &str = "the ADC";

/// An input besides the pins. Section 30.5.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Input {
    /// The net of a pin, or of a DAC.
    Net(NetId),
    /// The ADC's own reference from VREF.
    Internal,
    Temperature,
    Ground,
}

/// What the ADC is connected to.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    pub rails: Rails,
    /// The pins, those that the package has.
    pub pins: [Option<NetId>; PINS],
    pub vrefa: Option<NetId>,
    /// The outputs of the DACs.
    pub dacs: [Option<NetId>; 3],
    /// What it gets from the event system.
    pub event: NetId,
}

/// The vectors.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub result: u32,
    pub window: u32,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    number: usize,
    interrupts: Interrupts,
    wires: Wires,
    levels: Levels,
    sensor: Sensor,
    /// From which cycle the temperature sensor is on.
    sensor_since: Option<u64>,
    ctrla: u8,
    ctrlb: u8,
    ctrlc: u8,
    ctrld: u8,
    ctrle: u8,
    sampctrl: u8,
    muxpos: u8,
    has_event: bool,
    intctrl: u8,
    intflags: u8,
    /// The cycle in which a flag was set last.
    raised: u64,
    dbgctrl: u8,
    temp: Temp,
    /// The result, unless nobody knows it.
    result: Option<u16>,
    low: u16,
    high: u16,
    has_short_duty: bool,
    /// From which cycle a conversion was asked for.
    requested: Option<u64>,
    /// The cycle up to which it is not sure whether that conversion takes a
    /// change of MUXPOS and REFSEL. Section 30.3.2.4.1.
    unlocked: u64,
    /// STCONV.
    is_converting: bool,
    is_by_event: bool,
    /// INITDLY comes before the next conversion.
    starts: bool,
    /// How often a conversion was cut short.
    cuts: u32,
    /// The level of the event, and how often it had changed.
    event: (bool, u64),
    asleep: Option<u32>,
}

pub type Adc = Async<Regs>;

/// The ADC with the number `number` at `base`.
pub fn new(
    base: u16,
    number: usize,
    interrupts: Interrupts,
    wires: Wires,
    levels: Levels,
    sensor: Sensor,
    errata: Errata,
) -> Adc {
    let regs = Regs {
        base: base.into(),
        errata,
        number,
        interrupts,
        wires,
        levels,
        sensor,
        sensor_since: None,
        ctrla: 0,
        ctrlb: 0,
        ctrlc: 0,
        ctrld: 0,
        ctrle: 0,
        sampctrl: 0,
        muxpos: 0,
        has_event: false,
        intctrl: 0,
        intflags: 0,
        raised: 0,
        dbgctrl: 0,
        temp: Temp::default(),
        result: Some(0),
        low: 0,
        high: 0,
        has_short_duty: true,
        requested: None,
        unlocked: 0,
        is_converting: false,
        is_by_event: false,
        starts: false,
        cuts: 0,
        event: (false, 0),
        asleep: None,
    };
    Async::new(regs, behaviour)
}

/// A conversion was cut short.
struct Cut;

/// Convert as asked.
async fn behaviour(cx: Cx<Regs>) {
    let event = cx.regs(|regs| regs.wires.event);
    loop {
        cx.access(|regs, bus| regs.event_take_in(bus));
        if let Some(from) = cx.regs(|regs| regs.requested.take()) {
            // A cut leaves nothing to do.
            let _ = convert(&cx, from).await;
        } else {
            first([cx.written(), cx.changed(event)]).await;
        }
    }
}

/// Convert from the cycle `from` on, until there is no conversion any more.
async fn convert(cx: &Cx<Regs>, from: u64) -> Result<(), Cut> {
    let cuts = cx.regs(|regs| regs.cuts);
    let fallible = |result: Result<u64, PeripheralFault>| {
        result.map_err(|fault| {
            cx.fault(fault);
            Cut
        })
    };
    let division = fallible(cx.access(Regs::check))?;
    let mut at = from + division / 2 + 2;
    cx.regs(|regs| regs.unlocked = at + division);
    if cx.regs(|regs| std::mem::take(&mut regs.starts)) {
        let setting = cx.regs(|regs| regs.ctrld >> INITDLY_SHIFT);
        at += division * [0, 16, 32, 64, 128, 256][usize::from(setting)];
    }
    loop {
        let (input, reference) = cx.regs(|regs| (regs.muxpos, regs.ctrlc & REFSEL));
        let mut sum = Some(0);
        for _ in 0..1 << cx.regs(|regs| regs.ctrlb) {
            let delay = cx.regs(Regs::sample_delay);
            at += division * (delay + SAMPLING);
            until(cx, at, cuts).await?;
            let code = cx.access(|regs, bus| regs.sample(input, reference, bus));
            let code = code.map_err(|fault| {
                cx.fault(fault);
                Cut
            })?;
            sum = sum.zip(code).map(|(sum, code)| sum + code);
            at += division * CONVERTING;
            until(cx, at, cuts).await?;
        }
        if !cx.regs(|regs| regs.complete(sum, at)) {
            return Ok(());
        }
    }
}

/// Wait for the cycle `at`, unless the conversion is cut short: `cuts` was as
/// it began.
async fn until(cx: &Cx<Regs>, at: u64, cuts: u32) -> Result<(), Cut> {
    let event = cx.regs(|regs| regs.wires.event);
    while cx.now() < at {
        first([cx.until(at), cx.written(), cx.changed(event)]).await;
        cx.access(|regs, bus| regs.event_take_in(bus));
        if cx.regs(|regs| regs.cuts) != cuts {
            return Err(Cut);
        }
    }
    Ok(())
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    fn is_enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn is_free_running(&self) -> bool {
        self.ctrla & FREERUN != 0
    }

    /// Whether the ADC goes on in the sleep mode `mode`.
    fn runs_in(&self, mode: Option<u32>) -> bool {
        mode.is_none_or(|mode| self.ctrla & RUNSTBY != 0 && mode == Mode::Standby.code())
    }

    /// Request the ADC's own reference while something needs it, and have the
    /// temperature sensor on while it is selected.
    fn sources_follow(&mut self, cx: &mut BusCx) {
        let is_on = self.is_enabled() && self.runs_in(self.asleep);
        let has_sensor = is_on && self.number == 0 && self.muxpos == TEMPSENSE;
        self.sensor_since = has_sensor.then(|| self.sensor_since.unwrap_or(cx.cycle));
        let is_input = self.muxpos == 0x1D;
        let uses = is_on && (self.ctrlc & REFSEL == INTERNAL || is_input);
        References::request(Source::Adc(self.number), User::Converter, uses, cx);
    }

    /// Have an event start a conversion.
    fn event_take_in(&mut self, cx: &BusCx) {
        let net = self.wires.event;
        let (was_high, before) = self.event;
        let changes = cx.nets.changes(net) - before;
        let is_high = cx.nets.level(net).bit() == Some(true);
        self.event = (is_high, before + changes);
        let has_risen = if was_high { changes >= 2 } else { changes >= 1 };
        let is_heard = self.has_event && self.is_enabled() && self.runs_in(self.asleep);
        if has_risen && is_heard && !self.is_converting {
            (self.requested, self.is_converting, self.is_by_event) = (Some(cx.cycle), true, true);
        }
    }

    /// How many cycles of CLK_PER one of CLK_ADC has.
    fn division(&self) -> u64 {
        2 << (self.ctrlc & PRESC)
    }

    /// Check the settings of a conversion that begins. How many cycles CLK_ADC
    /// has.
    fn check(&mut self, cx: &mut BusCx) -> Result<u64, PeripheralFault> {
        let has_delay = self.ctrld & (ASDV | SAMPDLY) != 0;
        if self.sampctrl != 0 && has_delay && self.errata.has(Erratum::AdcSampleLength) {
            return undefined(
                "a conversion with SAMPLEN and SAMPDLY or ASDV, whose length an erratum makes \
                 unpredictable (ADC.SAMPCTRL)",
            );
        }
        let source = Source::Adc(self.number);
        let is_external = self.ctrlc & REFSEL == VREFA;
        if is_external && cx.shared::<Shared>().references.is_forced(source) {
            return undefined("a conversion against VREFA with ADCnREFEN set (VREF.CTRLB)");
        }
        let division = self.division();
        let hz = cx.clock.nominal_hz() / division;
        let level = cx.shared::<Shared>().references.level(source);
        let is_lowest = self.ctrlc & REFSEL == INTERNAL && level == 0;
        let mut report = |kind, by| {
            let time = cx.time();
            cx.report(Finding { kind, net: None, time, by, component: () });
        };
        // Section 30.3.2.2, and table 36-26.
        let is_short = self.ctrla & RESSEL != 0;
        if is_lowest && !is_short && hz > 260_000 {
            report(
                FindingKind::ClockFrequency,
                "the ADC's clock, above 260 kHz with the reference at 0.55 V",
            );
        } else if hz > if is_short { 2_000_000 } else { 1_500_000 } {
            report(
                FindingKind::ClockFrequency,
                "the ADC's clock, above 1.5 MHz, or 2 MHz at 8 bits",
            );
        } else if hz < 50_000 {
            report(FindingKind::ClockFrequency, "the ADC's clock, below 50 kHz");
        } else if hz > 1_500_000 && self.has_short_duty {
            report(FindingKind::Erratum, "the ADC's clock, above 1.5 MHz with DUTYCYC set");
        } else if hz > 1_500_000 && self.supply(cx)? < 2.7 {
            let (kind, time) = (FindingKind::Erratum, cx.time());
            let by = "the ADC's clock, above 1.5 MHz with VDD below 2.7 V";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        Ok(division)
    }

    /// How many cycles of CLK_ADC the sample that begins takes longer.
    fn sample_delay(&mut self) -> u64 {
        let delay = self.ctrld & SAMPDLY;
        if self.ctrld & ASDV != 0 {
            self.ctrld = self.ctrld & !SAMPDLY | (delay + 1) & SAMPDLY;
        }
        u64::from(delay) + u64::from(self.sampctrl)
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

    /// The ADC's own reference, with a finding if it has not started.
    fn internal(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let (volts, ready) = self.levels.voltage(Source::Adc(self.number), self.wires.rails, cx)?;
        if cx.time() < ready {
            let (kind, time) = (FindingKind::SetupTime, cx.time());
            let by = "an ADC conversion within the start-up time of its voltage reference";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        Ok(volts)
    }

    /// The input that MUXPOS selects with `muxpos`. Section 30.5.7.
    fn input(&self, muxpos: u8) -> Result<Input, PeripheralFault> {
        let net = match (muxpos, self.number) {
            (0..=0x0B, _) => self.wires.pins[usize::from(muxpos)],
            (0x1B, 1) => self.wires.dacs[2],
            (0x1C, _) => self.wires.dacs[0],
            (0x1D, _) => return Ok(Input::Internal),
            (TEMPSENSE, 1) => self.wires.dacs[1],
            (TEMPSENSE, _) => return Ok(Input::Temperature),
            (0x1F, _) => return Ok(Input::Ground),
            _ => return undefined("a reserved input of the ADC (ADC.MUXPOS)"),
        };
        let missing = "an input of the ADC that the package has no pin for (ADC.MUXPOS)";
        net.map(Input::Net).ok_or(PeripheralFault::Undefined { what: missing })
    }

    /// The voltage of the temperature sensor against the reference `reference`
    /// of REFSEL, with a finding if it has started too late, or if its sample,
    /// which ends now, is too short.
    fn temperature(&self, reference: u8, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let level = cx.shared::<Shared>().references.level(Source::Adc(self.number));
        if reference != INTERNAL || level != INT11V {
            return undefined(
                "a conversion of the temperature sensor against another reference than that of \
                 1.1 V (ADC.CTRLC.REFSEL and VREF.CTRLA)",
            );
        }
        let length = (SAMPLING + u64::from(self.sampctrl)) * self.division();
        let sampled = cx.cycle - length;
        let running = sampled.saturating_sub(self.sensor_since.unwrap_or(sampled));
        let hz = cx.clock.nominal_hz();
        for (cycles, by) in [
            (running, "a sample of the temperature sensor within 32 us of its start"),
            (length, "a sample of the temperature sensor of less than 32 us"),
        ] {
            if sensor::is_short(cycles, hz) {
                let (kind, time) = (FindingKind::SetupTime, cx.time());
                cx.report(Finding { kind, net: None, time, by, component: () });
            }
        }
        self.sensor.volts(self.levels.volts[usize::from(INT11V)], cx)
    }

    /// Convert the input that `muxpos` selects against the reference
    /// `reference` of REFSEL. The code, if the voltages are known.
    fn sample(
        &self,
        muxpos: u8,
        reference: u8,
        cx: &mut BusCx,
    ) -> Result<Option<u16>, PeripheralFault> {
        let input = self.input(muxpos)?;
        let refsel = reference;
        let reference = match refsel {
            INTERNAL => Some(self.internal(cx)?),
            VDD => Some(self.supply(cx)?),
            VREFA => {
                let net = self.wires.vrefa.ok_or(PeripheralFault::Undefined {
                    what: "VREFA for an ADC that has no such pin (ADC.CTRLC.REFSEL)",
                })?;
                self.voltage(net, cx)
            }
            _ => return undefined("a reserved reference of the ADC (ADC.CTRLC.REFSEL)"),
        };
        let volts = match input {
            Input::Net(net) => self.voltage(net, cx),
            Input::Internal => Some(self.internal(cx)?),
            Input::Temperature => Some(self.temperature(refsel, cx)?),
            Input::Ground => Some(0.0),
        };
        let code = volts.zip(reference).map(|(volts, reference)| {
            // Within a microvolt, as the voltages of sources are given.
            ((volts + 1e-7) * 1024.0 / reference).floor().clamp(0.0, 1023.0) as u16
        });
        Ok(code.map(|code| if self.ctrla & RESSEL != 0 { code >> 2 } else { code }))
    }

    /// End a conversion with `result` in the cycle `at`. Whether another
    /// follows.
    fn complete(&mut self, result: Option<u16>, at: u64) -> bool {
        self.result = result;
        let is_in_window = result.is_some_and(|result| match self.ctrle {
            1 => result < self.low,
            2 => result > self.high,
            3 => self.low < result && result < self.high,
            4 => result < self.low || result > self.high,
            _ => false,
        });
        self.intflags |= RESRDY | if is_in_window { WCMP } else { 0 };
        self.raised = at;
        self.is_converting = self.is_free_running();
        self.is_by_event &= self.is_converting;
        self.is_converting
    }

    fn cut(&mut self) {
        self.cuts = self.cuts.wrapping_add(1);
        (self.requested, self.is_converting, self.is_by_event) = (None, false, false);
    }

    /// Refuse a write of a register that a conversion in progress depends on.
    fn still(&self) -> Result<(), PeripheralFault> {
        match self.is_converting {
            true => undefined("a change of the ADC's settings during a conversion"),
            false => Ok(()),
        }
    }

    /// Refuse a write of a register that an erratum has go wrong in
    /// free-running mode.
    fn free_running_still(&self) -> Result<(), PeripheralFault> {
        let is_running = self.is_converting && self.is_free_running();
        if is_running && self.errata.has(Erratum::AdcFreeRunning) {
            return undefined(
                "a write of CTRLB, CTRLC, SAMPCTRL, MUXPOS, WINLT or WINHT of the ADC in \
                 free-running mode, which an erratum has not sure to work",
            );
        }
        Ok(())
    }

    /// Refuse a write of MUXPOS or REFSEL while a conversion may take it or
    /// not. In free-running mode the conversion after the one in progress is
    /// the first to take it. Section 30.3.2.4.1.
    fn unlocked(&self, cycle: u64) -> Result<(), PeripheralFault> {
        if self.is_converting && cycle < self.unlocked {
            return undefined(
                "a change of MUXPOS or REFSEL within a cycle of CLK_ADC of the start of a \
                 conversion, which may take it (ADC.MUXPOS or CTRLC)",
            );
        }
        Ok(())
    }

    fn ctrla_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let value = value & (RUNSTBY | RESSEL | FREERUN | ENABLE);
        if self.is_converting && value & ENABLE == 0 {
            if self.is_by_event && self.errata.has(Erratum::AdcPendingEvent) {
                return undefined(
                    "disabling the ADC during a conversion that an event started, which an \
                     erratum has stay pending (ADC.CTRLA.ENABLE)",
                );
            }
            self.cut();
        } else if self.is_converting && (self.ctrla ^ value) & RESSEL != 0 {
            return self.still();
        } else if self.is_converting && self.ctrla & !value & FREERUN != 0 {
            return undefined(
                "clearing FREERUN during a conversion, after which an erratum may have one more \
                 (ADC.CTRLA.FREERUN)",
            );
        }
        self.starts |= !self.is_enabled() && value & ENABLE != 0;
        self.ctrla = value;
        Ok(())
    }

    fn ctrlc_write(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let value = value & (SAMPCAP | REFSEL | PRESC);
        self.free_running_still()?;
        if (self.ctrlc ^ value) & !REFSEL != 0 {
            self.still()?;
        }
        self.unlocked(cycle)?;
        if value & REFSEL == REFSEL {
            return undefined("a reserved reference of the ADC (ADC.CTRLC.REFSEL)");
        }
        self.starts |= value & REFSEL == INTERNAL && self.ctrlc & REFSEL != INTERNAL;
        self.ctrlc = value;
        Ok(())
    }

    fn command_write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & 1 == 0 {
            return if self.is_converting {
                undefined("a zero written to STCONV during a conversion (ADC.COMMAND)")
            } else {
                Ok(())
            };
        }
        if !self.is_enabled() {
            return undefined("a conversion with the ADC disabled (ADC.COMMAND.STCONV)");
        }
        if !self.is_converting {
            (self.requested, self.is_converting) = (Some(cx.cycle), true);
        }
        Ok(())
    }

    /// The 16-bit register at `offset`, but for RES.
    fn wide(&mut self, offset: u32) -> &mut u16 {
        if offset & !1 == WINLT { &mut self.low } else { &mut self.high }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let is_high = offset & 1 != 0;
        let value = match offset {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            CTRLC => self.ctrlc,
            CTRLD => self.ctrld,
            CTRLE => self.ctrle,
            SAMPCTRL => self.sampctrl,
            MUXPOS => self.muxpos,
            COMMAND => self.is_converting.into(),
            EVCTRL => self.has_event.into(),
            INTCTRL => self.intctrl,
            INTFLAGS => self.intflags,
            DBGCTRL => self.dbgctrl,
            TEMP => self.temp.0,
            RES..WINLT => {
                // Section 30.5.12 has a read of RES clear them.
                if is_high == self.errata.has(Erratum::AdcResultHigh) {
                    self.intflags = 0;
                }
                if !is_high && self.result.is_none() {
                    let by = "RES of the ADC after a conversion of an unknown voltage";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                self.temp.read(self.result.unwrap_or(0), is_high)
            }
            WINLT..CALIB => {
                let value = *self.wide(offset);
                self.temp.read(value, is_high)
            }
            CALIB => self.has_short_duty.into(),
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
            CTRLA => self.ctrla_write(value)?,
            CTRLB => {
                self.free_running_still()?;
                self.still()?;
                if value & 0b111 == 0b111 {
                    return undefined("a reserved number of samples (ADC.CTRLB.SAMPNUM)");
                }
                self.ctrlb = value & 0b111;
            }
            CTRLC => self.ctrlc_write(value, cx.cycle)?,
            CTRLD => {
                self.still()?;
                if value >> INITDLY_SHIFT > 5 {
                    return undefined("a reserved initialisation delay (ADC.CTRLD.INITDLY)");
                }
                self.ctrld = value;
            }
            CTRLE => {
                if value & 0b111 > 4 {
                    return undefined("a reserved window comparator mode (ADC.CTRLE.WINCM)");
                }
                self.ctrle = value & 0b111;
            }
            SAMPCTRL => {
                self.free_running_still()?;
                self.still()?;
                self.sampctrl = value & 0b1_1111;
            }
            MUXPOS => {
                self.free_running_still()?;
                self.unlocked(cx.cycle)?;
                self.muxpos = value & 0b1_1111;
            }
            COMMAND => self.command_write(value, cx)?,
            EVCTRL => self.has_event = value & 1 != 0,
            INTCTRL => self.intctrl = value & (WCMP | RESRDY),
            INTFLAGS => self.intflags &= !value,
            DBGCTRL => self.dbgctrl = value & 1,
            TEMP => self.temp.0 = value,
            RES..WINLT => return undefined("a write of the ADC's result (ADC.RES)"),
            WINLT..CALIB => {
                self.free_running_still()?;
                if let Some(value) = self.temp.write(value, offset & 1 != 0) {
                    *self.wide(offset) = value;
                }
            }
            CALIB => {
                self.still()?;
                self.has_short_duty = value & 1 != 0;
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        self.sources_follow(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let due = if self.raised < cycle { self.intflags & self.intctrl } else { 0 };
        u64::from(due & RESRDY != 0) << self.interrupts.result
            | u64::from(due & WCMP != 0) << self.interrupts.window
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let runs = self.runs_in(mode);
        if self.is_converting && !runs {
            return undefined("a sleep mode that stops the ADC during a conversion");
        }
        self.asleep = mode;
        self.starts |= mode.is_some() && self.is_enabled();
        // The TCBs have the first two.
        let bit = 1 << (2 + self.number);
        let is_needed =
            mode.is_some() && runs && self.is_enabled() && (self.is_converting || self.has_event);
        let users = cx.shared::<Shared>().clock_users;
        let new = if is_needed { users | bit } else { users & !bit };
        if new != users {
            cx.shared_mut::<Shared>().clock_users = new;
        }
        self.sources_follow(cx);
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.clone_from(initial);
        self.event = (false, cx.nets.changes(self.wires.event));
    }
}

#[cfg(test)]
mod tests;
