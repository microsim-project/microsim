//! The ADC of the STM32F4: RM0383 rev 4 ("RM") chapter 11. Its limits are in
//! DS10314 rev 8 ("DS") sections 6.3.20 to 6.3.23.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function waits for the triggers and for the
//! next step of the conversion under way, a `Job`. The job is in the
//! registers, as firmware and triggers can end it at any time.
//!
//! Power and clock: ADON switches the ADC on. A conversion within the tSTAB, 3
//! µs, that it then takes to stabilise is a finding (section 11.3.6). ADCCLK is
//! PCLK2 divided by 2, 4, 6 or 8, as ADCPRE in ADC_CCR has it, and one outside
//! the 0.6 to 36 MHz of DS table 65, or 18 MHz with VDDA below 2.4 V, is a
//! finding.
//!
//! Conversions (sections 11.3.4 to 11.3.10): a start converts the channel of
//! SQ1 in ADC_SQR3, or with SCAN those of SQ1 to the one that L gives. Each is
//! sampled for the 3 to 480 cycles of ADCCLK that its field in ADC_SMPRx
//! selects, and converted in one more for each bit of the result, 12, 10, 8 or
//! 6 as RES has it. CONT repeats that until it or ADON is cleared. DISCEN has
//! each start convert the next DISCNUM + 1 channels of the sequence, fewer at
//! its end. STRT rises as a conversion starts. Everything happens at an edge of
//! HCLK.
// TODO: measure on hardware how long after a start the sampling begins. DS
// table 65 has 2 cycles of ADCCLK at most, and one of PCLK2 more for a trigger
// (the model: at once).
//!
//! EOC rises after the last conversion of the sequence, or with EOCS after each
//! one. Reading ADC_DR clears it, and so does writing 0 to it.
// Section 11.3.10 has "an EOC event" at each conversion in discontinuous mode,
// and does not say with which EOCS. The descriptions of SCAN and EOCS in
// section 11.12 make no exception for the mode, and neither does the model.
// TODO: measure it on hardware.
//!
//! Starts: SWSTART, or with EXTEN a rising, falling or either edge of TRGO of
//! TIM2 or TIM3, as EXTSEL selects (section 11.6). SWSTART with ADON clear does
//! nothing (section 11.12.3).
//!
//! The result is the nearest code to 2ⁿ × V / VREF+ for n bits, at most 2ⁿ - 1
//! (DS figure 40). VREF+ is on VDDA's pin on the parts with up to 64 pins, and
//! VDDA has VDD's potential (DS table 14). V is the voltage of the pin's net as
//! the sampling ends, whatever the mode of its GPIO. A floating pin, or one at
//! a voltage that nobody knows, is a finding, and leaves ADC_DR without a
//! defined value. ALIGN puts the result at the upper end of the half-word, or
//! of 6 bits at that of the byte (section 11.4).
//!
//! DMA (section 11.8.1): with the bit DMA, each result requests a read of
//! ADC_DR on the signal `<name>_DMA`. Without DDS, the request of the last item
//! of the DMA's block is the last one until firmware clears DMA and sets it
//! again.
//!
//! Overrun (sections 11.8.1 and 11.8.2): with DMA or EOCS, a result that comes
//! while the last one is unread is lost, and sets OVR. The conversions stop
//! then, and the ADC ignores starts until firmware clears OVR. ADC_DR and its
//! request keep the last result. Without either bit, ADC_DR takes each result.
//! One counts as read, too, once firmware clears EOC, OVR, DMA or ADON, as ST's
//! HAL clears EOC before it starts a conversion, and section 11.8 has firmware
//! clear OVR and start again without reading ADC_DR.
// TODO: measure on hardware: whether clearing EOC, DMA or ADON does that, and whether the
// sequence starts over after OVR (the model: yes, as "re-initialize ... the
// ADC" reads).
//!
//! A write to ADC_SQRx during a conversion ends it and starts the sequence
//! over. Section 11.3.3 has the ADC then convert the new sequence by itself,
//! but by ES0287 rev 6 section 2.4.1 it waits for the next trigger. That is a
//! finding if software started the conversion.
//!
//! Injected conversions (section 11.3.9): JSWSTART, or with JEXTEN an edge of
//! TRGO of TIM1, TIM2, TIM4 or TIM5, as JEXTSEL selects, has the group of
//! ADC_JSQR converted, up to JSQ4, or one channel for each start with JDISCEN.
//! That resets a regular conversion under way, which starts again after the
//! group. A regular start in the meantime waits for the group's end. With
//! JAUTO, the group follows each regular sequence instead. The results go to
//! ADC_JDR1 and on, each less its ADC_JOFRx, as signed values, and JEOC rises
//! after the last. JSTRT rises as the group starts.
//!
//! The analog watchdog (section 11.3.7) sets AWD for a result below LT or above
//! HT, of the channels that table 40 has it guard.
//!
//! Channel 17 is VREFINT, and channel 18 the temperature sensor, which gives
//! V25 at 25 °C and Avg_Slope more for each degree, or with VBATE a quarter of
//! VBAT (sections 11.3.3, 11.9 and 11.10). TSVREFE switches the first two on. A
//! sample of one of the three that is shorter than DS tables 71, 73 and 74 have
//! it is a finding, and so is one within the sensor's or VREFINT's tSTART. The
//! test gives the temperature, as
//! [`Config::temperature`](crate::Config::temperature). Production measures the
//! sensor and VREFINT: see [`calibration`].
//!
//! RCC may stop the ADC's clock. In a conversion, that is a finding, and the
//! ADC stands still until the clock is back.
//!
//! Not modelled, and a fault:
//!
//! - a channel of a timer, and EXTI's lines 11 and 15, as the trigger
//! - channel 16. Sections 11.3.3 and 11.9 have the sensor on it as well as on
//!   channel 18, but the note of figure 38 and section 11.10 only on 18.
//! - the watchdog with results of fewer than 12 bits, or on injected channels
//!   with an offset. The manual does not say which bits it compares, nor
//!   whether before the offset.
//! - the temperature sensor without a temperature for it to measure
// TODO: measure on hardware what a timer's "CCx event" of section 11.12.3 is: a
// pulse as the channel matches or captures, or an edge of OCxREF or of the
// output. And what of EXTI's lines 11 and 15 starts a conversion: the pin, or
// the edges that EXTI's registers select. And what channel 16 is, and what the
// watchdog compares.
//!
//! What the documents rule out or leave open is a fault too:
//!
//! - a trigger or SWSTART during a conversion, and SWSTART in the write that
//!   sets ADON
//! - a start with VDDA below the 1.7 V of DS table 65
//! - DISCEN with CONT, and DISCEN or JDISCEN with a longer sequence but without
//!   SCAN
//! - DISCEN with JDISCEN, and JAUTO with either, or with a start of its own for
//!   the injected group (sections 11.3.9 and 11.3.10)
//! - during a conversion, a change of the prescaler, of the resolution, of the
//!   alignment, of EOCS or of the kind of sequence, and of the sampling time of
//!   the channel being sampled (section 11.12.4)
//! - channel 17 with TSVREFE clear, and channel 18 with VBATE clear too
//! - the temperature sensor outside its range, -40 °C to 125 °C (section 11.9)
//! - the reserved triggers and channels, and writes by bytes or half-words
//!   (section 11.12)

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::clocks::Apb;
use crate::gate::{Gate, Hold};
use crate::limits::{least, longest};
use crate::rcc::lanes;
use crate::timer::trigger_output_of;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages, dmamux,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const SR: u32 = 0x00;
    pub const CR1: u32 = 0x04;
    pub const CR2: u32 = 0x08;
    /// ADC_SMPR1, for channels 10 to 18, and ADC_SMPR2, for channels 0 to 9.
    pub const SMPR: [u32; 2] = [0x0C, 0x10];
    pub const JOFR: [u32; 4] = [0x14, 0x18, 0x1C, 0x20];
    pub const HTR: u32 = 0x24;
    pub const LTR: u32 = 0x28;
    /// ADC_SQR1, with L and the last four conversions of the sequence, to
    /// ADC_SQR3, with the first six.
    pub const SQR: [u32; 3] = [0x2C, 0x30, 0x34];
    pub const JSQR: u32 = 0x38;
    pub const JDR: [u32; 4] = [0x3C, 0x40, 0x44, 0x48];
    pub const DR: u32 = 0x4C;
    pub const CCR: u32 = 0x304;
}

// ADC_SR, section 11.12.1.
pub const AWD: u32 = 1 << 0;
pub const EOC: u32 = 1 << 1;
pub const JEOC: u32 = 1 << 2;
pub const JSTRT: u32 = 1 << 3;
pub const STRT: u32 = 1 << 4;
pub const OVR: u32 = 1 << 5;

// ADC_CR1, section 11.12.2.
pub const AWDCH: u32 = 0x1F;
pub const EOCIE: u32 = 1 << 5;
pub const AWDIE: u32 = 1 << 6;
pub const JEOCIE: u32 = 1 << 7;
pub const SCAN: u32 = 1 << 8;
pub const AWDSGL: u32 = 1 << 9;
pub const JAUTO: u32 = 1 << 10;
pub const DISCEN: u32 = 1 << 11;
pub const JDISCEN: u32 = 1 << 12;
pub const DISCNUM: u32 = 0b111 << 13;
pub const JAWDEN: u32 = 1 << 22;
pub const AWDEN: u32 = 1 << 23;
pub const RES: u32 = 0b11 << 24;
pub const OVRIE: u32 = 1 << 26;
const CR1_BITS: u32 = 0x07C0_FFFF;
/// Those that may not change during a conversion.
const CR1_FIXED: u32 = SCAN | JAUTO | DISCEN | JDISCEN | DISCNUM | RES;

// ADC_CR2, section 11.12.3.
pub const ADON: u32 = 1 << 0;
pub const CONT: u32 = 1 << 1;
pub const DMA: u32 = 1 << 8;
pub const DDS: u32 = 1 << 9;
pub const EOCS: u32 = 1 << 10;
pub const ALIGN: u32 = 1 << 11;
pub const JEXTSEL: u32 = 0xF << 16;
pub const JEXTEN: u32 = 0b11 << 20;
pub const JSWSTART: u32 = 1 << 22;
pub const EXTSEL: u32 = 0xF << 24;
pub const EXTEN: u32 = 0b11 << 28;
pub const SWSTART: u32 = 1 << 30;
const CR2_BITS: u32 = 0x7F7F_0F03;
/// Those that may not change during a conversion.
const CR2_FIXED: u32 = EOCS | ALIGN;

/// L in ADC_SQR1, section 11.12.9.
pub const L: u32 = 0xF << 20;
/// JL in ADC_JSQR, section 11.12.12.
pub const JL: u32 = 0b11 << 20;

// ADC_CCR, section 11.12.15.
pub const ADCPRE: u32 = 0b11 << 16;
pub const VBATE: u32 = 1 << 22;
pub const TSVREFE: u32 = 1 << 23;
const CCR_BITS: u32 = ADCPRE | VBATE | TSVREFE;

/// The pins of channels 0 to 15. DS table 8.
pub const PINS: [(char, usize); 16] = [
    ('A', 0),
    ('A', 1),
    ('A', 2),
    ('A', 3),
    ('A', 4),
    ('A', 5),
    ('A', 6),
    ('A', 7),
    ('B', 0),
    ('B', 1),
    ('C', 0),
    ('C', 1),
    ('C', 2),
    ('C', 3),
    ('C', 4),
    ('C', 5),
];

/// The cycles of ADCCLK for which SMPx has a channel sampled. Section 11.12.4.
const SAMPLING: [u64; 8] = [3, 15, 28, 56, 84, 112, 144, 480];

/// The channels inside the chip: VREFINT, and the temperature sensor or VBAT.
const VREFINT: usize = 17;
const SENSOR: usize = 18;

/// The temperatures that the sensor measures, in °C. Section 11.9.
const SENSED: std::ops::RangeInclusive<f64> = -40.0..=125.0;

/// The words with what production measures: VREFIN_CAL is the upper half of the
/// first, and TS_CAL1 and TS_CAL2 are the second. DS tables 72 and 75.
const VREFIN_CAL: u32 = 0x1FFF_7A28;
const TS_CAL: u32 = 0x1FFF_7A2C;

/// What production measures of a chip with the parameters `voltages`: the ADC's
/// results for VREFINT at 30 °C, and for the temperature sensor at 30 °C and
/// 110 °C, with VDDA at 3.3 V. DS tables 72 and 75.
// TODO: check on hardware what the half-word before VREFIN_CAL reads. No
// document says. It is 0 here.
pub fn calibration(voltages: &Voltages) -> [(u32, u32); 2] {
    let result = |volts| u32::from(code(volts, 3.3, 12));
    let sensor = Sensor::new(voltages);
    let [cold, hot] = [30.0, 110.0].map(|celsius| result(sensor.volts(celsius)));
    [(VREFIN_CAL, result(volts(voltages, "VREFINT")) << 16), (TS_CAL, hot << 16 | cold)]
}

/// The parameter `symbol`, in volts.
fn volts(voltages: &Voltages, symbol: &str) -> f64 {
    voltages.get(symbol).expect("the description has the ADC's voltages").as_volts()
}

/// The temperature sensor. DS table 71.
#[derive(Clone, Copy, Debug)]
struct Sensor {
    /// V25, in volts.
    v25: f64,
    /// Avg_Slope, in volts for each degree.
    slope: f64,
}

impl Sensor {
    fn new(voltages: &Voltages) -> Sensor {
        Sensor { v25: volts(voltages, "V25"), slope: volts(voltages, "Avg_Slope") }
    }

    /// Its voltage at a temperature in °C.
    fn volts(self, celsius: f64) -> f64 {
        self.v25 + self.slope * (celsius - 25.0)
    }
}

/// What reads the pins, for the findings.
const BY: &str = "an ADC input";

/// The registers of the ADC, with the reset values of section 11.12.
pub const REGISTERS: &[ModelledRegister] = &{
    const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
        ModelledRegister { name, offset, reset: Some(reset) }
    }
    [
        register("SR", reg::SR, 0),
        register("CR1", reg::CR1, 0),
        register("CR2", reg::CR2, 0),
        register("SMPR1", reg::SMPR[0], 0),
        register("SMPR2", reg::SMPR[1], 0),
        register("JOFR1", reg::JOFR[0], 0),
        register("JOFR2", reg::JOFR[1], 0),
        register("JOFR3", reg::JOFR[2], 0),
        register("JOFR4", reg::JOFR[3], 0),
        register("HTR", reg::HTR, 0xFFF),
        register("LTR", reg::LTR, 0),
        register("SQR1", reg::SQR[0], 0),
        register("SQR2", reg::SQR[1], 0),
        register("SQR3", reg::SQR[2], 0),
        register("JSQR", reg::JSQR, 0),
        register("JDR1", reg::JDR[0], 0),
        register("JDR2", reg::JDR[1], 0),
        register("JDR3", reg::JDR[2], 0),
        register("JDR4", reg::JDR[3], 0),
        register("DR", reg::DR, 0),
        register("CCR", reg::CCR, 0),
    ]
};

/// Add the ADC, with its DMA request `<name>_DMA`.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let request_signal = dmamux::request_of(name, "");
    let request = cx.signal(&request_signal);
    let wiring = Wiring {
        request: cx.sim.add_driver(request, INTERNAL),
        request_signal,
        triggers: std::array::from_fn(|index| {
            cx.signal(&trigger_output_of(&format!("TIM{}", index + 1)))
        }),
        rails: cx.sim.rails(cx.sim.component()),
        vbat: cx.vbat,
        vrefint: volts(&cx.voltages, "VREFINT"),
        sensor: Sensor::new(&cx.voltages),
        temperature: cx.temperature.clone(),
        stabilisation: longest(chip, "tSTAB"),
        vrefint_start: longest(chip, "tSTART(VREFINT)"),
        sensor_start: longest(chip, "tSTART(TS)"),
        vrefint_sampling: least(chip, "TS_vrefint"),
        sensor_sampling: least(chip, "TS_temp"),
        vbat_sampling: least(chip, "TS_vbat"),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Arc::new(wiring),
        sr: 0,
        cr1: 0,
        cr2: 0,
        smpr: [0; 2],
        htr: 0xFFF,
        ltr: 0,
        sqr: [0; 3],
        jofr: [0; 4],
        jsqr: 0,
        jdr: [Some(0); 4],
        ccr: 0,
        dr: Some(0),
        unread: false,
        requesting: false,
        requests_over: false,
        stable_at: Time::ZERO,
        internal_since: Time::ZERO,
        regular: Group::default(),
        injected: Group::default(),
        waiting: false,
        job: None,
        busy: false,
        requested: None,
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// What the ADC is connected to.
#[derive(Debug)]
struct Wiring {
    /// The DMA request, and the name of its signal.
    request: DriverId,
    request_signal: String,
    /// TRGO of TIM1 to TIM5.
    triggers: [NetId; 5],
    rails: Option<Rails>,
    vbat: Option<NetId>,
    /// This chip's VREFINT, in volts.
    vrefint: f64,
    sensor: Sensor,
    /// The temperature of the die, in °C, if the test gives it.
    temperature: Option<Measured<f64>>,
    /// The longest tSTAB, and the longest start-up times, which firmware has to
    /// allow for.
    stabilisation: Time,
    vrefint_start: Time,
    sensor_start: Time,
    /// The least sampling times of the channels inside the chip.
    vrefint_sampling: Time,
    sensor_sampling: Time,
    vbat_sampling: Time,
}

/// Convert as the starts and the triggers ask.
async fn behaviour(cx: Cx<Regs>) {
    let mut triggers = [Trigger::default(), Trigger::default()];
    loop {
        let (due, selected) = cx.regs(|regs| (regs.due(), regs.triggers()));
        for (trigger, selected) in triggers.iter_mut().zip(selected) {
            trigger.select(selected, &cx);
        }
        let due = due.map(|cycle| cx.until(cycle));
        let changed = selected.into_iter().flatten().map(|(net, _)| cx.changed(net));
        first([cx.written()].into_iter().chain(due).chain(changed)).await;
        // A write may have selected another trigger.
        let now = cx.regs(|regs| regs.triggers());
        let [regular, injected]: [bool; 2] =
            std::array::from_fn(|i| triggers[i].fired(&cx) && now[i] == selected[i]);
        cx.access(|regs, bus| {
            let cycle = bus.cycle;
            let result = regs.noting(cycle, |regs| {
                regs.catch_up(bus)?;
                if injected {
                    regs.inject(false, bus)?;
                }
                if regular { regs.start(false, bus) } else { Ok(()) }
            });
            regs.drive_outputs(bus);
            if let Err(fault) = result {
                bus.fault(fault);
            }
        });
    }
}

/// The edges of a trigger that start a conversion: rising and falling. Table
/// 41.
type Edges = [bool; 2];

/// The selected trigger, and its level when last seen.
#[derive(Default)]
struct Trigger {
    selected: Option<(NetId, Edges)>,
    level: Option<Level>,
}

impl Trigger {
    /// Follow `selected`. A trigger that was not selected before has no edge
    /// yet: the note of section 11.6 has the detection off as the selection
    /// changes.
    fn select(&mut self, selected: Option<(NetId, Edges)>, cx: &Cx<Regs>) {
        if self.selected.map(|(net, _)| net) != selected.map(|(net, _)| net) {
            self.level = selected.map(|(net, _)| cx.level(net));
        }
        self.selected = selected;
    }

    /// Whether it has had one of its edges since the last call.
    fn fired(&mut self, cx: &Cx<Regs>) -> bool {
        let Some((net, [rising, falling])) = self.selected else { return false };
        let now = cx.level(net) == Level::High;
        let before = self.level.replace(cx.level(net)) == Some(Level::High);
        now && !before && rising || !now && before && falling
    }
}

/// A group of channels, and how far its sequence is.
#[derive(Clone, Copy, Debug, Default)]
struct Group {
    /// It is being converted.
    running: bool,
    /// Software started it.
    by_software: bool,
    /// The place in the sequence of the channel to convert next.
    position: usize,
}

/// A conversion under way.
#[derive(Clone, Copy, Debug)]
struct Job {
    injected: bool,
    channel: usize,
    /// The cycles at which its sampling and the conversion end.
    sampled_at: u64,
    done_at: u64,
    /// The result, once it is sampled: None if the voltage is not known.
    code: Option<Option<u16>>,
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    sr: u32,
    cr1: u32,
    /// ADC_CR2 but for SWSTART.
    cr2: u32,
    smpr: [u32; 2],
    htr: u32,
    ltr: u32,
    sqr: [u32; 3],
    jofr: [u32; 4],
    jsqr: u32,
    /// ADC_JDRx, for those that hold a defined value.
    jdr: [Option<u16>; 4],
    ccr: u32,
    /// ADC_DR, if it holds a defined value.
    dr: Option<u16>,
    /// ADC_DR has a result that was not read.
    unread: bool,
    /// The DMA request.
    requesting: bool,
    /// The DMA has moved the last item of its block, without DDS.
    requests_over: bool,
    /// When tSTAB has passed, with ADON set.
    stable_at: Time,
    /// When TSVREFE was set, while it is.
    internal_since: Time,
    regular: Group,
    injected: Group,
    /// SWSTART waits for the injected group's end.
    waiting: bool,
    job: Option<Job>,
    /// RCC knows that the ADC is at work.
    busy: bool,
    /// The level that the DMA request was last driven to.
    requested: Option<bool>,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    interrupted_before: bool,
    changed_at: u64,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// Report a conversion that is over too soon to be accurate.
fn hasty(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::SetupTime, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

/// The ADC's result of `bits` bits for `volts` on the reference `full`: the
/// nearest code. DS figure 40, whose ideal step is VREF+ / 4096.
fn code(volts: f64, full: f64, bits: u32) -> u16 {
    let steps = f64::from(1u32 << bits);
    (steps * volts / full).round().clamp(0.0, steps - 1.0) as u16
}

impl Regs {
    /// The cycles of HCLK in one of ADCCLK: PCLK2 divided by 2, 4, 6 or 8.
    fn adcclk(&self, cx: &BusCx) -> u64 {
        let divider = 2 * (1 + u64::from((self.ccr & ADCPRE) >> 16));
        cx.shared::<Shared>().clocks.divider(Apb::Two) * divider
    }

    /// VDDA, which a source holds.
    fn vdda(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VDDA" })
    }

    /// The bits of a result.
    fn bits(&self) -> u32 {
        12 - 2 * ((self.cr1 & RES) >> 24)
    }

    /// Tell RCC whether the ADC is at work, which keeps PCLK2 as it is, and
    /// what stopping its clock does.
    fn tell_rcc(&mut self, cx: &mut BusCx) {
        let busy = self.job.is_some();
        if busy == self.busy {
            return;
        }
        self.busy = busy;
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hold_pclk(busy);
        let hold = if !busy {
            Hold::Idle
        } else if shared.clocks.divider(Apb::Two) > 1 {
            // PCLK2 need not have an edge where the ADC goes on.
            Hold::Unstoppable("stopping the clock of a busy ADC with an APB2 prescaler above 1")
        } else {
            Hold::Working("an ADC")
        };
        shared.gates.set_hold(self.gate, hold);
    }

    // ---- starts ----

    /// The signals whose edges start the regular sequence and the injected
    /// group, if any do.
    fn triggers(&self) -> [Option<(NetId, Edges)>; 2] {
        if self.cr2 & ADON == 0 {
            return [None; 2];
        }
        let selected = |timer: Result<Option<usize>, _>, edges: u32| {
            let timer = timer.ok()??;
            Some((self.wiring.triggers[timer - 1], [edges & 0b01 != 0, edges & 0b10 != 0]))
        };
        [
            selected(regular_trigger(self.cr2), (self.cr2 & EXTEN) >> 28),
            selected(injected_trigger(self.cr2), (self.cr2 & JEXTEN) >> 20),
        ]
    }

    /// Start converting the regular sequence, or the next part of it.
    fn start(&mut self, by_software: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Section 11.8.1: "further regular triggers are ignored".
        if self.sr & OVR != 0 {
            return Ok(());
        }
        if self.regular.running {
            return undefined("a start of the ADC's conversions during a conversion");
        }
        self.check_sequence()?;
        self.check_supply(cx)?;
        (self.regular.running, self.regular.by_software) = (true, by_software);
        if self.injected.running {
            // Section 11.3.9: "the regular sequence is executed at the end of
            // the injected sequence".
            self.waiting = by_software;
        } else {
            self.begin(cx.cycle, cx);
        }
        Ok(())
    }

    /// Start converting the injected group, or its next channel.
    fn inject(&mut self, by_software: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.injected.running {
            return undefined("a start of the ADC's injected conversions during one");
        }
        if self.cr1 & JAUTO != 0 {
            return undefined("a start of the ADC's injected conversions with JAUTO in ADC_CR1");
        }
        self.check_injected()?;
        self.check_supply(cx)?;
        (self.injected.running, self.injected.by_software) = (true, by_software);
        // A regular conversion under way is reset, and starts again.
        self.begin(cx.cycle, cx);
        Ok(())
    }

    /// Refuse modes of both groups that no document gives a meaning together.
    fn check_modes(&self) -> Result<(), PeripheralFault> {
        let set = |bit| self.cr1 & bit != 0;
        if set(DISCEN) && set(JDISCEN) {
            return undefined("DISCEN together with JDISCEN in ADC_CR1");
        }
        if set(JAUTO) && (set(DISCEN) || set(JDISCEN)) {
            return undefined("JAUTO together with DISCEN or JDISCEN in ADC_CR1");
        }
        if set(JAUTO) && self.cr2 & JEXTEN != 0 {
            return undefined("JAUTO in ADC_CR1 together with a trigger (JEXTEN in ADC_CR2)");
        }
        if set(AWDEN | JAWDEN) && set(RES) {
            return refused("the ADC's watchdog with results of 10, 8 or 6 bits (ADC_CR1 RES)");
        }
        Ok(())
    }

    /// Refuse a start of the injected group with settings that no document
    /// gives a meaning.
    fn check_injected(&self) -> Result<(), PeripheralFault> {
        self.check_modes()?;
        if self.cr1 & JDISCEN != 0 && self.cr1 & SCAN == 0 && self.jsqr & JL != 0 {
            return undefined("JDISCEN with several injected channels but without SCAN in ADC_CR1");
        }
        if self.cr1 & JAWDEN != 0 && self.jofr != [0; 4] {
            return refused("the ADC's watchdog on injected channels with an offset (ADC_JOFRx)");
        }
        (0..self.injected_length())
            .try_for_each(|position| check_channel(self.injected_at(position)))
    }

    /// Refuse a start of the regular sequence with settings that no document
    /// gives a meaning.
    fn check_sequence(&self) -> Result<(), PeripheralFault> {
        self.check_modes()?;
        if self.cr1 & JAUTO != 0 {
            self.check_injected()?;
        }
        if self.cr1 & DISCEN != 0 {
            if self.cr2 & CONT != 0 {
                return undefined("DISCEN in ADC_CR1 together with CONT in ADC_CR2");
            }
            if self.cr1 & SCAN == 0 && self.listed() > 1 {
                return undefined("DISCEN with a sequence of channels but without SCAN in ADC_CR1");
            }
        }
        (0..self.length()).try_for_each(|position| check_channel(self.listed_at(position)))
    }

    /// Check VDDA, ADCCLK and tSTAB for a start.
    fn check_supply(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let vdda = self.vdda(cx)?;
        if vdda < 1.7 {
            return undefined("an ADC conversion with VDDA below 1.7 V");
        }
        let hz = cx.shared::<Shared>().clocks.hclk() / self.adcclk(cx);
        let most = if vdda < 2.4 { 18_000_000 } else { 36_000_000 };
        if !(600_000..=most).contains(&hz) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        if cx.time() < self.stable_at {
            hasty("an ADC conversion within tSTAB (3 us) of ADON", cx);
        }
        Ok(())
    }

    /// How many channels the sequence has.
    fn length(&self) -> usize {
        if self.cr1 & SCAN == 0 { 1 } else { self.listed() }
    }

    /// The number of conversions that L gives.
    fn listed(&self) -> usize {
        ((self.sqr[0] & L) >> 20) as usize + 1
    }

    /// The channel at `position` of the sequence, from 0 on.
    fn listed_at(&self, position: usize) -> usize {
        (self.sqr[2 - position / 6] >> (position % 6 * 5) & 0x1F) as usize
    }

    /// How many channels the injected group has.
    fn injected_length(&self) -> usize {
        if self.cr1 & SCAN == 0 { 1 } else { self.injected_listed() }
    }

    /// The number of conversions that JL gives.
    fn injected_listed(&self) -> usize {
        ((self.jsqr & JL) >> 20) as usize + 1
    }

    /// The channel at `position` of the injected group, from 0 on. Section
    /// 11.12.12: the last is JSQ4's, so a shorter group starts at a later one.
    fn injected_at(&self, position: usize) -> usize {
        let field = 4 - self.injected_listed() + position;
        (self.jsqr >> (5 * field) & 0x1F) as usize
    }

    /// SMPx of `channel`.
    fn smp(&self, channel: usize) -> usize {
        (self.smpr[1 - channel / 10] >> (channel % 10 * 3) & 0b111) as usize
    }

    // ---- conversions ----

    /// Begin the next conversion at `cycle`, if there is one to do.
    fn begin(&mut self, cycle: u64, cx: &BusCx) {
        let injected = self.injected.running;
        let channel = if injected {
            if self.injected.position == 0 || self.cr1 & JDISCEN != 0 {
                self.sr |= JSTRT;
            }
            self.injected_at(self.injected.position)
        } else if self.regular.running {
            self.sr |= STRT;
            self.waiting = false;
            self.listed_at(self.regular.position)
        } else {
            return;
        };
        let adcclk = self.adcclk(cx);
        let sampled_at = cycle + SAMPLING[self.smp(channel)] * adcclk;
        let done_at = sampled_at + u64::from(self.bits()) * adcclk;
        self.job = Some(Job { injected, channel, sampled_at, done_at, code: None });
    }

    /// The cycle of the next step of the conversion under way.
    fn due(&self) -> Option<u64> {
        self.job.map(|job| if job.code.is_none() { job.sampled_at } else { job.done_at })
    }

    /// Take the steps that are due by now.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        while let Some(mut job) = self.job
            && self.due().is_some_and(|due| due <= cx.cycle)
        {
            if let Some(code) = job.code {
                self.job = None;
                self.watch(job, code, cx);
                if job.injected {
                    self.done_injected(code);
                } else {
                    self.done(code);
                }
                self.begin(job.done_at, cx);
            } else {
                // One that faults is over, or its sample stays due for ever.
                self.job = None;
                job.code = Some(self.sample(job.channel, cx)?);
                self.job = Some(job);
            }
        }
        Ok(())
    }

    /// Sample `channel`. The code, if the voltage is known.
    fn sample(&self, channel: usize, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let vdda = self.vdda(cx)?;
        let volts = match channel {
            VREFINT => Some(self.reference(cx)?),
            SENSOR if self.ccr & VBATE != 0 => Some(self.vbat(cx)? / 4.0),
            SENSOR => Some(self.sensor(cx)?),
            _ => self.outside(channel, cx),
        };
        Ok(volts.map(|volts| code(volts, vdda, self.bits())))
    }

    /// Report a sample of `channel`, one inside the chip, that takes less than
    /// `least`.
    fn check_sampling(&self, channel: usize, least: Time, by: &'static str, cx: &mut BusCx) {
        let cycles = SAMPLING[self.smp(channel)] * self.adcclk(cx);
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if Time::from_ps(cycles * 1_000_000_000_000 / hclk) < least {
            hasty(by, cx);
        }
    }

    /// VREFINT.
    fn reference(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.ccr & TSVREFE == 0 {
            return undefined("a conversion of VREFINT with TSVREFE in ADC_CCR clear");
        }
        if cx.time() < self.internal_since + self.wiring.vrefint_start {
            hasty("an ADC conversion of VREFINT within its tSTART (10 us) of TSVREFE", cx);
        }
        let by = "an ADC sample of VREFINT shorter than TS_vrefint (10 us)";
        self.check_sampling(VREFINT, self.wiring.vrefint_sampling, by, cx);
        Ok(self.wiring.vrefint)
    }

    /// VBAT.
    fn vbat(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let by = "an ADC sample of VBAT shorter than TS_vbat (5 us)";
        self.check_sampling(SENSOR, self.wiring.vbat_sampling, by, cx);
        let nets = self.wiring.vbat.zip(self.wiring.rails);
        let volts = nets.and_then(|(vbat, rails)| cx.nets.voltage(vbat, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VBAT" })
    }

    /// The voltage of the temperature sensor.
    fn sensor(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.ccr & TSVREFE == 0 {
            return undefined(
                "a conversion of the ADC's channel 18 with TSVREFE and VBATE in ADC_CCR clear",
            );
        }
        let temperature = self.wiring.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "the ADC's temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !SENSED.contains(&celsius) {
            return undefined("the ADC's temperature sensor outside -40 to 125 degrees C");
        }
        if cx.time() < self.internal_since + self.wiring.sensor_start {
            hasty("an ADC conversion of the temperature sensor within its tSTART (10 us)", cx);
        }
        let by = "an ADC sample of the temperature sensor shorter than TS_temp (10 us)";
        self.check_sampling(SENSOR, self.wiring.sensor_sampling, by, cx);
        Ok(self.wiring.sensor.volts(celsius))
    }

    /// The voltage of the pin of `channel`, if it is known.
    fn outside(&self, channel: usize, cx: &mut BusCx) -> Option<f64> {
        let (port, pin) = PINS[channel];
        let net = cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// Set AWD if the watchdog guards the channel of `job` and its result is
    /// outside the window. Table 40.
    fn watch(&mut self, job: Job, code: Option<u16>, cx: &mut BusCx) {
        let enable = if job.injected { JAWDEN } else { AWDEN };
        let guarded = self.cr1 & AWDSGL == 0 || self.cr1 & AWDCH == job.channel as u32;
        if self.cr1 & enable == 0 || !guarded {
            return;
        }
        match code {
            Some(code) if !(self.ltr..=self.htr).contains(&code.into()) => self.sr |= AWD,
            Some(_) => {}
            None => {
                let by = "the ADC's watchdog after a conversion of an unknown voltage";
                cx.report(Finding::undefined_register(cx.time(), by));
            }
        }
    }

    /// An injected conversion ends, with `code` if it is known.
    fn done_injected(&mut self, code: Option<u16>) {
        let position = self.injected.position;
        let offset = self.jofr[position] as i32;
        self.jdr[position] = code.map(|code| self.aligned_signed(i32::from(code) - offset));
        let last = position + 1 == self.injected_length();
        if last {
            self.sr |= JEOC;
        }
        self.injected.position = if last { 0 } else { position + 1 };
        self.injected.running = !last && self.cr1 & JDISCEN == 0;
    }

    /// A conversion of the regular sequence ends, with `code` if it is known.
    fn done(&mut self, code: Option<u16>) {
        let dma = self.cr2 & DMA != 0 && !self.requests_over;
        if self.unread && (dma || self.cr2 & EOCS != 0) {
            self.sr |= OVR;
            self.regular = Group::default();
            return;
        }
        self.dr = code.map(|code| self.aligned(code));
        self.unread = true;
        self.requesting = dma;
        let part = ((self.cr1 & DISCNUM) >> 13) as usize + 1;
        self.regular.position += 1;
        let last = self.regular.position == self.length();
        let parted = self.cr1 & DISCEN != 0 && self.regular.position.is_multiple_of(part);
        if last || self.cr2 & EOCS != 0 {
            self.sr |= EOC;
        }
        if last {
            self.regular.position = 0;
        }
        self.regular.running = !parted && (!last || self.cr2 & CONT != 0);
        if last && self.cr1 & JAUTO != 0 {
            let by_software = self.regular.by_software;
            self.injected = Group { running: true, by_software, position: 0 };
        }
    }

    /// `code` as ADC_DR has it. Figures 35 to 37.
    fn aligned(&self, code: u16) -> u16 {
        match self.bits() {
            _ if self.cr2 & ALIGN == 0 => code,
            6 => code << 2,
            bits => code << (16 - bits),
        }
    }

    /// `value`, a result less its offset, as ADC_JDRx has it. Figures 35 to 37.
    fn aligned_signed(&self, value: i32) -> u16 {
        let shifted = match self.bits() {
            _ if self.cr2 & ALIGN == 0 => value,
            6 => value << 1,
            bits => value << (15 - bits),
        };
        shifted as u16
    }

    /// End the conversions, and start both groups over.
    fn stop(&mut self) {
        (self.regular, self.injected) = (Group::default(), Group::default());
        self.waiting = false;
        self.job = None;
    }

    // ---- interrupts and DMA ----

    /// Whether a flag requests the interrupt. Table 44.
    fn interrupts_now(&self) -> bool {
        let enabled = [(EOCIE, EOC), (JEOCIE, JEOC), (AWDIE, AWD), (OVRIE, OVR)];
        enabled.into_iter().any(|(enable, flag)| self.cr1 & enable != 0 && self.sr & flag != 0)
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            self.interrupted_before = before;
            self.changed_at = cycle;
        }
        result
    }

    /// Drive the DMA request, if it changed, and tell RCC.
    fn drive_outputs(&mut self, cx: &mut BusCx) {
        self.tell_rcc(cx);
        if self.requested != Some(self.requesting) {
            self.requested = Some(self.requesting);
            let drive = if self.requesting { Drive::High } else { Drive::Low };
            cx.drive(self.wiring.request, drive);
        }
    }

    /// Whether the DMA is moving the last item of its block.
    fn is_last_item(&self, cx: &BusCx) -> bool {
        let progress = cx.shared::<Shared>().dma.progress(&self.wiring.request_signal, None);
        progress.and_then(|progress| progress.serving).is_some_and(|serving| serving.last)
    }

    // ---- registers ----

    /// Read ADC_DR.
    fn take_result(&mut self, cx: &mut BusCx) -> u32 {
        if self.requesting && cx.outside() && self.cr2 & DDS == 0 && self.is_last_item(cx) {
            self.requests_over = true;
        }
        self.sr &= !EOC;
        (self.unread, self.requesting) = (false, false);
        defined(self.dr, cx)
    }

    fn read_register(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(index) = reg::SMPR.iter().position(|&at| at == offset) {
            return Ok(self.smpr[index]);
        }
        if let Some(index) = reg::SQR.iter().position(|&at| at == offset) {
            return Ok(self.sqr[index]);
        }
        if let Some(index) = reg::JOFR.iter().position(|&at| at == offset) {
            return Ok(self.jofr[index]);
        }
        if let Some(index) = reg::JDR.iter().position(|&at| at == offset) {
            return Ok(defined(self.jdr[index], cx));
        }
        Ok(match offset {
            reg::SR => self.sr,
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2 | if self.waiting { SWSTART } else { 0 },
            reg::JSQR => self.jsqr,
            reg::HTR => self.htr,
            reg::LTR => self.ltr,
            reg::DR => self.take_result(cx),
            reg::CCR => self.ccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write_sr(&mut self, value: u32) {
        let cleared = self.sr & !value;
        self.sr &= value;
        if cleared & (EOC | OVR) != 0 {
            self.unread = self.requesting;
        }
    }

    fn write_cr1(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CR1_BITS != 0 {
            return refused(RESERVED);
        }
        // Section 11.12.2: "Other values reserved".
        if value & (AWDEN | JAWDEN) != 0 && value & AWDSGL != 0 && value & AWDCH > 16 {
            return refused("a reserved channel of the ADC's watchdog (ADC_CR1 AWDCH)");
        }
        let changed = self.cr1 ^ value;
        if self.job.is_some() && changed & CR1_FIXED != 0 {
            return undefined(IN_CONVERSION);
        }
        if changed & (SCAN | DISCEN | DISCNUM) != 0 {
            self.regular.position = 0;
        }
        if changed & (SCAN | JDISCEN | JAUTO) != 0 {
            self.injected.position = 0;
        }
        self.cr1 = value;
        Ok(())
    }

    fn write_cr2(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR2_BITS != 0 {
            return refused(RESERVED);
        }
        regular_trigger(value)?;
        injected_trigger(value)?;
        let starts = SWSTART | JSWSTART;
        let new = value & !starts;
        let changed = self.cr2 ^ new;
        if self.job.is_some() && new & ADON != 0 && changed & CR2_FIXED != 0 {
            return undefined(IN_CONVERSION);
        }
        if value & starts != 0 && changed & new & ADON != 0 {
            return undefined("SWSTART or JSWSTART in ADC_CR2 in the write that sets ADON");
        }
        if changed & ADON != 0 {
            self.stop();
            self.stable_at = cx.time() + self.wiring.stabilisation;
        }
        self.cr2 = new;
        if new & DMA == 0 {
            (self.requesting, self.requests_over) = (false, false);
        }
        if (self.cr2 ^ changed) & DMA != 0 && new & DMA == 0 || new & ADON == 0 {
            self.unread = self.requesting;
        }
        if new & ADON != 0 {
            if value & JSWSTART != 0 {
                self.inject(true, cx)?;
            }
            // A write that keeps a waiting SWSTART starts nothing more.
            if value & SWSTART != 0 && !self.waiting {
                self.start(true, cx)?;
            }
        }
        Ok(())
    }

    fn write_smpr(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        let bits = [0x07FF_FFFF, 0x3FFF_FFFF][index];
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        let sampling = self.job.filter(|job| job.code.is_none()).map(|job| job.channel);
        let before = sampling.map(|channel| self.smp(channel));
        self.smpr[index] = value;
        if sampling.map(|channel| self.smp(channel)) != before {
            return undefined("a change of the sampling time of the channel that the ADC samples");
        }
        Ok(())
    }

    fn write_sequence(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let bits = if index == 0 { L | 0xF_FFFF } else { 0x3FFF_FFFF };
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        self.sqr[index] = value;
        self.restart(cx);
        Ok(())
    }

    /// The sequence changed: see the module's documentation.
    fn restart(&mut self, cx: &mut BusCx) {
        let by_software = |job: Job| {
            if job.injected { self.injected.by_software } else { self.regular.by_software }
        };
        if self.job.is_some_and(by_software) {
            let by = "a write to the ADC's sequence during a conversion that software started, \
                      which ends it";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.stop();
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(index) = reg::SQR.iter().position(|&at| at == offset) {
            return self.write_sequence(index, value, cx);
        }
        if let Some(index) = reg::SMPR.iter().position(|&at| at == offset) {
            return self.write_smpr(index, value);
        }
        if let Some(index) = reg::JOFR.iter().position(|&at| at == offset) {
            self.jofr[index] = twelve_bits(value)?;
            return Ok(());
        }
        match offset {
            // Writing 1 does nothing.
            reg::SR => self.write_sr(value),
            reg::CR1 => self.write_cr1(value)?,
            reg::CR2 => self.write_cr2(value, cx)?,
            reg::HTR => self.htr = twelve_bits(value)?,
            reg::LTR => self.ltr = twelve_bits(value)?,
            reg::JSQR => {
                if value & !(JL | 0xF_FFFF) != 0 {
                    return refused(RESERVED);
                }
                self.jsqr = value;
                self.restart(cx);
            }
            // ADC_DR and ADC_JDRx are read-only.
            offset if offset == reg::DR || reg::JDR.contains(&offset) => {}
            reg::CCR => {
                if value & !CCR_BITS != 0 {
                    return refused(RESERVED);
                }
                if self.job.is_some() && (self.ccr ^ value) & ADCPRE != 0 {
                    return undefined(IN_CONVERSION);
                }
                if !self.ccr & value & TSVREFE != 0 {
                    self.internal_since = cx.time();
                }
                self.ccr = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Refuse an access while the ADC has no clock.
    fn check_clock(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            return Ok(());
        }
        refused("the ADC with its clock disabled in RCC_APB2ENR")
    }
}

/// The timer whose TRGO EXTSEL selects in `cr2`, ADC_CR2, if EXTEN enables the
/// trigger. Table 42.
fn regular_trigger(cr2: u32) -> Result<Option<usize>, PeripheralFault> {
    if cr2 & EXTEN == 0 {
        return Ok(None);
    }
    match (cr2 & EXTSEL) >> 24 {
        0b0110 => Ok(Some(2)),
        0b1000 => Ok(Some(3)),
        0b1101 | 0b1110 => refused("a reserved trigger of the ADC (ADC_CR2 EXTSEL)"),
        0b1111 => refused("EXTI's line 11 as the ADC's trigger (ADC_CR2 EXTSEL)"),
        _ => refused("a timer's channel as the ADC's trigger (ADC_CR2 EXTSEL)"),
    }
}

/// The timer whose TRGO JEXTSEL selects in `cr2`, ADC_CR2, if JEXTEN enables
/// the trigger. Table 43.
fn injected_trigger(cr2: u32) -> Result<Option<usize>, PeripheralFault> {
    if cr2 & JEXTEN == 0 {
        return Ok(None);
    }
    match (cr2 & JEXTSEL) >> 16 {
        0b0001 => Ok(Some(1)),
        0b0011 => Ok(Some(2)),
        0b1001 => Ok(Some(4)),
        0b1011 => Ok(Some(5)),
        0b1100..=0b1110 => refused("a reserved trigger of the ADC (ADC_CR2 JEXTSEL)"),
        0b1111 => refused("EXTI's line 15 as the ADC's trigger (ADC_CR2 JEXTSEL)"),
        _ => refused("a timer's channel as the ADC's trigger (ADC_CR2 JEXTSEL)"),
    }
}

/// `value`, for a register of 12 bits.
fn twelve_bits(value: u32) -> Result<u32, PeripheralFault> {
    if value & !0xFFF != 0 { refused(RESERVED) } else { Ok(value) }
}

/// What a data register with `data` reads as.
fn defined(data: Option<u16>, cx: &mut BusCx) -> u32 {
    if data.is_none() {
        let by = "the ADC's result of a conversion of an unknown voltage";
        cx.report(Finding::undefined_register(cx.time(), by));
    }
    data.unwrap_or(0).into()
}

/// Refuse a channel that the chip does not have, or that has no model.
fn check_channel(channel: usize) -> Result<(), PeripheralFault> {
    match channel {
        0..=15 | VREFINT | SENSOR => Ok(()),
        16 => refused("the ADC's channel 16, of which the manual does not agree what it is"),
        _ => refused("a reserved channel of the ADC"),
    }
}

const RESERVED: &str = "a reserved bit of an ADC register";
const IN_CONVERSION: &str = "a change of the ADC's settings during a conversion";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check_clock(cx)?;
        let offset = (addr & !3) - self.base;
        let word = self.noting(cx.cycle, |regs| regs.read_register(offset, cx))?;
        self.drive_outputs(cx);
        let (mask, shift) = lanes(addr, size);
        Ok((word & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check_clock(cx)?;
        if size != Size::Word {
            return refused("a byte or half-word write to an ADC register");
        }
        let result = self.noting(cx.cycle, |regs| regs.write_register(addr - regs.base, value, cx));
        self.drive_outputs(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.stop();
        self.requesting = false;
        self.drive_outputs(cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
