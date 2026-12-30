//! ADC4, the 12-bit ADC of the STM32U5: RM0456 rev 7 chapter 34, with the
//! limits of DS14216 rev 5 tables 37, 108 and 111 to 113.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes for the next step of what the ADC does
//! and for its triggers.
//!
//! # Clock
//!
//! RCC_CCIPR3's ADCDACSEL gives the kernel clock, HCLK, the HSI16 or MSIK, and
//! PRESC divides it. The model counts in half cycles of the kernel clock, and
//! what happens shows at the first edge of HCLK at or after it. A clock of the
//! ADC outside 0.14 to 55 MHz is a finding.
//!
//! # Power
//!
//! ADVREGEN switches the regulator on, and LDORDY is set tADCVREG_STUP later.
//! ADCAL then calibrates, in 123 cycles, and puts the factor into ADC_CALFACT
//! and ADC_DR. The factor is lost as the regulator goes off. A conversion
//! without one is a finding, as its result has the chip's offset. Firmware may
//! write a factor that it has kept, with ADEN set. ADEN enables the ADC, and
//! ADRDY is set after three cycles and the time of a conversion, by SMP1 and
//! RES. Using the regulator without a look at LDORDY, before the longest time
//! that the datasheet gives, is a finding.
// TODO: measure on hardware: which conversion the start-up time has, and how
// long ADSTP and ADDIS take (the model: no time).
//!
//! With AUTOFF, the ADC is off between conversions, and the start-up time comes
//! before the first of them, or with WAIT before each one. ADRDY is not set.
//! With DPD too, the autonomous mode, a trigger also switches the regulator on,
//! whose time comes first, and the ADC loads its factor again.
//!
//! # Conversions
//!
//! ADSTART converts the channels of ADC_CHSELR, in either of its two forms, at
//! once or, with EXTEN, at each edge of the trigger that EXTSEL selects (table
//! 329). The sampling begins four cycles after the start, or 3.75 on HCLK
//! divided by 4 (table 330), and two later with LFTRIG. The next conversion of
//! a sequence follows without a gap. CONT, DISCEN and WAIT act as sections
//! 34.4.12, 34.4.17 and 34.4.24 have it. Triggers during a conversion, or in a
//! wait for a read of ADC_DR, are ignored.
// TODO: measure on hardware: the latency with another kernel clock, which is
// "not deterministic", and with another prescaler (the model: four cycles from
// the first edge of the kernel clock), and between a read of ADC_DR and the
// conversion that waited for it (the model: none).
//!
//! The result is the nearest code to 4096 × V / VREF+, for the voltage as the
//! sampling ends, and VREF+ is VDDA, on whose pin the package has it. With
//! fewer bits, RES, the code is of so many. A pin without a known voltage is a
//! finding, and has to be in analog mode (section 13.3.2). ALIGN puts the
//! result at the upper end of the half-word, or of 6 bits at that of the byte.
//!
//! The oversampler (section 34.4.26) adds up 2 to 256 conversions of a channel,
//! shifts the sum and rounds it to the nearest value, and ignores ALIGN. With
//! TOVS, each conversion has a trigger of its own.
//!
//! A result that comes while EOC is set is an overrun. It sets OVR, and with
//! OVRMOD takes the place of the last one. The DMA request of `ADC4_DMA` is
//! made for each result, but not while OVR is set. Without DMACFG, the last
//! item of the DMA's block ends the conversions, and ADC_DR keeps its value
//! until firmware clears DMAEN.
// TODO: measure on hardware: what ADSTART reads then (the model: set, with a
// trigger or CONT), and that a trigger converts nothing (the model).
//!
//! # Watchdogs
//!
//! AWD1 guards one channel or all of them, and AWD2 and AWD3 those of their
//! masks. The 12 bits of the result, left-aligned, or ADC_DR\[15:4\] with the
//! oversampler, are outside the window below LTx or above HTx. That sets AWDx,
//! and two cycles later the signal of [`AWD`], which stays high until a guarded
//! conversion is inside again or ADDIS. New thresholds count from the next
//! conversion.
//!
//! # Channels inside the chip
//!
//! They are VREFINT, VCORE at the voltage of PWR's range, the temperature
//! sensor, which gives V30 at 30 °C and Avg_Slope more for each degree, VBAT /
//! 4, and one of the DAC's outputs. CCR has to switch the first and the last
//! but one on. A sample that is shorter than the datasheet has it, or
//! that comes too soon after the buffer was switched on, is a finding. The test
//! gives the temperature, as [`Config::temperature`](crate::Config).
//!
//! # Stop mode
//!
//! In Stop 0 to Stop 2, the ADC converts in its autonomous mode, with ADC4AMEN
//! of RCC_SRDAMR, and with the HSI16 or MSIK as its kernel clock (section
//! 34.4.24). A trigger has RCC start the kernel clock and the bus clocks, which
//! run until the conversions are over and the DMA has read the result. Every
//! flag but EOSMP then wakes the chip (table 337).
//!
//! # Findings about the use of the ADC
//!
//! - a change of the settings, or ADDIS, after conversions that software
//!   started, without ADSTP first (sections 34.4.8 and 34.4.13)
//! - a start longer after the last conversion than the lowest sampling rate
//!   allows, without LFTRIG or AUTOFF (section 34.4.22)
//! - on revision Z, a pin converted while SYSCFG_CFGR1 does not have ANASWVDD
//!   set and BOOSTEN clear (ES0587 rev 6 section 2.5.4), and on others one with
//!   VDDA below 2.4 V and both clear (table 132)
//!
//! # Not modelled, and a fault
//!
//! - SYSCLK, PLL2 and the HSE as the kernel clock
//! - a calibration factor other than the chip's
//! - TOVS without OVSE, or without a trigger
//! - a start by software in the autonomous mode, whose sequence begins with a
//!   hardware trigger, and DPD without AUTOFF
//! - a start by software after the DMA's last item, without DMACFG
//! - an IER, CFGR, SMPR, CHSELR, AWDxCR, OR or CCR written while ADSTART is
//!   set, and RES with ADEN set. Section 34.7.4 allows the latter, but section
//!   34.4.18 does not.
//! - ADC_PWRR and PRESC changed while ADEN is set
//! - the ADC with VDDA isolated (PWR_SVMCR's ASV clear) or below 1.62 V
//! - stopping the clock of the ADC in RCC while it is enabled or calibrates
//! - Stop mode during a conversion, or with ADSTART set but not in the
//!   autonomous mode, and Stop 3 with ADEN set, in which the ADC has no
//!   function (table 100)

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::{code, defined, hasty, volts};
use crate::dac::u5::OUTPUTS;
use crate::dmamux::request_of;
use crate::gate::{self, Gate, Hold, InStop};
use crate::limits::{StartUp, Started, least, longest};
use crate::oscillator::Oscillator;
use crate::pwr::u5::ASV_SET;
use crate::pwr::u5::stop::STOP_2;
use crate::rcc::lanes;
use crate::rcc::u5::kernels::{self, Source, autonomous};
use crate::syscfg::u5::{ANASWVDD, BOOSTEN};
use crate::trigger::{Input, Triggers};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages, gpio,
};

/// Offsets of the registers: section 34.7.
pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const IER: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const CFGR1: u32 = 0x0C;
    pub const CFGR2: u32 = 0x10;
    pub const SMPR: u32 = 0x14;
    /// ADC_AWD1TR to ADC_AWD3TR.
    pub const AWDTR: [u32; 3] = [0x20, 0x24, 0x2C];
    pub const CHSELR: u32 = 0x28;
    pub const DR: u32 = 0x40;
    pub const PWRR: u32 = 0x44;
    /// ADC_AWD2CR and ADC_AWD3CR.
    pub const AWDCR: [u32; 2] = [0xA0, 0xA4];
    pub const CALFACT: u32 = 0xC4;
    pub const OR: u32 = 0xD0;
    pub const CCR: u32 = 0x308;
}

// ADC_ISR and ADC_IER, sections 34.7.1 and 34.7.2.
pub const ADRDY: u32 = 1 << 0;
pub const EOSMP: u32 = 1 << 1;
pub const EOC: u32 = 1 << 2;
pub const EOS: u32 = 1 << 3;
pub const OVR: u32 = 1 << 4;
/// AWD1, the first of three.
pub const AWD1: u32 = 1 << 7;
pub const EOCAL: u32 = 1 << 11;
pub const LDORDY: u32 = 1 << 12;
const FLAGS: u32 = ADRDY | EOSMP | EOC | EOS | OVR | 0b111 << 7 | EOCAL | LDORDY;

// ADC_CR, section 34.7.3.
pub const ADEN: u32 = 1 << 0;
pub const ADDIS: u32 = 1 << 1;
pub const ADSTART: u32 = 1 << 2;
pub const ADSTP: u32 = 1 << 4;
pub const ADVREGEN: u32 = 1 << 28;
pub const ADCAL: u32 = 1 << 31;
const CR_BITS: u32 = ADEN | ADDIS | ADSTART | ADSTP | ADVREGEN | ADCAL;

// ADC_CFGR1, section 34.7.4.
pub const DMAEN: u32 = 1 << 0;
pub const DMACFG: u32 = 1 << 1;
pub const RES: u32 = 0b11 << 2;
pub const SCANDIR: u32 = 1 << 4;
pub const ALIGN: u32 = 1 << 5;
pub const EXTSEL: u32 = 0b111 << 6;
pub const EXTEN: u32 = 0b11 << 10;
pub const OVRMOD: u32 = 1 << 12;
pub const CONT: u32 = 1 << 13;
pub const WAIT: u32 = 1 << 14;
pub const DISCEN: u32 = 1 << 16;
pub const CHSELRMOD: u32 = 1 << 21;
pub const AWD1SGL: u32 = 1 << 22;
pub const AWD1EN: u32 = 1 << 23;
pub const AWD1CH: u32 = 0x1F << 26;
const CFGR1_BITS: u32 = 0x7CE1_7DFF;

// ADC_CFGR2, section 34.7.5.
pub const OVSE: u32 = 1 << 0;
pub const OVSR: u32 = 0b111 << 2;
pub const OVSS: u32 = 0xF << 5;
pub const TOVS: u32 = 1 << 9;
pub const LFTRIG: u32 = 1 << 29;
const CFGR2_BITS: u32 = OVSE | OVSR | OVSS | TOVS | LFTRIG;

/// SMP1, SMP2 and SMPSELx in ADC_SMPR, section 34.7.6.
const SMPR_BITS: u32 = 0xFFFF_FF77;
/// HTx and LTx in ADC_AWDxTR.
const AWDTR_BITS: u32 = 0x0FFF_0FFF;
const AWDTR_RESET: u32 = 0x0FFF_0000;
const CALFACT_BITS: u32 = 0x7F;

// ADC_PWRR, section 34.7.13.
pub const AUTOFF: u32 = 1 << 0;
pub const DPD: u32 = 1 << 1;
pub const VREFPROT: u32 = 1 << 2;
pub const VREFSECSMP: u32 = 1 << 3;

// ADC_CCR, section 34.7.18.
pub const PRESC: u32 = 0xF << 18;
pub const VREFEN: u32 = 1 << 22;
pub const VSENSESEL: u32 = 1 << 23;
pub const VBATEN: u32 = 1 << 24;
const CCR_BITS: u32 = PRESC | VREFEN | VSENSESEL | VBATEN;

/// The registers, with the reset values of section 34.7.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(0) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "SMPR", offset: reg::SMPR, reset: Some(0) },
    ModelledRegister { name: "AWD1TR", offset: reg::AWDTR[0], reset: Some(AWDTR_RESET) },
    ModelledRegister { name: "AWD2TR", offset: reg::AWDTR[1], reset: Some(AWDTR_RESET) },
    ModelledRegister { name: "CHSELR", offset: reg::CHSELR, reset: Some(0) },
    ModelledRegister { name: "AWD3TR", offset: reg::AWDTR[2], reset: Some(AWDTR_RESET) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "PWRR", offset: reg::PWRR, reset: Some(0) },
    ModelledRegister { name: "AWD2CR", offset: reg::AWDCR[0], reset: Some(0) },
    ModelledRegister { name: "AWD3CR", offset: reg::AWDCR[1], reset: Some(0) },
    ModelledRegister { name: "CALFACT", offset: reg::CALFACT, reset: Some(0) },
    ModelledRegister { name: "OR", offset: reg::OR, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
];

/// The signals ADC_AWDx_OUT, for the timers and the DMAs.
pub const AWD: [&str; 3] = ["ADC4_AWD1", "ADC4_AWD2", "ADC4_AWD3"];

/// The triggers by EXTSEL: table 329.
const TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal("TIM1_TRGO2")),
    (1, Input::Signal("TIM1_CH4")),
    (2, Input::Signal("TIM2_TRGO")),
    (3, Input::Signal("TIM15_TRGO")),
    (4, Input::Signal("TIM6_TRGO")),
    (5, Input::Signal("LPTIM1_CH1")),
    (6, Input::Signal("LPTIM3_CH2")),
    (7, Input::Exti(15)),
];

/// The channels, up to 23.
const CHANNELS: usize = 24;
// Those inside the chip: table 329.
const VREFINT: usize = 0;
const VCORE: usize = 12;
const VSENSE: usize = 13;
const VBAT: usize = 14;
const DAC: usize = 21;
/// Channels 5 to 8 "are reserved on STM32U535/545 devices" (figure 283).
const RESERVED_CHANNELS: std::ops::RangeInclusive<usize> = 5..=8;

/// Half cycles of the ADC's clock for which SMP1 or SMP2 has a channel sampled:
/// section 34.7.6.
const SAMPLING: [u64; 8] = [3, 7, 15, 25, 39, 79, 159, 1629];
/// Those that a conversion then takes, by RES: table 332.
const CONVERTING: [u64; 4] = [25, 21, 17, 13];
/// Those from a start to the sampling, and with LFTRIG more: table 330 and
/// section 34.4.22.
const LATENCY: u64 = 8;
const REARMING: u64 = 4;
/// Those of a calibration, tOFF_CAL, and those after it in which ADEN may not
/// be set: DS14216 table 108 and section 34.4.5.
const CALIBRATION: u64 = 246;
const AFTER_CALIBRATION: u64 = 8;
/// Those of tSTAB besides a conversion.
const STABILISING: u64 = 6;
/// Those from a comparison to the watchdog's signal: section 34.4.25.
const OUT_DELAY: u64 = 4;

/// What PRESC divides by.
const DIVIDERS: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];

/// fADC, in Hz, and the least VDDA: DS14216 table 108.
const CLOCK: std::ops::RangeInclusive<u64> = 140_000..=55_000_000;
const LEAST_VDDA: f64 = 1.62;
/// One period of the lowest sampling rate, by RES.
const IDLE: [Time; 4] =
    [Time::from_ns(100_000), Time::from_ns(83_333), Time::from_ns(71_428), Time::from_ns(57_142)];

/// The calibration factor of the chip. No document gives one.
// TODO: measure on hardware.
const FACTOR: u32 = 0x40;

/// VCORE in ranges 1 to 4, in volts: DS14216 section 3.9.2.
const CORE_VOLTS: [f64; 4] = [1.2, 1.1, 1.0, 0.9];

/// The temperatures that the sensor measures, in °C: TJ of DS14216 table 33.
const SENSED: std::ops::RangeInclusive<f64> = -40.0..=130.0;

/// What reads the pins, for the findings.
const BY: &str = "an ADC4 input";

const RESERVED: &str = "a reserved bit or value of an ADC4 register";
const STARTED: &str = "a change of ADC4's settings while ADSTART is set";
const ENABLED: &str = "a change of RES, PRESC or ADC4_PWRR while ADEN is set";
const NO_CLOCK: &str = "ADC4 with its kernel clock (ADCDACSEL) off";

/// What production measures of a chip with the parameters `voltages`.
///
/// They are results of ADC1's 14 bits with VDDA at 3.0 V: TS_CAL1 at 30 °C,
/// TS_CAL2 at 130 °C and VREFINT_CAL, at 0x0BFA_0710, 0x0BFA_0742 and
/// 0x0BFA_07A5 (DS14216 tables 16 and 17).
pub fn calibration(voltages: &Voltages) -> [(u32, u32); 3] {
    let result = |volts| u32::from(code(volts, 3.0, 14));
    let [v30, slope, vrefint] =
        ["V30", "Avg_Slope", "VREFINT"].map(|symbol| volts(voltages, symbol));
    [
        (0x0BFA_0710, result(v30)),
        (0x0BFA_0740, result(v30 + 100.0 * slope) << 16),
        (0x0BFA_07A4, result(vrefint) << 8),
    ]
}

/// Add the ADC.
///
/// # Panics
///
/// If the description lacks what it needs.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("ADC4 has one interrupt") };
    let base = description.base;
    let triggers = [0, 1].map(|which| {
        // Any two addresses of the ADC's own do.
        Triggers::new(base + which, "ADC4's trigger", TRIGGERS, cx)
    });
    let regs = Regs {
        base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Wiring::new(name, chip, cx).map(Arc::new),
        isr: 0,
        ier: 0,
        cfgr1: 0,
        cfgr2: 0,
        smpr: 0,
        awdtr: [AWDTR_RESET; 3],
        chselr: 0,
        awdcr: [0; 2],
        calfact: 0,
        or: 0,
        ccr: 0,
        pwrr: 0,
        dr: Some(0),
        regulator: None,
        regulator_due: None,
        has_waited: false,
        calibrated_at: None,
        enable_from: 0,
        factor: None,
        enabled: false,
        ready_at: None,
        started: false,
        needs_stop: false,
        triggers,
        waking: None,
        position: 0,
        samples: 0,
        sum: Some(0),
        job: None,
        is_delayed: false,
        idle_since: Time::ZERO,
        reference_since: Time::ZERO,
        sensor_since: Time::ZERO,
        masked: [false; 3],
        outs: Vec::new(),
        requesting: false,
        is_over: false,
        requested: None,
        is_stopped: false,
        interrupted_before: false,
        changed_at: 0,
        in_stop: InStop::default(),
        user: None,
    };
    let last = base + description.size - 1;
    cx.builder.peripheral(name, base, last, Async::new(regs, behaviour));
}

/// What the ADC is connected to, on a chip with rails.
struct Wiring {
    /// The nets and pads of the channels that are pins.
    pins: [Option<(NetId, (char, usize))>; CHANNELS],
    dac: [NetId; 2],
    gnd: NetId,
    vdda: NetId,
    vbat: Option<NetId>,
    /// ASV of PWR, and ANASWVDD and BOOSTEN of SYSCFG.
    asv: NetId,
    switches: [NetId; 2],
    /// This chip's VREFINT, and the sensor's V30 and Avg_Slope, in volts.
    vrefint: f64,
    v30: f64,
    slope: f64,
    /// The temperature of the die in °C, if the test gives it.
    temperature: Option<Measured<f64>>,
    is_revision_z: bool,
    regulator: StartUp,
    /// The longest start-up times and the least sampling times of the channels
    /// inside the chip.
    vrefint_start: Time,
    sensor_start: Time,
    vrefint_sampling: Time,
    vcore_sampling: Time,
    sensor_sampling: Time,
    vbat_sampling: Time,
    request: DriverId,
    request_signal: String,
    outs: [DriverId; 3],
}

impl Wiring {
    fn new(name: &str, chip: &Description, cx: &mut Context) -> Option<Wiring> {
        let rails = cx.sim.rails(cx.sim.component())?;
        let pins = std::array::from_fn(|channel| {
            let pad = chip.pad_of(&format!("{name}_IN{channel}"))?;
            Some((cx.pin(pad), gpio(pad).expect("a GPIO")))
        });
        let request_signal = request_of(name, "");
        let mut driver = |signal: &str| {
            let net = cx.signal(signal);
            cx.sim.driver_add(net, Electrical::PLACEHOLDER)
        };
        let (request, outs) = (driver(&request_signal), AWD.map(&mut driver));
        Some(Wiring {
            pins,
            dac: OUTPUTS.map(|name| cx.signal(name)),
            gnd: rails.gnd,
            vdda: cx.vdda.unwrap_or(rails.vcc),
            vbat: cx.vbat,
            asv: cx.signal(ASV_SET),
            switches: [ANASWVDD, BOOSTEN].map(|name| cx.signal(name)),
            vrefint: volts(&cx.voltages, "VREFINT"),
            v30: volts(&cx.voltages, "V30"),
            slope: volts(&cx.voltages, "Avg_Slope"),
            temperature: cx.temperature.clone(),
            is_revision_z: cx.revision.as_ref().is_some_and(|revision| revision.name == "Z"),
            regulator: StartUp::of(chip, "tADCVREG_STUP(ADC4)", cx),
            vrefint_start: longest(chip, "tstart_vrefint"),
            sensor_start: longest(chip, "tSTART(TS_BUF)"),
            vrefint_sampling: least(chip, "tS_vrefint"),
            vcore_sampling: least(chip, "tS_VCORE"),
            sensor_sampling: least(chip, "tS_temp"),
            vbat_sampling: least(chip, "tS_VBAT"),
            request,
            request_signal,
            outs,
        })
    }
}

/// Take the ADC through its steps, and start it on its triggers.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.wiring.is_none()) {
        return;
    }
    cx.access(|regs, bus| regs.outs_reset(bus));
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let nets = cx.regs(|regs| regs.triggers.each_ref().map(Triggers::net));
        first(
            [cx.written(), cx.clock_changed()]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(nets.into_iter().flatten().map(|net| cx.changed(net))),
        )
        .await;
    }
}

/// The kernel clock. A tick is half a cycle of it, counted from cycle 0 of HCLK
/// or from when the oscillator was ready.
struct Clock {
    /// The oscillator, or HCLK.
    own: Option<Oscillator>,
    divider: u64,
}

impl Clock {
    /// The tick of the first edge at or after `time`.
    fn tick(&self, time: Time, cx: &BusCx) -> u64 {
        2 * match &self.own {
            Some(clock) => clock.edge_at_or_after(time).expect("it runs"),
            None => cx.clock.edge_at_or_after(time),
        }
    }

    fn time(&self, tick: u64, cx: &BusCx) -> Time {
        let edge = |edge: u64| match &self.own {
            Some(clock) => clock.edge(edge).expect("it runs"),
            None => cx.clock.time_of_edge(edge),
        };
        let before = edge(tick / 2);
        if tick.is_multiple_of(2) {
            return before;
        }
        before + Time::from_ps((edge(tick / 2 + 1) - before).as_ps() / 2)
    }

    /// The first cycle of HCLK at or after `tick`.
    fn cycle(&self, tick: u64, cx: &BusCx) -> u64 {
        match self.own {
            Some(_) => cx.clock.edge_at_or_after(self.time(tick, cx)),
            None => tick.div_ceil(2),
        }
    }

    /// The ticks of `halves` half cycles of the ADC's clock.
    fn ticks(&self, halves: u64) -> u64 {
        halves * self.divider
    }

    /// Those from a start to the sampling: table 330.
    fn latency(&self) -> u64 {
        match (&self.own, self.divider) {
            (None, 4) => 30,
            _ => self.ticks(LATENCY),
        }
    }

    /// The frequency of the ADC's clock.
    fn hz(&self, cx: &BusCx) -> u64 {
        self.own.as_ref().map_or(cx.clock.hz(), Oscillator::hz) / self.divider
    }
}

/// A conversion under way, by ticks.
#[derive(Clone, Copy, Debug)]
struct Job {
    channel: usize,
    sampled_at: u64,
    done_at: u64,
    /// The code, once it is sampled: None if the voltage is not known.
    code: Option<Option<u16>>,
}

/// The registers, and what the ADC does.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Option<Arc<Wiring>>,
    isr: u32,
    ier: u32,
    cfgr1: u32,
    cfgr2: u32,
    smpr: u32,
    awdtr: [u32; 3],
    chselr: u32,
    awdcr: [u32; 2],
    calfact: u32,
    or: u32,
    ccr: u32,
    pwrr: u32,
    /// ADC_DR, if it holds a defined value.
    dr: Option<u16>,
    /// When ADVREGEN was set, while it is.
    regulator: Option<Time>,
    /// When LDORDY is to be set.
    regulator_due: Option<Time>,
    /// Firmware has seen LDORDY, or was told of not having.
    has_waited: bool,
    /// The tick at which a calibration ends, and the one from which ADEN may be
    /// set again.
    calibrated_at: Option<u64>,
    enable_from: u64,
    /// The factor inside the ADC.
    factor: Option<u32>,
    /// ADEN, and the tick at which ADRDY is to be set.
    enabled: bool,
    ready_at: Option<u64>,
    /// ADSTART.
    started: bool,
    /// Software started conversions, and ADSTP was not set since.
    needs_stop: bool,
    /// For rising edges and for falling ones.
    triggers: [Triggers; 2],
    /// A trigger in the autonomous mode whose kernel clock does not run yet.
    waking: Option<Time>,
    /// The place in the sequence, and what the oversampler has of the channel
    /// there: how many conversions, and their sum if all are known.
    position: usize,
    samples: u32,
    sum: Option<u32>,
    job: Option<Job>,
    /// The next conversion waits for a read of ADC_DR, by WAIT.
    is_delayed: bool,
    /// When the last conversion ended, or the ADC was ready.
    idle_since: Time,
    /// When VREFEN and VSENSESEL were set.
    reference_since: Time,
    sensor_since: Time,
    /// The watchdogs whose thresholds were written during the conversion.
    masked: [bool; 3],
    /// The changes of ADC_AWDx_OUT to come: the time, the watchdog, the level.
    outs: Vec<(Time, usize, bool)>,
    requesting: bool,
    /// The DMA has moved the last item of its block, without DMACFG.
    is_over: bool,
    /// The level that the DMA request was last driven to.
    requested: Option<bool>,
    /// HCLK's domain is in Stop mode.
    is_stopped: bool,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
    in_stop: InStop,
    /// The clock that RCC has to keep for it.
    user: Option<Source>,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Report an ADC that is started too seldom or clocked outside its range.
fn off_speed(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::ClockFrequency, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

impl Regs {
    fn wiring(&self) -> Arc<Wiring> {
        self.wiring.clone().expect("a chip without rails has no access to ADC4")
    }

    /// RES.
    fn res(&self) -> usize {
        ((self.cfgr1 & RES) >> 2) as usize
    }

    /// The number of bits of a code.
    fn bits(&self) -> u32 {
        12 - 2 * self.res() as u32
    }

    fn is_triggered(&self) -> bool {
        self.cfgr1 & EXTEN != 0
    }

    fn is_autonomous(&self) -> bool {
        self.pwrr & (AUTOFF | DPD) == AUTOFF | DPD
    }

    /// Whether a start converts a part of the sequence only.
    fn is_discontinuous(&self) -> bool {
        self.cfgr1 & DISCEN != 0 || self.cfgr2 & TOVS != 0
    }

    /// Whether a conversion is under way, or about to be.
    fn is_converting(&self) -> bool {
        self.job.is_some() || self.is_delayed || self.waking.is_some()
    }

    /// Half cycles of the ADC's clock that SMPSELx has `channel` sampled for.
    fn sampling(&self, channel: usize) -> u64 {
        let smp2 = self.smpr >> (8 + channel) & 1 != 0;
        SAMPLING[(self.smpr >> if smp2 { 4 } else { 0 } & 0b111) as usize]
    }

    /// Half cycles of the ADC's clock of tSTAB.
    fn start_up(&self) -> u64 {
        STABILISING + SAMPLING[(self.smpr & 0b111) as usize] + CONVERTING[self.res()]
    }

    /// The channels of ADC_CHSELR in the order of their conversion: section
    /// 34.4.9.
    fn sequence(&self) -> Vec<usize> {
        if self.cfgr1 & CHSELRMOD != 0 {
            let selected = (0..8).map(|place| (self.chselr >> (4 * place) & 0xF) as usize);
            return selected.take_while(|&channel| channel != 0xF).collect();
        }
        let mut sequence: Vec<usize> =
            (0..CHANNELS).filter(|channel| self.chselr >> channel & 1 != 0).collect();
        if self.cfgr1 & SCANDIR != 0 {
            sequence.reverse();
        }
        sequence
    }

    // ---- the clock ----

    /// The kernel clock that RCC selects.
    fn source(shared: &Shared) -> Option<Source> {
        kernels::ADC_DAC.source(&shared.counted.ccipr)
    }

    /// The kernel clock, or None if it does not run at `time`.
    fn clock_at(&self, time: Time, cx: &BusCx) -> Result<Option<Clock>, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let divider = DIVIDERS[((self.ccr & PRESC) >> 18) as usize];
        match Self::source(shared) {
            Some(Source::Pclk) => Ok(Some(Clock { own: None, divider })),
            Some(source @ (Source::Hsi16 | Source::Msik)) => {
                let own = kernels::counted(source, time, shared);
                Ok(own.map(|own| Clock { own: Some(own.clone()), divider }))
            }
            _ => refused("SYSCLK, PLL2 or the HSE as ADC4's kernel clock (ADCDACSEL)"),
        }
    }

    fn clock(&self, cx: &BusCx) -> Result<Clock, PeripheralFault> {
        match self.clock_at(cx.time(), cx)? {
            Some(clock) => Ok(clock),
            None => refused(NO_CLOCK),
        }
    }

    /// Have RCC keep the kernel clock while the regulator is on, and refuse to
    /// close the gate of an ADC at work.
    fn user_follow(&mut self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        let source = Self::source(shared).filter(|it| matches!(it, Source::Hsi16 | Source::Msik));
        let user = source.filter(|_| self.regulator.is_some() || self.enabled);
        if user != self.user {
            shared.counted.user_remove(self.gate);
            if let Some(source) = user {
                shared.counted.user_add(self.gate, source);
            }
            self.user = user;
        }
        let hold = if self.enabled || self.calibrated_at.is_some() {
            Hold::Unstoppable("stopping the clock of ADC4 while it is enabled or calibrates")
        } else {
            Hold::Idle
        };
        shared.gates.hold_set(self.gate, hold);
    }

    /// Ask for the clocks in Stop mode while there is something to do.
    fn clocks_ask(&mut self, cx: &mut BusCx) {
        let works = self.is_autonomous() && self.enabled;
        let at_work = works && self.is_converting();
        let now = self.waking.unwrap_or(cx.time());
        let asks = at_work.then(|| self.in_stop.asks.unwrap_or(now));
        let told = InStop { works, counts: false, asks, asks_bus: asks };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    // ---- what happens by itself ----

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        self.is_stopped = cx.shared::<Shared>().oscillators_stopped;
        let result = self.noting(cx.cycle, |regs| {
            regs.steps_take(cx)?;
            regs.triggers_take(cx)?;
            regs.steps_take(cx)
        });
        self.request_drive(cx);
        self.clocks_ask(cx);
        result?;
        self.next(cx)
    }

    /// The next cycle at which something happens by itself.
    fn next(&self, cx: &BusCx) -> Result<Option<u64>, PeripheralFault> {
        let now = cx.cycle;
        let ticks: Vec<u64> = [self.calibrated_at, self.ready_at]
            .into_iter()
            .chain([self
                .job
                .map(|job| if job.code.is_none() { job.sampled_at } else { job.done_at })])
            .flatten()
            .collect();
        let times = self.regulator_due.into_iter().chain(self.outs.iter().map(|out| out.0));
        let mut due: Vec<u64> = times.map(|time| cx.clock.edge_at_or_after(time)).collect();
        if !ticks.is_empty() {
            let clock = self.clock(cx)?;
            due.extend(ticks.into_iter().map(|tick| clock.cycle(tick, cx)));
        }
        if self.waking.is_some() {
            let shared = cx.shared::<Shared>();
            let clocks = &shared.counted;
            let on_hsi16 = Self::source(shared) == Some(Source::Hsi16);
            let clock = if on_hsi16 { &clocks.hsi16 } else { &clocks.msik };
            let ready = clock.as_ref().and_then(Oscillator::ready_at);
            due.push(ready.map_or(now, |at| cx.clock.edge_at_or_after(at)));
        }
        Ok(due.into_iter().min().map(|cycle| cycle.max(now + 1)))
    }

    /// Whether `tick` has come.
    fn is_due(&self, tick: Option<u64>, cx: &BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(tick) = tick else { return Ok(None) };
        Ok((self.clock(cx)?.cycle(tick, cx) <= cx.cycle).then_some(tick))
    }

    /// Take the steps that are due.
    fn steps_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator_due.is_some_and(|time| time <= cx.time()) {
            self.regulator_due = None;
            self.isr |= LDORDY;
        }
        if let Some(tick) = self.is_due(self.calibrated_at, cx)? {
            self.calibrated_at = None;
            self.enable_from = tick + self.clock(cx)?.ticks(AFTER_CALIBRATION);
            (self.factor, self.calfact) = (Some(FACTOR), FACTOR);
            self.dr = Some(FACTOR as u16);
            self.isr |= EOCAL;
            self.user_follow(cx);
        }
        if let Some(tick) = self.is_due(self.ready_at, cx)? {
            self.ready_at = None;
            self.idle_since = self.clock(cx)?.time(tick, cx);
            self.isr |= ADRDY;
        }
        if let Some(trigger) = self.waking
            && let Some(clock) = self.clock_at(cx.time(), cx)?
        {
            self.waking = None;
            let regulator = self.wiring().regulator.chip;
            let on = clock.time(clock.tick(trigger, cx), cx) + regulator;
            self.regulator_due = Some(on);
            let start = clock.tick(on, cx) + clock.ticks(self.start_up()) + self.latency(&clock);
            self.begin(start, &clock)?;
        }
        while let Some(mut job) = self.job {
            let next = if job.code.is_none() { job.sampled_at } else { job.done_at };
            if self.is_due(Some(next), cx)?.is_none() {
                break;
            }
            // One that faults is over, or its step stays due for ever.
            self.job = None;
            if let Some(code) = job.code {
                self.converted(job, code, cx)?;
            } else {
                job.code = Some(self.sample(job.channel, cx)?);
                self.isr |= EOSMP;
                self.job = Some(job);
            }
        }
        self.outs_drive(cx);
        Ok(())
    }

    /// Drive the watchdogs' signals where that is due.
    fn outs_drive(&mut self, cx: &mut BusCx) {
        while let Some(&(time, which, level)) = self.outs.first() {
            if time > cx.time() {
                break;
            }
            self.outs.remove(0);
            cx.drive(self.wiring().outs[which], if level { Drive::High } else { Drive::Low });
        }
    }

    fn outs_reset(&self, cx: &mut BusCx) {
        for out in self.wiring().outs {
            cx.drive(out, Drive::Low);
        }
    }

    /// Take the triggers up to now.
    fn triggers_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mut times = Vec::new();
        for triggers in &mut self.triggers {
            times.extend(triggers.take_times(cx)?);
        }
        times.sort();
        for time in times {
            // Sections 34.4.16 and 34.4.24.
            let is_waiting = self.cfgr1 & WAIT != 0 && self.isr & EOC != 0;
            if self.started && !self.is_converting() && !is_waiting && !self.is_over {
                self.start(time, cx)?;
            }
        }
        Ok(())
    }

    // ---- starts ----

    /// The ticks from a start to the sampling.
    fn latency(&self, clock: &Clock) -> u64 {
        let rearming = if self.cfgr2 & LFTRIG != 0 { clock.ticks(REARMING) } else { 0 };
        clock.latency() + rearming
    }

    /// Start converting for a trigger at `time`, or for ADSTART.
    fn start(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.start_check(time, cx)?;
        if self.is_autonomous() {
            self.waking = Some(time);
            return if self.is_stopped { Ok(()) } else { self.clock(cx).map(drop) };
        }
        let clock = self.clock(cx)?;
        let start_up = if self.pwrr & AUTOFF != 0 { clock.ticks(self.start_up()) } else { 0 };
        self.begin(clock.tick(time, cx) + start_up + self.latency(&clock), &clock)
    }

    /// Check what a start at `time` needs.
    fn start_check(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let sequence = self.sequence();
        if sequence.is_empty() {
            return undefined("a start of ADC4 without a channel in ADC4_CHSELR");
        }
        let wiring = self.wiring();
        for &channel in &sequence {
            self.channel_check(channel, &wiring)?;
        }
        self.supply(cx)?;
        match self.factor {
            None => {
                hasty("an ADC4 conversion without a calibration (ADCAL, ADC4_CALFACT)", cx);
            }
            Some(factor) if factor != FACTOR => {
                return refused("an ADC4 conversion with a calibration factor of another chip");
            }
            Some(_) => {}
        }
        let is_kept = self.cfgr2 & LFTRIG != 0 || self.pwrr & AUTOFF != 0;
        if !is_kept && time > self.idle_since + IDLE[self.res()] {
            off_speed("ADC4, idle for longer than its lowest sampling rate without LFTRIG", cx);
        }
        Ok(())
    }

    /// Refuse a channel that the chip lacks or that is off.
    fn channel_check(&self, channel: usize, wiring: &Wiring) -> Result<(), PeripheralFault> {
        let switched = |bit, what| if self.ccr & bit == 0 { undefined(what) } else { Ok(()) };
        match channel {
            VREFINT => switched(VREFEN, "a conversion of VREFINT with VREFEN in ADC4_CCR clear"),
            VSENSE => {
                switched(VSENSESEL, "a conversion of VSENSE with VSENSESEL in ADC4_CCR clear")
            }
            VBAT => switched(VBATEN, "a conversion of VBAT with VBATEN in ADC4_CCR clear"),
            VCORE | DAC => Ok(()),
            channel if RESERVED_CHANNELS.contains(&channel) => {
                refused("a reserved channel of ADC4 (5 to 8)")
            }
            channel if wiring.pins[channel].is_none() => {
                refused("a channel of ADC4 that the package has no pin for")
            }
            _ => Ok(()),
        }
    }

    /// VDDA, which has to be there, in volts.
    fn supply(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let wiring = self.wiring();
        if cx.nets.level(wiring.asv) != Level::High {
            return undefined("ADC4 on with VDDA isolated (ASV in PWR_SVMCR clear)");
        }
        match cx.nets.voltage(wiring.vdda, wiring.gnd) {
            Some(volts) if volts < LEAST_VDDA => undefined("ADC4 on with VDDA below 1.62 V"),
            Some(volts) => Ok(volts),
            None => refused("ADC4 with no voltage known for VDDA"),
        }
    }

    /// Report the regulator in use before it may be ready.
    fn ready_check(&self, cx: &mut BusCx) {
        let Some(since) = self.regulator else { return };
        if !self.has_waited && cx.time() < Started::after(since, self.wiring().regulator).latest {
            cx.report(Finding::busy(cx.time(), "ADC4, whose regulator may not be ready yet"));
        }
    }

    /// Report an ADC clock outside its range.
    fn speed_check(clock: &Clock, cx: &mut BusCx) {
        if !CLOCK.contains(&clock.hz(cx)) {
            off_speed("ADC4, whose clock is outside 0.14 to 55 MHz", cx);
        }
    }

    // ---- conversions ----

    /// Begin sampling the channel that is next, at `tick`.
    fn begin(&mut self, tick: u64, clock: &Clock) -> Result<(), PeripheralFault> {
        let Some(&channel) = self.sequence().get(self.position) else {
            return undefined("ADC4_CHSELR shorter than the sequence that ADC4 is in");
        };
        self.masked = [false; 3];
        let sampled_at = tick + clock.ticks(self.sampling(channel));
        let done_at = sampled_at + clock.ticks(CONVERTING[self.res()]);
        self.job = Some(Job { channel, sampled_at, done_at, code: None });
        Ok(())
    }

    /// Sample `channel`. The code, if the voltage is known.
    fn sample(&self, channel: usize, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let wiring = self.wiring();
        let vdda = self.supply(cx)?;
        let least = match channel {
            VREFINT => wiring.vrefint_sampling,
            VCORE => wiring.vcore_sampling,
            VSENSE => wiring.sensor_sampling,
            VBAT => wiring.vbat_sampling,
            _ => Time::ZERO,
        };
        let ps = self.sampling(channel) * 1_000_000_000_000 / (2 * self.clock(cx)?.hz(cx));
        if Time::from_ps(ps) < least {
            hasty("an ADC4 sample of a channel inside the chip, shorter than its tS", cx);
        }
        let volts = match channel {
            VREFINT => {
                Self::started_check(self.reference_since + wiring.vrefint_start, cx);
                Some(wiring.vrefint)
            }
            VCORE => {
                let now = cx.time();
                let clocks = &mut cx.shared_mut::<Shared>().clocks;
                clocks.settle(now)?;
                Some(CORE_VOLTS[clocks.range() - 1])
            }
            VSENSE => {
                Self::started_check(self.sensor_since + wiring.sensor_start, cx);
                Some(Self::sensor(&wiring, cx)?)
            }
            VBAT => {
                let volts = wiring.vbat.and_then(|vbat| cx.nets.voltage(vbat, wiring.gnd));
                match volts {
                    Some(volts) => Some(volts / 4.0),
                    None => return refused("ADC4 with no voltage known for VBAT"),
                }
            }
            DAC => Self::voltage(wiring.dac[self.or as usize], &wiring, cx),
            _ => {
                let (net, (port, pin)) = wiring.pins[channel].expect("checked at the start");
                if cx.shared::<Shared>().inputs[&port].analog >> pin & 1 == 0 {
                    return undefined("an ADC4 channel on a pin that is not in analog mode");
                }
                Self::switches_check(&wiring, vdda, cx);
                Self::voltage(net, &wiring, cx)
            }
        };
        Ok(volts.map(|volts| code(volts, vdda, self.bits())))
    }

    /// Report a buffer that may not be ready before `latest`.
    fn started_check(latest: Time, cx: &mut BusCx) {
        if cx.time() < latest {
            hasty("an ADC4 conversion within the start-up time of VREFINT or VSENSE", cx);
        }
    }

    /// The voltage of `net`. One that nobody knows is a finding.
    fn voltage(net: NetId, wiring: &Wiring, cx: &mut BusCx) -> Option<f64> {
        let volts = cx.nets.voltage(net, wiring.gnd);
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// The voltage of the temperature sensor.
    fn sensor(wiring: &Wiring, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let temperature = wiring.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "ADC4's temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !SENSED.contains(&celsius) {
            return undefined("ADC4's temperature sensor outside -40 to 130 degrees C");
        }
        Ok(wiring.v30 + wiring.slope * (celsius - 30.0))
    }

    /// Report I/O analog switches on a supply on which they do not work.
    fn switches_check(wiring: &Wiring, vdda: f64, cx: &mut BusCx) {
        let [on_vdd, booster] = wiring.switches.map(|net| cx.nets.level(net) == Level::High);
        if wiring.is_revision_z {
            if !on_vdd || booster {
                let by = "ADC4, whose I/O analog switches do not work without ANASWVDD set and \
                          BOOSTEN clear in SYSCFG_CFGR1 (ES0587 rev 6 section 2.5.4)";
                cx.report(Finding::erratum(cx.time(), by));
            }
        } else if vdda < 2.4 && !on_vdd && !booster {
            hasty("an ADC4 sample with VDDA below 2.4 V and ANASWVDD and BOOSTEN clear", cx);
        }
    }

    /// The conversion of `job` ends, with `code` if it is known.
    fn converted(
        &mut self,
        job: Job,
        code: Option<u16>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let clock = self.clock(cx)?;
        self.idle_since = clock.time(job.done_at, cx);
        self.samples += 1;
        self.sum = self.sum.zip(code).map(|(sum, code)| sum + u32::from(code));
        let is_oversampled = self.cfgr2 & OVSE != 0;
        let ratio = if is_oversampled { 2 << ((self.cfgr2 & OVSR) >> 2) } else { 1 };
        if self.samples < ratio {
            return if self.cfgr2 & TOVS != 0 { Ok(()) } else { self.begin(job.done_at, &clock) };
        }
        self.samples = 0;
        let sum = self.sum.replace(0);
        let (data, compared) = if is_oversampled {
            let data = sum.map(|sum| oversampled(sum, (self.cfgr2 & OVSS) >> 5));
            (data, data.map(|data| data >> 4))
        } else {
            let data = sum.map(|code| self.aligned(code as u16));
            (data, sum.map(|code| (code << (12 - self.bits())) as u16))
        };
        let out_at = clock.time(job.done_at + clock.ticks(OUT_DELAY), cx);
        self.watch(job.channel, compared, out_at, cx)?;
        self.store(data);
        self.position += 1;
        let is_last = self.position == self.sequence().len();
        if is_last {
            self.position = 0;
            self.isr |= EOS;
        }
        if is_last && self.cfgr1 & CONT == 0 || self.is_discontinuous() {
            // Section 34.4.13.
            self.started &= self.is_triggered();
            return Ok(());
        }
        if self.cfgr1 & WAIT != 0 && self.isr & EOC != 0 {
            self.is_delayed = true;
            return Ok(());
        }
        self.begin(job.done_at, &clock)
    }

    /// `code` as ADC_DR has it: figure 291.
    fn aligned(&self, code: u16) -> u16 {
        match self.bits() {
            _ if self.cfgr1 & ALIGN == 0 => code,
            6 => code << 2,
            bits => code << (16 - bits),
        }
    }

    /// Put `data` into ADC_DR: section 34.4.23.
    fn store(&mut self, data: Option<u16>) {
        let is_unread = self.isr & EOC != 0;
        if is_unread {
            self.isr |= OVR;
        }
        let has_overrun = self.isr & OVR != 0;
        if has_overrun && self.cfgr1 & OVRMOD == 0 {
            return;
        }
        self.dr = data;
        self.isr |= EOC;
        if self.cfgr1 & DMAEN != 0 && !has_overrun {
            self.requesting = true;
        }
    }

    /// Compare `value`, of 12 bits, with the windows that guard `channel`. The
    /// signals follow at `at`.
    fn watch(
        &mut self,
        channel: usize,
        value: Option<u16>,
        at: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let single = self.cfgr1 & AWD1SGL == 0 || self.cfgr1 & AWD1CH == (channel as u32) << 26;
        let guards = [
            self.cfgr1 & AWD1EN != 0 && single,
            self.awdcr[0] >> channel & 1 != 0,
            self.awdcr[1] >> channel & 1 != 0,
        ];
        for which in (0..3).filter(|&which| guards[which] && !self.masked[which]) {
            let (low, high) = (self.awdtr[which] & 0xFFF, self.awdtr[which] >> 16);
            let unused = (1 << (12 - self.bits())) - 1;
            if self.cfgr2 & OVSE == 0 && (low | high) & unused != 0 {
                return undefined(
                    "a threshold of ADC4's watchdogs with bits below its resolution (table 333)",
                );
            }
            let Some(value) = value else {
                let by = "ADC4's watchdog after a conversion of an unknown voltage";
                cx.report(Finding::undefined_register(cx.time(), by));
                continue;
            };
            let is_outside = !(low..=high).contains(&value.into());
            if is_outside {
                self.isr |= AWD1 << which;
            }
            self.outs.push((at, which, is_outside));
        }
        Ok(())
    }

    /// ADC_DR was read, or EOC cleared.
    fn data_taken(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.isr &= !EOC;
        self.requesting = false;
        if std::mem::take(&mut self.is_delayed) {
            let clock = self.clock(cx)?;
            let start_up = if self.pwrr & AUTOFF != 0 { clock.ticks(self.start_up()) } else { 0 };
            self.begin(clock.tick(cx.time(), cx) + start_up, &clock)?;
        }
        Ok(())
    }

    /// End the conversions, and start the sequence over.
    fn stop(&mut self) {
        (self.job, self.waking, self.is_delayed) = (None, None, false);
        (self.position, self.samples, self.sum) = (0, 0, Some(0));
    }

    // ---- the interrupt and the DMA ----

    fn interrupts_now(&self) -> bool {
        // Table 337.
        let sleeping = if self.is_stopped { EOSMP } else { 0 };
        self.isr & self.ier & !sleeping != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    fn request_drive(&mut self, cx: &mut BusCx) {
        if self.requested != Some(self.requesting) {
            self.requested = Some(self.requesting);
            let drive = if self.requesting { Drive::High } else { Drive::Low };
            cx.drive(self.wiring().request, drive);
        }
    }

    /// Whether the DMA is moving the last item of its block.
    fn is_last_item(&self, cx: &BusCx) -> bool {
        let progress = cx.shared::<Shared>().dma.progress(&self.wiring().request_signal, None);
        progress.is_some_and(|progress| progress.left == 1 && !progress.is_followed)
    }

    /// Read ADC_DR.
    fn result_take(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.requesting && cx.outside() && self.cfgr1 & DMACFG == 0 && self.is_last_item(cx) {
            self.is_over = true;
            self.stop();
        }
        let data = defined(self.dr, cx);
        self.data_taken(cx)?;
        Ok(data)
    }

    // ---- registers ----

    fn cr(&self) -> u32 {
        let bit = |set, bit| if set { bit } else { 0 };
        bit(self.enabled, ADEN)
            | bit(self.started, ADSTART)
            | bit(self.regulator.is_some(), ADVREGEN)
            | bit(self.calibrated_at.is_some(), ADCAL)
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return refused(RESERVED);
        }
        let before = self.cr();
        // The other bits are set by writing 1, and writing 0 does nothing.
        let set = value & !before & !ADVREGEN;
        if set.count_ones() > 1 {
            return undefined("several commands in one write of ADC4_CR");
        }
        if (value ^ before) & ADVREGEN != 0 {
            if before & !ADVREGEN != 0 || set != 0 {
                return undefined("a change of ADVREGEN in ADC4_CR while ADC4 is not disabled");
            }
            let now = cx.time();
            let is_on = value & ADVREGEN != 0;
            self.regulator = is_on.then_some(now);
            self.regulator_due = is_on.then(|| now + self.wiring().regulator.chip);
            (self.has_waited, self.factor) = (false, None);
        }
        match set {
            ADCAL => self.calibrate(cx)?,
            ADEN => self.enable(cx)?,
            ADDIS if self.enabled => self.disable(cx)?,
            ADSTART => self.go(cx)?,
            ADSTP if !self.enabled => return undefined("ADSTP in ADC4_CR with ADEN clear"),
            ADSTP => {
                self.stop();
                (self.started, self.needs_stop) = (false, false);
                self.triggers_select(cx)?;
            }
            // ADDIS "is only effective when ADEN = 1".
            _ => {}
        }
        self.user_follow(cx);
        Ok(())
    }

    /// ADCAL: section 34.4.4.
    fn calibrate(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator.is_none()
            || self.enabled
            || self.pwrr & (AUTOFF | DPD) != 0
            || self.cfgr1 & DMAEN != 0
        {
            return undefined(
                "ADCAL in ADC4_CR without ADVREGEN, or with ADEN, AUTOFF, DPD or DMAEN set",
            );
        }
        self.ready_check(cx);
        self.supply(cx)?;
        let clock = self.clock(cx)?;
        Self::speed_check(&clock, cx);
        self.calibrated_at = Some(clock.tick(cx.time(), cx) + clock.ticks(CALIBRATION));
        Ok(())
    }

    /// ADEN: section 34.4.5.
    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator.is_none() {
            return undefined("ADEN in ADC4_CR with ADVREGEN clear");
        }
        self.ready_check(cx);
        self.supply(cx)?;
        let clock = self.clock(cx)?;
        let tick = clock.tick(cx.time(), cx);
        if self.calibrated_at.is_some() || tick < self.enable_from {
            return undefined("ADEN in ADC4_CR during a calibration or in the 4 cycles after it");
        }
        Self::speed_check(&clock, cx);
        self.enabled = true;
        self.ready_at = (self.pwrr & AUTOFF == 0).then(|| tick + clock.ticks(self.start_up()));
        Ok(())
    }

    /// ADDIS.
    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.started {
            return undefined("ADDIS in ADC4_CR while ADSTART is set");
        }
        self.stop_check(cx);
        self.stop();
        (self.enabled, self.ready_at) = (false, None);
        self.outs.clear();
        self.outs_reset(cx);
        Ok(())
    }

    /// ADSTART.
    fn go(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled || self.ready_at.is_some() {
            return undefined("ADSTART in ADC4_CR before ADC4 is enabled and ADRDY set");
        }
        let is_triggered = self.is_triggered();
        if self.cfgr1 & CONT != 0 && self.is_discontinuous() {
            return undefined("CONT together with DISCEN or TOVS in ADC4_CFGR1 and ADC4_CFGR2");
        }
        if self.cfgr2 & TOVS != 0 && (self.cfgr2 & OVSE == 0 || !is_triggered) {
            return refused("TOVS in ADC4_CFGR2 without OVSE or without a hardware trigger");
        }
        self.started = true;
        if is_triggered {
            return self.triggers_select(cx);
        }
        if self.is_autonomous() {
            return undefined("a start of ADC4 by software in the autonomous mode (AUTOFF, DPD)");
        }
        if self.is_over {
            return refused(
                "a start of ADC4 by software after the DMA's last item, with DMAEN still set and \
                 DMACFG clear",
            );
        }
        self.needs_stop = true;
        if self.cfgr1 & WAIT != 0 && self.isr & EOC != 0 {
            self.start_check(cx.time(), cx)?;
            self.is_delayed = true;
            return Ok(());
        }
        self.start(cx.time(), cx)
    }

    /// Watch the selected trigger while ADSTART is set, and else none.
    fn triggers_select(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let edges = if self.started { (self.cfgr1 & EXTEN) >> 10 } else { 0 };
        let select = (self.cfgr1 & EXTSEL) >> 6;
        for (which, triggers) in self.triggers.iter_mut().enumerate() {
            let selected = (edges >> which & 1 != 0).then_some((select, which == 1));
            triggers.select(selected, cx)?;
        }
        Ok(())
    }

    /// Report a change after conversions by software without ADSTP.
    fn stop_check(&mut self, cx: &mut BusCx) {
        if std::mem::take(&mut self.needs_stop) {
            let by = "ADC4, changed after a start by software without ADSTP";
            cx.report(Finding::busy(cx.time(), by));
        }
    }

    /// Check a change of settings from `old` to `new`, of whose bits those of
    /// `bits` exist.
    fn change_check(
        &mut self,
        [old, new]: [u32; 2],
        bits: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if new & !bits != 0 {
            return refused(RESERVED);
        }
        if old != new {
            if self.started {
                return undefined(STARTED);
            }
            self.stop_check(cx);
        }
        Ok(())
    }

    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.change_check([self.cfgr1, value], CFGR1_BITS, cx)?;
        let channel = (value & AWD1CH) >> 26;
        if value & AWD1EN != 0 && value & AWD1SGL != 0 && channel as usize >= CHANNELS {
            return refused(RESERVED);
        }
        if self.enabled && (value ^ self.cfgr1) & RES != 0 {
            return undefined(ENABLED);
        }
        if value & DMAEN == 0 {
            (self.requesting, self.is_over) = (false, false);
        }
        self.cfgr1 = value;
        Ok(())
    }

    fn pwrr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(AUTOFF | DPD | VREFPROT | VREFSECSMP) != 0 {
            return refused(RESERVED);
        }
        if value != self.pwrr && self.enabled {
            return undefined(ENABLED);
        }
        if value & (AUTOFF | DPD) == DPD {
            return refused("DPD in ADC4_PWRR without AUTOFF");
        }
        if value & (VREFPROT | VREFSECSMP) == VREFSECSMP {
            return undefined("VREFSECSMP in ADC4_PWRR without VREFPROT");
        }
        self.pwrr = value;
        Ok(())
    }

    fn ccr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.change_check([self.ccr, value], CCR_BITS, cx)?;
        if (value & PRESC) >> 18 >= DIVIDERS.len() as u32 {
            return refused(RESERVED);
        }
        let set = value & !self.ccr;
        if (value ^ self.ccr) & PRESC != 0 && (self.enabled || self.calibrated_at.is_some()) {
            return undefined(ENABLED);
        }
        if set & VREFEN != 0 {
            self.reference_since = cx.time();
        }
        if set & VSENSESEL != 0 {
            self.sensor_since = cx.time();
        }
        self.ccr = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(which) = reg::AWDTR.iter().position(|&at| at == offset) {
            if value & !AWDTR_BITS != 0 {
                return refused(RESERVED);
            }
            self.awdtr[which] = value;
            // Section 34.4.25: "the watchdog function is masked for this
            // conversion".
            self.masked[which] = self.job.is_some();
            return Ok(());
        }
        if let Some(which) = reg::AWDCR.iter().position(|&at| at == offset) {
            self.change_check([self.awdcr[which], value], 0xFF_FFFF, cx)?;
            self.awdcr[which] = value;
            return Ok(());
        }
        match offset {
            reg::ISR => {
                let is_taken = self.isr & value & EOC != 0;
                self.isr &= !(value & FLAGS);
                if is_taken {
                    self.data_taken(cx)?;
                }
            }
            // HAL's interrupt handler clears these after a conversion that
            // software started, so that is no finding.
            reg::IER => {
                if value & !FLAGS != 0 {
                    return refused(RESERVED);
                }
                if value != self.ier && self.started {
                    return undefined(STARTED);
                }
                self.ier = value;
            }
            reg::CR => self.cr_write(value, cx)?,
            reg::CFGR1 => self.cfgr1_write(value, cx)?,
            reg::CFGR2 => {
                self.change_check([self.cfgr2, value], CFGR2_BITS, cx)?;
                if (value & OVSS) >> 5 > 8 {
                    return refused(RESERVED);
                }
                (self.samples, self.sum) = (0, Some(0));
                self.cfgr2 = value;
            }
            reg::SMPR => {
                self.change_check([self.smpr, value], SMPR_BITS, cx)?;
                self.smpr = value;
            }
            reg::CHSELR => {
                let bits = if self.cfgr1 & CHSELRMOD != 0 { u32::MAX } else { 0xFF_FFFF };
                self.change_check([self.chselr, value], bits, cx)?;
                self.position = 0;
                self.chselr = value;
            }
            reg::PWRR => self.pwrr_write(value)?,
            reg::CALFACT => {
                if value & !CALFACT_BITS != 0 {
                    return refused(RESERVED);
                }
                if !self.enabled || self.started {
                    return undefined("a write of ADC4_CALFACT without ADEN or with ADSTART set");
                }
                // Section 34.7.16 has a new factor used "once a new calibration
                // is launched", but section 34.4.4 "as soon as a new conversion
                // is launched".
                (self.calfact, self.factor) = (value, Some(value));
            }
            reg::OR => {
                self.change_check([self.or, value], 1, cx)?;
                self.or = value;
            }
            reg::CCR => self.ccr_write(value, cx)?,
            // Read-only.
            reg::DR => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(which) = reg::AWDTR.iter().position(|&at| at == offset) {
            return Ok(self.awdtr[which]);
        }
        if let Some(which) = reg::AWDCR.iter().position(|&at| at == offset) {
            return Ok(self.awdcr[which]);
        }
        Ok(match offset {
            reg::ISR => {
                self.has_waited |= self.isr & LDORDY != 0;
                self.isr
            }
            reg::IER => self.ier,
            reg::CR => self.cr(),
            reg::CFGR1 => self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::SMPR => self.smpr,
            reg::CHSELR => self.chselr,
            reg::DR => self.result_take(cx)?,
            reg::PWRR => self.pwrr,
            reg::CALFACT => self.calfact,
            reg::OR => self.or,
            reg::CCR => self.ccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("ADC4 with its clock disabled in RCC_AHB3ENR");
        }
        if self.wiring.is_none() {
            return refused("ADC4 on a chip without rails");
        }
        Ok(())
    }
}

/// The oversampler's result for a `sum` with OVSS at `shift`: section 34.4.26.
fn oversampled(sum: u32, shift: u32) -> u16 {
    ((sum + (1 << shift >> 1)) >> shift) as u16
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(cx)?;
        self.catch_up(cx)?;
        let offset = (addr & !3) - self.base;
        let word = self.noting(cx.cycle, |regs| regs.register_read(offset, cx))?;
        self.catch_up(cx)?;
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
        self.access_check(cx)?;
        if size != Size::Word {
            return refused("a byte or half-word write to an ADC4 register");
        }
        self.catch_up(cx)?;
        let offset = addr - self.base;
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))?;
        self.catch_up(cx)?;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        if mode.is_none() || shared.standby.is_some() {
            return Ok(false);
        }
        if shared.lpms > STOP_2 && self.enabled {
            return undefined("Stop 3 mode with ADC4 enabled, in which it has no function");
        }
        if self.calibrated_at.is_some() || self.ready_at.is_some() || self.is_converting() {
            return refused("Stop mode while ADC4 converts, calibrates or starts up");
        }
        if !self.started {
            return Ok(false);
        }
        if !self.is_autonomous() {
            return undefined("Stop mode with ADSTART set in ADC4_CR, not in the autonomous mode");
        }
        if !matches!(Self::source(shared), Some(Source::Hsi16 | Source::Msik)) {
            return undefined("Stop mode with ADC4 to convert there, not on the HSI16 or MSIK");
        }
        if shared.srdamr & autonomous("ADC4").expect("it is in the SmartRun domain") == 0 {
            return refused("Stop mode with ADC4 to convert there and its ADC4AMEN bit clear");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        shared.gates.in_stop_set(self.gate, InStop::default());
        shared.counted.user_remove(self.gate);
        let requested = self.requested;
        self.clone_from(initial);
        self.requested = requested;
        self.triggers_select(cx)?;
        if self.wiring.is_some() {
            self.outs_reset(cx);
            self.request_drive(cx);
        }
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
