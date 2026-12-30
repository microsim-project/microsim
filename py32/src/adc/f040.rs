//! The PY32F040's ADC: PY32F040 Reference Manual V0.2 ("RM") chapter 14.
//!
//! Its registers are laid out as the STM32F1's, not as the PY32F030's. The
//! PY32F040 Datasheet V1.1 ("DS") has its limits, in sections 5.3.14 and
//! 5.3.17 to 5.3.20, and section 3 of Puya's application note AN1034E V1.7
//! what the ADC needs that the manual does not say. Where these leave
//! something open, Puya's HAL driver for the chip ("HAL") may settle it.
//!
//! Power and clock: ADON switches the ADC on, which takes tSTAB, 20 µs
//! (section 14.3.3). A conversion started within it waits for its end, and is a
//! finding. The ADC's clock is PCLK divided by 2, 4, 6 or 8, as RCC_CR's
//! ADC_DIV has it, and one outside the 0.8 to 16 MHz of DS table 5-25, or 8 MHz
//! with VCC below 2.3 V, is a finding.
//!
//! Conversions (sections 14.3.5 to 14.3.11): a start converts the channel of
//! SQ1 in ADC_SQR3, or with SCAN those of SQ1 to the one that L gives. Each is
//! sampled for the 3.5 to 239.5 cycles that its field in ADC_SMPRx selects, and
//! converted in 12.5 more. CONT repeats that until it or ADON is cleared.
//! DISCEN has each start convert the next DISCNUM + 1 channels of the
//! sequence. STRT rises as a conversion starts. Everything happens at the first
//! edge of HCLK at or after its time.
// TODO: measure on hardware how long after a start the sampling begins (the
// model: at once).
//!
//! EOC rises after the last conversion of a sequence, and with DISCEN after
//! that of each part. A result goes to ADC_DR whether the last one was read or
//! not, and OVER rises if it was not. Reading ADC_DR clears EOC and OVER.
// Section 14.7 does not say whether an unread result is lost, nor section
// 14.11.1 what clears OVER, whose type is "RC". AN1034E section 3.1 has scans
// lose results without the DMA, and the HAL reads ADC_DR "to clear the OVR
// Flag" and has no other way.
// TODO: measure both on hardware.
//!
//! Starts: SWSTART, with EXTTRIG set and EXTSEL at 111 as the HAL has them, or
//! with EXTTRIG a rising edge of TRGO of TIM3 or TIM15, as EXTSEL selects.
//!
//! The result is the nearest code to 4095 × V / VCC, between 0 and 4095, and
//! four bits higher in ADC_DR with ALIGN (section 14.6). V is the voltage of
//! the pin's net as the sampling ends, whatever the mode of its GPIO. A
//! floating pin, or one at a voltage that nobody knows, is a finding, and
//! leaves ADC_DR without a defined value.
//!
//! VREFBUFFERE puts VREFBUF in VCC's place, 2.14 V or 2.66 V as VREFBUFF_SEL
//! selects.
// Section 14.11.3 has 1.5 V, 2.048 V and 2.5 V for VREFBUFF_SEL. DS tables 5-25
// and 5-33 have 2.14 V and 2.66 V, and so have the HAL, for 01 and 10, and its
// examples, which work out their results with them.
//!
//! The comparators can compare with VREFINT and VREFBUF. The signals
//! `<name>_VREFEN`, `<name>_VREFBUF`, `<name>_VREFBUF_SEL0` and
//! `<name>_VREFBUF_SEL1` have the bits TSVREFE, VREFBUFFERE and VREFBUFF_SEL
//! for them.
//!
//! Channels 16 to 18 are the temperature sensor, VREFINT and a third of VCC.
//! TSVREFE switches the first two on. Channels 21 and 22 are the outputs of the
//! operational amplifiers (see [`crate::opa`]). The PY32F07x also has those of
//! the DAC (see [`crate::dac`]), as channels 19 and 20, and OPA3's as channel
//! 23. A sample of one of them all shorter than tsamp_int, 20 µs or 15 µs on
//! the PY32F07x, is a finding, and so is a conversion within the longest that
//! the sensor, VREFINT or VREFBUF takes to start. The test gives the
//! temperature, as [`Config::temperature`](crate::Config::temperature).
//! Production measures the sensor and VREFINT: see [`calibration`].
//!
//! DMA (section 14.8): with the bit DMA, each result requests a read of ADC_DR
//! on the signal `<name>_DMA`.
//!
//! The analog watchdog sets AWD for a result below LT or above HT, of all
//! channels or with AWDSGL of AWDCH.
//!
//! CAL calibrates, with ADON clear (section 14.3.2). The model's ADC has no
//! offset, so a calibration changes nothing but its flags. As a start does, it
//! clears CALBYP, which has no other effect here. The model does not check that
//! firmware calibrates.
//!
//! ADSTP in ADC_CR1 stops the conversions and starts the sequence over, and so
//! does clearing ADON.
// TODO: measure on hardware whether ADSTP clears ADON, as figure 14-2 has it
// for an ADEN that this ADC lacks (the model: no).
//!
//! What AN1034E section 3 warns of is a finding: SWSTART with EOC set, a
//! calibration at a system clock of 8 MHz with the ADC's divided by 2, a timer
//! as the trigger with the ADC's clock divided by 8, and another sampling time
//! for channel 16 than for channel 0.
//!
//! RCC may stop the ADC's clock. In a conversion or a calibration, that is a
//! finding, and the ADC stands still until the clock is back.
//!
//! The PY32F040-E's ([`f040_e_add`]) is that but for this, by the PY32F040-E
//! Reference Manual V0.2 chapter 15 and the PY32F040-E Datasheet V1.2 table
//! 5-25:
//!
//! - The temperature sensor is channel 23, and channel 16 is reserved (section
//!   15.3.5).
//! - VREFBUF is 1.5 V, 2.048 V or 2.5 V by VREFBUFF_SEL (section 15.11.3).
//! - tSTAB is 1 µs (section 15.3.3), and the ADC works from a VCC of 1.8 V.
//! - EXTTRIG and an event start a conversion, and nothing says that setting
//!   ADON does (section 15.3.8), so a write that leaves ADC_CR2 as it is does
//!   nothing.
//! - AN1034E is not about it, so nothing that only that rules out is a finding
//!   or a fault. Its injected conversions are not modelled either.
//!
//! The PY32F071-E's and PY32F072-E's is that, with the outputs of the DAC as
//! channels 19 and 20, and OPA3's as channel 16. By the PY32F07X-E Reference
//! Manual V0.2 section 16.3.5, SMP16 and SMP0 have to be the same for that, and
//! a conversion with others is a finding.
//!
//! Not modelled, and a fault:
//!
//! - injected conversions, as AN1034E section 3.1 says that they "cannot be
//!   used". The bits that only wait for one, JEOCIE and JAWDEN, do nothing.
//! - a channel of a timer as the trigger (TIMx_CCy), and EXTI's line 11
//! - results of 10, 8 or 6 bits. No document says where ADC_DR has them.
//! - CALSET, whose factor has no register in the manual
//!
//! What the documents rule out or leave open is a fault too:
//!
//! - setting ADON or SWSTART in a calibration, and calibrating with ADON set
//! - a start with ADON clear, during a conversion, or with VCC below the 2.0 V
//!   of DS table 5-25
//! - a write with ADON set that leaves ADC_CR2 as it is. Section 14.3.8 has
//!   setting ADON start a conversion, and does not say when.
//! - DISCEN with CONT, or with a longer sequence but without SCAN
//! - a change of the settings during a conversion, but for the interrupt
//!   enables, CONT, DMA, EXTTRIG and TSVREFE
//! - a conversion while the pin of any channel is above VCC + 0.3 V, even of
//!   one that is not in use (AN1034E section 3.2)
//! - the temperature sensor outside the -40 °C to 110 °C of the junction
// TODO: measure on hardware what a timer's "CH1 event" is, and which edge or
// event of EXTI's line 11 starts a conversion. And what a channel of a sequence
// is as a part of it ends with DISCEN and the settings change (the model:
// the first).

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{DriverId, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::timer::trigger_output_of;
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, Voltages,
};

use super::{
    AdcClock, BY, CONVERTING, INTERNAL, JUNCTION, SAMPLING, Sensor, code, drive, hasty,
    millivolts_in_bcd, refused, undefined,
};
use crate::limits;
use crate::opa::output_of;
use crate::rcc::ADC_DIVIDER;

pub mod reg {
    pub const SR: u32 = 0x00;
    pub const CR1: u32 = 0x04;
    pub const CR2: u32 = 0x08;
    /// ADC_SMPR1, for channels 20 to 23. ADC_SMPR2 has channels 10 to 19 and
    /// ADC_SMPR3 channels 0 to 9.
    pub const SMPR: [u32; 3] = [0x0C, 0x10, 0x14];
    pub const HTR: u32 = 0x28;
    pub const LTR: u32 = 0x2C;
    /// ADC_SQR1, with L and the last four conversions of the sequence.
    pub const SQR: [u32; 3] = [0x30, 0x34, 0x38];
    pub const DR: u32 = 0x50;
    pub const CCSR: u32 = 0x54;
    /// The injected group's: ADC_JOFR1 to ADC_JOFR4, and ADC_JSQR and ADC_JDR1
    /// to ADC_JDR4.
    pub const INJECTED: [std::ops::RangeInclusive<u32>; 2] = [0x18..=0x24, 0x3C..=0x4C];
}

// ADC_SR, section 14.11.1.
pub const AWD: u32 = 1 << 0;
pub const EOC: u32 = 1 << 1;
pub const STRT: u32 = 1 << 4;
pub const OVER: u32 = 1 << 5;

// ADC_CR1, section 14.11.2.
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
pub const RESSEL: u32 = 0b11 << 24;
pub const ADSTP: u32 = 1 << 27;
pub const OVRIE: u32 = 1 << 29;
const INTERRUPTS: u32 = EOCIE | AWDIE | JEOCIE | OVRIE;
const CR1_BITS: u32 =
    INTERRUPTS | AWDCH | SCAN | AWDSGL | DISCEN | DISCNUM | JAWDEN | AWDEN | RESSEL;

// ADC_CR2, section 14.11.3.
pub const ADON: u32 = 1 << 0;
pub const CONT: u32 = 1 << 1;
pub const CAL: u32 = 1 << 2;
pub const RSTCAL: u32 = 1 << 3;
pub const DMA: u32 = 1 << 8;
pub const ALIGN: u32 = 1 << 11;
pub const JEXTSEL: u32 = 0b111 << 12;
pub const JEXTTRIG: u32 = 1 << 15;
pub const EXTSEL: u32 = 0b111 << 17;
pub const EXTSEL_TIM3_TRGO: u32 = 0b100 << 17;
pub const EXTSEL_TIM15_TRGO: u32 = 0b101 << 17;
pub const EXTSEL_EXTI11: u32 = 0b110 << 17;
pub const EXTSEL_SWSTART: u32 = 0b111 << 17;
pub const EXTTRIG: u32 = 1 << 20;
pub const JSWSTART: u32 = 1 << 21;
pub const SWSTART: u32 = 1 << 22;
pub const TSVREFE: u32 = 1 << 23;
/// `VREFBUFFERE`.
pub const VREFBUF_EN: u32 = 1 << 25;
/// `VREFBUFF_SEL`.
pub const VREFBUF_SEL: u32 = 0b11 << 26;
const CR2_BITS: u32 =
    ADON | CONT | DMA | ALIGN | EXTSEL | EXTTRIG | TSVREFE | VREFBUF_EN | VREFBUF_SEL;
/// Those that may change during a conversion.
const CR2_LIVE: u32 = ADON | CONT | DMA | EXTTRIG | TSVREFE;

/// What the comparators see of ADC_CR2: the signals `<name>_...`, and their
/// bits.
const REFERENCES: [(&str, u32); 4] = [
    ("VREFBUF", VREFBUF_EN),
    ("VREFBUF_SEL0", 1 << 26),
    ("VREFBUF_SEL1", 1 << 27),
    ("VREFEN", TSVREFE),
];

/// L in ADC_SQR1, section 14.11.10.
pub const L: u32 = 0xF << 20;

// ADC_CCSR, section 14.11.16.
pub const CALSEL: u32 = 1 << 11;
pub const CALSMP: u32 = 0b11 << 12;
pub const CALBYP: u32 = 1 << 14;
pub const CALSET: u32 = 1 << 15;
pub const OFFSUC: u32 = 1 << 29;
pub const CAPSUC: u32 = 1 << 30;
pub const CALON: u32 = 1 << 31;

/// The pins of channels 0 to 15. DS table 3-1.
const PINS: [(char, usize); 16] = [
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

// The channels inside the chip, section 14.3.5.
const TEMPERATURE: usize = 16;
/// The PY32F040-E's.
const E_TEMPERATURE: usize = 23;
const VREFINT: usize = 17;
const SUPPLY: usize = 18;
/// Those of the outputs of the DAC and of the operational amplifiers. The
/// PY32F040 has only [`F040_OUTPUTS`].
const OUTPUTS: [(usize, &str, usize); 5] =
    [(19, "DAC", 0), (20, "DAC", 1), (21, "OPA", 0), (22, "OPA", 1), (23, "OPA", 2)];
const F040_OUTPUTS: [usize; 2] = [21, 22];
/// The same on the PY32F071-E and the PY32F072-E: PY32F07X-E Reference Manual
/// V0.2 section 16.3.5.
const E_OUTPUTS: [(usize, &str, usize); 5] =
    [OUTPUTS[0], OUTPUTS[1], OUTPUTS[2], OUTPUTS[3], (E_AMPLIFIER, "OPA", 2)];
const E_AMPLIFIER: usize = 16;

/// What the ADCs of the chips differ in.
#[derive(Debug)]
struct Traits {
    /// The channel of the temperature sensor.
    temperature: usize,
    /// The channels of the outputs, on a chip with a DAC and OPA3.
    outputs: [(usize, &'static str, usize); 5],
    /// The parameters with the voltages of VREFBUF, by VREFBUFF_SEL.
    vrefbuf: [Option<&'static str>; 3],
    /// tSTAB, and what a start within it is reported as.
    start_up: (Time, &'static str),
    /// The least VCC of the ADC, in volts, and what a conversion below it is.
    least_vcc: (f64, &'static str),
    /// AN1034E is about the chip.
    has_an1034: bool,
    /// Setting ADON again may start a conversion.
    adon_may_start: bool,
    /// What injected conversions are refused with.
    injected: &'static str,
}

const F040: Traits = Traits {
    temperature: TEMPERATURE,
    outputs: OUTPUTS,
    vrefbuf: [None, Some("VREFBUF21"), Some("VREFBUF26")],
    // Section 14.3.3: "not less than 20 us".
    start_up: (Time::from_us(20), "the ADC, within tSTAB (20 us) of ADON"),
    // DS table 5-25. RM section 14.2 has it work from 1.7 V.
    least_vcc: (2.0, "an ADC conversion with VCC below 2.0 V"),
    has_an1034: true,
    adon_may_start: true,
    injected: "the ADC's injected conversions, which AN1034E section 3.1 says cannot be used",
};

// TODO: check on hardware whether the errata of AN1034E are fixed.
const F040_E: Traits = Traits {
    temperature: E_TEMPERATURE,
    outputs: E_OUTPUTS,
    vrefbuf: [Some("VREFBUF15"), Some("VREFBUF20"), Some("VREFBUF25")],
    start_up: (Time::from_us(1), "the ADC, within tSTAB (1 us) of ADON"),
    least_vcc: (1.8, "an ADC conversion with VCC below 1.8 V"),
    has_an1034: false,
    adon_may_start: false,
    injected: "the ADC's injected conversions",
};

/// Half cycles of the ADC's clock that a calibration takes. DS table 5-25 gives
/// 70 to 119 cycles: at most.
// TODO: measure on hardware how that depends on CALSMP and CALSEL.
const CALIBRATION: u64 = 238;

/// The factory's words with measurements of a typical chip: VREFINT, TS_CAL1
/// and TS_CAL2. See [`calibration`].
pub const FACTORY: [(u32, u32); 3] = [(VREFINT_CAL, 0x1200_EDFF), (TS_CAL1, 943), (TS_CAL2, 1114)];
const VREFINT_CAL: u32 = 0x1FFF_3020;
const TS_CAL1: u32 = 0x1FFF_3228;
const TS_CAL2: u32 = 0x1FFF_3230;

/// What production measures of a chip with the parameters `voltages`, as the
/// words of [`FACTORY`] have it.
///
/// The upper half of the first has VREFINT in millivolts as four BCD digits,
/// and the lower half its complement (AN1034E section 3.3 and appendix 2).
/// TS_CAL1 and TS_CAL2 are the ADC's results for the temperature sensor at 30
/// °C and 85 °C (RM section 4.4.2). Puya's examples have them measured with VCC
/// at 3.3 V.
// TODO: check on hardware whether TS_CAL2 of the x7 parts is at 105 °C, which
// Puya's examples allow for.
pub fn calibration(_: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    calibration_with(85.0, voltages)
}

/// The same of a PY32F040-E, whose TS_CAL2 is measured at 105 °C: PY32F040-E
/// Reference Manual V0.2 section 4.4.2.
pub fn f040_e_calibration(_: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    calibration_with(105.0, voltages)
}

fn calibration_with(hot: f64, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    let bcd = millivolts_in_bcd(voltages, "VREFINT");
    vec![
        (VREFINT_CAL, bcd << 16 | (!bcd & 0xFFFF)),
        (TS_CAL1, result(30.0)),
        (TS_CAL2, result(hot)),
    ]
}

/// The registers of the ADC, with the reset values of section 14.11.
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
        register("SMPR3", reg::SMPR[2], 0),
        register("JOFR1", 0x18, 0),
        register("JOFR2", 0x1C, 0),
        register("JOFR3", 0x20, 0),
        register("JOFR4", 0x24, 0),
        register("HTR", reg::HTR, 0xFFF),
        register("LTR", reg::LTR, 0),
        register("SQR1", reg::SQR[0], 0),
        register("SQR2", reg::SQR[1], 0),
        register("SQR3", reg::SQR[2], 0),
        register("JSQR", 0x3C, 0),
        register("JDR1", 0x40, 0),
        register("JDR2", 0x44, 0),
        register("JDR3", 0x48, 0),
        register("JDR4", 0x4C, 0),
        register("DR", reg::DR, 0),
        register("CCSR", reg::CCSR, 0),
    ]
};

/// Add the ADC, with its DMA request `<name>_DMA` and its signals for the
/// comparators.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F040, description, chip, cx);
}

/// Add the PY32F040-E's ADC, with the same signals.
pub fn f040_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&F040_E, description, chip, cx);
}

fn add_with(
    traits: &'static Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the ADC has one interrupt") };
    let request = cx.signal(&format!("{name}_DMA"));
    let volts = |symbol, cx: &Context| {
        cx.voltages.get(symbol).expect("the chip has the reference").as_volts()
    };
    let wiring = Wiring {
        request: cx.sim.driver_add(request, INTERNAL),
        references: REFERENCES.map(|(signal, _)| {
            let net = cx.signal(&format!("{name}_{signal}"));
            cx.sim.driver_add(net, INTERNAL)
        }),
        // The PY32F07x has all: PY32F07X Reference Manual V0.2 section 16.3.5.
        outputs: traits
            .outputs
            .iter()
            .filter(|(channel, ..)| {
                chip.peripheral("DAC").is_some() || F040_OUTPUTS.contains(channel)
            })
            .map(|&(channel, name, which)| (channel, cx.signal(&output_of(name, which))))
            .collect(),
        divider: ADC_DIVIDER.map(|signal| cx.signal(signal)),
        triggers: ["TIM3", "TIM15"].map(|timer| cx.signal(&trigger_output_of(timer))),
        rails: cx.sim.rails(cx.sim.component()),
        vrefint: volts("VREFINT", cx),
        vrefbuf: traits.vrefbuf.map(|symbol| symbol.map(|symbol| volts(symbol, cx))),
        sensor: Sensor::new(&cx.voltages),
        internal_sampling: limits::least(chip, "tsamp_int"),
        vrefint_start: limits::longest(chip, "tstart_VREFINT"),
        sensor_start: limits::longest(chip, "tSTART(TS)"),
        vrefbuf_start: limits::longest(chip, "tstart_VREFBUF"),
        temperature: cx.temperature.clone(),
    };
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Arc::new(wiring),
        sr: 0,
        cr1: 0,
        cr2: 0,
        smpr: [0; 3],
        htr: 0xFFF,
        ltr: 0,
        sqr: [0; 3],
        dr: Some(0),
        unread: false,
        ccsr: 0,
        calibrating: None,
        ready_at: Time::ZERO,
        internal_since: Time::ZERO,
        vrefbuf_since: Time::ZERO,
        converting: false,
        runs: 0,
        position: 0,
        started_at: 0,
        busy: false,
        requesting: false,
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
    /// The DMA request.
    request: DriverId,
    /// The bits [`REFERENCES`].
    references: [DriverId; 4],
    /// RCC_CR's ADC_DIV.
    divider: [NetId; 2],
    /// The channels of [`Traits::outputs`] that the chip has.
    outputs: Vec<(usize, NetId)>,
    /// TRGO of TIM3 and of TIM15.
    triggers: [NetId; 2],
    rails: Option<Rails>,
    /// This chip's references, in volts: VREFINT, and VREFBUF by VREFBUFF_SEL
    /// if the chip has that.
    vrefint: f64,
    vrefbuf: [Option<f64>; 3],
    sensor: Sensor,
    /// tsamp_int, the least sampling time of a channel inside the chip.
    internal_sampling: Time,
    /// The longest start-up times, which a conversion has to wait for.
    vrefint_start: Time,
    sensor_start: Time,
    vrefbuf_start: Time,
    /// The temperature of the die, in °C, if the test gives it.
    temperature: Option<Measured<f64>>,
}

/// Calibrate and convert as ADC_CR2 asks.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        if let Some(end) = cx.regs(|regs| regs.calibrating) {
            cx.until(end).await;
            cx.access(Regs::calibrated);
        } else if cx.regs(|regs| regs.converting) {
            // One that is stopped has nothing left to do.
            _ = Run::new(&cx).convert().await;
        } else if let Some(net) = cx.regs(|regs| regs.trigger()) {
            let mut trigger = Trigger::new(net, &cx);
            first([cx.written(), cx.changed(net)]).await;
            // A write may have selected another trigger.
            if trigger.rose(&cx) && cx.regs(|regs| regs.trigger()) == Some(net) {
                cx.access(|regs, bus| {
                    let started = regs.noting(bus.cycle, |regs| regs.start_by_trigger(bus));
                    regs.outputs_drive(bus);
                    started
                })
                .unwrap_or_else(|fault| cx.fault(fault));
            }
        } else {
            cx.written().await;
        }
    }
}

/// The signal of a trigger, of which rising edges count.
struct Trigger {
    net: NetId,
    level: Level,
}

impl Trigger {
    fn new(net: NetId, cx: &Cx<Regs>) -> Self {
        Trigger { net, level: cx.level(net) }
    }

    /// Whether it has risen since the last call.
    fn rose(&mut self, cx: &Cx<Regs>) -> bool {
        let before = std::mem::replace(&mut self.level, cx.level(self.net));
        self.level == Level::High && before != Level::High
    }
}

/// The conversions were stopped.
struct Stopped;

/// The conversions from one start on.
struct Run<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::runs`] when they began.
    runs: u64,
    clock: AdcClock,
}

impl<'a> Run<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        cx.access(|regs, bus| Run { cx, runs: regs.runs, clock: regs.clock(bus) })
    }

    /// Wait until `cycle`. A trigger that comes until then is a fault.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        let mut trigger = self.cx.regs(|regs| regs.trigger()).map(|net| Trigger::new(net, self.cx));
        loop {
            if !self.cx.regs(|regs| regs.converting && regs.runs == self.runs) {
                return Err(Stopped);
            }
            if self.cx.now() >= cycle {
                return Ok(());
            }
            let changes = trigger.iter().map(|trigger| self.cx.changed(trigger.net));
            first([self.cx.until(cycle), self.cx.written()].into_iter().chain(changes)).await;
            // EXTTRIG may have been cleared.
            let enabled = self.cx.regs(|regs| regs.trigger().is_some());
            if trigger.as_mut().is_some_and(|trigger| trigger.rose(self.cx)) && enabled {
                self.cx.fault(PeripheralFault::Undefined {
                    what: "a trigger of the ADC during a conversion",
                });
            }
        }
    }

    /// Convert until the sequence, or a part of it, is done.
    async fn convert(&self) -> Result<(), Stopped> {
        // The conversions are timed from here, so that no rounding adds up.
        let from = self.cx.regs(|regs| regs.started_at);
        let mut halves = 0;
        loop {
            let (channel, sampling) = self.cx.regs(Regs::begin);
            halves += sampling;
            self.until(from + self.clock.cycles(halves)).await?;
            let code = self.access(|regs, bus| regs.sample(channel, sampling, bus));
            halves += CONVERTING[0];
            self.until(from + self.clock.cycles(halves)).await?;
            let ended = self.access(|regs, bus| Ok(regs.done(channel, code.flatten(), bus)));
            if ended != Some(false) {
                return Ok(());
            }
        }
    }

    /// Do something to the registers, unless the clock changed since the start,
    /// and raise what fault there is.
    fn access<T>(
        &self,
        act: impl FnOnce(&mut Regs, &mut BusCx) -> Result<T, PeripheralFault>,
    ) -> Option<T> {
        let result = self.cx.access(|regs, bus| {
            if regs.clock(bus) != self.clock {
                return undefined("a change of ADC_DIV in RCC_CR during an ADC conversion");
            }
            let cycle = bus.cycle;
            let result = regs.noting(cycle, |regs| act(regs, bus));
            regs.outputs_drive(bus);
            result
        });
        result.map_err(|fault| self.cx.fault(fault)).ok()
    }
}

/// The registers.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Arc<Wiring>,
    sr: u32,
    /// ADC_CR1 but for ADSTP, and ADC_CR2 but for CAL and SWSTART.
    cr1: u32,
    cr2: u32,
    smpr: [u32; 3],
    htr: u32,
    ltr: u32,
    sqr: [u32; 3],
    /// ADC_DR, if it holds a defined value.
    dr: Option<u16>,
    /// ADC_DR has a result that was not read.
    unread: bool,
    ccsr: u32,
    /// When a calibration under way ends.
    calibrating: Option<u64>,
    /// When tSTAB has passed, with ADON set.
    ready_at: Time,
    /// When TSVREFE and VREFBUFFERE were set, while they are.
    internal_since: Time,
    vrefbuf_since: Time,
    /// Conversions are under way.
    converting: bool,
    /// Counts the starts, so that a run of conversions can tell its own.
    runs: u64,
    /// The place in the sequence of the channel to convert next.
    position: usize,
    /// The cycle at which the last start began to convert.
    started_at: u64,
    /// RCC knows that the ADC is at work.
    busy: bool,
    /// The DMA request, and the level that it was last driven to.
    requesting: bool,
    requested: Option<bool>,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    interrupted_before: bool,
    changed_at: u64,
}

/// The field `index` of `registers`, which have `per` fields of `bits` bits
/// each, the first of them in the last register.
fn field(registers: &[u32; 3], index: usize, per: usize, bits: usize) -> u32 {
    registers[2 - index / per] >> (index % per * bits) & ((1 << bits) - 1)
}

impl Regs {
    /// The ADC's clock: PCLK divided by 2, 4, 6 or 8. RM section 8.4.1.
    fn clock(&self, cx: &BusCx) -> AdcClock {
        let divider = 2 * (1 + self.divider(cx));
        AdcClock { cycles: cx.shared::<Shared>().clocks.apb_divider() * divider, per: 2 }
    }

    /// RCC_CR's ADC_DIV.
    fn divider(&self, cx: &BusCx) -> u64 {
        let [low, high] =
            self.wiring.divider.map(|net| u64::from(cx.nets.level(net) == Level::High));
        high << 1 | low
    }

    /// The frequency of the ADC's clock, in Hz.
    fn hz(&self, cx: &BusCx) -> u64 {
        self.clock(cx).hz(cx.shared::<Shared>().clocks.hclk())
    }

    /// VCC, which a source holds.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        volts.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for VCC" })
    }

    /// The voltage of the full scale, with VCC at `vcc`: VREFBUF if it is on.
    fn full_scale(&self, vcc: f64, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.cr2 & VREFBUF_EN == 0 {
            return Ok(vcc);
        }
        let volts = self.wiring.vrefbuf[((self.cr2 & VREFBUF_SEL) >> 26) as usize];
        let volts = volts.expect("a write of ADC_CR2 refuses others");
        if volts >= vcc {
            return undefined("an ADC conversion on VREFBUF with VCC no higher than it");
        }
        if cx.time() < self.vrefbuf_since + self.wiring.vrefbuf_start {
            hasty("an ADC conversion within tstart_VREFBUF of VREFBUF's start", cx);
        }
        Ok(volts)
    }

    /// Drive the signals of [`REFERENCES`], as ADC_CR2 has the bits.
    fn tell_comparators(&self, cx: &mut BusCx) {
        for (driver, (_, bit)) in self.wiring.references.into_iter().zip(REFERENCES) {
            cx.drive(driver, drive(self.cr2 & bit != 0));
        }
    }

    /// Tell RCC whether the ADC is at work, which keeps PCLK as it is, and
    /// what stopping its clock does.
    fn tell_rcc(&mut self, cx: &mut BusCx) {
        let busy = self.converting || self.calibrating.is_some();
        if busy == self.busy {
            return;
        }
        self.busy = busy;
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.pclk_hold(busy);
        let hold = if !busy {
            Hold::Idle
        } else if shared.clocks.apb_divider() > 1 {
            Hold::Unstoppable("stopping the clock of a busy ADC with an APB prescaler above 1")
        } else {
            Hold::Working("an ADC")
        };
        shared.gates.hold_set(self.gate, hold);
    }

    // ---- conversions ----

    /// How many channels the sequence has.
    fn length(&self) -> usize {
        if self.cr1 & SCAN == 0 { 1 } else { self.listed() }
    }

    /// The number of conversions that L gives.
    fn listed(&self) -> usize {
        ((self.sqr[0] & L) >> 20) as usize + 1
    }

    /// The signal that starts a conversion, if one does.
    fn trigger(&self) -> Option<NetId> {
        if self.cr2 & (ADON | EXTTRIG) != ADON | EXTTRIG {
            return None;
        }
        let [tim3, tim15] = self.wiring.triggers;
        match self.cr2 & EXTSEL {
            EXTSEL_TIM3_TRGO => Some(tim3),
            EXTSEL_TIM15_TRGO => Some(tim15),
            _ => None,
        }
    }

    fn start_by_trigger(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.traits.has_an1034 && self.divider(cx) == 0b11 {
            let by = "a timer as the ADC's trigger with ADC_DIV in RCC_CR at 8";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.start(cx)
    }

    /// Start converting the sequence, or the next part of it.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.settings_check()?;
        let (hz, vcc) = (self.hz(cx), self.vcc(cx)?);
        let (least, below) = self.traits.least_vcc;
        if vcc < least {
            return undefined(below);
        }
        let most = if vcc < 2.3 { 8_000_000 } else { 16_000_000 };
        if !(800_000..=most).contains(&hz) {
            let (kind, time) = (FindingKind::ClockFrequency, cx.time());
            let by = "the ADC, whose clock is outside its range";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        if cx.time() < self.ready_at {
            cx.report(Finding::busy(cx.time(), self.traits.start_up.1));
        }
        self.ccsr &= !CALBYP;
        self.converting = true;
        self.runs += 1;
        self.started_at = cx.cycle.max(cx.clock.edge_at_or_after(self.ready_at));
        Ok(())
    }

    /// Refuse a start with settings that no document gives a meaning.
    fn settings_check(&self) -> Result<(), PeripheralFault> {
        if self.cr1 & RESSEL != 0 {
            return refused("ADC results of 10, 8 or 6 bits (RESSEL in ADC_CR1)");
        }
        if self.cr1 & DISCEN != 0 {
            if self.cr2 & CONT != 0 {
                return undefined("DISCEN in ADC_CR1 together with CONT in ADC_CR2");
            }
            if self.cr1 & SCAN == 0 && self.listed() > 1 {
                return undefined("DISCEN with a sequence of channels but without SCAN in ADC_CR1");
            }
        }
        (0..self.length()).try_for_each(|position| self.channel_check(self.listed_at(position)))
    }

    /// The output of the DAC or of an operational amplifier that `channel` is
    /// on.
    fn output(&self, channel: usize) -> Option<NetId> {
        let mut outputs = self.wiring.outputs.iter();
        outputs.find(|&&(output, _)| output == channel).map(|&(_, net)| net)
    }

    /// Refuse a channel that the chip does not have, or that has no model.
    fn channel_check(&self, channel: usize) -> Result<(), PeripheralFault> {
        match channel {
            0..=15 | VREFINT | SUPPLY => Ok(()),
            _ if channel == self.traits.temperature => Ok(()),
            _ if self.output(channel).is_some() => Ok(()),
            _ => refused("a reserved channel of the ADC"),
        }
    }

    /// The channel at `position` of the sequence, from 0 on.
    fn listed_at(&self, position: usize) -> usize {
        field(&self.sqr, position, 6, 5) as usize
    }

    /// The half cycles of the ADC's clock that `channel` is sampled for.
    fn sampling(&self, channel: usize) -> u64 {
        SAMPLING[field(&self.smpr, channel, 10, 3) as usize]
    }

    /// Begin the next conversion: its channel, and how long it samples for.
    fn begin(&mut self) -> (usize, u64) {
        self.sr |= STRT;
        let channel = self.listed_at(self.position);
        (channel, self.sampling(channel))
    }

    /// Refuse a conversion while the pin of any channel is above VCC + 0.3 V.
    fn pins_check(&self, vcc: f64, cx: &BusCx) -> Result<(), PeripheralFault> {
        let volts = |channel| {
            let rails = self.wiring.rails?;
            cx.nets.voltage(self.net(channel, cx), rails.gnd)
        };
        if self.traits.has_an1034
            && (0..PINS.len()).filter_map(volts).any(|volts| volts > vcc + 0.3)
        {
            return undefined("an ADC conversion with an ADC pin at more than VCC + 0.3 V");
        }
        Ok(())
    }

    /// The net of a channel that is on a pin, or on an output inside the chip.
    fn net(&self, channel: usize, cx: &BusCx) -> NetId {
        if let Some(output) = self.output(channel) {
            return output;
        }
        let (port, pin) = PINS[channel];
        cx.shared::<Shared>().inputs[&port].pads[pin].net
    }

    /// The voltage of a channel that has a [net](Regs::net), if it is known.
    fn outside(&self, channel: usize, cx: &mut BusCx) -> Option<f64> {
        let net = self.net(channel, cx);
        let volts = self.wiring.rails.and_then(|rails| cx.nets.voltage(net, rails.gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// VREFINT.
    fn reference(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.cr2 & TSVREFE == 0 {
            return undefined("a conversion of VREFINT with TSVREFE clear");
        }
        if cx.time() < self.internal_since + self.wiring.vrefint_start {
            hasty("an ADC conversion of VREFINT within tstart_VREFINT of TSVREFE", cx);
        }
        Ok(self.wiring.vrefint)
    }

    /// The voltage of the temperature sensor.
    fn sensor(&self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        if self.cr2 & TSVREFE == 0 {
            return undefined("a conversion of the temperature sensor with TSVREFE clear");
        }
        let temperature = self.wiring.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "the ADC's temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !JUNCTION.contains(&celsius) {
            return undefined("the ADC's temperature sensor outside -40 to 110 degrees C");
        }
        if cx.time() < self.internal_since + self.wiring.sensor_start {
            hasty("an ADC conversion of the temperature sensor within tSTART(TS) of TSVREFE", cx);
        }
        if self.traits.has_an1034 {
            // AN1034E section 3.1, which calls channel 16 "OPA3_IN". The chip
            // has no OPA3, and Puya's examples convert the sensor without it.
            self.sampling_compare(cx);
        }
        Ok(self.wiring.sensor.volts(celsius))
    }

    /// Report another sampling time of channel 16 than of channel 0.
    fn sampling_compare(&self, cx: &mut BusCx) {
        if self.sampling(0) != self.sampling(TEMPERATURE) {
            let by = "the ADC's channel 16 with another sampling time than channel 0";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// Sample `channel` as its sampling ends, which took `sampling` half cycles
    /// of the ADC's clock. The code, if the voltage is known.
    fn sample(
        &mut self,
        channel: usize,
        sampling: u64,
        cx: &mut BusCx,
    ) -> Result<Option<u16>, PeripheralFault> {
        let vcc = self.vcc(cx)?;
        self.pins_check(vcc, cx)?;
        // AN1034E section 3.3 asks for 20 µs of a whole conversion of VREFINT,
        // and DS table 5-25 of the sampling.
        let lasting = Time::from_ps(sampling * 500_000_000_000 / self.hz(cx));
        if channel >= TEMPERATURE && lasting < self.wiring.internal_sampling {
            hasty("an ADC sample of an internal channel shorter than tsamp_int", cx);
        }
        if channel == E_AMPLIFIER && self.traits.temperature != channel {
            self.sampling_compare(cx);
        }
        let volts = match channel {
            _ if channel == self.traits.temperature => Some(self.sensor(cx)?),
            VREFINT => Some(self.reference(cx)?),
            SUPPLY => Some(vcc / 3.0),
            _ => self.outside(channel, cx),
        };
        let full = self.full_scale(vcc, cx)?;
        Ok(volts.map(|volts| code(volts, full)))
    }

    /// The conversion of `channel` ends, with `code` if it is known. Whether
    /// the next has to be started.
    fn done(&mut self, channel: usize, code: Option<u16>, cx: &mut BusCx) -> bool {
        self.dr = code.map(|code| if self.cr2 & ALIGN != 0 { code << 4 } else { code });
        if self.unread {
            self.sr |= OVER;
        }
        self.unread = true;
        self.requesting = self.cr2 & DMA != 0;
        if self.watched(channel) {
            match code {
                Some(code) if !(self.ltr..=self.htr).contains(&code.into()) => self.sr |= AWD,
                Some(_) => {}
                None => {
                    let by = "the ADC's watchdog after a conversion of an unknown voltage";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
            }
        }
        self.position += 1;
        let last = self.position == self.length();
        let part = ((self.cr1 & DISCNUM) >> 13) as usize + 1;
        // RM section 14.3.11 has EOC after the last part alone, and so has the
        // HAL. AN1034E section 3.1 has it after each.
        // TODO: measure on hardware.
        let parted = self.cr1 & DISCEN != 0 && self.position.is_multiple_of(part);
        if last {
            self.position = 0;
        }
        if last || parted {
            self.sr |= EOC;
        }
        let ended = parted || last && self.cr2 & CONT == 0;
        self.converting = !ended;
        ended
    }

    /// Whether the analog watchdog watches `channel` (table 14-2).
    fn watched(&self, channel: usize) -> bool {
        let all = self.cr1 & AWDSGL == 0;
        self.cr1 & AWDEN != 0 && (all || self.cr1 & AWDCH == channel as u32)
    }

    /// Stop converting, and start the sequence over.
    fn stop(&mut self) {
        self.converting = false;
        self.position = 0;
    }

    /// The calibration is done.
    fn calibrated(&mut self, cx: &mut BusCx) {
        self.calibrating = None;
        self.ccsr |= if self.ccsr & CALSEL != 0 { CAPSUC | OFFSUC } else { OFFSUC };
        self.tell_rcc(cx);
    }

    // ---- interrupts and DMA ----

    /// Whether a flag requests the interrupt.
    fn interrupts_now(&self) -> bool {
        let enabled = [(EOCIE, EOC), (AWDIE, AWD), (OVRIE, OVER)];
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
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        self.tell_rcc(cx);
        if self.requested != Some(self.requesting) {
            self.requested = Some(self.requesting);
            cx.drive(self.wiring.request, drive(self.requesting));
        }
    }

    // ---- registers ----

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let calibrating = |bit| if self.calibrating.is_some() { bit } else { 0 };
        if let Some(index) = reg::SMPR.iter().position(|&at| at == offset) {
            return Ok(self.smpr[index]);
        }
        if let Some(index) = reg::SQR.iter().position(|&at| at == offset) {
            return Ok(self.sqr[index]);
        }
        Ok(match offset {
            reg::SR => self.sr,
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2 | calibrating(CAL),
            reg::HTR => self.htr,
            reg::LTR => self.ltr,
            reg::DR => {
                self.sr &= !(EOC | OVER);
                (self.unread, self.requesting) = (false, false);
                if self.dr.is_none() {
                    let by = "ADC_DR after a conversion of an unknown voltage";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                u32::from(self.dr.unwrap_or(0))
            }
            reg::CCSR => self.ccsr | calibrating(CALON),
            offset if is_injected(offset) => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn cr1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & (JAUTO | JDISCEN) != 0 {
            return refused(self.traits.injected);
        }
        if value & !(CR1_BITS | ADSTP) != 0 {
            return refused(RESERVED);
        }
        if value & ADSTP != 0 {
            self.stop();
        }
        let value = value & CR1_BITS;
        let changed = self.cr1 ^ value;
        if self.converting && changed & !INTERRUPTS != 0 {
            return undefined(IN_CONVERSION);
        }
        if value & (AWDEN | AWDSGL) == AWDEN | AWDSGL {
            self.channel_check((value & AWDCH) as usize)?;
        }
        if changed & (SCAN | DISCEN | DISCNUM) != 0 {
            self.position = 0;
        }
        self.cr1 = value;
        Ok(())
    }

    fn cr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & (JEXTSEL | JEXTTRIG | JSWSTART) != 0 {
            return refused(self.traits.injected);
        }
        if value & !(CR2_BITS | RSTCAL | CAL | SWSTART) != 0 {
            return refused(RESERVED);
        }
        // Section 14.11.3: RSTCAL is "cleared to 0 by hardware" once "the
        // calibration register has been initialized". Its type there is RES,
        // and Puya's HAL has it commented out. Either way it soon reads as 0.
        // TODO: measure on hardware: what a conversion without a new
        // calibration gives after it, and what it does to ADC_CCSR.
        if value & RSTCAL != 0
            && (self.converting || self.calibrating.is_some() || value & CAL != 0)
        {
            return undefined("RSTCAL in ADC_CR2 during a conversion or a calibration");
        }
        let new = value & CR2_BITS;
        let changed = self.cr2 ^ new;
        if self.traits.adon_may_start && new & ADON != 0 && value == self.cr2 {
            return undefined(
                "a write to ADC_CR2 that changes nothing with ADON set, which may start a \
                 conversion",
            );
        }
        if self.converting && new & ADON != 0 && changed & !CR2_LIVE != 0 {
            return undefined(IN_CONVERSION);
        }
        if new & VREFBUF_EN != 0 && new & VREFBUF_SEL == 0 && self.traits.vrefbuf[0].is_none() {
            return refused("VREFBUF at 1.5 V (VREFBUFF_SEL in ADC_CR2 at 00)");
        }
        if new & VREFBUF_SEL == VREFBUF_SEL {
            return refused("a reserved voltage of VREFBUF (VREFBUFF_SEL in ADC_CR2 at 11)");
        }
        if new & EXTTRIG != 0 {
            match new & EXTSEL {
                EXTSEL_TIM3_TRGO | EXTSEL_TIM15_TRGO | EXTSEL_SWSTART => {}
                EXTSEL_EXTI11 => return refused("EXTI's line 11 as the ADC's trigger (EXTSEL)"),
                _ => return refused("a timer's channel as the ADC's trigger (EXTSEL)"),
            }
        }
        let was_on = self.cr2 & ADON != 0;
        if (value & CAL != 0 || self.calibrating.is_some()) && new & ADON != 0 {
            return undefined("CAL and ADON in ADC_CR2 set at the same time");
        }
        if value & SWSTART != 0 && new & ADON == 0 {
            return undefined("SWSTART in ADC_CR2 with ADON clear");
        }
        if changed & ADON != 0 {
            self.stop();
            self.ready_at = cx.time() + self.traits.start_up.0;
        }
        if changed & new & TSVREFE != 0 {
            self.internal_since = cx.time();
        }
        if changed & (VREFBUF_EN | VREFBUF_SEL) != 0 {
            self.vrefbuf_since = cx.time();
        }
        self.cr2 = new;
        self.tell_comparators(cx);
        // Section 14.8 has the DMA bit enable the requests.
        self.requesting &= new & DMA != 0;
        if value & CAL != 0 && self.calibrating.is_none() {
            self.calibrate(cx);
        }
        // The note under ADON: a start is "not triggered" by a write that
        // changes both.
        if value & SWSTART != 0 && was_on {
            self.start_by_software(cx)?;
        }
        Ok(())
    }

    fn calibrate(&mut self, cx: &mut BusCx) {
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if self.traits.has_an1034 && hclk == 8_000_000 && self.divider(cx) == 0 {
            let by = "calibrating the ADC at 8 MHz with ADC_DIV in RCC_CR at 2";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.ccsr &= !(CAPSUC | OFFSUC | CALBYP);
        self.calibrating = Some(cx.cycle + self.clock(cx).cycles(CALIBRATION));
    }

    fn start_by_software(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr2 & (EXTTRIG | EXTSEL) != EXTTRIG | EXTSEL_SWSTART {
            return undefined("SWSTART without EXTTRIG and EXTSEL at 111 in ADC_CR2");
        }
        if self.converting {
            return undefined("SWSTART in ADC_CR2 during a conversion");
        }
        if self.traits.has_an1034 && self.sr & EOC != 0 {
            let by = "SWSTART in ADC_CR2 with EOC still set";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.start(cx)
    }

    fn write_sequence(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        let bits = if index == 0 { L | 0xF_FFFF } else { 0x3FFF_FFFF };
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        if self.converting {
            return undefined("a write to ADC_SQRx during a conversion");
        }
        self.sqr[index] = value;
        // Section 14.3.5 has a change start the group over.
        self.position = 0;
        Ok(())
    }

    fn ccsr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(CALON | CAPSUC | OFFSUC | CALSET | CALBYP | CALSMP | CALSEL) != 0 {
            return refused(RESERVED);
        }
        if value & CALSET != 0 {
            return refused("CALSET in ADC_CCSR");
        }
        if self.calibrating.is_some() {
            return undefined("a write to ADC_CCSR during a calibration");
        }
        let outcomes = self.ccsr & (CAPSUC | OFFSUC) & !value;
        let bypass = (value | self.ccsr) & CALBYP;
        self.ccsr = value & (CALSMP | CALSEL) | outcomes | bypass;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(index) = reg::SQR.iter().position(|&at| at == offset) {
            return self.write_sequence(index, value);
        }
        let setting = if let Some(index) = reg::SMPR.iter().position(|&at| at == offset) {
            // Channels 20 to 23, 10 to 19 and 0 to 9.
            Some((&mut self.smpr[index], [0xFFF, 0x3FFF_FFFF, 0x3FFF_FFFF][index]))
        } else {
            match offset {
                reg::HTR => Some((&mut self.htr, 0xFFF)),
                reg::LTR => Some((&mut self.ltr, 0xFFF)),
                _ => None,
            }
        };
        if let Some((setting, bits)) = setting {
            if value & !bits != 0 {
                return refused(RESERVED);
            }
            if self.converting && *setting != value {
                return undefined(IN_CONVERSION);
            }
            *setting = value;
            return Ok(());
        }
        match offset {
            // Writing 1 does nothing, as Puya's drivers expect of every bit.
            reg::SR => self.sr &= value | OVER,
            reg::CR1 => self.cr1_write(value)?,
            reg::CR2 => self.cr2_write(value, cx)?,
            // ADC_DR is read-only.
            reg::DR => {}
            reg::CCSR => self.ccsr_write(value)?,
            offset if is_injected(offset) => {
                if value != 0 {
                    return refused(self.traits.injected);
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the ADC with its clock disabled in RCC_APBENR2");
        }
        let offset = addr - self.base;
        // The DMA may read ADC_DR as a half-word.
        if size != Size::Word && !(size == Size::Half && offset == reg::DR) {
            return refused("a byte or half-word access to an ADC register");
        }
        Ok(offset)
    }
}

const RESERVED: &str = "a reserved bit of an ADC register";
const IN_CONVERSION: &str = "a change of the ADC's settings during a conversion";

fn is_injected(offset: u32) -> bool {
    reg::INJECTED.iter().any(|registers| registers.contains(&offset))
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_read(offset, cx));
        self.outputs_drive(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        let result = self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx));
        self.outputs_drive(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return refused("Stop mode during an ADC conversion or calibration");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.stop();
        self.calibrating = None;
        self.requesting = false;
        self.outputs_drive(cx);
        self.clone_from(initial);
        self.tell_comparators(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod f040_e_tests;
