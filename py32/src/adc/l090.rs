//! The PY32L090's ADC: PY32L090 Reference Manual (Chinese) V0.2 ("RM") chapter
//! 12. Chapter 13 of the PY32T090 Reference Manual V0.3, in English, describes
//! the same. The PY32L090 Datasheet V1.4 ("DS") has its limits, in tables 5-33,
//! 5-43 and 5-45.
//!
//! It is the PY32F032's ([`super::f032`]), whose module has the clock, the
//! groups, the triggers, the delays, the DMA and the watchdog, with what
//! follows.
//!
//! # Channels
//!
//! Channels 0 to 23 and 26 are pins. 27 is the temperature sensor, 28 VREFINT,
//! 29 a third of VCC, 30 the DAC's output and 31 that of the operational
//! amplifier. SMPx selects 6.5, 92.5, 247.5 or 640.5 cycles alone: its other
//! values are reserved, 0 after a reset among them.
//!
//! DIFF_EN of ADC_CCR has channels 0, 1 and 17 measured against the next pin,
//! PA1, PA2 and PA12 (section 12.3.2). The result is then half of the full
//! scale for the same voltage on both. The other channels stay as they are.
//!
//! The full scale is VREFP, which is VCC on a package without the pin, or
//! VREFBUF with VREFSEL.
//!
//! # Results
//!
//! - The oversampler (section 12.3.25) adds up 2 to 256 conversions of each
//!   channel of the regular group with ROVSE and of the injected one with
//!   JOVSE, shifts the sum right by OVSS with rounding, and gives its lower 16
//!   bits. ROVSM, TROVS and JAUTO act as sections 12.3.25.3 to 12.3.25.9 have
//!   it.
//! - ADC_OFR1 to ADC_OFR4 take an offset off the results of a channel each, or
//!   add it with OFFSETPOS, and SATEN keeps them between 0 and the full scale
//!   (sections 12.3.22.2 and 12.3.22.4). The oversampler ignores them, as it
//!   does ALIGN.
//! - ADC_GCOMP multiplies every result with GCOMP of ADC_CFGR2 set (section
//!   12.3.22.3).
//! - The watchdog compares the corrected result, or bits 15 to 4 of the
//!   oversampler's, and has no AWDFILT.
//!
//! # Errata
//!
//! Section 3.2 of Puya's application note AN1112 V1.1 rules out an injected
//! start by software in single conversions and with DISCEN, AUTDLY together
//! with DISCEN and injected conversions, and JADSTART with AUTDLY before JEOS
//! is cleared. Each is a finding.
//!
//! # Not modelled, and a fault
//!
//! Beside those of the PY32F032's:
//!
//! - the channels of TIM1, TIM2 and TIM3 as triggers
//! - the ADC's clock faster than PCLK (section 12.3.7)
//! - RES written with ADEN set (section 12.5.4)
//! - TROVS with JOVSE, which section 12.3.25.9 has for JAUTO and the table of
//!   section 12.3.25.10 rules out, and with DISCNUM
//! - a result outside the full scale on the watchdog, which "may be incorrect",
//!   or with OFFSETPOS but no SATEN
//! - a sum above 16 bits with GCOMP

use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription, Voltages};

use super::f032::{
    CALNUM, CCR_BITS, DIFF_EN, GCOMP, HT, JOVSE, LT, OVSR, OVSS, ROVSE, ROVSM, TR_RESET, TROVS,
    Traits, add_with, reg,
};
use super::{Sensor, code};
use crate::vrefbuf;

/// The pins of channels 0 to 26: section 12.3.1.
const PINS: [Option<(char, usize)>; 27] = [
    Some(('A', 0)),
    Some(('A', 1)),
    Some(('A', 2)),
    Some(('A', 3)),
    Some(('B', 7)),
    Some(('B', 8)),
    Some(('C', 12)),
    Some(('C', 13)),
    Some(('C', 14)),
    Some(('C', 15)),
    Some(('D', 0)),
    Some(('D', 1)),
    Some(('D', 2)),
    Some(('D', 3)),
    Some(('D', 4)),
    Some(('D', 7)),
    Some(('D', 8)),
    Some(('A', 11)),
    Some(('A', 12)),
    Some(('A', 13)),
    Some(('A', 14)),
    Some(('C', 10)),
    Some(('C', 11)),
    Some(('D', 9)),
    None,
    None,
    Some(('D', 12)),
];

static L090: Traits = Traits {
    pins: &PINS,
    temperature: 27,
    vrefint: 28,
    supply: 29,
    dac: Some(30),
    amplifiers: &[31],
    // Sections 12.5.4 and 12.5.16.
    triggers: &[(0, "TIM1"), (5, "TIM2"), (8, "TIM3"), (9, "TIM15")],
    compares: &[1, 2, 3, 4, 6, 7],
    lines: &[12, 13],
    // Section 12.5.6.
    sampling: [0, 13, 0, 0, 0, 185, 495, 1281],
    smpr: &[0x3FFF_FFFF, 0x3FFF_FFFF, 0x3FFF_FFFF, 0x3F],
    sqr: [0x3FFF_FFCF, 0x3FFF_FFFF, 0x3FFF_FFFF, 0xFFF],
    place: 0x3F,
    awdch: 0x3F << 26,
    tr: LT | HT,
    ccr: CCR_BITS | DIFF_EN,
    cfgr2: CALNUM | GCOMP | ROVSM | TROVS | OVSS | OVSR | JOVSE | ROVSE,
    vrefbuf: vrefbuf::L090_VOLTAGES,
    // DS table 5-33.
    least_vcc: (1.8, "the ADC with VCC below 1.8 V"),
    fastest: 32_000_000,
    fastest_on_vrefbuf: None,
    may_outrun_pclk: false,
    res_needs_off: true,
    an1112: true,
};

/// The registers, with the reset values of section 12.5.
pub const REGISTERS: &[ModelledRegister] = &{
    const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
        ModelledRegister { name, offset, reset: Some(reset) }
    }
    [
        register("ISR", reg::ISR, 0),
        register("IER", reg::IER, 0),
        register("CR", reg::CR, 0),
        register("CFGR", reg::CFGR, 0),
        register("CFGR2", reg::CFGR2, 0),
        register("SMPR1", reg::SMPR[0], 0),
        register("SMPR2", reg::SMPR[1], 0),
        register("SMPR3", reg::SMPR[2], 0),
        register("SMPR4", reg::SMPR[3], 0),
        register("TR", reg::TR, TR_RESET),
        register("SQR1", reg::SQR[0], 0),
        register("SQR2", reg::SQR[1], 0),
        register("SQR3", reg::SQR[2], 0),
        register("SQR4", reg::SQR[3], 0),
        register("DR", reg::DR, 0),
        register("JSQR", reg::JSQR, 0),
        register("OFR1", reg::OFR[0], 0),
        register("OFR2", reg::OFR[1], 0),
        register("OFR3", reg::OFR[2], 0),
        register("OFR4", reg::OFR[3], 0),
        register("JDR1", reg::JDR[0], 0),
        register("JDR2", reg::JDR[1], 0),
        register("JDR3", reg::JDR[2], 0),
        register("JDR4", reg::JDR[3], 0),
        register("CALFACT", reg::CALFACT, 0),
        register("GCOMP", reg::GCOMP, 0),
        register("CCR", reg::CCR, 0),
    ]
};

/// The factory's words with measurements of a typical chip: TS_CAL1 and
/// TS_CAL2. See [`calibration`].
pub const FACTORY: [(u32, u32); 2] = [(TS_CAL1, 943), (TS_CAL2, 1176)];
const TS_CAL1: u32 = 0x1FFF_1E20;
const TS_CAL2: u32 = 0x1FFF_1E24;

/// What production measures of a chip with the parameters `voltages`, as the
/// words of [`FACTORY`] have it: the ADC's results for the temperature sensor
/// at 30 °C and 105 °C, with 3.3 V as the full scale.
// Section 13.3.26.1 of the PY32T090's manual and Puya's LL driver have TS_CAL2
// at 105 °C, and section 12.3.26 of RM at 85 °C. TODO: check on hardware.
pub fn calibration(_: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let sensor = Sensor::new(voltages);
    let result = |celsius| u32::from(code(sensor.volts(celsius), 3.3));
    vec![(TS_CAL1, result(30.0)), (TS_CAL2, result(105.0))]
}

/// Add the ADC, with the signals of the PY32F032's.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let reference = cx.reference(chip);
    add_with(&L090, reference, description, chip, cx);
}

#[cfg(test)]
mod tests;
