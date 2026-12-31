//! The PY32F040's SYSCFG: PY32F040 Reference Manual V0.2 section 10.1.
//!
//! MEM_MODE and PVD_LOCK do what they do on the PY32F030, and LOCKUP_LOCK and
//! the bits of the noise filters, PA_ENS to PF_ENS and SYSCFG_EIIC, are kept as
//! there: see [`crate::syscfg`]. SYSCFG_CFGR3 and SYSCFG_CFGR4 pick the request
//! that each DMA channel serves (see [`crate::dma`]).
//!
//! PVD_LOCK also has the voltage detector break TIM1, TIM15, TIM16 and TIM17,
//! whose BKE enables it, and SYSCFG_CFGR2 a comparator. The register also
//! connects the comparators to the OCREF clear of TIM1, TIM2 and TIM3. The
//! PY32F07x's COMP3 can do all that the other two can (PY32F07X Reference
//! Manual V0.2 section 11.1).
//!
//! SYSCFG_CFGR1 selects a pin or a comparator for channel 1 of TIM1 and TIM3,
//! channel 4 of TIM2, and ETR of TIM1, TIM2 and, from version C on, TIM3 (see
//! [`crate::timer::f040`]).
//!
//! The PY32F040-E's is that of version C, with fewer bits in SYSCFG_EIIC
//! (PY32F040-E Reference Manual V0.2 section 11.1).
//!
//! The PY32F031's (PY32F031 Reference Manual V0.6 section 10.1) has one
//! register for the DMA's three channels. Its breaks and OCREF clears are in
//! other bits of SYSCFG_CFGR2, and the ADC's analog watchdog can be an ETR.
//! SYSCFG_IOCFG has PA_EHS and PB_EHS, which have eight pads sink more (see
//! [`F031_STRENGTHS`]), and the bits that make a pin one for I2C, which are
//! kept. PA_ANA2EN to PF_ANA2EN connect a pad to the comparators and the LCD
//! controller, on the signals of [`analog2_of`]. The PY32F021's lacks the DMA's
//! requests of the peripherals that the chip does not have (PY32F021 Reference
//! Manual (Chinese) V0.5 section 10.1.3).
//!
//! The PY32F032's (PY32F032 Reference Manual (Chinese) V0.3 section 10.1) has
//! no source of a timer to select, and the voltage detector as the only break
//! in SYSCFG_CFGR2. SYSCFG_IOCFG has EHS for the four pads of
//! [`F032_STRENGTHS`], and PA_ANA2EN is for PA9 and PA10. TEST_DUMMY is kept.
//!
//! Not modelled, and a fault: the ADC as an ETR of the PY32F040, a change of an
//! enabled channel's request, the pull-ups for I2C in SYSCFG_IOCFG, PF_PU_IIC
//! and the PY32F032's PB_PU_EIIC, and GPIO_AHB_SEL, which
//! moves the core's accesses to the ports from its I/O port to the AHB.

use std::iter;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_stm32::apb::Word;
use microsim_stm32::gate::Gate;
use microsim_stm32::strength::{Pads, Strength};
use microsim_stm32::timer::{
    clear_input_of, external_trigger_of, internal_break_of, selected_input_of,
};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, input_signal,
};

use super::{LOCKUP_LOCK, MEM_MODE, Mapping, Output, PVD_LOCK, clock_check, refuse, route};
use crate::dma;
use crate::rcc::css::FAILURE;

pub mod reg {
    pub const CFGR1: u32 = 0x00;
    pub const CFGR2: u32 = 0x04;
    pub const CFGR3: u32 = 0x08;
    pub const CFGR4: u32 = 0x0C;
    /// PA_ENS, PB_ENS, PC_ENS and PF_ENS from here on, and SYSCFG_EIIC.
    pub const ENS: u32 = 0x10;
    pub const EIIC: u32 = 0x20;
    /// The PY32F031's, after PA_ENS, PB_ENS and PF_ENS, and before PA_ANA2EN,
    /// PB_ANA2EN and PF_ANA2EN.
    pub const IOCFG: u32 = 0x1C;
}

// SYSCFG_CFGR1, section 10.1.1.
const GPIO_AHB_SEL: u32 = 1 << 24;

const ETR_SRC_TIM3: u32 = 0b111 << 16;

/// Timers, and the bits of SYSCFG_CFGR2 that connect the voltage detector,
/// COMP1, COMP2 and COMP3 to them.
type Connections = &'static [(&'static str, [u32; 4])];

/// The timers with a break, and the bits that connect the voltage detector,
/// COMP1, COMP2 and COMP3 to it.
// PY32F040 Reference Manual V0.2 section 10.1.2, and for COMP3 PY32F07X
// Reference Manual V0.2 section 11.1.2.
const BREAKS: Connections = &[
    ("TIM1", [PVD_LOCK, 1 << 3, 1 << 4, 1 << 5]),
    ("TIM15", [PVD_LOCK, 1 << 6, 1 << 7, 1 << 8]),
    ("TIM16", [PVD_LOCK, 1 << 9, 1 << 10, 1 << 11]),
    ("TIM17", [PVD_LOCK, 1 << 12, 1 << 13, 1 << 14]),
];

/// The timers with an OCREF clear, and the bits that connect the same to it.
const CLEARS: Connections = &[
    ("TIM1", [0, 1 << 15, 1 << 18, 1 << 21]),
    ("TIM2", [0, 1 << 16, 1 << 19, 1 << 22]),
    ("TIM3", [0, 1 << 17, 1 << 20, 1 << 23]),
];

/// SYSCFG_CFGR3 with DMA1_MAP to DMA4_MAP and SYSCFG_CFGR4 with DMA5_MAP to
/// DMA7_MAP, after reset: sections 10.1.3 and 10.1.4.
const REQUESTS: &[u32] = &[0x3F3F_3F3F, 0x003F_3F3F];

/// The bits of PA_ENS, PB_ENS, PC_ENS, PF_ENS and SYSCFG_EIIC, sections 10.1.5
/// to 10.1.9.
const FILTERS: &[u32] = &[0xFFFF, 0xFFFF, 0xFFFF, 0x3FF, 0x0307_FF03];

/// The same on the PY32F040-E: PY32F040-E Reference Manual V0.2 sections 11.1.5
/// to 11.1.9. The table of SYSCFG_EIIC has eight bits for port B, each for a
/// pin. The register's drawing has eleven, and Puya's header nine.
// TODO: check on hardware.
const E_FILTERS: &[u32] = &[0xFFFF, 0xFFFF, 0xFFFF, 0x3FF, 0x0300_FF03];

/// The registers that have a model. SYSCFG_CFGR1 resets to the boot mode's
/// MEM_MODE.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(REQUESTS[0]) },
    ModelledRegister { name: "CFGR4", offset: reg::CFGR4, reset: Some(REQUESTS[1]) },
    ModelledRegister { name: "PA_ENS", offset: reg::ENS, reset: Some(0) },
    ModelledRegister { name: "PB_ENS", offset: reg::ENS + 0x4, reset: Some(0) },
    ModelledRegister { name: "PC_ENS", offset: reg::ENS + 0x8, reset: Some(0) },
    ModelledRegister { name: "PF_ENS", offset: reg::ENS + 0xC, reset: Some(0) },
    ModelledRegister { name: "EIIC", offset: reg::EIIC, reset: Some(0) },
];

/// PY32F031 Reference Manual V0.6 section 10.1.2.
const F031_BREAKS: Connections = &[
    ("TIM1", [PVD_LOCK, 1 << 3, 1 << 4, 0]),
    ("TIM16", [PVD_LOCK, 1 << 5, 1 << 6, 0]),
    ("TIM17", [PVD_LOCK, 1 << 7, 1 << 8, 0]),
];
const F031_CLEARS: Connections =
    &[("TIM1", [0, 1 << 9, 1 << 11, 0]), ("TIM2", [0, 1 << 10, 1 << 12, 0])];

/// SYSCFG_CFGR3 after reset: PY32F031 Reference Manual V0.6 section 10.1.3.
const F031_REQUESTS: &[u32] = &[0x003F_3F3F];

/// The bits of the registers from PA_ENS to PF_ANA2EN: PY32F031 Reference
/// Manual V0.6 sections 10.1.4 to 10.1.10. Those of SYSCFG_IOCFG are without
/// PF_PU_IIC.
const F031_FILTERS: &[u32] = &[0xFFFF, 0xFFFF, 0xFFF, 0x0F3F_7FFF, 0xFFFF, 0xFFFF, 0xFFF];

/// In SYSCFG_IOCFG, PY32F031 Reference Manual V0.6 section 10.1.7: pull-ups of
/// 4.7 kΩ on PF5 and PF6.
const PF_PU_IIC: u32 = 0b11 << 28;

/// The same on PB7 and PB8: PY32F032 Reference Manual (Chinese) V0.3 section
/// 10.1.7.
const PB_PU_EIIC: u32 = 0b11 << 25;

/// The outputs that PA_EHS and PB_EHS of SYSCFG_IOCFG select, "Used as 80mA LED
/// IO". The signals are in the order of [`F031_EHS`].
///
/// PY32F031 Datasheet V1.1 table 5-25 has their VOL for GPIOx_OSPEEDR at 11, as
/// it has that of the other pads. The model does not tell the speeds apart.
// TODO: measure on hardware whether OSPEEDR limits the current, as it does on
// the PY32F030. Note 2 of the table has the current "set by software".
pub const F031_STRENGTHS: &[Strength] = &[
    ehs("SYSCFG_PA0_EHS", "PA0"),
    ehs("SYSCFG_PA15_EHS", "PA15"),
    ehs("SYSCFG_PB2_EHS", "PB2"),
    ehs("SYSCFG_PB3_EHS", "PB3"),
    ehs("SYSCFG_PB4_EHS", "PB4"),
    ehs("SYSCFG_PB5_EHS", "PB5"),
    ehs("SYSCFG_PB6_EHS", "PB6"),
    ehs("SYSCFG_PB7_EHS", "PB7"),
];

const fn ehs(signal: &'static str, pad: &'static str) -> Strength {
    Strength { signal, pads: Pads::Named(pad), kinds: &["COM_L_EHS"] }
}

/// PA_EHS and PB_EHS by bit of SYSCFG_IOCFG.
const F031_EHS: &[u32] = &[13, 14, 16, 17, 18, 19, 20, 21];

/// The same of the PY32F032, whose pads are the COM_L of PY32F032 Datasheet
/// V0.11 table 5-25: PY32F032 Reference Manual (Chinese) V0.3 section 10.1.7.
pub const F032_STRENGTHS: &[Strength] = &[
    ehs("SYSCFG_PB3_EHS", "PB3"),
    ehs("SYSCFG_PB4_EHS", "PB4"),
    ehs("SYSCFG_PB5_EHS", "PB5"),
    ehs("SYSCFG_PA15_EHS", "PA15"),
];
const F032_EHS: &[u32] = &[13, 14, 15, 24];

/// The place of PA_ANA2EN, which PB_ANA2EN and PF_ANA2EN follow, in the
/// registers from PA_ENS on, and their ports.
const ANALOG2: usize = 4;
const ANALOG2_PORTS: [char; 3] = ['A', 'B', 'F'];

/// The signal that is high while the bit of a pad in PA_ANA2EN to PF_ANA2EN is
/// set.
pub fn analog2_of(port: char, pin: usize) -> String {
    format!("SYSCFG_P{port}{pin}_ANA2EN")
}

/// The registers of the PY32F031 that have a model.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(F031_REQUESTS[0]) },
    ModelledRegister { name: "PA_ENS", offset: reg::ENS, reset: Some(0) },
    ModelledRegister { name: "PB_ENS", offset: reg::ENS + 0x4, reset: Some(0) },
    ModelledRegister { name: "PF_ENS", offset: reg::ENS + 0x8, reset: Some(0) },
    ModelledRegister { name: "IOCFG", offset: reg::IOCFG, reset: Some(0) },
    ModelledRegister { name: "PA_ANA2EN", offset: 0x20, reset: Some(0) },
    ModelledRegister { name: "PB_ANA2EN", offset: 0x24, reset: Some(0) },
    ModelledRegister { name: "PF_ANA2EN", offset: 0x28, reset: Some(0) },
];

/// PY32F032 Reference Manual (Chinese) V0.3 section 10.1.2.
const F032_BREAKS: Connections = &[
    ("TIM1", [PVD_LOCK, 0, 0, 0]),
    ("TIM16", [PVD_LOCK, 0, 0, 0]),
    ("TIM17", [PVD_LOCK, 0, 0, 0]),
];

/// The bits of the registers from PA_ENS to TEST_DUMMY: PY32F032 Reference
/// Manual (Chinese) V0.3 sections 10.1.4 to 10.1.9. PB_ENS and PF_ENS have a
/// bit for each of 16 pins, though the ports have fewer. The two registers
/// without bits do not exist. Those of SYSCFG_IOCFG are without PB_PU_EIIC.
const F032_FILTERS: &[u32] = &[0xFFFF, 0xFFFF, 0xFFFF, 0x4100_E000, 0x600, 0, 0, 0xFF];

/// Their values after reset.
const F032_RESETS: &[u32] = &[0, 0, 0, 0, 0, 0, 0, 2];

/// The registers of the PY32F032 that have a model.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: None },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "CFGR3", offset: reg::CFGR3, reset: Some(F031_REQUESTS[0]) },
    ModelledRegister { name: "PA_ENS", offset: reg::ENS, reset: Some(0) },
    ModelledRegister { name: "PB_ENS", offset: reg::ENS + 0x4, reset: Some(0) },
    ModelledRegister { name: "PF_ENS", offset: reg::ENS + 0x8, reset: Some(0) },
    ModelledRegister { name: "IOCFG", offset: reg::IOCFG, reset: Some(0) },
    ModelledRegister { name: "PA_ANA2EN", offset: 0x20, reset: Some(0) },
    ModelledRegister { name: "TEST_DUMMY", offset: 0x2C, reset: Some(F032_RESETS[7]) },
];

/// Where the chips differ.
#[derive(Clone, Copy)]
struct Traits {
    breaks: Connections,
    clears: Connections,
    /// The fields of SYSCFG_CFGR1 for a capture input, by the timer and its
    /// channel, and for an ETR, by the timer.
    captures: &'static [(u32, &'static str, usize)],
    triggers: &'static [(u32, &'static str)],
    /// The width of a field for an ETR, and the value that selects the ADC.
    trigger_mask: u32,
    adc_trigger: Option<u32>,
    /// The registers for the DMA's requests after reset, from SYSCFG_CFGR3 on.
    requests: &'static [u32],
    /// The request of a number, where the chip may have a DAC and a USB device.
    request: fn(u32, bool, bool) -> Result<Option<u32>, ()>,
    /// The bits of the registers from PA_ENS on that are kept. One without any
    /// does not exist.
    filters: &'static [u32],
    /// Their values after reset, where any is not 0.
    resets: &'static [u32],
    /// The bits of SYSCFG_IOCFG that have a pad sink more, and the signals for
    /// them. A chip without the register has none.
    ehs: (&'static [u32], &'static [Strength]),
    /// The pull-ups of SYSCFG_IOCFG, and what a fault calls them.
    pull_ups: (u32, &'static str),
}

const F040: Traits = Traits {
    breaks: BREAKS,
    clears: CLEARS,
    captures: &[(2, "TIM1", 1), (4, "TIM2", 4), (6, "TIM3", 1)],
    triggers: &[(8, "TIM1"), (12, "TIM2"), (16, "TIM3")],
    trigger_mask: 0b111,
    adc_trigger: None,
    requests: REQUESTS,
    request: dma::f040_request,
    filters: FILTERS,
    resets: &[],
    ehs: (&[], &[]),
    pull_ups: (0, ""),
};

/// PY32F031 Reference Manual V0.6 section 10.1.
const F031: Traits = Traits {
    breaks: F031_BREAKS,
    clears: F031_CLEARS,
    captures: &[(2, "TIM1", 1), (4, "TIM2", 4)],
    triggers: &[(8, "TIM1"), (12, "TIM2")],
    trigger_mask: 0b11,
    adc_trigger: Some(0b11),
    requests: F031_REQUESTS,
    request: |number, _, _| dma::f031_request(number),
    filters: F031_FILTERS,
    resets: &[],
    ehs: (F031_EHS, F031_STRENGTHS),
    pull_ups: (PF_PU_IIC, "the pull-ups for I2C on PF5 and PF6 (SYSCFG_IOCFG PF_PU_IIC)"),
};

/// PY32F021 Reference Manual (Chinese) V0.5 section 10.1.
const F021: Traits = Traits { request: |number, _, _| dma::f021_request(number), ..F031 };

/// PY32F032 Reference Manual (Chinese) V0.3 section 10.1.
const F032: Traits = Traits {
    breaks: F032_BREAKS,
    clears: &[],
    captures: &[],
    triggers: &[],
    request: |number, _, _| dma::f032_request(number),
    filters: F032_FILTERS,
    resets: F032_RESETS,
    ehs: (F032_EHS, F032_STRENGTHS),
    pull_ups: (PB_PU_EIIC, "the pull-ups for I2C on PB7 and PB8 (SYSCFG_IOCFG PB_PU_EIIC)"),
    ..F031
};

#[derive(Clone)]
struct Syscfg {
    traits: Traits,
    base: u32,
    names: Names,
    gate: Gate,
    mapping: Mapping,
    /// SYSCFG_CFGR1 but for MEM_MODE.
    cfgr1: u32,
    cfgr2: u32,
    /// SYSCFG_CFGR3, and SYSCFG_CFGR4.
    requests: Vec<u32>,
    /// The registers from PA_ENS on.
    filters: Vec<u32>,
    /// The outputs of the voltage detector and of COMP1 to COMP3.
    sources: [NetId; 4],
    /// A clock failure, a break of each timer whatever SYSCFG_CFGR2 has.
    failure: NetId,
    /// The internal breaks and the OCREF clears of the traits.
    breaks: Vec<Output>,
    clears: Vec<Output>,
    /// The signals of [`F031_STRENGTHS`] or [`F032_STRENGTHS`].
    ehs: Vec<Output>,
    /// Those of [`analog2_of`], by the port's place and the pin.
    analog2: Vec<(usize, usize, Output)>,
    /// The timers' inputs that SYSCFG_CFGR1 selects a source for.
    inputs: Vec<Selected>,
    /// TIM3 has its ETR, or is not there.
    has_tim3_etr: bool,
    /// The chip has COMP3, a DAC and a USB device.
    has_comp3: bool,
    has_dac: bool,
    has_usb: bool,
}

/// An input of a timer, and its sources by a field of SYSCFG_CFGR1.
#[derive(Clone)]
struct Selected {
    shift: u32,
    /// The bits of the field, from 0 on, and the value that selects the last
    /// source.
    mask: u32,
    last: u32,
    /// The pin, COMP1, COMP2 and COMP3, or the ADC's watchdog.
    sources: [NetId; 4],
    last_is_adc: bool,
    output: Output,
}

impl Selected {
    /// The capture input of `channel` of `timer`, by the field of two bits at
    /// `shift`.
    fn capture(shift: u32, timer: &str, channel: usize, cx: &mut Context) -> Self {
        let pin = input_signal(&format!("{timer}_CH{channel}"));
        let sources = [&pin, "COMP1_OUT", "COMP2_OUT", "COMP3_OUT"].map(|signal| cx.signal(signal));
        let output = Output::new(&selected_input_of(timer, channel), cx);
        Selected { shift, mask: 0b11, last: 0b11, sources, last_is_adc: false, output }
    }

    /// The external trigger of `timer`, by the field at `shift`.
    fn trigger(traits: &Traits, shift: u32, timer: &str, cx: &mut Context) -> Self {
        let (last, name) = match traits.adc_trigger {
            Some(value) => (value, "ADC_AWD_OUT"),
            None => (0b100, "COMP3_OUT"),
        };
        let pin = format!("{timer}_ETR");
        let sources = [&pin, "COMP1_OUT", "COMP2_OUT", name].map(|signal| cx.signal(signal));
        let output = Output::new(&external_trigger_of(timer), cx);
        let last_is_adc = traits.adc_trigger.is_some();
        Selected { shift, mask: traits.trigger_mask, last, sources, last_is_adc, output }
    }

    fn is_last(&self, cfgr1: u32) -> bool {
        cfgr1 >> self.shift & self.mask == self.last
    }

    /// Whether SYSCFG_CFGR1 at `cfgr1` selects COMP3.
    fn is_comp3(&self, cfgr1: u32) -> bool {
        !self.last_is_adc && self.is_last(cfgr1)
    }

    /// The source with SYSCFG_CFGR1 at `cfgr1`, which has no other selected.
    fn source(&self, cfgr1: u32) -> NetId {
        let selected = cfgr1 >> self.shift & self.mask;
        self.sources[if self.is_last(cfgr1) { 3 } else { selected as usize }]
    }
}

/// Add SYSCFG.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    // AN1034E V1.7 section 13.
    add_with(F040, cx.is_revision(&["C"]), description, chip, cx);
}

/// Add the PY32F040-E's SYSCFG.
pub fn e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(Traits { filters: E_FILTERS, ..F040 }, true, description, chip, cx);
}

/// Add the PY32F021's SYSCFG.
pub fn f021_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F021, true, description, chip, cx);
}

/// Add the PY32F031's SYSCFG.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F031, true, description, chip, cx);
}

/// Add the PY32F032's SYSCFG.
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(F032, true, description, chip, cx);
}

fn add_with(
    traits: Traits,
    has_tim3_etr: bool,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let captures = traits.captures.iter();
    let mut inputs: Vec<_> = captures
        .map(|&(shift, timer, channel)| Selected::capture(shift, timer, channel, cx))
        .collect();
    for &(shift, timer) in traits.triggers {
        inputs.push(Selected::trigger(&traits, shift, timer, cx));
    }
    let ehs = traits.ehs.1;
    let mut analog2 = Vec::new();
    // Without SYSCFG_IOCFG, none of the registers is one of PA_ANA2EN to
    // PF_ANA2EN.
    for (index, port) in ANALOG2_PORTS.into_iter().enumerate().filter(|_| !ehs.is_empty()) {
        for pin in (0..16).filter(|pin| traits.filters[ANALOG2 + index] >> pin & 1 != 0) {
            analog2.push((index, pin, Output::new(&analog2_of(port, pin), cx)));
        }
    }
    let breaks = traits.breaks.iter();
    let clears = traits.clears.iter();
    let syscfg = Syscfg {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        mapping: Mapping::new(chip),
        cfgr1: 0,
        cfgr2: 0,
        requests: traits.requests.to_vec(),
        filters: (0..traits.filters.len())
            .map(|index| traits.resets.get(index).copied().unwrap_or(0))
            .collect(),
        sources: ["PVD_OUT", "COMP1_OUT", "COMP2_OUT", "COMP3_OUT"].map(|signal| cx.signal(signal)),
        failure: cx.signal(FAILURE),
        breaks: breaks.map(|(timer, _)| Output::new(&internal_break_of(timer), cx)).collect(),
        clears: clears.map(|(timer, _)| Output::new(&clear_input_of(timer), cx)).collect(),
        ehs: ehs.iter().map(|strength| Output::new(strength.signal, cx)).collect(),
        analog2,
        inputs,
        has_tim3_etr,
        has_comp3: chip.peripheral("COMP3").is_some(),
        has_dac: chip.peripheral("DAC").is_some(),
        has_usb: chip.peripheral("USB").is_some(),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(syscfg, behaviour));
}

/// Drive the timers' breaks and inputs, again when a register or a source
/// changes.
async fn behaviour(cx: Cx<Syscfg>) {
    loop {
        let nets = cx.access(|syscfg, bus| {
            syscfg.drive_breaks(bus);
            syscfg.drive_strengths(bus);
            syscfg.drive_analog2(bus);
            let cfgr1 = syscfg.cfgr1;
            let mut nets = syscfg.sources.to_vec();
            nets.push(syscfg.failure);
            for input in &mut syscfg.inputs {
                let source = input.source(cfgr1);
                input.output.follow(source, bus);
                nets.push(source);
            }
            nets
        });
        first(iter::once(cx.written()).chain(nets.into_iter().map(|net| cx.changed(net)))).await;
    }
}

impl Syscfg {
    /// Section 10.1.2: PVD_LOCK connects the voltage detector to the breaks,
    /// and the other bits a comparator to a break or an OCREF clear.
    fn drive_breaks(&mut self, cx: &mut BusCx) {
        let high = self.sources.map(|net| cx.nets.level(net) == Level::High);
        let failed = cx.nets.level(self.failure) == Level::High;
        let breaks = iter::zip(self.traits.breaks, &mut self.breaks).map(|output| (output, failed));
        let clears = iter::zip(self.traits.clears, &mut self.clears).map(|output| (output, false));
        for (((_, bits), output), failed) in breaks.chain(clears) {
            let any = iter::zip(bits, high).any(|(&bit, high)| high && self.cfgr2 & bit != 0);
            output.set(if any || failed { Drive::High } else { Drive::Low }, cx);
        }
    }

    /// Have the pads with PA_EHS or PB_EHS set sink more.
    fn drive_strengths(&mut self, cx: &mut BusCx) {
        for (bit, output) in iter::zip(self.traits.ehs.0, &mut self.ehs) {
            let iocfg = self.filters[((reg::IOCFG - reg::ENS) / 4) as usize];
            output.set(if iocfg >> bit & 1 != 0 { Drive::High } else { Drive::Low }, cx);
        }
    }

    fn drive_analog2(&mut self, cx: &mut BusCx) {
        for (index, pin, output) in &mut self.analog2 {
            let enabled = self.filters[ANALOG2 + *index] >> *pin & 1 != 0;
            output.set(if enabled { Drive::High } else { Drive::Low }, cx);
        }
    }

    /// The bits of SYSCFG_CFGR1 that select the timers' sources.
    fn timer_bits(&self) -> u32 {
        self.inputs.iter().fold(0, |bits, input| bits | input.mask << input.shift)
    }

    /// Write SYSCFG_CFGR3, `index` 0, or SYSCFG_CFGR4, 1.
    fn requests_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        // All bits of each field are 1 after reset.
        let what = "a reserved bit of SYSCFG_CFGR3 or SYSCFG_CFGR4";
        refuse(value & !self.traits.requests[index] != 0, what)?;
        let mut requests = [None; 4];
        let channels = (self.traits.requests[index].count_ones() / 6) as usize;
        for (request, number) in requests.iter_mut().zip(value.to_le_bytes()).take(channels) {
            let what = "a reserved DMA request in SYSCFG_CFGR3 or SYSCFG_CFGR4";
            *request = (self.traits.request)(number.into(), self.has_dac, self.has_usb)
                .map_err(|()| PeripheralFault::Unmodelled { what })?;
        }
        let what = "a change of a DMA channel's request in SYSCFG_CFGR3 or SYSCFG_CFGR4 while it \
                    is enabled";
        route(4 * index, &requests[..channels], what, cx)?;
        self.requests[index] = value;
        Ok(())
    }

    /// The place of the register at `offset`, from PA_ENS on, in `filters`.
    fn filter(&self, offset: u32) -> Result<usize, PeripheralFault> {
        let index = offset.checked_sub(reg::ENS).map(|offset| (offset / 4) as usize);
        let exists = |&index: &usize| self.traits.filters.get(index).is_some_and(|&bits| bits != 0);
        index.filter(exists).ok_or(self.names.no_model(offset))
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CFGR1 => {
                let what = "SYSCFG_CFGR1's ETR_SRC_TIM3 before version C of the chip";
                refuse(!self.has_tim3_etr && value & ETR_SRC_TIM3 != 0, what)?;
                let comp3 = self.inputs.iter().any(|input| input.is_comp3(value));
                let what = "COMP3, which the chip does not have, in SYSCFG_CFGR1";
                refuse(comp3 && !self.has_comp3, what)?;
                for &(shift, _) in self.traits.triggers {
                    let source = value >> shift & self.traits.trigger_mask;
                    let is_adc = self.traits.adc_trigger.is_none() && source == 0b011;
                    refuse(is_adc, "the ADC as a timer's ETR in SYSCFG_CFGR1")?;
                    refuse(source > 0b100, "a reserved ETR_SRC_TIMx in SYSCFG_CFGR1")?;
                }
                let timers = self.timer_bits();
                let what = "the ports on the AHB (SYSCFG_CFGR1 GPIO_AHB_SEL)";
                refuse(value & GPIO_AHB_SEL != 0, what)?;
                refuse(value & !(MEM_MODE | timers) != 0, "a reserved bit of SYSCFG_CFGR1")?;
                self.mapping.select(value, cx)?;
                self.cfgr1 = value & timers;
            }
            reg::CFGR2 => {
                let locks = LOCKUP_LOCK | PVD_LOCK;
                let connections = self.traits.breaks.iter().chain(self.traits.clears);
                let comparators = connections.fold(0, |bits, (_, [_, comp1, comp2, comp3])| {
                    bits | comp1 | comp2 | if self.has_comp3 { *comp3 } else { 0 }
                });
                refuse(value & !(comparators | locks) != 0, "a reserved bit of SYSCFG_CFGR2")?;
                // The locks as on the PY32F030, whose manual has software set
                // them and a system reset clear them. This one says nothing.
                self.cfgr2 = value | self.cfgr2 & locks;
                if self.cfgr2 & PVD_LOCK != 0 {
                    cx.shared_mut::<Shared>().detector_locked = true;
                }
            }
            reg::CFGR3 => self.requests_write(0, value, cx)?,
            reg::CFGR4 if self.requests.len() > 1 => self.requests_write(1, value, cx)?,
            _ => {
                let index = self.filter(offset)?;
                let (pull_ups, what) = self.traits.pull_ups;
                refuse(offset == reg::IOCFG && value & pull_ups != 0, what)?;
                let what = "a reserved bit of SYSCFG's registers for the pins, from PA_ENS on";
                refuse(value & !self.traits.filters[index] != 0, what)?;
                self.filters[index] = value;
            }
        }
        Ok(())
    }
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        clock_check(self.gate, cx)?;
        let word = Word::of(addr, size);
        let value = match word.addr - self.base {
            reg::CFGR1 => self.mapping.mode(cx) | self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::CFGR3 => self.requests[0],
            reg::CFGR4 if self.requests.len() > 1 => self.requests[1],
            offset => self.filters[self.filter(offset)?],
        };
        Ok(word.read(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        clock_check(self.gate, cx)?;
        let word = Word::of(addr, size);
        self.register_write(word.addr - self.base, word.written(value), cx)
    }
}

impl Registers for Syscfg {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let what = "a reset by RCC_APBRSTR2 of SYSCFG with PVD_LOCK set";
        refuse(self.cfgr2 & PVD_LOCK != 0, what)?;
        for (index, &value) in self.traits.requests.iter().enumerate() {
            self.requests_write(index, value, cx)?;
        }
        self.mapping.reset(cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Reset;
    use microsim_core::sim::Time;
    use microsim_loader::Segment;

    use super::*;
    use crate::py32f040::{Config, Standalone, device};

    const SYSCFG: u32 = 0x4001_0000;
    const PWR_CR2: u32 = 0x4000_7004;

    /// A PY32F040 with SYSCFG and PWR clocked.
    fn chip() -> Standalone {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        clock(&mut mcu);
        mcu.volts_set(3.3);
        mcu
    }

    fn clock(mcu: &mut Standalone) {
        mcu.write(0x4002_1040, Size::Word, 1).unwrap(); // RCC_APBENR2: SYSCFG
        mcu.write(0x4002_103C, Size::Word, 1 << 28).unwrap(); // RCC_APBENR1: PWR
    }

    /// Section 10.1.1: MEM_MODE is x0 for the main flash and 11 for the SRAM.
    /// After reset it has the boot mode.
    #[test]
    fn mem_mode_selects_the_memory_at_address_0() {
        let mut mcu = chip();
        let data = vec![1, 2, 3, 4];
        mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        mcu.write(0x2000_0000, Size::Word, 0x1234_5678).unwrap();
        assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(0));
        for (mode, at_zero) in [(0b11, 0x1234_5678), (0b10, 0x0403_0201), (0b11, 0x1234_5678)] {
            mcu.write(SYSCFG, Size::Word, mode).unwrap();
            assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(mode));
            assert_eq!(mcu.read(0, Size::Word), Ok(at_zero));
        }
        // RCC_APBRSTR2's SYSCFGRST.
        for value in [1, 0] {
            mcu.write(0x4002_1030, Size::Word, value).unwrap();
        }
        assert_eq!(
            (mcu.read(SYSCFG, Size::Word), mcu.read(0, Size::Word)),
            (Ok(0), Ok(0x0403_0201))
        );
    }

    /// Section 10.1.2, PVD_LOCK: "1: PVD interrupt is connected to
    /// TIM1/15/16/17 break input, PVDE and PLS are read only".
    #[test]
    fn pvd_lock_keeps_pvde_until_a_system_reset() {
        let mut mcu = chip();
        for value in [PVD_LOCK, 0] {
            mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(PVD_LOCK));
        }
        mcu.write(PWR_CR2, Size::Word, 1).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(0));
        mcu.reset(Reset::Software).unwrap();
        while mcu.chip.held_in_reset() {
            _ = mcu.advance_to(mcu.now() + Time::from_us(10));
        }
        clock(&mut mcu);
        mcu.write(PWR_CR2, Size::Word, 1).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(1));
    }

    /// Sections 10.1.1 and 10.1.2: the bits for the timers' sources read back,
    /// and software clears them.
    #[test]
    fn software_sets_and_clears_the_comparators_connections() {
        let mut mcu = chip();
        for (at, value) in [(reg::CFGR1, 0x1194), (reg::CFGR1, 0x2268), (reg::CFGR2, 0x1F_B6D8)] {
            for value in [value, 0] {
                mcu.write(SYSCFG + at, Size::Word, value).unwrap();
                assert_eq!(mcu.read(SYSCFG + at, Size::Word), Ok(value));
            }
        }
    }

    /// Sections 10.1.3 and 10.1.4: a field of 6 bits for each of the seven
    /// channels, 0x3F after reset.
    #[test]
    fn a_dma_channel_has_no_request_after_reset() {
        let lines = |mcu: &Standalone| mcu.chip.shared::<Shared>().dma.lines.clone();
        let mut mcu = chip();
        let registers = [reg::CFGR3, reg::CFGR4].map(|offset| SYSCFG + offset);
        assert_eq!(
            registers.map(|at| mcu.read(at, Size::Word)),
            [REQUESTS[0], REQUESTS[1]].map(Ok)
        );
        assert_eq!(lines(&mcu), [None; 7]);
        for (at, value) in registers.into_iter().zip([0x0807_0400, 0x0030_3F32]) {
            mcu.write(at, Size::Word, value).unwrap();
            assert_eq!(mcu.read(at, Size::Word), Ok(value));
        }
        let expected = [Some(0), Some(4), Some(7), Some(8), Some(50), None, Some(48)];
        assert_eq!(lines(&mcu), expected);
        // RCC_APBRSTR2's SYSCFGRST.
        for value in [1, 0] {
            mcu.write(0x4002_1030, Size::Word, value).unwrap();
        }
        assert_eq!(
            registers.map(|at| mcu.read(at, Size::Word)),
            [REQUESTS[0], REQUESTS[1]].map(Ok)
        );
        assert_eq!(lines(&mcu), [None; 7]);
    }

    /// Sections 10.1.5 to 10.1.9: a bit for each pin.
    #[test]
    fn the_noise_filters_have_a_bit_for_each_pin() {
        let mut mcu = chip();
        for (offset, bits) in (reg::ENS..).step_by(4).zip(FILTERS.iter().copied()) {
            for value in [bits, 0] {
                mcu.write(SYSCFG + offset, Size::Word, value).unwrap();
                assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(value), "{offset:#x}");
            }
            let lowest = 1 << (!bits).trailing_zeros();
            assert!(mcu.write(SYSCFG + offset, Size::Word, lowest).is_err(), "{offset:#x}");
        }
    }

    /// Section 10.1.1, and AN1034E V1.7 section 13: version C has TIM3's ETR.
    #[test]
    fn version_c_selects_the_source_of_tim3s_etr() {
        let config = Config::new(device()).skip_start_up().revision("C").unwrap();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        for value in [0b001 << 16, 0b010 << 16, 0] {
            mcu.write(SYSCFG, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG, Size::Word), Ok(value));
        }
        for (value, what) in [
            (0b011 << 16, "the ADC"),
            (0b100 << 16, "COMP3, which the chip does not have"),
            (0b101 << 16, "a reserved ETR_SRC_TIMx"),
        ] {
            let fault = mcu.write(SYSCFG, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }

    /// What has no model is refused by name.
    #[test]
    fn what_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, 0b01, "MEM_MODE"),
            (reg::CFGR1, 0b11 << 2, "COMP3"),
            (reg::CFGR1, 0b11 << 4, "COMP3"),
            (reg::CFGR1, 0b11 << 6, "COMP3"),
            (reg::CFGR1, 0b011 << 8, "the ADC as a timer's ETR"),
            (reg::CFGR1, 0b100 << 12, "COMP3"),
            (reg::CFGR1, 0b101 << 12, "a reserved ETR_SRC_TIMx"),
            (reg::CFGR1, 0b001 << 16, "ETR_SRC_TIM3"),
            (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
            (reg::CFGR1, 1 << 20, "a reserved bit of SYSCFG_CFGR1"),
            (reg::CFGR2, 1 << 21, "a reserved bit of SYSCFG_CFGR2"),
            (reg::CFGR2, 1 << 5, "a reserved bit of SYSCFG_CFGR2"),
            (reg::CFGR3, 0x3F3F_3F01, "a reserved DMA request"),
            (reg::CFGR4, 0x0033_3F3F, "a reserved DMA request"),
            (reg::CFGR4, 0x3F3F_3F3F, "a reserved bit of SYSCFG_CFGR3 or SYSCFG_CFGR4"),
        ] {
            let fault = chip().write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }

    /// PY32F040-E Reference Manual V0.2 section 11.1.9: PB_EIIC has eight bits,
    /// from 8 on, and the register no others above bit 1 but 24 and 25.
    #[test]
    fn syscfg_eiic_of_the_py32f040_e_has_eight_bits_for_port_b() {
        let config = Config::new(crate::py32f040_e::device()).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        mcu.write(SYSCFG + 0x20, Size::Word, 0x0300_FF03).unwrap();
        assert_eq!(mcu.read(SYSCFG + 0x20, Size::Word), Ok(0x0300_FF03));
        for bit in [2, 16, 17, 18, 26] {
            assert!(mcu.write(SYSCFG + 0x20, Size::Word, 1 << bit).is_err(), "bit {bit}");
        }
    }

    /// A PY32F031 with SYSCFG clocked: PY32F031 Reference Manual V0.6 section
    /// 8.6.16.
    fn f031() -> Standalone {
        let config = Config::new(crate::py32f031::device()).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        mcu
    }

    /// PY32F031 Reference Manual V0.6 sections 10.1.1 to 10.1.10: the registers
    /// after reset, and the bits that they have. PVD_LOCK and LOCKUP_LOCK stay.
    #[test]
    fn the_py32f031s_registers_have_the_manuals_bits() {
        let resets = [0, 0, 0x003F_3F3F, 0, 0, 0, 0, 0, 0, 0];
        let offsets = [0x00, 0x04, 0x08, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x28];
        for (offset, reset) in iter::zip(offsets, resets) {
            assert_eq!(f031().read(SYSCFG + offset, Size::Word), Ok(reset), "{offset:#x}");
        }
        for (offset, bits) in [
            (0x04, 0x1FFD),
            (0x10, 0xFFFF),
            (0x14, 0xFFFF),
            (0x18, 0x0FFF),
            (0x1C, 0x0F3F_7FFF),
            (0x20, 0xFFFF),
            (0x24, 0xFFFF),
            (0x28, 0x0FFF),
        ] {
            let mut mcu = f031();
            mcu.write(SYSCFG + offset, Size::Word, bits).unwrap();
            assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(bits), "{offset:#x}");
            for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
                let written = mcu.write(SYSCFG + offset, Size::Word, 1 << bit);
                assert!(written.is_err(), "{offset:#x} bit {bit}");
            }
        }
        for offset in [0x0C, 0x2C] {
            assert!(f031().read(SYSCFG + offset, Size::Word).is_err(), "{offset:#x}");
        }
    }

    /// PY32F031 Reference Manual V0.6 section 10.1.1: ETR_SRC_TIM2 and
    /// ETR_SRC_TIM1 have the pin, COMP1, COMP2 and the ADC's analog watchdog,
    /// and TIM2_IC4_SRC and TIM1_IC1_SRC the first three.
    #[test]
    fn the_py32f031s_timers_have_their_sources() {
        for shift in [2, 4, 8, 12] {
            for source in 0..4 {
                let (mut mcu, value) = (f031(), source << shift);
                let written = mcu.write(SYSCFG, Size::Word, value);
                assert_eq!(written.is_ok(), source < 3 || shift >= 8, "{value:#x}");
                assert_eq!(
                    mcu.read(SYSCFG, Size::Word),
                    Ok(if written.is_ok() { value } else { 0 })
                );
            }
        }
    }

    /// PY32F031 Reference Manual V0.6 section 10.1.3: a field of 6 bits for
    /// each of the three channels, 0x3F after reset, and 0 to 0x20 for the
    /// requests.
    #[test]
    fn the_py32f031s_dma_channels_have_no_request_after_reset() {
        let lines = |mcu: &Standalone| mcu.chip.shared::<Shared>().dma.lines.clone();
        let mut mcu = f031();
        assert_eq!(lines(&mcu), [None; 3]);
        mcu.write(SYSCFG + reg::CFGR3, Size::Word, 0x0020_3F05).unwrap();
        assert_eq!(lines(&mcu), [Some(5), None, Some(32)]);
        for value in [0x003F_3F21, 0x003F_3F3E, 0x3F3F_3F3F] {
            assert!(mcu.write(SYSCFG + reg::CFGR3, Size::Word, value).is_err(), "{value:#x}");
        }
    }

    /// PY32F021 Reference Manual (Chinese) V0.5 section 10.1.3: 0 to 0x1B are
    /// requests, 0x1C to 0x20, which are those of USART3, I2C2 and the LCD
    /// controller on the PY32F031, are reserved, and so are the others.
    #[test]
    fn the_py32f021s_dma_requests_end_at_0x1b() {
        let config = Config::new(crate::py32f021::device()).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        let field = |number: u32| 0x003F_3F00 | number;
        for number in 0..0x3F {
            let written = mcu.write(SYSCFG + reg::CFGR3, Size::Word, field(number));
            assert_eq!(written.is_ok(), number <= 0x1B, "{number:#x}");
        }
        assert_eq!(mcu.write(SYSCFG + reg::CFGR3, Size::Word, field(0x3F)), Ok(()));
    }

    /// A PY32F032 with SYSCFG clocked: PY32F032 Reference Manual (Chinese) V0.3
    /// section 8.7.16.
    fn f032() -> Standalone {
        let config = Config::new(crate::py32f032::device()).skip_start_up();
        let mut mcu = Standalone::new(config).unwrap();
        clock(&mut mcu);
        mcu
    }

    /// PY32F032 Reference Manual (Chinese) V0.3 sections 10.1.1 to 10.1.9: the
    /// registers after reset, and the bits that they have. PVDL and CLL stay.
    #[test]
    fn the_py32f032s_registers_have_the_manuals_bits() {
        for (offset, reset, bits) in [
            (0x04, 0, 0b101),
            (0x10, 0, 0xFFFF),
            (0x14, 0, 0xFFFF),
            (0x18, 0, 0xFFFF),
            (0x1C, 0, 0x4100_E000),
            (0x20, 0, 0x600),
            (0x2C, 2, 0xFF),
        ] {
            let mut mcu = f032();
            assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(reset), "{offset:#x}");
            mcu.write(SYSCFG + offset, Size::Word, bits).unwrap();
            assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(bits), "{offset:#x}");
            for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
                let written = mcu.write(SYSCFG + offset, Size::Word, 1 << bit);
                assert!(written.is_err(), "{offset:#x} bit {bit}");
            }
        }
        for offset in [0x0C, 0x24, 0x28, 0x30] {
            assert!(f032().read(SYSCFG + offset, Size::Word).is_err(), "{offset:#x}");
        }
    }

    /// PY32F032 Reference Manual (Chinese) V0.3 section 10.1.3: a field of 6
    /// bits for each of the three channels, 0x3F after reset.
    #[test]
    fn the_py32f032s_dma_channels_have_no_request_after_reset() {
        let lines = |mcu: &Standalone| mcu.chip.shared::<Shared>().dma.lines.clone();
        let mut mcu = f032();
        assert_eq!(mcu.read(SYSCFG + reg::CFGR3, Size::Word), Ok(0x003F_3F3F));
        assert_eq!(lines(&mcu), [None; 3]);
        mcu.write(SYSCFG + reg::CFGR3, Size::Word, 0x0030_3F07).unwrap();
        assert_eq!(lines(&mcu), [Some(7), None, Some(0x30)]);
        for value in [0x003F_3F01, 0x003F_3F3E, 0x3F3F_3F3F] {
            assert!(mcu.write(SYSCFG + reg::CFGR3, Size::Word, value).is_err(), "{value:#x}");
        }
    }

    /// PY32F032 Reference Manual (Chinese) V0.3 section 10.1.2: with PVDL set,
    /// "PVDE is read only", and only a system reset clears it. The model takes
    /// PVDT as locked too, as on the PY32F030.
    // TODO: check on hardware whether PVDT is locked.
    #[test]
    fn pvdl_keeps_the_py32f032s_pvde() {
        let mut mcu = f032();
        mcu.write(PWR_CR2, Size::Word, 0b011 << 4 | 1).unwrap();
        for value in [PVD_LOCK, 0] {
            mcu.write(SYSCFG + reg::CFGR2, Size::Word, value).unwrap();
            assert_eq!(mcu.read(SYSCFG + reg::CFGR2, Size::Word), Ok(PVD_LOCK));
        }
        mcu.write(PWR_CR2, Size::Word, 0).unwrap();
        assert_eq!(mcu.read(PWR_CR2, Size::Word), Ok(0b011 << 4 | 1));
    }

    /// PY32F032 Reference Manual (Chinese) V0.3 sections 10.1.1 and 10.1.7:
    /// what has no model is refused by name.
    #[test]
    fn what_of_the_py32f032_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
            (reg::CFGR1, 1 << 2, "a reserved bit of SYSCFG_CFGR1"),
            (reg::IOCFG, 1 << 25, "PB_PU_EIIC"),
            (reg::IOCFG, 1 << 26, "PB_PU_EIIC"),
        ] {
            let fault = f032().write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }

    /// PY32F031 Reference Manual V0.6 sections 10.1.1 and 10.1.7: what has no
    /// model is refused by name.
    #[test]
    fn what_of_the_py32f031_is_not_modelled_is_refused() {
        for (offset, value, what) in [
            (reg::CFGR1, GPIO_AHB_SEL, "GPIO_AHB_SEL"),
            (reg::CFGR1, 1 << 16, "a reserved bit of SYSCFG_CFGR1"),
            (reg::IOCFG, 1 << 28, "PF_PU_IIC"),
            (reg::IOCFG, 1 << 29, "PF_PU_IIC"),
        ] {
            let fault = f031().write(SYSCFG + offset, Size::Word, value).unwrap_err().to_string();
            assert!(fault.contains(what), "{fault}");
        }
    }
}
