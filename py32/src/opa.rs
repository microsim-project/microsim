//! The operational amplifiers of the PY32F040, OPA1 and OPA2: PY32F040
//! Reference Manual V0.2 ("RM") chapter 17, and PY32F040 Datasheet V1.1 ("DS")
//! table 5-29.
//!
//! The PY32F07x's have OPA3 as well: PY32F07X Reference Manual V0.2 chapter 19,
//! and table 5-28 of its chips' datasheets, which has a slew rate of 8 V/µs.
//! The PY32F071-E's and PY32F072-E's are those with the slew rate of the
//! PY32F040's, by table 5-30 of their datasheets.
//!
//! The PY32F031 has two, on other pins and with 8 V/µs: PY32F031 Reference
//! Manual V0.6 chapter 16 and PY32F031 Datasheet V1.1 table 5-31. Its registers
//! have the same bits, but the names OPA_OENR and OPA_CR. Its output goes down
//! to 0.2 V, and carries at most 1 mA.
//!
//! The PY32F032 has the same two ([`f032_add`]), each a peripheral of its own
//! with its clock, OPAx_OCR and OPAx_CR: PY32F032 Reference Manual (Chinese)
//! V0.3 chapter 16 and PY32F032 Datasheet V0.11 table 5-31. They need 2.5 V,
//! and start within tSU, 6 µs. Their pins have to be in analog mode, and PA9
//! and PA10 need their bits in SYSCFG's PA_ANA2EN too. With VMSEL at 01 an
//! amplifier has its feedback inside, and drives PGA_GAIN times the voltage of
//! its positive input, 2 to 64, with at most 0.5 mA. 32 and 64 are in version B
//! alone.
//!
//! The PY32L090 has one ([`l090_add`]), by the PY32L090 Reference Manual
//! (Chinese) V0.2 chapter 15 and the PY32L090 Datasheet V1.4 table 5-42. It is
//! like the PY32F032's, but starts within 20 µs. OPA_CR selects one of two pins
//! for each input, and OPA_OCR one of four for the output. Each pin needs its
//! bit in Px_ANA2EN. Without OPA_EXTOEN the output is not on a pin nor inside
//! the chip.
//!
//! OPA_CR1 switches each on. Its inputs are pins, whatever the mode of their
//! GPIO. Its output is an input of the ADC (channels 21 to 23) and of the
//! comparator with its number, as the signal `<name>1_VIN` to `<name>3_VIN`,
//! and with its bit in OPA_CR0 it drives a pin (figure 17-1).
//!
//! There is no feedback in the chip. What the output does to the inputs follows
//! from the resistors that the test puts between the pins, whose voltages the
//! nets solve. The amplifier moves its output until its inputs are at the same
//! voltage. Where the output cannot do that, or does the opposite, it ends at
//! the end of its range that the inputs ask for: 0.1 V, or VCC - 0.2 V. To find
//! the way it takes a first step of 10 mV, so an output on a circuit that it
//! does not know yet goes there in two or three moves.
//!
//! The output moves at the 7 V/µs of the slew rate, but goes to its new voltage
//! at once, at the first edge of HCLK after the time that takes. Another edge
//! passes before the amplifier sees what that did. With HCLK as slow as the LSI
//! it settles later than a real one. The bandwidth and the offset, which are
//! typical values, are not modelled: the amplifier is ideal.
//!
//! For the 20 µs that an amplifier may take to start, tstart, its output is
//! unknown, as a chip may start at any time until then. It is unknown too while
//! the voltage of an input is, or that input floats. With the output on its pin
//! that is a finding. The pin then keeps its last voltage, from which an input
//! that hangs on it gets its own.
//!
//! An output that carries more than the 2.2 mA of ILOAD is a finding.
//!
//! Not modelled, and a fault:
//!
//! - an amplifier that is on with VCC below 2.2 V, or with an input outside 0 V
//!   to VCC
//! - stopping the clock of the amplifiers with one on. No document says what
//!   that does.
//! - Stop mode with one on, which RM table 6-2 does not have them work in
//! - the differential mode of the PY32F032, with VBSEL and a PGA_GAIN of -1 to
//!   -63. The manual does not say what the output is by the two inputs and the
//!   bias voltage.
//! - OPA3 of the PY32F040, of which RM has pins and bits: the chip has two (DS
//!   section 2.12)
// TODO: measure on hardware: the resistance of the output, which no document
// gives, and what an amplifier does in Stop mode and with OPAEN clear.

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::amplifier::Feedback;
use microsim_stm32::gate::{self, Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::syscfg::f040::analog2_of;

pub mod reg {
    pub const CR0: u32 = 0x30;
    pub const CR1: u32 = 0x34;
    /// OPAx_CR of the PY32F032, after OPAx_OCR. That is at 0x30 for OPA1 and is
    /// the first register of OPA2.
    pub const OWN_CR: u32 = 0x4;
}

/// OP1OEN1 to OP3OEN1 in OPA_CR0, section 17.4.1.
pub const OEN: [u32; 3] = [1 << 1, 1 << 6, 1 << 11];
/// EN1 to EN3 in OPA_CR1, section 17.4.2.
pub const EN: [u32; 3] = [1 << 5, 1 << 6, 1 << 7];

// OPAx_OCR of the PY32F032: PY32F032 Reference Manual V0.3 sections 16.4.1 and
// 16.4.3.
pub const EXTOEN: u32 = 1 << 0;
/// In OPA1_OCR only, for both.
pub const VBIAS: u32 = 0b11 << 3;
pub const VMSEL: u32 = 0b11 << 5;
pub const VMSEL_PGA: u32 = 0b01 << 5;
pub const VBSEL: u32 = 1 << 7;
pub const PGA_GAIN: u32 = 0xF << 8;
/// OPAxEN in OPAx_CR, sections 16.4.2 and 16.4.4 of the same.
pub const OWN_EN: u32 = 1 << 5;
// Of the PY32L090: PY32L090 Reference Manual V0.2 sections 15.3.1 and 15.3.2.
pub const EXTOSEL: u32 = 0b11 << 1;
pub const VINPSEL: u32 = 1 << 0;
pub const VINMSEL: u32 = 1 << 2;

/// The registers, with the reset values of section 17.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR0", offset: reg::CR0, reset: Some(0) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
];

/// Those of the PY32F031.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "OENR", offset: reg::CR0, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR1, reset: Some(0) },
];

/// Those of the PY32L090.
pub const L090_REGISTERS: &[ModelledRegister] = F032_REGISTERS[0];

/// Those of the PY32F032's OPA1 and OPA2.
pub const F032_REGISTERS: [&[ModelledRegister]; 2] = [
    &[
        ModelledRegister { name: "OCR", offset: reg::CR0, reset: Some(0) },
        ModelledRegister { name: "CR", offset: reg::CR0 + reg::OWN_CR, reset: Some(0) },
    ],
    &[
        ModelledRegister { name: "OCR", offset: 0, reset: Some(0) },
        ModelledRegister { name: "CR", offset: reg::OWN_CR, reset: Some(0) },
    ],
];

/// The pins of an amplifier: the positive input, the negative input and the
/// output. It has several of each where a register selects one.
type Pins = [&'static [(char, usize)]; 3];

/// Figure 17-1 and DS table 3-1, and for OPA3 PY32F07X Reference Manual V0.2
/// figure 19-1.
const PINS: &[Pins] = &[
    [&[('A', 9)], &[('A', 10)], &[('A', 8)]],
    [&[('A', 7)], &[('A', 6)], &[('A', 5)]],
    [&[('B', 13)], &[('B', 12)], &[('B', 14)]],
];

/// PY32F031 Reference Manual V0.6 figure 16-1 and PY32F031 Datasheet V1.1 table
/// 3-2, and PY32F032 Reference Manual V0.3 figure 16-1.
const F031_PINS: &[Pins] =
    &[[&[('A', 9)], &[('A', 10)], &[('A', 8)]], [&[('B', 3)], &[('A', 15)], &[('B', 4)]]];

/// By VINPSEL, VINMSEL and EXTOSEL: PY32L090 Reference Manual V0.2 sections
/// 15.3.1 and 15.3.2.
const L090_PINS: &[Pins] =
    &[[&[('D', 3), ('C', 2)], &[('D', 2), ('C', 1)], &[('D', 4), ('D', 1), ('C', 8), ('C', 9)]]];
/// The most pins that one of them can be on.
const MOST_PINS: usize = 4;

/// tstart, at most, and tSU of PY32F032 Datasheet V0.11 table 5-31.
const START_UP: Time = Time::from_us(20);
const F032_START_UP: Time = Time::from_us(6);
/// The least VCCA, in volts, and what an amplifier below it is.
const LEAST_VCC: (f64, &str) = (2.2, "an operational amplifier with VCC below 2.2 V");
const F032_LEAST_VCC: (f64, &str) = (2.5, "an operational amplifier with VCC below 2.5 V");
/// How near the output gets to GND and to VCC, in microvolts. PY32F071-E
/// Datasheet V1.4 table 5-30 has 0.2 V from GND, where the PY32F072-E's and
/// section 19.2 of their manual have 0.1 V as the others do.
// TODO: check on hardware.
const HEADROOM: [i64; 2] = [100_000, 200_000];
/// PY32F031 Datasheet V1.1 table 5-31. PY32F031 Reference Manual V0.6 section
/// 16.2 has 0.1 V from GND.
// TODO: check on hardware.
const F031_HEADROOM: [i64; 2] = [200_000, 200_000];
/// SR, typical: 7 V/µs, and 8 V/µs on the PY32F071, the PY32F072 and the
/// PY32F031, in picoseconds for a microvolt.
const SLEW: f64 = 1.0 / 7.0;
const F07X_SLEW: f64 = 1.0 / 8.0;

/// The output on its pin. The most current is ILOAD. DS does not give its
/// resistance. Feedback makes up for that of a real one.
const OUTPUT: Electrical = Electrical {
    low: 1.0,
    high: 1.0,
    max_sink: 0.0022,
    max_source: 0.0022,
    ..Electrical::PLACEHOLDER
};
/// The same with IO, the "Maximum output current", of PY32F031 Datasheet V1.1
/// table 5-31.
const F031_OUTPUT: Electrical = Electrical { max_sink: 0.001, max_source: 0.001, ..OUTPUT };

/// The same with ILOAD_PGA of PY32F032 Datasheet V0.11 table 5-31.
const PGA_OUTPUT: Electrical = Electrical { max_sink: 0.0005, max_source: 0.0005, ..OUTPUT };

/// Where the chips differ.
#[derive(Clone, Copy)]
struct Traits {
    /// The pins of each amplifier.
    pins: &'static [Pins],
    /// The time that an output takes for a microvolt, in picoseconds.
    slew: f64,
    /// How near an output gets to GND and to VCC, in microvolts.
    headroom: [i64; 2],
    output: Electrical,
    start_up: Time,
    least_vcc: (f64, &'static str),
}

const F07X_E: Traits = Traits {
    pins: PINS,
    slew: SLEW,
    headroom: HEADROOM,
    output: OUTPUT,
    start_up: START_UP,
    least_vcc: LEAST_VCC,
};
const F07X: Traits = Traits { slew: F07X_SLEW, ..F07X_E };
const F040: Traits = Traits { pins: PINS.split_at(2).0, ..F07X_E };
const F031: Traits = Traits {
    pins: F031_PINS,
    slew: F07X_SLEW,
    headroom: F031_HEADROOM,
    output: F031_OUTPUT,
    ..F07X_E
};
/// PY32F021 Datasheet (Chinese) V0.5 table 5-26: 0.1 V from GND, as section
/// 16.2 of the PY32F021 Reference Manual (Chinese) V0.5 has it, and 2.2 mA.
const F021: Traits = Traits { headroom: HEADROOM, output: OUTPUT, ..F031 };
/// PY32L090 Datasheet V1.4 table 5-42. PY32L090 Reference Manual V0.2 section
/// 15.1 has 0.1 V from GND.
const L090: Traits = Traits { pins: L090_PINS, least_vcc: F032_LEAST_VCC, ..F031 };
const F032: [Traits; 2] = [f032(0), f032(1)];

const fn f032(which: usize) -> Traits {
    let pins = if which == 0 { F031_PINS.split_at(1).0 } else { F031_PINS.split_at(1).1 };
    Traits { pins, start_up: F032_START_UP, least_vcc: F032_LEAST_VCC, ..F031 }
}

/// What reads of the inputs are reported as.
const BY: &str = "an operational amplifier's input";

/// The signal with the output of amplifier `which`, from 0 on, of the
/// peripheral `name`.
pub fn output_of(name: &str, which: usize) -> String {
    format!("{name}{}_VIN", which + 1)
}

/// Add the operational amplifiers, with their outputs, the signals of
/// [`output_of`].
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F040, description, cx);
}

/// Add those of the PY32F07x, which has three.
pub fn f07x_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F07X, description, cx);
}

/// Add those of the PY32F071-E or the PY32F072-E.
pub fn f07x_e_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F07X_E, description, cx);
}

/// Add those of the PY32F021.
pub fn f021_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F021, description, cx);
}

/// Add those of the PY32F031.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F031, description, cx);
}

/// Add OPA1 or OPA2 of the PY32F032, each with one amplifier.
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let which = usize::from(description.name == "OPA2");
    let place = if which == 0 { reg::CR0 } else { 0 };
    let has_all_gains = chip.name.ends_with("-B");
    let own = Own { which, place, ocr: 0, cr: 0, has_all_gains, selects: false };
    add_own(F032[which], Some(own), description, cx);
}

/// Add that of the PY32L090.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let own = Own { which: 0, place: reg::CR0, ocr: 0, cr: 0, has_all_gains: false, selects: true };
    add_own(L090, Some(own), description, cx);
}

fn add_with(traits: Traits, description: &PeripheralDescription, cx: &mut Context) {
    add_own(traits, None, description, cx);
}

fn add_own(
    traits: Traits,
    own: Option<Own>,
    description: &PeripheralDescription,
    cx: &mut Context,
) {
    let rails = cx.sim.rails(cx.sim.component()).expect("the chip has rails");
    let wiring = traits.pins.iter().enumerate().map(|(which, pins)| {
        let pads = pins.map(|pins| {
            let pad = |&(port, pin): &(char, usize)| {
                let has_bit =
                    own.is_some_and(|own| own.selects || port == 'A' && matches!(pin, 9 | 10));
                Pad {
                    port,
                    pin,
                    net: cx.shared.inputs[&port].pads[pin].net,
                    connected: has_bit.then(|| cx.signal(&analog2_of(port, pin))),
                }
            };
            pins.iter().map(pad).collect::<Vec<_>>()
        });
        let inside = cx.signal(&output_of("OPA", own.map_or(which, |own| own.which)));
        let mut crossing =
            || cx.sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
        let outputs: Vec<NetId> = pads[2].iter().map(|pad| pad.net).collect();
        Wiring {
            watch: [crossing(), crossing()],
            supply: [crossing(), crossing()],
            inside: cx.sim.driver_add(inside, Electrical::PLACEHOLDER),
            pga_pin: own
                .filter(|own| !own.selects)
                .map(|_| cx.sim.driver_add(outputs[0], PGA_OUTPUT)),
            outputs: outputs.into_iter().map(|net| cx.sim.driver_add(net, traits.output)).collect(),
            pads,
        }
    });
    let wiring: Vec<Wiring> = wiring.collect();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        rails,
        wiring: wiring.into(),
        traits,
        own,
        amplifiers: vec![Amplifier::default(); traits.pins.len()],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A pin of an amplifier.
#[derive(Clone, Copy)]
struct Pad {
    port: char,
    pin: usize,
    net: NetId,
    /// The signal of the bit in SYSCFG that connects it, if it needs that.
    connected: Option<NetId>,
}

/// What an amplifier is connected to.
struct Wiring {
    /// The pins, as [`Pins`] has them.
    pads: [Vec<Pad>; 3],
    /// Two that see the positive input move against the negative one.
    watch: [InputId; 2],
    /// Two that see VCC move.
    supply: [InputId; 2],
    /// The output inside the chip, and on each of its pins.
    inside: DriverId,
    outputs: Vec<DriverId>,
    /// The same on its first with the feedback inside the chip, if there is
    /// that.
    pga_pin: Option<DriverId>,
}

/// What the amplifiers of the PY32F032 and the PY32L090 have, whose registers
/// are their own.
#[derive(Clone, Copy)]
struct Own {
    /// 0 for OPA1 and 1 for OPA2.
    which: usize,
    /// The offset of OPAx_OCR.
    place: u32,
    ocr: u32,
    cr: u32,
    /// It is the PY32L090's, whose registers select the pins.
    selects: bool,
    /// The gains of 32 and 64 work, as in version B.
    has_all_gains: bool,
}

impl Own {
    /// The bits of OPAx_OCR and of OPAx_CR.
    fn bits(&self) -> [u32; 2] {
        match (self.selects, self.which) {
            (true, _) => [EXTOEN | EXTOSEL, OWN_EN | VINPSEL | VINMSEL],
            (false, 0) => [EXTOEN | VMSEL | VBSEL | PGA_GAIN | VBIAS, OWN_EN],
            (false, _) => [EXTOEN | VMSEL | VBSEL | PGA_GAIN, OWN_EN],
        }
    }

    /// Which of its pins each of [`Pins`] is on.
    fn selected(&self) -> [usize; 3] {
        if !self.selects {
            return [0; 3];
        }
        let is_set = |bit| usize::from(self.cr & bit != 0);
        [is_set(VINPSEL), is_set(VINMSEL), ((self.ocr & EXTOSEL) >> 1) as usize]
    }

    /// What the output is times the positive input, if the feedback is inside
    /// the chip: PY32F032 Reference Manual V0.3 section 16.3.
    fn gain(&self) -> Result<Option<f64>, PeripheralFault> {
        if self.selects {
            return Ok(None);
        }
        let gain = (self.ocr & PGA_GAIN) >> 8;
        match (self.ocr & VMSEL, self.ocr & VBSEL != 0) {
            (0, false) => Ok(None),
            (VMSEL_PGA, false) if gain < 4 || gain < 6 && self.has_all_gains => {
                Ok(Some(f64::from(2 << gain)))
            }
            (VMSEL_PGA, false) if gain < 6 => {
                undefined("an operational amplifier's gain of 32 or 64, which version A lacks")
            }
            (0 | VMSEL_PGA, _) => refused(
                "the differential mode of an operational amplifier (OPAx_OCR VBSEL, PGA_GAIN)",
            ),
            _ => refused("a reserved value of OPAx_OCR's OPA_VMSEL"),
        }
    }
}

/// Move the outputs, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let (inputs, vcc) = cx.regs(|regs| {
        let inputs = regs.wiring.iter().flat_map(|wiring| {
            let connected = wiring.pads.iter().flatten().filter_map(|pad| pad.connected);
            wiring.pads[0].iter().map(|pad| pad.net).chain(connected)
        });
        (inputs.collect::<Vec<NetId>>(), regs.rails.vcc)
    });
    loop {
        let wake = cx.access(|regs, bus| {
            let mut wake = None;
            for which in 0..regs.amplifiers.len() {
                let next = regs.step(which, bus).unwrap_or_else(|fault| {
                    bus.fault(fault);
                    None
                });
                regs.drive(which, bus);
                wake = wake.into_iter().chain(next).min();
            }
            wake
        });
        if cx.regs(|regs| regs.is_on()) {
            let nets = inputs.iter().copied().chain([vcc]).map(|net| cx.changed(net));
            first(
                [cx.written(), cx.clock_changed()]
                    .into_iter()
                    .chain(wake.map(|cycle| cx.until(cycle)))
                    .chain(nets),
            )
            .await;
        } else {
            cx.written().await;
        }
    }
}

/// An amplifier. Voltages of the output are in microvolts.
#[derive(Clone, Copy, Default)]
struct Amplifier {
    /// Since when it is on.
    since: Option<Time>,
    /// Its output is on its pin.
    on_pin: bool,
    /// The output, once it has started.
    volts: Option<i64>,
    /// An input is at no known voltage.
    lost: bool,
    /// When the output will be at which voltage.
    moving: Option<(Time, i64)>,
    /// The first cycle at which the inputs show what the output did.
    seen_at: u64,
    /// What the output does to the inputs.
    feedback: Feedback,
    /// What the output's nets were last driven to: inside, on the pin with the
    /// feedback inside, and on each pin.
    driven: [Option<Drive>; 2 + MOST_PINS],
    /// What the crossings of [`Wiring::watch`] and of [`Wiring::supply`] watch
    /// for, in microvolts.
    watched: [Option<i64>; 2],
}

impl Amplifier {
    /// Forget what is known of the circuit, which changes at `cycle`.
    fn forget(&mut self, cycle: u64) {
        self.feedback = Feedback::default();
        self.seen_at = cycle + 1;
    }
}

/// The registers, and the amplifiers behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    rails: Rails,
    wiring: Arc<[Wiring]>,
    traits: Traits,
    own: Option<Own>,
    amplifiers: Vec<Amplifier>,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    fn is_on(&self) -> bool {
        self.amplifiers.iter().any(|amplifier| amplifier.since.is_some())
    }

    /// The output's range, in microvolts, and VCC, in volts.
    fn range(&self, cx: &BusCx) -> Result<([i64; 2], f64), PeripheralFault> {
        let Some(vcc) = cx.nets.voltage(self.rails.vcc, self.rails.gnd) else {
            return refused("an operational amplifier with no voltage known for VCC");
        };
        let (least, what) = self.traits.least_vcc;
        if vcc < least {
            return undefined(what);
        }
        let [low, high] = self.traits.headroom;
        Ok(([low, microvolts(vcc) - high], vcc))
    }

    /// Move the output of amplifier `which`, up to the cycle being processed.
    /// The next cycle at which it moves by itself.
    fn step(&mut self, which: usize, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let now = cx.cycle;
        let Some(since) = self.amplifiers[which].since else {
            self.watch(which, None, None, cx);
            return Ok(None);
        };
        let gain = self.gain()?;
        self.pins_check(which, gain, cx)?;
        let ready = since + self.traits.start_up;
        if cx.time() < ready {
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        let (range, vcc) = self.range(cx)?;
        let amplifier = &mut self.amplifiers[which];
        let Some(volts) = amplifier.volts else {
            amplifier.volts = Some(range[0]);
            amplifier.forget(now);
            return Ok(Some(amplifier.seen_at));
        };
        if let Some((at, target)) = amplifier.moving {
            if cx.time() < at {
                return Ok(Some(cx.clock.edge_at_or_after(at)));
            }
            (amplifier.volts, amplifier.moving) = (Some(target), None);
            amplifier.seen_at = now + 1;
        }
        if now < amplifier.seen_at {
            return Ok(Some(amplifier.seen_at));
        }

        let above = self.inputs(which, gain, vcc, cx)?;
        self.watch(which, Some(above.map_or(0, microvolts)), Some(microvolts(vcc)), cx);
        let amplifier = &mut self.amplifiers[which];
        let Some(above) = above else {
            amplifier.forget(now);
            return Ok(None);
        };
        let target = match gain {
            Some(gain) => microvolts(above * gain).clamp(range[0], range[1]),
            None => amplifier.feedback.target(volts, above, range),
        };
        // What is left of a microvolt cannot be driven.
        if (target - volts).abs() <= 1 {
            return Ok(None);
        }
        let lasting =
            Time::from_ps(((target - volts).abs() as f64 * self.traits.slew).ceil() as u64);
        let at = cx.time() + lasting;
        self.amplifiers[which].moving = Some((at, target));
        Ok(Some(cx.clock.edge_at_or_after(at)))
    }

    /// The pins that amplifier `which` is on.
    fn pads(&self, which: usize) -> [Pad; 3] {
        let selected = self.own.map_or([0; 3], |own| own.selected());
        std::array::from_fn(|place| self.wiring[which].pads[place][selected[place]])
    }

    /// The gain of the feedback inside the chip, if that is on.
    fn gain(&self) -> Result<Option<f64>, PeripheralFault> {
        self.own.as_ref().map_or(Ok(None), Own::gain)
    }

    /// Refuse a pin that is not in analog mode, or that SYSCFG does not
    /// connect: PY32F032 Reference Manual V0.3 section 16.1 and PY32L090
    /// Reference Manual V0.2 section 15.1.
    fn pins_check(
        &self,
        which: usize,
        gain: Option<f64>,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.own.is_none() {
            return Ok(());
        }
        let uses = [true, gain.is_none(), self.amplifiers[which].on_pin];
        for (Pad { port, pin, connected, .. }, _) in
            iter::zip(self.pads(which), uses).filter(|&(_, uses)| uses)
        {
            if cx.shared::<Shared>().inputs[&port].analog >> pin & 1 == 0 {
                return undefined("an operational amplifier on a pin that is not in analog mode");
            }
            if connected.is_some_and(|net| cx.nets.level(net) != Level::High) {
                return undefined(
                    "an operational amplifier on a pin whose bit in SYSCFG's Px_ANA2EN is clear",
                );
            }
        }
        Ok(())
    }

    /// The voltage of the positive input above the negative one, or with a
    /// `gain` inside the chip above ground, if it is known.
    fn inputs(
        &mut self,
        which: usize,
        gain: Option<f64>,
        vcc: f64,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        let [plus, minus, _] = self.pads(which).map(|pad| pad.net);
        let minus = if gain.is_some() { self.rails.gnd } else { minus };
        let volts = [plus, minus].map(|net| cx.nets.voltage(net, self.rails.gnd));
        let amplifier = &mut self.amplifiers[which];
        let was_lost = std::mem::replace(&mut amplifier.lost, volts.contains(&None));
        let [Some(high), Some(low)] = volts else {
            if amplifier.on_pin && !was_lost {
                let lost = iter::zip([plus, minus], volts).filter(|(_, volts)| volts.is_none());
                for (net, _) in lost {
                    cx.report(match cx.nets.level(net) {
                        Level::Floating => Finding::floating_input(net, cx.time(), BY),
                        _ => Finding::unknown_input(net, cx.time(), BY),
                    });
                }
            }
            return Ok(None);
        };
        // A microvolt is less than anything here is known to.
        if [high, low].iter().any(|volts| !(-1e-6..=vcc + 1e-6).contains(volts)) {
            return undefined("an operational amplifier with an input outside 0 V to VCC");
        }
        Ok(Some(high - low))
    }

    /// Have the crossings wake the function once the positive input is not at
    /// `above` over the negative one any more, or VCC not at `vcc`.
    fn watch(&mut self, which: usize, above: Option<i64>, vcc: Option<i64>, cx: &mut BusCx) {
        let [plus, minus, _] = self.pads(which).map(|pad| pad.net);
        let Wiring { watch, supply, .. } = self.wiring[which];
        let minus = if matches!(self.gain(), Ok(Some(_))) { self.rails.gnd } else { minus };
        let Rails { vcc: rail, gnd } = self.rails;
        let aims = [(watch, plus, minus, above, 2), (supply, rail, gnd, vcc, 10)];
        for (watched, (crossings, net, against, volts, aside)) in
            iter::zip(&mut self.amplifiers[which].watched, aims)
        {
            if *watched == volts {
                continue;
            }
            *watched = volts;
            for (crossing, aside) in iter::zip(crossings, [-aside, aside]) {
                match volts {
                    Some(volts) => {
                        let volts = Voltage::from_uv(volts + aside);
                        cx.crossing_aim(crossing, net, against, volts);
                    }
                    // What never changes.
                    None => cx.crossing_aim(crossing, gnd, gnd, Voltage::from_volts(1)),
                }
            }
        }
    }

    /// Drive the output of amplifier `which`, if it changed.
    fn drive(&mut self, which: usize, cx: &mut BusCx) {
        let is_pga = matches!(self.gain(), Ok(Some(_)));
        let selected = self.own.map_or(0, |own| own.selected()[2]);
        let needs_pin = self.own.is_some_and(|own| own.selects);
        let amplifier = &mut self.amplifiers[which];
        let output = match (amplifier.since, amplifier.volts) {
            (None, _) => Drive::HighZ,
            (_, None) => Drive::Unknown,
            (_, Some(volts)) => Drive::Voltage(Voltage::from_uv(volts)),
        };
        let inside = match (needs_pin && !amplifier.on_pin, amplifier.lost) {
            (true, _) => Drive::HighZ,
            (_, true) => Drive::Unknown,
            _ => output,
        };
        let pin = |uses: bool| if amplifier.on_pin && uses { output } else { Drive::HighZ };
        let wiring = &self.wiring[which];
        let outputs = wiring.outputs.iter().enumerate();
        let drives = [(Some(wiring.inside), inside), (wiring.pga_pin, pin(is_pga))]
            .into_iter()
            .chain(outputs.map(|(place, &out)| (Some(out), pin(!is_pga && place == selected))));
        for (driven, (driver, drive)) in iter::zip(&mut amplifier.driven, drives) {
            let Some(driver) = driver else { continue };
            if *driven != Some(drive) {
                *driven = Some(drive);
                cx.drive(driver, drive);
            }
        }
    }

    // ---- registers ----

    /// Switch amplifier `which` on or off, if it is not that already.
    fn switch(&mut self, which: usize, on: bool, cx: &BusCx) {
        let amplifier = &mut self.amplifiers[which];
        if on != amplifier.since.is_some() {
            let Amplifier { on_pin, driven, watched, .. } = *amplifier;
            let since = on.then(|| cx.time());
            *amplifier = Amplifier { since, on_pin, driven, watched, ..Amplifier::default() };
        }
    }

    /// Have the output of amplifier `which` on its pin or not.
    fn pin_connect(&mut self, which: usize, on: bool, cx: &BusCx) {
        let amplifier = &mut self.amplifiers[which];
        if on != amplifier.on_pin {
            amplifier.on_pin = on;
            amplifier.lost = false;
            amplifier.forget(cx.cycle);
        }
    }

    /// Tell the gate and the nets of a change of the registers.
    fn settle(&mut self, cx: &mut BusCx) {
        let hold = if self.is_on() {
            Hold::Unstoppable("stopping the clock of an operational amplifier that is on")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
        for which in 0..self.amplifiers.len() {
            self.drive(which, cx);
        }
    }

    /// Take a write of OPAx_OCR or OPAx_CR.
    fn own_write(
        &mut self,
        mut own: Own,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let [ocr_bits, cr_bits] = own.bits();
        match offset.wrapping_sub(own.place) {
            0 if value & !ocr_bits != 0 => return refused("a reserved bit of OPAx_OCR"),
            0 => {
                own.ocr = value;
                if self.is_on() {
                    own.gain()?;
                }
                let before = self.own.replace(own).expect("it has registers of its own");
                if (before.ocr ^ value) & (VMSEL | PGA_GAIN | EXTOSEL) != 0 {
                    self.circuit_change(cx);
                }
                self.pin_connect(0, value & EXTOEN != 0, cx);
            }
            reg::OWN_CR if value & !cr_bits != 0 => return refused("a reserved bit of OPAx_CR"),
            reg::OWN_CR => {
                own.cr = value;
                if value & OWN_EN != 0 {
                    own.gain()?;
                }
                let before = self.own.replace(own).expect("it has registers of its own");
                if (before.cr ^ value) & (VINPSEL | VINMSEL) != 0 {
                    self.circuit_change(cx);
                }
                self.switch(0, value & OWN_EN != 0, cx);
            }
            _ => return Err(self.names.no_model(offset)),
        }
        self.settle(cx);
        Ok(())
    }

    /// Start over with what is known of the circuit, as the registers changed
    /// it.
    fn circuit_change(&mut self, cx: &mut BusCx) {
        self.watch(0, None, None, cx);
        self.amplifiers[0].forget(cx.cycle);
        self.amplifiers[0].lost = false;
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(own) = self.own {
            return self.own_write(own, offset, value, cx);
        }
        let bits = match offset {
            reg::CR0 => OEN,
            reg::CR1 => EN,
            _ => return Err(self.names.no_model(offset)),
        };
        if self.amplifiers.len() < 3 && value & bits[2] != 0 {
            return refused("OPA3, which the chip lacks");
        }
        if value & !(bits[0] | bits[1] | bits[2]) != 0 {
            return refused("a reserved bit of an OPA register");
        }
        for (which, bit) in (0..self.amplifiers.len()).zip(bits) {
            let set = value & bit != 0;
            if offset == reg::CR0 {
                self.pin_connect(which, set, cx);
            } else {
                self.switch(which, set, cx);
            }
        }
        self.settle(cx);
        Ok(())
    }

    /// The register of an access, unless it is refused.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the operational amplifiers with their clock disabled in RCC_APBENR1");
        }
        if size != Size::Word {
            return refused("a byte or half-word access to an OPA register");
        }
        Ok(addr - self.base)
    }
}

fn microvolts(volts: f64) -> i64 {
    (volts * 1e6).round() as i64
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let bits = |bits: [u32; 3], is_set: fn(&Amplifier) -> bool| {
            let set = iter::zip(&self.amplifiers, bits).filter(|(amplifier, _)| is_set(amplifier));
            set.fold(0, |all, (_, bit)| all | bit)
        };
        let offset = self.access_check(addr, size, cx)?;
        if let Some(own) = self.own {
            return match offset.wrapping_sub(own.place) {
                0 => Ok(own.ocr),
                reg::OWN_CR => Ok(own.cr),
                _ => Err(self.names.no_model(offset)),
            };
        }
        match offset {
            reg::CR0 => Ok(bits(OEN, |amplifier| amplifier.on_pin)),
            reg::CR1 => Ok(bits(EN, |amplifier| amplifier.since.is_some())),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.register_write(offset, value, cx)
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.is_on() {
            return undefined("Stop mode with an operational amplifier on");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, _: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let first = self.own.map_or(reg::CR0, |own| own.place);
        for register in [first + reg::OWN_CR, first] {
            self.register_write(register, 0, cx)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
