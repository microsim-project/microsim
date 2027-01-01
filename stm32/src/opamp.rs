//! The operational amplifiers OPAMP1 and OPAMP2 of the STM32U5: RM0456 rev 7
//! chapter 38, with the limits of DS14216 rev 5 table 119. The STM32U535 and
//! STM32U545 have OPAMP1 only (section 38.1).
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes when an input, a supply or the settings
//! change, and when an output has got to where it goes.
//!
//! OPAMPx_CSR selects the inputs (table 363). The positive one is PA0 or PA6,
//! or with VP_SEL the amplifier's own channel of the DAC inside the chip.
//! OPAMODE selects what the negative one is on:
//!
//! - the output itself, as a follower
//! - the middle of the resistors of the programmable gain, R2 from the output
//!   and R1 from ground, for a gain of 2, 4, 8 or 16. With VM_SEL 00 or 01, the
//!   middle is on a pin too, where a circuit outside changes the gain.
//! - a pin, with the circuit between it and the output outside the chip. How
//!   that settles is that of [`Feedback`].
//!
//! The pin is PA1 or PA7 with VM_SEL 00, and with 01 the dedicated one that the
//! packages with the most pins have. That is no GPIO, and has no analog switch.
//!
//! The output drives PA3 or PB0, whose voltage ADC1 converts as its channel 8
//! or 15, and ADC4 the latter as its channel 18. It gets
//! to within 100 mV of either supply, or 50 mV in low-power mode, which is what
//! DS14216 has for the largest load. More than the current that it may drive is
//! a finding. The pins have to be in analog mode (section 38.3.2), and an input
//! whose voltage nobody knows is a finding, with which the output stays where
//! it is.
//!
//! The output moves at the slew rate, SR, that OPALPM and OPAHSM have, and then
//! settles with the bandwidth, which is GBW divided by the gain. Its net goes
//! to the new voltage at once when it has settled to 50 µV. Where an input
//! inside the chip's feedback changes before that, it goes as far as it has
//! got. The offset is 0, its middle, and the gain and the rejection ratios are
//! those of an ideal amplifier.
//!
//! The output is unknown until the longest tWAKEUP after OPAEN, as another chip
//! may take that long and nothing in the registers tells. The model counts from
//! the end of a calibration too.
// TODO: measure on hardware how long the output takes after a calibration, and
// how near it gets to the supplies without a load.
//!
//! # Calibration
//!
//! With CALON and USERTRIM, CALOUT is set from the right trimming value up, for
//! the pair of transistors that CALSEL selects and the mode that OPALPM does.
//! It has that 1 ms after a change of any of these, and its last value until
//! then (section 38.3.5). The output is unknown meanwhile. The chip comes
//! trimmed, and OPAMPx_OTR and OPAMPx_LPOTR have those values after a reset.
//! With USERTRIM, a value next to the right one does as well, as it is within
//! the 1.5 mV that a calibration is good for.
// TODO: measure on hardware in which direction CALOUT changes with CALSEL set.
// ST's HAL adds one to a value with which CALOUT is set, and not to one with
// which it is clear, as if that were the other way round than with CALSEL clear.
//!
//! The analog switches of the pins do not work on VDDA or on the booster on the
//! STM32U535 and STM32U545 (ES0587 rev 6 section 2.9.1). An amplifier that has
//! started while SYSCFG_CFGR1 does not have ANASWVDD set and BOOSTEN clear is a
//! finding there. On the others, it is one with VDDA below 2.4 V and both clear
//! (section 15.3.2, table 132).
//!
//! Closing the clock's gate in RCC stops accesses, not the amplifier (section
//! 38.3.1). It works on in Stop 0 to Stop 2 (table 365).
//!
//! # Not modelled, and a fault
//!
//! - VM_SEL 01 on a package without the pin for it, and 1x without feedback
//!   inside the chip, which leaves the input open
//! - an amplifier that is on without OPA_RANGE, whose 0 is reserved. The bit is
//!   in OPAMP1_CSR for both.
//! - a change of OPALPM while the amplifier is on, but in a calibration, whose
//!   procedure has one
//! - a calibration with OPAHSM, with the programmable gain, or without USERTRIM
//! - USERTRIM with another trimming than the chip's
//! - an amplifier that is on with VDDA isolated (PWR_SVMCR's ASV clear) or
//!   below 1.6 V, or with an input outside 0 V to VDDA
//! - a capacitor on the negative input, such as that of a filter, which the
//!   nets do not solve
//! - Stop 3 with the amplifier on. Table 365 has it disabled there, and does
//!   not say whether it starts again by itself.

use std::f64::consts::TAU;
use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};

use crate::amplifier::Feedback;
use crate::dac::u5::OUTPUTS;
use crate::gate::Gate;
use crate::limits::longest;
use crate::pwr::u5::ASV_SET;
use crate::pwr::u5::stop::STOP_2;
use crate::syscfg::u5::{ANASWVDD, BOOSTEN};
use crate::trustzone::aware::is_switch_blocked;
use crate::u5::{self, Line};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, adc, gpio,
};

/// Offsets of the registers from OPAMP1_CSR or OPAMP2_CSR: section 38.5.
pub mod reg {
    pub const CSR: u32 = 0x00;
    pub const OTR: u32 = 0x04;
    pub const LPOTR: u32 = 0x08;
    /// From the registers of OPAMP1 to those of OPAMP2.
    pub const SECOND: u32 = 0x10;
}

// OPAMPx_CSR, sections 38.5.1 and 38.5.4.
const OPAEN: u32 = 1 << 0;
const OPALPM: u32 = 1 << 1;
const OPAMODE: u32 = 0b11 << 2;
const PGA_GAIN: u32 = 0b11 << 4;
const VM_SEL: u32 = 0b11 << 8;
const VP_SEL: u32 = 1 << 10;
const CALON: u32 = 1 << 12;
const CALSEL: u32 = 1 << 13;
const USERTRIM: u32 = 1 << 14;
const CALOUT: u32 = 1 << 15;
const OPAHSM: u32 = 1 << 30;
/// In OPAMP1_CSR, for both.
const OPA_RANGE: u32 = 1 << 31;
const WRITABLE: u32 =
    OPAEN | OPALPM | OPAMODE | PGA_GAIN | VM_SEL | VP_SEL | CALON | CALSEL | USERTRIM | OPAHSM;

/// A trimming value, as TRIMOFFSETN has it. TRIMOFFSETP is 8 bits further up.
const TRIM: u32 = 0x1F;

/// The registers, with the reset values of section 38.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "OPAMP1_CSR", offset: reg::CSR, reset: Some(0) },
    ModelledRegister { name: "OPAMP1_OTR", offset: reg::OTR, reset: None },
    ModelledRegister { name: "OPAMP1_LPOTR", offset: reg::LPOTR, reset: None },
];

/// Those of a chip with both amplifiers too. Section 38.5.4 calls the first
/// OPAMP2_CRS, and the rest of the chapter OPAMP2_CSR.
pub const SECOND_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "OPAMP2_CSR", offset: reg::SECOND + reg::CSR, reset: Some(0) },
    ModelledRegister { name: "OPAMP2_OTR", offset: reg::SECOND + reg::OTR, reset: None },
    ModelledRegister { name: "OPAMP2_LPOTR", offset: reg::SECOND + reg::LPOTR, reset: None },
];

/// The variant of the peripheral with both amplifiers.
const BOTH: &str = "two";

/// What differs between the two.
struct Traits {
    /// OPAMPx_OTR and OPAMPx_LPOTR as this chip comes. Neither is in a
    /// document, as they differ from chip to chip.
    trims: [u32; 2],
    /// The additional functions of the pins of the positive input, the negative
    /// input and the output: table 363.
    pins: [&'static str; 3],
    /// That of the dedicated pin of the negative input, as the packages with it
    /// have it.
    dedicated: &'static str,
    /// The channel of the DAC, from 0.
    dac: usize,
}

const TRAITS: [Traits; 2] = [
    Traits {
        trims: [0x110E, 0x0D13],
        pins: ["OPAMP1_VINP", "OPAMP1_VINM", "OPAMP1_VOUT"],
        dedicated: "OPAMP1_VINM1",
        dac: 0,
    },
    Traits {
        trims: [0x0F12, 0x140B],
        pins: ["OPAMP2_VINP", "OPAMP2_VINM", "OPAMP2_VOUT"],
        dedicated: "OPAMP2_VINM1",
        dac: 1,
    },
];

/// The gain by PGA_GAIN, and the resistance of R1 and R2 in parallel: 80 and
/// 80, 40 and 120, 20 and 140, and 10 and 150 kΩ.
const GAINS: [f64; 4] = [2.0, 4.0, 8.0, 16.0];
const NETWORKS: [f64; 4] = [40_000.0, 30_000.0, 17_500.0, 9_375.0];

/// The least VDDA, in volts.
const LEAST_VDDA: f64 = 1.6;
/// VOLSAT, and how far VOHSAT is from VDDA, in microvolts, in normal and in
/// low-power mode.
const SATURATION: [i64; 2] = [100_000, 50_000];
/// ILOAD and ILOAD_PGA, in amperes, in normal and in low-power mode.
const LOADS: [[f64; 2]; 2] = [[500e-6, 100e-6], [450e-6, 50e-6]];

/// "The CALOUT flag needs up to 1 ms after the trimming value is changed to
/// become steady" (section 38.3.5).
const TRIMMING: Time = Time::from_ms(1);

/// How near the output has to be to where it goes, in volts.
const SETTLED: f64 = 50e-6;

/// The symbols of the parameters in normal and in low-power mode, and with
/// OPAHSM those of the slew rate.
const WAKE_UP: [&str; 2] = ["tWAKEUP(N)", "tWAKEUP(LP)"];
const BANDWIDTH: [&str; 2] = ["GBW(N)", "GBW(LP)"];
const SLEW: [[&str; 2]; 2] = [["1/SR(N)", "1/SR(LP)"], ["1/SR(N,HS)", "1/SR(LP,HS)"]];

/// What reads of the inputs are reported as.
const BY: &str = "an operational amplifier's input";

const SWITCHES: &str = "an OPAMP, whose I/O analog switches do not work without ANASWVDD set \
                        and BOOSTEN clear in SYSCFG_CFGR1 (ES0587 rev 6 section 2.9.1)";
/// RM0456 rev 7 table 132, on the other chips.
const LOW_VDDA: &str = "an OPAMP with VDDA below 2.4 V and ANASWVDD and BOOSTEN clear";

/// The output on its pin, which may carry `most` amperes. DS14216 does not give
/// its resistance, for which the feedback of a real one makes up.
const fn output(most: f64) -> Electrical {
    Electrical { low: 1.0, high: 1.0, max_sink: most, max_source: most, ..Electrical::PLACEHOLDER }
}

/// The drivers of an amplifier: its output, by [`LOADS`], and the resistors of
/// the programmable gain on the pin of the negative input and on the dedicated
/// one, by PGA_GAIN.
const DRIVERS: usize = 12;

/// Add the amplifiers.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let count = if description.variant.as_deref() == Some(BOTH) { 2 } else { 1 };
    let amplifiers = TRAITS[..count].iter().map(|traits| Amplifier {
        wiring: Wiring::new(traits, chip, cx).map(Arc::new),
        csr: 0,
        factory: traits.trims,
        trims: traits.trims,
        since: None,
        volts: None,
        moving: None,
        is_lost: false,
        feedback: Feedback::default(),
        seen_at: 0,
        has_warned: false,
        trimmed_at: Time::ZERO,
        was_calibrated: false,
        driven: [None; DRIVERS],
        watched: [None; 2],
    });
    let amplifiers = amplifiers.collect();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        range: 0,
        amplifiers,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A pin: its net, and its port and number there.
#[derive(Clone, Copy)]
struct Pin {
    net: NetId,
    pad: (char, usize),
}

/// What an amplifier is connected to, on a chip with rails and its pins.
struct Wiring {
    plus: Pin,
    minus: Pin,
    /// The dedicated pin of the negative input, if the package has it.
    dedicated: Option<NetId>,
    out: Pin,
    /// Its channel of the DAC.
    dac: NetId,
    /// See [`DRIVERS`], of which the last four are for the dedicated pin.
    drivers: Vec<DriverId>,
    gnd: NetId,
    vdda: NetId,
    /// Two that see the positive input move, and two that see VDDA do.
    watch: [[InputId; 2]; 2],
    /// ASV of PWR, and ANASWVDD and BOOSTEN of SYSCFG.
    asv: NetId,
    switches: [NetId; 2],
    /// In normal and in low-power mode.
    wake_up: [Time; 2],
    /// In hertz.
    bandwidth: [f64; 2],
    /// By OPAHSM and OPALPM, in seconds for a volt.
    slew: [[f64; 2]; 2],
}

impl Wiring {
    fn new(traits: &Traits, chip: &Description, cx: &mut Context) -> Option<Wiring> {
        let rails = cx.sim.rails(cx.sim.component())?;
        let mut pin = |signal: &str| {
            let pad = chip.pad_of(signal)?;
            Some(Pin { net: cx.pin(pad), pad: gpio(pad).expect("a GPIO") })
        };
        let [plus, minus, out] = traits.pins.map(&mut pin);
        let (plus, minus, out) = (plus?, minus?, out?);
        let dedicated = chip.pad_of(traits.dedicated).map(|pad| cx.pin_of_part(pad));
        let outputs = LOADS.into_iter().flatten().map(|most| (out.net, output(most)));
        let networks = [Some(minus.net), dedicated].into_iter().flatten().flat_map(|net| {
            NETWORKS
                .map(|ohms| (net, Electrical { low: ohms, high: ohms, ..Electrical::PLACEHOLDER }))
        });
        let drivers: Vec<DriverId> = outputs
            .chain(networks)
            .map(|(net, electrical)| cx.sim.driver_add(net, electrical))
            .collect();
        let (gnd, vdda) = (rails.gnd, cx.vdda.unwrap_or(rails.vcc));
        let mut crossing = || cx.sim.nets_mut().crossing_add_movable(gnd, gnd, 1.0, Time::ZERO);
        let watch = [[crossing(), crossing()], [crossing(), crossing()]];
        Some(Wiring {
            plus,
            minus,
            dedicated,
            out,
            dac: cx.signal(OUTPUTS[traits.dac]),
            drivers,
            gnd,
            vdda,
            watch,
            asv: cx.signal(ASV_SET),
            switches: [ANASWVDD, BOOSTEN].map(|name| cx.signal(name)),
            wake_up: WAKE_UP.map(|symbol| longest(chip, symbol)),
            bandwidth: BANDWIDTH.map(|symbol| cx.frequency(symbol).as_hz() as f64),
            slew: SLEW.map(|symbols| symbols.map(|symbol| seconds(cx.time(symbol)))),
        })
    }
}

fn seconds(time: Time) -> f64 {
    time.as_ps() as f64 * 1e-12
}

fn microvolts(volts: f64) -> i64 {
    (volts * 1e6).round() as i64
}

/// Move the output, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            let steps = regs.amplifiers.iter_mut().map(|amplifier| {
                let wake = amplifier.step(bus).unwrap_or_else(|fault| {
                    bus.fault(fault);
                    None
                });
                amplifier.drive(bus);
                wake
            });
            steps.collect::<Vec<_>>().into_iter().flatten().min()
        });
        let nets = cx.regs(|regs| {
            let nets = regs.amplifiers.iter().filter_map(|amplifier| {
                let wiring = amplifier.wiring.as_ref().filter(|_| amplifier.since.is_some())?;
                let [on_vdd, booster] = wiring.switches;
                Some([amplifier.plus(wiring), wiring.vdda, wiring.asv, on_vdd, booster])
            });
            nets.flatten().collect::<Vec<_>>()
        });
        let nets = nets.into_iter().map(|net| cx.changed(net));
        let wake = wake.map(|cycle| cx.until(cycle));
        first([cx.written(), cx.clock_changed()].into_iter().chain(wake).chain(nets)).await;
    }
}

/// A move of the output, which slews and then settles. In volts and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Move {
    since: Time,
    from: f64,
    to: f64,
    /// The time for a volt.
    slew: f64,
    /// The time constant of the bandwidth.
    tau: f64,
}

impl Move {
    /// How far the output has to go, and how much of that it settles, as it
    /// would do that faster than it slews.
    fn steps(&self) -> (f64, f64) {
        let step = (self.to - self.from).abs();
        (step, step.min(self.tau / self.slew))
    }

    /// When the output has settled.
    fn ends(&self) -> Time {
        let (step, settling) = self.steps();
        let slewing = (step - settling) * self.slew;
        let lasting = slewing + self.tau * (settling / SETTLED).ln().max(0.0);
        self.since + Time::from_ps((lasting * 1e12).ceil() as u64)
    }

    /// Where the output is at `time`.
    fn volts_at(&self, time: Time) -> f64 {
        if time >= self.ends() {
            return self.to;
        }
        let (step, settling) = self.steps();
        let passed = seconds(time - self.since);
        let slewing = (step - settling) * self.slew;
        let left = if passed < slewing {
            step - passed / self.slew
        } else {
            settling * ((slewing - passed) / self.tau).exp()
        };
        self.to - left.copysign(self.to - self.from)
    }
}

/// The registers, and the amplifiers behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// OPA_RANGE of OPAMP1_CSR.
    range: u32,
    amplifiers: Vec<Amplifier>,
}

/// One of the amplifiers.
#[derive(Clone)]
struct Amplifier {
    wiring: Option<Arc<Wiring>>,
    /// OPAMPx_CSR, but for CALOUT and OPA_RANGE.
    csr: u32,
    /// OPAMPx_OTR and OPAMPx_LPOTR, and as the chip comes.
    trims: [u32; 2],
    factory: [u32; 2],
    /// Since when it amplifies, or since when it is calibrated.
    since: Option<Time>,
    /// The output, once it has started, and where it goes.
    volts: Option<f64>,
    moving: Option<Move>,
    /// An input is at no known voltage.
    is_lost: bool,
    /// What a circuit outside does, and the first cycle at which the inputs
    /// show what the output did.
    feedback: Feedback,
    seen_at: u64,
    /// The analog switches have been reported.
    has_warned: bool,
    /// When what CALOUT depends on last changed, and what it was before that.
    trimmed_at: Time,
    was_calibrated: bool,
    /// What the drivers last drove.
    driven: [Option<Drive>; DRIVERS],
    /// What the crossings of [`Wiring::watch`] watch for: a voltage above
    /// another net, in microvolts.
    watched: [Option<(NetId, NetId, i64)>; 2],
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// What the negative input is on.
#[derive(Clone, Copy, PartialEq)]
enum Minus {
    /// The output, divided by this gain inside the chip.
    Inside(f64),
    /// The pin, on which the resistors for this PGA_GAIN may be too.
    Pin(Option<usize>),
    /// The same for the dedicated pin.
    Dedicated(Option<usize>),
}

/// What the negative input is on with `csr`.
fn minus(csr: u32) -> Result<Minus, PeripheralFault> {
    let gain = ((csr & PGA_GAIN) >> 4) as usize;
    let is_programmable = match (csr & OPAMODE) >> 2 {
        0b11 => return Ok(Minus::Inside(1.0)),
        mode => mode == 0b10,
    };
    match (csr & VM_SEL) >> 8 {
        0b00 => Ok(Minus::Pin(is_programmable.then_some(gain))),
        0b01 => Ok(Minus::Dedicated(is_programmable.then_some(gain))),
        _ if is_programmable => Ok(Minus::Inside(GAINS[gain])),
        _ => undefined("an OPAMP without PGA and with VM_SEL 1x, which leaves its input open"),
    }
}

impl Amplifier {
    fn wiring(&self) -> Arc<Wiring> {
        self.wiring.clone().expect("OPAEN needs it")
    }

    /// 0 in normal mode, and 1 in low-power mode.
    fn mode(&self) -> usize {
        usize::from(self.csr & OPALPM != 0)
    }

    fn is_calibrating(&self) -> bool {
        self.csr & (OPAEN | CALON) == OPAEN | CALON
    }

    /// The net of the positive input.
    fn plus(&self, wiring: &Wiring) -> NetId {
        if self.csr & VP_SEL != 0 { wiring.dac } else { wiring.plus.net }
    }

    /// Move the output, up to the cycle being processed. The next cycle at
    /// which it moves by itself.
    fn step(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(since) = self.since else {
            self.watch([None; 2], cx);
            return Ok(None);
        };
        let ready = since + self.wiring().wake_up[self.mode()];
        if cx.time() < ready {
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        let vdda = self.supply_check(cx)?;
        if self.is_calibrating() {
            return Ok(None);
        }
        let minus = minus(self.csr)?;
        self.pins_check(minus, cx)?;
        let near = SATURATION[self.mode()];
        let range = [near, microvolts(vdda) - near];
        match minus {
            Minus::Inside(gain) => self.inside_follow(gain, range, vdda, cx),
            Minus::Pin(_) => self.outside_follow(self.wiring().minus.net, range, vdda, cx),
            Minus::Dedicated(_) => {
                let net = self.wiring().dedicated.expect("the settings have been checked");
                self.outside_follow(net, range, vdda, cx)
            }
        }
    }

    /// Move the output by the feedback inside the chip, which has it at `gain`
    /// times the positive input.
    fn inside_follow(
        &mut self,
        gain: f64,
        range: [i64; 2],
        vdda: f64,
        cx: &mut BusCx,
    ) -> Result<Option<u64>, PeripheralFault> {
        let wiring = self.wiring();
        let plus = self.plus(&wiring);
        let [volts] = self.inputs([plus], vdda, cx)?;
        let above = volts.map_or(0, microvolts);
        self.watch([Some((plus, wiring.gnd, above)), Some(supply(&wiring, vdda))], cx);
        let now = cx.time();
        if let Some(volts) = volts {
            let [lowest, highest] = range.map(|end| end as f64 * 1e-6);
            let target = (volts * gain).clamp(lowest, highest);
            // tWAKEUP is until the output of a follower is there.
            let start = if gain > 1.0 { lowest } else { target };
            let from = self.moving.map_or(self.volts, |it| Some(it.volts_at(now)));
            let goal = self.moving.map_or(self.volts, |it| Some(it.to));
            if goal.is_none_or(|goal| (goal - target).abs() > 1e-6) {
                let from = from.unwrap_or(start);
                self.volts = Some(from);
                self.moving = Some(self.motion(now, from, target, gain));
            }
        }
        Ok(self.arrive(cx))
    }

    /// Move the output by what a circuit outside does to the inputs, of which
    /// the negative one is `minus`.
    fn outside_follow(
        &mut self,
        minus: NetId,
        range: [i64; 2],
        vdda: f64,
        cx: &mut BusCx,
    ) -> Result<Option<u64>, PeripheralFault> {
        let wiring = self.wiring();
        if self.volts.is_none() {
            self.volts = Some(range[0] as f64 * 1e-6);
            self.seen_at = cx.cycle + 1;
        }
        // How the inputs move says something once the output is at rest.
        if self.moving.is_some() {
            if let Some(ends) = self.arrive(cx) {
                return Ok(Some(ends));
            }
            self.seen_at = cx.cycle + 1;
        }
        if cx.cycle < self.seen_at {
            return Ok(Some(self.seen_at));
        }
        let plus = self.plus(&wiring);
        let inputs = self.inputs([plus, minus], vdda, cx)?;
        let above = if let [Some(plus), Some(minus)] = inputs { Some(plus - minus) } else { None };
        let aim = (plus, minus, above.map_or(0, microvolts));
        self.watch([Some(aim), Some(supply(&wiring, vdda))], cx);
        let Some(above) = above else {
            return Ok(None);
        };
        let volts = microvolts(self.volts.expect("it has started"));
        let target = self.feedback.target(volts, above, range);
        // What is left of a microvolt cannot be driven.
        if (target - volts).abs() <= 1 {
            return Ok(None);
        }
        // The feedback divides the output by the gain. What it does is not
        // known in the first step, which is small.
        let gain = self.feedback.gain().filter(|&gain| gain < 0.0).map_or(1.0, |it| -1.0 / it);
        let [from, to] = [volts, target].map(|volts| volts as f64 * 1e-6);
        self.moving = Some(self.motion(cx.time(), from, to, gain));
        Ok(self.arrive(cx))
    }

    /// A move that starts at `since`, with a gain of `gain`.
    fn motion(&self, since: Time, from: f64, to: f64, gain: f64) -> Move {
        let wiring = self.wiring();
        let slew = wiring.slew[usize::from(self.csr & OPAHSM != 0)][self.mode()];
        let tau = gain / (TAU * wiring.bandwidth[self.mode()]);
        Move { since, from, to, slew, tau }
    }

    /// End the output's move if its time is over. Otherwise the cycle at which
    /// it is.
    fn arrive(&mut self, cx: &BusCx) -> Option<u64> {
        let moving = self.moving?;
        let ends = cx.clock.edge_at_or_after(moving.ends());
        if cx.cycle < ends {
            return Some(ends);
        }
        (self.volts, self.moving) = (Some(moving.to), None);
        None
    }

    /// The voltages of the inputs, unless one is not known, which is a finding.
    fn inputs<const N: usize>(
        &mut self,
        nets: [NetId; N],
        vdda: f64,
        cx: &mut BusCx,
    ) -> Result<[Option<f64>; N], PeripheralFault> {
        let gnd = self.wiring().gnd;
        let volts = nets.map(|net| cx.nets.voltage(net, gnd));
        let was_lost = std::mem::replace(&mut self.is_lost, volts.contains(&None));
        for (net, _) in iter::zip(nets, volts).filter(|(_, volts)| volts.is_none() && !was_lost) {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        // A microvolt is less than anything here is known to.
        if volts.iter().flatten().any(|volts| !(-1e-6..=vdda + 1e-6).contains(volts)) {
            return undefined("an input of an OPAMP outside 0 V to VDDA");
        }
        Ok(volts)
    }

    /// Have the crossings wake the function once a net is not at the voltage
    /// above another that `aims` has.
    fn watch(&mut self, aims: [Option<(NetId, NetId, i64)>; 2], cx: &mut BusCx) {
        let Some(wiring) = self.wiring.clone() else { return };
        for ((watched, crossings), aim) in
            iter::zip(iter::zip(&mut self.watched, wiring.watch), aims)
        {
            if *watched == aim {
                continue;
            }
            *watched = aim;
            for (crossing, aside) in iter::zip(crossings, [-2, 2]) {
                // What never changes, without an aim.
                let (net, against, volts) =
                    aim.unwrap_or((wiring.gnd, wiring.gnd, 1_000_000 - aside));
                cx.crossing_aim(crossing, net, against, Voltage::from_uv(volts + aside));
            }
        }
    }

    /// VDDA, which has to be there, in volts, with the analog switches on VDD.
    fn supply_check(&mut self, cx: &mut BusCx) -> Result<f64, PeripheralFault> {
        let wiring = self.wiring();
        let is_high = |net| cx.nets.level(net) == Level::High;
        if !is_high(wiring.asv) {
            return undefined("an OPAMP on with VDDA isolated (ASV in PWR_SVMCR clear)");
        }
        let [on_vdd, booster] = wiring.switches.map(is_high);
        let vdda = match cx.nets.voltage(wiring.vdda, wiring.gnd) {
            Some(volts) if volts < LEAST_VDDA => {
                return undefined("an OPAMP on with VDDA below 1.6 V");
            }
            Some(volts) => volts,
            None => return refused("an OPAMP with no voltage known for VDDA"),
        };
        let has_erratum = u5::line(cx) == Line::U545;
        let works = match has_erratum {
            true => on_vdd && !booster,
            false => on_vdd || booster || vdda >= 2.4,
        };
        if !works && !self.has_warned {
            match has_erratum {
                true => cx.report(Finding::erratum(cx.time(), SWITCHES)),
                false => adc::hasty(LOW_VDDA, cx),
            }
        }
        self.has_warned = !works;
        Ok(vdda)
    }

    /// The pins that are used have to be in analog mode.
    fn pins_check(&self, minus: Minus, cx: &BusCx) -> Result<(), PeripheralFault> {
        let wiring = self.wiring();
        let plus = (self.csr & VP_SEL == 0).then_some(wiring.plus);
        let minus = matches!(minus, Minus::Pin(_)).then_some(wiring.minus);
        let shared = cx.shared::<Shared>();
        let is_analog = |Pin { pad: (port, pin), .. }| shared.inputs[&port].analog >> pin & 1 != 0;
        if ![plus, minus, Some(wiring.out)].into_iter().flatten().all(is_analog) {
            return undefined("an OPAMP on a pin that is not in analog mode (GPIOx_MODER)");
        }
        // Table 13 has its inputs alone.
        let is_blocked = |Pin { pad, .. }| is_switch_blocked(pad, "OPAMP", shared);
        if [plus, minus].into_iter().flatten().any(is_blocked) {
            return undefined(
                "an OPAMP, which is not secure, on a secure pin, whose switch stays open",
            );
        }
        Ok(())
    }

    /// Drive the output, and the resistors on the pin of the negative input.
    fn drive(&mut self, cx: &mut BusCx) {
        let Some(wiring) = self.wiring.clone() else { return };
        let mut drives = [Drive::HighZ; DRIVERS];
        if self.since.is_some() {
            let volts = |volts: f64| Drive::Voltage(Voltage::from_uv(microvolts(volts)));
            let is_programmable = (self.csr & OPAMODE) >> 2 == 0b10;
            let load = 2 * usize::from(is_programmable) + self.mode();
            // In a calibration, section 38.3 has the output disconnected, and
            // table 364 has it analog.
            drives[load] = self.volts.map_or(Drive::Unknown, volts);
            let network = match minus(self.csr) {
                Ok(Minus::Pin(Some(gain))) => Some((4, gain)),
                Ok(Minus::Dedicated(Some(gain))) => Some((8, gain)),
                _ => None,
            };
            if let (Some(out), Some((first, gain))) = (self.volts, network) {
                drives[first + gain] = volts(out / GAINS[gain]);
            }
        }
        let changed = iter::zip(&mut self.driven, drives).zip(&wiring.drivers);
        for ((driven, drive), driver) in changed {
            if *driven != Some(drive) {
                *driven = Some(drive);
                cx.drive(*driver, drive);
            }
        }
    }

    /// What the amplifier needs of `csr` and `trims` while it is on.
    fn settings_check(&self, csr: u32, trims: [u32; 2]) -> Result<(), PeripheralFault> {
        if self.wiring.is_none() {
            return refused("an OPAMP on a chip without rails or without its pins");
        }
        if csr & CALON != 0 {
            return match csr {
                _ if csr & OPAHSM != 0 => undefined("a calibration of an OPAMP with OPAHSM set"),
                _ if (csr & OPAMODE) >> 2 == 0b10 => {
                    undefined("a calibration of an OPAMP with its PGA enabled")
                }
                _ if csr & USERTRIM == 0 => {
                    refused("a calibration of an OPAMP with its factory trimming (USERTRIM clear)")
                }
                _ => Ok(()),
            };
        }
        let mode = usize::from(csr & OPALPM != 0);
        let is_near = |shift: u32| {
            let [set, right] = [trims, self.factory].map(|trims| trims[mode] >> shift & TRIM);
            set.abs_diff(right) <= 1
        };
        if csr & USERTRIM != 0 && !(is_near(0) && is_near(8)) {
            return refused("an OPAMP with a user trimming that is not its calibration's");
        }
        let has_dedicated = self.wiring().dedicated.is_some();
        if matches!(minus(csr)?, Minus::Dedicated(_)) && !has_dedicated {
            return refused("the dedicated input of an OPAMP, for which the package has no pin");
        }
        Ok(())
    }

    /// Take `csr` and `trims`, if the amplifier can do with them.
    fn settings_set(
        &mut self,
        csr: u32,
        trims: [u32; 2],
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let was_on = self.csr & OPAEN != 0;
        let is_on = csr & OPAEN != 0;
        if is_on {
            self.settings_check(csr, trims)?;
            let has_changed = (self.csr ^ csr) & OPALPM != 0;
            if was_on && has_changed && !(self.is_calibrating() && csr & CALON != 0) {
                return undefined("a change of an OPAMP's OPALPM while it is on");
            }
        }
        // What CALOUT was so far.
        let now = cx.time();
        let of_calibration = OPAEN | OPALPM | CALON | CALSEL;
        if (self.csr ^ csr) & of_calibration != 0 || self.trims != trims {
            (self.was_calibrated, self.trimmed_at) = (self.calout(now), now);
        }
        if (self.csr ^ csr) & (OPAEN | CALON) != 0 {
            self.since = is_on.then_some(now);
            (self.volts, self.moving) = (None, None);
            (self.is_lost, self.has_warned) = (false, false);
        }
        if self.csr != csr {
            self.feedback = Feedback::default();
        }
        (self.csr, self.trims) = (csr, trims);
        Ok(())
    }

    /// CALOUT at `now`: whether the trimming value is the right one, or higher,
    /// once that is steady.
    fn calout(&self, now: Time) -> bool {
        if !self.is_calibrating() {
            return false;
        }
        if now < self.trimmed_at + TRIMMING {
            return self.was_calibrated;
        }
        let shift = if self.csr & CALSEL != 0 { 8 } else { 0 };
        let [set, right] =
            [self.trims, self.factory].map(|trims| trims[self.mode()] >> shift & TRIM);
        set >= right
    }
}

/// VDDA above ground, as the crossings watch it.
fn supply(wiring: &Wiring, vdda: f64) -> (NetId, NetId, i64) {
    (wiring.vdda, wiring.gnd, microvolts(vdda))
}

impl Regs {
    /// The amplifier whose register is at `addr`, and the register's offset in
    /// [`reg`].
    fn place(
        &self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(usize, u32), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("OPAMP with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        let (index, register) = ((offset / reg::SECOND) as usize, offset % reg::SECOND);
        let is_register = matches!(register & !3, reg::CSR | reg::OTR | reg::LPOTR);
        if index >= self.amplifiers.len() || !is_register {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return undefined("an access to OPAMP narrower than a word");
        }
        Ok((index, register))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (index, register) = self.place(addr, size, cx)?;
        let amplifier = &self.amplifiers[index];
        Ok(match register {
            reg::CSR => {
                let range = if index == 0 { self.range } else { 0 };
                amplifier.csr | range | if amplifier.calout(cx.time()) { CALOUT } else { 0 }
            }
            reg::OTR => amplifier.trims[0],
            _ => amplifier.trims[1],
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (index, register) = self.place(addr, size, cx)?;
        let has_range = index == 0 && register == reg::CSR;
        let writable = match register {
            // CALOUT is read-only.
            reg::CSR if has_range => WRITABLE | CALOUT | OPA_RANGE,
            reg::CSR => WRITABLE | CALOUT,
            _ => TRIM | TRIM << 8,
        };
        if value & !writable != 0 {
            return refused("setting a reserved bit of an OPAMP register");
        }
        let amplifier = &self.amplifiers[index];
        let (mut csr, mut trims) = (amplifier.csr, amplifier.trims);
        match register {
            reg::CSR => csr = value & WRITABLE,
            reg::OTR => trims[0] = value,
            _ => trims[1] = value,
        }
        let range = if has_range { value & OPA_RANGE } else { self.range };
        let others = self.amplifiers.iter().enumerate().filter(|&(other, _)| other != index);
        let csrs = others.map(|(_, amplifier)| amplifier.csr).chain([csr]);
        if range == 0 && csrs.fold(0, |all, csr| all | csr) & OPAEN != 0 {
            return undefined("an OPAMP on with OPA_RANGE clear, which is reserved");
        }
        self.amplifiers[index].settings_set(csr, trims, cx)?;
        self.range = range;
        Ok(())
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let stops = mode.is_some() && shared.standby.is_none();
        if stops && shared.lpms > STOP_2 && self.amplifiers.iter().any(|it| it.since.is_some()) {
            return refused("Stop 3 mode with an OPAMP on, which it disables");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
