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
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

pub mod reg {
    pub const CR0: u32 = 0x30;
    pub const CR1: u32 = 0x34;
}

/// OP1OEN1 to OP3OEN1 in OPA_CR0, section 17.4.1.
pub const OEN: [u32; 3] = [1 << 1, 1 << 6, 1 << 11];
/// EN1 to EN3 in OPA_CR1, section 17.4.2.
pub const EN: [u32; 3] = [1 << 5, 1 << 6, 1 << 7];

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

/// The pins of an amplifier: the positive input, the negative input and the
/// output.
type Pins = [(char, usize); 3];

/// Figure 17-1 and DS table 3-1, and for OPA3 PY32F07X Reference Manual V0.2
/// figure 19-1.
const PINS: &[Pins] = &[
    [('A', 9), ('A', 10), ('A', 8)],
    [('A', 7), ('A', 6), ('A', 5)],
    [('B', 13), ('B', 12), ('B', 14)],
];

/// PY32F031 Reference Manual V0.6 figure 16-1 and PY32F031 Datasheet V1.1 table
/// 3-2.
const F031_PINS: &[Pins] = &[[('A', 9), ('A', 10), ('A', 8)], [('B', 3), ('A', 15), ('B', 4)]];

/// tstart, at most.
const START_UP: Time = Time::from_us(20);
/// The least VCCA, in volts.
const LEAST_VCC: f64 = 2.2;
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
}

const F07X_E: Traits = Traits { pins: PINS, slew: SLEW, headroom: HEADROOM, output: OUTPUT };
const F07X: Traits = Traits { slew: F07X_SLEW, ..F07X_E };
const F040: Traits = Traits { pins: PINS.split_at(2).0, ..F07X_E };
const F031: Traits =
    Traits { pins: F031_PINS, slew: F07X_SLEW, headroom: F031_HEADROOM, output: F031_OUTPUT };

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

/// Add those of the PY32F031.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(F031, description, cx);
}

fn add_with(traits: Traits, description: &PeripheralDescription, cx: &mut Context) {
    let rails = cx.sim.rails(cx.sim.component()).expect("the chip has rails");
    let wiring = traits.pins.iter().enumerate().map(|(which, pins)| {
        let [plus, minus, pin] = pins.map(|(port, pin)| cx.shared.inputs[&port].pads[pin].net);
        let inside = cx.signal(&output_of(&description.name, which));
        let mut crossing =
            || cx.sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
        Wiring {
            plus,
            minus,
            watch: [crossing(), crossing()],
            supply: [crossing(), crossing()],
            inside: cx.sim.driver_add(inside, Electrical::PLACEHOLDER),
            pin: cx.sim.driver_add(pin, traits.output),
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
        amplifiers: vec![Amplifier::default(); traits.pins.len()],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// What an amplifier is connected to.
struct Wiring {
    plus: NetId,
    minus: NetId,
    /// Two that see the positive input move against the negative one.
    watch: [InputId; 2],
    /// Two that see VCC move.
    supply: [InputId; 2],
    /// The output inside the chip, and on its pin.
    inside: DriverId,
    pin: DriverId,
}

/// Move the outputs, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let (inputs, vcc) = cx.regs(|regs| {
        let inputs: Vec<NetId> = regs.wiring.iter().map(|wiring| wiring.plus).collect();
        (inputs, regs.rails.vcc)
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
    /// What the output's nets were last driven to: inside, and on the pin.
    driven: [Option<Drive>; 2],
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
        if vcc < LEAST_VCC {
            return undefined("an operational amplifier with VCC below 2.2 V");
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
        let ready = since + START_UP;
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

        let above = self.inputs(which, vcc, cx)?;
        self.watch(which, Some(above.map_or(0, microvolts)), Some(microvolts(vcc)), cx);
        let amplifier = &mut self.amplifiers[which];
        let Some(above) = above else {
            amplifier.forget(now);
            return Ok(None);
        };
        let target = amplifier.feedback.target(volts, above, range);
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

    /// The voltage of the positive input above the negative one, if both are
    /// known.
    fn inputs(
        &mut self,
        which: usize,
        vcc: f64,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        let Wiring { plus, minus, .. } = self.wiring[which];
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
        let Wiring { plus, minus, watch, supply, .. } = self.wiring[which];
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
        let amplifier = &mut self.amplifiers[which];
        let output = match (amplifier.since, amplifier.volts) {
            (None, _) => Drive::HighZ,
            (_, None) => Drive::Unknown,
            (_, Some(volts)) => Drive::Voltage(Voltage::from_uv(volts)),
        };
        let inside = if amplifier.lost { Drive::Unknown } else { output };
        let pin = if amplifier.on_pin { output } else { Drive::HighZ };
        let Wiring { inside: inside_driver, pin: pin_driver, .. } = self.wiring[which];
        for (driven, (driver, drive)) in
            iter::zip(&mut amplifier.driven, [(inside_driver, inside), (pin_driver, pin)])
        {
            if *driven != Some(drive) {
                *driven = Some(drive);
                cx.drive(driver, drive);
            }
        }
    }

    // ---- registers ----

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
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
        for (amplifier, bit) in iter::zip(&mut self.amplifiers, bits) {
            let set = value & bit != 0;
            if offset == reg::CR0 {
                if set != amplifier.on_pin {
                    amplifier.on_pin = set;
                    amplifier.lost = false;
                    amplifier.forget(cx.cycle);
                }
            } else if set != amplifier.since.is_some() {
                let Amplifier { on_pin, driven, watched, .. } = *amplifier;
                let since = set.then(|| cx.time());
                *amplifier = Amplifier { since, on_pin, driven, watched, ..Amplifier::default() };
            }
        }
        let hold = if self.is_on() {
            Hold::Unstoppable("stopping the clock of an operational amplifier that is on")
        } else {
            Hold::Idle
        };
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        for which in 0..self.amplifiers.len() {
            self.drive(which, cx);
        }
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
        match self.access_check(addr, size, cx)? {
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
        for register in [reg::CR1, reg::CR0] {
            self.register_write(register, 0, cx)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
