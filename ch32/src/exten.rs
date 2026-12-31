//! EXTEN, the extended configuration with the operational amplifier: reference
//! manual V1.9 chapter 17 and datasheet V1.8 table 3-26.
//!
//! OPA_EN in EXTEN_CTR switches the amplifier on. OPA_PSEL selects PA2 or PD7
//! as its positive input, and OPA_NSEL PA1 or PD0 as the negative one. Its
//! output is PD4, which is channel 7 of the ADC, and with AFIO's default
//! mapping an input of TIM2 (datasheet section 1.4.17).
//!
//! There is no feedback in the chip. What the output does to the inputs follows
//! from the circuit between the pins, whose voltages the nets solve: see
//! [`Feedback`]. Without feedback the amplifier is a comparator, and its output
//! goes to an end of its range: 5 mV, or 180 mV below VDD, which is what the
//! datasheet has for the largest load.
//!
//! The output moves at the 7.7 V/µs of the slew rate, but goes to its new
//! voltage at once, at the first edge of HCLK after the time that takes.
//! Another edge passes before the amplifier sees what that did. The bandwidth
//! and the offset, at most 13 mV, are not modelled: the amplifier is ideal. It
//! is unknown for tWAKUP, a parameter of the chip, after OPA_EN, and while the
//! voltage of an input is, which is a finding. More than 1.5 mA at the output
//! is one too.
//!
//! LDOTRIM and LKUPEN read back. LDOTRIM trades power for performance, neither
//! of which the model has. LKUPEN has a lock-up of the core reset the chip, but
//! neither manual says what a lock-up is. What may be one, an exception in a
//! nested handler, is a fault of the core, so LKUPRST is never set.
//!
//! Not modelled, and a fault: the amplifier with VDD below 2.8 V or with an
//! input outside 0 V to VDD, Standby mode with it on, accesses other than
//! words, and reserved bits.
// TODO: measure on hardware the offset, how near the output gets to the
// supplies without a load, whether the amplifier works in Standby mode, and
// what locks the core up.

use std::iter;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::amplifier::Feedback;
use microsim_stm32::{Context, Description, ModelledRegister, Names, PeripheralDescription};

use crate::rcc::word_check;

const CTR: u32 = 0x00;

// EXTEN_CTR, section 17.2.1.
pub const LKUPEN: u32 = 1 << 6;
pub const LKUPRST: u32 = 1 << 7;
pub const LDOTRIM: u32 = 1 << 10;
pub const OPA_EN: u32 = 1 << 16;
pub const OPA_NSEL: u32 = 1 << 17;
pub const OPA_PSEL: u32 = 1 << 18;
const WRITABLE: u32 = LKUPEN | LDOTRIM | OPA_EN | OPA_NSEL | OPA_PSEL;

/// Table 17-1 has 0x400, LDOTRIM set and LKUPEN clear. The table of the bits in
/// section 17.2.1 has them the other way round, and so has WCH's SVD.
// TODO: measure on hardware.
const CTR_RESET: u32 = LKUPEN;

/// The registers of table 17-1.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CTR", offset: CTR, reset: Some(CTR_RESET) }];

/// The pins of the positive input by OPA_PSEL, of the negative input by
/// OPA_NSEL, and of the output: OPP0, OPP1, OPN0, OPN1 and OPO of datasheet
/// table 2-1.
const PLUS: [&str; 2] = ["PA2", "PD7"];
const MINUS: [&str; 2] = ["PA1", "PD0"];
const OUT: &str = "PD4";

/// The least VDD, in volts.
const LEAST_VDD: f64 = 2.8;
/// VOLSAT, and how far VOHSAT is from VDD, in microvolts.
const SATURATION: [i64; 2] = [5_000, 180_000];
/// 1 / SR, in picoseconds for a microvolt.
const SLEW: f64 = 1.0 / 7.7;

/// The output on its pin, with ILOAD. The datasheet does not give its
/// resistance, for which the feedback of a real one makes up.
const OUTPUT: Electrical = Electrical {
    low: 1.0,
    high: 1.0,
    max_sink: 0.0015,
    max_source: 0.0015,
    ..Electrical::PLACEHOLDER
};

/// What reads of the inputs are reported as.
const BY: &str = "the operational amplifier's input";

/// Add EXTEN.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let rails = cx.sim.rails(cx.sim.component()).expect("the chip has rails");
    // A pad that the part's package lacks is on a net inside the chip.
    let mut pad = |name: &str| match chip.pins.iter().any(|pin| pin == name) {
        true => cx.pin(name),
        false => cx.sim.net_add(format!("EXTEN_{name}")),
    };
    let (plus, minus, out) = (PLUS.map(&mut pad), MINUS.map(&mut pad), pad(OUT));
    let mut crossing =
        || cx.sim.nets_mut().crossing_add_movable(rails.gnd, rails.gnd, 1.0, Time::ZERO);
    let wiring = Wiring {
        plus,
        minus,
        rails,
        inputs: [crossing(), crossing()],
        supply: [crossing(), crossing()],
        out: cx.sim.driver_add(out, OUTPUT),
        wake_up: cx.time("tWAKUP"),
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        ctr: CTR_RESET,
        wiring: Arc::new(wiring),
        amplifier: Amplifier::default(),
        driven: Drive::HighZ,
        watched: [None; 2],
    };
    cx.add(description, Async::new(regs, behaviour));
}

/// Move the output, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            let wake = regs.step(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            });
            regs.drive(bus);
            wake
        });
        let nets = cx.regs(|regs| {
            let is_on = regs.amplifier.since.is_some();
            is_on.then(|| [regs.inputs()[0], regs.wiring.rails.vcc])
        });
        let nets = nets.into_iter().flatten().map(|net| cx.changed(net));
        let wake = wake.map(|cycle| cx.until(cycle));
        first([cx.written(), cx.clock_changed()].into_iter().chain(wake).chain(nets)).await;
    }
}

/// What the amplifier is connected to.
struct Wiring {
    plus: [NetId; 2],
    minus: [NetId; 2],
    rails: Rails,
    /// Two that see the positive input move against the negative one, and two
    /// that see VDD move.
    inputs: [InputId; 2],
    supply: [InputId; 2],
    out: DriverId,
    /// tWAKUP.
    wake_up: Time,
}

/// The amplifier. Voltages of the output are in microvolts.
#[derive(Clone, Copy, Default)]
struct Amplifier {
    /// Since when it is on.
    since: Option<Time>,
    /// The output, once it has started.
    volts: Option<i64>,
    /// When the output will be at which voltage.
    moving: Option<(Time, i64)>,
    /// An input is at no known voltage.
    is_lost: bool,
    /// The first cycle at which the inputs show what the output did.
    seen_at: u64,
    /// What the circuit outside does.
    feedback: Feedback,
}

#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    ctr: u32,
    wiring: Arc<Wiring>,
    amplifier: Amplifier,
    /// What the output's driver was last asked to do.
    driven: Drive,
    /// What [`Wiring::inputs`] and [`Wiring::supply`] watch for: a voltage
    /// above another net, in microvolts.
    watched: [Option<(NetId, NetId, i64)>; 2],
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn microvolts(volts: f64) -> i64 {
    (volts * 1e6).round() as i64
}

impl Regs {
    /// The nets of the positive and the negative input.
    fn inputs(&self) -> [NetId; 2] {
        let selected = |bit| usize::from(self.ctr & bit != 0);
        [self.wiring.plus[selected(OPA_PSEL)], self.wiring.minus[selected(OPA_NSEL)]]
    }

    /// Move the output, up to the cycle being processed. The next cycle at
    /// which it moves by itself.
    fn step(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(since) = self.amplifier.since else {
            self.watch([None; 2], cx);
            return Ok(None);
        };
        let ready = since + self.wiring.wake_up;
        if cx.time() < ready {
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        let Rails { vcc, gnd } = self.wiring.rails;
        let vdd = match cx.nets.voltage(vcc, gnd) {
            Some(vdd) if vdd < LEAST_VDD => {
                return undefined("the operational amplifier with VDD below 2.8 V");
            }
            Some(vdd) => vdd,
            None => return refused("the operational amplifier with no voltage known for VDD"),
        };
        let range = [SATURATION[0], microvolts(vdd) - SATURATION[1]];
        let amplifier = &mut self.amplifier;
        let Some(volts) = amplifier.volts else {
            amplifier.volts = Some(range[0]);
            amplifier.seen_at = cx.cycle + 1;
            return Ok(Some(amplifier.seen_at));
        };
        if let Some((at, target)) = amplifier.moving {
            if cx.time() < at {
                return Ok(Some(cx.clock.edge_at_or_after(at)));
            }
            (amplifier.volts, amplifier.moving) = (Some(target), None);
            amplifier.seen_at = cx.cycle + 1;
        }
        if cx.cycle < amplifier.seen_at {
            return Ok(Some(amplifier.seen_at));
        }
        let above = self.difference(vdd, cx)?;
        let [plus, minus] = self.inputs();
        let aim = (plus, minus, above.map_or(0, microvolts));
        self.watch([Some(aim), Some((vcc, gnd, microvolts(vdd)))], cx);
        let Some(above) = above else {
            self.amplifier.feedback = Feedback::default();
            return Ok(None);
        };
        let target = self.amplifier.feedback.target(volts, above, range);
        // What is left of a microvolt cannot be driven.
        if (target - volts).abs() <= 1 {
            return Ok(None);
        }
        let lasting = Time::from_ps(((target - volts).abs() as f64 * SLEW).ceil() as u64);
        let at = cx.time() + lasting;
        self.amplifier.moving = Some((at, target));
        Ok(Some(cx.clock.edge_at_or_after(at)))
    }

    /// The voltage of the positive input above the negative one, unless one is
    /// not known, which is a finding.
    fn difference(&mut self, vdd: f64, cx: &mut BusCx) -> Result<Option<f64>, PeripheralFault> {
        let nets = self.inputs();
        let volts = nets.map(|net| cx.nets.voltage(net, self.wiring.rails.gnd));
        let was_lost = std::mem::replace(&mut self.amplifier.is_lost, volts.contains(&None));
        for (net, _) in iter::zip(nets, volts).filter(|(_, volts)| volts.is_none() && !was_lost) {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        // A microvolt is less than anything here is known to.
        if volts.iter().flatten().any(|volts| !(-1e-6..=vdd + 1e-6).contains(volts)) {
            return undefined("an input of the operational amplifier outside 0 V to VDD");
        }
        let [plus, minus] = volts;
        Ok(plus.zip(minus).map(|(plus, minus)| plus - minus))
    }

    /// Have the crossings wake the function once a net is not at the voltage
    /// above another that `aims` has.
    fn watch(&mut self, aims: [Option<(NetId, NetId, i64)>; 2], cx: &mut BusCx) {
        let gnd = self.wiring.rails.gnd;
        // The supply matters less than the inputs.
        let crossings = [(self.wiring.inputs, 2), (self.wiring.supply, 10)];
        for ((watched, (crossings, aside)), aim) in
            iter::zip(iter::zip(&mut self.watched, crossings), aims)
        {
            if *watched == aim {
                continue;
            }
            *watched = aim;
            for (crossing, aside) in iter::zip(crossings, [-aside, aside]) {
                match aim {
                    Some((net, against, volts)) => {
                        cx.crossing_aim(crossing, net, against, Voltage::from_uv(volts + aside));
                    }
                    // What never changes.
                    None => cx.crossing_aim(crossing, gnd, gnd, Voltage::from_volts(1)),
                }
            }
        }
    }

    /// Drive the output, if it changed. While an input is at no known voltage,
    /// it keeps its last one, from which an input that hangs on it gets its
    /// own.
    fn drive(&mut self, cx: &mut BusCx) {
        let drive = match (self.amplifier.since, self.amplifier.volts) {
            (None, _) => Drive::HighZ,
            (_, None) => Drive::Unknown,
            (_, Some(volts)) => Drive::Voltage(Voltage::from_uv(volts)),
        };
        if drive != self.driven {
            self.driven = drive;
            cx.drive(self.wiring.out, drive);
        }
    }

    /// Take a new EXTEN_CTR. LKUPRST is cleared by writing 1, and is clear.
    fn ctr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(WRITABLE | LKUPRST) != 0 {
            return refused("setting a reserved bit in EXTEN_CTR");
        }
        let changed = value ^ self.ctr;
        self.ctr = value & WRITABLE;
        if changed & OPA_EN != 0 {
            let since = (value & OPA_EN != 0).then(|| cx.time());
            self.amplifier = Amplifier { since, ..Amplifier::default() };
        } else if changed & (OPA_PSEL | OPA_NSEL) != 0 {
            // Another circuit.
            self.amplifier.feedback = Feedback::default();
            self.amplifier.is_lost = false;
        }
        self.drive(cx);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        word_check(size)?;
        match addr - self.base {
            CTR => Ok(self.ctr),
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
        word_check(size)?;
        match addr - self.base {
            CTR => self.ctr_write(value, cx),
            offset => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// The manual does not say whether the amplifier has its supply in Standby
    /// mode.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.amplifier.since.is_some() {
            return refused("Standby mode with the operational amplifier on (EXTEN_CTR OPA_EN)");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, _: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ctr_write(CTR_RESET, cx)
    }
}

#[cfg(test)]
mod tests;
