//! The comparators COMP1 and COMP2 of the STM32U5: RM0456 rev 7 chapter 37,
//! with the limits of DS14216 rev 5 table 118. The STM32U535 and STM32U545 have
//! COMP1 only (table 6 note 1).
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes when a comparison, the settings or an
//! output changes.
//!
//! A comparator is high while the voltage of its positive input is at or above
//! that of its negative input. INPSEL selects one of its pins for the first,
//! six of COMP1 and two of COMP2, and INMSEL one of two pins, a channel of the
//! DAC, or a quarter, a half, three quarters or all of VREFINT for the second
//! (tables 354 to 357). The pins have to be in analog mode (section 37.4.2),
//! and an input whose voltage nobody knows is a finding, with which the
//! comparator is low. HYST gives a hysteresis of 15, 30 or 45 mV: the output
//! falls that much below the negative input (figure 320). The offsets of the
//! comparators and of the scaler are 0, their middle.
// TODO: an input above VDDA, the end of its range in table 118, as a finding.
//!
//! The output follows a change of the comparison after the propagation delay,
//! tD, which PWRMODE selects: 40 to 100 ns, 0.5 to 1 µs or 2 to 7 µs, for a
//! step of 200 mV with an overdrive of 100 mV. A comparison that changes back
//! within it changes nothing. It shows at the first edge of HCLK at or after
//! that, in Stop mode too, where the comparators work on (table 360).
//!
//! POLARITY reverses the output, and the output of a timer that BLANKSEL
//! selects holds it low while that is high (figure 321). It then is VALUE, and
//! the signal [`COMP1`] or [`COMP2`], which goes to the pins, to line 17 or 18
//! of EXTI, and to the timers, LPTIMs, SPIs, I2Cs and DMAs. A comparator that
//! is off is low before POLARITY.
// TODO: measure on hardware what VALUE reads with the comparator off and
// POLARITY set.
//!
//! The two make a window comparator (section 37.4.4). With WINMODE set, a
//! comparator has the positive input that the other's INPSEL selects, whether
//! that one is on or not. With WINOUT set, its signal is the exclusive OR of
//! both VALUEs, and its own VALUE stays as it is.
// TODO: measure on hardware whether WINMODE needs the other comparator on.
//!
//! A comparator is low until it has started, tSTART after EN: 5 µs, 25 µs or 80
//! µs at most. A part of VREFINT, and VREFINT itself, come from the scaler that
//! both share, which INMSEL switches on (section 37.4.8), and which takes
//! tSTART_SCALER, 130 to 220 µs. Reading VALUE before the longest that DS14216
//! gives is a finding, as another chip may not have started yet.
// TODO: measure on hardware when the scaler starts. Section 37.4.8 has it
// enabled by INMSEL, whose reset value selects it, so the model counts from EN,
// or from a later write of INMSEL that switches the scaler or its bridge on.
//!
//! LOCK makes a comparator's register read-only until the chip is reset
//! (section 37.4.3). Closing the clock's gate in RCC stops accesses, not the
//! comparators, which have no clock (they work on in Stop mode).
//!
//! The analog switches of the inputs do not work on VDDA or on the booster on
//! the STM32U535 and STM32U545 (ES0587 rev 6 section 2.8.1). A comparator that
//! has started while SYSCFG_CFGR1 does not have ANASWVDD set and BOOSTEN clear
//! is a finding there. On the others, it is one with VDDA below 2.4 V and both
//! clear (section 15.3.2, table 132).
//!
//! Not modelled, and a fault:
//!
//! - an input that the package has no pin for, and a reserved one
//! - WINMODE and WINOUT on a chip with one comparator, where they "must be kept
//!   at zero", WINMODE in both comparators, and other reserved bits and values
//! - a comparator that is on with VDDA isolated (PWR_SVMCR's ASV clear), or
//!   below 1.58 V
//! - Stop 3 with a comparator on, in which it has no function (table 100)
//! - a reset by RCC_APB3RSTR of a comparator that is locked, of which section
//!   37.4.3 does not say whether it ends the lock
//! - accesses narrower than a word, or with the clock off, of which chapter 37
//!   says nothing

use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};

use crate::dac::u5::OUTPUTS;
use crate::gate::Gate;
use crate::limits::{StartUp, Started};
use crate::syscfg::u5::{ANASWVDD, BOOSTEN};
pub use crate::trigger::{COMP1, COMP2};
use crate::trustzone::aware::is_switch_blocked;
use crate::u5::{self, Line};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, adc,
    gpio, pwr,
};

// COMPx_CSR, sections 37.7.1 and 37.7.2.
const EN: u32 = 1 << 0;
const INMSEL: u32 = 0xF << 4;
const WINMODE: u32 = 1 << 11;
const WINOUT: u32 = 1 << 14;
const POLARITY: u32 = 1 << 15;
const HYST: u32 = 0b11 << 16;
const PWRMODE: u32 = 0b11 << 18;
const BLANKSEL: u32 = 0x1F << 20;
const VALUE: u32 = 1 << 30;
const LOCK: u32 = 1 << 31;
/// All but INPSEL.
const WRITABLE: u32 = EN | INMSEL | WINMODE | WINOUT | POLARITY | HYST | PWRMODE | BLANKSEL | LOCK;

/// The registers, with the reset values of section 37.7.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "COMP1_CSR", offset: 0x00, reset: Some(0) }];

/// Those of a chip with both comparators too.
pub const SECOND_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "COMP2_CSR", offset: 0x04, reset: Some(0) }];

/// The signals on the pins.
pub const SIGNALS: &[(&str, Direction)] =
    &[("COMP1_OUT", Direction::Out), ("COMP2_OUT", Direction::Out)];

/// The variant of the peripheral with both comparators.
const BOTH: &str = "two";

/// Whether `chip` has COMP2.
pub fn is_second_on(chip: &Description) -> bool {
    let of_kind = |peripheral: &&PeripheralDescription| peripheral.kind == "comp";
    let comp = chip.peripherals.iter().find(of_kind);
    comp.is_some_and(|comp| comp.variant.as_deref() == Some(BOTH))
}

/// What a comparator can have as its inputs, and what blanks it.
struct Traits {
    /// The signal of its output.
    out: &'static str,
    /// The bits of INPSEL.
    inpsel: u32,
    /// The additional functions of the positive inputs by INPSEL, and of the
    /// negative inputs from INMSEL 0110 on.
    plus: &'static [&'static str],
    minus: [&'static str; 2],
    /// By their bit of BLANKSEL.
    blanks: [&'static str; 3],
}

/// Tables 354 to 359.
const TRAITS: [Traits; 2] = [
    Traits {
        out: COMP1,
        inpsel: 0b111 << 8,
        // Table 353 has all six on the STM32U535 and STM32U545, and three on
        // the others.
        plus: &["COMP1_INP1", "COMP1_INP2", "COMP1_INP3", "COMP1_INP4", "COMP1_INP5", "COMP1_INP6"],
        minus: ["COMP1_INM1", "COMP1_INM2"],
        // tim1_oc5, tim2_oc3 and tim3_oc3.
        blanks: ["TIM1_OC5", "TIM2_CH3", "TIM3_CH3"],
    },
    Traits {
        out: COMP2,
        inpsel: 0b11 << 8,
        plus: &["COMP2_INP1", "COMP2_INP2"],
        minus: ["COMP2_INM1", "COMP2_INM2"],
        // tim3_oc4, tim8_oc5 and tim15_oc1.
        blanks: ["TIM3_CH4", "TIM8_OC5", "TIM15_CH1"],
    },
];

/// Vhys by HYST, in volts: DS14216 table 118.
const HYSTERESIS: [f64; 4] = [0.0, 0.015, 0.030, 0.045];

/// The least VDDA for the comparator, in millivolts: DS14216 table 118.
const LEAST_VDDA: i64 = 1580;

/// The parameters with tD and tSTART in high speed, medium and ultra-low-power
/// mode.
const DELAY: [&str; 3] = ["tD(HS)", "tD(MS)", "tD(ULP)"];
const START: [&str; 3] = ["tSTART(HS)", "tSTART(MS)", "tSTART(ULP)"];

/// The electrical characteristics of the model's driver on the net of the
/// output, which nothing outside the chip loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What reads of the inputs are reported as.
const BY: &str = "a comparator's input";

const ISOLATED: &str = "a comparator on with VDDA isolated (ASV in PWR_SVMCR clear)";
const NOT_ANALOG: &str =
    "an input of a comparator on a pin that is not in analog mode (GPIOx_MODER)";
const SWITCHES: &str = "a comparator, whose I/O analog switches do not work without ANASWVDD set \
                        and BOOSTEN clear in SYSCFG_CFGR1 (ES0587 rev 6 section 2.8.1)";
/// RM0456 rev 7 table 132, on the other chips.
const LOW_VDDA: &str = "a comparator with VDDA below 2.4 V and ANASWVDD and BOOSTEN clear";

/// Add the comparators.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let count = if is_second_on(chip) { 2 } else { 1 };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        wiring: Arc::new(Wiring::new(&TRAITS[..count], chip, cx)),
        units: vec![Comparator::default(); count],
        scaler_since: [None; 2],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A pin that is an input: its port and its number there.
type Pad = (char, usize);

/// What the comparators are connected to.
struct Wiring {
    units: Vec<Connections>,
    dac: [NetId; 2],
    /// ASV of PWR, and ANASWVDD and BOOSTEN of SYSCFG.
    asv: NetId,
    switches: [NetId; 2],
    /// The ground and VDDA, on a chip with rails.
    rails: Option<(NetId, NetId)>,
    /// This chip's internal reference, in volts.
    vrefint: f64,
    /// By PWRMODE: see [`Comparator::speed`].
    delay: [Time; 3],
    start: [StartUp; 3],
    scaler_start: StartUp,
}

/// What one of them is connected to.
struct Connections {
    out: DriverId,
    inpsel: u32,
    /// The pads of the inputs, if the package has them.
    plus: Vec<Option<Pad>>,
    minus: [Option<Pad>; 2],
    blanks: [NetId; 3],
    /// The comparator proper, which its register aims at its inputs, on a chip
    /// with rails.
    crossing: Option<InputId>,
}

impl Wiring {
    fn new(units: &[Traits], chip: &Description, cx: &mut Context) -> Self {
        let rails = cx.sim.rails(cx.sim.component());
        let rails = rails.map(|rails| (rails.gnd, cx.vdda.unwrap_or(rails.vcc)));
        if let Some((gnd, vdda)) = rails {
            // So that VDDA rising to that, and falling below it, is a change of
            // its net.
            let least = Voltage::from_mv(LEAST_VDDA);
            cx.sim.nets_mut().crossing_add(vdda, gnd, least, Time::ZERO);
        }
        let pad = |signal: &str| chip.pad_of(signal).map(|pad| gpio(pad).expect("a GPIO"));
        let units = units.iter().map(|traits| {
            let out = cx.signal(traits.out);
            Connections {
                out: cx.sim.driver_add(out, INTERNAL),
                inpsel: traits.inpsel,
                plus: traits.plus.iter().map(|signal| pad(signal)).collect(),
                minus: traits.minus.map(pad),
                blanks: traits.blanks.map(|name| cx.signal(name)),
                crossing: rails.map(|(gnd, _)| {
                    let (net, against, volts) = resting(gnd);
                    cx.sim.nets_mut().crossing_add_movable(net, against, volts, Time::ZERO)
                }),
            }
        });
        Wiring {
            units: units.collect(),
            dac: OUTPUTS.map(|name| cx.signal(name)),
            asv: cx.signal(pwr::u5::ASV_SET),
            switches: [ANASWVDD, BOOSTEN].map(|name| cx.signal(name)),
            rails,
            vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
            delay: DELAY.map(|symbol| cx.time(symbol)),
            start: START.map(|symbol| StartUp::of(chip, symbol, cx)),
            scaler_start: StartUp::of(chip, "tSTART_SCALER", cx),
        }
    }

    fn rails(&self) -> (NetId, NetId) {
        self.rails.expect("EN needs rails")
    }
}

/// What a comparator compares: a net against a voltage above another.
type Aim = (NetId, NetId, Voltage);

/// Where a comparator that is off is aimed: at what never changes.
fn resting(gnd: NetId) -> Aim {
    (gnd, gnd, Voltage::from_volts(1))
}

/// Catch up, and again when something that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let wiring = cx.regs(|regs| regs.wiring.clone());
    let blanks: Vec<_> = wiring.units.iter().flat_map(|unit| unit.blanks).collect();
    let fixed = [wiring.asv].into_iter().chain(wiring.switches).chain(blanks.iter().copied());
    let fixed: Vec<_> = fixed.chain(wiring.rails.map(|(_, vdda)| vdda)).collect();
    loop {
        let wake = cx.access(|regs, bus| {
            let wake = regs.catch_up(bus);
            regs.drive_out(bus);
            wake.unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let inputs = cx.regs(|regs| {
            let on = regs.units.iter().filter(|unit| unit.enabled.is_some());
            on.filter_map(|unit| unit.aimed).map(|(net, ..)| net).collect::<Vec<_>>()
        });
        if inputs.is_empty() {
            // The timers' blanking counts for a comparator that is off too.
            let blanks = blanks.iter().map(|&net| cx.changed(net));
            first([cx.written()].into_iter().chain(blanks)).await;
            continue;
        }
        let nets = fixed.iter().copied().chain(inputs).map(|net| cx.changed(net));
        let cycles = wake.map(|cycle| cx.until(cycle));
        first([cx.written(), cx.clock_changed()].into_iter().chain(cycles).chain(nets)).await;
    }
}

/// The inputs that a comparator's register selects.
struct Inputs {
    plus: Pad,
    minus: Minus,
}

enum Minus {
    Pin(Pad),
    /// The signal of a channel of the DAC.
    Dac(NetId),
    /// A voltage above ground, from the scaler.
    Scaler(f64),
}

/// The registers, and the comparators behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    wiring: Arc<Wiring>,
    units: Vec<Comparator>,
    /// Since when a comparator that is on has the scaler's amplifier on, and
    /// its bridge.
    scaler_since: [Option<Time>; 2],
}

/// One of the comparators.
#[derive(Clone, Default)]
struct Comparator {
    /// COMPx_CSR, but for VALUE.
    csr: u32,
    /// Since when it is on.
    enabled: Option<Time>,
    /// The comparison.
    above: bool,
    /// The voltages of the inputs were unknown when last looked at.
    is_unclear: bool,
    /// The analog switches have been reported.
    has_warned: bool,
    /// The comparison differs from the output, which takes it now.
    due: Option<Time>,
    /// The output, before POLARITY.
    out: bool,
    /// What the output's net was last driven to.
    driven: Option<bool>,
    /// What the crossing compares, and since when.
    aimed: Option<Aim>,
    aimed_at: Time,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// What of the scaler INMSEL in `csr` has on: nothing, its amplifier, or its
/// bridge too (figure 322).
fn scaler(csr: u32) -> usize {
    match (csr & INMSEL) >> 4 {
        0..3 => 2,
        3 => 1,
        _ => 0,
    }
}

impl Comparator {
    /// 0 in high speed mode, 1 in medium mode and 2 in ultra-low-power mode.
    fn speed(&self) -> usize {
        match (self.csr & PWRMODE) >> 18 {
            0 => 0,
            1 | 2 => 1,
            _ => 2,
        }
    }

    /// Pass the comparison on to the output, once it is due.
    fn pass_on(&mut self, cx: &BusCx) {
        if self.due.is_some_and(|due| cx.cycle >= cx.clock.edge_at_or_after(due)) {
            (self.out, self.due) = (self.above, None);
        }
    }
}

impl Regs {
    /// The inputs that comparator `index` has with `csrs` in the registers.
    fn inputs(&self, index: usize, csrs: &[u32]) -> Result<Inputs, PeripheralFault> {
        let on_package = |pad: Option<Pad>| match pad {
            Some(pad) => Ok(pad),
            None => refused("an input of a comparator that the package has no pin for"),
        };
        let csr = csrs[index];
        // The comparator whose INPSEL counts.
        let selecting = if csr & WINMODE != 0 { 1 - index } else { index };
        let unit = &self.wiring.units[selecting];
        let Some(&plus) = unit.plus.get(((csrs[selecting] & unit.inpsel) >> 8) as usize) else {
            return refused("a reserved input of a comparator's INPSEL (COMPx_CSR)");
        };
        let minus = match (csr & INMSEL) >> 4 {
            quarters @ 0..4 => Minus::Scaler(self.wiring.vrefint * f64::from(quarters + 1) / 4.0),
            channel @ (4 | 5) => Minus::Dac(self.wiring.dac[channel as usize - 4]),
            pin @ 6..8 => Minus::Pin(on_package(self.wiring.units[index].minus[pin as usize - 6])?),
            _ => return refused("a reserved input of a comparator's INMSEL (COMPx_CSR)"),
        };
        Ok(Inputs { plus: on_package(plus)?, minus })
    }

    fn csrs(&self) -> Vec<u32> {
        self.units.iter().map(|unit| unit.csr).collect()
    }

    /// When comparator `index`, on since `since`, has started, and the scaler
    /// with it.
    fn ready(&self, index: usize, since: Time) -> Started {
        let unit = &self.units[index];
        let ready = Started::after(since, self.wiring.start[unit.speed()]);
        let level = scaler(unit.csr).checked_sub(1);
        match level.and_then(|level| self.scaler_since[level]) {
            Some(since) => ready.max(Started::after(since, self.wiring.scaler_start)),
            None => ready,
        }
    }

    /// Have the scaler start or stop as the comparators need it now.
    fn scaler_follow(&mut self, now: Time) {
        for (level, since) in (1..).zip(&mut self.scaler_since) {
            let needs = |unit: &Comparator| unit.enabled.is_some() && scaler(unit.csr) >= level;
            let is_needed = self.units.iter().any(needs);
            *since = is_needed.then(|| since.unwrap_or(now));
        }
    }

    /// What the crossing of comparator `index` compares, by the comparison so
    /// far.
    fn aim_at(&self, index: usize, inputs: &Inputs, cx: &BusCx) -> Aim {
        let unit = &self.units[index];
        let net = |(port, pin): Pad| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let (against, volts) = match inputs.minus {
            Minus::Pin(pad) => (net(pad), 0.0),
            Minus::Dac(net) => (net, 0.0),
            Minus::Scaler(volts) => (self.wiring.rails().0, volts),
        };
        let hysteresis = HYSTERESIS[((unit.csr & HYST) >> 16) as usize];
        let volts = if unit.above { volts - hysteresis } else { volts };
        (net(inputs.plus), against, Voltage::from_uv((volts * 1e6).round() as i64))
    }

    /// Have the crossing of comparator `index` compare `aim`, so that it wakes
    /// the function.
    fn aim(&mut self, index: usize, aim: Aim, cx: &mut BusCx) {
        let unit = &mut self.units[index];
        if unit.aimed != Some(aim)
            && let Some(crossing) = self.wiring.units[index].crossing
        {
            (unit.aimed, unit.aimed_at) = (Some(aim), cx.time());
            let (net, against, volts) = aim;
            cx.crossing_aim(crossing, net, against, volts);
        }
    }

    /// What comparator `index` needs to work on `inputs`, once it has started.
    fn check(
        &mut self,
        index: usize,
        inputs: &Inputs,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_high = |net| cx.nets.level(net) == Level::High;
        if !is_high(self.wiring.asv) {
            return undefined(ISOLATED);
        }
        let (gnd, vdda) = self.wiring.rails();
        match cx.nets.crossing(vdda, gnd, Voltage::from_mv(LEAST_VDDA)) {
            Level::High => {}
            Level::Low => return undefined("a comparator on with VDDA below 1.58 V"),
            _ => return refused("a comparator with no voltage known for VDDA"),
        }
        let minus = match inputs.minus {
            Minus::Pin(pad) => Some(pad),
            Minus::Dac(_) | Minus::Scaler(_) => None,
        };
        let shared = cx.shared::<Shared>();
        let is_analog = |(port, pin): Pad| shared.inputs[&port].analog >> pin & 1 != 0;
        if ![inputs.plus].into_iter().chain(minus).all(is_analog) {
            return undefined(NOT_ANALOG);
        }
        let is_blocked = |pad: Pad| is_switch_blocked(pad, "COMP", shared);
        if [inputs.plus].into_iter().chain(minus).any(is_blocked) {
            return undefined(
                "a comparator, which is not secure, on a secure pin, whose switch stays open",
            );
        }
        let [on_vdd, booster] = self.wiring.switches.map(is_high);
        let is_low = cx.nets.voltage(vdda, gnd).is_some_and(|volts| volts < 2.4);
        let has_erratum = u5::line(cx) == Line::U545;
        let works = match has_erratum {
            true => on_vdd && !booster,
            false => on_vdd || booster || !is_low,
        };
        let unit = &mut self.units[index];
        if !works && !unit.has_warned {
            match has_erratum {
                true => cx.report(Finding::erratum(cx.time(), SWITCHES)),
                false => adc::hasty(LOW_VDDA, cx),
            }
        }
        unit.has_warned = !works;
        Ok(())
    }

    /// Whether comparator `index` is high now, by the voltages of its inputs.
    /// One that nobody knows is a finding.
    fn compare(&mut self, index: usize, inputs: &Inputs, cx: &mut BusCx) -> bool {
        let (net, against, volts) = self.aim_at(index, inputs, cx);
        let level = cx.nets.crossing(net, against, volts);
        let is_unclear = !matches!(level, Level::High | Level::Low);
        if is_unclear && !self.units[index].is_unclear {
            let gnd = self.wiring.rails().0;
            let is_unknown = |&net: &NetId| cx.nets.voltage(net, gnd).is_none();
            let net = [net, against].into_iter().find(is_unknown).unwrap_or(net);
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        self.units[index].is_unclear = is_unclear;
        level == Level::High
    }

    /// Bring the outputs up to the cycle being processed. The next cycle at
    /// which something changes by itself.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let mut next = None;
        for index in 0..self.units.len() {
            let at = self.unit_catch_up(index, cx)?;
            next = [next, at].into_iter().flatten().min();
        }
        Ok(next.map(|at| cx.clock.edge_at_or_after(at)))
    }

    /// The same for the output of comparator `index`, and the time.
    fn unit_catch_up(
        &mut self,
        index: usize,
        cx: &mut BusCx,
    ) -> Result<Option<Time>, PeripheralFault> {
        let Some(since) = self.units[index].enabled else {
            if let Some((gnd, _)) = self.wiring.rails {
                self.aim(index, resting(gnd), cx);
            }
            return Ok(None);
        };
        self.units[index].pass_on(cx);
        let inputs = self.inputs(index, &self.csrs())?;
        let (now, ready) = (cx.time(), self.ready(index, since).chip);
        if now >= ready {
            self.check(index, &inputs, cx)?;
        }
        // Other inputs than before are compared from now on.
        self.aim(index, self.aim_at(index, &inputs, cx), cx);
        let above = now >= ready && self.compare(index, &inputs, cx);
        let unit = &mut self.units[index];
        if above != unit.above {
            unit.above = above;
            // The crossing knows when, between two cycles.
            let crossing = self.wiring.units[index].crossing.expect("EN needs rails");
            let crossed = cx.nets.reading_stretch_at(crossing, now).0;
            let since = crossed.max(unit.aimed_at).max(ready).min(now);
            unit.due = match unit.due {
                Some(_) => None,
                None => Some(since + self.wiring.delay[unit.speed()]),
            };
            unit.pass_on(cx);
        }
        self.aim(index, self.aim_at(index, &inputs, cx), cx);
        let starts = (now < ready).then_some(ready);
        Ok([self.units[index].due, starts].into_iter().flatten().min())
    }

    /// VALUE of comparator `index`: its output after POLARITY and blanking.
    fn value(&self, index: usize, cx: &BusCx) -> bool {
        let unit = &self.units[index];
        let selected = |(bit, net): (u32, &NetId)| {
            unit.csr >> (20 + bit) & 1 != 0 && cx.nets.level(*net) == Level::High
        };
        let is_blank = (0..).zip(&self.wiring.units[index].blanks).any(selected);
        unit.out != (unit.csr & POLARITY != 0) && !is_blank
    }

    fn drive_out(&mut self, cx: &mut BusCx) {
        for index in 0..self.units.len() {
            let is_window = self.units[index].csr & WINOUT != 0;
            let high = self.value(index, cx) != (is_window && self.value(1 - index, cx));
            if self.units[index].driven != Some(high) {
                self.units[index].driven = Some(high);
                let drive = if high { Drive::High } else { Drive::Low };
                cx.drive(self.wiring.units[index].out, drive);
            }
        }
    }

    // ---- registers ----

    /// The comparator whose register is at `addr`.
    fn index(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<usize, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("COMP with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        let index = (offset / 4) as usize;
        if index >= self.units.len() {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to COMP narrower than a word");
        }
        Ok(index)
    }

    fn csr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.units[index].csr & LOCK != 0 {
            return Ok(());
        }
        // VALUE is read-only.
        let value = value & !VALUE;
        if value & (WINMODE | WINOUT) != 0 && self.units.len() < 2 {
            return refused("the window mode of COMP1, on a chip with one comparator");
        }
        let connections = &self.wiring.units[index];
        if value & !(WRITABLE | connections.inpsel) != 0 {
            return refused("setting a reserved bit of COMPx_CSR");
        }
        if (value & BLANKSEL) >> 20 >= 1 << connections.blanks.len() {
            return refused("a reserved blanking source of a comparator's BLANKSEL (COMPx_CSR)");
        }
        let mut csrs = self.csrs();
        csrs[index] = value;
        if csrs.len() > 1 && csrs.iter().all(|csr| csr & WINMODE != 0) {
            return refused(
                "WINMODE of both comparators, each of which then has the input of the other",
            );
        }
        let on = value & EN != 0;
        if on && self.wiring.rails.is_none() {
            return refused("a comparator on a chip without rails");
        }
        for (index, csr) in csrs.iter().enumerate() {
            if csr & EN != 0 {
                self.inputs(index, &csrs)?;
            }
        }
        let unit = &mut self.units[index];
        if on != unit.enabled.is_some() {
            unit.enabled = on.then(|| cx.time());
            (unit.above, unit.out, unit.due) = (false, false, None);
            (unit.is_unclear, unit.has_warned) = (false, false);
        }
        unit.csr = value;
        self.scaler_follow(cx.time());
        Ok(())
    }

    /// COMPx_CSR of comparator `index`, whose VALUE means nothing before it has
    /// started.
    fn csr_read(&self, index: usize, cx: &mut BusCx) -> u32 {
        let unit = &self.units[index];
        if unit.enabled.is_some_and(|since| cx.time() < self.ready(index, since).latest) {
            cx.report(Finding::busy(cx.time(), "a comparator that has not started yet"));
        }
        unit.csr | if self.value(index, cx) { VALUE } else { 0 }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        // ST's `HAL_COMP_Init` reads COMPx_CSR before it enables the clock. A 0
        // comes in any case, as the register holds one.
        let (index, offset) = ((addr - self.base) as usize / 4, (addr - self.base) % 4);
        let holds_zero = self.units.get(index).is_some_and(|unit| unit.csr == 0);
        if !self.gate.is_on(cx) && holds_zero && offset == 0 && size == Size::Word {
            return Ok(0);
        }
        let index = self.index(addr, size, cx)?;
        Ok(self.csr_read(index, cx))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let index = self.index(addr, size, cx)?;
        self.csr_write(index, value, cx)
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let stops = mode.is_some() && shared.standby.is_none();
        let is_on = self.units.iter().any(|unit| unit.enabled.is_some());
        if stops && shared.lpms > pwr::u5::stop::STOP_2 && is_on {
            return refused(
                "Stop 3 mode, in which the comparators have no function, with EN of COMPx_CSR set",
            );
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.units.iter().any(|unit| unit.csr & LOCK != 0) {
            return refused("a reset by RCC_APB3RSTR of a comparator that is locked");
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
