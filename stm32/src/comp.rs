//! The comparator COMP1 of the STM32U545: RM0456 rev 7 chapter 37, with the
//! limits of DS14216 rev 5 table 118.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes when the comparison, the settings or
//! the output changes.
//!
//! The comparator is high while the voltage of its positive input is at or
//! above that of its negative input. INPSEL selects one of six pins for the
//! first, and INMSEL one of two pins, a channel of the DAC, or a quarter, a
//! half, three quarters or all of VREFINT for the second (tables 354 and 355).
//! The pins have to be in analog mode (section 37.4.2), and an input whose
//! voltage nobody knows is a finding, with which the comparator is low. HYST
//! gives a hysteresis of 15, 30 or 45 mV: the output falls that much below the
//! negative input (figure 320). The offsets of the comparator and of the scaler
//! are 0, their middle.
// TODO: an input above VDDA, the end of its range in table 118, as a finding.
//!
//! The output follows a change of the comparison after the propagation delay,
//! tD, which PWRMODE selects: 40 to 100 ns, 0.5 to 1 µs or 2 to 7 µs, for a
//! step of 200 mV with an overdrive of 100 mV. A comparison that changes back
//! within it changes nothing. It shows at the first edge of HCLK at or after
//! that, in Stop mode too, where the comparator works on (table 360).
//!
//! POLARITY reverses the output, and the output of a timer that BLANKSEL
//! selects holds it low while that is high (figure 321). It then is VALUE, and
//! the signal [`COMP1`], which goes to the pins, to line 17 of EXTI, and to the
//! timers, LPTIMs, SPIs, I2Cs and DMAs. A comparator that is off is low before
//! POLARITY.
// TODO: measure on hardware what VALUE reads with the comparator off and
// POLARITY set.
//!
//! The comparator is low until it has started, tSTART after EN: 5 µs, 25 µs or
//! 80 µs at most. A part of VREFINT, and VREFINT itself, come from the scaler,
//! which INMSEL switches on (section 37.4.8), and which takes tSTART_SCALER,
//! 130 to 220 µs. Reading VALUE before the longest that DS14216 gives is a
//! finding, as another chip may not have started yet.
// TODO: measure on hardware when the scaler starts. Section 37.4.8 has it
// enabled by INMSEL, whose reset value selects it, so the model counts from EN,
// or from a later write of INMSEL that switches the scaler or its bridge on.
//!
//! LOCK makes COMP1_CSR read-only until the chip is reset (section 37.4.3).
//! Closing the clock's gate in RCC stops accesses, not the comparator, which
//! has no clock (it works on in Stop mode).
//!
//! The analog switches of the inputs do not work on VDDA or on the booster
//! (ES0587 rev 6 section 2.8.1). A comparator that has started while
//! SYSCFG_CFGR1 does not have ANASWVDD set and BOOSTEN clear is a finding.
//!
//! Not modelled, and a fault:
//!
//! - an input that the package has no pin for, and a reserved one
//! - WINMODE and WINOUT, which "must be kept at zero" on a chip with one
//!   comparator, and other reserved bits and values
//! - a comparator that is on with VDDA isolated (PWR_SVMCR's ASV clear), or
//!   below 1.58 V
//! - Stop 3 with the comparator on, in which it has no function (table 100)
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
pub use crate::trigger::COMP1;
use crate::trustzone::aware::is_switch_blocked;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, gpio,
    pwr,
};

const CSR: u32 = 0x00;

// COMP1_CSR, section 37.7.1.
const EN: u32 = 1 << 0;
const INMSEL: u32 = 0xF << 4;
const INPSEL: u32 = 0b111 << 8;
/// WINMODE and WINOUT.
const WINDOW: u32 = 1 << 11 | 1 << 14;
const POLARITY: u32 = 1 << 15;
const HYST: u32 = 0b11 << 16;
const PWRMODE: u32 = 0b11 << 18;
const BLANKSEL: u32 = 0x1F << 20;
const VALUE: u32 = 1 << 30;
const LOCK: u32 = 1 << 31;
const WRITABLE: u32 = EN | INMSEL | INPSEL | POLARITY | HYST | PWRMODE | BLANKSEL | LOCK;

/// The registers, with the reset value of section 37.7.1. The STM32U545 has no
/// COMP2 (table 6 note 1).
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "COMP1_CSR", offset: CSR, reset: Some(0) }];

/// The signals on the pins.
pub const SIGNALS: &[(&str, Direction)] = &[("COMP1_OUT", Direction::Out)];

/// The additional functions of the positive inputs by INPSEL, and of the
/// negative inputs from INMSEL 0110 on: tables 354 and 355. Table 353 has six
/// positive inputs on the STM32U545 as table 354 does.
const PLUS: [&str; 6] =
    ["COMP1_INP1", "COMP1_INP2", "COMP1_INP3", "COMP1_INP4", "COMP1_INP5", "COMP1_INP6"];
const MINUS: [&str; 2] = ["COMP1_INM1", "COMP1_INM2"];

/// tim1_oc5, tim2_oc3 and tim3_oc3, by their bit of BLANKSEL: table 358.
const BLANKS: [&str; 3] = ["TIM1_OC5", "TIM2_CH3", "TIM3_CH3"];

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

const ISOLATED: &str = "COMP1 on with VDDA isolated (ASV in PWR_SVMCR clear)";
const NOT_ANALOG: &str = "an input of COMP1 on a pin that is not in analog mode (GPIOx_MODER)";
const SWITCHES: &str = "COMP1, whose I/O analog switches do not work without ANASWVDD set and \
                        BOOSTEN clear in SYSCFG_CFGR1 (ES0587 rev 6 section 2.8.1)";

/// Add the comparator.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        wiring: Arc::new(Wiring::new(chip, cx)),
        csr: 0,
        enabled: None,
        scaler_since: Time::ZERO,
        above: false,
        is_clear: true,
        has_warned: false,
        due: None,
        out: false,
        driven: None,
        aimed: None,
        aimed_at: Time::ZERO,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A pin that is an input: its port and its number there.
type Pad = (char, usize);

/// What the comparator is connected to.
struct Wiring {
    out: DriverId,
    /// The pads of the inputs, if the package has them.
    plus: [Option<Pad>; 6],
    minus: [Option<Pad>; 2],
    dac: [NetId; 2],
    blanks: [NetId; 3],
    /// ASV of PWR, and ANASWVDD and BOOSTEN of SYSCFG.
    asv: NetId,
    switches: [NetId; 2],
    /// What compares, on a chip with rails.
    analog: Option<Analog>,
    /// This chip's internal reference, in volts.
    vrefint: f64,
    /// By PWRMODE: see [`Regs::speed`].
    delay: [Time; 3],
    start: [StartUp; 3],
    scaler_start: StartUp,
}

struct Analog {
    gnd: NetId,
    vdda: NetId,
    /// The comparator proper, which COMP1_CSR aims at its inputs.
    crossing: InputId,
}

impl Wiring {
    fn new(chip: &Description, cx: &mut Context) -> Self {
        let pad = |signal: &str| chip.pad_of(signal).map(|pad| gpio(pad).expect("a GPIO"));
        let out = cx.signal(COMP1);
        let rails = cx.sim.rails(cx.sim.component());
        let analog = rails.map(|rails| {
            let (gnd, vdda) = (rails.gnd, cx.vdda.unwrap_or(rails.vcc));
            let (net, against, volts) = resting(gnd);
            let nets = cx.sim.nets_mut();
            // So that VDDA rising to that, and falling below it, is a change of
            // its net.
            nets.crossing_add(vdda, gnd, Voltage::from_mv(LEAST_VDDA), Time::ZERO);
            Analog {
                gnd,
                vdda,
                crossing: nets.crossing_add_movable(net, against, volts, Time::ZERO),
            }
        });
        Wiring {
            out: cx.sim.driver_add(out, INTERNAL),
            plus: PLUS.map(pad),
            minus: MINUS.map(pad),
            dac: OUTPUTS.map(|name| cx.signal(name)),
            blanks: BLANKS.map(|name| cx.signal(name)),
            asv: cx.signal(pwr::u5::ASV_SET),
            switches: [ANASWVDD, BOOSTEN].map(|name| cx.signal(name)),
            analog,
            vrefint: cx.voltages.get("VREFINT").expect("the chip has a VREFINT").as_volts(),
            delay: DELAY.map(|symbol| cx.time(symbol)),
            start: START.map(|symbol| StartUp::of(chip, symbol, cx)),
            scaler_start: StartUp::of(chip, "tSTART_SCALER", cx),
        }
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
    let fixed = [wiring.asv].into_iter().chain(wiring.switches).chain(wiring.blanks);
    let fixed: Vec<_> = fixed.chain(wiring.analog.iter().map(|analog| analog.vdda)).collect();
    loop {
        let wake = cx.access(|regs, bus| {
            let wake = regs.catch_up(bus);
            regs.drive_out(bus);
            wake.unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let input = cx.regs(|regs| regs.enabled.and(regs.aimed)).map(|(net, ..)| net);
        let Some(input) = input else {
            // The timers' blanking counts for a comparator that is off too.
            let blanks = wiring.blanks.iter().map(|&net| cx.changed(net));
            first([cx.written()].into_iter().chain(blanks)).await;
            continue;
        };
        let nets = fixed.iter().copied().chain([input]).map(|net| cx.changed(net));
        let cycles = wake.map(|cycle| cx.until(cycle));
        first([cx.written(), cx.clock_changed()].into_iter().chain(cycles).chain(nets)).await;
    }
}

/// The inputs that COMP1_CSR selects.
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

/// The registers, and the comparator behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    wiring: Arc<Wiring>,
    /// COMP1_CSR, but for VALUE.
    csr: u32,
    /// Since when it is on.
    enabled: Option<Time>,
    /// Since when INMSEL selects the scaler, with or without its bridge.
    scaler_since: Time,
    /// The comparison.
    above: bool,
    /// The voltages of the inputs were known when last looked at.
    is_clear: bool,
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
fn scaler(csr: u32) -> u32 {
    match (csr & INMSEL) >> 4 {
        0..3 => 2,
        3 => 1,
        _ => 0,
    }
}

impl Regs {
    /// 0 in high speed mode, 1 in medium mode and 2 in ultra-low-power mode.
    fn speed(&self) -> usize {
        match (self.csr & PWRMODE) >> 18 {
            0 => 0,
            1 | 2 => 1,
            _ => 2,
        }
    }

    fn analog(&self) -> &Analog {
        self.wiring.analog.as_ref().expect("EN needs it")
    }

    /// The inputs that `csr` selects.
    fn inputs(&self, csr: u32) -> Result<Inputs, PeripheralFault> {
        let on_package = |pad: Option<Pad>| match pad {
            Some(pad) => Ok(pad),
            None => refused("an input of COMP1 that the package has no pin for"),
        };
        let Some(&plus) = self.wiring.plus.get(((csr & INPSEL) >> 8) as usize) else {
            return refused("a reserved input of COMP1_CSR's INPSEL");
        };
        let minus = match (csr & INMSEL) >> 4 {
            quarters @ 0..4 => Minus::Scaler(self.wiring.vrefint * f64::from(quarters + 1) / 4.0),
            channel @ (4 | 5) => Minus::Dac(self.wiring.dac[channel as usize - 4]),
            pin @ 6..8 => Minus::Pin(on_package(self.wiring.minus[pin as usize - 6])?),
            _ => return refused("a reserved input of COMP1_CSR's INMSEL"),
        };
        Ok(Inputs { plus: on_package(plus)?, minus })
    }

    /// When the comparator, on since `since`, has started, and the scaler with
    /// it.
    fn ready(&self, since: Time) -> Started {
        let ready = Started::after(since, self.wiring.start[self.speed()]);
        if scaler(self.csr) == 0 {
            return ready;
        }
        let since = since.max(self.scaler_since);
        ready.max(Started::after(since, self.wiring.scaler_start))
    }

    /// What the crossing compares, by the comparison so far.
    fn aim_at(&self, inputs: &Inputs, cx: &BusCx) -> Aim {
        let net = |(port, pin): Pad| cx.shared::<Shared>().inputs[&port].pads[pin].net;
        let (against, volts) = match inputs.minus {
            Minus::Pin(pad) => (net(pad), 0.0),
            Minus::Dac(net) => (net, 0.0),
            Minus::Scaler(volts) => (self.analog().gnd, volts),
        };
        let hysteresis = HYSTERESIS[((self.csr & HYST) >> 16) as usize];
        let volts = if self.above { volts - hysteresis } else { volts };
        (net(inputs.plus), against, Voltage::from_uv((volts * 1e6).round() as i64))
    }

    /// Have the crossing compare `aim`, so that it wakes the function.
    fn aim(&mut self, aim: Aim, cx: &mut BusCx) {
        if self.aimed != Some(aim) {
            (self.aimed, self.aimed_at) = (Some(aim), cx.time());
            let (net, against, volts) = aim;
            cx.crossing_aim(self.analog().crossing, net, against, volts);
        }
    }

    /// What the comparator needs to work on `inputs`, once it has started.
    fn check(&mut self, inputs: &Inputs, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_high = |net| cx.nets.level(net) == Level::High;
        if !is_high(self.wiring.asv) {
            return undefined(ISOLATED);
        }
        let &Analog { gnd, vdda, .. } = self.analog();
        match cx.nets.crossing(vdda, gnd, Voltage::from_mv(LEAST_VDDA)) {
            Level::High => {}
            Level::Low => return undefined("COMP1 on with VDDA below 1.58 V"),
            _ => return refused("COMP1 with no voltage known for VDDA"),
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
                "COMP1, which is not secure, on a secure pin, whose switch stays open",
            );
        }
        let [on_vdd, booster] = self.wiring.switches.map(is_high);
        let works = on_vdd && !booster;
        if !works && !self.has_warned {
            cx.report(Finding::erratum(cx.time(), SWITCHES));
        }
        self.has_warned = !works;
        Ok(())
    }

    /// Whether the comparator is high now, by the voltages of its inputs. One
    /// that nobody knows is a finding.
    fn compare(&mut self, inputs: &Inputs, cx: &mut BusCx) -> bool {
        let (net, against, volts) = self.aim_at(inputs, cx);
        let level = cx.nets.crossing(net, against, volts);
        let is_clear = matches!(level, Level::High | Level::Low);
        if self.is_clear && !is_clear {
            let gnd = self.analog().gnd;
            let is_unknown = |&net: &NetId| cx.nets.voltage(net, gnd).is_none();
            let net = [net, against].into_iter().find(is_unknown).unwrap_or(net);
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        self.is_clear = is_clear;
        level == Level::High
    }

    /// Bring the output up to the cycle being processed. The next cycle at
    /// which something changes by itself.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(since) = self.enabled else {
            if let Some(analog) = &self.wiring.analog {
                self.aim(resting(analog.gnd), cx);
            }
            return Ok(None);
        };
        self.pass_on(cx);
        let inputs = self.inputs(self.csr)?;
        let (now, ready) = (cx.time(), self.ready(since).chip);
        if now >= ready {
            self.check(&inputs, cx)?;
        }
        // Other inputs than before are compared from now on.
        self.aim(self.aim_at(&inputs, cx), cx);
        let above = now >= ready && self.compare(&inputs, cx);
        if above != self.above {
            self.above = above;
            // The crossing knows when, between two cycles.
            let crossed = cx.nets.reading_stretch_at(self.analog().crossing, now).0;
            let since = crossed.max(self.aimed_at).max(ready).min(now);
            self.due = match self.due {
                Some(_) => None,
                None => Some(since + self.wiring.delay[self.speed()]),
            };
            self.pass_on(cx);
        }
        self.aim(self.aim_at(&inputs, cx), cx);
        let starts = (now < ready).then_some(ready);
        Ok([self.due, starts].into_iter().flatten().min().map(|at| cx.clock.edge_at_or_after(at)))
    }

    /// Pass the comparison on to the output, once it is due.
    fn pass_on(&mut self, cx: &BusCx) {
        if self.due.is_some_and(|due| cx.cycle >= cx.clock.edge_at_or_after(due)) {
            (self.out, self.due) = (self.above, None);
        }
    }

    /// The output, after POLARITY and blanking.
    fn output(&self, cx: &BusCx) -> bool {
        let selected = |(bit, net): (u32, &NetId)| {
            self.csr >> (20 + bit) & 1 != 0 && cx.nets.level(*net) == Level::High
        };
        let is_blank = (0..).zip(&self.wiring.blanks).any(selected);
        self.out != (self.csr & POLARITY != 0) && !is_blank
    }

    fn drive_out(&mut self, cx: &mut BusCx) {
        let high = self.output(cx);
        if self.driven != Some(high) {
            self.driven = Some(high);
            cx.drive(self.wiring.out, if high { Drive::High } else { Drive::Low });
        }
    }

    // ---- registers ----

    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("COMP with its clock disabled in RCC_APB3ENR");
        }
        let offset = addr - self.base;
        if offset & !3 != CSR {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to COMP narrower than a word");
        }
        Ok(offset)
    }

    fn csr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.csr & LOCK != 0 {
            return Ok(());
        }
        // VALUE is read-only.
        let value = value & !VALUE;
        if value & WINDOW != 0 {
            return refused("the window mode of COMP1, on a chip with one comparator");
        }
        if value & !WRITABLE != 0 {
            return refused("setting a reserved bit of COMP1_CSR");
        }
        if (value & BLANKSEL) >> 20 >= 1 << BLANKS.len() {
            return refused("a reserved blanking source of COMP1_CSR's BLANKSEL");
        }
        let on = value & EN != 0;
        if on {
            if self.wiring.analog.is_none() {
                return refused("COMP1 on a chip without rails");
            }
            self.inputs(value)?;
        }
        if scaler(value) > scaler(self.csr) {
            self.scaler_since = cx.time();
        }
        if on != self.enabled.is_some() {
            self.enabled = on.then(|| cx.time());
            (self.above, self.out, self.due) = (false, false, None);
            (self.is_clear, self.has_warned) = (true, false);
        }
        self.csr = value;
        Ok(())
    }

    /// VALUE, which means nothing before the comparator has started.
    fn value(&self, cx: &mut BusCx) -> u32 {
        if self.enabled.is_some_and(|since| cx.time() < self.ready(since).latest) {
            cx.report(Finding::busy(cx.time(), "a comparator that has not started yet"));
        }
        if self.output(cx) { VALUE } else { 0 }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        // ST's `HAL_COMP_Init` reads COMP1_CSR before it enables the clock. A 0
        // comes in any case, as the register holds one.
        if !self.gate.is_on(cx) && self.csr == 0 && addr == self.base && size == Size::Word {
            return Ok(0);
        }
        self.offset(addr, size, cx)?;
        Ok(self.csr | self.value(cx))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.offset(addr, size, cx)?;
        self.csr_write(value, cx)
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        // Standby and Shutdown reset it.
        let stops = mode.is_some() && shared.standby.is_none();
        if stops && shared.lpms > pwr::u5::stop::STOP_2 && self.enabled.is_some() {
            return refused("Stop 3 mode, in which COMP1 has no function, with COMP1_CSR's EN set");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.csr & LOCK != 0 {
            return refused("a reset by RCC_APB3RSTR of a comparator that is locked");
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
