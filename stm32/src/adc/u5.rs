//! What the ADCs of the STM32U5 share: their kernel clock, the voltages
//! that they convert, and what they need to do it.
//!
//! The sections and tables cited are those of RM0456 rev 7, unless they name
//! the datasheet, DS14216 rev 5.

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Measured, Time};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use super::{hasty, volts};
use crate::gate::Gate;
use crate::limits::{least, longest};
use crate::pwr::u5::ASV_SET;
use crate::rcc::u5::kernels::{AdcDac, Source};
use crate::syscfg::u5::{ANASWVDD, BOOSTEN};
use crate::trustzone::aware::is_switch_blocked;
use crate::{Context, Description, Shared, gpio};

// ADC_CCR, sections 33.7.2 and 34.7.18.
pub const PRESC: u32 = 0xF << 18;
pub const VREFEN: u32 = 1 << 22;
pub const VSENSESEL: u32 = 1 << 23;
pub const VBATEN: u32 = 1 << 24;
pub const CCR_BITS: u32 = PRESC | VREFEN | VSENSESEL | VBATEN;

/// What PRESC divides by.
pub const DIVIDERS: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];

/// The least VDDA of the ADCs: DS14216 tables 105 and 108.
const LEAST_VDDA: f64 = 1.62;

/// How near two voltages are that count as the same, in volts.
const NEAR: f64 = 1e-6;

/// The temperatures that the sensor measures, in °C: TJ of DS14216 table 33.
const SENSED: std::ops::RangeInclusive<f64> = -40.0..=130.0;

/// What reads the pins, for the findings.
const BY: &str = "an ADC input";

pub const NO_CLOCK: &str = "an ADC with its kernel clock (ADCDACSEL) off";

pub fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

pub fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Report an ADC that is started too seldom or clocked outside its range.
pub fn off_speed(by: &'static str, cx: &mut BusCx) {
    let (kind, time) = (FindingKind::ClockFrequency, cx.time());
    cx.report(Finding { kind, net: None, time, by, component: () });
}

/// The clock of an ADC. A tick is half a cycle of the kernel clock, counted as
/// [`AdcDac`] counts its edges.
pub struct Clock {
    pub kernel: AdcDac,
    pub divider: u64,
}

impl Clock {
    /// The kernel clock that RCC selects, divided by `divider`, or None if it
    /// does not run at `time`.
    ///
    /// Section 11.4.13: "The ADC clock ratio must be around 50 %. For this
    /// reason, the AHB clock, when selected as ADC clock, must not be divided
    /// with HPRE prescaler. If pll2_r_ck is selected as ADC clock, the PLL2R
    /// division factor must be even".
    pub fn at(time: Time, divider: u64, cx: &BusCx) -> Result<Option<Clock>, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        match (AdcDac::source(shared), &shared.u5.counted.pll2_r) {
            (Source::Pclk, _) if shared.hpre != 1 => {
                return undefined("an ADC on HCLK (ADCDACSEL) with HCLK divided by HPRE");
            }
            (Source::Pll2R, Some((_, by))) if !by.is_multiple_of(2) => {
                return undefined("an ADC on PLL2's output R (ADCDACSEL) with an odd PLL2R");
            }
            _ => {}
        }
        Ok(AdcDac::at(time, shared).map(|kernel| Clock { kernel, divider }))
    }

    /// The same now, when it has to run.
    pub fn now(divider: u64, cx: &BusCx) -> Result<Clock, PeripheralFault> {
        match Self::at(cx.time(), divider, cx)? {
            Some(clock) => Ok(clock),
            None => refused(NO_CLOCK),
        }
    }

    /// The tick of the first edge at or after `time`.
    pub fn tick(&self, time: Time, cx: &BusCx) -> u64 {
        2 * self.kernel.edge_at_or_after(time, cx)
    }

    pub fn time(&self, tick: u64, cx: &BusCx) -> Time {
        let before = self.kernel.edge(tick / 2, cx);
        if tick.is_multiple_of(2) {
            return before;
        }
        before + Time::from_ps((self.kernel.edge(tick / 2 + 1, cx) - before).as_ps() / 2)
    }

    /// The first cycle of HCLK at or after `tick`.
    pub fn cycle(&self, tick: u64, cx: &BusCx) -> u64 {
        match self.kernel {
            AdcDac::Hclk => tick.div_ceil(2),
            _ => cx.clock.edge_at_or_after(self.time(tick, cx)),
        }
    }

    /// The ticks of `halves` half cycles of the ADC's clock.
    pub fn ticks(&self, halves: u64) -> u64 {
        halves * self.divider
    }

    /// The time that `halves` half cycles of the ADC's clock take.
    pub fn duration(&self, halves: u64, cx: &BusCx) -> Time {
        Time::from_ps(halves * 1_000_000_000_000 / (2 * self.hz(cx)))
    }

    /// The frequency of the ADC's clock.
    pub fn hz(&self, cx: &BusCx) -> u64 {
        self.kernel.hz(cx) / self.divider
    }
}

/// The clock that RCC has to keep for an ADC.
#[derive(Clone, Copy, Default)]
pub struct User(Option<Source>);

impl User {
    /// Have RCC keep the kernel clock of the ADC at `gate` while it `is_on`.
    pub fn follow(&mut self, is_on: bool, gate: Gate, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        let user = is_on.then(|| AdcDac::source(shared));
        if user != self.0 {
            shared.u5.counted.user_remove(gate);
            if let Some(source) = user {
                shared.u5.counted.user_add(gate, source);
            }
            self.0 = user;
        }
    }
}

/// A channel inside the chip that both ADCs have.
#[derive(Clone, Copy)]
pub enum Inside {
    Vrefint,
    Vsense,
    Vbat,
}

/// ADC_CCR, and when it switched the sources inside the chip on.
#[derive(Clone, Copy)]
pub struct Common {
    pub ccr: u32,
    vrefint_since: Time,
    vsense_since: Time,
}

impl Common {
    pub const RESET: Common =
        Common { ccr: 0, vrefint_since: Time::ZERO, vsense_since: Time::ZERO };

    /// What PRESC divides by.
    pub fn divider(&self) -> u64 {
        DIVIDERS[((self.ccr & PRESC) >> 18) as usize]
    }

    /// Whether PRESC of `value` is reserved.
    pub fn is_reserved(value: u32) -> bool {
        (value & PRESC) >> 18 >= DIVIDERS.len() as u32
    }

    pub fn set(&mut self, value: u32, now: Time) {
        let set = value & !self.ccr;
        if set & VREFEN != 0 {
            self.vrefint_since = now;
        }
        if set & VSENSESEL != 0 {
            self.vsense_since = now;
        }
        self.ccr = value;
    }

    /// Refuse a channel that is off.
    pub fn channel_check(&self, channel: Inside) -> Result<(), PeripheralFault> {
        let (bit, what) = match channel {
            Inside::Vrefint => {
                (VREFEN, "a conversion of VREFINT with VREFEN in the ADC's CCR clear")
            }
            Inside::Vsense => {
                (VSENSESEL, "a conversion of VSENSE with VSENSESEL in the ADC's CCR clear")
            }
            Inside::Vbat => (VBATEN, "a conversion of VBAT with VBATEN in the ADC's CCR clear"),
        };
        if self.ccr & bit == 0 { undefined(what) } else { Ok(()) }
    }
}

/// The net and the pad of a channel that is a pin.
pub type Input = (NetId, (char, usize));

/// The pin of `channel` of the ADC `name`, if the package has it.
pub fn input(name: &str, channel: usize, chip: &Description, cx: &mut Context) -> Option<Input> {
    let pad = chip.pad_of(&format!("{name}_IN{channel}"))?;
    Some((cx.pin(pad), gpio(pad).expect("a GPIO")))
}

/// What the ADCs convert, and what they need for it.
pub struct Analog {
    pub gnd: NetId,
    vdda: NetId,
    vref: NetId,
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
    /// The ADC's name.
    name: String,
    /// The longest start-up times and the least sampling times.
    vrefint_start: Time,
    vsense_start: Time,
    vrefint_sampling: Time,
    vsense_sampling: Time,
    vbat_sampling: Time,
}

impl Analog {
    /// Those of the ADC `name`, on a chip with rails.
    pub fn new(name: &str, chip: &Description, cx: &mut Context) -> Option<Analog> {
        let rails = cx.sim.rails(cx.sim.component())?;
        Some(Analog {
            gnd: rails.gnd,
            vdda: cx.vdda.unwrap_or(rails.vcc),
            vref: cx.reference(chip).unwrap_or(rails.vcc),
            vbat: cx.vbat,
            asv: cx.signal(ASV_SET),
            switches: [ANASWVDD, BOOSTEN].map(|name| cx.signal(name)),
            vrefint: volts(&cx.voltages, "VREFINT"),
            v30: volts(&cx.voltages, "V30"),
            slope: volts(&cx.voltages, "Avg_Slope"),
            temperature: cx.temperature.clone(),
            is_revision_z: cx.revision.as_ref().is_some_and(|revision| revision.name == "Z"),
            name: name.into(),
            vrefint_start: longest(chip, "tstart_vrefint"),
            vsense_start: longest(chip, "tSTART(TS_BUF)"),
            vrefint_sampling: least(chip, "tS_vrefint"),
            vsense_sampling: least(chip, "tS_temp"),
            vbat_sampling: least(chip, "tS_VBAT"),
        })
    }

    /// VDDA, which has to be there, in volts.
    pub fn supply(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        if cx.nets.level(self.asv) != Level::High {
            return undefined("an ADC on with VDDA isolated (ASV in PWR_SVMCR clear)");
        }
        match cx.nets.voltage(self.vdda, self.gnd) {
            Some(volts) if volts < LEAST_VDDA => undefined("an ADC on with VDDA below 1.62 V"),
            Some(volts) => Ok(volts),
            None => refused("an ADC with no voltage known for VDDA"),
        }
    }

    /// VREF+ with VDDA at `vdda`, in volts. It has to be `least` or more, and
    /// VDDA or less.
    pub fn reference(&self, vdda: f64, least: f64, cx: &BusCx) -> Result<f64, PeripheralFault> {
        match cx.nets.voltage(self.vref, self.gnd) {
            Some(volts) if volts < least - NEAR => {
                undefined("an ADC conversion with VREF+ below its minimum")
            }
            Some(volts) if volts > vdda + NEAR => {
                undefined("an ADC conversion with VREF+ above VDDA")
            }
            Some(volts) => Ok(volts),
            None => refused("an ADC conversion with no voltage known for VREF+"),
        }
    }

    /// The voltage of `channel`, sampled for `sampled`.
    pub fn inside(
        &self,
        channel: Inside,
        common: &Common,
        sampled: Time,
        cx: &mut BusCx,
    ) -> Result<f64, PeripheralFault> {
        let (least, ready_at) = match channel {
            Inside::Vrefint => (self.vrefint_sampling, common.vrefint_since + self.vrefint_start),
            Inside::Vsense => (self.vsense_sampling, common.vsense_since + self.vsense_start),
            Inside::Vbat => (self.vbat_sampling, Time::ZERO),
        };
        sample_check(sampled, least, cx);
        if cx.time() < ready_at {
            hasty("an ADC conversion within the start-up time of VREFINT or VSENSE", cx);
        }
        match channel {
            Inside::Vrefint => Ok(self.vrefint),
            Inside::Vsense => self.sensor(cx),
            Inside::Vbat => {
                let volts = self.vbat.and_then(|vbat| cx.nets.voltage(vbat, self.gnd));
                volts.map_or_else(
                    || refused("an ADC with no voltage known for VBAT"),
                    |volts| Ok(volts / 4.0),
                )
            }
        }
    }

    /// The voltage of the temperature sensor.
    fn sensor(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let temperature = self.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, cx.time())) else {
            return refused(
                "the ADCs' temperature sensor without a temperature for it to measure \
                 (Config::temperature, or the Die of a part built by name)",
            );
        };
        if !SENSED.contains(&celsius) {
            return undefined("the ADCs' temperature sensor outside -40 to 130 degrees C");
        }
        Ok(self.v30 + self.slope * (celsius - 30.0))
    }

    /// The voltage of a pin. One that nobody knows is a finding.
    pub fn pin(
        &self,
        (net, (port, pin)): Input,
        vdda: f64,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        if cx.shared::<Shared>().inputs[&port].analog >> pin & 1 == 0 {
            return undefined("an ADC channel on a pin that is not in analog mode");
        }
        if is_switch_blocked((port, pin), &self.name, cx.shared::<Shared>()) {
            return undefined("an ADC that is not secure on a secure pin, whose switch stays open");
        }
        self.switches_check(vdda, cx);
        Ok(self.voltage(net, cx))
    }

    /// The voltage of `net`. One that nobody knows is a finding.
    pub fn voltage(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = cx.nets.voltage(net, self.gnd);
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        }
        volts
    }

    /// Report I/O analog switches on a supply on which they do not work.
    fn switches_check(&self, vdda: f64, cx: &mut BusCx) {
        let [on_vdd, booster] = self.switches.map(|net| cx.nets.level(net) == Level::High);
        if self.is_revision_z {
            if !on_vdd || booster {
                let by = "an ADC, whose I/O analog switches do not work without ANASWVDD set and \
                          BOOSTEN clear in SYSCFG_CFGR1 (ES0587 rev 6 section 2.5.4)";
                cx.report(Finding::erratum(cx.time(), by));
            }
        } else if vdda < 2.4 && !on_vdd && !booster {
            hasty("an ADC sample with VDDA below 2.4 V and ANASWVDD and BOOSTEN clear", cx);
        }
    }
}

/// Report a sample of a channel inside the chip that took `sampled`, shorter
/// than its `least`.
pub fn sample_check(sampled: Time, least: Time, cx: &mut BusCx) {
    if sampled < least {
        hasty("an ADC sample of a channel inside the chip, shorter than its tS", cx);
    }
}

/// The last sampling phases of ADC1 or ADC2, which disturb ADC4 through VREF+.
#[derive(Clone, Debug, Default)]
pub struct Samplings {
    /// ADC4 is enabled, and the ADC has to tell it of them.
    pub is_heard: bool,
    /// From when until when each is, the last ones only.
    pub recent: VecDeque<(Time, Time)>,
    /// The ADC's PRESC divides.
    pub is_divided: bool,
}

impl Samplings {
    /// ADC4 looks for two of them.
    const KEPT: usize = 4;

    pub fn push(&mut self, sampling: (Time, Time), is_divided: bool) {
        self.recent.push_back(sampling);
        if self.recent.len() > Self::KEPT {
            self.recent.pop_front();
        }
        self.is_divided = is_divided;
    }

    /// The last one is over at `now`, if not before.
    pub fn cut(&mut self, now: Time) {
        if let Some((start, end)) = self.recent.pop_back()
            && start < now
        {
            self.recent.push_back((start, end.min(now)));
        }
    }
}

/// The signals ADC_AWDx_OUT of an ADC.
pub struct Outs([DriverId; 3]);

impl Outs {
    pub fn new(signals: [&str; 3], cx: &mut Context) -> Outs {
        Outs(signals.map(|signal| {
            let net = cx.signal(signal);
            cx.sim.driver_add(net, Electrical::PLACEHOLDER)
        }))
    }

    pub fn drive(&self, which: usize, level: bool, cx: &mut BusCx) {
        cx.drive(self.0[which], if level { Drive::High } else { Drive::Low });
    }

    /// Drive them all low.
    pub fn reset(&self, cx: &mut BusCx) {
        for which in 0..self.0.len() {
            self.drive(which, false, cx);
        }
    }
}

#[cfg(test)]
pub mod tests;
