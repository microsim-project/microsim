//! The ADC and the temperature sensor: RP2040-datasheet build 4c5ccacb2c2f
//! section 4.9, and the RP2350's, section 12.4 of its datasheet. Without
//! another word, sections and tables are the RP2040's.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Adc`], and [`run`] makes the conversions. It is in the clock domain of
//! `clk_adc`, which "Must be 48 MHz" (section 2.15.3.1), and counts its cycles.
//!
//! # What is modelled
//!
//! One-shot and free-running conversions, the latter at the pace of DIV, the
//! round robin, the FIFO with its interrupt, and DREQ_ADC (see
//! [`crate::dreq`]).
//!
//! The result is the nearest code to 4096 × V / ADC_AVDD, at most 4095. V is
//! the voltage of the pin's net above ground, whatever else the pin's pad does.
//! A floating pin, or one at a voltage that nobody knows, is a finding, and
//! converts to 0. ADC_AVDD is IOVDD's supply where the board has no net for its
//! pin. The noise, INL and DNL of sections 4.9.3 and 4.9.4 have no model, nor
//! has erratum RP2040-E11: the converter is ideal. So a conversion never has an
//! error, and the flags for one read as 0.
//!
//! The last input is the temperature sensor, whose voltage is the typical one
//! of section 4.9.5. The test gives the temperature, as `Config::temperature`.
//!
//! The RP2350's is the same, without the erratum. The RP2350B has other pins
//! and more of them. On revision A2 the inputs of the pads leak (erratum
//! RP2350-E9): the voltage of a pin between the thresholds, whose pad has its
//! input enabled, is a finding, unless something drives or supplies it.
//!
//! # Timing model
//!
//! CS.READY rises [`POWER_UP`] cycles after a write sets CS.EN. A start by a
//! write begins the conversion [`START`] cycles later, READY is low from the
//! write, and the result comes [`CONVERSION`] cycles after the beginning. READY
//! rises [`SETTLE`] cycles after the result. The input is sampled as the
//! conversion begins. An RP2040 B1 has given these delays, and the RP2350's are
//! taken to be the same.
//!
//! START_ONCE while READY is low does nothing, on the RP2040 B1 too.
//!
//! In free-running mode the pacing timer triggers the conversions. It counts
//! from the last write to DIV, whatever START_MANY is. A trigger during a
//! conversion is lost, and on the RP2040 B1 so was one at the edge that ends a
//! conversion: with INT at 95 it converted every 192 cycles. With DIV at 0,
//! each conversion begins as the last one ends. A write that clears START_MANY
//! lets the conversion under way finish, and one that clears EN ends it without
//! a result.
//!
//! The FIFO's interrupt is requested from the edge after the one that the FIFO
//! reaches the threshold at.
//!
//! # Faults
//!
//! What the datasheet does not cover:
//!
//! - enabling the ADC while `clk_adc` is not at 48 MHz, and a change of
//!   `clk_adc` while it is enabled
//! - a start without EN, and START_MANY in the write that sets EN or before the
//!   ADC is powered up
//! - an input that the chip does not have, in AINSEL or RROBIN. On an RP2040
//!   B1, inputs 5 to 7 gave about what the input before them had
//! - the temperature sensor with TS_EN clear, or without a temperature
//! - DREQ_EN with a THRESH other than 1, as the threshold "should be set to 1"
//!   (section 4.9.2.5)
//! - a core's read of the FIFO while the DMA serves it, as "the user must not
//!   access a FIFO which is currently being serviced by the DMA" (section
//!   2.5.3.2)
// TODO: measure on hardware: how long after a start the input is sampled, what
// START_MANY does before the ADC is powered up, and what the DREQ does with a
// THRESH other than 1.

use std::collections::{BTreeMap, VecDeque};

use microsim_core::chip::SupplyPin;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::sim::{self, Measured, first};
use microsim_core::{Finding, PeripheralFault};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::dreq::Dreq;

#[cfg(all(test, feature = "rp2040"))]
mod tests;

const CS: u32 = 0x00;
const RESULT: u32 = 0x04;
const FCS: u32 = 0x08;
const FIFO: u32 = 0x0C;
const DIV: u32 = 0x10;
const INTR: u32 = 0x14;
const INTE: u32 = 0x18;
const INTF: u32 = 0x1C;
const INTS: u32 = 0x20;

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CS", offset: CS, reset: Some(0) },
    Modelled { name: "RESULT", offset: RESULT, reset: Some(0) },
    Modelled { name: "FCS", offset: FCS, reset: Some(EMPTY) },
    Modelled { name: "FIFO", offset: FIFO, reset: None },
    Modelled { name: "DIV", offset: DIV, reset: Some(0) },
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS, reset: Some(0) },
];

// CS (table 589).
const RROBIN: u32 = 16;
const AINSEL: u32 = 12;
const ERR_STICKY: u32 = 1 << 10;
const READY: u32 = 1 << 8;
const START_MANY: u32 = 1 << 3;
const START_ONCE: u32 = 1 << 2;
const TS_EN: u32 = 1 << 1;
const EN: u32 = 1 << 0;
/// The read-write bits besides AINSEL and RROBIN.
const CS_RW: u32 = START_MANY | TS_EN | EN;

// FCS (table 591).
const THRESH: u32 = 0xF << 24;
const OVER: u32 = 1 << 11;
const UNDER: u32 = 1 << 10;
const FULL: u32 = 1 << 9;
const EMPTY: u32 = 1 << 8;
const DREQ_EN: u32 = 1 << 3;
const ERR: u32 = 1 << 2;
const SHIFT: u32 = 1 << 1;
const FCS_EN: u32 = 1 << 0;
const FCS_RW: u32 = THRESH | DREQ_EN | ERR | SHIFT | FCS_EN;

/// INT and FRAC of DIV (table 593).
const DIV_RW: u32 = 0x00FF_FFFF;

/// The one interrupt of INTR, INTE, INTF and INTS (tables 594 to 597).
const FIFO_INTERRUPT: u32 = 1 << 0;

/// The "few clock cycles" from CS.EN to CS.READY (section 4.9.2): 11 to 13 on
/// an RP2040 B1.
const POWER_UP: u64 = 12;
/// The cycles from a write that starts a conversion to its beginning. On an
/// RP2040 B1, the first sample of free-running conversions reached the FIFO
/// about 7 cycles after the 96 of its conversion.
const START: u64 = 7;
/// The cycles from the result to CS.READY. On an RP2040 B1, READY was low for
/// 14 cycles more than the 96 of a conversion, of which [`START`] are before
/// it.
const SETTLE: u64 = 7;
/// "Capturing a sample takes 96 clock cycles" (section 4.9.2).
const CONVERSION: u64 = 96;
/// The "8-entry FIFO" (section 4.9.2.4).
const DEPTH: usize = 8;

/// What differs between the ADCs of the chips.
pub(crate) struct Variant {
    /// The pin of input 0. The others are on the next ones.
    first_pin: usize,
    /// The input after those of the pins, which is the temperature sensor.
    sensor: usize,
    /// The bits of CS that are AINSEL and RROBIN.
    ainsel: u32,
    rrobin: u32,
}

/// Section 4.9.2.1: AINSEL 0 to 3 are GPIO26 to GPIO29. Table 589.
#[cfg(feature = "rp2040")]
pub(crate) static RP2040: Variant =
    Variant { first_pin: 26, sensor: 4, ainsel: 7 << AINSEL, rrobin: 0x1F << RROBIN };

/// RP2350 datasheet, tables 1171 and 1174: the RP2350A has the pins of the
/// RP2040.
#[cfg(feature = "rp2350")]
pub(crate) static RP2350A: Variant =
    Variant { first_pin: 26, sensor: 4, ainsel: 0xF << AINSEL, rrobin: 0x1FF << RROBIN };

/// RP2350 datasheet, tables 1172 and 1174: the RP2350B has eight inputs, GPIO40
/// to GPIO47.
#[cfg(feature = "rp2350")]
pub(crate) static RP2350B: Variant =
    Variant { first_pin: 40, sensor: 8, ainsel: 0xF << AINSEL, rrobin: 0x1FF << RROBIN };

/// What a finding of the ADC names as having noticed it.
const BY: &str = "the ADC";

/// The supply that the ADC measures against.
#[derive(Clone, Copy)]
pub(crate) struct Supply {
    avdd: NetId,
    gnd: NetId,
}

impl Supply {
    /// That of a chip on `rails` with the supply pins `supplies`, of which
    /// `wired` are on nets of the board.
    pub(crate) fn new(
        rails: Rails,
        supplies: &[SupplyPin],
        wired: &BTreeMap<String, NetId>,
    ) -> Supply {
        let pin = supplies.iter().find(|supply| supply.name == "ADC_AVDD");
        let avdd = pin.and_then(|pin| wired.get(&pin.pin)).copied();
        Supply { avdd: avdd.unwrap_or(rails.vcc), gnd: rails.gnd }
    }
}

/// DREQ_ADC (table 120), with no samples.
pub(crate) fn dreq(sim: &mut sim::Builder) -> Dreq {
    Dreq::new(sim, "DREQ_ADC", 0)
}

/// The voltage of the temperature sensor at `celsius`: "Typically, Vbe = 0.706
/// V at 27 degrees C, with a slope of" -1.721 mV per degree (section 4.9.5).
///
/// The text has the slope in V, and its formula in mV.
fn sensor_volts(celsius: f64) -> f64 {
    0.706 - 0.001_721 * (celsius - 27.0)
}

/// The nearest code to `volts` with the supply at `full`.
fn code(volts: f64, full: f64) -> u16 {
    (4096.0 * volts / full).round().clamp(0.0, 4095.0) as u16
}

#[derive(Clone)]
pub(crate) struct Adc {
    variant: &'static Variant,
    /// The number of its interrupt.
    interrupt: u32,
    supply: Supply,
    /// The temperature of the die in °C, if the test gives one.
    temperature: Option<Measured<f64>>,
    dreq: Dreq,
    /// CS and FCS, their read-write bits.
    cs: u32,
    fcs: u32,
    /// OVER and UNDER.
    errors: u32,
    div: u32,
    inte: u32,
    intf: u32,
    result: u16,
    fifo: VecDeque<u16>,
    /// The samples that the DREQ last carried.
    offered: usize,
    /// The edge at which the ADC is powered up.
    powered_at: u64,
    /// The edge at which READY rises again after a conversion.
    settled_at: u64,
    /// The edge at which a conversion begins that START_ONCE has started.
    starting: Option<u64>,
    /// The first edge at which the pacing timer can trigger a conversion.
    free_from: u64,
    /// The result of the conversion under way.
    converting: Option<u16>,
    /// The edge of the pacing timer's first trigger.
    pace: u64,
    /// The edge at which the FIFO last reached the threshold.
    raised_at: Option<u64>,
}

impl Adc {
    pub(crate) fn new(
        variant: &'static Variant,
        interrupt: u32,
        supply: Supply,
        temperature: Option<Measured<f64>>,
        dreq: Dreq,
    ) -> Adc {
        Adc {
            variant,
            interrupt,
            supply,
            temperature,
            dreq,
            cs: 0,
            fcs: 0,
            errors: 0,
            div: 0,
            inte: 0,
            intf: 0,
            result: 0,
            fifo: VecDeque::new(),
            offered: 0,
            powered_at: 0,
            settled_at: 0,
            starting: None,
            free_from: 0,
            converting: None,
            pace: 0,
            raised_at: None,
        }
    }

    /// Whether the ADC is powered up and converts nothing.
    fn ready(&self, cx: &BusCx) -> bool {
        self.cs & EN != 0
            && cx.cycle >= self.powered_at.max(self.settled_at)
            && self.starting.is_none()
            && self.converting.is_none()
    }

    /// The raw interrupt: "DREQ/IRQ asserted when level >= threshold" (table
    /// 591). With a threshold of 0 an RP2040 B1 asserts it for an empty FIFO
    /// too, if FCS.EN is set. INTR is 0 after reset (table 594), and so without
    /// it.
    fn raw(&self) -> bool {
        let level = self.fifo.len();
        level >= (self.fcs >> 24) as usize && (level > 0 || self.fcs & FCS_EN != 0)
    }

    /// The first trigger of the pacing timer at or after the edge `edge`.
    ///
    /// "Total period is 1 + INT + FRAC / 256" cycles (table 593), "by changing
    /// the sample interval between INT + 1 and INT + 2" (section 4.9.2.2). With
    /// DIV 0, "new conversions start immediately".
    fn trigger(&self, edge: u64) -> u64 {
        if self.div == 0 {
            return edge;
        }
        let period = self.period();
        let triggers = (edge.saturating_sub(self.pace) * 256).div_ceil(period);
        self.pace + triggers * period / 256
    }

    /// The pacing timer's period, in 256ths of a cycle.
    fn period(&self) -> u64 {
        256 + u64::from(self.div)
    }

    /// The edge at which the next conversion begins, if one is to.
    fn due(&mut self, cx: &BusCx) -> Option<u64> {
        let free_running = self.cs & (EN | START_MANY) == EN | START_MANY;
        let from = cx.next_edge().max(self.free_from);
        self.starting.or_else(|| free_running.then(|| self.trigger(from)))
    }

    /// Begin a conversion at this edge. Returns the edge it ends at.
    fn begin(&mut self, cx: &mut BusCx) -> Result<u64, &'static str> {
        self.starting = None;
        let Supply { avdd, gnd } = self.supply;
        let full = cx.nets.voltage(avdd, gnd).filter(|&volts| volts > 0.0);
        let full = full.ok_or("a conversion of the ADC without a supply on ADC_AVDD")?;
        let volts = match self.input() {
            input if input == self.variant.sensor => Some(self.sensor(cx)?),
            input => self.pin(input, gnd, cx),
        };
        self.converting = Some(volts.map_or(0, |volts| code(volts, full)));
        Ok(cx.cycle + CONVERSION)
    }

    /// The input that AINSEL selects.
    fn input(&self) -> usize {
        ((self.cs & self.variant.ainsel) >> AINSEL) as usize
    }

    /// The voltage of the temperature sensor.
    fn sensor(&self, cx: &BusCx) -> Result<f64, &'static str> {
        // "The temperature sensor's bias source must be enabled before use, via
        // CS.TS_EN" (section 4.9.5).
        if self.cs & TS_EN == 0 {
            return Err("a conversion of the temperature sensor with TS_EN in CS clear");
        }
        let given = self.temperature.as_ref().and_then(|given| cx.measure(given, cx.time()));
        given.map(sensor_volts).ok_or(
            "the temperature sensor without a temperature for it to measure \
             (Config::temperature, or the Die of a part built by name)",
        )
    }

    /// The voltage of the pin of `input`, if it is known.
    fn pin(&self, input: usize, gnd: NetId, cx: &mut BusCx) -> Option<f64> {
        let pad = cx.shared::<Shared>().bank0[self.variant.first_pin + input];
        let (net, volts) = (pad.net, cx.nets.voltage(pad.net, gnd));
        if volts.is_none() {
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), BY),
                _ => Finding::unknown_input(net, cx.time(), BY),
            });
        } else if pad.leaks_between_thresholds(cx.nets) {
            cx.report(Finding::unknown_input(net, cx.time(), BY));
        }
        volts
    }

    /// End the conversion under way, unless a write has.
    fn finish(&mut self, cx: &mut BusCx) {
        let Some(code) = self.converting.take() else { return };
        self.result = code;
        self.settled_at = cx.cycle + SETTLE;
        if self.div != 0 {
            self.free_from = cx.cycle + 1;
        }
        // "AINSEL will be updated after each conversion with the
        // newly-selected channel" (table 589).
        let inputs = self.variant.sensor + 1;
        let others = (1..=inputs).map(|step| (self.input() + step) % inputs);
        let mut selected = others.filter(|&input| self.cs & 1 << (RROBIN + input as u32) != 0);
        if let Some(next) = selected.next() {
            self.cs = self.cs & !self.variant.ainsel | (next as u32) << AINSEL;
        }
        if self.fcs & FCS_EN == 0 {
            return;
        }
        if self.fifo.len() == DEPTH {
            // "any conversion that completes whilst the FIFO is full will be
            // lost" (section 4.9.2.4).
            self.errors |= OVER;
            return;
        }
        let raised = self.raw();
        self.fifo.push_back(if self.fcs & SHIFT != 0 { code >> 4 } else { code });
        if self.raw() && !raised {
            self.raised_at = Some(cx.cycle);
        }
        self.update(cx);
    }

    /// Have the DREQ carry the samples that the FIFO holds.
    fn update(&mut self, cx: &mut BusCx) {
        let samples = if self.fcs & DREQ_EN != 0 { self.fifo.len() } else { 0 };
        if samples != self.offered {
            self.dreq.offer(samples, cx);
            self.offered = samples;
        }
    }

    /// Take the oldest sample out of the FIFO.
    fn pop(&mut self, cx: &mut BusCx) -> Result<u32, Refused> {
        if !cx.outside() && self.dreq.served(cx.nets) {
            return Err(Refused::Unmodelled(
                "a core's read of the ADC's FIFO while the DMA serves it",
            ));
        }
        let Some(sample) = self.fifo.pop_front() else {
            self.errors |= UNDER;
            cx.report(Finding::undefined_register(cx.time(), "a read of the ADC's empty FIFO"));
            return Ok(0);
        };
        self.update(cx);
        Ok(sample.into())
    }

    /// Write `value` to CS.
    fn control(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let Variant { sensor, ainsel, rrobin, .. } = *self.variant;
        if (value & ainsel) >> AINSEL > sensor as u32
            || (value & rrobin) >> RROBIN >= 1 << (sensor + 1)
        {
            return Err(Refused::Unmodelled("an input that the ADC does not have"));
        }
        let (enabled, enable) = (self.cs & EN != 0, value & EN != 0);
        let many = value & !self.cs & START_MANY != 0;
        // "Ignored if start_many is asserted" (table 589).
        let once = value & START_ONCE != 0 && value & START_MANY == 0;
        let edge = cx.next_edge();
        if enable && !enabled {
            // "The clock must be set up correctly before enabling the ADC"
            // (section 4.9.2).
            if !cx.shared::<Shared>().clocks.adc_runs(cx.time()) {
                return Err(Refused::Unmodelled("enabling the ADC without a clk_adc of 48 MHz"));
            }
            if value & START_MANY != 0 {
                return Err(Refused::Unmodelled("a start of the ADC in the write that enables it"));
            }
            self.powered_at = edge + POWER_UP;
        } else if many || once {
            if !enable {
                return Err(Refused::Unmodelled("a start of the ADC without EN in CS"));
            }
            if many && cx.cycle < self.powered_at {
                return Err(Refused::Unmodelled("START_MANY of the ADC before it is ready"));
            }
            if many {
                self.free_from = edge + START;
            } else if self.ready(cx) {
                self.starting = Some(edge + START);
            }
        }
        if !enable {
            (self.starting, self.converting) = (None, None);
        }
        self.cs = value & (ainsel | rrobin | CS_RW);
        if enable != enabled {
            cx.shared_mut::<Shared>().adc_enabled = enable;
        }
        Ok(())
    }
}

/// Make the conversions, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Adc>>) {
    loop {
        let Some(due) = cx.access(|adc, bus| adc.block.due(bus)) else {
            cx.written().await;
            continue;
        };
        if due > cx.now() {
            first([cx.until(due), cx.written()]).await;
            continue;
        }
        let end = match cx.access(|adc, bus| adc.block.begin(bus)) {
            Ok(end) => end,
            Err(what) => {
                cx.fault(PeripheralFault::Unmodelled { what });
                return;
            }
        };
        // A write can end the conversion early.
        while cx.now() < end && cx.regs(|adc| adc.block.converting.is_some()) {
            first([cx.until(end), cx.written()]).await;
        }
        cx.access(|adc, bus| adc.block.finish(bus));
    }
}

impl Block for Adc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        match offset {
            CS => Ok(self.cs | flag(self.ready(cx), READY)),
            RESULT => Ok(self.result.into()),
            FCS => {
                let level = self.fifo.len();
                Ok(self.fcs
                    | self.errors
                    | (level as u32) << 16
                    | flag(level == DEPTH, FULL)
                    | flag(level == 0, EMPTY))
            }
            FIFO => self.pop(cx),
            DIV => Ok(self.div),
            INTR => Ok(flag(self.raw(), FIFO_INTERRUPT)),
            INTE => Ok(self.inte),
            INTF => Ok(self.intf),
            INTS => Ok(flag(self.raw(), FIFO_INTERRUPT) & self.inte | self.intf),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            CS => self.control(value, cx)?,
            FCS => {
                if value & DREQ_EN != 0 && value & THRESH != 1 << 24 {
                    return Err(Refused::Unmodelled(
                        "DREQ_EN of the ADC with a THRESH other than 1",
                    ));
                }
                self.fcs = value & FCS_RW;
                self.errors &= !value;
                self.update(cx);
            }
            DIV => {
                self.div = value & DIV_RW;
                // "The divider is reset when either of these fields are
                // written" (table 593).
                self.pace = cx.next_edge() + START + self.period() / 256;
            }
            INTE => self.inte = value & FIFO_INTERRUPT,
            INTF => self.intf = value & FIFO_INTERRUPT,
            // Read-only in tables 590, 592, 594 and 597, which do not say what
            // a write does.
            RESULT | FIFO | INTR | INTS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            CS => ERR_STICKY,
            FCS => OVER | UNDER,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        let temperature = self.temperature.clone();
        *self = Adc::new(self.variant, self.interrupt, self.supply, temperature, self.dreq);
    }

    /// The FIFO's interrupt, from the edge after the one it rose at.
    fn interrupts(&self, cycle: u64) -> u64 {
        let raw = self.raw() && self.raised_at != Some(cycle);
        let requested = u32::from(raw) & self.inte | self.intf;
        u64::from(requested) << self.interrupt
    }
}
