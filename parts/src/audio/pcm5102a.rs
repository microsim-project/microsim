//! The PCM5102A: a stereo audio DAC with an I²S input. The PCM5100A and the
//! PCM5101A differ from it only in their noise and distortion, which are not
//! modelled.
//!
//! Written from TI's datasheet SLAS859 rev C.
//!
//! # Input
//!
//! FMT selects the format, I²S or left-justified, and the DAC takes the bits of
//! a slot as they come, most significant first: BCK runs at 32, 48 or 64 times
//! the sampling frequency fS (table 2), so a slot has 16, 24 or 32 bits. What
//! FMT has as LRCK first changes counts. A later change of it stops the run.
//!
//! The datasheet gives no set-up and hold times for the audio interface, so
//! none are checked. SCK has a period and pulse durations, which are checked
//! once in a frame.
//!
//! # Clocks
//!
//! The system clock SCK is a multiple of fS (table 10), or remains low: then
//! the PLL makes it from BCK after 16 periods of LRCK, for the rates of table
//! 11. More than 4 frames in a row with clocks that do not fit, or 5 sample
//! periods without a frame, are a clock error. The outputs are at 0 V from then
//! on, until the clocks fit again. The chip attenuates the last value first,
//! for which the datasheet gives no time. With SCK, the datasheet does not say
//! after how many frames the sound starts. Here it is the first whose clocks
//! fit.
//!
//! # Output
//!
//! Full scale is 2.1 V RMS, which has a peak of 2.97 V, around ground. A sample
//! is on the outputs for one period, 20 of them after it came in, or 3.5 with
//! FLT high. The outputs step between the samples: the interpolation filter has
//! no model but for its delay. Neither has the de-emphasis: DEMP high stops the
//! run.
//!
//! XSMT low mutes the outputs by 1 dB in each sample period, and after 104 they
//! are at 0 V. XSMT high has them come back in the same way. The analog mute
//! after 1024 frames of zeros does not show, as the outputs are at 0 V anyway.
//!
//! # Supplies
//!
//! The model has DVDD at 3.3 V. CPVDD has to be at 3.1 V to 3.46 V above CPGND,
//! and that within 0.2 V of DGND, as LRCK first changes (section 8.3). CAPP,
//! CAPM, VNEG and LDOO do nothing.

use std::collections::VecDeque;
use std::f64::consts::SQRT_2;

use microsim_core::param::Table;
use microsim_core::part::Document;
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::task::Signal;
use microsim_core::sim::{Builder, State, TaskCx, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};
use microsim_proto::i2s::{self, Format, Receiver, Requirements};

use crate::description::{Column, Description, Second, Supply};

/// The peak of full scale, "2.1 VRMS", in microvolts.
const FULL_SCALE: f64 = 2_100_000.0 * SQRT_2;

/// A step of the soft mute, -1 dB.
const STEP: f64 = 0.891_250_938_133_745_5;
/// How many it takes (section 9.3.3).
const STEPS: u32 = 104;

/// The frames with a low SCK that start the PLL (section 9.3.5.3).
const PLL_FRAMES: u32 = 16;
/// The frames with wrong clocks that are no clock error yet (section 9.3.2.1).
const TOLERATED: u32 = 4;

/// tSCY and tSCKH and tSCKL with DVDD at 3.3 V (section 8.6).
const SCK_PERIOD: Time = Time::from_ns(20);
const SCK_SLOWEST: Time = Time::from_ns(1_000);
const SCK_PULSE: Time = Time::from_ns(9);

/// The sampling frequencies in Hz that are detected, from and to (section
/// 9.3.5.2).
const BANDS: [(u64, u64); 6] = [
    (8_000, 8_000),
    (16_000, 16_000),
    (32_000, 48_000),
    (88_200, 96_000),
    (176_400, 192_000),
    (384_000, 384_000),
];

/// The multiples of fS that SCK may have (table 10).
const MULTIPLES: [u64; 12] = [64, 128, 192, 256, 384, 512, 768, 1_024, 1_152, 1_536, 2_048, 3_072];

static LABELS: i2s::Labels = i2s::Labels {
    sck: "BCK",
    ws: "LRCK",
    sd: "DIN",
    high: "BCK high",
    low: "BCK low",
    ws_setup: "LRCK before BCK↑",
    ws_hold: "LRCK after BCK↑",
    sd_setup: "DIN before BCK↑",
    sd_hold: "DIN after BCK↑",
};

const REQUIREMENTS: Requirements =
    Requirements { high: Time::ZERO, low: Time::ZERO, setup: Time::ZERO, hold: Time::ZERO };

/// The nets of the DAC's pins, by their names in section 7.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub bck: NetId,
    pub lrck: NetId,
    pub din: NetId,
    /// The system clock, which is at ground if the board has none.
    pub sck: NetId,
    /// The format: low for I²S, high for left-justified.
    pub fmt: NetId,
    /// The filter: high for the one with the low latency.
    pub flt: NetId,
    /// The de-emphasis.
    pub demp: NetId,
    /// The soft mute, active low.
    pub xsmt: NetId,
    pub cpvdd: NetId,
    pub cpgnd: NetId,
    pub dgnd: NetId,
    pub outl: NetId,
    pub outr: NetId,
}

/// TI's PCM5102A, PCM5101A and PCM5100A, with the pins of section 7 and the
/// supplies of section 8.3.
pub static PCM5102A: Description = Description {
    names: &[
        ("PCM5102A", "TSSOP-20"),
        ("PCM5102APW", "TSSOP-20"),
        ("PCM5101A", "TSSOP-20"),
        ("PCM5101APW", "TSSOP-20"),
        ("PCM5100A", "TSSOP-20"),
        ("PCM5100APW", "TSSOP-20"),
    ],
    pins: &[
        "CPVDD", "CAPP", "CPGND", "CAPM", "VNEG", "OUTL", "OUTR", "AVDD", "AGND", "DEMP", "FLT",
        "SCK", "BCK", "DIN", "LRCK", "FMT", "XSMT", "LDOO", "DGND", "DVDD",
    ],
    supply: Some(Supply {
        vcc: "AVDD",
        gnd: "AGND",
        io: Some(Second { name: "DVDD", range: Supply::vcc_to_gnd(3_100, 3_300, 3_460).range }),
        ..Supply::vcc_to_gnd(3_000, 3_300, 3_460)
    }),
    outputs: &[],
    contents: None,
    documents: &[Document::new(
        "SLAS859",
        "C",
        "PCM5100A/PCM5101A/PCM5102A audio stereo DAC with I2S input, datasheet",
        "https://www.ti.com/lit/ds/symlink/pcm5102a.pdf",
    )],
    symbols: &[],
    columns: &[Column {
        // That of DVDD, which is on the same supply on most boards.
        from: Voltage::from_mv(3_100),
        parameters: Table { rows: &[] },
        add: |sim, pin, _, _| {
            add(sim, pinout(pin));
            None
        },
    }],
};

fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        bck: pin("BCK"),
        lrck: pin("LRCK"),
        din: pin("DIN"),
        sck: pin("SCK"),
        fmt: pin("FMT"),
        flt: pin("FLT"),
        demp: pin("DEMP"),
        xsmt: pin("XSMT"),
        cpvdd: pin("CPVDD"),
        cpgnd: pin("CPGND"),
        dgnd: pin("DGND"),
        outl: pin("OUTL"),
        outr: pin("OUTR"),
    }
}

/// Put a PCM5102A on the board.
pub fn add(sim: &mut Builder, pins: Pins) {
    let bus = i2s::Pins { sck: pins.bck, ws: pins.lrck, sd: pins.din };
    let receivers = [Format::i2s(32, 32), Format::left(32, 32)]
        .map(|format| Receiver::new(sim, bus, format, REQUIREMENTS, &LABELS));
    let input = |net, name| In::new(sim, net).named(name);
    let dac = Dac {
        cx: sim.cx(),
        bck: input(pins.bck, "BCK"),
        lrck: input(pins.lrck, "LRCK"),
        sck: input(pins.sck, "SCK"),
        fmt: input(pins.fmt, "FMT"),
        flt: input(pins.flt, "FLT"),
        demp: input(pins.demp, "DEMP"),
        xsmt: input(pins.xsmt, "XSMT"),
        supplies: [pins.cpvdd, pins.cpgnd, pins.dgnd],
        // The datasheet gives no output resistance.
        out: [pins.outl, pins.outr].map(|net| sim.driver_add(net, Electrical::PLACEHOLDER)),
        clocks: sim.state(Clocks::default()),
        samples: sim.state(Samples::default()),
        framed: sim.signal(),
        came: sim.signal(),
    };
    let (clocks, system) = (dac.clone(), dac.clone());
    let player = dac.clone();
    sim.powered_spawn(move |_| clocks.clone().frames_follow());
    sim.powered_spawn(move |_| system.clone().system_clock_follow());
    sim.powered_spawn(move |_| player.clone().play());
    sim.powered_spawn(move |_| dac.clone().receive(receivers.clone()));
}

/// What the DAC has seen of its clocks.
#[derive(Clone, Copy, Debug, Default)]
struct Clocks {
    /// The start of the last frame.
    framed_at: Option<Time>,
    /// How long the one before it took.
    frame: Option<Time>,
    /// The rising edges of BCK in it.
    bits: u32,
    /// The period of SCK, unless it stands still.
    system: Option<Time>,
    /// The frames in a row with SCK low.
    low_frames: u32,
}

impl Clocks {
    /// Whether the clocks are ones that the DAC runs on.
    fn is_valid(&self) -> bool {
        let Some(frame) = self.frame else { return false };
        // Within the 4 % of section 9.3.5.2.
        let is_in = |&(from, to): &(u64, u64)| {
            let (shortest, longest) = (1e12 / (to as f64 * 1.04), 1e12 / (from as f64 * 0.96));
            (shortest..=longest).contains(&(frame.as_ps() as f64))
        };
        let Some(band) = BANDS.iter().position(is_in) else { return false };
        match self.system {
            Some(period) => {
                let (frame, period) = (frame.as_ps(), period.as_ps());
                let multiple = MULTIPLES.into_iter().find(|n| frame.abs_diff(n * period) <= period);
                // 64 is for 384 kHz alone.
                let is_multiple = multiple.is_some_and(|n| n > 64 || band == BANDS.len() - 1);
                is_multiple && matches!(self.bits, 32 | 48 | 64)
            }
            // Table 11.
            None if self.low_frames >= PLL_FRAMES => match self.bits {
                64 => band > 0,
                32 => band > 1,
                _ => false,
            },
            None => false,
        }
    }
}

/// The samples on their way through the filter.
#[derive(Debug, Default)]
struct Samples {
    /// When each pair is on the outputs, in parts of full scale.
    queue: VecDeque<(Time, [f64; 2])>,
    /// The steps of the soft mute that the outputs are below full scale, once
    /// there was a sample.
    attenuation: Option<u32>,
}

#[derive(Clone)]
struct Dac {
    cx: TaskCx,
    bck: In,
    lrck: In,
    sck: In,
    fmt: In,
    flt: In,
    demp: In,
    xsmt: In,
    /// CPVDD, CPGND and DGND.
    supplies: [NetId; 3],
    out: [DriverId; 2],
    clocks: State<Clocks>,
    samples: State<Samples>,
    /// Raised as a frame starts.
    framed: Signal,
    /// Raised as a sample comes in, or the samples are dropped.
    came: Signal,
}

impl Dac {
    /// Time the frames, and count the bits in them.
    async fn frames_follow(mut self) {
        self.clocks.with(|clocks| *clocks = Clocks::default());
        let mut bits = 0;
        let (mut bck, mut lrck) = (self.bck.bit(), self.lrck.bit());
        loop {
            first([self.bck.changed(), self.lrck.changed()]).await;
            // A line that changes may be at no plain level for a while.
            let now = [self.bck.bit().or(bck), self.lrck.bit().or(lrck)];
            let before =
                [std::mem::replace(&mut bck, now[0]), std::mem::replace(&mut lrck, now[1])];
            if before[0] == Some(false) && now[0] == Some(true) {
                bits += 1;
            }
            // Which edge of LRCK starts a frame does not matter for its length.
            if before[1] != Some(false) || now[1] != Some(true) {
                continue;
            }
            let at = self.cx.now();
            let is_low = self.sck.sample() == Some(false);
            let sck_changed_at = self.sck.changed_at();
            self.clocks.with(|clocks| {
                clocks.frame = clocks.framed_at.map(|start| at - start);
                // SCK that stands still has not changed since the last frame.
                if clocks.framed_at.is_some_and(|start| sck_changed_at <= start) {
                    clocks.system = None;
                    clocks.low_frames = if is_low { clocks.low_frames + 1 } else { 0 };
                }
                clocks.framed_at = Some(at);
                clocks.bits = std::mem::take(&mut bits);
            });
            self.framed.raise();
        }
    }

    /// Measure SCK once in a frame.
    async fn system_clock_follow(mut self) {
        loop {
            self.framed.wait().await;
            let sck = self.sck;
            let measured = self.cx.within(SCK_SLOWEST + SCK_SLOWEST, async move {
                sck.rising().await;
                let rose = sck.changed_at();
                sck.falling().await;
                let fell = sck.changed_at();
                sck.rising().await;
                (rose, fell, sck.changed_at())
            });
            let Some((rose, fell, next)) = measured.await else { continue };
            let period = next - rose;
            if period < SCK_PERIOD {
                let by = "tSCY, the period of SCK";
                self.cx.report(Finding::clock_frequency(self.sck.net(), next, by));
            }
            if fell - rose < SCK_PULSE || next - fell < SCK_PULSE {
                let by = "tSCKH and tSCKL, the pulse width of SCK";
                self.cx.report(Finding::pulse_duration(self.sck.net(), next, by));
            }
            self.clocks.with(|clocks| {
                clocks.system = Some(period);
                clocks.low_frames = 0;
            });
        }
    }

    /// Take the samples in, and have them played if the clocks are right.
    async fn receive(mut self, receivers: [Receiver; 2]) {
        for driver in self.out {
            self.cx.drive(driver, Drive::Voltage(Voltage::from_uv(0)));
        }
        self.lrck.changed().await;
        let [cpvdd, cpgnd, dgnd] = self.supplies;
        let [supply, ground] =
            self.cx.nets(|nets| [nets.voltage(cpvdd, cpgnd), nets.voltage(cpgnd, dgnd)]);
        let is_supplied = supply.is_some_and(|volts| (3.1..=3.46).contains(&volts));
        if !is_supplied || ground.is_none_or(|volts| volts.abs() > 0.2) {
            let what = "a PCM5102A whose CPVDD is not at 3.1 V to 3.46 V, or whose grounds differ";
            self.cx.fault(ComponentFault::Undefined { what });
        }
        let is_left = self.fmt.is_high();
        let [i2s, left] = receivers;
        let mut receiver = if is_left { left } else { i2s };
        let (mut pair, mut wrong, mut period) = ([None; 2], TOLERATED + 1, None);
        loop {
            let slot = match period {
                Some(period) => self.cx.within(period, receiver.slot()).await,
                None => Some(receiver.slot().await),
            };
            let Some(slot) = slot else {
                self.clocks.with(|clocks| *clocks = Clocks::default());
                (wrong, period) = (TOLERATED + 1, None);
                self.samples_drop();
                continue;
            };
            pair[slot.index as usize] = Some(f64::from(slot.value as i32) / 2_147_483_648.0);
            if slot.index == 0 {
                continue;
            }
            let [Some(left), Some(right)] = std::mem::take(&mut pair) else { continue };
            if self.fmt.is_high() != is_left {
                let what = "a change of the format of a PCM5102A (FMT) while it runs";
                self.cx.fault(ComponentFault::Unmodelled { what });
            }
            if self.demp.is_high() {
                let what = "the de-emphasis of a PCM5102A (DEMP)";
                self.cx.fault(ComponentFault::Unmodelled { what });
            }
            let clocks = self.clocks.get(|clocks| *clocks);
            period = clocks.frame.map(|frame| times(frame, 10));
            wrong = if clocks.is_valid() { 0 } else { wrong + 1 };
            match clocks.frame {
                Some(frame) if wrong == 0 => self.sample_take(frame, [left, right]),
                _ if wrong > TOLERATED => self.samples_drop(),
                _ => (),
            }
        }
    }

    /// Have a pair of samples on the outputs after the delay of the filter,
    /// which counts from the start of the frame that has just ended.
    fn sample_take(&mut self, frame: Time, pair: [f64; 2]) {
        let halves = if self.flt.is_high() { 7 } else { 40 };
        let at = self.cx.now() + times(frame, halves - 2);
        self.samples.with(|samples| samples.queue.push_back((at, pair)));
        self.came.raise();
    }

    /// A clock error: mute the outputs, and forget what is on its way.
    fn samples_drop(&mut self) {
        self.samples.with(|samples| samples.queue.clear());
        for driver in self.out {
            self.cx.drive(driver, Drive::Voltage(Voltage::from_uv(0)));
        }
    }

    /// Put the samples on the outputs when they are due.
    async fn play(mut self) {
        self.samples.with(|samples| *samples = Samples::default());
        loop {
            let came = self.came.wait();
            let Some((at, pair)) = self.samples.get(|samples| samples.queue.front().copied())
            else {
                came.await;
                continue;
            };
            self.cx.until(at).await;
            // A clock error may have dropped it.
            let is_there = self
                .samples
                .with(|samples| samples.queue.pop_front_if(|&mut (due, _)| due == at).is_some());
            if !is_there {
                continue;
            }
            let is_muted = !self.xsmt.is_high();
            let steps = self.samples.with(|samples| {
                let steps = match samples.attenuation {
                    Some(steps) if is_muted => (steps + 1).min(STEPS),
                    Some(steps) => steps.saturating_sub(1),
                    // The DAC starts muted or at full scale, without steps.
                    None if is_muted => STEPS,
                    None => 0,
                };
                samples.attenuation = Some(steps);
                steps
            });
            let gain = if steps == STEPS { 0.0 } else { (0..steps).fold(1.0, |g, _| g * STEP) };
            for (driver, sample) in self.out.into_iter().zip(pair) {
                let volts = Voltage::from_uv((sample * gain * FULL_SCALE).round() as i64);
                self.cx.drive(driver, Drive::Voltage(volts));
            }
        }
    }
}

/// `halves` halves of `span`.
fn times(span: Time, halves: u64) -> Time {
    Time::from_ps(span.as_ps() * halves / 2)
}

#[cfg(test)]
mod tests;
