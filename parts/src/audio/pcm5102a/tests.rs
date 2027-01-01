//! Tests of the PCM5102A, which cite TI's datasheet SLAS859 rev C.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::i2s::testing::Controller;
use microsim_proto::i2s::{Format, Pins};

use super::PCM5102A;
use crate::description::testing;

/// The peak of 2.1 V RMS.
const PEAK: f64 = 2.969_848;

struct Bench {
    b: testing::Bench,
    bus: Controller,
    sck: DriverId,
}

/// The DAC on a bus with this format, which FMT selects, at the sampling
/// frequency `rate`. SCK is low, and the DAC is not muted.
fn bench(format: Format, rate: u64) -> Bench {
    let mut b = testing::Bench::new(&PCM5102A, None);
    b.set(&["FMT"], format == Format::left(format.slot_bits, format.data_bits));
    b.set(&["XSMT", "CPVDD"], true);
    b.set(&["DEMP", "FLT", "CPGND", "DGND"], false);
    let pins = Pins { sck: b.pin("BCK"), ws: b.pin("LRCK"), sd: b.pin("DIN") };
    let net = b.pin("SCK");
    let mut build = b.sim.build(b.component);
    let bus = Controller::on(&mut build, pins, format);
    let sck = build.driver_add(net, Electrical::PLACEHOLDER);
    build.drive(sck, Drive::Low);
    let half = Time::from_ps(1_000_000_000_000 / rate / u64::from(format.bits) / 2);
    b.run(Time::from_us(1));
    Bench { b, bus: Controller { half, ..bus }, sck }
}

/// The DAC at 48 kHz with 64 bits in a frame.
fn usual() -> Bench {
    bench(Format::i2s(32, 32), 48_000)
}

impl Bench {
    /// SCK at `multiple` times the sampling frequency.
    fn system(&mut self, multiple: u64) -> &mut Self {
        let hz = 1_000_000_000_000 * multiple / self.frame().as_ps();
        let clock = Square::new(Frequency::from_hz(hz), self.b.sim.now() + Time::from_ns(3));
        self.b.sim.drive(self.sck, Drive::Clock(clock));
        self
    }

    /// The time of a frame.
    fn frame(&self) -> Time {
        Time::from_ps(self.bus.half.as_ps() * 2 * u64::from(self.bus.format.bits))
    }

    /// Send frames with these samples.
    fn send(&mut self, frames: &[[u32; 2]]) -> &mut Self {
        assert_eq!(self.try_send(frames), Ok(Stop::Deadline));
        self
    }

    fn try_send(&mut self, frames: &[[u32; 2]]) -> Result<Stop, Fault> {
        let (bus, sent) = (self.bus, frames.to_vec());
        let span = Time::from_ps(self.frame().as_ps() * frames.len() as u64);
        self.b.sim.build(self.b.component).spawn(move |_| async move {
            for samples in sent {
                bus.send(&samples).await;
            }
        });
        let until = self.b.sim.now() + span;
        self.b.sim.run_until(until)
    }

    /// The outputs, in parts of full scale.
    fn out(&self) -> [f64; 2] {
        ["OUTL", "OUTR"].map(|pin| {
            let nets = self.b.sim.nets();
            nets.voltage(self.b.pin(pin), nets.find("GND").unwrap()).unwrap() / PEAK
        })
    }

    fn assert_out(&self, expected: [f64; 2]) {
        for (out, expected) in self.out().into_iter().zip(expected) {
            assert!((out - expected).abs() < 1e-4, "{:?}, not {expected:?}", self.out());
        }
    }

    /// Whether the DAC plays after `count` frames of a constant.
    fn plays(&mut self, count: usize) -> bool {
        let bits = self.bus.format.data_bits;
        self.send(&vec![[1 << (bits - 2); 2]; count]);
        self.out()[0] > 0.4
    }

    /// What stops the run within some frames.
    fn refused(&mut self) -> String {
        match self.try_send(&[[0; 2]; 4]) {
            Err(Fault::Component {
                fault: ComponentFault::Undefined { what } | ComponentFault::Unmodelled { what },
                ..
            }) => what.to_owned(),
            other => panic!("{other:?}"),
        }
    }
}

/// Section 9.3.2.2 and table 2: I²S with FMT low and left-justified with it
/// high, of 16 bits to 32, at 32, 48 and 64 times the sampling frequency.
/// Section 8.5: full scale is 2.1 V RMS.
#[test]
fn the_outputs_follow_the_samples_in_each_format() {
    for kind in [Format::i2s, Format::left] {
        for (slot, data) in [(16, 16), (24, 16), (24, 24), (32, 16), (32, 24), (32, 32)] {
            let mut b = bench(kind(slot, data), 48_000);
            let value = |part: f64| {
                ((part * f64::from(1u32 << (data - 1))) as i64 as u32) & (u32::MAX >> (32 - data))
            };
            b.system(256).send(&[[value(0.5), value(-0.25)]; 26]);
            b.assert_out([0.5, -0.25]);
            b.send(&[[value(-1.0), value(0.75)]; 24]);
            b.assert_out([-1.0, 0.75]);
            assert_eq!(b.b.findings(), []);
        }
    }
}

/// Section 8.5: the delay time is 20 tS with the normal filter and 3.5 tS with
/// the one that has a low latency, which FLT selects.
#[test]
fn a_sample_is_on_the_outputs_after_the_delay_of_the_filter() {
    for (flt, frames, half) in [(false, 19, false), (true, 3, true)] {
        let mut b = usual();
        b.b.set(&["FLT"], flt);
        b.system(256).send(&[[0; 2]; 10]);
        b.send(&[[0x4000_0000, 0]]).send(&vec![[0; 2]; frames - 1]);
        if half {
            b.send(&[[0; 2]]);
            // A sample comes half a period after the frame starts.
            b.assert_out([0.5, 0.0]);
            b.send(&[[0; 2]]);
            b.assert_out([0.0, 0.0]);
        } else {
            b.assert_out([0.0, 0.0]);
            b.send(&[[0; 2]]);
            b.assert_out([0.5, 0.0]);
            b.send(&[[0; 2]]);
            b.assert_out([0.0, 0.0]);
        }
    }
}

/// Table 10, and "±4% tolerance" of the sampling frequencies.
#[test]
fn sck_is_one_of_the_multiples_of_the_sampling_frequency() {
    for (rate, multiple, plays) in [
        (48_000, 128, true),
        (48_000, 192, true),
        (48_000, 384, true),
        (48_000, 1_024, true),
        (48_000, 64, false),
        (48_000, 250, false),
        (48_000, 320, false),
        (384_000, 64, true),
        (8_000, 256, true),
        (44_100, 256, true),
        (49_900, 256, true),
        (50_100, 256, false),
        (30_800, 256, true),
        (30_600, 256, false),
        (24_000, 256, false),
    ] {
        let mut b = bench(Format::i2s(32, 32), rate);
        assert_eq!(b.system(multiple).plays(40), plays, "{rate} {multiple}");
    }
}

/// Section 9.3.5.3: "if BCK and LRCK start correctly while SCK remains at
/// ground level for 16 successive LRCK periods, then the internal PLL starts",
/// with the rates of table 11.
#[test]
fn the_pll_replaces_sck() {
    for (rate, slot, plays) in [
        (8_000, 32, false),
        (16_000, 32, true),
        (16_000, 16, false),
        (32_000, 16, true),
        (48_000, 32, true),
        (48_000, 24, false),
        (48_000, 16, true),
        (192_000, 32, true),
    ] {
        let mut b = bench(Format::i2s(slot, 16), rate);
        assert!(!b.plays(34), "{rate} {slot}");
        assert_eq!(b.plays(6), plays, "{rate} {slot}");
    }
}

/// Section 9.3.2.1: "If the relationship between LRCK and BCK are invalid more
/// than 4 LRCK periods", "analog outputs are forced to the bipolar zero level
/// until resynchronization".
#[test]
fn clocks_that_do_not_fit_mute_the_outputs() {
    for (wrong, plays) in [(3, true), (8, false)] {
        let mut b = usual();
        assert!(b.system(256).plays(40));
        let usual = b.bus;
        // 50 bits in as long a frame.
        b.bus.format = Format::i2s(25, 16);
        b.bus.half = Time::from_ps(usual.half.as_ps() * 64 / 50);
        assert_eq!(b.plays(wrong), plays);
        b.bus = usual;
        assert!(b.plays(30));
    }
}

/// Section 11.5.2: "When a clock error (SCK, BCK, and LRCK) or clock halt is
/// detected", the DAC "automatically enters standby mode". It starts again with
/// the clocks.
#[test]
fn clocks_that_stop_mute_the_outputs() {
    let mut b = usual();
    assert!(b.system(256).plays(40));
    b.b.run(Time::from_us(80));
    assert!(b.out()[0] > 0.4);
    b.b.run(Time::from_us(50));
    b.assert_out([0.0, 0.0]);
    b.b.run(Time::from_ms(1));
    b.assert_out([0.0, 0.0]);
    assert!(b.plays(30));
}

/// An output such as that of a microcontroller may take some time to change,
/// for which nobody knows its level.
#[test]
fn lrck_may_change_through_a_level_that_nobody_knows() {
    let mut b = usual();
    b.system(256);
    let (ws, lrck) = (b.bus.ws, b.bus.pins.ws);
    b.b.sim.build(b.b.component).spawn(move |cx| async move {
        loop {
            cx.changed(lrck).await;
            let Some(high) = cx.level(lrck).bit() else { continue };
            cx.drive(ws, Drive::Unknown);
            cx.delay(Time::from_ns(10)).await;
            cx.drive(ws, if high { Drive::High } else { Drive::Low });
            cx.delay(Time::from_ns(10)).await;
        }
    });
    assert!(b.plays(40));
    assert_eq!(b.b.findings(), []);
}

/// Section 9.3.3: with XSMT low, "–1-dB attenuation is then applied every
/// sample time from 0 dBFS to –∞", which "takes 104 samples", and with XSMT
/// high 1 dB of gain.
#[test]
fn xsmt_mutes_the_outputs_in_steps_of_1_db() {
    let level = |b: &Bench| 20.0 * (b.out()[0] / 0.5).log10();
    let mut b = usual();
    assert!(b.system(256).plays(40));
    b.b.set(&["XSMT"], false);
    b.plays(10);
    assert!((level(&b) + 10.0).abs() < 0.01, "{}", level(&b));
    b.plays(93);
    assert!(b.out()[0] > 0.0);
    b.plays(1);
    b.assert_out([0.0, 0.0]);
    b.plays(20);
    b.b.set(&["XSMT"], true);
    b.plays(98);
    assert!((level(&b) + 6.0).abs() < 0.01, "{}", level(&b));
    b.plays(20);
    b.assert_out([0.5, 0.5]);
}

#[test]
fn a_dac_that_starts_muted_stays_silent() {
    let mut b = usual();
    b.b.set(&["XSMT"], false);
    b.system(256).plays(60);
    b.assert_out([0.0, 0.0]);
}

#[test]
fn what_has_no_model_stops_the_run() {
    let mut b = usual();
    b.b.set(&["DEMP"], true);
    assert_eq!(b.refused(), "the de-emphasis of a PCM5102A (DEMP)");
    let mut b = usual();
    b.send(&[[0; 2]; 3]).b.set(&["FMT"], true);
    assert_eq!(b.refused(), "a change of the format of a PCM5102A (FMT) while it runs");
    for (pin, high) in [("CPVDD", false), ("CPGND", true), ("DGND", true)] {
        let mut b = usual();
        b.b.set(&[pin], high);
        assert_eq!(
            b.refused(),
            "a PCM5102A whose CPVDD is not at 3.1 V to 3.46 V, or whose grounds differ"
        );
    }
}

/// Section 8.6: tSCY is at least 20 ns, and tSCKH and tSCKL at least 9 ns.
#[test]
fn sck_has_a_shortest_period() {
    for (multiple, kinds) in [(1_024, vec![]), (1_152, vec![FindingKind::ClockFrequency])] {
        let mut b = usual();
        b.b.sim.allow(FindingKind::ClockFrequency);
        b.b.sim.allow(FindingKind::PulseDuration);
        b.system(multiple).send(&[[0; 2]; 3]);
        let mut found: Vec<_> = b.b.findings().into_iter().map(|(kind, _)| kind).collect();
        found.dedup();
        assert_eq!(found, kinds, "{multiple}");
    }
}

#[test]
fn a_dac_without_power_drives_nothing_and_starts_anew() {
    let mut b = usual();
    assert!(b.plays(40));
    b.b.power(false);
    b.b.run(Time::from_us(1));
    let nets = b.b.sim.nets();
    assert_eq!(nets.voltage(b.b.pin("OUTL"), nets.find("GND").unwrap()), None);
    b.b.power(true);
    // The PLL takes 16 frames again, and the filter 20.
    assert!(!b.plays(34));
    assert!(b.plays(6));
}
