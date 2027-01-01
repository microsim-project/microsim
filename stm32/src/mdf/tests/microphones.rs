//! Tests of the ADF and the MDF with real microphones, the MP34DT05-A of
//! `microsim-parts`.

use std::f64::consts::TAU;

use microsim_core::sim::Quantity;
use microsim_core::sim::net::Rails;
use microsim_parts::audio::mp34dt05a::{self, Timing};

use super::motor::{ONE, mdf};
use super::*;

/// A Sinc4 that decimates by 64, whose full scale is 2^24, over 4.
const SAMPLED: u32 = 63 << 8 | 4 << 4 | 0x2C << 20;
const FULL_SCALE: f64 = (1u32 << 22) as f64;
/// The sampling frequency, from 2 MHz.
const RATE: f64 = 31_250.0;

/// A microphone on the pads `cck` and `sdi`, with L/R high or low, which hears
/// a sine of `frequency` with an amplitude of `pascals` after its turn-on time.
fn microphone(b: &mut Bench, [cck, sdi]: [&str; 2], lr: bool, [frequency, pascals]: [f64; 2]) {
    let Rails { vcc, gnd } = b.mcu.rails;
    let [clk, dout] = [cck, sdi].map(|pad| b.mcu.pad(pad).unwrap());
    let sound = Quantity::new(&b.mcu.sim, 0.0);
    let pins = mp34dt05a::Pins { lr: if lr { vcc } else { gnd }, clk, dout };
    let microphone = mp34dt05a::add(&mut b.part(), pins, Timing::LONGEST, sound);
    let sine = |n: u32| pascals * (TAU * frequency * f64::from(n) / 100_000.0).sin();
    let samples: Vec<_> = (0..2_000).map(sine).collect();
    microphone.play(&mut b.mcu.sim, 100_000, &samples);
}

/// The amplitude of `frequency` in the samples, in pascals: the microphone has
/// -26 dBFS at 1 Pa RMS. What the Sinc4 loses at the frequency is added.
fn amplitude(samples: &[i32], frequency: f64) -> f64 {
    let parts = (0..).zip(samples).fold([0.0; 2], |[sin, cos], (n, &sample)| {
        let (sample, angle) = (f64::from(sample), TAU * frequency * f64::from(n) / RATE);
        [sin + sample * angle.sin(), cos + sample * angle.cos()]
    });
    let amplitude = parts[0].hypot(parts[1]) * 2.0 / samples.len() as f64 / FULL_SCALE;
    let angle = TAU / 2.0 * frequency / RATE;
    amplitude * 2f64.sqrt() / 10f64.powf(-26.0 / 20.0) / (angle.sin() / angle).powi(4)
}

/// Five periods of 1 kHz and ten of 2 kHz are 156.25 samples, so near enough.
const COUNT: usize = 156;

/// Two microphones share a line: the one with L/R low has its bits at the
/// rising edge of the clock, and the other one at the falling edge.
#[test]
fn the_mdf_records_two_microphones_on_one_line() {
    let mut b = mdf();
    microphone(&mut b, ["PB8", "PB1"], false, [1_000.0, 2.0]);
    microphone(&mut b, ["PB8", "PB1"], true, [2_000.0, 4.0]);
    b.start(HALF, LF).set(ONE + reg::BSMXCR, 1).set(reg::GCR, 1 << 4);
    for path in [0, ONE] {
        b.set(path + reg::DFLTCICR, SAMPLED).set(path + reg::DFLTRSFR, BARE);
        b.set(path + reg::DFLTCR, 2 << 4 | 1);
    }
    b.pass(11_000).set(reg::GCR, 1 << 4 | 1);
    let samples = b.samples(2 * COUNT);
    for (first, expected) in [(0, [2.0, 0.0]), (1, [0.0, 4.0])] {
        let one: Vec<_> = samples.iter().copied().skip(first).step_by(2).collect();
        for (frequency, expected) in [1_000.0, 2_000.0].into_iter().zip(expected) {
            let found = amplitude(&one, frequency);
            assert!((found - expected).abs() < 0.05, "{first} {frequency} Hz: {found} Pa");
        }
    }
    assert_eq!(b.mcu.sim.findings(), []);
}

#[test]
fn the_adf_records_a_microphone() {
    let mut b = bench();
    microphone(&mut b, ["PB3", "PB4"], false, [1_000.0, 3.0]);
    b.start(HALF, LF).filter(SAMPLED, BARE, 0).pass(11_000);
    // What is in the FIFO is from before the sound.
    b.set(reg::DFLTCR, 0).pass(5).set(reg::DFLTCR, 1);
    b.samples(8);
    let found = amplitude(&b.samples(COUNT), 1_000.0);
    assert!((found - 3.0).abs() < 0.05, "{found} Pa");
    assert_eq!(b.mcu.sim.findings(), []);
}
