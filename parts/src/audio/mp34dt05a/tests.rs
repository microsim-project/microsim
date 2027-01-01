//! Tests of the MP34DT05-A, which cite ST's datasheet DS12239 rev 5.

use std::f64::consts::TAU;

use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{MP34DT05A, Mp34dt05a};
use crate::description::testing;

/// 2 MHz, in two halves.
const HALF: Time = Time::from_ns(250);

struct Bench {
    b: testing::Bench,
}

fn drive(b: &mut testing::Bench, pin: &str, drive: Drive) {
    match drive {
        Drive::HighZ => b.release(&[pin]),
        drive => b.set(&[pin], drive == Drive::High),
    }
}

/// The microphone with L/R at `lr`, in a silence, with CLK low.
fn bench(lr: Drive) -> Bench {
    let mut b = testing::Bench::new(&MP34DT05A, None);
    drive(&mut b, "LR", lr);
    drive(&mut b, "CLK", Drive::Low);
    let mut b = Bench { b };
    b.microphone().sound().clone().set_now(&mut b.b.sim, 0.0);
    b.run(Time::from_us(20));
    b
}

impl Bench {
    fn microphone(&self) -> Mp34dt05a {
        self.b.part.handle::<Mp34dt05a>().unwrap().clone()
    }

    fn pressure(&mut self, pascals: f64) -> &mut Self {
        self.microphone().sound().set_now(&mut self.b.sim, pascals);
        self
    }

    fn run(&mut self, span: Time) -> &mut Self {
        let until = self.b.sim.now() + span;
        assert_eq!(self.b.sim.run_until(until), Ok(Stop::Deadline));
        self
    }

    /// A half of a period of CLK, and what DOUT has at its end.
    fn half(&mut self, clk: Drive, span: Time) -> Level {
        drive(&mut self.b, "CLK", clk);
        self.run(span);
        self.b.level("DOUT")
    }

    /// The bits of `count` periods: those while CLK is low, and while it is
    /// high.
    fn bits(&mut self, count: usize) -> [Vec<Level>; 2] {
        let mut halves = [Vec::new(), Vec::new()];
        for _ in 0..count {
            halves[1].push(self.half(Drive::High, HALF));
            halves[0].push(self.half(Drive::Low, HALF));
        }
        halves
    }

    /// The mean of `count` bits, where a one is 1 and a zero -1. L/R is low.
    fn mean(&mut self, count: usize) -> f64 {
        mean(&self.bits(count)[0])
    }

    /// Let Ton pass with the clock running.
    fn start(&mut self) -> &mut Self {
        self.bits(20_000);
        self
    }

    /// The findings of periods with these times of CLK high and low.
    fn found(&mut self, periods: &[(u64, u64)]) -> Vec<FindingKind> {
        self.b.sim.allow(FindingKind::ClockFrequency);
        self.b.sim.allow(FindingKind::PulseDuration);
        for &(high, low) in periods {
            self.half(Drive::High, Time::from_ns(high));
            self.half(Drive::Low, Time::from_ns(low));
        }
        self.b.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

fn mean(bits: &[Level]) -> f64 {
    let sum: i32 = bits
        .iter()
        .map(|bit| match bit {
            Level::High => 1,
            Level::Low => -1,
            level => panic!("DOUT is {level:?}"),
        })
        .sum();
    f64::from(sum) / bits.len() as f64
}

/// Table 6: with L/R at GND the data is valid while CLK is low, and DOUT has
/// high impedance while CLK is high. With L/R at VDD it is the other way
/// around. "As the L/R pin is internally connected to GND via a 200 kohm
/// pull/down resistor, it is not mandatory to connect the pin itself to GND".
#[test]
fn lr_selects_the_half_of_the_clock() {
    for (lr, driven) in [(Drive::Low, 0), (Drive::HighZ, 0), (Drive::High, 1)] {
        let bits = bench(lr).bits(100);
        let is_driven = bits.map(|bits| bits.iter().filter(|bit| bit.bit().is_some()).count());
        // The first edge after which it is to drive is that of the first bit.
        assert_eq!(is_driven[driven], 100);
        assert_eq!(is_driven[1 - driven], 0);
    }
}

/// Table 4: Tdv is at most 105 ns, and Tdis at most 10 ns.
#[test]
fn dout_follows_the_clock_after_its_delays() {
    let mut b = bench(Drive::Low);
    b.bits(10);
    assert!(b.half(Drive::High, Time::from_ns(9)).bit().is_some());
    b.run(Time::from_ns(1));
    assert_eq!(b.b.level("DOUT"), Level::Floating);
    b.run(Time::from_ns(240));
    assert_eq!(b.half(Drive::Low, Time::from_ns(104)), Level::Floating);
    b.run(Time::from_ns(1));
    assert!(b.b.level("DOUT").bit().is_some());
}

/// Table 2: Ton is 10 ms at most, "from the first clock edge to valid output
/// data".
#[test]
fn the_sound_is_there_after_the_turn_on_time() {
    let mut b = bench(Drive::Low);
    b.pressure(10.0);
    assert!(b.mean(19_999).abs() < 1e-3);
    assert!((b.mean(2_000) - 0.354).abs() < 0.01);
    // Table 4: a clock that stands still has it power down, and turn on anew.
    b.run(Time::from_us(5));
    assert!(b.mean(19_999).abs() < 1e-3);
    assert!(b.mean(2_000) > 0.3);
}

/// Table 2: the sensitivity is typically -26 dBFS, at 94 dBSPL, which is 1 Pa
/// RMS.
#[test]
fn a_sine_of_94_db_is_26_db_below_full_scale() {
    let mut b = bench(Drive::Low);
    b.start();
    // 1 kHz, at 50 kHz, for 10 periods.
    let sine = |n: u32| 2f64.sqrt() * (TAU * f64::from(n) / 50.0).sin();
    let samples: Vec<_> = (0..500).map(sine).collect();
    let microphone = b.microphone();
    microphone.play(&mut b.b.sim, 50_000, &samples);
    let bits = &b.bits(20_000)[0];
    let parts = (0u32..).zip(bits).fold([0.0; 2], |[sin, cos], (n, bit)| {
        let (one, angle) = (mean(&[*bit]), TAU * f64::from(n) / 2_000.0);
        [sin + one * angle.sin(), cos + one * angle.cos()]
    });
    let amplitude = parts[0].hypot(parts[1]) * 2.0 / 20_000.0;
    let dbfs = 20.0 * amplitude.log10();
    assert!((dbfs + 26.0).abs() < 0.1, "{dbfs}");
}

#[test]
fn the_sound_has_a_sign_and_is_clipped_at_full_scale() {
    let mut b = bench(Drive::Low);
    b.start();
    for (pascals, expected) in
        [(0.0, 0.0), (5.0, 0.177), (-5.0, -0.177), (40.0, 1.0), (-40.0, -1.0)]
    {
        b.pressure(pascals).bits(20);
        let mean = b.mean(2_000);
        assert!((mean - expected).abs() < 0.01, "{pascals} Pa: {mean}");
    }
}

#[test]
fn a_sound_that_the_test_has_not_set_stops_the_run() {
    let mut b = testing::Bench::new(&MP34DT05A, None);
    drive(&mut b, "LR", Drive::Low);
    for _ in 0..19_900 {
        for clk in [Drive::High, Drive::Low] {
            drive(&mut b, "CLK", clk);
            let until = b.sim.now() + HALF;
            b.sim.run_until(until).unwrap();
        }
    }
    let stopped = (0..600).find_map(|n| {
        drive(&mut b, "CLK", if n % 2 == 0 { Drive::High } else { Drive::Low });
        let until = b.sim.now() + HALF;
        b.sim.run_until(until).err()
    });
    let Some(Fault::Component { fault: ComponentFault::Undefined { what }, .. }) = stopped else {
        panic!("{stopped:?}");
    };
    assert_eq!(what, "the sound at an MP34DT05-A for which the test has set none");
}

/// Table 4: TCLK is 308 ns to 1000 ns, and the power-down mode has 0.23 MHz at
/// most.
#[test]
fn a_clock_that_is_for_neither_mode_is_a_finding() {
    let found = |high, low| bench(Drive::Low).found(&[(high, low); 4]);
    assert_eq!(found(154, 154), []);
    assert_eq!(found(500, 500), []);
    assert_eq!(found(2_174, 2_174), []);
    assert!(found(153, 154).contains(&FindingKind::ClockFrequency));
    assert!(found(501, 500).contains(&FindingKind::ClockFrequency));
    assert!(found(2_170, 2_170).contains(&FindingKind::ClockFrequency));
    // A clock that changes has a period that is neither.
    let changes = [(250, 250), (250, 2_000), (250, 250), (250, 250)];
    assert_eq!(bench(Drive::Low).found(&changes), [] as [FindingKind; 0]);
}

/// Table 2 note 3: "Duty cycle: min = 40% max = 60%."
#[test]
fn a_duty_cycle_out_of_its_range_is_a_finding() {
    let found = |high, low| bench(Drive::Low).found(&[(high, low); 4]);
    for (high, low) in [(200, 300), (300, 200)] {
        assert_eq!(found(high, low), []);
    }
    for (high, low) in [(199, 301), (301, 199)] {
        let kinds = found(high, low);
        assert!(!kinds.is_empty());
        assert!(kinds.iter().all(|kind| *kind == FindingKind::PulseDuration));
    }
}
