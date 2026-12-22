//! Tests cite Texas Instruments' SNx4HC595 datasheet, SCLS041 rev J.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use std::future::Future;

use microsim_core::sim::{Builder, Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{Pins, Requirements, SN74_2V, SN74_4V5, Timing, add};
use microsim_logic::testing::contender;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level of a clock: well over every
/// minimum pulse duration and set-up time in section 6.6.
const HALF: Time = ns(100);

/// The drivers a bench, standing in for a microcontroller, holds on a
/// chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    ser: DriverId,
    srclk: DriverId,
    srclr: DriverId,
    rclk: DriverId,
    oe: DriverId,
}

/// One 74HC595 with typical timing, its inputs driven from a bench:
/// SRCLR high, OE low and both clocks low from the start.
fn bench(sim: &mut Sim, tied_clocks: bool, rails: Rails) -> (Controls, Pins) {
    bench_of(sim, tied_clocks, rails, |_| Timing::TYPICAL_4V5)
}

/// As [`bench`], with the timing that `timing` gives the 74HC595.
fn bench_of(
    sim: &mut Sim,
    tied_clocks: bool,
    rails: Rails,
    timing: impl FnOnce(&Builder) -> Timing,
) -> (Controls, Pins) {
    let mut net = |name: &str| sim.add_net(name);
    let (srclk, rclk) = match tied_clocks {
        true => {
            let clocks = net("CLK");
            (clocks, clocks)
        }
        false => (net("SRCLK"), net("RCLK")),
    };
    let pins = Pins {
        ser: net("SER"),
        srclk,
        srclr: net("SRCLR"),
        rclk,
        oe: net("OE"),
        q: ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(&mut net),
        qh_serial: net("QH_SERIAL"),
    };
    let u1 = sim.add_component("U1", Some("74HC595"));
    sim.set_rails(u1, rails);
    let mut u1 = sim.build(u1);
    let timing = timing(&u1);
    add(&mut u1, pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let srclk_driver = sim.build(bench).add_driver(pins.srclk, Electrical::PLACEHOLDER);
    let controls = Controls {
        bench,
        ser: sim.build(bench).add_driver(pins.ser, Electrical::PLACEHOLDER),
        srclk: srclk_driver,
        srclr: sim.build(bench).add_driver(pins.srclr, Electrical::PLACEHOLDER),
        rclk: if tied_clocks {
            srclk_driver
        } else {
            sim.build(bench).add_driver(pins.rclk, Electrical::PLACEHOLDER)
        },
        oe: sim.build(bench).add_driver(pins.oe, Electrical::PLACEHOLDER),
    };
    for driver in [controls.srclk, controls.rclk, controls.oe] {
        sim.drive(driver, Drive::Low);
    }
    sim.drive(controls.srclr, Drive::High);
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One clock pulse: rises now, falls after `HALF`, returns after another.
async fn pulse(cx: TaskCx, clock: DriverId) {
    cx.drive(clock, Drive::High);
    cx.delay(HALF).await;
    cx.drive(clock, Drive::Low);
    cx.delay(HALF).await;
}

/// Shift a byte in, most significant bit first: it ends up with bit 0 in
/// stage A.
async fn shift_in(cx: TaskCx, controls: Controls, byte: u8) {
    for bit in (0..8).rev() {
        cx.drive(controls.ser, level(byte >> bit & 1 != 0));
        cx.delay(HALF).await;
        pulse(cx, controls.srclk).await;
    }
}

/// What QA to QH show at `time`, bit 0 from QA, or `None` while any floats.
fn shown(sim: &Sim, pins: &Pins, time: Time) -> Option<u8> {
    pins.q.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
        match sim.nets().level_at(net, time) {
            Level::Low => Some(byte),
            Level::High => Some(byte | 1 << bit),
            _ => None,
        }
    })
}

/// When the last change of `net` happened.
fn last_change(sim: &Sim, net: NetId) -> Time {
    sim.nets().history(net).last().unwrap().0
}

/// A byte shifted in shows on QA to QH once RCLK stores it and OE is low.
///
/// Table 8-1: SRCLK shifts SER in, RCLK stores the shift register, and the
/// outputs show it once OE is low. Section 6.7: QA – QH follow RCLK by tpd, 17
/// ns typical at 4.5 V and 25 °C.
#[test]
fn a_byte_shifted_in_shows_after_the_storage_clock() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, false, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0b1010_0110).await;
        let stored = cx.now();
        pulse(cx, controls.rclk).await;
        stored
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let stored = sim.take_result(&task).unwrap();
    // Before the first storage clock, nobody knows what the outputs show,
    // but they are driven.
    assert_eq!(shown(&sim, &pins, stored), None);
    assert!(pins.q.iter().all(|&net| sim.nets().level_at(net, stored) == Level::Unknown));
    assert_eq!(shown(&sim, &pins, stored + ns(16)), None);
    assert_eq!(shown(&sim, &pins, stored + ns(17)), Some(0b1010_0110));
    for (&net, bit) in pins.q.iter().zip(0..) {
        let changed = if 0b1010_0110 >> bit & 1 != 0 { Level::High } else { Level::Low };
        assert_eq!(
            sim.nets().history(net),
            [(Time::ZERO, Level::Unknown), (stored + ns(17), changed)]
        );
    }
}

/// QH′ is stage H, so it shows each bit eight clocks after it went in.
///
/// Section 6.7: QH′ follows SRCLK by tpd, 17 ns typical at 4.5 V and 25 °C.
/// Before eight clocks, QH′ is driven to a level nobody knows.
#[test]
fn the_serial_output_is_stage_h() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, false, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0b1000_0000).await; // H now holds the 1
        let first = cx.now() - HALF - HALF;
        shift_in(cx, controls, 0).await; // and then a 0
        first
    });
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let last_of_first = sim.take_result(&task).unwrap();
    let first_of_second = last_of_first + HALF * 3;
    assert_eq!(
        sim.nets().history(pins.qh_serial),
        [
            (Time::ZERO, Level::Unknown),
            (last_of_first + ns(17), Level::High),
            (first_of_second + ns(17), Level::Low),
        ]
    );
}

/// With the clocks tied together, the storage register is one clock pulse
/// behind the shift register.
///
/// Section 8.1: "If both clocks are connected together, the shift register
/// always is one clock pulse ahead of the storage register."
#[test]
fn with_tied_clocks_the_storage_register_is_one_pulse_behind() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, true, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0b1111_0000).await;
        cx.drive(controls.ser, Drive::High);
        cx.delay(HALF).await;
        pulse(cx, controls.srclk).await; // the ninth
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    // After nine pulses the storage register holds what the shift register
    // held after eight.
    assert_eq!(shown(&sim, &pins, sim.now()), Some(0b1111_0000));
}

/// SRCLR low clears the shift register and leaves the storage register as it
/// was.
///
/// Table 8-1: SRCLR low clears the shift register, whatever SRCLK does, and
/// only RCLK↑ changes the storage register. Section 6.7: QH′ goes low tPHL
/// after SRCLR, 18 ns typical at 4.5 V and 25 °C.
#[test]
fn srclr_clears_the_shift_register_only() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, false, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0xff).await;
        pulse(cx, controls.rclk).await;
        cx.drive(controls.srclr, Drive::Low);
        let cleared = cx.now();
        cx.delay(HALF).await;
        pulse(cx, controls.srclk).await; // ignored: SER is still high
        cx.drive(controls.srclr, Drive::High);
        cx.delay(HALF).await;
        pulse(cx, controls.rclk).await;
        cleared
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let cleared = sim.take_result(&task).unwrap();
    assert_eq!(last_change(&sim, pins.qh_serial), cleared + ns(18));
    assert_eq!(sim.nets().level(pins.qh_serial), Level::Low);
    assert_eq!(shown(&sim, &pins, cleared + HALF), Some(0xff), "the storage register is kept");
    assert_eq!(shown(&sim, &pins, sim.now()), Some(0), "the shift register was clear");
}

/// OE high puts QA to QH in the high-impedance state, and OE low enables them
/// again.
///
/// Table 8-1: OE high disables the outputs, OE low enables them. Section 6.7:
/// tdis, 23 ns, and ten, 15 ns, typical at 4.5 V and 25 °C.
#[test]
fn oe_puts_the_outputs_in_the_high_impedance_state() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, false, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0x5a).await;
        pulse(cx, controls.rclk).await;
        cx.drive(controls.oe, Drive::High);
        let disabled = cx.now();
        cx.delay(HALF).await;
        cx.drive(controls.oe, Drive::Low);
        (disabled, cx.now())
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let (disabled, enabled) = sim.take_result(&task).unwrap();
    assert_eq!(shown(&sim, &pins, disabled + ns(22)), Some(0x5a));
    assert_eq!(shown(&sim, &pins, disabled + ns(23)), None);
    assert!(
        pins.q.iter().all(|&net| sim.nets().level_at(net, disabled + ns(23)) == Level::Floating)
    );
    assert_eq!(shown(&sim, &pins, enabled + ns(14)), None);
    assert_eq!(shown(&sim, &pins, enabled + ns(15)), Some(0x5a));
}

/// Two chips, the first's QH′ on the second's SER and the clocks shared, make a
/// 16-bit register.
///
/// Section 3: the shift register has "serial outputs for cascading". The first
/// eight bits the second takes in are the first's unknown power-up contents: no
/// finding, as on hardware.
#[test]
fn two_chips_cascade_into_sixteen_bits() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, first) = bench(&mut sim, false, rails);
    let second = Pins {
        ser: first.qh_serial,
        q: ["QA2", "QB2", "QC2", "QD2", "QE2", "QF2", "QG2", "QH2"].map(|name| sim.add_net(name)),
        qh_serial: sim.add_net("QH_SERIAL2"),
        ..first
    };
    let u2 = sim.add_component("U2", Some("74HC595"));
    sim.set_rails(u2, rails);
    add(&mut sim.build(u2), second, Timing::TYPICAL_4V5);
    sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0x12).await; // ends up in the second
        shift_in(cx, controls, 0x34).await;
        pulse(cx, controls.rclk).await;
    });
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(
        (shown(&sim, &first, sim.now()), shown(&sim, &second, sim.now())),
        (Some(0x34), Some(0x12))
    );
}

/// A shift clock edge while SER floats is a finding.
///
/// On hardware, a floating CMOS input reads as whatever it drifts to. The
/// datasheet does not describe it.
#[test]
fn shifting_in_a_floating_ser_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, false, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls.srclk).await;
    });
    let Err(Fault::Component {
        fault: ComponentFault::Finding { kind, net, time, by, .. }, ..
    }) = sim.run_until(Time::from_us(5))
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), time, by),
        (FindingKind::FloatingInput, Some("SER"), HALF, "SER")
    );
}

// ---- timing requirements: section 6.6, the 25 °C column at 4.5 V ----

/// Run a script against a bench with SER held low, until 5 us.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, false, rails);
    sim.drive(controls.ser, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(5))
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC595".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// SER that changes less than 20 ns before SRCLK rises is a finding.
///
/// Section 6.6: tsu, SER before SRCLK↑, 20 ns at 4.5 V and 25 °C.
#[test]
fn ser_must_settle_before_the_shift_clock() {
    let ser_then_srclk = |gap| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.ser, Drive::High);
            cx.delay(gap).await;
            pulse(cx, controls.srclk).await;
        })
    };
    assert_eq!(ser_then_srclk(ns(20)), OK);
    let by = "SER before SRCLK↑";
    assert_eq!(ser_then_srclk(ns(19)), found(FindingKind::SetupTime, "SER", HALF + ns(19), by));
    // A change at the edge itself: the hold time is 0 ns, so this is the
    // set-up time missed.
    assert_eq!(ser_then_srclk(ns(0)), found(FindingKind::SetupTime, "SER", HALF, by));
}

/// An SRCLK or RCLK pulse, high or low, shorter than 16 ns is a finding.
///
/// Section 6.6: tw, SRCLK or RCLK high or low, 16 ns at 4.5 V and 25 °C.
#[test]
fn clock_pulses_must_last() {
    // SRCLK rises at HALF, stays high for `high`, then low for `low`, then
    // rises again.
    let srclk = |high, low| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.srclk, Drive::High);
            cx.delay(high).await;
            cx.drive(controls.srclk, Drive::Low);
            cx.delay(low).await;
            cx.drive(controls.srclk, Drive::High);
        })
    };
    assert_eq!(srclk(ns(16), ns(16)), OK);
    let (kind, at) = (FindingKind::PulseDuration, HALF + ns(15));
    assert_eq!(srclk(ns(15), HALF), found(kind, "SRCLK", at, "SRCLK high"));
    let at = HALF * 2 + ns(15);
    assert_eq!(srclk(HALF, ns(15)), found(kind, "SRCLK", at, "SRCLK low"));

    let rclk_high = |high| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.rclk, Drive::High);
            cx.delay(high).await;
            cx.drive(controls.rclk, Drive::Low);
        })
    };
    assert_eq!(rclk_high(ns(16)), OK);
    assert_eq!(rclk_high(ns(15)), found(kind, "RCLK", HALF + ns(15), "RCLK high"));
}

/// RCLK that rises less than 15 ns after SRCLK is a finding, unless both rise
/// at once.
///
/// Section 6.6: tsu, SRCLK↑ before RCLK↑, 15 ns at 4.5 V and 25 °C. Footnote 1:
/// "The clocks can be tied together", so edges at the same instant are allowed.
#[test]
fn the_storage_clock_must_follow_the_shift_clock_or_come_with_it() {
    let srclk_then_rclk = |gap| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.srclk, Drive::High);
            cx.delay(gap).await;
            cx.drive(controls.rclk, Drive::High);
        })
    };
    assert_eq!(srclk_then_rclk(ns(15)), OK);
    assert_eq!(srclk_then_rclk(ns(0)), OK, "as if tied");
    let by = "SRCLK↑ before RCLK↑";
    assert_eq!(srclk_then_rclk(ns(14)), found(FindingKind::SetupTime, "SRCLK", HALF + ns(14), by));
}

/// Which clock rises after SRCLR changes, in
/// `srclr_has_set_up_times_and_a_minimum_pulse`.
#[derive(Clone, Copy)]
enum Then {
    /// RCLK, while SRCLR is low.
    Rclk,
    /// SRCLK, once SRCLR is high again.
    Srclk,
}

/// An SRCLR pulse shorter than 16 ns, or a clock less than 10 ns after SRCLR
/// changes, is a finding.
///
/// Section 6.6, at 4.5 V and 25 °C: tsu, SRCLR low before RCLK↑, and SRCLR high
/// (inactive) before SRCLK↑, 10 ns. tw, SRCLR low, 16 ns.
#[test]
fn srclr_has_set_up_times_and_a_minimum_pulse() {
    // SRCLR goes low at HALF for `low`. A clock rises `gap` after the
    // change of SRCLR before it.
    let clear = |low, then, gap| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.srclr, Drive::Low);
            if let Then::Rclk = then {
                cx.delay(gap).await;
                cx.drive(controls.rclk, Drive::High);
            }
            cx.delay(low).await;
            cx.drive(controls.srclr, Drive::High);
            if let Then::Srclk = then {
                cx.delay(gap).await;
                cx.drive(controls.srclk, Drive::High);
            }
        })
    };
    let kind = FindingKind::SetupTime;

    assert_eq!(clear(HALF, Then::Rclk, ns(10)), OK);
    let by = "SRCLR low before RCLK↑";
    assert_eq!(clear(HALF, Then::Rclk, ns(9)), found(kind, "SRCLR", HALF + ns(9), by));

    assert_eq!(clear(HALF, Then::Srclk, ns(10)), OK);
    let by = "SRCLR high before SRCLK↑";
    let at = HALF * 2 + ns(9);
    assert_eq!(clear(HALF, Then::Srclk, ns(9)), found(kind, "SRCLR", at, by));

    assert_eq!(clear(ns(16), Then::Srclk, HALF), OK);
    let (kind, at) = (FindingKind::PulseDuration, HALF + ns(15));
    assert_eq!(clear(ns(15), Then::Srclk, HALF), found(kind, "SRCLR", at, "SRCLR low"));
}

/// While OE is low, another driver on an output is a contention.
///
/// Section 8.3: the outputs have "a ±6-mA Output Drive at 5 V", so they source
/// as well as sink.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders: [_; 9] = std::array::from_fn(|output| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, false, rails);
        let net = if output < 8 { pins.q[output] } else { pins.qh_serial };
        contender(sim, controls.bench, net)
    });
    let names = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH", "QH′"];
    assert_eq!(contenders, names);
}

/// How long after RCLK the outputs of a 74HC595 with `parameters` show what
/// it stored, on a simulation with `seed`.
fn storage_delay(parameters: &Parameters, seed: u64) -> Time {
    let mut sim = Sim::with_seed(seed);
    let rails = sim.add_rails("VCC", "GND");
    let timing = |sim: &Builder| Timing::of(parameters, Requirements::SN74_4V5, sim);
    let (controls, pins) = bench_of(&mut sim, false, rails, timing);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        shift_in(cx, controls, 0xFF).await;
        let stored = cx.now();
        pulse(cx, controls.rclk).await;
        stored
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let stored = sim.take_result(&task).unwrap();
    last_change(&sim, pins.q[0]) - stored
}

/// Section 6.7: tpd from RCLK to QA – QH at 4.5 V and 50 pF is 17 ns typical
/// at 25 °C, and 37 ns at most over the SN74HC595's temperature range.
#[test]
fn the_outputs_move_with_the_parameter_tpd_from_rclk() {
    let parameters = Parameters::new(SN74_4V5);
    assert_eq!(storage_delay(&parameters.clone().params(Param::Typical), 0), ns(17));
    assert_eq!(storage_delay(&parameters.clone().params(Param::Maximum), 0), ns(37));
    let set = parameters.clone().param("tpd(RCLK-Q)", "30 ns").unwrap();
    assert_eq!(storage_delay(&set, 0), ns(30));
    assert!(parameters.clone().param("tpd(RCLK-Q)", "38 ns").is_err());
    let slow = parameters.param_force("tpd(RCLK-Q)", "38 ns").unwrap();
    assert_eq!(storage_delay(&slow, 0), ns(38));
}

#[test]
fn the_delay_of_the_outputs_follows_from_the_seed() {
    let parameters = Parameters::new(SN74_4V5);
    let delays: Vec<_> = (0..8).map(|seed| storage_delay(&parameters, seed)).collect();
    assert!(delays.iter().all(|delay| (ns(17)..=ns(37)).contains(delay)), "{delays:?}");
    assert!(delays.iter().any(|&delay| delay != delays[0]), "{delays:?}");
    assert_eq!(storage_delay(&parameters, 3), delays[3]);
}

/// Section 6.7: each delay at 2 V and at 4.5 V, with 50 pF, typical and at
/// most.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::SN74_4V5;
    let typical = of(SN74_4V5, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_4V5 });
    assert_eq!(of(SN74_4V5, Param::Maximum, requirements), Timing::MAX_SN74_4V5);

    let requirements = Requirements::SN74_2V;
    let typical = Timing {
        srclk_to_qh_serial: ns(50),
        srclr_to_qh_serial: ns(51),
        rclk_to_q: ns(50),
        enable: ns(40),
        disable: ns(42),
        requirements,
    };
    assert_eq!(of(SN74_2V, Param::Typical, requirements), typical);
    let maximum = Timing {
        srclk_to_qh_serial: ns(200),
        srclr_to_qh_serial: ns(219),
        rclk_to_q: ns(187),
        enable: ns(187),
        disable: ns(250),
        requirements,
    };
    assert_eq!(of(SN74_2V, Param::Maximum, requirements), maximum);
}

/// Table 8-1: "Shift register is cleared" while SRCLR is low, whatever the
/// clocks do, so also if it has been low since power-up.
#[test]
fn a_srclr_low_from_power_up_clears_the_shift_register() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, false, rails);
    sim.drive(controls.srclr, Drive::Low);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        let stored = cx.now();
        pulse(cx, controls.rclk).await;
        stored
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let stored = sim.take_result(&task).unwrap();
    assert_eq!(sim.nets().level_at(pins.qh_serial, stored), Level::Low);
    assert_eq!(shown(&sim, &pins, stored + ns(17)), Some(0));
}

/// Table 5-1: the pins of the 16-pin packages. The table leaves out that VCC is
/// pin 16, which the drawing above it has.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{package_nets, pin_number};

    use super::{SN74HC595, pinout};

    let wiring = SN74HC595.wiring(package_nets(16));
    let supplies: Vec<_> = wiring.supplies.keys().map(String::as_str).collect();
    assert_eq!(supplies, ["16", "8"]);
    assert_eq!((SN74HC595.pins[15], SN74HC595.pins[7]), ("VCC", "GND"));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.q.map(pin_number), [15, 1, 2, 3, 4, 5, 6, 7]);
    let inputs = [pins.ser, pins.srclk, pins.srclr, pins.rclk, pins.oe];
    assert_eq!(inputs.map(pin_number), [14, 11, 10, 12, 13]);
    assert_eq!(pin_number(pins.qh_serial), 9);
}
