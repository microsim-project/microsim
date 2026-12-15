//! Tests cite Texas Instruments' SNx4HC595 datasheet, SCLS041 rev J.

use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use std::future::Future;

use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Fault, FindingKind};

use super::{Pins, Timing, add};
use crate::testing::contender;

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
    ser: DriverId,
    srclk: DriverId,
    srclr: DriverId,
    rclk: DriverId,
    oe: DriverId,
}

/// One 74HC595 with typical timing, its inputs driven from a bench:
/// SRCLR high, OE low and both clocks low from the start.
fn bench(sim: &mut Sim, tied_clocks: bool) -> (Controls, Pins) {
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
    add(sim, pins, Timing::TYPICAL_4V5);
    let srclk_driver = sim.add_driver(pins.srclk);
    let controls = Controls {
        ser: sim.add_driver(pins.ser),
        srclk: srclk_driver,
        srclr: sim.add_driver(pins.srclr),
        rclk: if tied_clocks { srclk_driver } else { sim.add_driver(pins.rclk) },
        oe: sim.add_driver(pins.oe),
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

/// Table 8-1: SRCLK shifts SER in, RCLK stores the shift register, and the
/// outputs show it once OE is low. Section 6.7: QA – QH follow RCLK by tpd,
/// 17 ns typical.
#[test]
fn a_byte_shifted_in_shows_after_the_storage_clock() {
    let mut sim = Sim::new();
    let (controls, pins) = bench(&mut sim, false);
    let task = sim.spawn(move |cx| async move {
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

/// Section 6.7: QH′ follows SRCLK by tpd, 17 ns typical. It is stage H, so
/// it shows each bit eight clocks after it went in, and is driven to a
/// level nobody knows before.
#[test]
fn the_serial_output_is_stage_h() {
    let mut sim = Sim::new();
    let (controls, pins) = bench(&mut sim, false);
    let task = sim.spawn(move |cx| async move {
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

/// Section 8.1: with the clocks tied together, the shift register is
/// always one clock pulse ahead of the storage register.
#[test]
fn with_tied_clocks_the_storage_register_is_one_pulse_behind() {
    let mut sim = Sim::new();
    let (controls, pins) = bench(&mut sim, true);
    sim.spawn(move |cx| async move {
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

/// Table 8-1: SRCLR low clears the shift register, and SRCLK does nothing
/// meanwhile. The storage register keeps its contents. Section 6.7: QH′
/// goes low tPHL after SRCLR, 18 ns typical.
#[test]
fn srclr_clears_the_shift_register_only() {
    let mut sim = Sim::new();
    let (controls, pins) = bench(&mut sim, false);
    let task = sim.spawn(move |cx| async move {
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

/// Table 8-1: OE high disables the outputs, OE low enables them. Section
/// 6.7: tdis 23 ns and ten 15 ns typical.
#[test]
fn oe_puts_the_outputs_in_the_high_impedance_state() {
    let mut sim = Sim::new();
    let (controls, pins) = bench(&mut sim, false);
    let task = sim.spawn(move |cx| async move {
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

/// Section 3: QH′ is there for cascading. Two chips with the first's QH′
/// on the second's SER, and the clocks shared, make a 16-bit register.
/// The first eight bits the second takes in are the first's unknown
/// power-up contents: no finding, as on hardware.
#[test]
fn two_chips_cascade_into_sixteen_bits() {
    let mut sim = Sim::new();
    let (controls, first) = bench(&mut sim, false);
    let second = Pins {
        ser: first.qh_serial,
        q: ["QA2", "QB2", "QC2", "QD2", "QE2", "QF2", "QG2", "QH2"].map(|name| sim.add_net(name)),
        qh_serial: sim.add_net("QH_SERIAL2"),
        ..first
    };
    add(&mut sim, second, Timing::TYPICAL_4V5);
    sim.spawn(move |cx| async move {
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

#[test]
fn shifting_in_a_floating_ser_is_a_finding() {
    let mut sim = Sim::new();
    let (controls, _) = bench(&mut sim, false);
    sim.spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls.srclk).await;
    });
    let Err(Fault::Finding { kind, net, time, by }) = sim.run_until(Time::from_us(5)) else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), time, by),
        (FindingKind::FloatingInput, Some("SER"), HALF, "74HC595 SER")
    );
}

// ---- timing requirements: section 6.6, the 25 °C column at 4.5 V ----

/// Run a script against a bench with SER held low, until 5 us.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let (controls, _) = bench(&mut sim, false);
    sim.drive(controls.ser, Drive::Low);
    sim.spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(5))
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Finding { kind, net: Some(net.into()), time, by })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// tsu, SER before SRCLK↑: 20 ns.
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
    let by = "74HC595 SER before SRCLK↑";
    assert_eq!(ser_then_srclk(ns(19)), found(FindingKind::SetupTime, "SER", HALF + ns(19), by));
    // A change at the edge itself: the hold time is 0 ns, so this is the
    // set-up time missed.
    assert_eq!(ser_then_srclk(ns(0)), found(FindingKind::SetupTime, "SER", HALF, by));
}

/// tw, SRCLK or RCLK high or low: 16 ns.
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
    assert_eq!(srclk(ns(15), HALF), found(kind, "SRCLK", at, "74HC595 SRCLK high"));
    let at = HALF * 2 + ns(15);
    assert_eq!(srclk(HALF, ns(15)), found(kind, "SRCLK", at, "74HC595 SRCLK low"));

    let rclk_high = |high| {
        run_bench(move |cx, controls| async move {
            cx.delay(HALF).await;
            cx.drive(controls.rclk, Drive::High);
            cx.delay(high).await;
            cx.drive(controls.rclk, Drive::Low);
        })
    };
    assert_eq!(rclk_high(ns(16)), OK);
    assert_eq!(rclk_high(ns(15)), found(kind, "RCLK", HALF + ns(15), "74HC595 RCLK high"));
}

/// tsu, SRCLK↑ before RCLK↑: 15 ns. Edges at the same instant are allowed,
/// because the clocks may be tied together (footnote 1).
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
    let by = "74HC595 SRCLK↑ before RCLK↑";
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

/// tsu, SRCLR low before RCLK↑, and SRCLR high (inactive) before SRCLK↑:
/// 10 ns. tw, SRCLR low: 16 ns.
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
    let by = "74HC595 SRCLR low before RCLK↑";
    assert_eq!(clear(HALF, Then::Rclk, ns(9)), found(kind, "SRCLR", HALF + ns(9), by));

    assert_eq!(clear(HALF, Then::Srclk, ns(10)), OK);
    let by = "74HC595 SRCLR high before SRCLK↑";
    let at = HALF * 2 + ns(9);
    assert_eq!(clear(HALF, Then::Srclk, ns(9)), found(kind, "SRCLR", at, by));

    assert_eq!(clear(ns(16), Then::Srclk, HALF), OK);
    let (kind, at) = (FindingKind::PulseDuration, HALF + ns(15));
    assert_eq!(clear(ns(15), Then::Srclk, HALF), found(kind, "SRCLR", at, "74HC595 SRCLR low"));
}

/// The outputs are push-pull: while OE is low, another driver on one is a
/// contention.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders: [_; 9] = std::array::from_fn(|output| {
        let mut sim = Sim::new();
        let (_, pins) = bench(&mut sim, false);
        let net = if output < 8 { pins.q[output] } else { pins.qh_serial };
        contender(sim, net)
    });
    let names = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH", "QH′"];
    assert_eq!(contenders, names.map(|name| format!("74HC595 {name}")));
}
