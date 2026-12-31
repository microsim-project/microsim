use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square, Threshold, Thresholds};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Frequency;

use super::{Counted, Limit, Rises};
use crate::port::Pin;

const US: fn(u64) -> Time = Time::from_us;
const NS: fn(u64) -> Time = Time::from_ns;

/// A pin on 3 V, read with CMOS thresholds, and the driver of a bench on it,
/// which drives it low from time zero.
fn bench() -> (Sim, Pin, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.0);
    let net = sim.net_add("PIN");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let driver = sim.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    let input = sim.nets_mut().input_add(net, rails, cmos.always().to_vec(), Time::ZERO);
    sim.drive(driver, Drive::Low);
    (sim, Pin { net, input }, driver)
}

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// A pulse at 10 µs, 1 MHz from 20 µs, 2 MHz from 30 µs, high from 40.2 µs,
/// in the high half of a period, and low from 50 µs, read at 60 µs.
fn waves() -> (Sim, Rises) {
    let (mut sim, pin, driver) = bench();
    let changes = [
        (US(10), Drive::High),
        (US(11), Drive::Low),
        (US(20), clock(1_000_000, US(20))),
        (US(30), clock(2_000_000, US(30))),
        (NS(40_200), Drive::High),
        (US(50), Drive::Low),
    ];
    for (time, drive) in changes {
        sim.driver_schedule(driver, drive, time);
    }
    assert_eq!(sim.advance_to(US(60)), Ok(Stop::Deadline));
    (sim, Rises(pin))
}

/// Each wave's rises count: the pulse's, the first clock's 10 from 20 µs, the
/// rise at 30 µs as the second starts in the first's low half, and the
/// second's 20 up to 40 µs. Going high from the second's high half is none.
#[test]
fn rises_are_counted_across_levels_and_clocks() {
    let (sim, rises) = waves();
    let nets = sim.nets();
    assert_eq!(rises.between(nets, Time::ZERO, US(60)), 32);
    assert_eq!(rises.between(nets, US(10), US(60)), 31);
    assert_eq!(rises.between(nets, US(5), US(10)), 1);
    assert_eq!(rises.between(nets, US(20), US(30)), 10);
    assert_eq!(rises.between(nets, US(41), US(60)), 0);
}

#[test]
fn the_nth_rise_is_found_across_levels_and_clocks() {
    let (sim, rises) = waves();
    let nth = |n| rises.nth_after(sim.nets(), Time::ZERO, n);
    assert_eq!(nth(1), Some(US(10)));
    assert_eq!(nth(2), Some(US(20)));
    assert_eq!(nth(11), Some(US(29)));
    assert_eq!(nth(12), Some(US(30)));
    assert_eq!(nth(13), Some(NS(30_500)));
    assert_eq!(nth(32), Some(US(40)));
    assert_eq!(nth(33), None, "the pin reads a level now");
}

/// A fall is a change to low: the pulse's end, the first clock's in its
/// high half, and none where a level cuts the second's high half off, until
/// the pin goes low.
#[test]
fn falls_are_found_across_levels_and_clocks() {
    let (sim, rises) = waves();
    let fall = |from| rises.fall_after(sim.nets(), from);
    assert_eq!(fall(Time::ZERO), Some(US(11)));
    assert_eq!(fall(US(11)), Some(NS(20_500)));
    assert_eq!(fall(NS(40_100)), Some(US(50)));
    assert_eq!(fall(US(50)), None, "the pin reads a level now");
}

/// The half periods of a pin are from a rise to the next fall and from
/// there to the next rise, whatever the wave.
#[test]
fn halves_at_a_pin_go_from_rises_to_falls() {
    let (sim, rises) = waves();
    let halves = |from, n| Counted::Pin(rises).halves_after(sim.nets(), from, n);
    assert_eq!(halves(US(10), 0), Some(US(10)));
    assert_eq!(halves(US(10), 1), Some(US(11)));
    assert_eq!(halves(US(10), 2), Some(US(20)));
    assert_eq!(halves(US(10), 3), Some(NS(20_500)));
    assert_eq!(halves(US(20), 4), Some(US(22)));
    let at_or_after = |time| Counted::Pin(rises).at_or_after(sim.nets(), time);
    assert_eq!(at_or_after(US(10)), Some(US(10)));
    assert_eq!(at_or_after(NS(10_500)), Some(US(20)));
}

/// A clock that the pin reads now brings the rises after now.
#[test]
fn the_rises_of_a_clock_the_pin_reads_now_are_known() {
    let (mut sim, pin, driver) = bench();
    sim.driver_schedule(driver, clock(1_000_000, US(100)), US(100));
    assert_eq!(sim.advance_to(NS(100_500)), Ok(Stop::Deadline));
    assert_eq!(Rises(pin).nth_after(sim.nets(), US(99), 3), Some(US(102)));
}

/// fTA is 16 MHz at most, SLASE59F table 5-13: no pulse nor clock above is
/// too short or too fast, also where a check starts within a pulse.
#[test]
fn waves_within_the_limit_are_no_finding() {
    let (sim, rises) = waves();
    let limit = Limit::Fixed(Frequency::from_mhz(16));
    let findings = rises.check(sim.nets(), &limit, (NS(10_010), US(60)), "TACLK");
    assert!(findings.is_empty(), "{findings:?}");
}

/// At 16 MHz and a duty cycle of 40 %, a half is 25 ns at least.
#[test]
fn a_pulse_shorter_than_the_limit_allows_is_a_finding() {
    let limit = Limit::Fixed(Frequency::from_mhz(16));
    let kinds = |width| {
        let (mut sim, pin, driver) = bench();
        sim.driver_schedule(driver, Drive::High, US(1));
        sim.driver_schedule(driver, Drive::Low, US(1) + width);
        assert_eq!(sim.advance_to(US(2)), Ok(Stop::Deadline));
        let findings = Rises(pin).check(sim.nets(), &limit, (Time::ZERO, US(2)), "TACLK");
        findings.into_iter().map(|finding| finding.kind).collect::<Vec<_>>()
    };
    assert_eq!(kinds(NS(25)), []);
    assert_eq!(kinds(NS(24)), [FindingKind::PulseDuration]);
}

/// A clock of 32 MHz divided by 4 is 8 MHz.
#[test]
fn a_clock_faster_than_the_limit_allows_is_a_finding() {
    let limit = Limit::Fixed(Frequency::from_mhz(16));
    let kind = |square: Square| {
        let (mut sim, pin, driver) = bench();
        sim.drive(driver, Drive::Clock(square));
        let finding = Rises(pin).check_at(sim.nets(), &limit, (Time::ZERO, "TACLK"));
        finding.map(|finding| finding.kind)
    };
    let fast = Square::new(Frequency::from_mhz(32), Time::ZERO);
    assert_eq!(kind(fast.divided_by(4)), None);
    assert_eq!(kind(fast), Some(FindingKind::ClockFrequency));
}
