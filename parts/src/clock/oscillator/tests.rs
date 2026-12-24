use microsim_core::sim::net::{Level, NetId, Rails, SourceId, Square, Wave};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Frequency;

use super::add;

/// An oscillator of 10 MHz on a supply of 5 V.
fn bench() -> (Sim, NetId, SourceId) {
    let mut sim = Sim::new();
    let Rails { vcc, gnd } = sim.add_rails("VCC", "GND");
    let source = sim.add_source(vcc, gnd, 5.0);
    let out = sim.add_net("CLK");
    let mut x1 = sim.build_component("X1", Some("10MHz")).on(Rails { vcc, gnd });
    add(&mut x1, out, Frequency::from_mhz(10));
    (sim, out, source)
}

fn clock(from: Time) -> Wave {
    let clock = Square::new(Frequency::from_mhz(10), from);
    Wave::Clock { clock, high: Level::High, low: Level::Low }
}

#[test]
fn an_oscillator_drives_its_frequency() {
    let (mut sim, out, _) = bench();
    sim.advance_to(Time::from_us(1)).unwrap();
    assert_eq!(sim.nets().wave(out), clock(Time::ZERO));
    let edges: Vec<_> = sim.nets().changes_in(out, Time::from_ns(1)..=Time::from_ns(200)).collect();
    let edges: Vec<_> = edges.iter().map(|edge| (edge.time, edge.to)).collect();
    let expected = [(50, Level::Low), (100, Level::High), (150, Level::Low), (200, Level::High)];
    assert_eq!(edges, expected.map(|(ns, level)| (Time::from_ns(ns), level)));
}

#[test]
fn an_oscillator_without_power_stops_and_starts_again_with_a_rising_edge() {
    let (mut sim, out, source) = bench();
    sim.advance_to(Time::from_ns(330)).unwrap();
    sim.set_source(source, 0.0);
    sim.advance_to(Time::from_ns(420)).unwrap();
    assert_eq!(sim.nets().wave(out), Wave::Steady(Level::Floating));
    sim.set_source(source, 5.0);
    sim.advance_to(Time::from_us(1)).unwrap();
    assert_eq!(sim.nets().wave(out), clock(Time::from_ns(420)));
}

#[test]
#[should_panic(expected = "a clock of 0 Hz")]
fn an_oscillator_of_no_frequency_is_refused() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let out = sim.add_net("CLK");
    add(&mut sim.build_component("X1", None).on(rails), out, Frequency::from_hz(0));
}
