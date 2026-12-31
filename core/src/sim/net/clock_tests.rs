//! What a clock on a net does is what its edges would, driven one by one.

use Level::{Conflict, High, Low, Unknown};

use super::*;
use crate::units::{Frequency, Resistance};

const NS: fn(u64) -> Time = Time::from_ns;
const BENCH: ComponentId = ComponentId(0);
const OSC: ComponentId = ComponentId(1);
const OTHER: ComponentId = ComponentId(2);
const R: ComponentId = ComponentId(3);
const PLACEHOLDER: Electrical = Electrical::PLACEHOLDER;

/// 100 MHz that rises at `from` ns: an edge every 5 ns.
fn square(from: u64) -> Square {
    Square::new(Frequency::from_mhz(100), NS(from))
}

/// Nets with rails 5 V apart, which every component but R is on, and a net.
fn bench() -> (Nets, Rails, NetId) {
    let mut nets = Nets::new();
    let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
    nets.source_add(rails.vcc, rails.gnd, 5.0);
    for component in [BENCH, OSC, OTHER] {
        nets.rails_set(component, rails);
    }
    let net = nets.add("CLK");
    (nets, rails, net)
}

fn thresholds() -> Vec<(f64, Thresholds)> {
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    cmos.always().to_vec()
}

fn resistor(nets: &mut Nets, ends: [NetId; 2], ohms: u64) {
    resistor_at(nets, ends, ohms, Time::ZERO);
}

fn resistor_at(nets: &mut Nets, ends: [NetId; 2], ohms: u64, time: Time) {
    let resistance = Resistance::from_ohms(ohms);
    nets.element_add(R, Element::Resistor { ends, resistance }, time);
}

#[test]
fn a_clock_s_frequency_and_phase_are_read_where_it_arrives() {
    let (mut nets, rails, net) = bench();
    let far = nets.add("FAR");
    resistor(&mut nets, [net, far], 33);
    let input = nets.input_add(far, rails, thresholds(), Time::ZERO);
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(3)), NS(4));
    let wave = Wave::Clock { clock: square(3), high: High, low: Low };
    assert_eq!((nets.wave(net), nets.wave(far), nets.reading_wave(input)), (wave, wave, wave));
    assert_eq!(nets.drive_of(osc), Drive::Clock(square(3)));
    nets.drive(osc, Drive::Low, NS(50));
    assert_eq!(nets.reading_wave(input), Wave::Steady(Low));
}

/// It is on its way there for a second, and its whole past is one entry.
#[test]
fn what_a_net_carried_at_a_time_is_given_with_when_it_did() {
    let (mut nets, _, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(3)), NS(4));
    nets.drive(osc, Drive::Low, NS(50));
    let wave = Wave::Clock { clock: square(3), high: High, low: Low };
    assert_eq!(nets.wave_at(net, NS(4)), (NS(4)..NS(50), wave));
    assert_eq!(nets.wave_at(net, NS(49)), (NS(4)..NS(50), wave));
    assert_eq!(nets.wave_at(net, NS(50)), (NS(50)..Time::MAX, Wave::Steady(Low)));
}

#[test]
fn a_clock_costs_nothing_while_nobody_looks() {
    let (mut nets, _, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    let clock = Square::new(Frequency::from_mhz(16), Time::ZERO);
    nets.drive(osc, Drive::Clock(clock), Time::ZERO);
    let second = Time::from_secs(1);
    nets.advance(second);
    assert_eq!(nets.level(net), High, "it rises as the second ends");
    assert_eq!(nets.stretch_at(net, second - NS(1)), (second - Time::from_ps(31_250), Low));
    assert_eq!(nets.changes(net) - nets.wave_changes(net), 32_000_000);
    nets.drive(osc, Drive::HighZ, second);
    assert_eq!(nets.changes_in(net, second - NS(100)..).count(), 4);
}

/// Through 1 kΩ against 1 kΩ to VCC, a clock is between 2.5 V and 5 V.
#[test]
fn a_clock_through_a_divider_may_not_reach_a_level() {
    let (mut nets, rails, net) = bench();
    let far = nets.add("FAR");
    let ohms = Electrical { low: 1e-3, high: 1e-3, ..PLACEHOLDER };
    let osc = nets.driver_add(net, OSC, ohms);
    resistor(&mut nets, [net, far], 1_000);
    resistor(&mut nets, [far, rails.vcc], 1_000);
    let input = nets.input_add(far, rails, thresholds(), Time::ZERO);
    let below = nets.crossing_add(far, rails.gnd, 2.0, Time::ZERO);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    let wave = Wave::Clock { clock: square(0), high: High, low: Unknown };
    assert_eq!(nets.reading_wave(input), wave);
    assert_eq!(nets.reading_wave(below), Wave::Steady(High), "always above 2 V");
    nets.advance(NS(5));
    assert!((nets.voltage(far, rails.gnd).unwrap() - 2.5).abs() < 1e-5);
    nets.advance(NS(10));
    assert_eq!(nets.voltage(far, rails.gnd), Some(5.0));
}

#[test]
fn a_comparator_against_a_clock_reads_its_inverse() {
    let (mut nets, rails, net) = bench();
    let half = nets.add("HALF");
    resistor(&mut nets, [half, rails.vcc], 1_000);
    resistor(&mut nets, [half, rails.gnd], 1_000);
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    let crossing = nets.crossing_add(half, net, 0.0, Time::ZERO);
    nets.watch(half);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    let wave = Wave::Clock { clock: square(0), high: Low, low: High };
    assert_eq!(nets.reading_wave(crossing), wave);
    assert_eq!(nets.next_edge(half), Some(NS(5)), "its net steady, but not its reading");
    assert_eq!(nets.change_take(), Some(half));
}

#[test]
fn a_clock_against_another_driver_is_a_short_whichever_way_it_forces() {
    for against in [Drive::Low, Drive::High, Drive::Clock(square(2))] {
        let (mut nets, _, net) = bench();
        let osc = nets.driver_add(net, OSC, PLACEHOLDER);
        let other = nets.driver_add(net, OTHER, PLACEHOLDER);
        nets.push_pull(osc, "OUT");
        nets.drive(other, against, NS(3));
        nets.settle();
        assert_eq!(nets.short_take(), None);
        nets.drive(osc, Drive::Clock(square(0)), NS(6));
        nets.settle();
        assert_eq!(nets.short_take(), Some((net, NS(6))), "{against:?}");
        assert_eq!(nets.contention_take().map(|found| found.by), Some("OUT"));
        assert_eq!(nets.forcing(net), [OSC, OTHER]);
    }
}

/// The two halves of one clock's outputs in parallel are never opposed.
#[test]
fn one_clock_from_two_drivers_is_no_short() {
    let (mut nets, _, net) = bench();
    for _ in 0..2 {
        let osc = nets.driver_add(net, OSC, PLACEHOLDER);
        nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    }
    nets.settle();
    assert_eq!(nets.short_take(), None);
    assert_eq!(nets.level(net), High);
}

/// Against 2 kΩ to GND from 5 V, a clock's driver carries 2.5 mA while it
/// drives high, and nothing while it drives low.
#[test]
fn an_overcurrent_in_one_half_of_a_clock_is_found() {
    for (max_current, over) in [(2e-3, true), (3e-3, false)] {
        let (mut nets, rails, net) = bench();
        let ohms = Electrical {
            low: 1e-3,
            high: 1e-3,
            max_sink: max_current,
            max_source: max_current,
            ..PLACEHOLDER
        };
        let osc = nets.driver_add(net, OSC, ohms);
        resistor(&mut nets, [net, rails.gnd], 2_000);
        nets.drive(osc, Drive::Clock(square(0)), NS(5));
        nets.settle();
        let found = nets.overcurrent_take();
        assert_eq!(found.is_some(), over);
        assert!(found.is_none_or(|found| (found.amps - 2.5e-3).abs() < 1e-8));
    }
}

/// Two clocks meet through resistors, which is no short, but not modelled.
#[test]
fn a_net_that_two_clocks_decide_is_unknown_and_names_both() {
    let (mut nets, rails, net) = bench();
    let [other, middle] = ["OTHER", "MIDDLE"].map(|name| nets.add(name));
    resistor(&mut nets, [net, middle], 1_000);
    resistor(&mut nets, [other, middle], 1_000);
    let first = nets.driver_add(net, OSC, PLACEHOLDER);
    let second = nets.driver_add(other, OTHER, PLACEHOLDER);
    nets.drive(first, Drive::Clock(square(0)), Time::ZERO);
    assert_eq!(nets.unsolved(middle), []);
    nets.drive(second, Drive::Clock(square(1)), NS(1));
    nets.settle();
    assert_eq!(nets.short_take(), None);
    assert_eq!((nets.level(middle), nets.unsolved(middle)), (Unknown, vec![OSC, OTHER]));
    assert_eq!(nets.voltage(middle, rails.gnd), None);

    nets.drive(first, Drive::High, NS(2));
    assert_eq!(nets.unsolved(middle), []);
    let wave = Wave::Clock { clock: square(1), high: High, low: Unknown };
    assert_eq!(nets.wave(middle), wave);
}

#[test]
fn a_comparator_between_two_clocks_reads_as_unknown() {
    let (mut nets, _, net) = bench();
    let other = nets.add("OTHER");
    for (net, component, from) in [(net, OSC, 0), (other, OTHER, 1)] {
        let driver = nets.driver_add(net, component, PLACEHOLDER);
        nets.drive(driver, Drive::Clock(square(from)), NS(1));
    }
    let crossing = nets.crossing_add(net, other, 1.0, NS(1));
    assert_eq!(nets.reading(crossing), Unknown);
}

#[test]
fn a_supply_that_a_clock_drives_is_unknown_and_names_it() {
    let (mut nets, rails, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    assert_eq!(nets.level(net), High);
    nets.advance(NS(8));
    let changes = nets.changes(net);
    let out = nets.add("OUT");
    nets.driver_add_on(out, OTHER, Rails { vcc: net, gnd: rails.gnd }, PLACEHOLDER);
    assert!(nets.changes(net) >= changes, "a change count never goes back");
    assert_eq!((nets.wave(net), nets.unsolved(net)), (Wave::Steady(Unknown), vec![OSC]));
    nets.drive(osc, Drive::High, NS(10));
    assert_eq!((nets.level(net), nets.unsolved(net)), (High, vec![]));
}

#[test]
fn a_clock_on_its_own_driver_s_rail_is_a_short() {
    let (mut nets, rails, _) = bench();
    let osc = nets.driver_add(rails.vcc, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    assert_eq!(nets.level(rails.vcc), Conflict);
}

#[test]
fn each_edge_is_a_change_but_not_one_of_the_wave() {
    let (mut nets, _, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    let (changes, waves) = (nets.changes(net), nets.wave_changes(net));
    nets.advance(NS(12));
    assert_eq!((nets.changes(net), nets.wave_changes(net)), (changes + 2, waves));
    nets.drive(osc, Drive::Clock(square(0).divided_by(2)), NS(12));
    assert_eq!((nets.changes(net), nets.wave_changes(net)), (changes + 3, waves + 1));
    nets.advance(NS(20));
    assert_eq!(nets.changes(net), changes + 4, "divided, it rises at 20 ns");
}

/// A chip goes through the nets that it watches only when this count has moved.
#[test]
fn the_count_for_all_nets_moves_with_any_wave_but_not_with_an_edge() {
    let (mut nets, rails, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    let other = nets.add("OTHER");
    let level = nets.driver_add(other, OTHER, PLACEHOLDER);
    let mut last = nets.wave_changes_total();
    let mut moved = |nets: &Nets| {
        let total = nets.wave_changes_total();
        std::mem::replace(&mut last, total) != total
    };
    nets.drive(level, Drive::High, NS(1));
    assert!(moved(&nets), "a level changed");
    nets.drive(level, Drive::High, NS(2));
    assert!(!moved(&nets), "it stayed");
    nets.drive(osc, Drive::Clock(square(0)), NS(2));
    assert!(moved(&nets), "a clock started");
    nets.advance(NS(12));
    assert!(!moved(&nets), "it goes on");
    nets.crossing_add(other, net, 2.5, NS(12));
    assert!(
        moved(&nets) && nets.changes_and_ticks(other).1,
        "an input on the other net reads the clock"
    );
    nets.drive(osc, Drive::Low, NS(13));
    assert!(moved(&nets) && !nets.changes_and_ticks(other).1, "the clock stopped");
    nets.drive(osc, Drive::Clock(square(0)), NS(14));
    assert!(moved(&nets) && nets.changes_and_ticks(net).1, "the clock started again");
    nets.source_add(net, rails.gnd, 5.0);
    assert!(moved(&nets) && !nets.changes_and_ticks(net).1, "the net was a supply all along");
}

/// A source added to a net behind a resistor changes nothing about the clock
/// before it.
#[test]
fn a_net_that_becomes_a_supply_changes_nothing_on_a_clocked_net_behind_a_resistor() {
    let (mut nets, rails, net) = bench();
    let far = nets.add("FAR");
    resistor(&mut nets, [net, far], 1_000);
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    nets.advance(NS(12));
    let (changes, wave) = (nets.changes(net), nets.wave(net));
    nets.source_add(far, rails.gnd, 2.0);
    assert_eq!((nets.changes(net), nets.wave(net)), (changes, wave));
}

/// A comparator that starts to read a clock that runs already has edges for
/// whoever watches its net.
#[test]
fn a_watched_net_is_told_when_its_comparator_is_aimed_at_a_clock() {
    let (mut nets, rails, net) = bench();
    let still = nets.add("STILL");
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    let crossing = nets.crossing_add_movable(still, rails.gnd, 2.5, Time::ZERO);
    nets.watch(still);
    nets.watch(net);
    assert_eq!((nets.next_edge(still), nets.change_take()), (None, None));
    nets.crossing_aim(crossing, still, net, 0.0, NS(1));
    nets.crossing_add(rails.vcc, net, 1.0, NS(1));
    nets.crossing_aim(crossing, net, rails.gnd, 2.5, NS(2));
    assert_eq!(nets.change_take(), Some(net));
    assert_eq!((nets.next_edge(net), nets.next_edge(rails.vcc)), (Some(NS(5)), Some(NS(5))));
    nets.crossing_aim(crossing, still, rails.gnd, 2.5, NS(3));
    assert_eq!(nets.next_edge(still), None);
    assert_eq!(nets.next_edge(net), Some(NS(5)));
}

/// The clock is the same on both nets, so what the comparator reads goes on.
/// Its edges on a net are those since it was aimed at it.
#[test]
fn a_comparator_aimed_from_a_clock_at_the_same_one_leaves_its_edges_behind() {
    let (mut nets, rails, first) = bench();
    let second = nets.add("SECOND");
    for net in [first, second] {
        let osc = nets.driver_add(net, OSC, PLACEHOLDER);
        nets.drive(osc, Drive::Clock(square(0)), Time::ZERO);
    }
    let crossing = nets.crossing_add_movable(first, rails.gnd, 2.5, Time::ZERO);
    nets.advance(NS(12));
    let changes = |nets: &Nets| [first, second].map(|net| nets.changes(net));
    let [on_first, on_second] = changes(&nets);

    nets.crossing_aim(crossing, second, rails.gnd, 2.5, NS(12));
    assert_eq!(changes(&nets), [on_first + 1, on_second + 1], "it stops and starts to read");
    nets.advance(NS(17));
    assert_eq!(changes(&nets), [on_first + 2, on_second + 3], "both see the edge at 15 ns");

    nets.crossing_aim(crossing, first, rails.gnd, 2.5, NS(17));
    assert_eq!(changes(&nets), [on_first + 3, on_second + 4]);
    nets.drive(DriverId(0), Drive::Low, NS(22));
    assert_eq!(nets.changes(first), on_first + 7, "the edge at 20 ns and the stop, twice each");
}

#[test]
fn a_clock_is_low_until_its_first_rising_edge() {
    let (mut nets, _, net) = bench();
    let osc = nets.driver_add(net, OSC, PLACEHOLDER);
    nets.drive(osc, Drive::High, NS(1));
    nets.drive(osc, Drive::Clock(square(25)), NS(4));
    nets.advance(NS(20));
    assert_eq!((nets.level(net), nets.next_edge(net)), (Low, Some(NS(25))));
    nets.advance(NS(30));
    let changes: Vec<_> = nets.changes_in(net, NS(2)..=NS(30)).map(|c| (c.time, c.to)).collect();
    assert_eq!(changes, [(NS(4), Low), (NS(25), High), (NS(30), Low)]);
    assert_eq!(nets.stretch_at(net, NS(24)), (NS(4), Low));
}

/// A deterministic source of choices.
struct Choices(u64);

impl Choices {
    /// A number below `below`.
    fn next(&mut self, below: u64) -> u64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963);
        (self.0 >> 33) % below
    }
}

/// The same board twice: `lazy` has clocks, and `edges` has each of their edges
/// driven.
struct Twins {
    lazy: Nets,
    edges: Nets,
    nets: Vec<NetId>,
    drivers: Vec<DriverId>,
    inputs: Vec<InputId>,
    /// Of `edges`: which drivers a clock drives.
    clocked: Vec<Option<Square>>,
    now: Time,
}

impl Twins {
    fn new(choices: &mut Choices) -> Twins {
        let build = |choices: &mut Choices| {
            let (mut nets, rails, first) = bench();
            let low = Rails { vcc: nets.add("3V3"), gnd: rails.gnd };
            nets.source_add(low.vcc, low.gnd, 3.3);
            let mut leaves = vec![first];
            leaves.extend((1..5).map(|index| nets.add(format!("N{index}"))));
            for _ in 0..choices.next(5) {
                let all = [&leaves[..], &[rails.vcc, rails.gnd, low.vcc]].concat();
                let [a, b] = [(); 2].map(|()| all[choices.next(all.len() as u64) as usize]);
                resistor(&mut nets, [a, b], 100 * (1 + choices.next(100)));
            }
            let (mut drivers, mut inputs) = (Vec::new(), Vec::new());
            for &net in &leaves {
                for _ in 0..2 {
                    let rails = [rails, low][choices.next(2) as usize];
                    let electrical = Electrical { max_sink: 5e-3, max_source: 5e-3, ..PLACEHOLDER };
                    drivers.push(nets.driver_add_on(net, BENCH, rails, electrical));
                }
                inputs.push(nets.input_add(net, rails, thresholds(), Time::ZERO));
                let against = leaves[choices.next(5) as usize];
                inputs.push(nets.crossing_add(net, against, 1.0, Time::ZERO));
            }
            (nets, leaves, drivers, inputs)
        };
        let seed = choices.0;
        let (lazy, nets, drivers, inputs) = build(choices);
        let (edges, ..) = build(&mut Choices(seed));
        let clocked = vec![None; drivers.len()];
        Twins { lazy, edges, nets, drivers, inputs, clocked, now: Time::ZERO }
    }

    /// Go on to `time`, with every edge on the way.
    fn advance(&mut self, time: Time) {
        while let Some(edge) =
            self.clocked.iter().flatten().filter_map(|clock| clock.edge_after(self.now)).min()
            && edge <= time
        {
            self.now = edge;
            let clocked = self.drivers.iter().zip(&self.clocked);
            let drives = clocked.filter_map(|(&driver, clock)| {
                let half = (*clock)?.half_at(edge);
                Some((driver, Drive::Clock((*clock)?).in_half(half), edge))
            });
            self.edges.drive_together(drives);
        }
        self.now = time;
        self.lazy.advance(time);
        self.edges.advance(time);
    }

    fn drive(&mut self, index: usize, drive: Drive) {
        self.lazy.drive(self.drivers[index], drive, self.now);
        self.clocked[index] = match drive {
            Drive::Clock(clock) => Some(clock),
            _ => None,
        };
        let now = self.clocked[index].map_or(drive, |clock| drive.in_half(clock.half_at(self.now)));
        self.edges.drive(self.drivers[index], now, self.now);
    }

    /// Put another driver or resistor on the board.
    fn add(&mut self, choices: &mut Choices) {
        let [a, b] = [(); 2].map(|()| self.nets[choices.next(5) as usize]);
        if choices.next(2) == 0 {
            for nets in [&mut self.lazy, &mut self.edges] {
                resistor_at(nets, [a, b], 1_000, self.now);
            }
        } else {
            let driver = self.lazy.driver_add(a, BENCH, PLACEHOLDER);
            assert_eq!(self.edges.driver_add(a, BENCH, PLACEHOLDER), driver);
            self.drivers.push(driver);
            self.clocked.push(None);
        }
    }

    fn compare(&self, what: &str) {
        for &net in &self.nets {
            assert_eq!(self.lazy.level(net), self.edges.level(net), "{what}: {net:?}");
            for &against in &self.nets {
                let volts = |nets: &Nets| nets.voltage(net, against);
                assert_eq!(volts(&self.lazy), volts(&self.edges), "{what}: {net:?} {against:?}");
            }
        }
        for &input in &self.inputs {
            let reading = |nets: &Nets| nets.reading(input);
            assert_eq!(reading(&self.lazy), reading(&self.edges), "{what}: {input:?}");
        }
    }

    /// Everything that is kept, read forwards, backwards and at each time.
    fn compare_past(&self, what: &str) {
        let span = NS(20)..=self.now;
        for &net in &self.nets {
            let of = |nets: &Nets| nets.changes_in(net, span.clone()).collect::<Vec<_>>();
            assert_eq!(of(&self.lazy), of(&self.edges), "{what}: {net:?}");
            let back = |nets: &Nets| nets.changes_in(net, span.clone()).rev().collect::<Vec<_>>();
            assert_eq!(back(&self.lazy), back(&self.edges), "{what}: {net:?}");
        }
        for &input in &self.inputs {
            let of = |nets: &Nets| nets.reading_changes_in(input, span.clone()).collect::<Vec<_>>();
            assert_eq!(of(&self.lazy), of(&self.edges), "{what}: {input:?}");
            let stretches =
                |nets: &Nets| nets.reading_stretches(input, self.now).collect::<Vec<_>>();
            assert_eq!(stretches(&self.lazy), stretches(&self.edges), "{what}: {input:?}");
            for ns in (0..self.now.as_ps() / 1_000).step_by(3) {
                let at = |nets: &Nets| {
                    let [time, later] = [NS(ns), NS(ns) + Time::from_ps(500)];
                    (nets.reading_at(input, time), nets.reading_before(input, later))
                };
                assert_eq!(at(&self.lazy), at(&self.edges), "{what}: {input:?} at {ns} ns");
            }
        }
    }
}

/// One clock at a time, whose drivers come and go among others on nets that
/// resistors connect at random.
#[test]
fn a_clock_does_what_its_edges_would_on_any_board() {
    for board in 0..150 {
        let mut choices = Choices(board);
        let mut twins = Twins::new(&mut choices);
        let mut clock = square(0).divided_by(1 + choices.next(3) as u32);
        for step in 0..60 {
            let what = format!("board {board}, step {step}");
            twins.advance(twins.now + NS(choices.next(13)));
            twins.compare(&what);
            if twins.clocked.iter().all(Option::is_none) {
                clock = Square::new(Frequency::from_mhz(30 + choices.next(70)), twins.now);
            }
            if choices.next(15) == 0 {
                twins.add(&mut choices);
                twins.compare(&what);
            }
            let drive = match choices.next(9) {
                0 => Drive::Low,
                1 => Drive::High,
                2 => Drive::PullUp,
                3 => Drive::PullDown,
                4 => Drive::Unknown,
                5 | 6 => Drive::HighZ,
                _ => Drive::Clock(clock),
            };
            twins.drive(choices.next(twins.drivers.len() as u64) as usize, drive);
            twins.compare(&what);
        }
        twins.compare_past(&format!("board {board}"));
    }
}
