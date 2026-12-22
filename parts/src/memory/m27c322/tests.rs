//! Tests cite ST's M27C322 datasheet, revision 3.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_logic::testing::contenders;

use super::{Pins, Timing, WORDS, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// What the chip holds on the bench: a word that differs from its neighbours'.
fn word_at(address: usize) -> u16 {
    (address as u16 ^ (address >> 16) as u16).wrapping_mul(0x9e37) ^ 0x5a5a
}

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Address(usize),
    E,
    G,
}

/// An event of a bench: at a time, a pin driven to a level.
type Event = (Time, Pin, Drive);

/// An M27C322 with `timing`, holding [`word_at`] each address, its inputs
/// driven from a bench: A0 to A20 low and E and GVPP high from the start. Then
/// `events`, until 1 us.
fn run(timing: Timing, events: Vec<Event>) -> (Sim, Pins) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("Q{bit}"))),
        e: sim.add_net("E"),
        g: sim.add_net("GVPP"),
    };
    let u1 = sim.add_component("U1", Some("M27C322"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing, (0..WORDS).map(word_at).collect());
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let address = pins.address.map(|net| driver(net, Drive::Low));
    let e = driver(pins.e, Drive::High);
    let g = driver(pins.g, Drive::High);
    sim.build(bench).spawn(move |cx| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            let driver = match pin {
                Pin::Address(bit) => address[bit],
                Pin::E => e,
                Pin::G => g,
            };
            cx.drive(driver, drive);
        }
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    (sim, pins)
}

/// Drive A0 to A20 to `address` at `at`.
fn address(at: Time, address: usize) -> Vec<Event> {
    (0..21)
        .map(|bit| {
            (at, Pin::Address(bit), if address >> bit & 1 != 0 { Drive::High } else { Drive::Low })
        })
        .collect()
}

/// What Q0 to Q15 show at `at`, if every one is a plain 0 or 1.
fn shown(sim: &Sim, pins: Pins, at: Time) -> Option<u16> {
    pins.data.iter().enumerate().try_fold(0, |word, (bit, &net)| {
        Some(word | u16::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// What every one of Q0 to Q15 is at at `at`, if they all agree.
fn all(sim: &Sim, pins: Pins, at: Time) -> Option<Level> {
    let levels = pins.data.map(|net| sim.nets().level_at(net, at));
    levels.iter().all(|&level| level == levels[0]).then_some(levels[0])
}

const SPEEDS: [(Timing, [u64; 4]); 2] =
    [(Timing::M27C322_80, [80, 80, 40, 40]), (Timing::M27C322_100, [100, 100, 50, 40])];

/// While E and GVPP are low, a new address shows its word after tAVQV. The old
/// word holds for tAXQX, and the outputs are at levels nobody knows in between.
///
/// Table 2: read with E and GVPP at VIL. Table 9: tAVQV at most 80 ns for the
/// -80 and 100 ns for the -100, tAXQX at least 5 ns.
#[test]
fn a_new_address_shows_its_word_after_tavqv() {
    for (timing, [avqv, ..]) in SPEEDS {
        let mut events = vec![(ns(0), Pin::E, Drive::Low), (ns(0), Pin::G, Drive::Low)];
        events.extend(address(ns(200), 0x1a_1234));
        let (sim, pins) = run(timing, events);
        assert_eq!(shown(&sim, pins, ns(199)), Some(word_at(0)));
        assert_eq!(shown(&sim, pins, ns(204)), Some(word_at(0)));
        assert_eq!(all(&sim, pins, ns(205)), Some(Level::Unknown));
        assert_eq!(all(&sim, pins, ns(200 + avqv - 1)), Some(Level::Unknown));
        assert_eq!(shown(&sim, pins, ns(200 + avqv)), Some(word_at(0x1a_1234)));
    }
}

/// The word shows once tAVQV, tELQV and tGLQV have all passed, and the outputs
/// leave high impedance as soon as E and GVPP are both low.
///
/// Table 9: tELQV at most 80 ns and 100 ns, tGLQV 40 ns and 50 ns. Figure 6
/// draws the outputs leaving Hi-Z before they are valid.
#[test]
fn the_word_shows_after_the_slowest_of_tavqv_telqv_and_tglqv() {
    for (timing, [avqv, elqv, glqv, _]) in SPEEDS {
        for g_at in [100, 160] {
            let mut events = address(ns(0), 0x10_00ff);
            events.extend([(ns(100), Pin::E, Drive::Low), (ns(g_at), Pin::G, Drive::Low)]);
            let (sim, pins) = run(timing, events);
            let valid = avqv.max(100 + elqv).max(g_at + glqv);
            assert_eq!(all(&sim, pins, ns(g_at) - ns(1)), Some(Level::Floating));
            assert_eq!(all(&sim, pins, ns(g_at)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(valid - 1)), Some(Level::Unknown));
            assert_eq!(shown(&sim, pins, ns(valid)), Some(word_at(0x10_00ff)));
        }
    }
}

/// When E or GVPP rises, the outputs are at once at levels nobody knows, until
/// tEHQZ or tGHQZ has passed, and then float.
///
/// Table 9: tEHQZ and tGHQZ at least 0 ns and at most 40 ns. tAXQX, the only
/// hold time, is from the address.
#[test]
fn e_or_gvpp_high_floats_the_outputs_after_tehqz_or_tghqz() {
    for (timing, [.., hqz]) in SPEEDS {
        for pin in [Pin::E, Pin::G] {
            let events = vec![
                (ns(0), Pin::E, Drive::Low),
                (ns(0), Pin::G, Drive::Low),
                (ns(300), pin, Drive::High),
            ];
            let (sim, pins) = run(timing, events);
            assert_eq!(shown(&sim, pins, ns(299)), Some(word_at(0)));
            assert_eq!(all(&sim, pins, ns(300)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(300 + hqz - 1)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(300 + hqz)), Some(Level::Floating));
        }
    }
}

/// The outputs are at high impedance while GVPP is high, and while E is high,
/// whatever GVPP is.
///
/// Table 2: output disable with GVPP at VIH, standby with E at VIH and GVPP X.
/// Section 2.2: in standby the outputs are Hi-Z "independent of the GVPP
/// input".
#[test]
fn the_outputs_follow_the_operating_modes() {
    for (e, g) in [(Drive::Low, Drive::High), (Drive::High, Drive::Low), (Drive::High, Drive::High)]
    {
        let events = vec![(ns(0), Pin::E, e), (ns(0), Pin::G, g)];
        let (sim, pins) = run(Timing::M27C322_80, events);
        assert_eq!(all(&sim, pins, Time::from_us(1)), Some(Level::Floating));
    }
}

/// While E or GVPP is not a plain 0 or 1, and the other does not turn the
/// outputs off, the outputs are at levels nobody knows. So is the word while an
/// address input is.
///
/// Table 2 gives modes for E and GVPP at VIL, VIH and VPP only.
#[test]
fn unclear_inputs_give_levels_nobody_knows() {
    let cases = [
        (Drive::Low, Drive::HighZ, Level::Unknown),
        (Drive::Unknown, Drive::Low, Level::Unknown),
        (Drive::HighZ, Drive::High, Level::Floating),
    ];
    for (e, g, level) in cases {
        let events = vec![(ns(0), Pin::E, e), (ns(0), Pin::G, g)];
        let (sim, pins) = run(Timing::M27C322_80, events);
        assert_eq!(all(&sim, pins, Time::from_us(1)), Some(level));
    }
    let events = vec![
        (ns(0), Pin::E, Drive::Low),
        (ns(0), Pin::G, Drive::Low),
        (ns(100), Pin::Address(20), Drive::HighZ),
    ];
    let (sim, pins) = run(Timing::M27C322_80, events);
    assert_eq!(all(&sim, pins, Time::from_us(1)), Some(Level::Unknown));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Table 7: each output has a VOH while sourcing current and a VOL while
/// sinking it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 23], data: [NetId; 16]| {
        let address = std::array::from_fn(|bit| inputs[bit]);
        let pins = Pins { address, data, e: inputs[21], g: inputs[22] };
        add(sim, pins, Timing::M27C322_80, vec![0; WORDS]);
    };
    let expected: Vec<String> = (0..16).map(|bit| format!("Q{bit}")).collect();
    assert_eq!(contenders(chip, [Drive::Low; 23]).to_vec(), expected);
}

/// The contents given must be the chip's 2,097,152 words.
///
/// Section 1: the M27C322 "is organised as 2 MWords of 16 bit".
#[test]
#[should_panic(expected = "an M27C322 holds 2097152 words")]
fn the_contents_must_be_2097152_words() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("Q{bit}"))),
        e: sim.add_net("E"),
        g: sim.add_net("GVPP"),
    };
    let u1 = sim.add_component("U1", Some("M27C322"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::M27C322_80, vec![0; 65536]);
}

/// The 42-pin DIP puts A18 on pin 1, A17 on 2, A7 to A0 on 3 to 10, E on 11,
/// GVPP on 13, Q0 to Q3 on 14 to 20 and Q4 to Q7 on 23 to 29 with Q8 to Q15
/// between them, A20 on 32, A16 to A8 on 33 to 41 and A19 on 42, with GND on 12
/// and 31 and VCC on 22.
///
/// Figure 2, DIP connections.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{M27C322_80, pinout};

    let package = M27C322_80.package();
    let wiring = M27C322_80.wiring(package_nets(package.pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(
        pins.address.map(pin_number),
        [10, 9, 8, 7, 6, 5, 4, 3, 41, 40, 39, 38, 37, 36, 35, 34, 33, 2, 1, 42, 32]
    );
    assert_eq!(
        pins.data.map(pin_number),
        [14, 16, 18, 20, 23, 25, 27, 29, 15, 17, 19, 21, 24, 26, 28, 30]
    );
    assert_eq!([pins.e, pins.g].map(pin_number), [11, 13]);
    assert_eq!(package.gnd_pins().collect::<Vec<_>>(), [12, 31]);
    check_pinout(package, pins.address.into_iter().chain(pins.data).chain([pins.e, pins.g]));
}

/// Table 9: each time, of both speeds.
#[test]
fn each_time_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::{M27C322_80, M27C322_100};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    for (part, timing) in [(&M27C322_80, Timing::M27C322_80), (&M27C322_100, Timing::M27C322_100)] {
        let parameters = Parameters::new(part.columns[0].parameters).params(Param::Maximum);
        assert_eq!(Timing::of(&parameters, &sim), timing);
    }
}

/// The contents have the low byte of each word first. They stay without power,
/// and when it returns the outputs show them as after a change of the address.
///
/// Table 9: tAVQV and tELQV, 80 ns at most.
#[test]
fn the_memory_keeps_its_words_without_power() {
    use super::{ADDRESS, DATA, M27C322_80};
    use crate::description::testing::Bench;

    let mut contents = vec![0; 2 * WORDS];
    contents[..2].copy_from_slice(&[0x34, 0x12]);
    let mut bench = Bench::new(&M27C322_80, Some(&contents));
    bench.set(&ADDRESS, false);
    bench.set(&["E", "GVPP"], false);
    bench.run(ns(100));
    assert_eq!(bench.shown(&DATA), Some(0x1234));
    bench.power(false);
    bench.run(ns(100));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Floating; 16]);
    bench.power(true);
    bench.run(ns(79));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Unknown; 16]);
    bench.run(ns(1));
    assert_eq!(bench.shown(&DATA), Some(0x1234));
}

/// Section 2.5: "When delivered (and after each erasure for UV EPROM), all bits
/// of the M27C322 are in the '1' state."
#[test]
fn a_new_memory_reads_as_all_ones() {
    use super::{ADDRESS, DATA, M27C322_80};
    use crate::description::testing::Bench;

    let mut bench = Bench::new(&M27C322_80, None);
    bench.set(&ADDRESS, true);
    bench.set(&["E", "GVPP"], false);
    bench.run(ns(100));
    assert_eq!(bench.shown(&DATA), Some(0xffff));
}
