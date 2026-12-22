//! Tests cite Atmel's AT27C1024 datasheet, 0019N.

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
    (address as u16).wrapping_mul(0x9e37) ^ 0x5a5a
}

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Address(usize),
    Ce,
    Oe,
}

/// An event of a bench: at a time, a pin driven to a level.
type Event = (Time, Pin, Drive);

/// An AT27C1024 with `timing`, holding [`word_at`] each address, its inputs
/// driven from a bench: A0 to A15 low and CE and OE high from the start. Then
/// `events`, until 1 us.
fn run(timing: Timing, events: Vec<Event>) -> (Sim, Pins) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
    };
    let u1 = sim.add_component("U1", Some("AT27C1024"));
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
    let ce = driver(pins.ce, Drive::High);
    let oe = driver(pins.oe, Drive::High);
    sim.build(bench).spawn(move |cx| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            let driver = match pin {
                Pin::Address(bit) => address[bit],
                Pin::Ce => ce,
                Pin::Oe => oe,
            };
            cx.drive(driver, drive);
        }
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    (sim, pins)
}

/// Drive A0 to A15 to `address` at `at`.
fn address(at: Time, address: usize) -> Vec<Event> {
    (0..16)
        .map(|bit| {
            (at, Pin::Address(bit), if address >> bit & 1 != 0 { Drive::High } else { Drive::Low })
        })
        .collect()
}

/// What O0 to O15 show at `at`, if every one is a plain 0 or 1.
fn shown(sim: &Sim, pins: Pins, at: Time) -> Option<u16> {
    pins.data.iter().enumerate().try_fold(0, |word, (bit, &net)| {
        Some(word | u16::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// What every one of O0 to O15 is at at `at`, if they all agree.
fn all(sim: &Sim, pins: Pins, at: Time) -> Option<Level> {
    let levels = pins.data.map(|net| sim.nets().level_at(net, at));
    levels.iter().all(|&level| level == levels[0]).then_some(levels[0])
}

const SPEEDS: [(Timing, [u64; 4]); 2] =
    [(Timing::AT27C1024_45, [45, 45, 20, 20]), (Timing::AT27C1024_70, [70, 70, 25, 25])];

/// While CE and OE are low, a new address shows its word after tACC. The old
/// word holds for tOH, and the outputs are at levels nobody knows in between.
///
/// Table 5-1: read with CE and OE at VIL. Table 5-4: tACC at most 45 ns for the
/// -45 and 70 ns for the -70, tOH at least 7 ns.
#[test]
fn a_new_address_shows_its_word_after_tacc() {
    for (timing, [acc, ..]) in SPEEDS {
        let mut events = vec![(ns(0), Pin::Ce, Drive::Low), (ns(0), Pin::Oe, Drive::Low)];
        events.extend(address(ns(200), 0x1234));
        let (sim, pins) = run(timing, events);
        assert_eq!(shown(&sim, pins, ns(199)), Some(word_at(0)));
        assert_eq!(shown(&sim, pins, ns(206)), Some(word_at(0)));
        assert_eq!(all(&sim, pins, ns(207)), Some(Level::Unknown));
        assert_eq!(all(&sim, pins, ns(200 + acc - 1)), Some(Level::Unknown));
        assert_eq!(shown(&sim, pins, ns(200 + acc)), Some(word_at(0x1234)));
    }
}

/// The word shows once tACC, tCE and tOE have all passed, and the outputs leave
/// high impedance as soon as CE and OE are both low.
///
/// Table 5-4: tCE at most 45 ns and 70 ns, tOE 20 ns and 25 ns. Figure 5-1: the
/// outputs leave high impedance before they are valid. Notes 2 and 3: OE may be
/// delayed up to tCE − tOE after CE falls, or tACC − tOE after the address,
/// "without impact".
#[test]
fn the_word_shows_after_the_slowest_of_tacc_tce_and_toe() {
    for (timing, [acc, ce, oe, _]) in SPEEDS {
        for oe_at in [100, 160] {
            let mut events = address(ns(0), 0x00ff);
            events.extend([(ns(100), Pin::Ce, Drive::Low), (ns(oe_at), Pin::Oe, Drive::Low)]);
            let (sim, pins) = run(timing, events);
            let valid = acc.max(100 + ce).max(oe_at + oe);
            assert_eq!(all(&sim, pins, ns(oe_at) - ns(1)), Some(Level::Floating));
            assert_eq!(all(&sim, pins, ns(oe_at)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(valid - 1)), Some(Level::Unknown));
            assert_eq!(shown(&sim, pins, ns(valid)), Some(word_at(0x00ff)));
        }
    }
}

/// When CE or OE rises, the outputs hold the word for tOH, are at levels nobody
/// knows until tDF has passed, and then float.
///
/// Table 5-4: tDF, OE or CE high to output float, at most 20 ns and 25 ns. tOH,
/// output hold from address, CE or OE, at least 7 ns. Figure 5-1, note 5:
/// "Output float is defined as the point when data is no longer driven."
#[test]
fn ce_or_oe_high_floats_the_outputs_after_tdf() {
    for (timing, [.., df]) in SPEEDS {
        for pin in [Pin::Ce, Pin::Oe] {
            let events = vec![
                (ns(0), Pin::Ce, Drive::Low),
                (ns(0), Pin::Oe, Drive::Low),
                (ns(300), pin, Drive::High),
            ];
            let (sim, pins) = run(timing, events);
            assert_eq!(shown(&sim, pins, ns(306)), Some(word_at(0)));
            assert_eq!(all(&sim, pins, ns(307)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(300 + df - 1)), Some(Level::Unknown));
            assert_eq!(all(&sim, pins, ns(300 + df)), Some(Level::Floating));
        }
    }
}

/// The outputs are at high impedance while OE is high, and while CE is high,
/// whatever OE is.
///
/// Table 5-1: output disable with OE at VIH, standby with CE at VIH.
#[test]
fn the_outputs_follow_the_operating_modes() {
    for (ce, oe) in
        [(Drive::Low, Drive::High), (Drive::High, Drive::Low), (Drive::High, Drive::High)]
    {
        let events = vec![(ns(0), Pin::Ce, ce), (ns(0), Pin::Oe, oe)];
        let (sim, pins) = run(Timing::AT27C1024_45, events);
        assert_eq!(all(&sim, pins, Time::from_us(1)), Some(Level::Floating));
    }
}

/// While CE or OE is not a plain 0 or 1, and the other does not turn the
/// outputs off, the outputs are at levels nobody knows. So is the word while an
/// address input is.
///
/// Table 5-1 gives modes for CE and OE at VIL or VIH only.
#[test]
fn unclear_inputs_give_levels_nobody_knows() {
    let cases = [
        (Drive::Low, Drive::HighZ, Level::Unknown),
        (Drive::Unknown, Drive::Low, Level::Unknown),
        (Drive::HighZ, Drive::High, Level::Floating),
    ];
    for (ce, oe, level) in cases {
        let events = vec![(ns(0), Pin::Ce, ce), (ns(0), Pin::Oe, oe)];
        let (sim, pins) = run(Timing::AT27C1024_45, events);
        assert_eq!(all(&sim, pins, Time::from_us(1)), Some(level));
    }
    let events = vec![
        (ns(0), Pin::Ce, Drive::Low),
        (ns(0), Pin::Oe, Drive::Low),
        (ns(100), Pin::Address(4), Drive::HighZ),
    ];
    let (sim, pins) = run(Timing::AT27C1024_45, events);
    assert_eq!(all(&sim, pins, Time::from_us(1)), Some(Level::Unknown));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Table 5-3: each output has a VOH while sourcing current and a VOL while
/// sinking it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 18], data: [NetId; 16]| {
        let address = std::array::from_fn(|bit| inputs[bit]);
        let pins = Pins { address, data, ce: inputs[16], oe: inputs[17] };
        add(sim, pins, Timing::AT27C1024_45, vec![0; WORDS]);
    };
    let expected: Vec<String> = (0..16).map(|bit| format!("O{bit}")).collect();
    assert_eq!(contenders(chip, [Drive::Low; 18]).to_vec(), expected);
}

/// The contents given must be the chip's 65,536 words.
///
/// Section 1: the AT27C1024 is "organized as 64K by 16 bits".
#[test]
#[should_panic(expected = "an AT27C1024 holds 65536 words")]
fn the_contents_must_be_65536_words() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let pins = Pins {
        address: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        data: std::array::from_fn(|bit| sim.add_net(format!("O{bit}"))),
        ce: sim.add_net("CE"),
        oe: sim.add_net("OE"),
    };
    let u1 = sim.add_component("U1", Some("AT27C1024"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::AT27C1024_45, vec![0; 32768]);
}

/// The 40-lead PDIP puts VPP on pin 1, CE on 2, O15 to O8 on 3 to 10, O7 to O0
/// on 12 to 19, OE on 20, A0 to A8 on 21 to 29, A9 to A15 on 31 to 37, NC on 38
/// and PGM on 39, with GND on 11 and 30 and VCC on 40.
///
/// Section 2, the 40-lead PDIP, top view, and its note: "Both GND pins must be
/// connected."
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{AT27C1024_45, pinout};

    let package = AT27C1024_45.package();
    let pin = package_nets(package.pins);
    let wiring = AT27C1024_45.wiring(&pin);
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(
        pins.address.map(pin_number),
        [21, 22, 23, 24, 25, 26, 27, 28, 29, 31, 32, 33, 34, 35, 36, 37]
    );
    assert_eq!(
        pins.data.map(pin_number),
        [19, 18, 17, 16, 15, 14, 13, 12, 10, 9, 8, 7, 6, 5, 4, 3]
    );
    assert_eq!([pins.ce, pins.oe].map(pin_number), [2, 20]);
    assert_eq!(package.gnd_pins().collect::<Vec<_>>(), [11, 30]);
    // VPP, NC and PGM, which the model does not use.
    let named = [1, 38, 39].map(|pin| AT27C1024_45.pins[pin - 1]);
    assert_eq!(named, ["VPP", "NC", "PGM"]);
    let unused = [1, 38, 39].map(&pin);
    check_pinout(
        package,
        pins.address.into_iter().chain(pins.data).chain([pins.ce, pins.oe]).chain(unused),
    );
}

/// Table 5-4: each time, of both speeds.
#[test]
fn each_time_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::{AT27C1024_45, AT27C1024_70};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    for (part, timing) in
        [(&AT27C1024_45, Timing::AT27C1024_45), (&AT27C1024_70, Timing::AT27C1024_70)]
    {
        let parameters = Parameters::new(part.columns[0].parameters).params(Param::Maximum);
        assert_eq!(Timing::of(&parameters, &sim), timing);
    }
}

/// The contents have the low byte of each word first. They stay without power,
/// and when it returns the outputs show them as after a change of the address.
///
/// Table 5-4: tACC and tCE, 45 ns at most.
#[test]
fn the_memory_keeps_its_words_without_power() {
    use super::{ADDRESS, AT27C1024_45, DATA};
    use crate::description::testing::Bench;

    let mut contents = vec![0; 2 * WORDS];
    contents[..2].copy_from_slice(&[0x34, 0x12]);
    let mut bench = Bench::new(&AT27C1024_45, Some(&contents));
    bench.set(&ADDRESS, false);
    bench.set(&["CE", "OE"], false);
    bench.run(ns(100));
    assert_eq!(bench.shown(&DATA), Some(0x1234));
    bench.power(false);
    bench.run(ns(100));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Floating; 16]);
    bench.power(true);
    bench.run(ns(44));
    assert_eq!(DATA.map(|pin| bench.level(pin)), [Level::Unknown; 16]);
    bench.run(ns(1));
    assert_eq!(bench.shown(&DATA), Some(0x1234));
}
