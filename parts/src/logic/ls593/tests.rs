//! Tests cite Texas Instruments' SN54LS592/SN54LS593/SN74LS592/SN74LS593
//! datasheet, SDLS004, by page, as it has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{Pins, Timing, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The bench's inputs.
#[derive(Clone, Copy, Debug)]
enum Pin {
    Io(usize),
    Cload,
    Cclr,
    Cck,
    Ccken,
    CckenBar,
    Rck,
    Rcken,
    G,
    GBar,
}

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    io: [DriverId; 8],
    cload: DriverId,
    cclr: DriverId,
    cck: DriverId,
    ccken: DriverId,
    ccken_bar: DriverId,
    rck: DriverId,
    rcken: DriverId,
    g: DriverId,
    g_bar: DriverId,
}

impl Controls {
    fn driver(self, pin: Pin) -> DriverId {
        match pin {
            Pin::Io(bit) => self.io[bit],
            Pin::Cload => self.cload,
            Pin::Cclr => self.cclr,
            Pin::Cck => self.cck,
            Pin::Ccken => self.ccken,
            Pin::CckenBar => self.ccken_bar,
            Pin::Rck => self.rck,
            Pin::Rcken => self.rcken,
            Pin::G => self.g,
            Pin::GBar => self.g_bar,
        }
    }
}

/// An event of a bench: at a time, a pin driven to a level.
type Event = (Time, Pin, Drive);

/// A 74LS593 with `timing`, its inputs driven from a bench: C̅L̅O̅A̅D̅ and C̅C̅L̅R̅
/// high, CCK and RCK low, the clocks enabled by C̅C̅K̅E̅N̅ and R̅C̅K̅E̅N̅ low, with CCKEN
/// low, the outputs off with G low and G̅ high, and nothing on A/QA to H/QH but
/// the chip's pull-ups. Then `events`, until 2 us.
fn run(timing: Timing, events: Vec<Event>) -> (Sim, Pins, Result<Stop, Fault>) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        io: ["A", "B", "C", "D", "E", "F", "G", "H"].map(|name| net(&format!("{name}/Q{name}"))),
        cload: net("CLOAD"),
        cclr: net("CCLR"),
        cck: net("CCK"),
        ccken: net("CCKEN"),
        ccken_bar: net("CCKEN bar"),
        rck: net("RCK"),
        rcken: net("RCKEN"),
        g: net("G"),
        g_bar: net("G bar"),
        rco: net("RCO"),
    };
    let u1 = sim.add_component("U1", Some("74LS593"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let controls = Controls {
        io: pins.io.map(|net| driver(net, Drive::HighZ)),
        cload: driver(pins.cload, Drive::High),
        cclr: driver(pins.cclr, Drive::High),
        cck: driver(pins.cck, Drive::Low),
        ccken: driver(pins.ccken, Drive::Low),
        ccken_bar: driver(pins.ccken_bar, Drive::Low),
        rck: driver(pins.rck, Drive::Low),
        rcken: driver(pins.rcken, Drive::Low),
        g: driver(pins.g, Drive::Low),
        g_bar: driver(pins.g_bar, Drive::High),
    };
    sim.build(bench).spawn(move |cx| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(controls.driver(pin), drive);
        }
    });
    let result = sim.run_until(Time::from_us(2));
    (sim, pins, result)
}

/// The events of a bench, and what it ran into.
fn events(events: Vec<Event>) -> Result<Stop, Fault> {
    run(Timing::TYPICAL_5V, events).2
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive A/QA to H/QH to `byte` at `at`.
fn drive_byte(at: Time, byte: u8) -> Vec<Event> {
    (0..8).map(|bit| (at, Pin::Io(bit), level(byte >> bit & 1 != 0))).collect()
}

/// Load `byte` from `at`: drive A/QA to H/QH to it, clock it into the register
/// with RCK at `at` + 50 ns, release the pins at `at` + 100 ns, and pulse C̅L̅O̅A̅D̅
/// low from then to `at` + 150 ns.
fn load(at: Time, byte: u8) -> Vec<Event> {
    let mut events = drive_byte(at, byte);
    events.extend((0..8).map(|bit| (at + ns(100), Pin::Io(bit), Drive::HighZ)));
    events.extend([
        (at + ns(50), Pin::Rck, Drive::High),
        (at + ns(100), Pin::Rck, Drive::Low),
        (at + ns(100), Pin::Cload, Drive::Low),
        (at + ns(150), Pin::Cload, Drive::High),
    ]);
    events
}

/// Turn the outputs on at `at`.
fn outputs_on(at: Time) -> Vec<Event> {
    vec![(at, Pin::G, Drive::High), (at, Pin::GBar, Drive::Low)]
}

/// A pulse of CCK at `at`, 50 ns long.
fn cck(at: Time) -> Vec<Event> {
    vec![(at, Pin::Cck, Drive::High), (at + ns(50), Pin::Cck, Drive::Low)]
}

/// What A/QA to H/QH show at `at`, bit 0 from A/QA, or `None` while any is not
/// a plain 0 or 1.
fn byte(sim: &Sim, pins: Pins, at: Time) -> Option<u8> {
    pins.io.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
        Some(byte | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// When `net` last changed, and to what.
fn last_change(sim: &Sim, net: NetId) -> (Time, Level) {
    *sim.nets().history(net).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74LS593".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until the counter is loaded or cleared, the outputs are driven to levels
/// nobody knows.
///
/// The datasheet does not say what the counter holds after power-up.
#[test]
fn nobody_knows_the_count_until_loaded_or_cleared() {
    let (sim, pins, result) = run(Timing::TYPICAL_5V, outputs_on(ns(0)));
    assert_eq!(result, OK);
    for net in pins.io.into_iter().chain([pins.rco]) {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// The pins drive the count only while G is high and G̅ low, and are pulled high
/// otherwise.
///
/// Page 1, output enable control: output mode with G H and G̅ L, input mode
/// otherwise. Page 2, the equivalent of the A thru H inputs: a pull-up of 25 kΩ
/// nominal to VCC.
#[test]
fn the_outputs_follow_the_output_enable_control() {
    for (g, g_bar, on) in
        [(false, false, false), (false, true, false), (true, false, true), (true, true, false)]
    {
        let events = vec![
            (ns(0), Pin::Cclr, Drive::Low),
            (ns(50), Pin::Cclr, Drive::High),
            (ns(100), Pin::G, level(g)),
            (ns(100), Pin::GBar, level(g_bar)),
        ];
        let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
        assert_eq!(result, OK);
        let shown = byte(&sim, pins, Time::from_us(1));
        assert_eq!(shown, Some(if on { 0x00 } else { 0xff }), "G {g}, G bar {g_bar}");
    }
}

/// A rising edge of RCK while R̅C̅K̅E̅N̅ is low takes the pins into the register,
/// and C̅L̅O̅A̅D̅ low loads the register into the counter. While R̅C̅K̅E̅N̅ is high, RCK
/// does nothing.
///
/// Page 2, logic symbol: RCK clocks the register (1C2) while R̅C̅K̅E̅N̅ (G1) is low,
/// and C̅L̅O̅A̅D̅ (C3) loads it into the counter (3D). Page 5, typical operating
/// sequences.
#[test]
fn rck_takes_the_pins_and_cload_loads_them() {
    let mut events = load(ns(0), 0xa5);
    events.extend(outputs_on(ns(200)));
    let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
    assert_eq!(result, OK);
    assert_eq!(byte(&sim, pins, Time::from_us(1)), Some(0xa5));

    // With R̅C̅K̅E̅N̅ high, the register keeps 0xa5.
    let mut events = load(ns(0), 0xa5);
    events.push((ns(200), Pin::Rcken, Drive::High));
    events.extend(load(ns(300), 0x3c));
    events.extend(outputs_on(ns(500)));
    let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
    assert_eq!(result, OK);
    assert_eq!(byte(&sim, pins, Time::from_us(1)), Some(0xa5));
}

/// While C̅L̅O̅A̅D̅ is low, the count follows the register, after the delays from
/// C̅L̅O̅A̅D̅↓ and from RCK↑.
///
/// Page 8, switching characteristics of the 'LS593: from C̅L̅O̅A̅D̅↓ to Q, tPLH 34
/// ns typical and 51 ns at most, tPHL 28 ns and 42 ns. To R̅C̅O̅, tPLH 31 ns and
/// 47 ns, tPHL 27 ns and 41 ns. From RCK↑ to R̅C̅O̅ with C̅L̅O̅A̅D̅ low, tPLH 42 ns and
/// 63 ns, tPHL 33 ns and 50 ns.
#[test]
fn the_count_follows_the_register_while_cload_is_low() {
    let cases = [(Timing::TYPICAL_5V, [34, 28, 31, 33]), (Timing::MAX_5V, [51, 42, 47, 50])];
    for (timing, [rise, fall, rco_rise, rco_fall]) in cases {
        // The register takes 0x0f at 50 ns, with the outputs on from 0. C̅L̅O̅A̅D̅
        // falls at 300 ns.
        let mut events = drive_byte(ns(0), 0x0f);
        events.extend((0..8).map(|bit| (ns(100), Pin::Io(bit), Drive::HighZ)));
        events.extend([
            (ns(50), Pin::Rck, Drive::High),
            (ns(100), Pin::Rck, Drive::Low),
            (ns(300), Pin::Cload, Drive::Low),
        ]);
        events.extend(outputs_on(ns(200)));
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        assert_eq!(last_change(&sim, pins.io[0]), (ns(300 + rise), Level::High));
        assert_eq!(last_change(&sim, pins.io[7]), (ns(300 + fall), Level::Low));
        assert_eq!(last_change(&sim, pins.rco), (ns(300 + rco_rise), Level::High));

        // With the outputs off and C̅L̅O̅A̅D̅ low from 300 ns, the register takes
        // 0xff at 500 ns.
        let mut events = load(ns(0), 0x0f);
        events.push((ns(300), Pin::Cload, Drive::Low));
        events.extend(drive_byte(ns(400), 0xff));
        events.extend([(ns(500), Pin::Rck, Drive::High), (ns(550), Pin::Rck, Drive::Low)]);
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        assert_eq!(last_change(&sim, pins.rco), (ns(500 + rco_fall), Level::Low));
    }
}

/// While C̅L̅O̅A̅D̅ and C̅C̅L̅R̅ are high, each rising edge of CCK counts up, from 255
/// back to 0, after the delays from CCK↑, and R̅C̅O̅ is low while the count is
/// 255.
///
/// Page 1: "A low-going RCO pulse will be obtained when the counter reaches the
/// hex word FF." Page 8, switching characteristics of the 'LS593: from CCK↑ to
/// Q, tPLH 14 ns typical and 21 ns at most, tPHL 26 ns and 39 ns. To R̅C̅O̅, tPLH
/// 14 ns and 21 ns, tPHL 20 ns and 30 ns.
#[test]
fn each_rising_edge_counts_up() {
    let cases = [(Timing::TYPICAL_5V, [14, 26, 14, 20]), (Timing::MAX_5V, [21, 39, 21, 30])];
    for (timing, [rise, fall, rco_rise, rco_fall]) in cases {
        let mut events = load(ns(0), 0xfe);
        events.extend(outputs_on(ns(200)));
        events.extend(cck(ns(300)));
        events.extend(cck(ns(400)));
        events.extend(cck(ns(500)));
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        assert_eq!(byte(&sim, pins, ns(399)), Some(0xff));
        assert_eq!(byte(&sim, pins, ns(499)), Some(0x00));
        assert_eq!(byte(&sim, pins, Time::from_us(1)), Some(0x01));
        let qa = sim.nets().history(pins.io[0]).to_vec();
        assert!(qa.contains(&(ns(300 + rise), Level::High)));
        assert!(qa.contains(&(ns(400 + fall), Level::Low)));
        let rco = sim.nets().history(pins.rco).to_vec();
        assert_eq!(
            rco[rco.len() - 2..],
            [(ns(300 + rco_fall), Level::Low), (ns(400 + rco_rise), Level::High)]
        );
    }
}

/// CCK counts while CCKEN is high or C̅C̅K̅E̅N̅ low, and not while CCKEN is low and
/// C̅C̅K̅E̅N̅ high.
///
/// Page 1, counter clock enable control.
#[test]
fn the_count_enables_follow_the_counter_clock_enable_control() {
    for (ccken, ccken_bar, counts) in
        [(false, false, true), (false, true, false), (true, false, true), (true, true, true)]
    {
        let mut events = load(ns(0), 0x10);
        events.push((ns(150), Pin::Ccken, level(ccken)));
        events.push((ns(150), Pin::CckenBar, level(ccken_bar)));
        events.extend(outputs_on(ns(200)));
        events.extend(cck(ns(300)));
        let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
        assert_eq!(result, OK);
        let expected = if counts { 0x11 } else { 0x10 };
        assert_eq!(
            byte(&sim, pins, Time::from_us(1)),
            Some(expected),
            "CCKEN {ccken}, CCKEN bar {ccken_bar}"
        );
    }
}

/// C̅C̅L̅R̅ low clears the counter at once and holds it at 0, whatever CCK does,
/// after the delays from C̅C̅L̅R̅↓.
///
/// Page 1: the "Counter has Direct Overriding Load and Clear". Page 8,
/// switching characteristics of the 'LS593: from C̅C̅L̅R̅↓ to Q, tPHL 25 ns typical
/// and 38 ns at most. To R̅C̅O̅, tPLH 30 ns and 45 ns.
#[test]
fn cclr_clears_at_once() {
    for (timing, [to_q, to_rco]) in [(Timing::TYPICAL_5V, [25, 30]), (Timing::MAX_5V, [38, 45])] {
        let mut events = load(ns(0), 0xff);
        events.extend(outputs_on(ns(200)));
        events.push((ns(300), Pin::Cclr, Drive::Low));
        events.extend(cck(ns(400)));
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        for net in pins.io {
            assert_eq!(last_change(&sim, net), (ns(300 + to_q), Level::Low));
        }
        assert_eq!(last_change(&sim, pins.rco), (ns(300 + to_rco), Level::High));
    }
}

/// While C̅C̅L̅R̅ and C̅L̅O̅A̅D̅ are both low, nobody knows the bits whose register bit
/// is 1, and the others are 0.
///
/// Page 4, logic diagram: C̅L̅O̅A̅D̅ sets each flip-flop whose register bit is 1 and
/// resets the others, and C̅C̅L̅R̅ resets them all.
#[test]
fn clear_and_load_together_lose_the_ones() {
    let mut events = load(ns(0), 0xf0);
    events.extend(outputs_on(ns(200)));
    events.extend([(ns(300), Pin::Cclr, Drive::Low), (ns(300), Pin::Cload, Drive::Low)]);
    let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
    assert_eq!(result, OK);
    let levels = pins.io.map(|net| sim.nets().level_at(net, Time::from_us(1)));
    assert_eq!(levels[..4], [Level::Low; 4]);
    assert_eq!(levels[4..], [Level::Unknown; 4]);
}

/// The outputs turn on and off after the delays from G and G̅.
///
/// Page 8, switching characteristics of the 'LS593, typical and at most: from
/// G↑, tPZH 31 ns and 47 ns, tPZL 27 ns and 40 ns. From G̅↓, tPZH 29 ns and 45
/// ns, tPZL 31 ns and 47 ns. From G↓, tPHZ 33 ns and 50 ns, tPLZ 35 ns and 52
/// ns. From G̅↑, tPHZ 26 ns and 39 ns, tPLZ 28 ns and 42 ns.
#[test]
fn the_outputs_turn_on_and_off_after_their_delays() {
    let cases = [
        (Timing::TYPICAL_5V, [[31, 27], [33, 35], [29, 31], [26, 28]]),
        (Timing::MAX_5V, [[47, 40], [50, 52], [45, 47], [39, 42]]),
    ];
    for (timing, [g_on, g_off, g_bar_on, g_bar_off]) in cases {
        // A/QA shows 1 and H/QH 0. A pull-down on each pin against the pull-up
        // leaves a divider while the outputs are off, whose level depends on
        // the reader.
        let mut events = load(ns(0), 0x0f);
        events.extend((0..8).map(|bit| (ns(150), Pin::Io(bit), Drive::PullDown)));
        events.extend([
            (ns(200), Pin::GBar, Drive::Low),
            (ns(300), Pin::G, Drive::High),
            (ns(400), Pin::G, Drive::Low),
            (ns(500), Pin::G, Drive::High),
            (ns(600), Pin::GBar, Drive::High),
            (ns(700), Pin::GBar, Drive::Low),
        ]);
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        // A/QA turns on to high and off from high, H/QH to and from low.
        for (net, level, column) in [(pins.io[0], Level::High, 0), (pins.io[7], Level::Low, 1)] {
            let history = sim.nets().history(net);
            let index = history.iter().position(|&(at, _)| at >= ns(300)).expect("changes");
            let expected = [
                (ns(300 + g_on[column]), level),
                (ns(400 + g_off[column]), Level::Unknown),
                (ns(500 + g_on[column]), level),
                (ns(600 + g_bar_off[column]), Level::Unknown),
                (ns(700 + g_bar_on[column]), level),
            ];
            assert_eq!(history[index..], expected);
        }
    }
}

/// A count that is partly unknown still counts: a bit whose carry in is known
/// stays known.
///
/// A pin at a level nobody knows is taken into the register as a bit nobody
/// knows. Page 4, logic diagram: each flip-flop toggles while every lower one
/// is high.
#[test]
fn a_partly_unknown_count_counts_where_it_can() {
    let mut events = load(ns(0), 0x01);
    events.push((ns(0), Pin::Io(1), Drive::Unknown));
    events.extend(outputs_on(ns(200)));
    events.extend(cck(ns(300)));
    let (sim, pins, result) = run(Timing::TYPICAL_5V, events);
    assert_eq!(result, OK);
    let levels = pins.io.map(|net| sim.nets().level_at(net, Time::from_us(1)));
    // 0b0000_00?1 + 1: A/QA 0, B/QB and C/QC depend on the unknown bit, the
    // rest stay 0.
    assert_eq!(levels[..3], [Level::Low, Level::Unknown, Level::Unknown]);
    assert_eq!(levels[3..], [Level::Low; 5]);
}

/// An input that floats where it decides anything, when an edge samples it, is
/// a finding.
///
/// Page 6: the inputs read high from VIH = 2 V and low up to VIL = 0.8 V, and
/// the datasheet gives an open input no level.
#[test]
fn a_floating_input_that_decides_is_a_finding() {
    let kind = FindingKind::FloatingInput;
    // CCKEN floats while C̅C̅K̅E̅N̅ is high, so that it decides.
    let disabled = |ccken_bar| {
        events(vec![
            (ns(0), Pin::Ccken, Drive::HighZ),
            (ns(0), Pin::CckenBar, ccken_bar),
            (ns(100), Pin::Cck, Drive::High),
        ])
    };
    assert_eq!(disabled(Drive::High), found(kind, "CCKEN", ns(100), "CCKEN"));
    assert_eq!(disabled(Drive::Low), OK);
    let rcken = events(vec![(ns(0), Pin::Rcken, Drive::HighZ), (ns(100), Pin::Rck, Drive::High)]);
    assert_eq!(rcken, found(kind, "RCKEN", ns(100), "RCKEN"));
    let cclr = events(vec![(ns(0), Pin::Cclr, Drive::HighZ), (ns(100), Pin::Cck, Drive::High)]);
    assert_eq!(cclr, found(kind, "CCLR", ns(100), "CCLR"));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 2, schematics of outputs: R̅C̅O̅ and each Q are totem poles, which drive
/// high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder,
                [cload, cclr, cck, ccken, ccken_bar, rck, rcken, g, g_bar]: [NetId; 9],
                [a, b, c, d, e, f, g_q, h, rco]: [NetId; 9]| {
        let io = [a, b, c, d, e, f, g_q, h];
        let pins = Pins { io, cload, cclr, cck, ccken, ccken_bar, rck, rcken, g, g_bar, rco };
        add(sim, pins, Timing::TYPICAL_5V);
    };
    use Drive::{High, Low};
    // C̅C̅L̅R̅ low and the outputs on, so that every output is driven.
    let contenders = contenders(chip, [High, Low, Low, Low, Low, Low, Low, High, Low]);
    let expected = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH", "RCO"];
    assert_eq!(contenders, expected);
}

// ---- recommended operating conditions: page 6 ----

/// The edge every timing test clocks at.
const EDGE: Time = ns(300);

/// A CCK or RCK pulse, high or low, a C̅C̅L̅R̅ pulse or a C̅L̅O̅A̅D̅ pulse shorter than
/// its minimum is a finding.
///
/// Page 6, recommended operating conditions: tw(CCK) 25 ns, tw(C̅C̅L̅R̅) 20 ns,
/// tw(RCK) 20 ns and tw(C̅L̅O̅A̅D̅) 40 ns. The datasheet does not say high or low
/// for the clocks.
#[test]
fn pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    for (pin, net, width) in [(Pin::Cck, "CCK", 25), (Pin::Rck, "RCK", 20)] {
        let high = |width| events(vec![(EDGE, pin, High), (EDGE + ns(width), pin, Low)]);
        assert_eq!(high(width), OK);
        let by: &str = format!("{net} high").leak();
        assert_eq!(high(width - 1), found(kind, net, EDGE + ns(width - 1), by));
        let low = |width| {
            events(vec![
                (EDGE, pin, High),
                (EDGE + ns(50), pin, Low),
                (EDGE + ns(50 + width), pin, High),
            ])
        };
        assert_eq!(low(width), OK);
        let by: &str = format!("{net} low").leak();
        assert_eq!(low(width - 1), found(kind, net, EDGE + ns(50 + width - 1), by));
    }
    for (pin, net, width) in [(Pin::Cclr, "CCLR", 20), (Pin::Cload, "CLOAD", 40)] {
        let low = |width| events(vec![(EDGE, pin, Low), (EDGE + ns(width), pin, High)]);
        assert_eq!(low(width), OK);
        let by: &str = format!("{net} low").leak();
        assert_eq!(low(width - 1), found(kind, net, EDGE + ns(width - 1), by));
    }
}

/// A counter clock of 20 MHz, two pulses of 25 ns, is the fastest that meets
/// the requirements. A faster one misses the minimum pulse first, which is a
/// finding.
///
/// Page 6, recommended operating conditions: fCCK at most 20 MHz, and tw(CCK)
/// 25 ns.
#[test]
fn the_counter_clock_must_not_be_too_fast() {
    use Drive::{High, Low};
    let clock = |period| {
        events(vec![
            (EDGE, Pin::Cck, High),
            (EDGE + ns(25), Pin::Cck, Low),
            (EDGE + ns(period), Pin::Cck, High),
        ])
    };
    assert_eq!(clock(50), OK);
    let by = "CCK low";
    assert_eq!(clock(49), found(FindingKind::PulseDuration, "CCK", EDGE + ns(49), by));
}

/// R̅C̅K̅E̅N̅ must be steady 20 ns before RCK rises, either way, and A to H 20 ns
/// before an edge that clocks the register.
///
/// Page 6, recommended operating conditions: tsu, R̅C̅K̅E̅N̅ low to RCK↑, 20 ns, and
/// data A thru H before RCK↑, 20 ns. The datasheet gives no setup time for
/// R̅C̅K̅E̅N̅ going high, which decides just as much whether the edge clocks.
#[test]
fn the_register_inputs_must_be_steady_before_rck_rises() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    let by = "RCKEN before RCK↑";
    let rcken = |at, drive| {
        events(vec![(ns(50), Pin::Rcken, High), (at, Pin::Rcken, drive), (EDGE, Pin::Rck, High)])
    };
    assert_eq!(rcken(EDGE - ns(20), Low), OK);
    assert_eq!(rcken(EDGE - ns(19), Low), found(setup, "RCKEN", EDGE, by));
    let rcken_high = |at| events(vec![(at, Pin::Rcken, High), (EDGE, Pin::Rck, High)]);
    assert_eq!(rcken_high(EDGE - ns(20)), OK);
    assert_eq!(rcken_high(EDGE - ns(19)), found(setup, "RCKEN", EDGE, by));
    let data = |at| events(vec![(at, Pin::Io(3), Low), (EDGE, Pin::Rck, High)]);
    assert_eq!(data(EDGE - ns(20)), OK);
    let by = "D/QD before RCK↑";
    assert_eq!(data(EDGE - ns(19)), found(setup, "D/QD", EDGE, by));
    // An edge that does not clock the register asks nothing of the data.
    let disabled = |at| {
        events(vec![(ns(50), Pin::Rcken, High), (at, Pin::Io(3), Low), (EDGE, Pin::Rck, High)])
    };
    assert_eq!(disabled(EDGE - ns(1)), OK);
}

/// CCKEN and C̅C̅K̅E̅N̅ must be steady 30 ns before CCK rises, either way, and C̅C̅L̅R̅
/// and C̅L̅O̅A̅D̅ inactive 20 ns before.
///
/// Page 6, recommended operating conditions: tsu, C̅C̅K̅E̅N̅ low or CCKEN high
/// before CCK↑, 30 ns. C̅C̅L̅R̅ and C̅L̅O̅A̅D̅ inactive before CCK↑, 20 ns. The
/// datasheet gives no setup time for the enables disabling, which decides just
/// as much whether the edge counts.
#[test]
fn the_counter_inputs_must_be_steady_before_cck_rises() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    let cases = [
        (Pin::CckenBar, High, "CCKEN bar", "CCKEN bar before CCK↑"),
        (Pin::Ccken, High, "CCKEN", "CCKEN before CCK↑"),
    ];
    for (pin, drive, net, by) in cases {
        let enable = |at| events(vec![(at, pin, drive), (EDGE, Pin::Cck, High)]);
        assert_eq!(enable(EDGE - ns(30)), OK);
        assert_eq!(enable(EDGE - ns(29)), found(setup, net, EDGE, by));
    }
    let cases = [
        (Pin::Cclr, "CCLR", "CCLR inactive before CCK↑"),
        (Pin::Cload, "CLOAD", "CLOAD inactive before CCK↑"),
    ];
    for (pin, net, by) in cases {
        let release =
            |at| events(vec![(ns(100), pin, Low), (at, pin, High), (EDGE, Pin::Cck, High)]);
        assert_eq!(release(EDGE - ns(20)), OK);
        assert_eq!(release(EDGE - ns(19)), found(setup, net, EDGE, by));
    }
}

/// RCK must rise 30 ns before C̅L̅O̅A̅D̅ does, for the counter to take what RCK
/// clocked in.
///
/// Page 6, recommended operating conditions: tsu, RCK↑ before C̅L̅O̅A̅D̅↑, 30 ns.
/// Note 2: "This time insures the data saved by RCK ↑ will also be loaded into
/// the counter."
#[test]
fn rck_must_rise_before_cload_does() {
    use Drive::{High, Low};
    let release = |at| {
        events(vec![(ns(100), Pin::Cload, Low), (EDGE, Pin::Rck, High), (at, Pin::Cload, High)])
    };
    assert_eq!(release(EDGE + ns(30)), OK);
    let by = "RCK↑ before CLOAD↑";
    assert_eq!(release(EDGE + ns(29)), found(FindingKind::SetupTime, "RCK", EDGE + ns(29), by));
}

/// The SN74LS593's DW and N packages put A/QA to H/QH on pins 1 to 8, C̅L̅O̅A̅D̅ on
/// 9, R̅C̅O̅ on 11, C̅C̅L̅R̅, CCK, C̅C̅K̅E̅N̅, CCKEN, RCK, R̅C̅K̅E̅N̅, G̅ and G on 12 to 19, with
/// GND on 10 and VCC on 20.
///
/// Page 1, the SN74LS593's DW or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS593, pinout};

    let wiring = SN74LS593.wiring(package_nets(SN74LS593.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.io.map(pin_number), [1, 2, 3, 4, 5, 6, 7, 8]);
    let others = [
        pins.cload,
        pins.rco,
        pins.cclr,
        pins.cck,
        pins.ccken_bar,
        pins.ccken,
        pins.rck,
        pins.rcken,
        pins.g_bar,
        pins.g,
    ];
    assert_eq!(others.map(pin_number), [9, 11, 12, 13, 14, 15, 16, 17, 18, 19]);
    check_pinout(SN74LS593.package(), pins.io.into_iter().chain(others));
}

/// SDLS004 page 8: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{Requirements, TABLE, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::SN74LS593;
    let typical = Timing { requirements, ..Timing::TYPICAL_5V };
    assert_eq!(of(TABLE, Param::Typical, requirements), typical);
    assert_eq!(of(TABLE, Param::Maximum, requirements), Timing::MAX_5V);
}
