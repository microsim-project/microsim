//! Tests cite Texas Instruments' CDx4HC161 datasheet, SCHS154D, for the
//! CD74HCT161, by page, as it has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_logic::testing::contenders;

use super::{Pins, Timing, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay on
/// pages 7 and 8.
const HALF: Time = ns(100);

/// Half of `HALF`.
const QUARTER: Time = ns(50);

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Mr,
    Cp,
    Spe,
    Pe,
    Te,
    P(usize),
}

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    mr: DriverId,
    cp: DriverId,
    spe: DriverId,
    pe: DriverId,
    te: DriverId,
    p: [DriverId; 4],
}

impl Controls {
    fn driver(self, pin: Pin) -> DriverId {
        match pin {
            Pin::Mr => self.mr,
            Pin::Cp => self.cp,
            Pin::Spe => self.spe,
            Pin::Pe => self.pe,
            Pin::Te => self.te,
            Pin::P(bit) => self.p[bit],
        }
    }
}

/// A 74HCT161 with `timing`, its inputs driven from a bench: MR, SPE, PE and TE
/// high, CP low and P0 to P3 low from the start.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        mr: net("MR"),
        cp: net("CP"),
        spe: net("SPE"),
        pe: net("PE"),
        te: net("TE"),
        p: ["P0", "P1", "P2", "P3"].map(&mut net),
        q: ["Q0", "Q1", "Q2", "Q3"].map(&mut net),
        tc: net("TC"),
    };
    let u1 = sim.add_component("U1", Some("74HCT161"));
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
        bench,
        mr: driver(pins.mr, Drive::High),
        cp: driver(pins.cp, Drive::Low),
        spe: driver(pins.spe, Drive::High),
        pe: driver(pins.pe, Drive::High),
        te: driver(pins.te, Drive::High),
        p: pins.p.map(|net| driver(net, Drive::Low)),
    };
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One clock pulse: CP rises after `HALF`, `changes` are driven after a
/// `QUARTER`, while CP is high, and CP falls after another.
async fn pulse_then(cx: TaskCx, controls: Controls, changes: &[(Pin, Drive)]) {
    cx.delay(HALF).await;
    cx.drive(controls.cp, Drive::High);
    cx.delay(QUARTER).await;
    for &(pin, drive) in changes {
        cx.drive(controls.driver(pin), drive);
    }
    cx.delay(QUARTER).await;
    cx.drive(controls.cp, Drive::Low);
}

/// One clock pulse.
async fn pulse(cx: TaskCx, controls: Controls) {
    pulse_then(cx, controls, &[]).await;
}

/// Load `nibble`: drive P0 to P3 to it and SPE low, and pulse CP, with SPE
/// returning high while CP is high, and `changes` driven with it.
async fn load_then(cx: TaskCx, controls: Controls, nibble: u8, changes: &[(Pin, Drive)]) {
    for (bit, driver) in controls.p.into_iter().enumerate() {
        cx.drive(driver, level(nibble >> bit & 1 != 0));
    }
    cx.drive(controls.spe, Drive::Low);
    let changes: Vec<_> =
        [(Pin::Spe, Drive::High)].into_iter().chain(changes.iter().copied()).collect();
    pulse_then(cx, controls, &changes).await;
}

/// Load `nibble`.
async fn load(cx: TaskCx, controls: Controls, nibble: u8) {
    load_then(cx, controls, nibble, &[]).await;
}

/// What Q0 to Q3 show at `at`, bit 0 from Q0, or `None` while any is not a
/// plain 0 or 1.
fn count(sim: &Sim, pins: Pins, at: Time) -> Option<u8> {
    pins.q.iter().enumerate().try_fold(0, |nibble, (bit, &net)| {
        Some(nibble | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// When `net` last changed, and to what.
fn last_change(sim: &Sim, net: NetId) -> (Time, Level) {
    *sim.nets().history(net).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HCT161".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// The maximum delays at each temperature range the datasheet gives.
const TIMINGS: [Timing; 3] = [Timing::MAX_25C_4V5, Timing::MAX_85C_4V5, Timing::MAX_125C_4V5];

/// Until the counter is loaded or reset, its outputs are driven to levels
/// nobody knows.
///
/// The datasheet does not say what the counter holds after power-up. Page 1:
/// "If a decade counter is preset to an illegal state or assumes an illegal
/// state when power is applied", which says that the state at power-up is not
/// known.
#[test]
fn nobody_knows_the_count_until_loaded_or_reset() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for net in pins.q.into_iter().chain([pins.tc]) {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// With SPE, PE and TE high, each rising edge of CP counts up, from 15 back to
/// 0, after the delay from CP.
///
/// Page 1: the 'HCT161 is a binary counter, and counting is "accomplished
/// synchronously with the negative-to-positive transition of the clock". Page
/// 3, function table: count with PE, TE and SPE high. Page 8, HCT types, tPLH
/// and tPHL from CP to Qn at VCC = 4.5 V: at most 39 ns at 25 °C, 49 ns over
/// −40 °C to 85 °C and 59 ns over −55 °C to 125 °C.
#[test]
fn each_rising_edge_counts_up() {
    for (timing, delay) in TIMINGS.into_iter().zip([39, 49, 59]) {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            load(cx, controls, 0).await;
            for _ in 0..17 {
                pulse(cx, controls).await;
            }
        });
        assert_eq!(sim.run_until(Time::from_us(5)), OK);
        // The load's edge is at 100 ns, and count n's at 100 + 200 n ns.
        for n in 1..=17u64 {
            let edge = ns(100 + 200 * n);
            assert_eq!(count(&sim, pins, edge + ns(199)), Some((n % 16) as u8), "count {n}");
        }
        // Count 1: Q0 rises. Count 2: Q0 falls.
        assert_eq!(sim.nets().history(pins.q[0])[2], (ns(300 + delay), Level::High));
        assert_eq!(sim.nets().history(pins.q[0])[3], (ns(500 + delay), Level::Low));
    }
}

/// While PE or TE is low, a rising edge of CP leaves the count as it is.
///
/// Page 1: "Both count enable inputs (PE and TE) must be high to count." Page
/// 3, function table: inhibit with PE or TE low.
#[test]
fn either_count_enable_low_holds() {
    for pin in [Pin::Pe, Pin::Te] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            load_then(cx, controls, 5, &[(pin, Drive::Low)]).await;
            pulse(cx, controls).await;
            pulse(cx, controls).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        assert_eq!(count(&sim, pins, Time::from_us(1)), Some(5));
    }
}

/// With SPE low, a rising edge of CP loads P0 to P3, whatever PE and TE are.
///
/// Page 1: a low level on SPE "disables counting operation and allows data at
/// the P0 to P3 inputs to be loaded into the counter". Page 3, function table:
/// parallel load with PE and TE X. Page 8: CP to Qn at most 39 ns at 25 °C.
#[test]
fn spe_low_loads_whatever_the_count_enables() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        load_then(cx, controls, 0xf, &[(Pin::Pe, Drive::Low), (Pin::Te, Drive::Low)]).await;
        load(cx, controls, 0x6).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(count(&sim, pins, ns(299)), Some(0xf));
    assert_eq!(count(&sim, pins, Time::from_us(1)), Some(0x6));
    // The second load's edge is at 300 ns: Q0 falls, Q1 stays high.
    assert_eq!(last_change(&sim, pins.q[0]), (ns(339), Level::Low));
}

/// MR low resets the counter at once, whatever CP, SPE and the count enables
/// do, after the delays from MR.
///
/// Page 1: "reset action occurs regardless of the level of the SPE, PE and TE
/// inputs (and the clock input, CP, in the 'HC161 and 'HCT161 types)". Page 8,
/// HCT types, tPHL from MR to Qn and from MR to TC at VCC = 4.5 V: at most 50
/// ns at 25 °C, 63 ns over −40 °C to 85 °C and 75 ns over −55 °C to 125 °C.
#[test]
fn reset_acts_at_once() {
    for (timing, delay) in TIMINGS.into_iter().zip([50, 63, 75]) {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            load(cx, controls, 0xf).await;
            cx.delay(HALF).await;
            cx.drive(controls.mr, Drive::Low);
            // A clock edge while MR is low does nothing.
            pulse(cx, controls).await;
            cx.delay(HALF).await;
            cx.drive(controls.mr, Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // MR falls at 300 ns.
        for net in pins.q.into_iter().chain([pins.tc]) {
            assert_eq!(last_change(&sim, net), (ns(300 + delay), Level::Low));
        }
    }
}

/// TC is high while TE is high and the count is 15, and follows CP and TE after
/// their delays.
///
/// Page 3, note 1: "The TC output is High when TE is High and the counter is at
/// Terminal Count (HHHH". Page 8, HCT types, tPLH and tPHL at VCC = 4.5 V from
/// CP to TC: at most 42 ns at 25 °C, 53 ns over −40 °C to 85 °C and 63 ns over
/// −55 °C to 125 °C. From TE to TC: 32 ns, 40 ns and 48 ns.
#[test]
fn tc_shows_a_count_of_15_while_te_is_high() {
    use Drive::{High, Low};
    for (timing, [clock, te]) in TIMINGS.into_iter().zip([[42, 32], [53, 40], [63, 48]]) {
        let events = vec![
            // Load 14 at 100 ns.
            (ns(50), Pin::Spe, Low),
            (ns(50), Pin::P(1), High),
            (ns(50), Pin::P(2), High),
            (ns(50), Pin::P(3), High),
            (ns(100), Pin::Cp, High),
            (ns(150), Pin::Spe, High),
            (ns(200), Pin::Cp, Low),
            // Count to 15 at 300 ns, and stop counting.
            (ns(300), Pin::Cp, High),
            (ns(350), Pin::Pe, Low),
            (ns(400), Pin::Cp, Low),
            // Hold at 500 ns. TE low at 550 ns and high again at 600 ns, while
            // CP is high.
            (ns(500), Pin::Cp, High),
            (ns(550), Pin::Te, Low),
            (ns(600), Pin::Te, High),
            (ns(600), Pin::Pe, High),
            (ns(650), Pin::Cp, Low),
            // Count to 0 at 700 ns.
            (ns(700), Pin::Cp, High),
        ];
        let (sim, pins, result) = run(timing, events);
        assert_eq!(result, OK);
        let tc = sim.nets().history(pins.tc).to_vec();
        let expected = [
            (ns(100 + clock), Level::Low),
            (ns(300 + clock), Level::High),
            (ns(550 + te), Level::Low),
            (ns(600 + te), Level::High),
            (ns(700 + clock), Level::Low),
        ];
        assert_eq!(tc[tc.len() - 5..], expected);
    }
}

/// A count that is partly unknown still counts: a bit whose carry in is known
/// stays known.
///
/// A data input driven to a level nobody knows is loaded as a bit nobody knows.
/// Page 1: the counters have "look-ahead carry", each stage counting while
/// every lower one is high.
#[test]
fn a_partly_unknown_count_counts_where_it_can() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        // Load 1 with P1 unknown: 0b00?1.
        cx.drive(controls.p[0], Drive::High);
        cx.drive(controls.p[1], Drive::Unknown);
        cx.drive(controls.spe, Drive::Low);
        pulse_then(cx, controls, &[(Pin::Spe, Drive::High)]).await;
        pulse(cx, controls).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    let at = Time::from_us(1);
    let levels = pins.q.map(|net| sim.nets().level_at(net, at));
    // Q0 toggles to 0. Q1 and Q2 depend on P1. Q3's carry in is 0, as P2 was 0.
    assert_eq!(levels, [Level::Low, Level::Unknown, Level::Unknown, Level::Low]);
}

/// An input that floats when an edge samples it is a finding.
///
/// Page 3, function table: each input the edge samples is H or L. Page 5, DC
/// electrical specifications: the HCT types' inputs read high from VIH = 2 V
/// and low up to VIL = 0.8 V.
#[test]
fn a_floating_input_at_a_clock_edge_is_a_finding() {
    let cases = [
        (Pin::Spe, None, "SPE", "SPE"),
        (Pin::Pe, None, "PE", "PE"),
        (Pin::Te, None, "TE", "TE"),
        (Pin::P(2), Some(Drive::Low), "P2", "P2"),
    ];
    for (pin, spe, net, by) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
        sim.drive(controls.driver(pin), Drive::HighZ);
        if let Some(drive) = spe {
            sim.drive(controls.spe, drive);
        }
        sim.build(controls.bench).spawn(move |cx| pulse(cx, controls));
        assert_eq!(
            sim.run_until(Time::from_us(1)),
            found(FindingKind::FloatingInput, net, HALF, by)
        );
    }
}

/// While MR floats, nobody knows the count, and a clock edge then is a finding.
///
/// Nobody knows whether MR resets the counter. Page 5: the inputs read at VIH
/// or VIL.
#[test]
fn a_floating_mr_loses_the_count() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::MAX_25C_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 9).await;
        cx.drive(controls.mr, Drive::HighZ);
        cx.delay(HALF).await;
        assert_eq!(cx.level(pins.q[0]), Level::Unknown);
        cx.drive(controls.cp, Drive::High);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "MR", ns(300), "MR"));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 5, DC electrical specifications, HCT types: each output has a VOH while
/// sourcing current and a VOL while sinking it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip =
        |sim: &mut Builder, [mr, cp, spe, pe, te]: [NetId; 5], [q0, q1, q2, q3, tc]: [NetId; 5]| {
            let p = std::array::from_fn(|index| sim.add_net(format!("P{index}")));
            add(sim, Pins { mr, cp, spe, pe, te, p, q: [q0, q1, q2, q3], tc }, Timing::MAX_25C_4V5);
        };
    // MR low, so that every output is driven low.
    let contenders = contenders(chip, [Drive::Low; 5]);
    assert_eq!(contenders, ["Q0", "Q1", "Q2", "Q3", "TC"]);
}

// ---- prerequisites for switching specifications: page 7 ----

/// The edge every timing test clocks at.
const EDGE: Time = ns(300);

/// Drive the inputs of a bench with `timing` at the times given, until 2 us.
fn run(timing: Timing, events: Vec<(Time, Pin, Drive)>) -> (Sim, Pins, Result<Stop, Fault>) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, timing, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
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

/// Drive the inputs of a bench with `timing`.
fn events_with(timing: Timing, events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run(timing, events).2
}

/// Drive the inputs of a bench with the maximum delays at 25 °C, which ask what
/// the chip asks at 25 °C.
fn events(events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    events_with(Timing::MAX_25C_4V5, events)
}

/// A CP low pulse or an MR pulse shorter than the minimum is a finding. The
/// datasheet gives no minimum for CP high.
///
/// Page 7, HCT types at VCC = 4.5 V: tW(L), CP width low, 16 ns at 25 °C, 20 ns
/// over −40 °C to 85 °C and 24 ns over −55 °C to 125 °C. tW, MR pulse width, 20
/// ns, 25 ns and 30 ns.
#[test]
fn clock_low_and_reset_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    for (timing, [clock, reset]) in TIMINGS.into_iter().zip([[16, 20], [20, 25], [24, 30]]) {
        // A low pulse between two edges far enough apart for the clock
        // frequency.
        let low = |width| {
            let fall = EDGE + ns(60);
            events_with(
                timing,
                vec![
                    (EDGE, Pin::Cp, High),
                    (fall, Pin::Cp, Low),
                    (fall + ns(width), Pin::Cp, High),
                ],
            )
        };
        assert_eq!(low(clock), OK);
        let rise = EDGE + ns(60 + clock - 1);
        assert_eq!(low(clock - 1), found(kind, "CP", rise, "CP low"));
        let mr = |width| {
            events_with(timing, vec![(EDGE, Pin::Mr, Low), (EDGE + ns(width), Pin::Mr, High)])
        };
        assert_eq!(mr(reset), OK);
        assert_eq!(mr(reset - 1), found(kind, "MR", EDGE + ns(reset - 1), "MR low"));
        let high = events_with(timing, vec![(EDGE, Pin::Cp, High), (EDGE + ns(1), Pin::Cp, Low)]);
        assert_eq!(high, OK);
    }
}

/// At 25 °C, edges that clock the counter faster than 30 MHz are a finding.
///
/// Page 7, HCT types at VCC = 4.5 V and 25 °C: fMAX 30 MHz, a period of 33⅓ ns.
#[test]
fn the_clock_must_not_be_too_fast() {
    use Drive::{High, Low};
    let clock = |period| {
        events(vec![
            (EDGE, Pin::Cp, High),
            (EDGE + ns(17), Pin::Cp, Low),
            (EDGE + ns(period), Pin::Cp, High),
        ])
    };
    assert_eq!(clock(34), OK);
    let by = "CP frequency";
    assert_eq!(clock(33), found(FindingKind::ClockFrequency, "CP", EDGE + ns(33), by));
}

/// P0 to P3 must be steady from 10 ns before to 5 ns after an edge that loads,
/// and may change around one that does not.
///
/// Page 7, HCT types at VCC = 4.5 V and 25 °C: tSU, Pn to CP, 10 ns. tH, Pn to
/// CP, 5 ns.
#[test]
fn data_must_be_steady_around_a_loading_edge() {
    use Drive::{High, Low};
    let loading =
        |at| events(vec![(HALF, Pin::Spe, Low), (EDGE, Pin::Cp, High), (at, Pin::P(1), High)]);
    assert_eq!(loading(EDGE - ns(10)), OK);
    let before = "P1 before CP↑";
    assert_eq!(loading(EDGE - ns(9)), found(FindingKind::SetupTime, "P1", EDGE, before));
    assert_eq!(loading(EDGE + ns(5)), OK);
    let after = "P1 after CP↑";
    assert_eq!(loading(EDGE + ns(4)), found(FindingKind::HoldTime, "P1", EDGE + ns(4), after));
    let counting = |at| events(vec![(EDGE, Pin::Cp, High), (at, Pin::P(1), High)]);
    assert_eq!(counting(EDGE - ns(1)), OK);
    assert_eq!(counting(EDGE + ns(1)), OK);
}

/// PE and TE must be steady from 13 ns before to 3 ns after an edge with SPE
/// high, and may change around one that loads.
///
/// Page 7, HCT types at VCC = 4.5 V and 25 °C: tSU, PE or TE to CP, 13 ns. tH,
/// TE or PE to CP, 3 ns. Page 3, function table: parallel load with PE and TE
/// X.
#[test]
fn the_count_enables_must_be_steady_around_a_counting_edge() {
    use Drive::{High, Low};
    for (pin, name) in [(Pin::Pe, "PE"), (Pin::Te, "TE")] {
        // The enable falls while CP is high, after an earlier edge, and rises
        // at `at`.
        let rising = |at| {
            events(vec![
                (ns(50), Pin::Cp, High),
                (ns(60), pin, Low),
                (ns(100), Pin::Cp, Low),
                (at, pin, High),
                (EDGE, Pin::Cp, High),
            ])
        };
        assert_eq!(rising(EDGE - ns(13)), OK);
        let before: &str = format!("{name} before CP↑").leak();
        assert_eq!(rising(EDGE - ns(12)), found(FindingKind::SetupTime, name, EDGE, before));
        let falling = |at| events(vec![(EDGE, Pin::Cp, High), (at, pin, Low)]);
        assert_eq!(falling(EDGE + ns(3)), OK);
        let after: &str = format!("{name} after CP↑").leak();
        let hold = found(FindingKind::HoldTime, name, EDGE + ns(2), after);
        assert_eq!(falling(EDGE + ns(2)), hold);
        let loading =
            |at| events(vec![(HALF, Pin::Spe, Low), (EDGE, Pin::Cp, High), (at, pin, Low)]);
        assert_eq!(loading(EDGE + ns(1)), OK);
    }
}

/// SPE must be steady from 12 ns before to 3 ns after every edge.
///
/// Page 7, HCT types at VCC = 4.5 V and 25 °C: tSU, SPE to CP, 12 ns. tH, SPE
/// to CP, 3 ns. Page 3, function table: SPE is l or h one setup time before the
/// edge.
#[test]
fn spe_must_be_steady_around_every_edge() {
    use Drive::{High, Low};
    let spe = |at| events(vec![(EDGE, Pin::Cp, High), (at, Pin::Spe, Low)]);
    assert_eq!(spe(EDGE - ns(12)), OK);
    let before = "SPE before CP↑";
    assert_eq!(spe(EDGE - ns(11)), found(FindingKind::SetupTime, "SPE", EDGE, before));
    assert_eq!(spe(EDGE + ns(3)), OK);
    let after = "SPE after CP↑";
    assert_eq!(spe(EDGE + ns(2)), found(FindingKind::HoldTime, "SPE", EDGE + ns(2), after));
}

/// MR that returns high less than 15 ns before CP rises is a finding.
///
/// Page 7, HCT types at VCC = 4.5 V and 25 °C: tREC, MR to CP, 15 ns.
#[test]
fn mr_must_recover_before_the_clock_edge() {
    use Drive::{High, Low};
    let reset = |release| {
        events(vec![(HALF, Pin::Mr, Low), (release, Pin::Mr, High), (EDGE, Pin::Cp, High)])
    };
    assert_eq!(reset(EDGE - ns(15)), OK);
    let by = "MR inactive before CP↑";
    assert_eq!(reset(EDGE - ns(14)), found(FindingKind::SetupTime, "MR", EDGE, by));
}

/// PE or TE falling, or SPE rising, while CP is low is a finding at the next
/// rising edge of CP. The other changes may come while CP is low.
///
/// Page 3, note 2: "The High-to-Low transition of PE or TE on the 'HC/HCT161
/// and the 'HC/HCT163 should only occur while CP is HIGH for conventional
/// operation." Note 3: "The Low-to-High transition of SPE on the 'HC/HCT161
/// [...] should only occur while CP is HIGH".
#[test]
fn some_changes_must_come_while_cp_is_high() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    for (pin, name) in [(Pin::Pe, "PE"), (Pin::Te, "TE")] {
        let by: &str = format!("{name} falling while CP low").leak();
        let while_low = events(vec![(HALF, pin, Low), (EDGE, Pin::Cp, High)]);
        assert_eq!(while_low, found(setup, name, EDGE, by));
        let while_high = events(vec![
            (ns(50), Pin::Cp, High),
            (ns(60), pin, Low),
            (ns(100), Pin::Cp, Low),
            (EDGE, Pin::Cp, High),
        ]);
        assert_eq!(while_high, OK);
    }
    // SPE falls while CP is high, after an earlier edge, and rises at `at`.
    let spe_rising = |at| {
        events(vec![
            (ns(50), Pin::Cp, High),
            (ns(60), Pin::Spe, Low),
            (ns(100), Pin::Cp, Low),
            (EDGE, Pin::Cp, High),
            (at, Pin::Spe, High),
            (EDGE + ns(100), Pin::Cp, Low),
            (EDGE + ns(200), Pin::Cp, High),
        ])
    };
    assert_eq!(spe_rising(EDGE + ns(50)), OK);
    let by = "SPE rising while CP low";
    let late = EDGE + ns(200);
    assert_eq!(spe_rising(EDGE + ns(150)), found(setup, "SPE", late, by));
    let spe_falling = events(vec![(HALF, Pin::Spe, Low), (EDGE, Pin::Cp, High)]);
    assert_eq!(spe_falling, OK);
}

/// The CD74HCT161's PDIP and SOIC packages put MR and CP on pins 1 and 2, P0 to
/// P3 on 3 to 6, PE on 7, SPE on 9, TE on 10, Q3 to Q0 on 11 to 14 and TC on
/// 15, with GND on 8 and VCC on 16.
///
/// Page 2, pinout, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HCT161, pinout};

    let wiring = CD74HCT161.wiring(package_nets(CD74HCT161.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    let controls = [pins.mr, pins.cp, pins.spe, pins.pe, pins.te, pins.tc];
    assert_eq!(controls.map(pin_number), [1, 2, 9, 7, 10, 15]);
    assert_eq!(pins.p.map(pin_number), [3, 4, 5, 6]);
    assert_eq!(pins.q.map(pin_number), [14, 13, 12, 11]);
    check_pinout(CD74HCT161.package(), controls.into_iter().chain(pins.p).chain(pins.q));
}

/// Page 8, HCT types: each delay, typical and at most. MR to TC has no typical
/// one.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{CD74_4V5, Requirements, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::AT_85C_4V5;
    let typical = Timing {
        clock_to_tc: ns(18),
        clock_to_q: ns(16),
        te_to_tc: ns(13),
        reset_to_q: ns(21),
        ..Timing::MAX_85C_4V5
    };
    assert_eq!(of(CD74_4V5, Param::Typical, requirements), typical);
    assert_eq!(of(CD74_4V5, Param::Maximum, requirements), Timing::MAX_85C_4V5);
}
