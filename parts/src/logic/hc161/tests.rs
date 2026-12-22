//! Tests cite Texas Instruments' SN54HC161/SN74HC161 datasheet, SCLS297D, by
//! page, as it has no section numbers.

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

/// The bench's inputs.
#[derive(Clone, Copy)]
enum Pin {
    Clr,
    Clk,
    Load,
    Enp,
    Ent,
    Data(usize),
}

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    clr: DriverId,
    clk: DriverId,
    load: DriverId,
    enp: DriverId,
    ent: DriverId,
    data: [DriverId; 4],
}

impl Controls {
    fn driver(self, pin: Pin) -> DriverId {
        match pin {
            Pin::Clr => self.clr,
            Pin::Clk => self.clk,
            Pin::Load => self.load,
            Pin::Enp => self.enp,
            Pin::Ent => self.ent,
            Pin::Data(bit) => self.data[bit],
        }
    }
}

/// A 74HC161 with `timing`, its inputs driven from a bench: CLR, LOAD, ENP and
/// ENT high, CLK low and A to D low from the start.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        clr: net("CLR"),
        clk: net("CLK"),
        load: net("LOAD"),
        enp: net("ENP"),
        ent: net("ENT"),
        data: ["A", "B", "C", "D"].map(&mut net),
        q: ["QA", "QB", "QC", "QD"].map(&mut net),
        rco: net("RCO"),
    };
    let u1 = sim.add_component("U1", Some("74HC161"));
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
        clr: driver(pins.clr, Drive::High),
        clk: driver(pins.clk, Drive::Low),
        load: driver(pins.load, Drive::High),
        enp: driver(pins.enp, Drive::High),
        ent: driver(pins.ent, Drive::High),
        data: pins.data.map(|net| driver(net, Drive::Low)),
    };
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One clock pulse: CLK rises after `HALF`, and falls after another.
async fn pulse(cx: TaskCx, controls: Controls) {
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::Low);
}

/// Load `nibble`: drive A to D to it, and pulse CLK with LOAD low.
async fn load(cx: TaskCx, controls: Controls, nibble: u8) {
    for (bit, driver) in controls.data.into_iter().enumerate() {
        cx.drive(driver, level(nibble >> bit & 1 != 0));
    }
    cx.drive(controls.load, Drive::Low);
    pulse(cx, controls).await;
    cx.drive(controls.load, Drive::High);
}

/// What QA to QD show at `at`, bit 0 from QA, or `None` while any is not a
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
    Component { reference: "U1".into(), value: Some("74HC161".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until the counter is loaded or cleared, its outputs are driven to levels
/// nobody knows.
///
/// The datasheet does not say what the counter holds after power-up.
#[test]
fn nobody_knows_the_count_until_loaded_or_cleared() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for net in pins.q.into_iter().chain([pins.rco]) {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// With LOAD, ENP and ENT high, each rising edge of CLK counts up, from 15 back
/// to 0, after the delay from CLK.
///
/// Page 1: the 'HC161 devices are "4-bit binary counters", and CLK "triggers
/// the four flip-flops on the rising (positive-going) edge". Page 2: "Both ENP
/// and ENT must be high to count". Page 8, tpd from CLK to any Q at VCC = 4.5
/// V: 25 ns typical, 41 ns at most at 25 °C and 51 ns for the SN74HC161.
#[test]
fn each_rising_edge_counts_up() {
    for (timing, delay) in
        [(Timing::TYPICAL_4V5, 25), (Timing::MAX_25C_4V5, 41), (Timing::MAX_SN74_4V5, 51)]
    {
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
        // Count 1: QA rises. Count 2: QA falls.
        assert_eq!(sim.nets().history(pins.q[0])[2], (ns(300 + delay), Level::High));
        assert_eq!(sim.nets().history(pins.q[0])[3], (ns(500 + delay), Level::Low));
    }
}

/// While ENP or ENT is low, a rising edge of CLK leaves the count as it is.
///
/// Page 2: "Both ENP and ENT must be high to count".
#[test]
fn either_count_enable_low_holds() {
    for pin in [Pin::Enp, Pin::Ent] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            load(cx, controls, 5).await;
            cx.drive(controls.driver(pin), Drive::Low);
            pulse(cx, controls).await;
            pulse(cx, controls).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        assert_eq!(count(&sim, pins, Time::from_us(1)), Some(5));
    }
}

/// With LOAD low, a rising edge of CLK loads A to D, whatever ENP and ENT are.
///
/// Page 2: "setting up a low level at the load input disables the counter and
/// causes the outputs to agree with the setup data after the next clock pulse,
/// regardless of the levels of the enable inputs." Page 8: tpd from CLK to any
/// Q, 25 ns typical.
#[test]
fn load_low_loads_whatever_the_count_enables() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0xf).await;
        cx.drive(controls.enp, Drive::Low);
        cx.drive(controls.ent, Drive::Low);
        load(cx, controls, 0x6).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(count(&sim, pins, ns(299)), Some(0xf));
    assert_eq!(count(&sim, pins, Time::from_us(1)), Some(0x6));
    // The second load's edge is at 300 ns: QA falls, QB stays high.
    assert_eq!(last_change(&sim, pins.q[0]), (ns(325), Level::Low));
}

/// CLR low clears the counter at once, whatever CLK, LOAD and the enables do,
/// after the delays from CLR.
///
/// Page 2: "A low level at the clear (CLR) input sets all four of the flip-flop
/// outputs low, regardless of the levels of the CLK, load (LOAD), or enable
/// inputs." Page 8, tPHL at VCC = 4.5 V from CLR to any Q: 21 ns typical, 42 ns
/// at most at 25 °C and 53 ns for the SN74HC161. From CLR to RCO: 22 ns, 44 ns
/// and 55 ns.
#[test]
fn clear_acts_at_once() {
    let cases = [
        (Timing::TYPICAL_4V5, [21, 22]),
        (Timing::MAX_25C_4V5, [42, 44]),
        (Timing::MAX_SN74_4V5, [53, 55]),
    ];
    for (timing, [to_q, to_rco]) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            load(cx, controls, 0xf).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::Low);
            // A clock edge while CLR is low does nothing.
            pulse(cx, controls).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // CLR falls at 300 ns.
        for net in pins.q {
            assert_eq!(last_change(&sim, net), (ns(300 + to_q), Level::Low));
        }
        assert_eq!(last_change(&sim, pins.rco), (ns(300 + to_rco), Level::Low));
    }
}

/// RCO is high while ENT is high and the count is 15, and follows CLK and ENT
/// after their delays.
///
/// Page 2: "ENT is fed forward to enable RCO. Enabling RCO produces a
/// high-level pulse while the count is maximum (9 or 15 with QA high)". Page 8,
/// tpd at VCC = 4.5 V from CLK to RCO: 24 ns typical, 43 ns at most at 25 °C
/// and 54 ns for the SN74HC161. From ENT to RCO: 17 ns, 39 ns and 49 ns.
#[test]
fn rco_shows_a_count_of_15_while_ent_is_high() {
    let cases = [
        (Timing::TYPICAL_4V5, [24, 17]),
        (Timing::MAX_25C_4V5, [43, 39]),
        (Timing::MAX_SN74_4V5, [54, 49]),
    ];
    for (timing, [clock, ent]) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            // Load 14 at 100 ns, count to 15 at 300 ns.
            load(cx, controls, 14).await;
            pulse(cx, controls).await;
            // ENT low at 500 ns, and high again at 600 ns, ENP low to hold the
            // count.
            cx.drive(controls.enp, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.ent, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.ent, Drive::High);
            cx.drive(controls.enp, Drive::High);
            // Count to 0 at 700 ns.
            pulse(cx, controls).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        let rco = sim.nets().history(pins.rco).to_vec();
        let expected = [
            (ns(100 + clock), Level::Low),
            (ns(300 + clock), Level::High),
            (ns(500 + ent), Level::Low),
            (ns(600 + ent), Level::High),
            (ns(700 + clock), Level::Low),
        ];
        assert_eq!(rco[rco.len() - 5..], expected);
    }
}

/// A count that is partly unknown still counts: a bit whose carry in is known
/// stays known.
///
/// A data input driven to a level nobody knows is loaded as a bit nobody knows.
/// Page 3, logic diagram: each flip-flop toggles while every lower one is high.
#[test]
fn a_partly_unknown_count_counts_where_it_can() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        // Load 1 with B unknown: 0b00?1.
        cx.drive(controls.data[0], Drive::High);
        cx.drive(controls.data[1], Drive::Unknown);
        cx.drive(controls.load, Drive::Low);
        pulse(cx, controls).await;
        cx.drive(controls.load, Drive::High);
        pulse(cx, controls).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    let at = Time::from_us(1);
    let levels = pins.q.map(|net| sim.nets().level_at(net, at));
    // QA toggles to 0. QB and QC depend on B. QD's carry in is 0, as C was 0.
    assert_eq!(levels, [Level::Low, Level::Unknown, Level::Unknown, Level::Low]);
}

/// An input that floats when an edge samples it is a finding.
///
/// Page 6, note 3: "All unused inputs of the device must be held at VCC or GND
/// to ensure proper device operation."
#[test]
fn a_floating_input_at_a_clock_edge_is_a_finding() {
    let cases = [
        (Pin::Load, None, "LOAD", "LOAD"),
        (Pin::Enp, None, "ENP", "ENP"),
        (Pin::Ent, None, "ENT", "ENT"),
        (Pin::Data(2), Some(Drive::Low), "C", "C"),
    ];
    for (pin, load, net, by) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
        sim.drive(controls.driver(pin), Drive::HighZ);
        if let Some(drive) = load {
            sim.drive(controls.load, drive);
        }
        sim.build(controls.bench).spawn(move |cx| pulse(cx, controls));
        assert_eq!(
            sim.run_until(Time::from_us(1)),
            found(FindingKind::FloatingInput, net, HALF, by)
        );
    }
}

/// While CLR floats, nobody knows the count, and a clock edge then is a
/// finding.
///
/// Nobody knows whether CLR clears the counter. Page 6, note 3: inputs "must be
/// held at VCC or GND".
#[test]
fn a_floating_clr_loses_the_count() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 9).await;
        cx.drive(controls.clr, Drive::HighZ);
        cx.delay(HALF).await;
        assert_eq!(cx.level(pins.q[0]), Level::Unknown);
        cx.drive(controls.clk, Drive::High);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "CLR", ns(300), "CLR"));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 7, electrical characteristics: each output has a VOH while sourcing
/// current and a VOL while sinking it.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder,
                [clr, clk, load, enp, ent]: [NetId; 5],
                [qa, qb, qc, qd, rco]: [NetId; 5]| {
        let data = std::array::from_fn(|index| sim.add_net(format!("D{index}")));
        add(
            sim,
            Pins { clr, clk, load, enp, ent, data, q: [qa, qb, qc, qd], rco },
            Timing::TYPICAL_4V5,
        );
    };
    // CLR low, so that every output is driven low.
    let contenders = contenders(chip, [Drive::Low; 5]);
    assert_eq!(contenders, ["QA", "QB", "QC", "QD", "RCO"]);
}

// ---- timing requirements: page 7 ----

/// The edge every timing test clocks at.
const EDGE: Time = ns(300);

/// Drive the inputs of a bench with `timing` at the times given, in order of
/// time, until 2 us.
fn events_with(timing: Timing, events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(controls.driver(pin), drive);
        }
    });
    sim.run_until(Time::from_us(2))
}

/// Drive the inputs of a bench with typical timing, which asks what the chip
/// asks at 25 °C.
fn events(events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    events_with(Timing::TYPICAL_4V5, events)
}

/// A CLK pulse, high or low, or a CLR pulse, shorter than 16 ns at 25 °C or 20
/// ns for the SN74HC161, is a finding.
///
/// Page 7, timing requirements at VCC = 4.5 V: tw, CLK high or low and CLR low,
/// 16 ns at 25 °C and 20 ns for the SN74HC161.
#[test]
fn clock_and_clear_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    for (timing, width) in [(Timing::TYPICAL_4V5, 16), (Timing::MAX_SN74_4V5, 20)] {
        let high = |width| {
            events_with(timing, vec![(EDGE, Pin::Clk, High), (EDGE + ns(width), Pin::Clk, Low)])
        };
        assert_eq!(high(width), OK);
        assert_eq!(high(width - 1), found(kind, "CLK", EDGE + ns(width - 1), "CLK high"));
        // A low pulse between two edges far enough apart for the clock
        // frequency.
        let low = |width| {
            let fall = EDGE + ns(50);
            events_with(
                timing,
                vec![
                    (EDGE, Pin::Clk, High),
                    (fall, Pin::Clk, Low),
                    (fall + ns(width), Pin::Clk, High),
                ],
            )
        };
        assert_eq!(low(width), OK);
        let rise = EDGE + ns(50 + width - 1);
        assert_eq!(low(width - 1), found(kind, "CLK", rise, "CLK low"));
        let clear = |width| {
            events_with(timing, vec![(EDGE, Pin::Clr, Low), (EDGE + ns(width), Pin::Clr, High)])
        };
        assert_eq!(clear(width), OK);
        assert_eq!(clear(width - 1), found(kind, "CLR", EDGE + ns(width - 1), "CLR low"));
    }
}

/// At 25 °C, edges that clock the counter faster than 31 MHz are a finding,
/// though each pulse lasts 16 ns.
///
/// Page 7, timing requirements at VCC = 4.5 V and 25 °C: fclock at most 31 MHz,
/// tw for CLK high or low 16 ns. Two pulses of 16 ns make 31.25 MHz.
#[test]
fn the_clock_must_not_be_too_fast() {
    use Drive::{High, Low};
    let clock = |low| {
        let fall = EDGE + ns(16);
        events(vec![
            (EDGE, Pin::Clk, High),
            (fall, Pin::Clk, Low),
            (fall + ns(low), Pin::Clk, High),
        ])
    };
    assert_eq!(clock(17), OK);
    let by = "CLK frequency";
    assert_eq!(clock(16), found(FindingKind::ClockFrequency, "CLK", EDGE + ns(32), by));
}

/// A to D must be steady 30 ns before an edge that loads, and may change around
/// one that does not.
///
/// Page 7, timing requirements at VCC = 4.5 V and 25 °C: tsu, A, B, C, or D, 30
/// ns. th, all synchronous inputs after CLK↑, 0 ns.
#[test]
fn data_must_be_steady_before_a_loading_edge() {
    use Drive::{High, Low};
    let loading =
        |at| events(vec![(HALF, Pin::Load, Low), (EDGE, Pin::Clk, High), (at, Pin::Data(1), High)]);
    assert_eq!(loading(EDGE - ns(30)), OK);
    let by = "B before CLK↑";
    assert_eq!(loading(EDGE - ns(29)), found(FindingKind::SetupTime, "B", EDGE, by));
    assert_eq!(loading(EDGE + ns(1)), OK);
    let counting = |at| events(vec![(EDGE, Pin::Clk, High), (at, Pin::Data(1), High)]);
    assert_eq!(counting(EDGE - ns(1)), OK);
}

/// ENP and ENT must be steady 34 ns before an edge with LOAD high, and may
/// change around one that loads.
///
/// Page 7, timing requirements at VCC = 4.5 V and 25 °C: tsu, ENP, ENT, 34 ns.
/// th, 0 ns. Page 2: a load is "regardless of the levels of the enable inputs".
#[test]
fn the_count_enables_must_be_steady_before_a_counting_edge() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    let cases = [(Pin::Enp, "ENP", "ENP before CLK↑"), (Pin::Ent, "ENT", "ENT before CLK↑")];
    for (pin, name, before) in cases {
        let counting = |at| events(vec![(EDGE, Pin::Clk, High), (at, pin, Low)]);
        assert_eq!(counting(EDGE - ns(34)), OK);
        assert_eq!(counting(EDGE - ns(33)), found(setup, name, EDGE, before));
        assert_eq!(counting(EDGE + ns(1)), OK);
        let loading =
            |at| events(vec![(HALF, Pin::Load, Low), (EDGE, Pin::Clk, High), (at, pin, Low)]);
        assert_eq!(loading(EDGE - ns(1)), OK);
    }
}

/// LOAD must be steady 27 ns before every edge, either way.
///
/// Page 7, timing requirements at VCC = 4.5 V and 25 °C: tsu, LOAD low, 27 ns.
/// th, 0 ns. The table gives no setup time for LOAD returning high, but page 2
/// says that whether the counter loads or counts "is dictated solely by the
/// conditions meeting the stable setup and hold times", so the model asks the
/// same of it.
#[test]
fn load_must_be_steady_before_every_edge() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    let by = "LOAD before CLK↑";
    let load = |at, drive| events(vec![(EDGE, Pin::Clk, High), (at, Pin::Load, drive)]);
    assert_eq!(load(EDGE - ns(27), Low), OK);
    assert_eq!(load(EDGE - ns(26), Low), found(setup, "LOAD", EDGE, by));
    assert_eq!(load(EDGE + ns(1), Low), OK);
    let release =
        |at| events(vec![(HALF, Pin::Load, Low), (at, Pin::Load, High), (EDGE, Pin::Clk, High)]);
    assert_eq!(release(EDGE - ns(27)), OK);
    assert_eq!(release(EDGE - ns(26)), found(setup, "LOAD", EDGE, by));
}

/// CLR that returns high less than 25 ns before CLK rises is a finding.
///
/// Page 7, timing requirements at VCC = 4.5 V and 25 °C: tsu, CLR inactive, 25
/// ns.
#[test]
fn clr_must_be_inactive_before_the_clock_edge() {
    use Drive::{High, Low};
    let clear = |release| {
        events(vec![(HALF, Pin::Clr, Low), (release, Pin::Clr, High), (EDGE, Pin::Clk, High)])
    };
    assert_eq!(clear(EDGE - ns(25)), OK);
    let by = "CLR inactive before CLK↑";
    assert_eq!(clear(EDGE - ns(24)), found(FindingKind::SetupTime, "CLR", EDGE, by));
}

/// At 2 V, the SN74HC161 asks for longer pulses and set-up times.
///
/// Page 7, the SN74HC161 at VCC = 2 V: tw, CLK high or low and CLR low, 100 ns.
/// tsu, A to D 190 ns, LOAD low 170 ns, ENP and ENT 215 ns, CLR inactive 155
/// ns.
#[test]
fn at_2_v_the_sn74hc161_asks_for_more() {
    use Drive::{High, Low};
    use FindingKind::{PulseDuration, SetupTime};

    let timing = Timing { requirements: super::Requirements::SN74_2V, ..Timing::MAX_SN74_4V5 };
    let edge = ns(1000);
    let pulse = |pin, first, then, width| {
        events_with(timing, vec![(edge, pin, first), (edge + ns(width), pin, then)])
    };
    assert_eq!(pulse(Pin::Clk, High, Low, 100), OK);
    let at = edge + ns(99);
    assert_eq!(pulse(Pin::Clk, High, Low, 99), found(PulseDuration, "CLK", at, "CLK high"));
    assert_eq!(pulse(Pin::Clr, Low, High, 100), OK);
    assert_eq!(pulse(Pin::Clr, Low, High, 99), found(PulseDuration, "CLR", at, "CLR low"));

    let before = |held: Option<Pin>, pin, drive, gap| {
        let mut events = vec![(edge - ns(gap), pin, drive), (edge, Pin::Clk, High)];
        events.extend(held.map(|pin| (HALF, pin, Low)));
        events_with(timing, events)
    };
    let cases = [
        (Some(Pin::Load), Pin::Data(1), High, 190, "B", "B before CLK↑"),
        (None, Pin::Load, Low, 170, "LOAD", "LOAD before CLK↑"),
        (None, Pin::Enp, Low, 215, "ENP", "ENP before CLK↑"),
        (None, Pin::Ent, Low, 215, "ENT", "ENT before CLK↑"),
        (Some(Pin::Clr), Pin::Clr, High, 155, "CLR", "CLR inactive before CLK↑"),
    ];
    for (held, pin, drive, limit, net, by) in cases {
        assert_eq!(before(held, pin, drive, limit), OK, "{by}");
        assert_eq!(before(held, pin, drive, limit - 1), found(SetupTime, net, edge, by));
    }
}

/// The SN74HC161's D, N, NS and PW packages put CLR and CLK on pins 1 and 2, A
/// to D on 3 to 6, ENP on 7, LOAD on 9, ENT on 10, QD to QA on 11 to 14 and RCO
/// on 15, with GND on 8 and VCC on 16.
///
/// Page 1, the SN74HC161's D, N, NS or PW package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC161, pinout};

    let wiring = SN74HC161.wiring(package_nets(SN74HC161.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    let controls = [pins.clr, pins.clk, pins.load, pins.enp, pins.ent, pins.rco];
    assert_eq!(controls.map(pin_number), [1, 2, 9, 7, 10, 15]);
    assert_eq!(pins.data.map(pin_number), [3, 4, 5, 6]);
    assert_eq!(pins.q.map(pin_number), [14, 13, 12, 11]);
    check_pinout(SN74HC161.package(), controls.into_iter().chain(pins.data).chain(pins.q));
}

/// Page 8: each delay at 2 V and at 4.5 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{Requirements, SN74_2V, SN74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::SN74_4V5;
    let typical = Timing { requirements, ..Timing::TYPICAL_4V5 };
    assert_eq!(of(SN74_4V5, Param::Typical, requirements), typical);
    assert_eq!(of(SN74_4V5, Param::Maximum, requirements), Timing::MAX_SN74_4V5);

    let requirements = Requirements::SN74_2V;
    let typical = Timing {
        clock_to_rco: ns(83),
        clock_to_q: ns(80),
        ent_to_rco: ns(62),
        clear_to_q: ns(105),
        clear_to_rco: ns(110),
        requirements,
    };
    assert_eq!(of(SN74_2V, Param::Typical, requirements), typical);
    let maximum = Timing {
        clock_to_rco: ns(270),
        clock_to_q: ns(255),
        ent_to_rco: ns(245),
        clear_to_q: ns(265),
        clear_to_rco: ns(275),
        requirements,
    };
    assert_eq!(of(SN74_2V, Param::Maximum, requirements), maximum);
}
