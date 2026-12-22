//! Tests cite Texas Instruments' SN74LS173A datasheet, SDLS067A, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_logic::testing::contenders;
use std::future::Future;

use super::{Pins, Timing, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay on
/// pages 7 and 8.
const HALF: Time = ns(100);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    m: DriverId,
    n: DriverId,
    g1: DriverId,
    g2: DriverId,
    clk: DriverId,
    clr: DriverId,
    d: [DriverId; 4],
}

/// A 74LS173 with `timing`, its inputs driven from a bench: CLR, CLK, G1, G2, M
/// and N low from the start, and every D as `d` gives, bit 0 on 1D.
fn bench(sim: &mut Sim, timing: Timing, d: u8, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: String| sim.add_net(name);
    let pins = Pins {
        m: net("M".into()),
        n: net("N".into()),
        g1: net("G1".into()),
        g2: net("G2".into()),
        clk: net("CLK".into()),
        clr: net("CLR".into()),
        d: std::array::from_fn(|index| net(format!("{}D", index + 1))),
        q: std::array::from_fn(|index| net(format!("{}Q", index + 1))),
    };
    let u1 = sim.add_component("U1", Some("74LS173"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
        driver
    };
    let controls = Controls {
        bench,
        m: driver(pins.m),
        n: driver(pins.n),
        g1: driver(pins.g1),
        g2: driver(pins.g2),
        clk: driver(pins.clk),
        clr: driver(pins.clr),
        d: pins.d.map(driver),
    };
    for (bit, driver) in controls.d.into_iter().enumerate() {
        sim.drive(driver, level(d >> bit & 1 != 0));
    }
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive every D to `nibble`, bit 0 on 1D.
fn set_d(cx: TaskCx, controls: Controls, nibble: u8) {
    for (bit, driver) in controls.d.into_iter().enumerate() {
        cx.drive(driver, level(nibble >> bit & 1 != 0));
    }
}

/// Clock `nibble` in: set D, raise CLK after `HALF`, and lower it after
/// another.
async fn clock_in(cx: TaskCx, controls: Controls, nibble: u8) {
    set_d(cx, controls, nibble);
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::Low);
}

/// What Q shows at `at`, bit 0 from 1Q, or `None` while any is not a plain 0 or
/// 1.
fn shown(sim: &Sim, pins: Pins, at: Time) -> Option<u8> {
    pins.q.iter().enumerate().try_fold(0, |nibble, (bit, &net)| {
        Some(nibble | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// When Q of `bit` last changed, and to what.
fn last_change(sim: &Sim, pins: Pins, bit: usize) -> (Time, Level) {
    *sim.nets().history(pins.q[bit]).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74LS173".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until the flip-flops are loaded or cleared, every enabled Q is driven to a
/// level nobody knows.
///
/// The datasheet does not say what the flip-flops hold after power-up.
#[test]
fn nobody_knows_what_the_flip_flops_hold_until_loaded_or_cleared() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0x5, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for net in pins.q {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// On a rising edge of CLK while G1 and G2 are low, each Q takes its D, after
/// the delays from CLK.
///
/// Page 2, function table: with CLR low, on CLK ↑ with G1 and G2 low, Q takes
/// D. Page 8, switching characteristics of the SN74LS173A at VCC = 5 V and 25
/// °C, from the clock input: tPLH 17 ns typical and 25 ns at most, tPHL 22 ns
/// and 30 ns.
#[test]
fn the_rising_clock_edge_loads_d_while_both_data_enables_are_low() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [17, 22]), (Timing::MAX_5V, [25, 30])] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0xa).await;
            clock_in(cx, controls, 0x5).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // The first edge, at 100 ns, loads 0xa. The second, at 300 ns, loads
        // 0x5.
        assert_eq!(shown(&sim, pins, ns(299)), Some(0xa));
        assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0x5));
        assert_eq!(last_change(&sim, pins, 0), (ns(300 + rise), Level::High));
        assert_eq!(last_change(&sim, pins, 1), (ns(300 + fall), Level::Low));
    }
}

/// While G1 or G2 is high, a rising edge of CLK leaves the flip-flops as they
/// are.
///
/// Page 2, function table: with CLR low, on CLK ↑ with G1 high or G2 high, Q is
/// Q0.
#[test]
fn either_data_enable_high_holds() {
    for g in [0, 1] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0x3).await;
            cx.drive([controls.g1, controls.g2][g], Drive::High);
            clock_in(cx, controls, 0xc).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0x3));
    }
}

/// While CLK is high or low, D has no effect on Q.
///
/// Page 2, function table: with CLR low and CLK low, Q is Q0. It lists no other
/// level of CLK that loads.
#[test]
fn d_has_no_effect_between_rising_edges() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clock_in(cx, controls, 0x3).await;
        cx.delay(HALF).await;
        set_d(cx, controls, 0xc);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::High);
        cx.delay(HALF).await;
        set_d(cx, controls, 0x6);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::Low);
        cx.delay(HALF).await;
        set_d(cx, controls, 0x9);
    });
    assert_eq!(sim.run_until(Time::from_us(2)), OK);
    // 0x3 at 100 ns. 0xc at 400 ns. Nothing after.
    assert_eq!(shown(&sim, pins, ns(399)), Some(0x3));
    assert_eq!(shown(&sim, pins, Time::from_us(2)), Some(0xc));
}

/// CLR high clears every flip-flop at once, whatever CLK, G1, G2 and D do,
/// after the delay from clear.
///
/// Page 2, function table: with CLR high, Q is low, the other inputs don't
/// care. Page 8, switching characteristics of the SN74LS173A at VCC = 5 V and
/// 25 °C, from the clear input: tPHL 26 ns typical and 35 ns at most.
#[test]
fn clear_acts_at_once() {
    for (timing, delay) in [(Timing::TYPICAL_5V, 26), (Timing::MAX_5V, 35)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0xf).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::High);
            // A clock edge while CLR is high does nothing.
            cx.delay(HALF).await;
            cx.drive(controls.clk, Drive::High);
            cx.delay(HALF).await;
            cx.drive(controls.clk, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::Low);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // CLR rises at 300 ns.
        assert_eq!(shown(&sim, pins, ns(299)), Some(0xf));
        for bit in 0..4 {
            assert_eq!(last_change(&sim, pins, bit), (ns(300 + delay), Level::Low));
        }
    }
}

/// Power-up with CLR high clears the flip-flops.
///
/// Page 2, function table: with CLR high, Q is low.
#[test]
fn power_up_with_clr_high_clears() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0xf, rails);
    sim.drive(controls.clr, Drive::High);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0));
}

/// While M or N is high, the outputs are in the high-impedance state, and the
/// flip-flops still load.
///
/// Page 2, below the function table: "When either M or N (or both) is (are)
/// high, the output is disabled to the high-impedance state; however,
/// sequential operation of the flip-flops is not affected."
#[test]
fn m_or_n_high_disables_the_outputs_but_not_the_flip_flops() {
    for control in [0, 1] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0x3).await;
            let control = [controls.m, controls.n][control];
            cx.drive(control, Drive::High);
            clock_in(cx, controls, 0x9).await;
            cx.delay(HALF).await;
            cx.drive(control, Drive::Low);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        for net in pins.q {
            assert_eq!(sim.nets().level_at(net, ns(350)), Level::Floating);
        }
        assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0x9));
    }
}

/// The outputs follow M and N after the enable and disable times.
///
/// Page 8, switching characteristics of the SN74LS173A at VCC = 5 V and 25 °C:
/// tPZH 15 ns typical and 23 ns at most, tPZL 18 ns and 27 ns, tPHZ 11 ns and
/// 20 ns, tPLZ 11 ns and 17 ns.
#[test]
fn the_outputs_follow_m_and_n_after_their_delays() {
    for (timing, [pzh, pzl, phz, plz]) in
        [(Timing::TYPICAL_5V, [15, 18, 11, 11]), (Timing::MAX_5V, [23, 27, 20, 17])]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            // 1Q holds 1, 2Q holds 0.
            clock_in(cx, controls, 0x1).await;
            cx.delay(HALF).await;
            cx.drive(controls.m, Drive::High);
            cx.delay(HALF).await;
            cx.drive(controls.m, Drive::Low);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // M rises at 300 ns and falls at 400 ns.
        let history = |bit: usize| sim.nets().history(pins.q[bit]).to_vec();
        let one = history(0);
        let zero = history(1);
        assert_eq!(
            one[one.len() - 2..],
            [(ns(300 + phz), Level::Floating), (ns(400 + pzh), Level::High)]
        );
        assert_eq!(
            zero[zero.len() - 2..],
            [(ns(300 + plz), Level::Floating), (ns(400 + pzl), Level::Low)]
        );
    }
}

/// While M or N floats, and the other is low, the outputs are driven to a level
/// nobody knows.
///
/// Nobody knows whether they are enabled. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_output_control_drives_unknown_levels() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.n, Drive::HighZ);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for net in pins.q {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// A D driven to a level nobody knows is loaded as a bit nobody knows.
#[test]
fn an_unknown_d_is_loaded_as_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.d[2], Drive::Unknown);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for (bit, net) in pins.q.into_iter().enumerate() {
        let expected = if bit == 2 { Level::Unknown } else { Level::Low };
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), expected);
    }
}

/// A D, G1 or G2 that floats at a clock edge is a finding.
///
/// Page 7 gives an input a level only below 0.8 V or above 2 V. A TTL input
/// left open tends to read high, but the datasheet does not say so.
#[test]
fn a_floating_input_at_a_clock_edge_is_a_finding() {
    let pick = [(Pin::D4, "4D", "4D"), (Pin::G1, "G1", "G1"), (Pin::G2, "G2", "G2")];
    for (pin, net, by) in pick {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
        sim.drive(pin.driver(controls), Drive::HighZ);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(HALF).await;
            cx.drive(controls.clk, Drive::High);
        });
        assert_eq!(
            sim.run_until(Time::from_us(1)),
            found(FindingKind::FloatingInput, net, HALF, by)
        );
    }
}

/// While CLR floats, nobody knows what the flip-flops hold, and a clock edge
/// then is a finding.
///
/// Nobody knows whether CLR clears them. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_clr_loses_the_flip_flops() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clock_in(cx, controls, 0x9).await;
        cx.delay(HALF).await;
        cx.drive(controls.clr, Drive::HighZ);
        cx.delay(HALF).await;
        assert_eq!(cx.level(pins.q[0]), Level::Unknown);
        cx.drive(controls.clk, Drive::High);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "CLR", ns(400), "CLR"));
}

/// Another driver on an enabled output is a contention, as the outputs drive
/// both levels.
///
/// Page 4, schematics of inputs and outputs: each output of the 'LS173A is a
/// totem pole, which drives high and low.
#[test]
fn another_driver_on_an_enabled_output_is_a_contention() {
    let chip = |sim: &mut Builder, [m, n, g1, g2, clk, clr]: [NetId; 6], q: [NetId; 4]| {
        let d = std::array::from_fn(|index| sim.add_net(format!("{}D", index + 1)));
        add(sim, Pins { m, n, g1, g2, clk, clr, d, q }, Timing::TYPICAL_5V);
    };
    // CLR high, so that the outputs are driven low.
    let drives = [Drive::Low, Drive::Low, Drive::Low, Drive::Low, Drive::Low, Drive::High];
    let contenders = contenders(chip, drives);
    assert_eq!(contenders, std::array::from_fn(|q| format!("{}Q", q + 1)));
}

// ---- timing requirements: page 7 ----

/// The edge every timing test clocks at.
const EDGE: Time = ns(300);

/// Run a script against a bench with `timing`, every D low, until 2 us.
fn run_bench<F>(
    timing: Timing,
    script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static,
) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, 0, rails);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(2))
}

/// The bench's inputs that tests pick.
#[derive(Clone, Copy)]
enum Pin {
    Clr,
    Clk,
    G1,
    G2,
    D2,
    D4,
}

impl Pin {
    fn driver(self, controls: Controls) -> DriverId {
        match self {
            Pin::Clr => controls.clr,
            Pin::Clk => controls.clk,
            Pin::G1 => controls.g1,
            Pin::G2 => controls.g2,
            Pin::D2 => controls.d[1],
            Pin::D4 => controls.d[3],
        }
    }
}

/// Drive the bench's inputs at the times given, in order of time.
fn events(timing: Timing, events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run_bench(timing, move |cx, controls| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(pin.driver(controls), drive);
        }
    })
}

/// A CLK pulse, high or low, or a CLR pulse, shorter than 25 ns is a finding.
///
/// Page 7, timing requirements of the SN74LS173A: tw, pulse duration of CLK or
/// CLR, 25 ns at least.
#[test]
fn clock_and_clear_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    let high = |width| {
        events(Timing::TYPICAL_5V, vec![(EDGE, Pin::Clk, High), (EDGE + ns(width), Pin::Clk, Low)])
    };
    assert_eq!(high(25), OK);
    assert_eq!(high(24), found(kind, "CLK", EDGE + ns(24), "CLK high"));
    let low = |width| {
        let fall = EDGE + ns(50);
        let script =
            vec![(EDGE, Pin::Clk, High), (fall, Pin::Clk, Low), (fall + ns(width), Pin::Clk, High)];
        events(Timing::TYPICAL_5V, script)
    };
    assert_eq!(low(25), OK);
    assert_eq!(low(24), found(kind, "CLK", EDGE + ns(74), "CLK low"));
    let clear = |width| {
        events(Timing::TYPICAL_5V, vec![(EDGE, Pin::Clr, High), (EDGE + ns(width), Pin::Clr, Low)])
    };
    assert_eq!(clear(25), OK);
    assert_eq!(clear(24), found(kind, "CLR", EDGE + ns(24), "CLR high"));
}

/// D that changes less than 17 ns before a loading edge of CLK, or less than 3
/// ns after, is a finding.
///
/// Page 7, timing requirements of the SN74LS173A: tsu, data, 17 ns. th, data, 3
/// ns.
#[test]
fn d_must_be_steady_around_a_loading_edge() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let d = |at| {
        events(Timing::TYPICAL_5V, vec![(EDGE, Pin::Clk, Drive::High), (at, Pin::D2, Drive::High)])
    };
    assert_eq!(d(EDGE - ns(17)), OK);
    let by = "2D before CLK↑";
    assert_eq!(d(EDGE - ns(16)), found(setup, "2D", EDGE, by));
    assert_eq!(d(EDGE), found(setup, "2D", EDGE, by));
    let by = "2D after CLK↑";
    assert_eq!(d(EDGE + ns(2)), found(hold, "2D", EDGE + ns(2), by));
    assert_eq!(d(EDGE + ns(3)), OK);
}

/// D may change at any time around an edge that does not load it.
///
/// Page 2, function table: with G1 or G2 high, D is X.
#[test]
fn d_may_change_around_an_edge_that_does_not_load() {
    use Drive::High;
    let d = |at| {
        events(
            Timing::TYPICAL_5V,
            vec![(HALF, Pin::G1, High), (EDGE, Pin::Clk, High), (at, Pin::D2, High)],
        )
    };
    assert_eq!(d(EDGE), OK);
    assert_eq!(d(EDGE + ns(1)), OK);
}

/// G1 or G2 that changes less than 35 ns before CLK rises is a finding. A
/// change at the edge itself misses the setup time, as the hold time is 0 ns.
///
/// Page 7, timing requirements of the SN74LS173A: tsu, data enable, 35 ns. th,
/// data enable, 0 ns.
#[test]
fn the_data_enables_must_be_steady_before_the_clock_edge() {
    let kind = FindingKind::SetupTime;
    let by = "G1 before CLK↑";
    let g = |at| {
        events(Timing::TYPICAL_5V, vec![(EDGE, Pin::Clk, Drive::High), (at, Pin::G1, Drive::High)])
    };
    assert_eq!(g(EDGE - ns(35)), OK);
    assert_eq!(g(EDGE - ns(34)), found(kind, "G1", EDGE, by));
    assert_eq!(g(EDGE), found(kind, "G1", EDGE, by));
    assert_eq!(g(EDGE + ns(1)), OK);
}

/// CLR that returns low less than 10 ns before CLK rises is a finding.
///
/// Page 7, timing requirements of the SN74LS173A: tsu, CLR (inactive state), 10
/// ns.
#[test]
fn clr_must_be_inactive_before_the_clock_edge() {
    use Drive::{High, Low};
    let clear = |release| {
        events(
            Timing::TYPICAL_5V,
            vec![(HALF, Pin::Clr, High), (release, Pin::Clr, Low), (EDGE, Pin::Clk, High)],
        )
    };
    assert_eq!(clear(EDGE - ns(10)), OK);
    let by = "CLR inactive before CLK↑";
    assert_eq!(clear(EDGE - ns(9)), found(FindingKind::SetupTime, "CLR", EDGE, by));
}

/// The SN74LS173A's D and N packages put M and N on pins 1 and 2, 1Q to 4Q on 3
/// to 6, CLK on 7, G1 and G2 on 9 and 10, 4D to 1D on 11 to 14 and CLR on 15,
/// with GND on 8 and VCC on 16.
///
/// SDLS067A page 1, the SN74LS173A's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS173A, pinout};

    let wiring = SN74LS173A.wiring(package_nets(SN74LS173A.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    let controls = [pins.m, pins.n, pins.g1, pins.g2, pins.clk, pins.clr];
    assert_eq!(controls.map(pin_number), [1, 2, 9, 10, 7, 15]);
    assert_eq!(pins.d.map(pin_number), [14, 13, 12, 11]);
    assert_eq!(pins.q.map(pin_number), [3, 4, 5, 6]);
    check_pinout(SN74LS173A.package(), controls.into_iter().chain(pins.d).chain(pins.q));
}

/// Page 8: each delay, typical and at most.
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
    let requirements = Requirements::SN74LS173A;
    let typical = of(TABLE, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_5V });
    assert_eq!(of(TABLE, Param::Maximum, requirements), Timing::MAX_5V);
}
