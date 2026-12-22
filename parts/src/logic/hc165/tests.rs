//! Tests cite Texas Instruments' SNx4HC165 datasheet, SCLS116 rev H.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use std::future::Future;

use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{Pins, Timing, add};
use microsim_logic::testing::contender;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum pulse
/// duration, set-up time and hold time in section 6.11.
const HALF: Time = ns(100);

/// The drivers a bench, standing in for a microcontroller and switches,
/// holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    sh_ld: DriverId,
    clk: DriverId,
    clk_inh: DriverId,
    ser: DriverId,
    data: [DriverId; 8],
}

/// Nets for one chip, named with `prefix`.
fn pins(sim: &mut Sim, prefix: &str) -> Pins {
    let mut net = |name: &str| sim.add_net(format!("{prefix}{name}"));
    Pins {
        sh_ld: net("SH/LD"),
        clk: net("CLK"),
        clk_inh: net("CLK_INH"),
        ser: net("SER"),
        data: ["A", "B", "C", "D", "E", "F", "G", "H"].map(&mut net),
        qh: net("QH"),
        qh_bar: net("QH_BAR"),
    }
}

/// Drivers on the inputs of a chip: SH/LD high, CLK and CLK INH low from
/// the start. SER and A to H float.
fn controls(sim: &mut Sim, bench: ComponentId, pins: &Pins) -> Controls {
    let mut b = sim.build(bench);
    let controls = Controls {
        bench,
        sh_ld: b.add_driver(pins.sh_ld, Electrical::PLACEHOLDER),
        clk: b.add_driver(pins.clk, Electrical::PLACEHOLDER),
        clk_inh: b.add_driver(pins.clk_inh, Electrical::PLACEHOLDER),
        ser: b.add_driver(pins.ser, Electrical::PLACEHOLDER),
        data: pins.data.map(|net| b.add_driver(net, Electrical::PLACEHOLDER)),
    };
    sim.drive(controls.sh_ld, Drive::High);
    sim.drive(controls.clk, Drive::Low);
    sim.drive(controls.clk_inh, Drive::Low);
    controls
}

/// One 74HC165 with `timing`, its inputs driven from a bench.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins) {
    let pins = pins(sim, "");
    let u1 = sim.add_component("U1", Some("74HC165"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    (controls(sim, bench, &pins), pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Set A to H to `byte`, bit 0 on A, and pulse SH/LD low to load it.
async fn load(cx: TaskCx, controls: Controls, byte: u8) {
    for (bit, driver) in controls.data.into_iter().enumerate() {
        cx.drive(driver, level(byte >> bit & 1 != 0));
    }
    cx.delay(HALF).await;
    cx.drive(controls.sh_ld, Drive::Low);
    cx.delay(HALF).await;
    cx.drive(controls.sh_ld, Drive::High);
    cx.delay(HALF).await;
}

/// One clock pulse: rises now, falls after `HALF`, returns after another.
async fn pulse(cx: TaskCx, clock: DriverId) {
    cx.drive(clock, Drive::High);
    cx.delay(HALF).await;
    cx.drive(clock, Drive::Low);
    cx.delay(HALF).await;
}

/// Read `bits` bits from QH, one before each clock pulse, the first into
/// the top bit.
async fn read(cx: TaskCx, controls: Controls, qh: NetId, bits: u32) -> u32 {
    let mut word = 0;
    for _ in 0..bits {
        word = word << 1 | u32::from(cx.level(qh) == Level::High);
        pulse(cx, controls.clk).await;
    }
    word
}

fn history(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).to_vec()
}

/// QH and QH̄ are driven from power-up, to levels nobody knows.
///
/// The datasheet does not say what the register holds after power-up.
#[test]
fn nobody_knows_what_the_register_holds_after_power_up() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    for net in [pins.qh, pins.qh_bar] {
        assert_eq!(history(&sim, net), [(Time::ZERO, Level::Unknown)]);
    }
}

/// A loaded byte shifts out of QH from H to A, with QH̄ its complement.
///
/// Table 1: SH/LD low loads A to H. With SH/LD high, a rising CLK shifts
/// towards QH, so H comes out first, then G and on to A, as in figure 4. QH̄ is
/// the complement.
#[test]
fn a_loaded_byte_shifts_out_from_h_to_a() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0b1010_0110).await;
        let first = cx.level(pins.qh_bar);
        (first, read(cx, controls, pins.qh, 8).await)
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    // Before the first clock, QH̄ shows the complement of H.
    assert_eq!(sim.take_result(&task).unwrap(), (Level::Low, 0b1010_0110));
}

/// A shift moves SER into the first stage, and after eight clocks it comes out
/// of QH.
///
/// Table 1, footnote 1: "Data at SER is shifted into the first register".
#[test]
fn ser_shifts_into_stage_a() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0).await;
        for bit in [true, false, true, true, false, false, false, false] {
            cx.drive(controls.ser, level(bit));
            cx.delay(HALF).await;
            pulse(cx, controls.clk).await;
        }
        read(cx, controls, pins.qh, 4).await
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), 0b1011);
}

/// Two chips, QH of one into SER of the next, read 16 inputs on the same three
/// pins.
///
/// Section 9.1: chips cascade "by connecting output of the cascaded shift
/// register QH to serial input SER".
#[test]
fn two_chips_cascade_into_sixteen_bits() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (first, second) = (pins(&mut sim, "1"), pins(&mut sim, "2"));
    let second = Pins { sh_ld: first.sh_ld, clk: first.clk, clk_inh: first.clk_inh, ..second };
    let second = Pins { ser: first.qh, ..second };
    let u1 = sim.add_component("U1", Some("74HC165"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), first, Timing::TYPICAL_4V5);
    let u2 = sim.add_component("U2", Some("74HC165"));
    sim.set_rails(u2, rails);
    add(&mut sim.build(u2), second, Timing::TYPICAL_4V5);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = controls(&mut sim, bench, &first);
    sim.drive(controls.ser, Drive::Low);
    let data = second.data.map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER));
    for (bit, driver) in data.into_iter().enumerate() {
        sim.drive(driver, level(0xc3 >> bit & 1 != 0));
    }
    let task = sim.build(bench).spawn(move |cx| async move {
        load(cx, controls, 0x5a).await;
        read(cx, controls, second.qh, 16).await
    });
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    // The second chip's H first, then down to the first chip's A.
    assert_eq!(sim.take_result(&task).unwrap(), 0xc35a);
}

/// While SH/LD is low, the register follows A to H without waiting for a clock.
///
/// Section 8.1: the device "loads all the 8 bits simultaneously through
/// parallel load input when SH/LD is low". Section 8.3: "parallel data is
/// loaded irrespective of clock signals". Section 6.8: tpd, SH/LD to QH, 20 ns,
/// and H to QH, 15 ns, typical at 4.5 V.
#[test]
fn while_sh_ld_is_low_the_register_follows_the_inputs() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    for driver in controls.data {
        sim.drive(driver, Drive::High);
    }
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.sh_ld, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(controls.data[7], Drive::Low);
        cx.delay(HALF).await;
        // Changes to the other inputs do not reach QH.
        cx.drive(controls.data[6], Drive::Low);
        cx.delay(HALF).await;
        cx.drive(controls.sh_ld, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let (load, h) = (HALF, HALF * 2);
    let expected =
        |first, then| [(Time::ZERO, Level::Unknown), (load + ns(20), first), (h + ns(15), then)];
    assert_eq!(history(&sim, pins.qh), expected(Level::High, Level::Low));
    assert_eq!(history(&sim, pins.qh_bar), expected(Level::Low, Level::High));
}

/// While SH/LD is low, the clock inputs are ignored.
///
/// Section 8.1: "If SH/LD is low clock inputs are ignored." Table 1: with SH/LD
/// low, CLK and CLK INH don't care.
#[test]
fn the_clock_does_nothing_while_sh_ld_is_low() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    for driver in controls.data {
        sim.drive(driver, Drive::High);
    }
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.sh_ld, Drive::Low);
        cx.delay(HALF).await;
        pulse(cx, controls.clk).await;
        pulse(cx, controls.clk_inh).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let loaded = HALF + ns(20);
    assert_eq!(history(&sim, pins.qh), [(Time::ZERO, Level::Unknown), (loaded, Level::High)]);
}

/// While CLK INH is high, CLK changes nothing, and while CLK is high, CLK INH
/// changes nothing.
///
/// Table 1: with CLK INH high, or with CLK high, there is no change. A rising
/// CLK INH while CLK is low shifts, so the bench raises it while CLK is high.
#[test]
fn clk_inh_high_inhibits_the_clock() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        // H and G are high, F low: QH shows whether the register shifted
        // more than once.
        load(cx, controls, 0b1100_0000).await;
        cx.drive(controls.clk, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.clk_inh, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::Low);
        cx.delay(HALF).await;
        pulse(cx, controls.clk).await;
        pulse(cx, controls.clk).await;
        // CLK INH falls and rises again while CLK is high.
        cx.drive(controls.clk, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.clk_inh, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(controls.clk_inh, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::Low);
        cx.delay(HALF).await;
        cx.level(pins.qh)
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), Level::High);
}

/// A rising CLK INH while CLK is low shifts, as CLK and CLK INH are
/// interchangeable.
///
/// Table 1: with CLK low, CLK INH↑ shifts. Section 8.1: "CLK and CLK INH
/// functions are interchangeable."
#[test]
fn a_rising_clk_inh_shifts_while_clk_is_low() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0b1100_0000).await;
        let shifted = cx.now();
        pulse(cx, controls.clk_inh).await;
        pulse(cx, controls.clk_inh).await;
        shifted
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let shifted = sim.take_result(&task).unwrap();
    assert_eq!(
        history(&sim, pins.qh),
        [
            (Time::ZERO, Level::Unknown),
            (HALF + ns(20), Level::High),
            (shifted + HALF * 2 + ns(15), Level::Low)
        ]
    );
}

/// QH and QH̄ follow CLK, SH/LD and H after the propagation delays.
///
/// Section 6.8: tpd, CLK to QH or QH̄, 15 ns typical at 4.5 V. Section 6.10: at
/// most 38 ns from CLK, SH/LD or H at 4.5 V over −40 °C to 85 °C.
#[test]
fn outputs_follow_their_inputs_after_the_propagation_delay() {
    for (timing, clock, sh_ld) in
        [(Timing::TYPICAL_4V5, ns(15), ns(20)), (Timing::MAX_SN74_4V5, ns(38), ns(38))]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.drive(controls.ser, Drive::Low);
        sim.build(controls.bench).spawn(move |cx| async move {
            load(cx, controls, 0b1000_0000).await;
            pulse(cx, controls.clk).await;
        });
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!(
            history(&sim, pins.qh),
            [
                (Time::ZERO, Level::Unknown),
                (HALF + sh_ld, Level::High),
                (HALF * 3 + clock, Level::Low)
            ]
        );
    }
    // H to QH, while SH/LD is low.
    for (timing, h) in [(Timing::TYPICAL_4V5, ns(15)), (Timing::MAX_SN74_4V5, ns(38))] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.drive(controls.data[7], Drive::Low);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(HALF).await;
            cx.drive(controls.sh_ld, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.data[7], Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        assert_eq!(history(&sim, pins.qh).last(), Some(&(HALF * 2 + h, Level::High)));
    }
}

/// A SER driven to a level nobody knows is shifted in as a bit nobody knows.
///
/// Such a level comes, for example, from another chip's QH before it is loaded.
#[test]
fn an_unknown_ser_shifts_in_an_unknown_bit() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Unknown);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0xff).await;
        for _ in 0..7 {
            pulse(cx, controls.clk).await;
        }
        let known = cx.level(pins.qh);
        pulse(cx, controls.clk).await;
        (known, cx.level(pins.qh))
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Level::High, Level::Unknown));
}

/// While SH/LD floats, nobody knows what the register holds, and a clock edge
/// then is a finding.
///
/// Nobody knows whether the chip loads. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_sh_ld_loses_the_register() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        load(cx, controls, 0xff).await;
        cx.drive(controls.sh_ld, Drive::HighZ);
        cx.delay(HALF).await;
        pulse(cx, controls.clk).await;
    });
    let at = HALF * 4;
    let by = "SH/LD";
    assert_eq!(sim.run_until(Time::from_us(1)), found(FindingKind::FloatingInput, "SH/LD", at, by));
    // The load ends at 3 HALF, and SH/LD is released at once.
    let released = HALF * 3;
    assert_eq!(
        history(&sim, pins.qh),
        [
            (Time::ZERO, Level::Unknown),
            (HALF + ns(20), Level::High),
            (released + ns(15), Level::Unknown)
        ]
    );
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC165".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// A clock edge while SER floats is a finding.
///
/// On hardware, a floating CMOS input reads as whatever it drifts to. The
/// datasheet does not describe it.
#[test]
fn shifting_in_a_floating_ser_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls.clk).await;
    });
    let by = "SER";
    assert_eq!(sim.run_until(Time::from_us(1)), found(FindingKind::FloatingInput, "SER", HALF, by));
}

/// A parallel input that floats when the load ends, and the register keeps what
/// it read, is a finding.
///
/// The datasheet does not describe a floating input.
#[test]
fn loading_a_floating_input_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls.ser, Drive::Low);
    for driver in &controls.data[..7] {
        sim.drive(*driver, Drive::Low);
    }
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.sh_ld, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(controls.sh_ld, Drive::High);
    });
    let by = "H";
    let at = HALF * 2;
    assert_eq!(sim.run_until(Time::from_us(1)), found(FindingKind::FloatingInput, "H", at, by));
}

// ---- timing requirements: section 6.11, at 4.5 V and 25 °C ----

/// Run a script against a bench with `timing`, SER and A to H held low,
/// until 5 us.
fn run_bench<F>(timing: Timing, script: impl FnOnce(TaskCx, Controls) -> F) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, rails);
    for driver in controls.data.into_iter().chain([controls.ser]) {
        sim.drive(driver, Drive::Low);
    }
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(5))
}

/// A change on an input, at its time from the start.
type Event = (Time, DriverId, Drive);

/// Which input of a bench an event changes.
type Input = fn(Controls) -> DriverId;

/// A script of changes, each at its time from the start.
async fn play(cx: TaskCx, mut events: Vec<Event>) {
    events.sort_by_key(|&(at, _, _)| at);
    for (at, driver, drive) in events {
        cx.delay(at - cx.now()).await;
        cx.drive(driver, drive);
    }
}

/// The edge every timing test clocks or loads at.
const EDGE: Time = ns(300);

/// Run `events` against a typical bench.
fn typical(events: impl FnOnce(Controls) -> Vec<Event>) -> Result<Stop, Fault> {
    run_bench(Timing::TYPICAL_4V5, move |cx, controls| play(cx, events(controls)))
}

/// A CLK pulse, high or low, shorter than 16 ns is a finding.
///
/// Section 6.11: tw, CLK high or low, 16 ns at 4.5 V.
#[test]
fn clock_pulses_must_last() {
    let clk = |high: Time, low: Time| {
        typical(move |c| {
            vec![
                (EDGE, c.clk, Drive::High),
                (EDGE + high, c.clk, Drive::Low),
                (EDGE + high + low, c.clk, Drive::High),
            ]
        })
    };
    let kind = FindingKind::PulseDuration;
    assert_eq!(clk(ns(16), ns(16)), OK);
    assert_eq!(clk(ns(15), HALF), found(kind, "CLK", EDGE + ns(15), "CLK high"));
    assert_eq!(clk(HALF, ns(15)), found(kind, "CLK", EDGE + HALF + ns(15), "CLK low"));
}

/// An SH/LD pulse shorter than 16 ns is a finding.
///
/// Section 6.11: tw, SH/LD low, 16 ns at 4.5 V.
#[test]
fn load_pulses_must_last() {
    let load = |low: Time| {
        typical(move |c| vec![(EDGE, c.sh_ld, Drive::Low), (EDGE + low, c.sh_ld, Drive::High)])
    };
    let kind = FindingKind::PulseDuration;
    assert_eq!(load(ns(16)), OK);
    assert_eq!(load(ns(15)), found(kind, "SH/LD", EDGE + ns(15), "SH/LD low"));
}

/// SH/LD that returns high less than 16 ns before CLK rises is a finding.
///
/// Section 6.11: tsu, SH/LD high before CLK↑, 16 ns at 4.5 V.
#[test]
fn sh_ld_must_be_high_before_the_clock() {
    let load_then_clk = |gap: Time| {
        typical(move |c| {
            vec![
                (HALF, c.sh_ld, Drive::Low),
                (EDGE - gap, c.sh_ld, Drive::High),
                (EDGE, c.clk, Drive::High),
            ]
        })
    };
    let by = "SH/LD high before CLK↑";
    assert_eq!(load_then_clk(ns(16)), OK);
    assert_eq!(load_then_clk(ns(15)), found(FindingKind::SetupTime, "SH/LD", EDGE, by));
}

/// SER that changes less than 8 ns before or 5 ns after CLK rises is a finding.
///
/// Section 6.11: tsu, SER before CLK↑, 8 ns, and th, SER data after CLK↑, 5 ns,
/// at 4.5 V.
#[test]
fn ser_must_be_steady_around_the_clock() {
    let ser =
        |at: Time| typical(move |c| vec![(at, c.ser, Drive::High), (EDGE, c.clk, Drive::High)]);
    assert_eq!(ser(EDGE - ns(8)), OK);
    let by = "SER before CLK↑";
    assert_eq!(ser(EDGE - ns(7)), found(FindingKind::SetupTime, "SER", EDGE, by));
    assert_eq!(ser(EDGE), found(FindingKind::SetupTime, "SER", EDGE, by));
    let by = "SER after CLK↑";
    assert_eq!(ser(EDGE + ns(4)), found(FindingKind::HoldTime, "SER", EDGE + ns(4), by));
    assert_eq!(ser(EDGE + ns(5)), OK);
}

/// CLK INH that changes less than 20 ns (falling) or 8 ns (rising) before CLK
/// rises is a finding.
///
/// Section 6.11: tsu, CLK INH low before CLK↑, 20 ns, and CLK INH high before
/// CLK↑, 8 ns, at 4.5 V.
#[test]
fn clk_inh_must_settle_before_the_clock() {
    let inh = |high_until: Time, high_again: Option<Time>| {
        typical(move |c| {
            let mut events = vec![
                (HALF, c.clk, Drive::High),
                (HALF + ns(50), c.clk_inh, Drive::High),
                (HALF * 2, c.clk, Drive::Low),
                (high_until, c.clk_inh, Drive::Low),
                (EDGE, c.clk, Drive::High),
            ];
            events.extend(high_again.map(|at| (at, c.clk_inh, Drive::High)));
            events
        })
    };
    let kind = FindingKind::SetupTime;
    assert_eq!(inh(EDGE - ns(20), None), OK);
    let by = "CLK INH low before CLK↑";
    assert_eq!(inh(EDGE - ns(19), None), found(kind, "CLK_INH", EDGE, by));
    // CLK INH rises again, while CLK is low, which shifts. CLK then rises
    // while it is high, and must find it so.
    assert_eq!(inh(HALF * 2 + ns(20), Some(EDGE - ns(8))), OK);
    let by = "CLK INH high before CLK↑";
    assert_eq!(inh(HALF * 2 + ns(20), Some(EDGE - ns(7))), found(kind, "CLK_INH", EDGE, by));
}

/// A parallel input that changes less than 20 ns before or 5 ns after SH/LD
/// falls is a finding.
///
/// Section 6.11: tsu, data before SH/LD↓, 20 ns, and th, PAR data after SH/LD↓,
/// 5 ns, at 4.5 V.
#[test]
fn parallel_data_must_be_steady_around_the_load() {
    let data = |at: Time| {
        typical(move |c| {
            vec![
                (at, c.data[2], Drive::High),
                (EDGE, c.sh_ld, Drive::Low),
                (EDGE + HALF, c.sh_ld, Drive::High),
            ]
        })
    };
    assert_eq!(data(EDGE - ns(20)), OK);
    let by = "C before SH/LD↓";
    assert_eq!(data(EDGE - ns(19)), found(FindingKind::SetupTime, "C", EDGE, by));
    let by = "C after SH/LD↓";
    assert_eq!(data(EDGE + ns(4)), found(FindingKind::HoldTime, "C", EDGE + ns(4), by));
    assert_eq!(data(EDGE + ns(5)), OK);
}

/// Over −40 °C to 85 °C, the SN74HC165 asks for longer pulses and set-up times,
/// and more so at 2 V.
///
/// Section 6.13, at 4.5 V and at 2 V: tw, CLK or SH/LD, 20 ns and 100 ns. tsu,
/// SH/LD high before CLK↑, 20 ns and 100 ns. SER before CLK↑, 10 ns and 50 ns.
/// CLK INH low before CLK↑, 25 ns and 125 ns. CLK INH high before CLK↑, 10 ns
/// and 50 ns. Data before SH/LD↓, 25 ns and 125 ns. The hold times stay 5 ns.
#[test]
fn over_its_temperature_range_the_sn74hc165_asks_for_more() {
    let at_2v = Timing { requirements: super::Requirements::SN74_2V, ..Timing::MAX_SN74_4V5 };
    check_requirements(Timing::MAX_SN74_4V5, [20, 20, 10, 25, 10, 25]);
    check_requirements(at_2v, [100, 100, 50, 125, 50, 125]);
}

/// Check that a chip of `timing` asks, in ns, for this pulse on CLK or SH/LD,
/// and this set-up time of SH/LD, SER, CLK INH low and high, and C.
fn check_requirements(timing: Timing, limits: [u64; 6]) {
    let run = |events: Vec<(Time, Input, Drive)>| {
        run_bench(timing, move |cx, c| {
            play(cx, events.into_iter().map(|(at, pin, drive)| (at, pin(c), drive)).collect())
        })
    };
    let (half, edge) = (ns(500), ns(2000));
    let (low, high) = (Drive::Low, Drive::High);
    let clk: Input = |c| c.clk;
    let sh_ld: Input = |c| c.sh_ld;
    let clk_inh: Input = |c| c.clk_inh;
    let ser: Input = |c| c.ser;
    let c: Input = |c| c.data[2];
    let (setup, pulse) = (FindingKind::SetupTime, FindingKind::PulseDuration);
    let [width, load_high, ser_before, inh_low, inh_high, data_before] = limits.map(ns);

    let clock_pulse = |width| run(vec![(edge, clk, high), (edge + width, clk, low)]);
    assert_eq!(clock_pulse(width), OK);
    let short = width - ns(1);
    assert_eq!(clock_pulse(short), found(pulse, "CLK", edge + short, "CLK high"));

    let load_pulse =
        |width| run(vec![(half, sh_ld, low), (half + width, sh_ld, high), (edge, clk, high)]);
    assert_eq!(load_pulse(width), OK);
    assert_eq!(load_pulse(short), found(pulse, "SH/LD", half + short, "SH/LD low"));

    // Each input's changes before the edge, the last of them `gap` before it.
    let load_high_for =
        |gap| run(vec![(half, sh_ld, low), (edge - gap, sh_ld, high), (edge, clk, high)]);
    let ser_for = |gap| run(vec![(edge - gap, ser, high), (edge, clk, high)]);
    let inh_low_for = |gap| {
        run(vec![
            (half, clk, high),
            (half * 2, clk_inh, high),
            (half * 3, clk, low),
            (edge - gap, clk_inh, low),
            (edge, clk, high),
        ])
    };
    let inh_high_for = |gap| run(vec![(edge - gap, clk_inh, high), (edge, clk, high)]);
    let data_for =
        |gap| run(vec![(edge - gap, c, high), (edge, sh_ld, low), (edge + half, sh_ld, high)]);
    type Run<'a> = &'a dyn Fn(Time) -> Result<Stop, Fault>;
    let cases: [(Run, _, _, _); 5] = [
        (&load_high_for, load_high, "SH/LD", "SH/LD high before CLK↑"),
        (&ser_for, ser_before, "SER", "SER before CLK↑"),
        (&inh_low_for, inh_low, "CLK_INH", "CLK INH low before CLK↑"),
        (&inh_high_for, inh_high, "CLK_INH", "CLK INH high before CLK↑"),
        (&data_for, data_before, "C", "C before SH/LD↓"),
    ];
    for (run, limit, net, by) in cases {
        assert_eq!(run(limit), OK, "{by}");
        assert_eq!(run(limit - ns(1)), found(setup, net, edge, by));
    }
}

/// Another driver on an output is a contention.
///
/// Section 8.3: the outputs have "±4-mA output drive", so they source as well
/// as sink.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders = [|p: &Pins| p.qh, |p: &Pins| p.qh_bar].map(|output| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
        contender(sim, controls.bench, output(&pins))
    });
    assert_eq!(contenders, ["QH", "QH̄"]);
}

/// Section 5: SH/LD and CLK on pins 1 and 2, E to H on 3 to 6, QH̄ on 7, QH on
/// 9, SER on 10, A to D on 11 to 14 and CLK INH on 15, with GND on 8 and VCC on
/// 16.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC165, pinout};

    let wiring = SN74HC165.wiring(package_nets(SN74HC165.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    let others = [pins.sh_ld, pins.clk, pins.clk_inh, pins.ser, pins.qh, pins.qh_bar];
    assert_eq!(others.map(pin_number), [1, 2, 15, 10, 9, 7]);
    assert_eq!(pins.data.map(pin_number), [11, 12, 13, 14, 3, 4, 5, 6]);
    check_pinout(SN74HC165.package(), others.into_iter().chain(pins.data));
}

/// Sections 6.8 and 6.10: each delay at 2 V and at 4.5 V, typical and at most.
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
    let typical = Timing { load_to_qh: ns(80), clock_to_qh: ns(75), h_to_qh: ns(75), requirements };
    assert_eq!(of(SN74_2V, Param::Typical, requirements), typical);
    let maximum =
        Timing { load_to_qh: ns(190), clock_to_qh: ns(190), h_to_qh: ns(190), requirements };
    assert_eq!(of(SN74_2V, Param::Maximum, requirements), maximum);
}
