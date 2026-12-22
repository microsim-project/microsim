//! Tests cite Fairchild's 74F189 datasheet, DS009493, revised June 2002, by
//! page, as it has no section numbers.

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

const fn ps(ps: u64) -> Time {
    Time::from_ps(ps)
}

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    a: [DriverId; 4],
    cs: DriverId,
    we: DriverId,
    d: [DriverId; 4],
}

/// A 74F189 with `timing`, its inputs driven from a bench: A0 to A3 and D0 to
/// D3 low, and CS and WE high.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins) {
    let pins = Pins {
        a: std::array::from_fn(|bit| sim.add_net(format!("A{bit}"))),
        cs: sim.add_net("CS"),
        we: sim.add_net("WE"),
        d: std::array::from_fn(|bit| sim.add_net(format!("D{bit}"))),
        o: std::array::from_fn(|bit| sim.add_net(format!("Ō{bit}"))),
    };
    let u1 = sim.add_component("U1", Some("74F189"));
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
        a: pins.a.map(|net| driver(net, Drive::Low)),
        cs: driver(pins.cs, Drive::High),
        we: driver(pins.we, Drive::High),
        d: pins.d.map(|net| driver(net, Drive::Low)),
    };
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive four inputs to the bits of `value`, bit 0 on the first.
fn set(cx: TaskCx, drivers: [DriverId; 4], value: usize) {
    for (bit, driver) in drivers.into_iter().enumerate() {
        cx.drive(driver, level(value >> bit & 1 != 0));
    }
}

/// Write `word` to `address` with CS low, well within every requirement on page
/// 4: the address and data 20 ns before WE falls, a 20 ns pulse, and 20 ns
/// after it. Takes 60 ns.
async fn write(cx: TaskCx, controls: Controls, address: usize, word: usize) {
    set(cx, controls.a, address);
    set(cx, controls.d, word);
    cx.delay(ns(20)).await;
    cx.drive(controls.we, Drive::Low);
    cx.delay(ns(20)).await;
    cx.drive(controls.we, Drive::High);
    cx.delay(ns(20)).await;
}

/// What Ō0 to Ō3 show at `at`, bit 0 from Ō0, or `None` while any is not a
/// plain 0 or 1.
fn word(sim: &Sim, pins: Pins, at: Time) -> Option<usize> {
    pins.o.iter().enumerate().try_fold(0, |word, (bit, &net)| {
        Some(word | usize::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// What Ō0 to Ō3 show at `at`, each.
fn levels(sim: &Sim, pins: Pins, at: Time) -> [Level; 4] {
    pins.o.map(|net| sim.nets().level_at(net, at))
}

/// When `net` last changed, and to what.
fn last_change(sim: &Sim, net: NetId) -> (Time, Level) {
    *sim.nets().history(net).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74F189".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until a word is written, a read shows levels nobody knows.
///
/// The datasheet does not say what the RAM holds after power-up.
#[test]
fn nobody_knows_a_word_until_it_is_written() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.drive(controls.cs, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        write(cx, controls, 3, 0b0101).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    // Address 0 at first, never written.
    assert_eq!(levels(&sim, pins, ns(99)), [Level::Unknown; 4]);
    // Address 3, written: the read after the write shows its complement.
    assert_eq!(word(&sim, pins, Time::from_us(1)), Some(0b1010));
}

/// Each word reads back as the complement of what was written.
///
/// Page 1: "the output data is the complement of the stored data." Page 2,
/// function table: CS and WE low write. CS low and WE high read, the outputs
/// showing the "Complement of Stored Data".
#[test]
fn a_read_shows_the_complement_of_the_word_written() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.drive(controls.cs, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        for address in 0..16 {
            write(cx, controls, address, (address * 7) & 0xf).await;
        }
        // From 960 ns, read each word for 100 ns.
        for address in 0..16 {
            set(cx, controls.a, address);
            cx.delay(ns(100)).await;
        }
    });
    assert_eq!(sim.run_until(Time::from_us(3)), OK);
    for address in 0..16u64 {
        let at = ns(960 + 100 * address + 99);
        let expected = !(address as usize * 7) & 0xf;
        assert_eq!(word(&sim, pins, at), Some(expected), "address {address}");
    }
}

/// The outputs follow the address after the access time.
///
/// Page 4, AC electrical characteristics at VCC = 5 V and 25 °C, access time
/// from An to Ōn: tPLH 18.5 ns typical and 26 ns at most, tPHL 13.5 ns and 19
/// ns.
#[test]
fn the_outputs_follow_the_address_after_the_access_time() {
    for (timing, rise, fall) in
        [(Timing::TYPICAL_5V, ps(18_500), ps(13_500)), (Timing::MAX_5V, ps(26_000), ps(19_000))]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.drive(controls.cs, Drive::Low);
        sim.build(controls.bench).spawn(move |cx| async move {
            write(cx, controls, 0, 0b1111).await;
            write(cx, controls, 1, 0b0000).await;
            // Read address 0 from 120 ns, address 1 from 200 ns, and 0 again
            // from 300 ns.
            set(cx, controls.a, 0);
            cx.delay(ns(80)).await;
            set(cx, controls.a, 1);
            cx.delay(ns(100)).await;
            set(cx, controls.a, 0);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        let history = sim.nets().history(pins.o[0]).to_vec();
        assert!(history.contains(&(ns(200) + rise, Level::High)), "{history:?}");
        assert_eq!(last_change(&sim, pins.o[0]), (ns(300) + fall, Level::Low));
    }
}

/// While CS is high, or while writing, the outputs float.
///
/// Page 1: the outputs "are in the high impedance state whenever the Chip
/// Select (CS) input is HIGH. The outputs are active only in the Read mode".
/// Page 2, function table: write and inhibit leave the outputs at "High
/// Impedance".
#[test]
fn the_outputs_float_unless_reading() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(controls.cs, Drive::Low);
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::Low);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(levels(&sim, pins, ns(99)), [Level::Floating; 4]);
    assert_eq!(levels(&sim, pins, ns(199)), [Level::Unknown; 4]);
    assert_eq!(levels(&sim, pins, Time::from_us(1)), [Level::Floating; 4]);
}

/// The outputs are enabled and disabled after the delays from CS or from WE, by
/// the level they go to or leave.
///
/// Page 4, at VCC = 5 V and 25 °C, typical: from CS, tPZH 6 ns, tPZL 9 ns, tPHZ
/// 4 ns and tPLZ 5.5 ns. From WE, the write recovery time tPZH 15 ns and tPZL
/// 11 ns, and tPHZ 7 ns and tPLZ 9 ns. At most: from CS 8.5, 13, 6 and 8 ns.
/// From WE 28, 15.5, 10 and 13 ns.
#[test]
fn the_outputs_switch_after_the_delays_from_cs_and_we() {
    let cases = [
        (Timing::TYPICAL_5V, [6_000, 9_000, 4_000, 5_500], [15_000, 11_000, 7_000, 9_000]),
        (Timing::MAX_5V, [8_500, 13_000, 6_000, 8_000], [28_000, 15_500, 10_000, 13_000]),
    ];
    for (timing, by_cs, by_we) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.drive(controls.cs, Drive::Low);
        sim.build(controls.bench).spawn(move |cx| async move {
            // Ō0 shows high, Ō1 low.
            write(cx, controls, 0, 0b10).await;
            cx.drive(controls.cs, Drive::High);
            cx.delay(ns(100)).await;
            // CS falls at 160 ns and rises at 260 ns.
            cx.drive(controls.cs, Drive::Low);
            cx.delay(ns(100)).await;
            cx.drive(controls.cs, Drive::High);
            cx.delay(ns(100)).await;
            cx.drive(controls.cs, Drive::Low);
            cx.delay(ns(100)).await;
            // WE falls at 460 ns and rises at 560 ns.
            cx.drive(controls.we, Drive::Low);
            cx.delay(ns(100)).await;
            cx.drive(controls.we, Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        let [high, low] = [pins.o[0], pins.o[1]];
        let changes = |net, from: u64, to: u64| {
            sim.nets()
                .history(net)
                .iter()
                .filter(|&&(at, _)| at >= ns(from) && at < ns(to))
                .copied()
                .collect::<Vec<_>>()
        };
        let [zh, zl, hz, lz] = by_cs.map(ps);
        assert_eq!(
            changes(high, 160, 360),
            [(ns(160) + zh, Level::High), (ns(260) + hz, Level::Floating)]
        );
        assert_eq!(
            changes(low, 160, 360),
            [(ns(160) + zl, Level::Low), (ns(260) + lz, Level::Floating)]
        );
        let [zh, zl, hz, lz] = by_we.map(ps);
        assert_eq!(
            changes(high, 460, 700),
            [(ns(460) + hz, Level::Floating), (ns(560) + zh, Level::High)]
        );
        assert_eq!(
            changes(low, 460, 700),
            [(ns(460) + lz, Level::Floating), (ns(560) + zl, Level::Low)]
        );
    }
}

/// A data input at a level nobody knows is written as a bit nobody knows.
///
/// Page 3 gives an input a level only below 0.8 V or above 2 V.
#[test]
fn an_unknown_data_input_writes_a_bit_nobody_knows() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.drive(controls.cs, Drive::Low);
    sim.build(controls.bench).spawn(move |cx| async move {
        set(cx, controls.d, 0b0011);
        cx.drive(controls.d[1], Drive::Unknown);
        cx.delay(ns(20)).await;
        cx.drive(controls.we, Drive::Low);
        cx.delay(ns(20)).await;
        cx.drive(controls.we, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    let expected = [Level::Low, Level::Unknown, Level::High, Level::High];
    assert_eq!(levels(&sim, pins, Time::from_us(1)), expected);
}

/// While an address input floats or is at a level nobody knows, so are the
/// outputs.
///
/// Page 3 gives an input a level only below 0.8 V or above 2 V.
#[test]
fn an_unclear_address_reads_as_levels_nobody_knows() {
    for drive in [Drive::HighZ, Drive::Unknown] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
        sim.drive(controls.cs, Drive::Low);
        sim.build(controls.bench).spawn(move |cx| async move {
            write(cx, controls, 0, 0).await;
            write(cx, controls, 4, 0).await;
            set(cx, controls.a, 0);
            cx.delay(ns(100)).await;
            cx.drive(controls.a[2], drive);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        assert_eq!(word(&sim, pins, ns(219)), Some(0xf));
        assert_eq!(levels(&sim, pins, Time::from_us(1)), [Level::Unknown; 4]);
    }
}

/// An address input that floats when a write starts is a finding, as is a data
/// input that floats when it ends.
///
/// Page 3 gives an input a level only below 0.8 V or above 2 V. A TTL input
/// left open tends to read high, but the datasheet does not say so.
#[test]
fn a_floating_address_or_data_input_at_a_write_is_a_finding() {
    for (floats, net, at, by) in [(true, "A1", ns(20), "A1"), (false, "D2", ns(40), "D2")] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
        sim.drive(controls.cs, Drive::Low);
        sim.drive(if floats { controls.a[1] } else { controls.d[2] }, Drive::HighZ);
        sim.build(controls.bench).spawn(move |cx| async move {
            cx.delay(ns(20)).await;
            cx.drive(controls.we, Drive::Low);
            cx.delay(ns(20)).await;
            cx.drive(controls.we, Drive::High);
        });
        let result = sim.run_until(Time::from_us(1));
        assert_eq!(result, found(FindingKind::FloatingInput, net, at, by));
    }
}

/// A WE that floats while CS is low is a finding, as nobody knows whether it
/// writes. Meanwhile the outputs are driven to levels nobody knows.
///
/// Page 2, function table: CS low with WE low writes, with WE high reads.
#[test]
fn a_floating_we_while_selected_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(ns(100)).await;
        cx.drive(controls.we, Drive::HighZ);
        cx.delay(ns(100)).await;
        cx.drive(controls.cs, Drive::Low);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "WE", ns(200), "WE"));
}

/// Another driver on an output while the chip reads is a contention, as the
/// outputs drive both levels.
///
/// Page 1: "3-STATE outputs for data bus applications". Page 3: VOH and VOL,
/// driven.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, inputs: [NetId; 10], o: [NetId; 4]| {
        let [a0, a1, a2, a3, cs, we, d @ ..] = inputs;
        add(sim, Pins { a: [a0, a1, a2, a3], cs, we, d, o }, Timing::TYPICAL_5V);
    };
    let mut drives = [Drive::Low; 10];
    drives[5] = Drive::High;
    let contenders = contenders(chip, drives);
    assert_eq!(contenders, ["Ō0", "Ō1", "Ō2", "Ō3"]);
}

// ---- timing requirements: page 4 ----

/// The inputs the timing tests drive.
#[derive(Clone, Copy)]
enum Pin {
    A(usize),
    D(usize),
    Cs,
    We,
}

/// When the timing tests' write pulse starts, with WE falling, and ends, with
/// WE rising.
const FALL: Time = ns(100);
const RISE: Time = ns(200);

/// A write from FALL to RISE, with CS low from 50 ns, and the inputs driven at
/// the times given as well.
fn write_with(events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run_bench(move |cx, controls| async move {
        let mut events = events;
        events.extend([
            (ns(50), Pin::Cs, Drive::Low),
            (FALL, Pin::We, Drive::Low),
            (RISE, Pin::We, Drive::High),
        ]);
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            let driver = match pin {
                Pin::A(bit) => controls.a[bit],
                Pin::D(bit) => controls.d[bit],
                Pin::Cs => controls.cs,
                Pin::We => controls.we,
            };
            cx.drive(driver, drive);
        }
    })
}

/// Run a script against a bench with typical timing until 1 µs.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(1))
}

/// A write within every requirement is no finding.
///
/// Page 4, AC operating requirements.
#[test]
fn a_write_within_every_requirement_is_no_finding() {
    assert_eq!(write_with(vec![]), OK);
}

/// The address may change as WE falls, but must then be steady until 2 ns after
/// WE rises.
///
/// Page 4, AC operating requirements at 25 °C: tS, An to WE, 0 ns. tH, An to
/// WE, 2 ns. The model takes them from WE falling and WE rising, as the block
/// diagram on page 2 writes while WE and CS are low.
#[test]
fn the_address_must_be_steady_through_a_write() {
    let kind = FindingKind::HoldTime;
    let by = "An after WE↑";
    let change = |at| write_with(vec![(at, Pin::A(2), Drive::High)]);
    assert_eq!(change(FALL), OK);
    assert_eq!(change(FALL + ns(50)), found(kind, "A2", FALL + ns(50), by));
    assert_eq!(change(RISE + ps(1_999)), found(kind, "A2", RISE + ps(1_999), by));
    assert_eq!(change(RISE + ns(2)), OK);
}

/// The data must be steady 10 ns before WE rises, and may change as it rises.
///
/// Page 4, at 25 °C: tS, Dn to WE, 10 ns. tH, Dn to WE, 0 ns.
#[test]
fn the_data_must_be_steady_before_we_rises() {
    let change = |at| write_with(vec![(at, Pin::D(3), Drive::High)]);
    assert_eq!(change(RISE - ns(10)), OK);
    let by = "Dn before WE↑";
    assert_eq!(change(RISE - ns(9)), found(FindingKind::SetupTime, "D3", RISE, by));
    assert_eq!(change(RISE), found(FindingKind::SetupTime, "D3", RISE, by));
    assert_eq!(change(RISE + ps(1)), OK);
}

/// CS must be low by the time WE falls, and stay low until 6 ns after WE rises.
///
/// Page 4, at 25 °C: tS, CS to WE, 0 ns. tH, CS to WE, 6 ns.
#[test]
fn cs_must_be_low_through_a_write() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    // CS falls `at`, instead of at 50 ns.
    let falls = |at| {
        run_bench(move |cx, controls| async move {
            cx.delay(FALL).await;
            cx.drive(controls.we, Drive::Low);
            cx.delay(at - FALL).await;
            cx.drive(controls.cs, Drive::Low);
            cx.delay(RISE - at).await;
            cx.drive(controls.we, Drive::High);
        })
    };
    assert_eq!(falls(FALL), OK);
    let by = "CS before WE↓";
    assert_eq!(falls(FALL + ns(1)), found(setup, "CS", FALL + ns(1), by));
    let rises = |at| write_with(vec![(at, Pin::Cs, Drive::High)]);
    let by = "CS after WE↑";
    assert_eq!(rises(RISE - ns(1)), found(hold, "CS", RISE - ns(1), by));
    assert_eq!(rises(RISE + ps(5_999)), found(hold, "CS", RISE + ps(5_999), by));
    assert_eq!(rises(RISE + ns(6)), OK);
}

/// A write pulse of WE must last 6 ns.
///
/// Page 4, at 25 °C: tW, WE pulse width, low, 6 ns.
#[test]
fn a_write_pulse_must_last_6_ns() {
    let pulse = |width| {
        run_bench(move |cx, controls| async move {
            cx.drive(controls.cs, Drive::Low);
            cx.delay(FALL).await;
            cx.drive(controls.we, Drive::Low);
            cx.delay(width).await;
            cx.drive(controls.we, Drive::High);
        })
    };
    assert_eq!(pulse(ns(6)), OK);
    let by = "WE low";
    assert_eq!(pulse(ps(5_999)), found(FindingKind::PulseDuration, "WE", FALL + ps(5_999), by));
}

/// The 74F189's SOIC, SOP and PDIP packages put A0, CS and WE on pins 1 to 3,
/// D0, Ō0, D1 and Ō1 on 4 to 7, Ō2, D2, Ō3 and D3 on 9 to 12, and A3 to A1 on
/// 13 to 15, with GND on 8 and VCC on 16.
///
/// DS009493 page 1, the connection diagram.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{F189, pinout};

    let package = F189.package();
    let wiring = F189.wiring(package_nets(package.pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.a.map(pin_number), [1, 15, 14, 13]);
    assert_eq!([pins.cs, pins.we].map(pin_number), [2, 3]);
    assert_eq!(pins.d.map(pin_number), [4, 6, 10, 12]);
    assert_eq!(pins.o.map(pin_number), [5, 7, 9, 11]);
    check_pinout(package, pins.a.into_iter().chain([pins.cs, pins.we]).chain(pins.d).chain(pins.o));
}

/// Page 4: each delay, typical at 25 °C and at most over 0 °C to 70 °C, and the
/// least of the first over the same range, 10 ns and 8 ns.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters};

    use super::F189;

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let parameters = Parameters::new(F189.columns[0].parameters);
    let of = |param| Timing::of(&parameters.clone().params(param), &sim);
    assert_eq!(of(Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(Param::Maximum), Timing::MAX_0_TO_70C);
    let least = of(Param::Minimum).access;
    assert_eq!((least.rise, least.fall), (ns(10), ns(8)));
}

/// The datasheet does not say what the memory holds after power-up.
#[test]
fn the_memory_forgets_its_words_without_power() {
    use crate::description::testing::Bench;

    let outputs = ["O0", "O1", "O2", "O3"];
    let mut bench = Bench::new(&super::F189, None);
    bench.set(&super::A, false);
    bench.set(&super::D, false);
    bench.set(&["CS", "WE"], true);
    for (pin, high) in [("CS", false), ("WE", false), ("WE", true)] {
        bench.run(ns(50));
        bench.set(&[pin], high);
    }
    bench.run(ns(50));
    assert_eq!(bench.shown(&outputs), Some(0b1111));
    bench.power(false);
    bench.run(ns(50));
    assert_eq!(outputs.map(|pin| bench.level(pin)), [Level::Floating; 4]);
    bench.power(true);
    bench.run(ns(50));
    assert_eq!(outputs.map(|pin| bench.level(pin)), [Level::Unknown; 4]);
}
