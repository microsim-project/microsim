use super::check::{frequency_check, pulse_check};
use super::{In, Out};
use crate::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, Threshold, Thresholds};
use crate::sim::{Builder, Sim, Stop, Time, first};
use crate::{ComponentFault, Fault, FindingKind};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A net with a stimulus driver of the bench's on it.
fn source(bench: &mut Builder, name: &str) -> (NetId, DriverId) {
    let net = bench.net_add(name);
    (net, bench.driver_add(net, Electrical::PLACEHOLDER))
}

/// Combinational logic, as a chip's: `output` follows `function` of the
/// `inputs`, and is unknown while any of them is not a plain 0 or 1.
fn gate<const N: usize>(
    chip: &mut Builder,
    inputs: [In; N],
    output: Out,
    function: fn([bool; N]) -> bool,
) {
    chip.powered_spawn(move |_| {
        let mut output = output.clone();
        async move {
            loop {
                let bits = inputs.map(In::bit);
                output.drive(match bits.iter().all(Option::is_some) {
                    true if function(bits.map(Option::unwrap)) => Drive::High,
                    true => Drive::Low,
                    false => Drive::Unknown,
                });
                first(inputs.map(In::changed)).await;
            }
        }
    });
}

/// An inverter from `input` to a new net `name`, with a delay.
fn inverter(chip: &mut Builder, input: NetId, name: &str, delay: Time) -> NetId {
    let output = chip.net_add(name);
    let (input, output_pin) =
        (In::new(chip, input), Out::delayed(chip, output, delay, Electrical::PLACEHOLDER));
    gate(chip, [input], output_pin, |[a]| !a);
    output
}

/// An output made with different delays to high and to low rises and falls
/// after each, and goes to an unknown level after the shorter.
///
/// Datasheets give these as tPLH and tPHL, such as TI's SN74LS00, SDLS025D
/// section 6.9.
#[test]
fn an_output_rises_and_falls_after_delays_of_their_own() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    let y = sim.net_add("Y");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut chip = sim.build(u1);
    let (input, output) = (
        In::new(&chip, a),
        Out::delayed_by_edge(&mut chip, y, ns(15), ns(10), Electrical::PLACEHOLDER),
    );
    gate(&mut chip, [input], output, |[a]| !a);
    sim.driver_schedule(stimulus, Drive::Low, ns(50));
    sim.driver_schedule(stimulus, Drive::High, ns(200));
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(y),
        [
            (Time::ZERO, Level::Floating),
            (ns(10), Level::Unknown),
            (ns(65), Level::High),
            (ns(210), Level::Low),
        ]
    );
}

/// A pulse shorter than a gate's delay does not get through, and one as long as
/// it does.
///
/// The delay is inertial.
#[test]
fn a_pulse_shorter_than_the_delay_is_swallowed() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    let y = inverter(&mut sim.build(u1), a, "Y", ns(10));
    sim.drive(stimulus, Drive::Low);
    for (at, drive) in
        [(100, Drive::High), (109, Drive::Low), (200, Drive::High), (210, Drive::Low)]
    {
        sim.driver_schedule(stimulus, drive, ns(at));
    }
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(y),
        [
            (Time::ZERO, Level::Floating),
            (ns(10), Level::High),
            (ns(210), Level::Low),
            (ns(220), Level::High),
        ]
    );
}

/// An input change that leaves the output as it will be does not move the
/// output's pending edge.
#[test]
fn an_input_change_that_keeps_the_output_does_not_delay_it() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let mut bench = sim.component_build("bench", None).on(rails);
    let ((a, drive_a), (b, drive_b)) = (source(&mut bench, "A"), source(&mut bench, "B"));
    let y = sim.net_add("Y");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut chip = sim.build(u1);
    let (inputs, output) = (
        [In::new(&chip, a), In::new(&chip, b)],
        Out::delayed(&mut chip, y, ns(10), Electrical::PLACEHOLDER),
    );
    gate(&mut chip, inputs, output, |[a, b]| a || b);
    sim.drive(drive_a, Drive::Low);
    sim.drive(drive_b, Drive::Low);
    sim.driver_schedule(drive_a, Drive::High, ns(100));
    sim.driver_schedule(drive_b, Drive::High, ns(105));
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(y),
        [(Time::ZERO, Level::Floating), (ns(10), Level::Low), (ns(110), Level::High)]
    );
}

/// A change that falls due at the instant the output is told something new
/// happens either way.
///
/// It happens whichever of the two runs first at that instant.
#[test]
fn a_change_due_now_happens_whatever_runs_first() {
    for detour in [false, true] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let u1 = sim.component_add("U1", None);
        sim.rails_set(u1, rails);
        let y = sim.net_add("Y");
        let mut out = Out::delayed(&mut sim.build(u1), y, ns(10), Electrical::PLACEHOLDER);
        sim.component_build("bench", None).on(rails).spawn(move |cx| async move {
            cx.until(ns(100)).await;
            out.set(true); // due at 110
            if detour {
                // The wait for 110 is then queued after the output's own,
                // so the output runs first at 110.
                cx.until(ns(105)).await;
            }
            cx.until(ns(110)).await;
            out.set(false);
        });
        assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
        assert_eq!(
            sim.nets().history(y),
            [(Time::ZERO, Level::Floating), (ns(110), Level::High), (ns(120), Level::Low)],
            "detour {detour}"
        );
    }
}

/// A D flip-flop with an active-low asynchronous reset, as in the crate's
/// documentation. Returns its inputs' drivers and its output.
fn flip_flop(sim: &mut Sim, rails: Rails) -> ([DriverId; 3], NetId) {
    let mut bench = sim.component_build("bench", None).on(rails);
    let [(d, drive_d), (clk, drive_clk), (rst_n, drive_rst)] =
        ["D", "CLK", "RST_N"].map(|name| source(&mut bench, name));
    let q = sim.net_add("Q");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut chip = sim.build(u1);
    let d = In::new(&chip, d).named("a flip-flop's D");
    let (clk, rst_n) = (In::new(&chip, clk), In::new(&chip, rst_n));
    let mut q_pin = Out::delayed(&mut chip, q, ns(15), Electrical::PLACEHOLDER);
    chip.spawn(move |_| async move {
        loop {
            match first([clk.rising(), rst_n.falling()]).await {
                (0, ()) => q_pin.set(d.is_high()),
                _ => q_pin.set(false),
            }
        }
    });
    ([drive_d, drive_clk, drive_rst], q)
}

/// A flip-flop built from the crate's parts samples D on the rising edge and
/// resets at once.
#[test]
fn a_flip_flop_samples_on_the_rising_edge_and_resets_at_once() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let ([d, clk, rst_n], q) = flip_flop(&mut sim, rails);
    sim.drive(rst_n, Drive::High);
    sim.drive(clk, Drive::Low);
    for (at, driver, drive) in [
        (40, d, Drive::High),
        (100, clk, Drive::High),  // Q goes high at 115
        (150, clk, Drive::Low),   // falling edge: nothing
        (160, d, Drive::Low),     // D alone: nothing
        (300, rst_n, Drive::Low), // Q goes low at 315, without a clock
    ] {
        sim.driver_schedule(driver, drive, ns(at));
    }
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(q),
        [(Time::ZERO, Level::Floating), (ns(115), Level::High), (ns(315), Level::Low)]
    );
}

/// Sampling a floating input is a finding, and once allowed, it reads as low.
#[test]
fn sampling_a_floating_input_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let ([_, clk, rst_n], q) = flip_flop(&mut sim, rails);
    sim.drive(rst_n, Drive::High);
    sim.drive(clk, Drive::Low);
    sim.driver_schedule(clk, Drive::High, ns(100));
    let Err(Fault::Component {
        fault: ComponentFault::Finding { kind, net, time, by, .. }, ..
    }) = sim.run_until(ns(500))
    else {
        panic!("no finding")
    };
    assert_eq!(
        (kind, net.as_deref(), time, by),
        (FindingKind::FloatingInput, Some("D"), ns(100), "a flip-flop's D")
    );

    // Allowed, it reads as low.
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let ([_, clk, rst_n], q2) = flip_flop(&mut sim, rails);
    assert_eq!(q, q2);
    sim.allow(FindingKind::FloatingInput);
    sim.drive(rst_n, Drive::High);
    sim.drive(clk, Drive::Low);
    sim.driver_schedule(clk, Drive::High, ns(100));
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(q), Level::Low);
}

/// An input with thresholds reads a net by its voltage against its own
/// part's rails. A high from a 3.3 V part is below a 5 V part's VIH of 0.7
/// of its supply, so sampling it is a finding. Without thresholds the
/// input reads the level.
#[test]
fn an_input_with_thresholds_reads_the_voltage_against_its_parts_rails() {
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    let mut sim = Sim::new();
    let gnd = sim.net_add("GND");
    let board = Rails { vcc: sim.net_add("5V"), gnd };
    let logic = Rails { vcc: sim.net_add("3V3"), gnd };
    sim.source_add(board.vcc, gnd, 5.0);
    sim.source_add(logic.vcc, gnd, 3.3);
    let (a, stimulus) = source(&mut sim.component_build("U1", None).on(logic), "A");
    sim.drive(stimulus, Drive::High);
    let levels = |sim: &mut Sim, reference: &str, rails: Rails| {
        let mut part = sim.component_build(reference, None).on(rails);
        let plain = In::new(&part, a).named("A");
        let input = plain.thresholds(cmos);
        part.spawn(move |_| async move { (plain.level(), input.level(), input.sample()) })
    };
    let (u2, u3) = (levels(&mut sim, "U2", logic), levels(&mut sim, "U3", board));
    let Err(Fault::Component { component, fault }) = sim.run_until(ns(1)) else {
        panic!("no finding");
    };
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("no finding") };
    assert_eq!((&component.reference[..], kind, by), ("U3", FindingKind::UnknownInput, "A"));
    assert_eq!(sim.result_take(&u2), Some((Level::High, Level::High, Some(true))));
    assert_eq!(sim.result_take(&u3), Some((Level::High, Level::Unknown, None)));
}

/// Sampling an unknown level is a finding of its own, apart from a floating
/// input.
///
/// A gate with an input nothing drives drives a level nobody knows. That is no
/// floating input where it is sampled, but an unknown one.
#[test]
fn sampling_an_unknown_level_is_a_finding_of_its_own() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let ([_, clk, rst_n], _) = flip_flop(&mut sim, rails);
    let (unconnected, d) = (sim.net_add("UNCONNECTED"), sim.nets().find("D").unwrap());
    let u2 = sim.component_add("U2", None);
    sim.rails_set(u2, rails);
    let mut driver = sim.build(u2);
    let (input, output) = (
        In::new(&driver, unconnected),
        Out::delayed(&mut driver, d, ns(5), Electrical::PLACEHOLDER),
    );
    gate(&mut driver, [input], output, |[a]| a);
    sim.drive(rst_n, Drive::High);
    sim.drive(clk, Drive::Low);
    sim.driver_schedule(clk, Drive::High, ns(100));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, .. }, .. }) =
        sim.run_until(ns(500))
    else {
        panic!("no finding")
    };
    assert_eq!((kind, net.as_deref()), (FindingKind::UnknownInput, Some("D")));
}

/// In and Out are Send.
///
/// Checked at compile time.
#[expect(dead_code, reason = "the check is made by compiling it, not by calling it")]
fn pins_are_send() {
    fn send<T: Send>() {}
    send::<In>();
    send::<Out>();
}

/// An inverter that loses its power 5 ns before its output would have
/// changed. Its power returns 50 ns later.
#[test]
fn an_output_without_power_is_released_and_forgets_the_changes_to_come() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let supply = sim.source_add(rails.vcc, rails.gnd, 5.0);
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    sim.drive(stimulus, Drive::Low);
    let mut chip = sim.component_build("U1", None).on(rails);
    chip.power_from(rails.vcc, rails.gnd);
    let y = inverter(&mut chip, a, "Y", ns(10));
    sim.driver_schedule(stimulus, Drive::High, ns(100));
    sim.run_until(ns(105)).unwrap();
    sim.source_set(supply, 0.0);
    sim.run_until(ns(155)).unwrap();
    sim.source_set(supply, 5.0);
    sim.run_until(ns(200)).unwrap();
    assert_eq!(
        sim.nets().history(y),
        [
            (Time::ZERO, Level::Floating),
            (ns(10), Level::High),
            (ns(105), Level::Floating),
            (ns(165), Level::Low),
        ]
    );
}

#[test]
fn a_delay_to_high_or_low_is_its_own_and_to_anything_else_the_shorter() {
    let delays = super::Delays::ns(10, 15);
    assert_eq!(delays.to(Drive::High), ns(10));
    assert_eq!(delays.to(Drive::Low), ns(15));
    assert_eq!(delays.to(Drive::Unknown), ns(10));
    assert_eq!(super::Delays::ns(15, 10).to(Drive::HighZ), ns(10));
}

#[test]
fn a_released_output_leaves_its_net_floating() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let y = sim.net_add("Y");
    let mut chip = sim.component_build("U1", None).on(rails);
    let mut output = Out::new(&mut chip, y, Electrical::PLACEHOLDER);
    chip.spawn(move |cx| async move {
        output.drive(Drive::High);
        cx.until(ns(100)).await;
        output.release();
    });
    assert_eq!(sim.run_until(ns(200)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().history(y), [(Time::ZERO, Level::High), (ns(100), Level::Floating)]);
}

/// An input tells when its level began, and which level it had before.
#[test]
fn an_input_knows_when_it_changed_and_what_it_was_before() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    sim.drive(stimulus, Drive::Low);
    sim.driver_schedule(stimulus, Drive::High, ns(100));
    let chip = sim.component_build("U1", None).on(rails);
    let input = In::new(&chip, a);
    let mut chip = chip;
    let task = chip.spawn(move |cx| async move {
        let at_start = input.previous();
        input.changed().await;
        cx.until(ns(150)).await;
        (at_start, input.changed_at(), input.previous())
    });
    assert_eq!(sim.run_until(ns(200)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&task), Some((None, ns(100), Some((Time::ZERO, Level::Low)))));
}

/// A part that requires pulses of at least 20 ns, high and low, on A: as a
/// clock's tWH and tWL.
fn pulse_checker(sim: &mut Sim, rails: Rails) -> DriverId {
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    sim.drive(stimulus, Drive::Low);
    let mut chip = sim.component_build("U1", None).on(rails);
    let input = In::new(&chip, a);
    chip.spawn(move |cx| async move {
        loop {
            let before = input.level();
            input.changed().await;
            pulse_check(cx, input, before, Some(("tWL", ns(20))), Some(("tWH", ns(20))));
        }
    });
    stimulus
}

#[test]
fn a_pulse_shorter_than_its_minimum_is_a_finding_when_it_ends() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let stimulus = pulse_checker(&mut sim, rails);
    sim.driver_schedule(stimulus, Drive::High, ns(100));
    sim.driver_schedule(stimulus, Drive::Low, ns(119));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, time, by, .. }, .. }) =
        sim.run_until(ns(200))
    else {
        panic!("no finding")
    };
    assert_eq!((kind, time, by), (FindingKind::PulseDuration, ns(119), "tWH"));
}

#[test]
fn a_pulse_as_long_as_its_minimum_is_no_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let stimulus = pulse_checker(&mut sim, rails);
    for (at, drive) in [(100, Drive::High), (120, Drive::Low), (140, Drive::High)] {
        sim.driver_schedule(stimulus, drive, ns(at));
    }
    sim.driver_schedule(stimulus, Drive::Low, ns(500));
    assert_eq!(sim.run_until(ns(600)), Ok(Stop::Deadline));
}

/// A part clocked by A at up to 10 MHz, which checks the time between rising
/// edges.
fn clocked(sim: &mut Sim, rails: Rails) -> DriverId {
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    sim.drive(stimulus, Drive::Low);
    let mut chip = sim.component_build("U1", None).on(rails);
    let input = In::new(&chip, a);
    chip.spawn(move |cx| async move {
        let mut previous = None;
        loop {
            input.rising().await;
            frequency_check(cx, input, previous, 10_000_000, "fCLK");
            previous = Some(cx.now());
        }
    });
    stimulus
}

#[test]
fn an_edge_sooner_than_the_highest_frequency_allows_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let stimulus = clocked(&mut sim, rails);
    for (at, drive) in
        [(100, Drive::High), (150, Drive::Low), (200, Drive::High), (220, Drive::Low)]
    {
        sim.driver_schedule(stimulus, drive, ns(at));
    }
    sim.driver_schedule(stimulus, Drive::High, ns(299));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, time, by, .. }, .. }) =
        sim.run_until(ns(400))
    else {
        panic!("no finding")
    };
    assert_eq!((kind, time, by), (FindingKind::ClockFrequency, ns(299), "fCLK"));
}

/// What a part that is clocked at up to 30 MHz makes of a clock with edges at
/// `hz`. A period of 30 MHz is no whole number of picoseconds.
fn clocked_at(hz: u64) -> Result<Stop, Fault> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    sim.drive(stimulus, Drive::Low);
    let mut chip = sim.component_build("U1", None).on(rails);
    let input = In::new(&chip, a);
    chip.spawn(move |cx| async move {
        let mut previous = None;
        loop {
            input.rising().await;
            frequency_check(cx, input, previous, 30_000_000, "fCLK");
            previous = Some(cx.now());
        }
    });
    for edge in 1..10 {
        let half = 1_000_000_000_000 / 2;
        let at = |halves: u64| Time::from_ps(halves * half / hz);
        sim.driver_schedule(stimulus, Drive::High, at(2 * edge));
        sim.driver_schedule(stimulus, Drive::Low, at(2 * edge + 1));
    }
    sim.run_until(ns(1_000))
}

/// Though the picoseconds between two of its edges are rounded.
#[test]
fn a_clock_at_exactly_the_highest_frequency_is_no_finding() {
    assert_eq!(clocked_at(30_000_000), Ok(Stop::Deadline));
}

/// Its period is a picosecond shorter than any of 30 MHz.
#[test]
fn a_clock_just_above_the_highest_frequency_is_a_finding() {
    let fault = clocked_at(30_001_900).unwrap_err().to_string();
    assert!(fault.contains("fCLK"), "{fault}");
}

#[test]
fn edges_a_period_of_the_highest_frequency_apart_are_no_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let stimulus = clocked(&mut sim, rails);
    for at in [100, 200, 300] {
        sim.driver_schedule(stimulus, Drive::High, ns(at));
        sim.driver_schedule(stimulus, Drive::Low, ns(at + 50));
    }
    assert_eq!(sim.run_until(ns(400)), Ok(Stop::Deadline));
}
