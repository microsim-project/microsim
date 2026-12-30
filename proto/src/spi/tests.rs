//! Tests of the SPI target, with a part made up for them.
//!
//! SPI has no specification to cite. Where a behaviour comes from a part, tests
//! cite Winbond's W25Q16JV datasheet, revision H, by page, as its sections are
//! numbered unreliably. The test part's timing is made up, and the parts' own
//! tests hold them to their datasheets.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, State, Stop, Task, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};

use super::testing::{Controller, HALF};
use super::{
    Clock, ClockLabels, Deselected, Labels, Pins, QuadLabels, Requirements, Target, Timing,
};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

const TIMING: Timing = Timing {
    output_valid: ns(6),
    disable: ns(7),
    requirements: Requirements {
        clock: Clock { high: ns(10), low: ns(12) },
        data_setup: ns(2),
        deselect: ns(20),
    },
};

const LABELS: Labels = Labels {
    cs: "target /CS",
    clk: "target CLK",
    di: "target DI",
    clock: ClockLabels { high: "target CLK high", low: "target CLK low" },
    data_setup: "target DI before CLK↑",
    deselect: "target /CS high",
};

/// The slower clock the test part asks for after [`SLOW`].
const SLOW_CLOCK: Clock = Clock { high: ns(30), low: ns(30) };

static SLOW_LABELS: ClockLabels =
    ClockLabels { high: "target slow CLK high", low: "target slow CLK low" };

/// The byte after which the test part asks for [`SLOW_CLOCK`].
const SLOW: u8 = 0x5A;

/// A controller and the test part on one bus.
///
/// In each transfer the part takes a byte and answers with its complement,
/// and then with the byte itself, its low four bits unknown. Then it
/// ignores the clock. It keeps the bytes it took. The part is U1, and the
/// controller is the bench's, which it returns too.
fn bus(sim: &mut Sim, rails: Rails) -> (Controller, State<Vec<u8>>, ComponentId) {
    let mut net = |name: &str| sim.net_add(name);
    let pins = Pins { cs: net("CS"), clk: net("CLK"), di: net("DI"), r#do: net("DO") };
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut part = sim.build(u1);
    let mut target = Target::new(&mut part, pins, TIMING, &LABELS, Electrical::PLACEHOLDER);
    let taken = part.state(Vec::new());
    let mut kept = taken.clone();
    part.spawn(move |_| async move {
        loop {
            target.select().await;
            let _: Result<(), Deselected> = async {
                let byte = target.receive().await?;
                kept.with(|taken| taken.push(byte));
                if byte == SLOW {
                    target.retime(SLOW_CLOCK, &SLOW_LABELS);
                }
                target.send(!byte).await?;
                target.transmit(byte, 0x0F).await?;
                Err(target.ignore().await)
            }
            .await;
        }
    });
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    (Controller::on(&mut sim.build(bench), pins), taken, bench)
}

/// Run the simulation to the end of a task and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    sim.result_take(task).expect("the controller is done")
}

/// A byte on DI is taken MSB first on the rising edges of CLK, and the answer
/// goes out MSB first.
///
/// Page 19, "Instructions": "Data on the DI input is sampled on the rising edge
/// of clock with most significant bit (MSB) first." Page 9, "Standard SPI
/// Instructions": DO is read "on the falling edge of CLK".
#[test]
fn bytes_are_taken_most_significant_bit_first_and_answered_the_same_way() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, taken, bench) = bus(&mut sim, rails);
    let task =
        sim.build(bench).spawn(move |_| async move { controller.ask(&[0b1100_1010], 1).await });
    assert_eq!(finish(&mut sim, &task), [Some(0b0011_0101)]);
    assert_eq!(sim.with_state(&taken, |taken| taken.clone()), [0b1100_1010]);
}

/// A controller in SPI mode 3 transfers the same bytes as one in mode 0.
///
/// Page 9, "Standard SPI Instructions": "SPI bus operation Mode 0 (0,0) and 3
/// (1,1) are supported." They differ only in the level of CLK while /CS
/// changes.
#[test]
fn mode_3_works_as_mode_0_does() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, taken, bench) = bus(&mut sim, rails);
    let controller = controller.in_mode_3(&mut sim);
    let task = sim.build(bench).spawn(move |_| async move { controller.ask(&[0x81], 1).await });
    assert_eq!(finish(&mut sim, &task), [Some(0x7E)]);
    assert_eq!(sim.with_state(&taken, |taken| taken.clone()), [0x81]);
}

/// Bits that a part sends as unknown are driven on DO at a level nobody knows.
///
/// No document describes this. It is how a part says that it does not know what
/// its output is.
#[test]
fn unknown_bits_are_driven_to_a_level_nobody_knows() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, _, bench) = bus(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.select().await;
        controller.send(&[0xA0]).await;
        controller.receive().await;
        let mut levels = Vec::new();
        for _ in 0..8 {
            levels.push(controller.clock(false).await);
        }
        levels
    });
    let (high, low, unknown) = (Level::High, Level::Low, Level::Unknown);
    assert_eq!(finish(&mut sim, &task), [high, low, high, low, unknown, unknown, unknown, unknown]);
}

/// DO follows the falling edge of CLK by the output delay, and goes to high
/// impedance after /CS rises.
///
/// Page 7, "Chip Select (/CS)": "When /CS is high the device is deselected and
/// the Serial Data Output (DO, or IO0, IO1, IO2, IO3) pins are at high
/// impedance." Page 61 gives the W25Q16JV's delays, tCLQV, 6 ns, and tSHQZ, 7
/// ns, which the test part takes.
#[test]
fn do_follows_the_falling_clock_by_the_output_delay_and_is_released_after_deselect() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, _, bench) = bus(&mut sim, rails);
    // The answer to 0x0F is 0xF0: 1111_0000.
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.select().await;
        controller.send(&[0x0F]).await;
        let answer = cx.now();
        controller.receive().await;
        cx.delay(HALF).await;
        cx.drive(controller.cs, Drive::High);
        (answer, cx.now())
    });
    let (answer, deselected) = finish(&mut sim, &task);
    let cycle = HALF * 2;
    assert_eq!(
        sim.nets().history(controller.pins.r#do),
        [
            (Time::ZERO, Level::Floating),
            (answer + ns(6), Level::High),
            (answer + cycle * 4 + ns(6), Level::Low),
            (deselected + ns(7), Level::Floating),
        ]
    );
}

/// /CS rising ends a transfer after any bit, and the next transfer starts with
/// a new byte.
///
/// Page 19, "Instructions": "Instructions are initiated with the falling edge
/// of Chip Select (/CS)", and "All read instructions can be completed after any
/// clocked bit."
#[test]
fn deselect_ends_a_transfer_after_any_bit_and_the_next_starts_afresh() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, taken, bench) = bus(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.select().await;
        for _ in 0..3 {
            controller.clock(true).await;
        }
        controller.deselect().await;
        controller.ask(&[0x01], 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0xFE)]);
    assert_eq!(sim.with_state(&taken, |taken| taken.clone()), [0x01]);
}

/// A /CS that is low from the start selects nothing until it has been high.
///
/// Page 7, "Chip Select (/CS)": "After power-up, /CS must transition from high
/// to low before a new instruction will be accepted."
#[test]
fn a_cs_that_is_low_from_the_start_selects_nothing() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, taken, bench) = bus(&mut sim, rails);
    sim.drive(controller.cs, Drive::Low);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.send(&[0x01]).await;
        let ignored = controller.receive().await;
        controller.deselect().await;
        (ignored, controller.ask(&[0x02], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (None, vec![Some(0xFD)]));
    assert_eq!(sim.with_state(&taken, |taken| taken.clone()), [0x02]);
}

/// What stops a run in which the controller does `actions`, if it is a
/// finding: its kind, net and what noticed it.
fn finding_of<F: Future<Output = ()> + Send + 'static>(
    half: Time,
    actions: impl FnOnce(Controller) -> F,
) -> Option<(FindingKind, String, &'static str)> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (controller, _, bench) = bus(&mut sim, rails);
    let controller = Controller { half, ..controller };
    let actions = actions(controller);
    sim.build(bench).spawn(move |_| actions);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind, net: Some(net), by, .. },
            ..
        }) => Some((kind, net, by)),
        Ok(Stop::Deadline) => None,
        other => panic!("unexpected {other:?}"),
    }
}

/// A floating /CS or CLK during a transfer is a finding.
///
/// No document describes what a part does with a floating input. It works only
/// by luck.
#[test]
fn a_floating_cs_or_clk_during_a_transfer_is_a_finding() {
    let released = |pick: fn(Controller) -> DriverId| {
        finding_of(HALF, move |controller| async move {
            controller.select().await;
            controller.send(&[0x01]).await;
            controller.cx.drive(pick(controller), Drive::HighZ);
            controller.cx.delay(HALF).await;
        })
    };
    assert_eq!(
        released(|controller| controller.cs),
        Some((FindingKind::FloatingInput, "CS".into(), "target /CS"))
    );
    assert_eq!(
        released(|controller| controller.clk),
        Some((FindingKind::FloatingInput, "CLK".into(), "target CLK"))
    );
}

/// CLK high or low for less than the part asks is a finding.
///
/// Page 61 gives the W25Q16JV's limits of this kind, tCLH and tCLL. The test
/// part's are made up.
#[test]
fn a_short_clock_high_or_low_is_a_finding() {
    // Each level of CLK for `high`, then `low`, from the first rising
    // edge.
    let clocked = |high: Time, low: Time| {
        finding_of(HALF, move |controller| async move {
            let cx = controller.cx;
            controller.select().await;
            cx.delay(HALF).await;
            for _ in 0..8 {
                cx.drive(controller.clk, Drive::High);
                cx.delay(high).await;
                cx.drive(controller.clk, Drive::Low);
                cx.delay(low).await;
            }
        })
    };
    assert_eq!(clocked(ns(10), ns(12)), None);
    assert_eq!(
        clocked(ns(9), ns(12)),
        Some((FindingKind::PulseDuration, "CLK".into(), "target CLK high"))
    );
    assert_eq!(
        clocked(ns(10), ns(11)),
        Some((FindingKind::PulseDuration, "CLK".into(), "target CLK low"))
    );
}

/// A level of CLK that began before /CS fell is not checked.
///
/// The clock's high and low times matter only within a transfer, which /CS
/// falling begins (page 19, "Instructions").
#[test]
fn a_clock_level_that_began_before_select_is_not_checked() {
    let finding = finding_of(HALF, |controller| async move {
        let cx = controller.cx;
        cx.delay(HALF).await;
        cx.drive(controller.clk, Drive::High);
        cx.delay(ns(1)).await;
        cx.drive(controller.cs, Drive::Low);
        cx.delay(ns(1)).await;
        cx.drive(controller.clk, Drive::Low);
        cx.delay(HALF).await;
    });
    assert_eq!(finding, None);
}

/// A part can ask for a slower clock for the rest of a transfer.
///
/// Page 61: the W25Q16JV asks for a slower clock in a Read Data (03h)
/// instruction, fR and tCRLH, tCRLL, than in the others. The test part's limits
/// are made up.
#[test]
fn a_part_can_ask_for_a_slower_clock_until_deselect() {
    let clocked = |byte: u8, half: Time| {
        finding_of(half, move |controller| async move {
            controller.ask(&[byte], 1).await;
            Controller { half: ns(12), ..controller }.ask(&[0x00], 1).await;
        })
    };
    assert_eq!(clocked(SLOW, ns(30)), None);
    assert_eq!(clocked(0x00, ns(29)), None);
    assert_eq!(
        clocked(SLOW, ns(29)),
        Some((FindingKind::PulseDuration, "CLK".into(), "target slow CLK high"))
    );
}

/// DI that changes sooner than the set-up time before CLK rises is a finding.
///
/// Page 61 gives the W25Q16JV's limit of this kind, tDVCH. The test part's is
/// made up.
#[test]
fn di_that_changes_too_soon_before_the_rising_clock_is_a_finding() {
    let changed = |before: Time| {
        finding_of(HALF, move |controller| async move {
            let cx = controller.cx;
            controller.select().await;
            cx.delay(HALF - before).await;
            cx.drive(controller.di, Drive::High);
            cx.delay(before).await;
            cx.drive(controller.clk, Drive::High);
            cx.delay(HALF).await;
        })
    };
    assert_eq!(changed(ns(2)), None);
    assert_eq!(
        changed(ns(1)),
        Some((FindingKind::SetupTime, "DI".into(), "target DI before CLK↑"))
    );
}

/// /CS high for less than the deselect time between transfers is a finding.
///
/// Page 61 gives the W25Q16JV's limits of this kind, tSHSL1 and tSHSL2. The
/// test part's is made up.
#[test]
fn a_short_deselect_between_transfers_is_a_finding() {
    let deselected = |high: Time| {
        finding_of(HALF, move |controller| async move {
            let cx = controller.cx;
            controller.select().await;
            controller.send(&[0x01]).await;
            cx.drive(controller.cs, Drive::High);
            cx.delay(high).await;
            cx.drive(controller.cs, Drive::Low);
            cx.delay(HALF).await;
        })
    };
    assert_eq!(deselected(ns(20)), None);
    assert_eq!(
        deselected(ns(19)),
        Some((FindingKind::PulseDuration, "CS".into(), "target /CS high"))
    );
}

/// A byte sent with `transmit_loaded` is loaded at the falling edge before its
/// first bit, and taken at the rising edge after it, unless /CS rises in
/// between.
///
/// No document describes this. A controller in SPI mode 0 lets CLK fall after
/// its last bit, as page 9, "Standard SPI Instructions", shows, so a part that
/// loads its next byte there has it loaded without anyone taking it.
#[test]
fn a_loaded_byte_is_taken_only_once_its_first_bit_is_clocked_in() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let mut net = |name: &str| sim.net_add(name);
    let pins = Pins { cs: net("CS"), clk: net("CLK"), di: net("DI"), r#do: net("DO") };
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut part = sim.build(u1);
    let mut target = Target::new(&mut part, pins, TIMING, &LABELS, Electrical::PLACEHOLDER);
    // When each byte was loaded and taken, by its number.
    let events = part.state(Vec::new());
    let (mut loads, mut takes) = (events.clone(), events.clone());
    let cx = part.cx();
    part.spawn(move |_| async move {
        target.select().await;
        target.receive().await.expect("the controller sends a byte");
        for number in 0u8.. {
            let load = || {
                loads.with(|events| events.push(("loaded", number, cx.now())));
                (0xC3 ^ number, 0, number)
            };
            let taken = |number| takes.with(|events| events.push(("taken", number, cx.now())));
            if target.transmit_loaded(load, taken).await.is_err() {
                break;
            }
        }
    });
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), pins);
    let task = sim.build(bench).spawn(move |_| async move { controller.ask(&[0x00], 2).await });
    assert_eq!(finish(&mut sim, &task), [Some(0xC3), Some(0xC2)]);
    // /CS falls at HALF. CLK rises at the end of the next HALF, and falls
    // HALF later, for each bit.
    let rise = |bit: u64| HALF * (2 * bit + 2);
    let fall = |bit: u64| rise(bit) + HALF;
    assert_eq!(
        sim.with_state(&events, |events| events.clone()),
        [
            ("loaded", 0, fall(7)),
            ("taken", 0, rise(8)),
            ("loaded", 1, fall(15)),
            ("taken", 1, rise(16)),
            ("loaded", 2, fall(23)),
        ]
    );
}

/// What [`wide_bus`]'s part saw of a transfer: the bytes, and the clocks.
type Seen = Vec<(Vec<u8>, u64)>;

/// A controller with four data lines, and a part that has them too.
///
/// In each transfer the part takes one byte on IO1 and IO0, sends its
/// complement on them, and then two bits that nobody knows. It wants /CS high
/// for 40 ns after a transfer of four clocks. Returns the drivers of IO0 and
/// IO1, the nets of IO0 to IO3 and what the part saw.
fn wide_bus(sim: &mut Sim) -> (Controller, [DriverId; 2], [NetId; 4], State<Seen>, ComponentId) {
    let rails = sim.rails_add("VCC", "GND");
    let mut net = |name: &str| sim.net_add(name);
    let pins = Pins { cs: net("CS"), clk: net("CLK"), di: net("IO0"), r#do: net("IO1") };
    let [io2, io3] = [net("IO2"), net("IO3")];
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let mut part = sim.build(u1);
    let mut target = Target::new(&mut part, pins, TIMING, &LABELS, Electrical::PLACEHOLDER)
        .with_four_lines(&mut part, io2, io3, &QUAD_LABELS);
    let seen = part.state(Vec::new());
    let mut kept = seen.clone();
    part.spawn(move |_| async move {
        loop {
            target.select().await;
            let mut bytes = Vec::new();
            let _: Result<(), Deselected> = async {
                let byte = target.dual_receive().await?;
                bytes.push(byte);
                target.dual_send(!byte).await?;
                target.dual_send_unknown().await
            }
            .await;
            // Twice, as it returns at once when the transfer is over.
            target.ignore().await;
            target.ignore().await;
            if target.clocks() == 4 {
                target.deselect_set(ns(40), "target /CS high after a write");
            }
            kept.with(|seen| seen.push((bytes, target.clocks())));
        }
    });
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut bench_part = sim.build(bench);
    let controller = Controller::on(&mut bench_part, pins);
    let io1 = bench_part.driver_add(pins.r#do, Electrical::PLACEHOLDER);
    (controller, [controller.di, io1], [pins.di, pins.r#do, io2, io3], seen, bench)
}

const QUAD_LABELS: QuadLabels = QuadLabels {
    io: ["target IO0", "target IO1", "target IO2", "target IO3"],
    data_setup: "target IO before CLK↑",
};

/// One clock with `bits` on IO1 and IO0, or with none, and the levels of `nets`
/// at its rising edge.
async fn wide_clock(
    controller: Controller,
    ios: [DriverId; 2],
    nets: [NetId; 4],
    bits: Option<u8>,
) -> [Level; 4] {
    let Controller { cx, clk, half, .. } = controller;
    for (io, driver) in ios.into_iter().enumerate() {
        let drive = match bits.map(|bits| bits >> io & 1) {
            Some(0) => Drive::Low,
            Some(_) => Drive::High,
            None => Drive::HighZ,
        };
        cx.drive(driver, drive);
    }
    cx.delay(half).await;
    cx.drive(clk, Drive::High);
    let levels = nets.map(|net| cx.level(net));
    cx.delay(half).await;
    cx.drive(clk, Drive::Low);
    for driver in ios {
        cx.drive(driver, Drive::HighZ);
    }
    levels
}

/// On two data lines a byte takes four clocks, with IO1 as the higher bit, and
/// IO2 and IO3 stay as they are.
///
/// Pages 27 and 30 show it for the W25Q16JV's Fast Read Dual Output and Dual
/// I/O: IO1 has bits 7, 5, 3 and 1, and IO0 bits 6, 4, 2 and 0.
#[test]
fn a_byte_on_two_lines_takes_four_clocks_with_io1_the_higher() {
    let mut sim = Sim::new();
    let (controller, ios, nets, seen, bench) = wide_bus(&mut sim);
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.select().await;
        for bits in [0b11, 0b01, 0b10, 0b00] {
            wide_clock(controller, ios, nets, Some(bits)).await;
        }
        let mut levels = Vec::new();
        for _ in 0..5 {
            levels.push(wide_clock(controller, ios, nets, None).await);
        }
        controller.deselect().await;
        levels.push(nets.map(|net| cx.level(net)));
        levels
    });
    let (high, low, none) = (Level::High, Level::Low, Level::Floating);
    assert_eq!(
        finish(&mut sim, &task),
        [
            [low, low, none, none],
            [low, high, none, none],
            [high, low, none, none],
            [high, high, none, none],
            [Level::Unknown, Level::Unknown, none, none],
            [none; 4],
        ]
    );
    assert_eq!(sim.with_state(&seen, |seen| seen.clone()), [(vec![0b1101_1000], 9)]);
}

/// The clocks of a transfer count from its start, those of a part of a byte
/// too.
#[test]
fn the_clocks_of_each_transfer_are_counted() {
    let mut sim = Sim::new();
    let (controller, ios, nets, seen, bench) = wide_bus(&mut sim);
    let task = sim.build(bench).spawn(move |_| async move {
        for clocks in [3, 0, 4] {
            controller.select().await;
            for _ in 0..clocks {
                wide_clock(controller, ios, nets, Some(0)).await;
            }
            controller.deselect().await;
        }
    });
    finish(&mut sim, &task);
    let seen = sim.with_state(&seen, |seen| seen.clone());
    assert_eq!(seen, [(vec![], 3), (vec![], 0), (vec![0], 4)]);
}

/// A part can want /CS high for longer after one transfer, and only that one.
///
/// Page 61 has such a limit for the W25Q16JV, tSHSL2 "for Erase or Program or
/// Write". The test part's is made up.
#[test]
fn a_part_can_ask_for_a_longer_deselect_after_a_transfer() {
    let finding = |transfers: &'static [(u32, u64)]| {
        let mut sim = Sim::new();
        let (controller, ios, nets, _, bench) = wide_bus(&mut sim);
        sim.build(bench).spawn(move |cx| async move {
            cx.delay(HALF).await;
            for &(clocks, high) in transfers {
                cx.drive(controller.cs, Drive::Low);
                cx.delay(HALF).await;
                for _ in 0..clocks {
                    wide_clock(controller, ios, nets, Some(0)).await;
                }
                cx.drive(controller.cs, Drive::High);
                cx.delay(ns(high)).await;
            }
            cx.drive(controller.cs, Drive::Low);
            cx.delay(HALF).await;
        });
        match sim.run_until(Time::from_us(10)) {
            Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => Some(by),
            result => {
                assert_eq!(result, Ok(Stop::Deadline));
                None
            }
        }
    };
    assert_eq!(finding(&[(4, 40), (3, 20)]), None);
    assert_eq!(finding(&[(4, 39)]), Some("target /CS high after a write"));
    assert_eq!(finding(&[(4, 40), (3, 19)]), Some("target /CS high"));
}
