//! Tests cite Winbond's W25Q16JV datasheet, revision H, by page: its
//! sections are numbered unreliably.

use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Fault, FindingKind};

use super::{Part, Pins, SIZE, Timing, UNMODELLED, add};
use crate::spi;
use crate::spi::testing::{Controller, HALF};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The byte at each address of the image the benches use.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// One W25Q16JV with a 1024-byte image, a controller in SPI mode 0, and a
/// driver of /HOLD. The controller holds /CS high and the clock low, and
/// /WP and /HOLD are high.
fn bench_with_hold(sim: &mut Sim, part: Part) -> (Controller, DriverId) {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        cs: net("CS"),
        clk: net("CLK"),
        di: net("DI"),
        r#do: net("DO"),
        wp: net("WP"),
        hold: net("HOLD"),
    };
    let image: Vec<u8> = (0..1024).map(image_byte).collect();
    add(sim, pins, part, Timing::MAX_3V0, &image);
    let bus = spi::Pins { cs: pins.cs, clk: pins.clk, di: pins.di, r#do: pins.r#do };
    let hold = sim.add_driver(pins.hold);
    let wp = sim.add_driver(pins.wp);
    for driver in [hold, wp] {
        sim.drive(driver, Drive::High);
    }
    (Controller::on(sim, bus), hold)
}

/// One W25Q16JV as [`bench_with_hold`] has it, and its controller.
fn bench(sim: &mut Sim, part: Part) -> Controller {
    bench_with_hold(sim, part).0
}

/// Run the simulation to the end of a task and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// Run a bench that sends `bytes` as one instruction and clocks one more
/// byte, and return what stops the run.
fn fault_of(part: Part, bytes: &'static [u8]) -> Fault {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, part);
    sim.spawn(move |_| async move {
        controller.ask(bytes, 1).await;
    });
    sim.run_until(Time::from_ms(1)).expect_err("the run stops with a fault")
}

/// Page 26, "Read Data (03h)": after the code and a 24-bit address, "the
/// data byte of the addressed memory location will be shifted out", and
/// "the address is automatically incremented to the next higher address
/// after each byte".
#[test]
fn read_data_shifts_out_the_addressed_byte_and_then_the_ones_after_it() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    let task =
        sim.spawn(move |_| async move { controller.ask(&[0x03, 0x00, 0x01, 0xFE], 4).await });
    let expected: Vec<_> = (0x1FE..0x202).map(|address| Some(image_byte(address))).collect();
    assert_eq!(finish(&mut sim, &task), expected);
}

/// Page 8, "Standard SPI Instructions": "SPI bus operation Mode 0 (0,0)
/// and 3 (1,1) are supported". In mode 3 "the CLK signal is normally high
/// on the falling and rising edges of /CS".
#[test]
fn mode_3_reads_as_mode_0_does() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq).in_mode_3(&mut sim);
    let task =
        sim.spawn(move |_| async move { controller.ask(&[0x03, 0x00, 0x00, 0x10], 2).await });
    assert_eq!(finish(&mut sim, &task), [Some(image_byte(0x10)), Some(image_byte(0x11))]);
}

/// Page 7, "Chip Select (/CS)": "When /CS is high the device is deselected
/// and the Serial Data Output" pins "are at high impedance". Figure 14,
/// page 26: DO is at high impedance until the data. Page 61: tCLQV, clock
/// low to output valid, is 6 ns at most, and tSHQZ, the output disable
/// time, 7 ns.
#[test]
fn the_output_follows_the_falling_clock_and_is_released_after_deselect() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    // The byte at address 0x53 is 0x48: 0100_1000.
    assert_eq!(image_byte(0x53), 0b0100_1000);
    let task = sim.spawn(move |cx| async move {
        controller.select().await;
        controller.send(&[0x03, 0x00, 0x00, 0x53]).await;
        let data = cx.now();
        controller.receive().await;
        cx.delay(HALF).await;
        cx.drive(controller.cs, Drive::High);
        (data, cx.now())
    });
    let (data, deselected) = finish(&mut sim, &task);
    let cycle = HALF * 2;
    assert_eq!(
        sim.nets().history(controller.pins.r#do),
        [
            (Time::ZERO, Level::Floating),
            (data + ns(6), Level::Low),
            (data + cycle + ns(6), Level::High),
            (data + cycle + cycle + ns(6), Level::Low),
            (data + cycle + cycle + cycle + cycle + ns(6), Level::High),
            (data + cycle + cycle + cycle + cycle + cycle + ns(6), Level::Low),
            (deselected + ns(7), Level::Floating),
        ]
    );
}

/// Page 23, "Read Status Register-1 (05h), Status Register-2 (35h)": "The
/// Status Register can be read continuously". Pages 11 to 14: the factory
/// defaults of the writable bits are 0, except QE, S9, which is "a 1
/// (factory fixed default for part numbers with ordering options “IQ”
/// &”JQ”)" and 0 for "IM" and "JM". BUSY and WEL are 0 after power-up.
#[test]
fn the_status_registers_read_their_factory_defaults_again_and_again() {
    for (part, code, status) in [
        (Part::Iq, 0x05, 0x00),
        (Part::Iq, 0x35, 0x02),
        (Part::Im, 0x05, 0x00),
        (Part::Im, 0x35, 0x00),
    ] {
        let mut sim = Sim::new();
        let controller = bench(&mut sim, part);
        let task = sim.spawn(move |_| async move { controller.ask(&[code], 3).await });
        assert_eq!(finish(&mut sim, &task), [Some(status); 3], "{part:?} {code:#x}");
    }
}

/// Page 47, "Read JEDEC ID (9Fh)": the "Manufacturer ID byte for Winbond
/// (EFh) and two Device ID bytes, Memory Type (ID15-ID8) and Capacity
/// (ID7-ID0) are then shifted out". Page 19: 4015h for the IQ and JQ
/// parts, 7015h for IM and JM.
#[test]
fn the_jedec_id_names_winbond_and_the_part() {
    for (part, id) in [(Part::Iq, [0xEF, 0x40, 0x15]), (Part::Im, [0xEF, 0x70, 0x15])] {
        let mut sim = Sim::new();
        let controller = bench(&mut sim, part);
        let task = sim.spawn(move |_| async move { controller.ask(&[0x9F], 3).await });
        assert_eq!(finish(&mut sim, &task), id.map(Some), "{part:?}");
    }
}

/// The datasheet does not say what follows the three bytes of the JEDEC
/// ID: note 2 on page 21, about answers that repeat, is not on this
/// instruction.
#[test]
fn nobody_knows_what_follows_the_jedec_id() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        controller.select().await;
        controller.send(&[0x9F]).await;
        for _ in 0..3 {
            controller.receive().await;
        }
        controller.clock(false).await
    });
    assert_eq!(finish(&mut sim, &task), Level::Unknown);
}

/// Page 19, "Instructions": "Instructions are completed with the rising
/// edge of edge /CS", and "All read instructions can be completed after
/// any clocked bit".
#[test]
fn an_instruction_can_end_after_any_bit_and_the_next_starts_afresh() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        controller.select().await;
        controller.send(&[0x03, 0x00, 0x00, 0x00]).await;
        for _ in 0..3 {
            controller.clock(false).await;
        }
        controller.deselect().await;
        controller.ask(&[0x9F], 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0xEF)]);
}

/// Page 7, "Chip Select (/CS)": "After power-up, /CS must transition from
/// high to low before a new instruction will be accepted."
#[test]
fn nothing_is_accepted_until_cs_has_fallen_once() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    sim.drive(controller.cs, Drive::Low);
    let task = sim.spawn(move |_| async move {
        controller.send(&[0x9F]).await;
        let ignored = controller.receive().await;
        controller.deselect().await;
        (ignored, controller.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (None, vec![Some(0xEF)]));
}

/// The memory is 16 Mbit, page 4. Page 33: memory that was never
/// programmed is in "the erased state of all 1s (FFh)". The datasheet has
/// no address beyond the last and does not say that addresses wrap, so
/// nobody knows what is read there.
#[test]
fn the_memory_after_the_image_is_erased_and_ends_at_2_mbyte() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        let after_image = controller.ask(&[0x03, 0x00, 0x04, 0x00], 1).await;
        let last = controller.ask(&[0x03, 0x1F, 0xFF, 0xFF], 1).await;
        (after_image, last)
    });
    assert_eq!(finish(&mut sim, &task), (vec![Some(0xFF)], vec![Some(0xFF)]));
    assert_eq!(SIZE, 16 * 1024 * 1024 / 8);

    for bytes in [[0x03, 0x1F, 0xFF, 0xFF, 0x00], [0x03, 0x20, 0x00, 0x00, 0x00]] {
        let mut sim = Sim::new();
        let controller = bench(&mut sim, Part::Iq);
        let task = sim.spawn(move |_| async move {
            controller.select().await;
            controller.send(&bytes).await;
            controller.clock(false).await
        });
        assert_eq!(finish(&mut sim, &task), Level::Unknown, "{bytes:x?}");
    }
}

/// Pages 20 and 21 list the instruction set. What is in it and has no
/// model stops the run and is named.
#[test]
fn an_instruction_without_a_model_stops_the_run_and_is_named() {
    assert_eq!(
        fault_of(Part::Iq, &[0xEB]),
        Fault::Unmodelled { what: "the W25Q16JV's Fast Read Quad I/O (EBh)" }
    );
    for &(code, what) in UNMODELLED {
        assert!(![0x03, 0x05, 0x35, 0x9F, 0xFF].contains(&code), "{code:#x} has a model");
        assert!(what.contains(&format!("({code:02X}h)")), "{what} is not {code:#x}");
        let bytes: &'static [u8] = vec![code].leak();
        assert_eq!(fault_of(Part::Iq, bytes), Fault::Unmodelled { what });
    }
    // The tables have 43 codes, and four of them have a model.
    assert_eq!(UNMODELLED.len(), 43 - 4);
}

/// A code that pages 20 and 21 do not list is not an instruction, and the
/// datasheet does not say what the chip does with it.
#[test]
fn a_code_that_is_not_an_instruction_is_undefined() {
    assert_eq!(
        fault_of(Part::Iq, &[0x00]),
        Fault::Undefined { what: "what a W25Q16JV does with a code that is not an instruction" }
    );
}

/// FFh is not in the tables on pages 20 and 21. The RP2040's boot ROM
/// sends it before it reads, and boards with this chip boot: hardware
/// ignores it.
#[test]
fn ffh_is_ignored_until_deselect() {
    let mut sim = Sim::new();
    let controller = bench(&mut sim, Part::Iq);
    let task = sim.spawn(move |_| async move {
        let ignored = controller.ask(&[0xFF, 0xFF, 0x9F], 1).await;
        (ignored, controller.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (vec![None], vec![Some(0xEF)]));
}

/// Page 7, "HOLD (/HOLD)": "When /HOLD is brought low, while /CS is low,
/// the DO pin will be at high impedance and signals on the DI and CLK
/// pins will be ignored". That has no model. "When the QE bit of Status
/// Register-2 is set for Quad I/O, the /HOLD pin function is not
/// available".
#[test]
fn a_low_hold_is_not_modelled_and_does_nothing_with_quad_enable_set() {
    let run = |part: Part| {
        let mut sim = Sim::new();
        let (controller, hold) = bench_with_hold(&mut sim, part);
        sim.drive(hold, Drive::Low);
        let task = sim.spawn(move |_| async move { controller.ask(&[0x9F], 1).await });
        sim.run_until(Time::from_ms(1)).map(|_| sim.take_result(&task))
    };
    assert_eq!(run(Part::Iq), Ok(Some(vec![Some(0xEF)])));
    assert_eq!(run(Part::Im), Err(Fault::Unmodelled { what: "the W25Q16JV's /HOLD" }));
}

/// What stops a run in which the controller does `actions`, if it is a
/// finding: its kind, net and what noticed it.
fn finding_of<F: Future<Output = ()> + Send + 'static>(
    part: Part,
    half: Time,
    actions: impl FnOnce(Controller) -> F,
) -> Option<(FindingKind, String, &'static str)> {
    let mut sim = Sim::new();
    let controller = Controller { half, ..bench(&mut sim, part) };
    let actions = actions(controller);
    sim.spawn(move |_| actions);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Finding { kind, net: Some(net), by, .. }) => Some((kind, net, by)),
        Ok(Stop::Deadline) => None,
        other => panic!("unexpected {other:?}"),
    }
}

/// With Quad Enable 0, /HOLD is an input that matters.
#[test]
fn a_floating_hold_is_a_finding_while_quad_enable_is_0() {
    let floating = |part: Part| {
        let mut sim = Sim::new();
        let (controller, hold) = bench_with_hold(&mut sim, part);
        sim.drive(hold, Drive::HighZ);
        sim.spawn(move |_| async move {
            controller.ask(&[0x9F], 1).await;
        });
        sim.run_until(Time::from_ms(1))
    };
    assert_eq!(floating(Part::Iq), Ok(Stop::Deadline));
    assert!(matches!(
        floating(Part::Im),
        Err(Fault::Finding { kind: FindingKind::FloatingInput, net: Some(net), by: "W25Q16JV /HOLD", .. })
            if net == "HOLD"
    ));
}

/// A /CS or CLK that stops being driven during an instruction is a
/// finding.
#[test]
fn a_floating_cs_or_clk_during_an_instruction_is_a_finding() {
    let released = |pick: fn(Controller) -> DriverId| {
        finding_of(Part::Iq, HALF, move |controller| async move {
            controller.select().await;
            controller.send(&[0x9F]).await;
            controller.cx.drive(pick(controller), Drive::HighZ);
            controller.cx.delay(HALF).await;
        })
    };
    assert_eq!(
        released(|controller| controller.cs),
        Some((FindingKind::FloatingInput, "CS".into(), "W25Q16JV /CS"))
    );
    assert_eq!(
        released(|controller| controller.clk),
        Some((FindingKind::FloatingInput, "CLK".into(), "W25Q16JV CLK"))
    );
}

/// Page 61: the clock's high and low times are at least 45% of the period
/// of the highest clock frequency, 133 MHz at 3.0 V to 3.6 V: 3.384 ns.
#[test]
fn a_clock_level_shorter_than_45_percent_of_the_fastest_period_is_a_finding() {
    let clocked = |half: Time| {
        finding_of(Part::Iq, half, |controller| async move {
            controller.ask(&[0x05], 1).await;
        })
    };
    assert_eq!(clocked(Time::from_ps(3384)), None);
    assert_eq!(
        clocked(Time::from_ps(3383)),
        Some((FindingKind::PulseDuration, "CLK".into(), "W25Q16JV CLK high"))
    );
}

/// Page 61: the "Clock frequency for Read Data instruction (03h)" is 50
/// MHz at most, and its clock high and low times 45% of that period: 9 ns.
#[test]
fn read_data_needs_a_slower_clock_than_the_other_instructions() {
    let read = |half: Time| {
        finding_of(Part::Iq, half, |controller| async move {
            controller.ask(&[0x03, 0x00, 0x00, 0x00], 1).await;
        })
    };
    assert_eq!(read(ns(9)), None);
    assert_eq!(
        read(ns(8)),
        Some((FindingKind::PulseDuration, "CLK".into(), "W25Q16JV CLK high, Read Data"))
    );
}

/// Page 61: tDVCH, the data in set-up time, is 1 ns.
#[test]
fn di_that_changes_less_than_1_ns_before_the_rising_clock_is_a_finding() {
    let changed = |before: Time| {
        finding_of(Part::Iq, HALF, move |controller| async move {
            controller.select().await;
            controller.cx.delay(HALF - before).await;
            controller.cx.drive(controller.di, Drive::High);
            controller.cx.delay(before).await;
            controller.cx.drive(controller.clk, Drive::High);
            controller.cx.delay(HALF).await;
        })
    };
    assert_eq!(changed(ns(1)), None);
    assert_eq!(
        changed(Time::from_ps(999)),
        Some((FindingKind::SetupTime, "DI".into(), "W25Q16JV DI before CLK↑"))
    );
}

/// Page 61: tSHSL1, the /CS deselect time, is 10 ns.
#[test]
fn cs_high_for_less_than_10_ns_between_instructions_is_a_finding() {
    let deselected = |high: Time| {
        finding_of(Part::Iq, HALF, move |controller| async move {
            controller.select().await;
            controller.send(&[0x05]).await;
            controller.cx.drive(controller.cs, Drive::High);
            controller.cx.delay(high).await;
            controller.cx.drive(controller.cs, Drive::Low);
            controller.cx.delay(HALF).await;
        })
    };
    assert_eq!(deselected(ns(10)), None);
    assert_eq!(
        deselected(ns(9)),
        Some((FindingKind::PulseDuration, "CS".into(), "W25Q16JV /CS high"))
    );
}
