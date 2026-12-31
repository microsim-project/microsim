//! Tests cite Winbond's W25Q16JV datasheet, revision H, by page: its
//! sections are numbered unreliably.

use std::collections::BTreeSet;

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::spi;
use microsim_proto::spi::testing::{Controller, HALF};

use super::{Flash, PARAMETERS, Part, Pins, SIZE, Timing, W25Q16JV_M, W25Q16JV_Q, add, pinout};
use crate::description::testing::Bench;

mod reads;
mod registers;
mod writes;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The byte at each address of the image the benches use.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// A controller that can use all four data lines: IO0 to IO3, which are
/// DI, DO, /WP and /HOLD.
#[derive(Clone, Copy)]
struct Wide {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    /// The controller's drivers on IO0 to IO3.
    io: [DriverId; 4],
    nets: [NetId; 4],
}

/// One W25Q16JV with a 1024-byte image, and a controller in SPI mode 0
/// that can use all four data lines. It holds /CS high and the clock low,
/// /WP and /HOLD are high, and it does not drive DO.
fn wide_bench(sim: &mut Sim, part: Part, rails: Rails) -> Wide {
    flash_bench(sim, part, rails).0
}

/// The same, with the chip.
fn flash_bench(sim: &mut Sim, part: Part, rails: Rails) -> (Wide, Flash) {
    let mut net = |name: &str| sim.net_add(name);
    let pins = Pins {
        cs: net("CS"),
        clk: net("CLK"),
        di: net("DI"),
        r#do: net("DO"),
        wp: net("WP"),
        hold: net("HOLD"),
    };
    let image: Vec<u8> = (0..1024).map(image_byte).collect();
    let u1 = sim.component_add("U1", Some("W25Q16JV"));
    sim.rails_set(u1, rails);
    let flash = add(&mut sim.build(u1), pins, part, Timing::MAX_3V0, &image);
    let bus = spi::Pins { cs: pins.cs, clk: pins.clk, di: pins.di, r#do: pins.r#do };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), bus);
    let [r#do, wp, hold] = [pins.r#do, pins.wp, pins.hold]
        .map(|net| sim.build(bench).driver_add(net, Electrical::PLACEHOLDER));
    for driver in [hold, wp] {
        sim.drive(driver, Drive::High);
    }
    let nets = [pins.di, pins.r#do, pins.wp, pins.hold];
    (Wide { bench, controller, io: [controller.di, r#do, wp, hold], nets }, flash)
}

/// One W25Q16JV as [`wide_bench`] has it, with its controller and a
/// driver of /HOLD.
fn bench_with_hold(sim: &mut Sim, part: Part, rails: Rails) -> (ComponentId, Controller, DriverId) {
    let wide = wide_bench(sim, part, rails);
    (wide.bench, wide.controller, wide.io[3])
}

impl Wide {
    /// One clock cycle with four bits on IO3 to IO0, or with none of them
    /// driven. Returns what IO0 to IO3 show at the rising edge.
    async fn quad_clock(self, bits: Option<u8>) -> [Level; 4] {
        let Controller { cx, clk, half, mode_3, .. } = self.controller;
        if mode_3 {
            cx.drive(clk, Drive::Low);
        }
        for (n, driver) in self.io.into_iter().enumerate() {
            let drive = match bits {
                Some(bits) if bits >> n & 1 != 0 => Drive::High,
                Some(_) => Drive::Low,
                None => Drive::HighZ,
            };
            cx.drive(driver, drive);
        }
        cx.delay(half).await;
        cx.drive(clk, Drive::High);
        let levels = self.nets.map(|net| cx.level(net));
        cx.delay(half).await;
        if !mode_3 {
            cx.drive(clk, Drive::Low);
        }
        levels
    }

    /// Send bytes on IO3 to IO0, four bits per clock.
    async fn quad_send(self, bytes: &[u8]) {
        for byte in bytes {
            self.quad_clock(Some(byte >> 4)).await;
            self.quad_clock(Some(byte & 0xF)).await;
        }
    }

    /// The next byte on IO3 to IO0, or `None` if one of them is not a
    /// plain 0 or 1.
    async fn quad_receive(self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..2 {
            for level in self.quad_clock(None).await.into_iter().rev() {
                byte = byte << 1 | u8::from(level.bit()?);
            }
        }
        Some(byte)
    }

    /// The rest of a Fast Read Quad I/O after its code, if it has one:
    /// the address and mode bits, the four dummy clocks and `count` bytes
    /// of data. Returns the pins during each dummy clock, and the data.
    async fn quad_read(
        self,
        address: u32,
        mode: u8,
        count: usize,
    ) -> ([[Level; 4]; 4], Vec<Option<u8>>) {
        let [_, high, middle, low] = address.to_be_bytes();
        self.quad_send(&[high, middle, low, mode]).await;
        let mut dummies = [[Level::Low; 4]; 4];
        for dummy in &mut dummies {
            *dummy = self.quad_clock(None).await;
        }
        let mut data = Vec::new();
        for _ in 0..count {
            data.push(self.quad_receive().await);
        }
        (dummies, data)
    }
}

/// One W25Q16JV as [`bench_with_hold`] has it: the bench and its controller.
fn bench(sim: &mut Sim, part: Part, rails: Rails) -> (ComponentId, Controller) {
    let (bench, controller, _) = bench_with_hold(sim, part, rails);
    (bench, controller)
}

/// Run the simulation to the end of a task and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    sim.result_take(task).expect("the bench is done")
}

/// Run a bench that sends `bytes` as one instruction and clocks one more
/// byte, and return the fault U1 stops the run with.
fn fault_of(part: Part, bytes: &'static [u8]) -> ComponentFault {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, part, rails);
    sim.build(bench).spawn(move |_| async move {
        controller.ask(bytes, 1).await;
    });
    of_u1(sim.run_until(Time::from_ms(1)).expect_err("the run stops with a fault"))
}

/// Read Data shifts out the addressed byte and then the bytes after it.
///
/// Page 26, "Read Data (03h)": after the code and a 24-bit address, "the data
/// byte of the addressed memory location will be shifted out", and the address
/// is "automatically incremented to the next higher address after each byte".
#[test]
fn read_data_shifts_out_the_addressed_byte_and_then_the_ones_after_it() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim
        .build(bench)
        .spawn(move |_| async move { controller.ask(&[0x03, 0x00, 0x01, 0xFE], 4).await });
    let expected: Vec<_> = (0x1FE..0x202).map(|address| Some(image_byte(address))).collect();
    assert_eq!(finish(&mut sim, &task), expected);
}

/// A read in SPI mode 3 gives what one in mode 0 does.
///
/// Page 9, "Standard SPI Instructions": "SPI bus operation Mode 0 (0,0) and 3
/// (1,1) are supported". In mode 3 "the CLK signal is normally high on the
/// falling and rising edges of /CS".
#[test]
fn mode_3_reads_as_mode_0_does() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    let controller = wide.controller.in_mode_3(&mut sim);
    let task = sim
        .build(wide.bench)
        .spawn(move |_| async move { controller.ask(&[0x03, 0x00, 0x00, 0x10], 2).await });
    assert_eq!(finish(&mut sim, &task), [Some(image_byte(0x10)), Some(image_byte(0x11))]);
}

/// DO follows the falling clock by tCLQV and goes to high impedance tSHQZ after
/// /CS rises.
///
/// Page 7, "Chip Select (/CS)": "When /CS is high the device is deselected and
/// the Serial Data Output" pins "are at high impedance". Figure 14, page 26: DO
/// is at high impedance until the data. Page 61: tCLQV, clock low to output
/// valid, is 6 ns at most, and tSHQZ, the output disable time, 7 ns.
#[test]
fn the_output_follows_the_falling_clock_and_is_released_after_deselect() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    // The byte at address 0x53 is 0x48: 0100_1000.
    assert_eq!(image_byte(0x53), 0b0100_1000);
    let task = sim.build(bench).spawn(move |cx| async move {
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

/// Status Registers 1 and 2 read their factory defaults, again for as long as
/// the clock runs.
///
/// Page 23, "Read Status Register-1 (05h), Status Register-2 (35h)": "The
/// Status Register can be read continuously". Pages 11 to 14: the factory
/// defaults of the writable bits are 0, except QE, S9, which is "a 1 (factory
/// fixed default for part numbers with ordering options “IQ” &”JQ”)" and
/// 0 for "IM" and "JM". BUSY and WEL are 0 after power-up.
#[test]
fn the_status_registers_read_their_factory_defaults_again_and_again() {
    for (part, code, status) in [
        (Part::Iq, 0x05, 0x00),
        (Part::Iq, 0x35, 0x02),
        (Part::Im, 0x05, 0x00),
        (Part::Im, 0x35, 0x00),
    ] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller) = bench(&mut sim, part, rails);
        let task = sim.build(bench).spawn(move |_| async move { controller.ask(&[code], 3).await });
        assert_eq!(finish(&mut sim, &task), [Some(status); 3], "{part:?} {code:#x}");
    }
}

/// The JEDEC ID is Winbond's manufacturer ID followed by the part's memory type
/// and capacity.
///
/// Page 47, "Read JEDEC ID (9Fh)": the "Manufacturer ID byte for Winbond (EFh)
/// and two Device ID bytes, Memory Type (ID15-ID8) and Capacity (ID7-ID0) are
/// then shifted out". Page 19: 4015h for the IQ and JQ parts, 7015h for IM and
/// JM.
#[test]
fn the_jedec_id_names_winbond_and_the_part() {
    for (part, id) in [(Part::Iq, [0xEF, 0x40, 0x15]), (Part::Im, [0xEF, 0x70, 0x15])] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller) = bench(&mut sim, part, rails);
        let task = sim.build(bench).spawn(move |_| async move { controller.ask(&[0x9F], 3).await });
        assert_eq!(finish(&mut sim, &task), id.map(Some), "{part:?}");
    }
}

/// What follows the three bytes of the JEDEC ID is a level nobody knows.
///
/// The datasheet does not say: note 2 on page 21, about answers that repeat, is
/// not on this instruction.
#[test]
fn nobody_knows_what_follows_the_jedec_id() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.select().await;
        controller.send(&[0x9F]).await;
        for _ in 0..3 {
            controller.receive().await;
        }
        controller.clock(false).await
    });
    assert_eq!(finish(&mut sim, &task), Level::Unknown);
}

/// A read can end after any bit, and the next instruction starts afresh.
///
/// Page 19, "Instructions": "Instructions are completed with the rising edge of
/// edge /CS", and "All read instructions can be completed after any clocked
/// bit".
#[test]
fn an_instruction_can_end_after_any_bit_and_the_next_starts_afresh() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim.build(bench).spawn(move |_| async move {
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

/// No instruction is accepted until /CS has gone from high to low once.
///
/// Page 7, "Chip Select (/CS)": "After power-up, /CS must transition from high
/// to low before a new instruction will be accepted."
#[test]
fn nothing_is_accepted_until_cs_has_fallen_once() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    sim.drive(controller.cs, Drive::Low);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.send(&[0x9F]).await;
        let ignored = controller.receive().await;
        controller.deselect().await;
        (ignored, controller.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (None, vec![Some(0xEF)]));
}

/// Memory beyond the image reads as erased, and nobody knows what is read
/// beyond 2 Mbyte.
///
/// The memory is 16 Mbit, page 4. Page 38: an erase sets memory "to the erased
/// state of all 1s (FFh)", and page 33 programs only "previously erased (FFh)
/// memory locations". Memory never programmed is taken as erased. The datasheet
/// has no address beyond the last and does not say that addresses wrap.
#[test]
fn the_memory_after_the_image_is_erased_and_ends_at_2_mbyte() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (id, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim.build(id).spawn(move |_| async move {
        let after_image = controller.ask(&[0x03, 0x00, 0x04, 0x00], 1).await;
        let last = controller.ask(&[0x03, 0x1F, 0xFF, 0xFF], 1).await;
        (after_image, last)
    });
    assert_eq!(finish(&mut sim, &task), (vec![Some(0xFF)], vec![Some(0xFF)]));
    assert_eq!(SIZE, 16 * 1024 * 1024 / 8);

    for bytes in [[0x03, 0x1F, 0xFF, 0xFF, 0x00], [0x03, 0x20, 0x00, 0x00, 0x00]] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller) = bench(&mut sim, Part::Iq, rails);
        let task = sim.build(bench).spawn(move |_| async move {
            controller.select().await;
            controller.send(&bytes).await;
            controller.clock(false).await
        });
        assert_eq!(finish(&mut sim, &task), Level::Unknown, "{bytes:x?}");
    }
}

/// An instruction that has no model stops the run and is named.
///
/// Pages 20 and 21 list the instruction set.
#[test]
fn an_instruction_without_a_model_stops_the_run_and_is_named() {
    assert_eq!(
        fault_of(Part::Iq, &[0x5A]),
        ComponentFault::Unmodelled { what: "the W25Q16JV's Read SFDP Register (5Ah)" }
    );
}

/// A code that is not an instruction is undefined.
///
/// Pages 20 and 21 do not list it, and the datasheet does not say what the chip
/// does with it.
#[test]
fn a_code_that_is_not_an_instruction_is_undefined() {
    assert_eq!(
        fault_of(Part::Iq, &[0x00]),
        ComponentFault::Undefined {
            what: "what a W25Q16JV does with a code that is not an instruction"
        }
    );
    let codes = [
        0x06, 0x50, 0x04, 0xAB, 0x90, 0x9F, 0x4B, 0x03, 0x0B, 0x02, 0x20, 0x52, 0xD8, 0xC7, 0x60,
        0x05, 0x01, 0x35, 0x31, 0x15, 0x11, 0x5A, 0x44, 0x42, 0x48, 0x7E, 0x98, 0x3D, 0x36, 0x39,
        0x75, 0x7A, 0xB9, 0x66, 0x99, 0x3B, 0xBB, 0x92, 0x32, 0x6B, 0x94, 0xEB, 0x77,
    ];
    for code in 0..=0xFF {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller) = bench(&mut sim, Part::Iq, rails);
        sim.build(bench).spawn(move |_| async move {
            controller.ask(&[code], 0).await;
        });
        let result = sim.run_until(Time::from_us(10));
        let is_known = codes.contains(&code) && code != 0x5A || code == 0xFF;
        assert_eq!(result.is_ok(), is_known, "{code:#04x}");
    }
}

/// FFh is ignored, with the rest of the transfer, until /CS rises.
///
/// FFh is not in the tables on pages 20 and 21. The RP2040's boot ROM sends it
/// before it reads, and boards with this chip boot: hardware ignores it.
#[test]
fn ffh_is_ignored_until_deselect() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let ignored = controller.ask(&[0xFF, 0xFF, 0x9F], 1).await;
        (ignored, controller.ask(&[0x9F], 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (vec![None], vec![Some(0xEF)]));
}

/// A low /HOLD has no model, and does nothing while Quad Enable is set.
///
/// Page 7, "HOLD (/HOLD)": "When /HOLD is brought low, while /CS is low, the DO
/// pin will be at high impedance and signals on the DI and CLK pins will be
/// ignored". That has no model. "When the QE bit of Status Register-2 is set
/// for Quad I/O, the /HOLD pin function is not available".
#[test]
fn a_low_hold_is_not_modelled_and_does_nothing_with_quad_enable_set() {
    let run = |part: Part| {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller, hold) = bench_with_hold(&mut sim, part, rails);
        sim.drive(hold, Drive::Low);
        let task = sim.build(bench).spawn(move |_| async move { controller.ask(&[0x9F], 1).await });
        sim.run_until(Time::from_ms(1)).map(|_| sim.result_take(&task))
    };
    assert_eq!(run(Part::Iq), Ok(Some(vec![Some(0xEF)])));
    assert_eq!(
        run(Part::Im),
        Err(in_u1(ComponentFault::Unmodelled { what: "the W25Q16JV's /HOLD" }))
    );
}

/// What stops a run in which the controller does `actions`, if it is a
/// finding: its kind, net and what noticed it.
fn finding_of<F: Future<Output = ()> + Send + 'static>(
    part: Part,
    half: Time,
    actions: impl FnOnce(Controller) -> F,
) -> Option<(FindingKind, String, &'static str)> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, part, rails);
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

/// A floating /HOLD is a finding while Quad Enable is 0.
///
/// With Quad Enable 0, /HOLD is an input that matters (page 7, "HOLD (/HOLD)").
#[test]
fn a_floating_hold_is_a_finding_while_quad_enable_is_0() {
    let floating = |part: Part| {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (bench, controller, hold) = bench_with_hold(&mut sim, part, rails);
        sim.drive(hold, Drive::HighZ);
        sim.build(bench).spawn(move |_| async move {
            controller.ask(&[0x9F], 1).await;
        });
        sim.run_until(Time::from_ms(1))
    };
    assert_eq!(floating(Part::Iq), Ok(Stop::Deadline));
    assert!(matches!(
        floating(Part::Im),
        Err(Fault::Component {
            component,
            fault: ComponentFault::Finding {
                kind: FindingKind::FloatingInput,
                net: Some(net),
                by: "/HOLD",
                ..
            },
        }) if net == "HOLD" && component == u1()
    ));
}

/// A /CS or CLK that stops being driven during an instruction is a finding.
///
/// No document describes what the chip does with a floating input. It works
/// only by luck.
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
        Some((FindingKind::FloatingInput, "CS".into(), "/CS"))
    );
    assert_eq!(
        released(|controller| controller.clk),
        Some((FindingKind::FloatingInput, "CLK".into(), "CLK"))
    );
}

/// A clock level shorter than 45% of the fastest clock's period is a finding.
///
/// Page 61: the clock's high and low times are at least 45% of the period of
/// the highest clock frequency, 133 MHz at 3.0 V to 3.6 V: 3.384 ns.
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
        Some((FindingKind::PulseDuration, "CLK".into(), "CLK high"))
    );
}

/// Read Data needs a slower clock than the other instructions.
///
/// Page 61: the "Clock frequency for Read Data instruction (03h)" is 50 MHz at
/// most, and its clock high and low times 45% of that period: 9 ns.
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
        Some((FindingKind::PulseDuration, "CLK".into(), "CLK high, Read Data"))
    );
}

/// DI that changes less than 1 ns before the rising clock is a finding.
///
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
        Some((FindingKind::SetupTime, "DI".into(), "DI before CLK↑"))
    );
}

/// /CS high for less than 10 ns between instructions is a finding.
///
/// Page 61: tSHSL1, the /CS deselect time for a read, is 10 ns.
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
    assert_eq!(deselected(ns(9)), Some((FindingKind::PulseDuration, "CS".into(), "/CS high")));
}

/// The bytes of the image from `address` on.
fn image(address: usize, count: usize) -> Vec<Option<u8>> {
    (address..address + count).map(|address| Some(image_byte(address))).collect()
}

/// Fast Read Quad I/O takes the address and sends the data four bits per clock.
///
/// Page 31, "Fast Read Quad I/O (EBh)", and figure 24a: the code on DI, then
/// the address and M7-0 on all four pins, four dummy clocks, and the data on
/// all four pins. Page 21, notes 8 and 9: IO3 has the highest of the four bits
/// of each clock, and the high four bits come first.
#[test]
fn fast_read_quad_io_shifts_the_address_in_and_the_data_out_four_bits_per_clock() {
    for mode_3 in [false, true] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let mut wide = wide_bench(&mut sim, Part::Iq, rails);
        if mode_3 {
            wide.controller = wide.controller.in_mode_3(&mut sim);
        }
        let task = sim.build(wide.bench).spawn(move |_| async move {
            wide.controller.select().await;
            wide.controller.send(&[0xEB]).await;
            let (_, data) = wide.quad_read(0x000123, 0xF0, 4).await;
            wide.controller.deselect().await;
            data
        });
        assert_eq!(finish(&mut sim, &task), image(0x123, 4));
    }
}

/// The IOs are at high impedance through the dummy clocks and again after /CS
/// rises.
///
/// Figure 24a on page 31: the "IOs switch from Input to Output" after the last
/// of the four dummy clocks. Page 61: tCLQV is 6 ns at most, and tSHQZ 7 ns.
#[test]
fn the_ios_are_released_through_the_dummy_clocks_and_after_deselect() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    // The byte at address 0x53 is 0x48, so IO2 is high for the first clock
    // of data and IO3 for the second. The next byte is 0x4F.
    assert_eq!((image_byte(0x53), image_byte(0x54)), (0x48, 0x4F));
    let task = sim.build(wide.bench).spawn(move |cx| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        let (dummies, _) = wide.quad_read(0x000053, 0xF0, 0).await;
        let data = cx.now();
        wide.quad_receive().await;
        cx.delay(HALF).await;
        cx.drive(wide.controller.cs, Drive::High);
        (dummies, data, cx.now())
    });
    let (dummies, data, deselected) = finish(&mut sim, &task);
    assert_eq!(dummies, [[Level::Floating; 4]; 4]);
    let cycle = HALF * 2;
    let driven = |net| {
        let history = sim.nets().history(net);
        let from = history.iter().position(|&(at, _)| at > data).expect("it is driven");
        history[from..].to_vec()
    };
    assert_eq!(
        driven(wide.nets[2]),
        [
            (data + ns(6), Level::High),
            (data + cycle + ns(6), Level::Low),
            (data + cycle + cycle + ns(6), Level::High),
            (deselected + ns(7), Level::Floating)
        ]
    );
    assert_eq!(
        driven(wide.nets[3]),
        [
            (data + ns(6), Level::Low),
            (data + cycle + ns(6), Level::High),
            (data + cycle + cycle + ns(6), Level::Low),
            (deselected + ns(7), Level::Floating)
        ]
    );
}

/// An instruction on four data lines while Quad Enable is 0 is undefined.
///
/// Page 7: "Quad SPI instructions require the non-volatile Quad Enable bit (QE)
/// in Status Register-2 to be set." Nothing says what the chip does without it.
#[test]
fn an_instruction_on_four_lines_without_quad_enable_is_undefined() {
    let codes: [&[u8]; 5] = [&[0xEB], &[0x6B], &[0x32], &[0x77], &[0x94]];
    for code in codes {
        assert_eq!(
            fault_of(Part::Im, code),
            ComponentFault::Undefined {
                what: "what a W25Q16JV does with an instruction on four data lines while Quad \
                       Enable is 0"
            }
        );
    }
}

/// After mode bits of Axh the next read has no code, until mode bits of Fxh end
/// that.
///
/// The datasheet has no continuous read. `boot2_w25q080.S` of the Pico SDK,
/// which Picos with this chip boot from, sends mode bits of A0h and says: "On
/// W25Q080, the four LSBs are don't care, and if MSBs == 0xa, the next read
/// does not require the 0xeb instruction prefix."
#[test]
fn after_mode_bits_of_axh_the_next_read_has_no_code_until_mode_bits_of_fxh() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    let task = sim.build(wide.bench).spawn(move |_| async move {
        let mut answers = Vec::new();
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        answers.push(wide.quad_read(0x000010, 0xA0, 2).await.1);
        wide.controller.deselect().await;
        for (address, mode) in [(0x000020, 0xA5), (0x000030, 0xFF)] {
            wide.controller.select().await;
            answers.push(wide.quad_read(address, mode, 2).await.1);
            wide.controller.deselect().await;
        }
        let [_, r#do, wp, hold] = wide.io;
        wide.controller.cx.drive(r#do, Drive::HighZ);
        wide.controller.cx.drive(wp, Drive::High);
        wide.controller.cx.drive(hold, Drive::High);
        answers.push(wide.controller.ask(&[0x9F], 1).await);
        answers
    });
    assert_eq!(
        finish(&mut sim, &task),
        [image(0x10, 2), image(0x20, 2), image(0x30, 2), vec![Some(0xEF)]]
    );
}

/// Mode bits other than Fxh and Axh are undefined.
///
/// Page 21, note 11: M7-M0 "should be set to Fxh". Nothing says what other
/// values do, except Axh, which hardware shows.
#[test]
fn mode_bits_other_than_fxh_and_axh_are_undefined() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    sim.build(wide.bench).spawn(move |_| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        wide.quad_read(0x000000, 0x20, 1).await;
    });
    assert_eq!(
        sim.run_until(Time::from_ms(1)),
        Err(in_u1(ComponentFault::Undefined {
            what: "what a W25Q16JV does with mode bits that are neither Fxh nor Axh"
        }))
    );
}

/// A read without its code that ends before its mode bits is undefined.
///
/// Nothing says which mode the chip is in after it.
#[test]
fn a_continuous_read_that_ends_before_its_mode_bits_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    sim.build(wide.bench).spawn(move |_| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        wide.quad_read(0x000000, 0xA0, 1).await;
        wide.controller.deselect().await;
        wide.controller.select().await;
        wide.quad_send(&[0x00, 0x00, 0x00]).await;
        wide.controller.deselect().await;
    });
    assert_eq!(
        sim.run_until(Time::from_ms(1)),
        Err(in_u1(ComponentFault::Undefined {
            what: "which mode a W25Q16JV in continuous read is in after /CS rises before the \
                   mode bits"
        }))
    );
}

/// What a quad read gives beyond the last address is a level nobody knows.
///
/// As for Read Data: the datasheet has no address above the memory's last, and
/// does not say that addresses wrap.
#[test]
fn nobody_knows_what_a_quad_read_gives_beyond_the_memory() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    let task = sim.build(wide.bench).spawn(move |_| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        let (_, data) = wide.quad_read(SIZE as u32 - 1, 0xF0, 1).await;
        let beyond = wide.quad_clock(None).await;
        wide.controller.deselect().await;
        (data, beyond)
    });
    assert_eq!(finish(&mut sim, &task), (vec![Some(0xFF)], [Level::Unknown; 4]));
}

/// A read without its code that goes beyond the memory releases the IOs after
/// /CS rises, as every instruction does.
///
/// Page 61: tSHQZ is 7 ns at most. The RP2040's boot ROM makes such a read to
/// end the mode, with every IO high as the address.
#[test]
fn a_continuous_read_beyond_the_memory_releases_the_ios_after_deselect() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wide = wide_bench(&mut sim, Part::Iq, rails);
    let task = sim.build(wide.bench).spawn(move |cx| async move {
        wide.controller.select().await;
        wide.controller.send(&[0xEB]).await;
        wide.quad_read(0x000000, 0xA0, 1).await;
        wide.controller.deselect().await;
        wide.controller.select().await;
        wide.quad_read(0xFFFFFF, 0xFF, 0).await;
        let beyond = wide.quad_clock(None).await;
        wide.controller.deselect().await;
        cx.delay(ns(7)).await;
        (beyond, wide.nets.map(|net| cx.level(net)))
    });
    assert_eq!(finish(&mut sim, &task), ([Level::Unknown; 4], [Level::Floating; 4]));
}

/// An IO that changes less than 1 ns before the rising clock is a finding.
///
/// Page 61: tDVCH, the data in set-up time, is 1 ns. It holds for each pin that
/// is an input.
#[test]
fn an_io_that_changes_less_than_1_ns_before_the_rising_clock_is_a_finding() {
    let changed = |before: Time| {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let wide = wide_bench(&mut sim, Part::Iq, rails);
        let Controller { cx, clk, .. } = wide.controller;
        let [_, io1, _, io3] = wide.io;
        sim.build(wide.bench).spawn(move |_| async move {
            wide.controller.select().await;
            wide.controller.send(&[0xEB]).await;
            cx.drive(io1, Drive::Low);
            cx.delay(HALF - before).await;
            cx.drive(io3, Drive::Low);
            cx.delay(before).await;
            cx.drive(clk, Drive::High);
            cx.delay(HALF).await;
        });
        sim.run_until(Time::from_ms(1))
    };
    assert_eq!(changed(ns(1)), Ok(Stop::Deadline));
    assert!(matches!(
        changed(Time::from_ps(999)),
        Err(Fault::Component {
            fault: ComponentFault::Finding {
                kind: FindingKind::SetupTime,
                net: Some(net),
                by: "IO before CLK↑",
                ..
            },
            ..
        }) if net == "HOLD"
    ));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("W25Q16JV".into()) }
}

/// `fault` as U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// The fault U1 stopped the run with. It panics on a fault of anything else.
fn of_u1(fault: Fault) -> ComponentFault {
    match fault {
        Fault::Component { component, fault } if component == u1() => fault,
        fault => panic!("not a fault of U1: {fault:?}"),
    }
}

/// /CS is on pin 1, DO on 2, /WP on 3, DI on 5, CLK on 6 and /HOLD on 7, with
/// GND on 4 and VCC on 8.
///
/// Page 5, "Pin Description".
#[test]
fn the_pinout_follows_the_datasheet() {
    use crate::testing::{package_nets, pin_number, pinout_check};

    for part in [&W25Q16JV_Q, &W25Q16JV_M] {
        let wiring = part.wiring(package_nets(part));
        let Pins { cs, clk, di, r#do, wp, hold } = pinout(&|pin| wiring.pads[pin]);
        let pins = [cs, r#do, wp, di, clk, hold];
        assert_eq!(pins.map(pin_number), [1, 2, 3, 5, 6, 7]);
        pinout_check(part, pins);
    }
}

/// Page 61: tCLQV is at most 6 ns and tSHQZ at most 7 ns. The highest clock
/// frequency is 104 MHz below 3.0 V and 133 MHz from there, and the clock is
/// high and low for at least 45% of its period.
#[test]
fn a_part_has_the_timing_of_its_supply() {
    let longest = |timing: Timing| {
        let mut sim = Sim::new();
        let u1 = sim.component_add("U1", None);
        let parameters = Parameters::new(PARAMETERS).params(Param::Maximum);
        timing.with(&parameters, &sim.build(u1))
    };
    for timing in [Timing::MAX_2V7, Timing::MAX_3V0] {
        assert_eq!(longest(timing), timing);
        assert_eq!((timing.clock_to_output, timing.disable), (ns(6), ns(7)));
    }
    let shortest = |mhz: u64| Time::from_ps((450_000_u64).div_ceil(mhz));
    assert_eq!(Timing::MAX_2V7.requirements.clock_pulse, shortest(104));
    assert_eq!(Timing::MAX_3V0.requirements.clock_pulse, shortest(133));
}

/// A clock that is high and low for 4 ns, 125 MHz, is too fast below 3.0 V.
///
/// Page 61: fC1 is 104 MHz at 2.7 V to 3.0 V, and 133 MHz at 3.0 V to 3.6 V.
#[test]
fn a_clock_too_fast_for_the_supply_is_a_finding() {
    let findings = |volts| {
        let (mut bench, controller) = described(volts);
        bench.sim.allow(FindingKind::PulseDuration);
        let controller = Controller { half: ns(4), ..controller };
        bench.sim.build(bench.component).spawn(move |_| async move {
            controller.ask(&[0x9F], 1).await;
        });
        bench.run(Time::from_us(1));
        bench.findings().into_iter().map(|(_, by)| by).collect::<BTreeSet<_>>()
    };
    assert_eq!(findings(2.7), BTreeSet::from(["CLK high", "CLK low"]));
    assert_eq!(findings(3.3), BTreeSet::new());
}

/// A W25Q16JV-IQ from its description, holding [`image_byte`]s, at `volts`, and
/// a controller on its bus.
fn described(volts: f64) -> (Bench, Controller) {
    let contents: Vec<u8> = (0..SIZE).map(image_byte).collect();
    let mut bench = Bench::at(&W25Q16JV_Q, volts, Some(&contents));
    let [cs, clk, di, r#do] = ["CS", "CLK", "DI", "DO"].map(|name| bench.pin(name));
    let controller =
        Controller::on(&mut bench.sim.build(bench.component), spi::Pins { cs, clk, di, r#do });
    (bench, controller)
}

/// The power goes while the chip shifts a byte out, and returns while /CS is
/// low.
///
/// Page 7, "Chip Select (/CS)": "After power-up, /CS must transition from high
/// to low before a new instruction will be accepted."
#[test]
fn a_loss_of_power_ends_the_instruction_and_keeps_the_memory() {
    let (mut bench, controller) = described(3.3);
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        controller.select().await;
        controller.send(&[0x03, 0, 0, 5]).await;
        cx.until(Time::from_us(20)).await;
        let lost = controller.receive().await;
        controller.deselect().await;
        (lost, controller.ask(&[0x03, 0, 0, 5], 2).await)
    });
    for (span, on) in [(10, false), (5, true)] {
        bench.run(Time::from_us(span));
        bench.power(on);
    }
    let (lost, kept) = bench.finish(&task);
    assert_eq!(lost, None);
    assert_eq!(kept, image(5, 2));
}

/// A W25Q16JV-IQ placed from its description as `reference` on a simulation
/// with `seed`, with the parameter `UID` if one is given, and the unique ID
/// it shifts out for Read Unique ID Number (4Bh): four dummy bytes after
/// the code, and then the 64-bit ID, UID63 first (page 46, and table 1 on
/// page 20).
fn described_unique_id(seed: u64, reference: &str, id: Option<&str>) -> Vec<Option<u8>> {
    let mut sim = Sim::with_seed(seed);
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
    let column = W25Q16JV_Q.column(reference, &wiring, &sim).unwrap();
    let mut parameters = Parameters::new(W25Q16JV_Q.parameters(column));
    if let Some(id) = id {
        parameters = parameters.param("UID", id).unwrap();
    }
    let erased = vec![0xFF; SIZE];
    let part =
        W25Q16JV_Q.place(&mut sim, reference, "W25Q16JVSNIQ", &wiring, &parameters, Some(&erased));
    let part = part.unwrap();
    let [cs, clk, di, r#do] = ["CS", "CLK", "DI", "DO"].map(|name| part.pad(name).unwrap());
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), spi::Pins { cs, clk, di, r#do });
    let hold = part.pad("HOLD").unwrap();
    let hold = sim.build(bench).driver_add(hold, Electrical::PLACEHOLDER);
    sim.drive(hold, Drive::High);
    let task = sim
        .build(bench)
        .spawn(move |_| async move { controller.ask(&[0x4B, 0, 0, 0, 0], 8).await });
    finish(&mut sim, &task)
}

/// Page 46, "Read Unique ID Number (4Bh)": "a factory-set read-only 64-bit
/// number that is unique to each W25Q16JV device", here the one the test
/// gives as the parameter `UID`.
#[test]
fn read_unique_id_shifts_out_the_64_bit_id_it_is_given() {
    let id = described_unique_id(1, "U1", Some("0102030405060708"));
    assert_eq!(id, (1..=8).map(Some).collect::<Vec<_>>());
}

/// Without a parameter `UID`, the unique ID follows from the simulation's
/// seed and the part's reference: the same again with both, and other with
/// either changed.
#[test]
fn unique_ids_without_a_parameter_differ_and_repeat_with_the_seed() {
    let id = described_unique_id(1, "U1", None);
    assert!(id.iter().all(Option::is_some));
    assert_eq!(described_unique_id(1, "U1", None), id);
    assert_ne!(described_unique_id(1, "U2", None), id);
    assert_ne!(described_unique_id(2, "U1", None), id);
}

/// What follows the eight bytes of the unique ID is a level nobody knows, as
/// after the JEDEC ID.
#[test]
fn nobody_knows_what_follows_the_unique_id() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (bench, controller) = bench(&mut sim, Part::Iq, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.select().await;
        controller.send(&[0x4B, 0, 0, 0, 0]).await;
        for _ in 0..8 {
            controller.receive().await;
        }
        controller.clock(false).await
    });
    assert_eq!(finish(&mut sim, &task), Level::Unknown);
}
