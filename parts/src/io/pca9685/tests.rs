//! Tests cite NXP's PCA9685 data sheet, rev 4.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{PARAMETERS, PCA9685, Pins, Timing, add, pinout};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;
use microsim_logic::testing::{check_pinout, package_nets, pin_number};

use crate::description::testing;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The address bytes of the chip with A5 to A0 low: `1000 000` (figure 4).
const WRITE: u8 = 0x80;
const READ: u8 = 0x81;

// Registers (table 4).
const MODE1: u8 = 0x00;
const MODE2: u8 = 0x01;
const SUBADR1: u8 = 0x02;
const ALLCALLADR: u8 = 0x05;
const LED0_ON_L: u8 = 0x06;
const LED15_OFF_H: u8 = 0x45;
const ALL_LED_ON_L: u8 = 0xFA;
const PRE_SCALE: u8 = 0xFE;

// MODE1's bits (table 5).
const RESTART: u8 = 0x80;
const EXTCLK: u8 = 0x40;
const AI: u8 = 0x20;
const SLEEP: u8 = 0x10;
const SUB1: u8 = 0x08;
const ALLCALL: u8 = 0x01;

// MODE2's bits (table 6).
const INVRT: u8 = 0x10;
const OCH: u8 = 0x08;
const OUTDRV: u8 = 0x04;

/// Bit 4 of LEDn_ON_H and LEDn_OFF_H (table 7).
const FULL: u16 = 0x1000;

/// The time of one count of the counter with PRE_SCALE = 3 and the
/// typical 25 MHz: 4 periods of 40 ns.
const COUNT: Time = ns(160);

/// The internal oscillator's start (table 5 note 2).
const START: Time = us(500);

struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    pins: Pins,
    address: [DriverId; 6],
    oe: DriverId,
    extclk: DriverId,
}

/// One PCA9685 on a Fast-mode Plus bus, with A5 to A0, OE and EXTCLK low.
fn bench(sim: &mut Sim, rails: Rails) -> Bench {
    let mut net = |name: String| sim.add_net(&name);
    let pins = Pins {
        address: std::array::from_fn(|bit| net(format!("A{bit}"))),
        scl: net("SCL".into()),
        sda: net("SDA".into()),
        oe: net("OE".into()),
        extclk: net("EXTCLK".into()),
        led: std::array::from_fn(|channel| net(format!("LED{channel}"))),
    };
    let u1 = sim.add_component("U1", Some("PCA9685"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::FAST_MODE_PLUS);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let address = pins.address.map(|net| driver(net, Drive::Low));
    let oe = driver(pins.oe, Drive::Low);
    let extclk = driver(pins.extclk, Drive::Low);
    Bench { bench, controller, pins, address, oe, extclk }
}

/// Write `data` from register `register`, at the chip's address.
async fn write(controller: Controller, register: u8, data: &[u8]) {
    write_to(controller, WRITE, register, data).await;
}

/// Write `data` from register `register`, at an address byte.
async fn write_to(controller: Controller, address: u8, register: u8, data: &[u8]) {
    controller.start().await;
    for &byte in [address, register].iter().chain(data) {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.stop().await;
}

/// Read `count` bytes from register `register`.
async fn read(controller: Controller, register: u8, count: usize) -> Vec<u8> {
    controller.start().await;
    for byte in [WRITE, register] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(READ).await, "the chip acknowledges the read");
    controller.receive_all(count).await
}

/// A channel's ON and OFF registers, bit 4 of each high byte included.
fn channel(on: u16, off: u16) -> [u8; 4] {
    let [on_l, on_h] = on.to_le_bytes();
    let [off_l, off_h] = off.to_le_bytes();
    [on_l, on_h, off_l, off_h]
}

/// Set PRE_SCALE to 3 and channel 0 while asleep, then wake with
/// auto-increment. Returns when MODE1 was written.
async fn run_channel_0(controller: Controller, on: u16, off: u16) -> Time {
    write(controller, MODE1, &[SLEEP | AI]).await;
    write(controller, PRE_SCALE, &[3]).await;
    write(controller, LED0_ON_L, &channel(on, off)).await;
    wake(controller).await
}

/// Clear SLEEP, keeping AI. Returns when the chip took MODE1: at the
/// rising edge of SCL in the last bit of the data byte.
async fn wake(controller: Controller) -> Time {
    controller.start().await;
    assert!(controller.send(WRITE).await);
    assert!(controller.send(MODE1).await);
    let taken = controller.cx.now() + controller.quarter * 29;
    assert!(controller.send(AI).await);
    controller.stop().await;
    taken
}

/// Run the simulation until the bench is done and a while after, and
/// return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>, until: Time) -> T {
    assert_eq!(sim.run_until(until), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The changes of a net after time zero.
fn changes(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).iter().copied().filter(|&(time, _)| time > Time::ZERO).collect()
}

/// The first finding the run stops with.
fn stopped_by(sim: &mut Sim, until: Time) -> (FindingKind, &'static str) {
    let result = sim.run_until(until);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) = result
    else {
        panic!("no finding: {result:?}")
    };
    (kind, by)
}

/// Figure 4: the chip answers to `1` and the levels of A5 to A0. Section
/// 7.1.2: at power-up it answers to the LED All Call address, 1110 000,
/// as well.
#[test]
fn the_chip_answers_to_its_address_pins_and_the_all_call() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    for (bit, driver) in bench.address.into_iter().enumerate() {
        sim.drive(driver, if 0b10_1010 >> bit & 1 != 0 { Drive::High } else { Drive::Low });
    }
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        let mut answered = Vec::new();
        for address in 1..0x80u8 {
            controller.start().await;
            if controller.send(address << 1).await {
                answered.push(address);
            }
            controller.stop().await;
        }
        answered
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(20)), [0x6A, 0x70]);
}

/// Section 7.1.1: the address pins have no pull-ups "and they must be
/// pulled HIGH or LOW". One that floats is a finding, and as nobody knows
/// whether the chip answers then, the run stops.
#[test]
fn a_floating_address_pin_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.address[4], Drive::HighZ);
    sim.allow(FindingKind::FloatingInput);
    let controller = bench.controller;
    sim.build(bench.bench).spawn(move |_| write(controller, MODE1, &[0]));
    let undefined = ComponentFault::Undefined {
        what: "whether a PCA9685 answers with an address pin that is not a plain 0 or 1",
    };
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(in_u1(undefined)));
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::FloatingInput, "A4")]);
}

/// Sections 7.1.3 and 7.3.6: the Sub Call addresses are answered only
/// once their MODE1 bit is set, and can be programmed. Section 7.3.7: the
/// All Call address can be moved, and is not answered without
/// MODE1.ALLCALL.
#[test]
fn sub_call_and_all_call_addresses_follow_their_registers() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let answers = |address: u8| async move {
            controller.start().await;
            let answered = controller.send(address << 1).await;
            controller.stop().await;
            answered
        };
        let mut seen = vec![answers(0x71).await];
        write(controller, MODE1, &[SLEEP | SUB1 | ALLCALL]).await;
        seen.push(answers(0x71).await);
        write(controller, SUBADR1, &[0xA3]).await;
        write(controller, ALLCALLADR, &[0xB0]).await;
        seen.extend([answers(0x71).await, answers(0x51).await, answers(0x58).await]);
        write(controller, MODE1, &[SLEEP | SUB1]).await;
        seen.push(answers(0x58).await);
        seen
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [false, true, false, true, true, false]);
}

/// Tables 5 to 10 give the registers' values at power-up. Table 4: the
/// ALL_LED registers read zero. Section 7.3.6: bit 0 of the address
/// registers reads 0.
#[test]
fn the_registers_power_up_as_the_tables_give_them() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut values = Vec::new();
        for register in [MODE1, MODE2, SUBADR1, 0x03, 0x04, ALLCALLADR, PRE_SCALE, 0xFD] {
            values.push(read(controller, register, 1).await[0]);
        }
        write(controller, SUBADR1, &[0xFF]).await;
        values.push(read(controller, SUBADR1, 1).await[0]);
        for register in LED0_ON_L..=LED15_OFF_H {
            values.push(read(controller, register, 1).await[0]);
        }
        values
    });
    let values = finish(&mut sim, &task, Time::from_ms(30));
    assert_eq!(values[..9], [0x11, 0x04, 0xE2, 0xE4, 0xE8, 0xE0, 0x1E, 0x00, 0xFE]);
    assert_eq!(values[9..], [0, 0, 0, 0x10].repeat(16));
}

/// Table 5: without MODE1.AI the Control register stays where it is. With
/// it, it moves on, past LED15_OFF_H to MODE1, and from ALL_LED_ON_L
/// through PRE_SCALE to MODE1 (table 4 remark). Figure 6: it is 00h at
/// power-up.
#[test]
fn the_control_register_moves_on_only_with_auto_increment() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(READ).await;
        let first = controller.receive_all(2).await;
        let mut seen = vec![first, read(controller, MODE2, 3).await];
        write(controller, MODE1, &[SLEEP | AI | ALLCALL]).await;
        seen.push(read(controller, LED15_OFF_H, 3).await);
        seen.push(read(controller, PRE_SCALE, 2).await);
        write(controller, ALL_LED_ON_L, &[0, 0, 0, 0, 0x20, 0x31]).await;
        seen.push(read(controller, PRE_SCALE, 1).await);
        seen
    });
    let seen = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(
        seen,
        [vec![0x11, 0x11], vec![4, 4, 4], vec![0x10, 0x31, 0x04], vec![0x1E, 0x31], vec![0x20]]
    );
}

/// Table 4: "reserved addresses will not be acknowledged".
#[test]
fn a_reserved_register_address_is_not_acknowledged() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut acknowledged = Vec::new();
        for register in [0x45, 0x46, 0xF9, 0xFA] {
            controller.start().await;
            controller.send(WRITE).await;
            acknowledged.push(controller.send(register).await);
        }
        controller.stop().await;
        acknowledged
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [true, false, false, true]);
}

/// Table 4 note 2: writes to TestMode "may cause unpredictable results".
#[test]
fn writing_test_mode_stops_the_run() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| write(controller, 0xFF, &[0]));
    let undefined = ComponentFault::Undefined {
        what: "a write to the PCA9685's TestMode register, which may cause unpredictable results",
    };
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(in_u1(undefined)));
}

/// Section 7.3.5: PRE_SCALE "can only be set when the SLEEP bit of MODE1
/// register is set", and the hardware forces it to at least 3.
#[test]
fn pre_scale_is_written_only_in_sleep_and_is_at_least_3() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        write(controller, PRE_SCALE, &[1]).await;
        let asleep = read(controller, PRE_SCALE, 1).await[0];
        wake(controller).await;
        cx.delay(START).await;
        write(controller, PRE_SCALE, &[0x80]).await;
        [asleep, read(controller, PRE_SCALE, 1).await[0]]
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [3, 3]);
}

/// Section 7.3.3, example 1 and figure 7: the output is asserted from the
/// ON count to the OFF count, in each cycle of 4096 counts. Table 5 note
/// 2: the counter starts 500 µs after SLEEP is cleared, at most.
#[test]
fn a_channel_is_on_from_its_on_count_to_its_off_count() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| run_channel_0(controller, 409, 1228));
    let woke = finish(&mut sim, &task, Time::from_ms(10));
    let start = woke + START;
    let cycle = COUNT * 4096;
    let expected: Vec<_> = (0..2)
        .flat_map(|n| {
            let began = start + cycle * n;
            [(began + COUNT * 409, Level::High), (began + COUNT * 1228, Level::Low)]
        })
        .collect();
    assert_eq!(changes(&sim, bench.pins.led[0])[..4], expected);
}

/// Section 7.3.3, example 2 and figure 8: an OFF count before the ON count
/// falls in the next cycle.
#[test]
fn an_off_count_before_the_on_count_ends_the_pulse_in_the_next_cycle() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| run_channel_0(controller, 3685, 3275));
    let start = finish(&mut sim, &task, Time::from_ms(10)) + START;
    let cycle = COUNT * 4096;
    assert_eq!(
        changes(&sim, bench.pins.led[0])[..3],
        [
            (start + COUNT * 3685, Level::High),
            (start + cycle + COUNT * 3275, Level::Low),
            (start + cycle + COUNT * 3685, Level::High),
        ]
    );
}

/// Section 7.3.3: LEDn_ON_H bit 4 makes the output always on, from its ON
/// count, and LEDn_OFF_H bit 4 always off, which takes precedence. Figure
/// 9, example 4: equal ON and OFF counts leave the output off.
#[test]
fn the_full_bits_make_a_channel_always_on_or_off() {
    for (on, off, expected) in [
        (FULL | 100, 50, vec![(COUNT * 100, Level::High)]),
        (FULL | 100, FULL | 50, vec![]),
        (100, 100, vec![]),
    ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        let controller = bench.controller;
        let task = sim.build(bench.bench).spawn(move |_| run_channel_0(controller, on, off));
        let start = finish(&mut sim, &task, Time::from_ms(10)) + START;
        let edges: Vec<_> = changes(&sim, bench.pins.led[0])
            .into_iter()
            .map(|(at, level)| (at - start, level))
            .collect();
        assert_eq!(edges, expected, "ON {on:#06x}, OFF {off:#06x}");
    }
}

/// Section 1: the outputs are low at power-on. Table 5: the chip powers
/// up asleep, and with the oscillator off "the LEDn outputs cannot be
/// turned on" (note 4).
#[test]
fn asleep_from_power_up_the_outputs_stay_low() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task =
        sim.build(bench.bench).spawn(move |_| write(controller, LED0_ON_L, &[0, 0x10, 0, 0]));
    finish(&mut sim, &task, Time::from_ms(10));
    for led in bench.pins.led {
        assert_eq!(sim.nets().level(led), Level::Low);
    }
    assert_eq!(changes(&sim, bench.pins.led[0]), []);
}

/// Table 6 note 2: by default writes take effect at the STOP. Figures 10
/// and 11: the outputs change from the next cycle of the counter.
#[test]
fn a_write_takes_effect_in_the_cycle_after_its_stop() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, 2048).await;
        // At 100 kHz the write takes most of a cycle, and its STOP comes
        // before the next.
        cx.until(woke + START + COUNT * 10).await;
        write(controller, LED0_ON_L, &channel(0, 1024)).await;
        woke + START
    });
    let start = finish(&mut sim, &task, Time::from_ms(10));
    let cycle = COUNT * 4096;
    assert_eq!(
        changes(&sim, bench.pins.led[0])[..4],
        [
            (start, Level::High),
            (start + COUNT * 2048, Level::Low),
            (start + cycle, Level::High),
            (start + cycle + COUNT * 1024, Level::Low),
        ]
    );
}

/// Table 6 note 3: with MODE2.OCH, a channel takes its registers at the
/// acknowledge of the last of its four, and not at a STOP before then.
#[test]
fn with_och_a_channel_takes_its_four_registers_at_the_acknowledge() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, MODE2, &[OCH | OUTDRV]).await;
        let woke = run_channel_0(controller, 0, 2048).await;
        let start = woke + START;
        cx.until(start + COUNT * 10).await;
        // Three registers, then a STOP: nothing changes, though OFF_L
        // would.
        write(controller, LED0_ON_L, &[0, 0, 0xFF]).await;
        cx.until(start + COUNT * 4096 + COUNT * 10).await;
        write(controller, LED0_ON_L + 3, &[0x04]).await;
        start
    });
    let start = finish(&mut sim, &task, Time::from_ms(10));
    let cycle = COUNT * 4096;
    // The first write, while asleep, took effect at its fourth register.
    assert_eq!(
        changes(&sim, bench.pins.led[0])[2..6],
        [
            (start + cycle, Level::High),
            (start + cycle + COUNT * 2048, Level::Low),
            (start + cycle * 2, Level::High),
            (start + cycle * 2 + COUNT * 0x4FF, Level::Low),
        ]
    );
}

/// Table 6 and section 7.7: an asserted output is high, or low with
/// INVRT. Without OUTDRV a high is left to a pull-up. Section 7.4 and
/// table 11: while OE is high, OUTNE decides, after the delays of table
/// 15.
#[test]
fn mode2_and_oe_decide_what_an_asserted_output_drives() {
    let cases = [
        (OUTDRV, false, Level::High),
        (OUTDRV | INVRT, false, Level::Low),
        (0, false, Level::Floating),
        (OUTDRV, true, Level::Low),
        (OUTDRV | 0b01, true, Level::High),
        (0b01, true, Level::Floating),
        (OUTDRV | 0b10, true, Level::Floating),
    ];
    for (mode2, oe_high, level) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        let (controller, oe) = (bench.controller, bench.oe);
        let task = sim.build(bench.bench).spawn(move |cx| async move {
            write(controller, MODE2, &[mode2]).await;
            let woke = run_channel_0(controller, FULL, 0).await;
            cx.until(woke + START + us(10)).await;
            if oe_high {
                cx.drive(oe, Drive::High);
            }
        });
        finish(&mut sim, &task, Time::from_ms(10));
        assert_eq!(sim.nets().level(bench.pins.led[0]), level, "MODE2 {mode2:#04x}");
    }
}

/// Table 15: the delays from OE to the outputs, at most tPHL 60 ns from
/// high to low and tPLH 40 ns back, tPHZ 60 ns from high to off and tPZH
/// 40 ns back, and tPLZ 40 ns from low to off and tPZL 60 ns back.
#[test]
fn oe_changes_the_outputs_after_the_delays_of_table_15() {
    let cases = [
        (OUTDRV, Level::Low, Level::High, [60, 40]),
        (OUTDRV | 0b10, Level::Floating, Level::High, [60, 40]),
        (OUTDRV | INVRT | 0b01, Level::High, Level::Low, [40, 60]),
        (OUTDRV | INVRT | 0b10, Level::Floating, Level::Low, [40, 60]),
    ];
    for (mode2, off, on, delays) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        let (controller, oe) = (bench.controller, bench.oe);
        let task = sim.build(bench.bench).spawn(move |cx| async move {
            write(controller, MODE2, &[mode2]).await;
            let woke = run_channel_0(controller, FULL, 0).await;
            let at = woke + START + us(10);
            cx.until(at).await;
            cx.drive(oe, Drive::High);
            cx.delay(us(1)).await;
            cx.drive(oe, Drive::Low);
            at
        });
        let at = finish(&mut sim, &task, Time::from_ms(10));
        let led: Vec<_> =
            changes(&sim, bench.pins.led[0]).into_iter().filter(|&(t, _)| t > at).collect();
        assert_eq!(
            led,
            [(at + ns(delays[0]), off), (at + us(1) + ns(delays[1]), on)],
            "MODE2 {mode2:#04x}"
        );
    }
}

/// An OE that floats is a finding: figure 26 note 2 asks for a pull-up.
#[test]
fn a_floating_oe_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.oe, Drive::HighZ);
    assert_eq!(stopped_by(&mut sim, us(1)), (FindingKind::FloatingInput, "OE"));
}

/// Section 7.3.1.1: SLEEP lets the counter finish its cycle, with a
/// channel running sets RESTART at its end, and holds the outputs.
/// Clearing SLEEP does not restart the channels: writing a 1 to RESTART at
/// least 500 µs later does, and clears it.
#[test]
fn sleep_stops_at_the_end_of_the_cycle_and_restart_resumes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, 2048).await;
        let start = woke + START;
        cx.until(start + COUNT * 10).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        let asleep = read(controller, MODE1, 1).await[0];
        cx.until(start + COUNT * 4096 * 2).await;
        let restarting = read(controller, MODE1, 1).await[0];
        let woke = wake(controller).await;
        cx.until(woke + START).await;
        let awake = read(controller, MODE1, 1).await[0];
        controller.start().await;
        controller.send(WRITE).await;
        controller.send(MODE1).await;
        let restarted = controller.cx.now() + controller.quarter * 29;
        controller.send(RESTART | AI).await;
        controller.stop().await;
        let after = read(controller, MODE1, 1).await[0];
        (start, [asleep, restarting, awake, after], restarted)
    });
    let (start, mode1, restarted) = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(mode1, [SLEEP | AI, RESTART | SLEEP | AI, RESTART | AI, AI]);
    assert_eq!(
        changes(&sim, bench.pins.led[0])[..4],
        [
            (start, Level::High),
            (start + COUNT * 2048, Level::Low),
            (restarted, Level::High),
            (restarted + COUNT * 2048, Level::Low),
        ]
    );
}

/// Section 7.3.1.1: "The SLEEP bit must be logic 0 for at least 500 µs,
/// before a logic 1 is written into the RESTART bit."
#[test]
fn a_restart_within_500_us_of_waking_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, 2048).await;
        cx.until(woke + START + us(10)).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        cx.delay(Time::from_ms(1)).await;
        wake(controller).await;
        write(controller, MODE1, &[RESTART | AI]).await;
    });
    let expected = (FindingKind::SetupTime, "500 µs, SLEEP cleared to RESTART");
    assert_eq!(stopped_by(&mut sim, Time::from_ms(5)), expected);
}

/// Table 5 note 2: "Timings on LEDn outputs are not guaranteed if PWM
/// control registers are accessed within the 500 µs window."
#[test]
fn a_pwm_register_access_within_500_us_of_waking_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        wake(controller).await;
        write(controller, LED0_ON_L, &[0]).await;
    });
    let expected = (FindingKind::SetupTime, "500 µs, SLEEP cleared to a PWM register");
    assert_eq!(stopped_by(&mut sim, Time::from_ms(1)), expected);
}

/// Section 7.3.1.1: a write to a channel's registers that takes effect
/// clears a pending restart too, and the channels start over.
#[test]
fn a_write_that_takes_effect_clears_a_pending_restart() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, 2048).await;
        cx.until(woke + START + us(10)).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        cx.delay(Time::from_ms(1)).await;
        let woke = wake(controller).await;
        cx.until(woke + START).await;
        write(controller, LED0_ON_L, &channel(0, 1024)).await;
        read(controller, MODE1, 1).await[0]
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), AI);
    let last_high =
        changes(&sim, bench.pins.led[0]).windows(2).last().map(|pair| pair[1].0 - pair[0].0);
    assert_eq!(last_high, Some(COUNT * 1024));
}

/// Section 7.3.1.1: after an orderly shutdown, every channel always off
/// before SLEEP, the PWM registers "are invalidated and must be reloaded
/// before reuse". They read as levels nobody knows, and running a channel
/// on them stops the run.
#[test]
fn an_orderly_shutdown_invalidates_the_pwm_registers() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, FULL).await;
        cx.until(woke + START + us(10)).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        cx.delay(Time::from_ms(1)).await;
        controller.start().await;
        controller.send(WRITE).await;
        controller.send(LED0_ON_L).await;
        controller.start().await;
        controller.send(READ).await;
        let levels = controller.receive_levels(true).await;
        let on_h = controller.receive_levels(true).await;
        controller.receive_levels(true).await;
        let off_h = controller.receive_levels(false).await;
        controller.stop().await;
        (read(controller, MODE1, 1).await[0], levels, on_h, off_h)
    });
    let (mode1, on_l, on_h, off_h) = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(mode1, SLEEP | AI);
    assert_eq!(on_l, [Level::Unknown; 8]);
    let mut expected = [Level::Unknown; 8];
    expected[..3].copy_from_slice(&[Level::Low; 3]);
    assert_eq!(on_h, expected);
    let mut expected = [Level::Unknown; 8];
    expected[..4].copy_from_slice(&[Level::Low, Level::Low, Level::Low, Level::High]);
    assert_eq!(off_h, expected);
}

/// A channel run on invalidated registers stops the run.
#[test]
fn running_a_channel_on_invalidated_registers_stops_the_run() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, FULL).await;
        cx.until(woke + START + us(10)).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        cx.delay(Time::from_ms(1)).await;
        write(controller, LED0_ON_L + 3, &[0]).await;
        wake(controller).await;
    });
    let undefined = ComponentFault::Undefined {
        what: "PWM from PCA9685 registers that an orderly shutdown invalidated",
    };
    assert_eq!(sim.run_until(Time::from_ms(5)), Err(in_u1(undefined)));
}

/// Table 5: EXTCLK must be set while SLEEP is set, and the counter then
/// runs on the rising edges of the EXTCLK pin, with no start-up time
/// (note 2).
#[test]
fn with_extclk_the_counter_counts_edges_of_the_pin() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let (controller, extclk) = (bench.controller, bench.extclk);
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, MODE1, &[SLEEP | AI]).await;
        write(controller, MODE1, &[SLEEP | EXTCLK | AI]).await;
        write(controller, PRE_SCALE, &[3]).await;
        write(controller, LED0_ON_L, &channel(2, 5)).await;
        write(controller, MODE1, &[EXTCLK | AI]).await;
        let began = cx.now();
        for _ in 0..4 * 6 {
            cx.drive(extclk, Drive::High);
            cx.delay(us(1)).await;
            cx.drive(extclk, Drive::Low);
            cx.delay(us(1)).await;
        }
        began
    });
    let began = finish(&mut sim, &task, Time::from_ms(10));
    // The 8th rising edge ends count 1, the 20th count 4.
    assert_eq!(
        changes(&sim, bench.pins.led[0]),
        [(began + us(2 * 8 - 2), Level::High), (began + us(2 * 20 - 2), Level::Low)]
    );
}

/// Table 5: "To use the EXTCLK pin, this bit must be set by the following
/// sequence", SLEEP first.
#[test]
fn setting_extclk_while_awake_stops_the_run() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        write(controller, MODE1, &[AI]).await;
        write(controller, MODE1, &[EXTCLK | AI]).await;
    });
    let undefined = ComponentFault::Undefined {
        what: "setting a PCA9685's EXTCLK bit other than while SLEEP is set (table 5)",
    };
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(in_u1(undefined)));
}

/// Section 7.6 and figure 12: the General Call address and 06h, each
/// acknowledged, then a STOP, reset the chip to its power-up state,
/// outputs low. Another data byte is not acknowledged, and neither is a
/// read from the General Call address.
#[test]
fn a_software_reset_restores_the_power_up_state() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, FULL, 0).await;
        cx.until(woke + START + us(10)).await;
        controller.start().await;
        let read_acknowledged = controller.send(0x01).await;
        controller.start().await;
        controller.send(0x00).await;
        let wrong = controller.send(0x07).await;
        controller.stop().await;
        let before = read(controller, MODE1, 1).await[0];
        controller.start().await;
        let call = controller.send(0x00).await;
        let swrst = controller.send(0x06).await;
        controller.stop().await;
        let after = read(controller, MODE1, 1).await[0];
        let led = read(controller, LED0_ON_L, 1).await;
        (read_acknowledged, wrong, before, call, swrst, after, led)
    });
    let result = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(result, (false, false, AI, true, true, 0x11, vec![0]));
    assert_eq!(sim.nets().level(bench.pins.led[0]), Level::Low);
}

/// Table 15 note 1: the bus interface resets itself if SDA or SCL is held
/// low for "a minimum of 25 ms", which the model does not follow.
#[test]
fn a_bus_held_low_for_25_ms_in_a_transfer_stops_the_run() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.send(WRITE).await;
        cx.delay(Time::from_ms(30)).await;
    });
    let unmodelled = ComponentFault::Unmodelled {
        what: "the PCA9685's bus time-out, with SDA or SCL held low for 25 ms",
    };
    assert_eq!(sim.run_until(Time::from_ms(40)), Err(in_u1(unmodelled)));
}

/// Section 7.4: OE decides between the PWM's level and OUTNE's. At a level
/// nobody knows, so are the outputs, unless both give the same.
#[test]
fn an_unknown_oe_leaves_the_outputs_unknown_unless_both_agree() {
    for (mode2, level) in [(OUTDRV | INVRT, Level::Low), (OUTDRV, Level::Unknown)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        sim.allow(FindingKind::UnknownInput);
        let (controller, oe) = (bench.controller, bench.oe);
        let task = sim.build(bench.bench).spawn(move |cx| async move {
            write(controller, MODE2, &[mode2]).await;
            let woke = run_channel_0(controller, FULL, 0).await;
            cx.until(woke + START + us(10)).await;
            cx.drive(oe, Drive::Unknown);
        });
        finish(&mut sim, &task, Time::from_ms(10));
        assert_eq!(sim.nets().level(bench.pins.led[0]), level, "MODE2 {mode2:#04x}");
    }
}

/// Figure 10, example 4: LEDn_OFF_H bit 4 turns an output that is on off,
/// from the start of the next cycle. Section 7.3.4: ALL_LED_ON and
/// ALL_LED_OFF write every channel, here with no count of 0.
#[test]
fn always_off_turns_an_output_off_at_the_next_cycle() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, MODE1, &[SLEEP | AI]).await;
        write(controller, PRE_SCALE, &[3]).await;
        write(controller, ALL_LED_ON_L, &channel(2048, 100)).await;
        let start = wake(controller).await + START;
        cx.until(start + COUNT * 10).await;
        write(controller, ALL_LED_ON_L + 3, &[0x10]).await;
        start
    });
    let start = finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(
        changes(&sim, bench.pins.led[0]),
        [(start + COUNT * 2048, Level::High), (start + COUNT * 4096, Level::Low)]
    );
}

/// Tables 6, 7 and 10: bits 7 to 5 of MODE2 and of the high bytes of a
/// channel, and bit 0 of ALLCALLADR, read 0 whatever is written.
#[test]
fn read_only_bits_read_0() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut values = Vec::new();
        for register in [MODE2, ALLCALLADR, LED0_ON_L + 1, LED0_ON_L + 3] {
            write(controller, register, &[0xFF]).await;
            values.push(read(controller, register, 1).await[0]);
        }
        values
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), [0x1F, 0xFE, 0x1F, 0x1F]);
}

/// Table 5 note 2: the window is 500 µs. An access to the PWM registers
/// at its end is outside it, one 1 ns sooner inside.
#[test]
fn the_window_after_waking_lasts_500_us() {
    for (sooner, finding) in [(ns(1), true), (Time::ZERO, false)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench(&mut sim, rails);
        sim.build(bench).spawn(move |cx| async move {
            let woke = wake(controller).await;
            // The START, two bytes, and the last bit of the data byte
            // rising: 4 + 36 + 36 + 29 quarters.
            cx.until(woke + START - sooner - controller.quarter * 105).await;
            write(controller, LED0_ON_L, &[0]).await;
        });
        let result = sim.run_until(Time::from_ms(10));
        assert_eq!(result.is_err(), finding, "{sooner:?} sooner: {result:?}");
    }
}

/// Section 7.3.1.1: SLEEP must be clear for 500 µs before RESTART is
/// written, so a restart while it is still set is a finding.
#[test]
fn a_restart_while_still_asleep_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        let woke = run_channel_0(controller, 0, 2048).await;
        cx.until(woke + START + us(10)).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        cx.delay(Time::from_ms(1)).await;
        write(controller, MODE1, &[RESTART | SLEEP | AI]).await;
    });
    let expected = (FindingKind::SetupTime, "500 µs, SLEEP cleared to RESTART");
    assert_eq!(stopped_by(&mut sim, Time::from_ms(10)), expected);
}

/// Table 5: "A user write of logic 0 will have no effect" on RESTART, and
/// with no restart pending a 1 has none either.
#[test]
fn writing_restart_with_none_pending_does_nothing() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, MODE1, &[RESTART | SLEEP | ALLCALL]).await;
        read(controller, MODE1, 1).await[0]
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), SLEEP | ALLCALL);
}

/// Table 5: EXTCLK is set by writing it together with SLEEP, once SLEEP
/// is set, and is "a 'sticky bit'" that a write of 0 does not clear.
#[test]
fn extclk_is_set_together_with_sleep_and_sticks() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench: id, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(id).spawn(move |_| async move {
        write(controller, MODE1, &[SLEEP | EXTCLK]).await;
        write(controller, MODE1, &[SLEEP]).await;
        read(controller, MODE1, 1).await[0]
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), EXTCLK | SLEEP);

    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| write(controller, MODE1, &[EXTCLK | AI]));
    let undefined = ComponentFault::Undefined {
        what: "setting a PCA9685's EXTCLK bit other than while SLEEP is set (table 5)",
    };
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(in_u1(undefined)));
}

/// Section 7.3.1.1: after an orderly shutdown the PWM registers "must be
/// reloaded before reuse". Reloaded, a channel runs. Left always off, the
/// channels need no reload.
#[test]
fn after_an_orderly_shutdown_reloaded_or_off_channels_run() {
    for reload in [true, false] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        let controller = bench.controller;
        let task = sim.build(bench.bench).spawn(move |cx| async move {
            let woke = run_channel_0(controller, 0, FULL).await;
            cx.until(woke + START + us(10)).await;
            write(controller, MODE1, &[SLEEP | AI]).await;
            cx.delay(Time::from_ms(1)).await;
            if reload {
                write(controller, LED0_ON_L, &channel(0, 2048)).await;
            }
            wake(controller).await;
        });
        finish(&mut sim, &task, Time::from_ms(10));
        let pulses = changes(&sim, bench.pins.led[0]).len();
        assert_eq!(pulses > 0, reload, "reload {reload}");
    }
}

/// Section 7.6: a Software Reset with another data byte, or a repeated
/// START before its STOP, does not have the format of figure 12, and
/// resets nothing.
#[test]
fn a_software_reset_out_of_format_does_nothing() {
    for repeated_start in [false, true] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench(&mut sim, rails);
        let task = sim.build(bench).spawn(move |_| async move {
            write(controller, MODE1, &[SLEEP]).await;
            controller.start().await;
            controller.send(0x00).await;
            controller.send(0x06).await;
            let extra = if repeated_start {
                controller.start().await;
                controller.send(WRITE).await
            } else {
                controller.send(0x07).await
            };
            controller.stop().await;
            (extra, read(controller, MODE1, 1).await[0])
        });
        let expected = (repeated_start, SLEEP);
        assert_eq!(finish(&mut sim, &task, Time::from_ms(10)), expected);
    }
}

/// Table 15 note 1: the time-out acts on the bus interface. A line held
/// low with no transfer to the chip in progress leaves nothing to reset.
#[test]
fn a_bus_held_low_outside_a_transfer_to_the_chip_is_no_fault() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.send(0x90).await;
        cx.delay(Time::from_ms(30)).await;
    });
    finish(&mut sim, &task, Time::from_ms(40));
}

/// Table 5 note 2: the window belongs to the oscillator's start. A chip
/// put back to sleep within it has no oscillator starting, and the PWM
/// registers may be accessed.
#[test]
fn back_asleep_within_the_window_the_pwm_registers_may_be_accessed() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, mut controller, .. } = bench(&mut sim, rails);
    // 250 kHz, so that all of it comes within the window.
    controller.quarter = us(1);
    let task = sim.build(bench).spawn(move |cx| async move {
        let woke = wake(controller).await;
        write(controller, MODE1, &[SLEEP | AI]).await;
        write(controller, LED0_ON_L, &[0]).await;
        cx.now() - woke
    });
    assert!(finish(&mut sim, &task, Time::from_ms(10)) < START);
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("PCA9685".into()) }
}

/// `fault` as U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// A0 to A4 are on pins 1 to 5, LED0 to LED7 on 6 to 13, LED8 to LED15 on 15 to
/// 22, OE on 23, A5 on 24, EXTCLK on 25, SCL on 26 and SDA on 27, with VSS on 14
/// and VDD on 28.
///
/// Table 3, TSSOP28.
#[test]
fn the_pinout_follows_the_datasheet() {
    let package = PCA9685.package();
    let wiring = PCA9685.wiring(package_nets(package.pins));
    let Pins { address, scl, sda, oe, extclk, led } = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(address.map(pin_number), [1, 2, 3, 4, 5, 24]);
    assert_eq!([oe, extclk, scl, sda].map(pin_number), [23, 25, 26, 27]);
    assert_eq!(
        led[..8].iter().copied().map(pin_number).collect::<Vec<_>>(),
        [6, 7, 8, 9, 10, 11, 12, 13]
    );
    assert_eq!(
        led[8..].iter().copied().map(pin_number).collect::<Vec<_>>(),
        [15, 16, 17, 18, 19, 20, 21, 22]
    );
    check_pinout(package, address.into_iter().chain([scl, sda, oe, extclk]).chain(led));
}

/// Table 15, Fast-mode Plus: tVD;DAT is 0.05 µs to 0.45 µs. tPLZ, tPZH and tPLH
/// are at most 40 ns, and tPZL, tPHZ and tPHL 60 ns.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let mut of = |param| Timing::of(&Parameters::new(PARAMETERS).params(param), &sim.build(u1));
    let longest = of(Param::Maximum);
    assert_eq!(longest, Timing::FAST_MODE_PLUS);
    let outputs = longest.output_enable;
    assert_eq!([outputs.low_to_off, outputs.off_to_high, outputs.low_to_high], [ns(40); 3]);
    assert_eq!([outputs.off_to_low, outputs.high_to_off, outputs.high_to_low], [ns(60); 3]);
    assert_eq!(longest.bus.output_valid, ns(450));
    assert_eq!(of(Param::Minimum).bus.output_valid, ns(50));
}

/// Section 7.5: the registers "are initialized to their default states" when the
/// power returns. Table 5: the chip is asleep then. The channel runs before,
/// always on, and not after.
#[test]
fn a_loss_of_power_resets_the_registers_and_stops_the_pwm() {
    let mut bench = testing::Bench::new(&PCA9685, None);
    bench.set(&["A0", "A1", "A2", "A3", "A4", "A5", "OE", "EXTCLK"], false);
    let controller = bench.i2c();
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        run_channel_0(controller, FULL, 0).await;
        cx.until(Time::from_ms(20)).await;
        (read(controller, MODE1, 1).await, read(controller, LED0_ON_L, 1).await)
    });
    bench.run(Time::from_ms(10));
    assert_eq!((bench.level("LED0"), bench.level("LED1")), (Level::High, Level::Low));
    bench.power(false);
    bench.run(Time::from_ms(1));
    assert_eq!((bench.level("LED0"), bench.level("LED1")), (Level::Floating, Level::Floating));
    bench.power(true);
    bench.run(us(1));
    assert_eq!((bench.level("LED0"), bench.level("LED1")), (Level::Low, Level::Low));
    assert_eq!(bench.finish(&task), (vec![SLEEP | ALLCALL], vec![0]));
    assert_eq!(bench.level("LED0"), Level::Low);
}
