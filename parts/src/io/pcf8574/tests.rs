//! Tests cite NXP's PCF8574/PCF8574A data sheet, PCF8574_PCF8574A rev 5.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{PCF8574, PCF8574A, Pins, Timing, Variant, add, pinout};
use crate::testing::{check_pinout, package_nets, pin_number};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use crate::description::testing;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// A quarter of the period of SCL: 50 kHz, within the limits of table 10.
const QUARTER: Time = us(5);

/// The controller's address bytes for a PCF8574 with A2 to A0 low:
/// `0100 000` (table 4).
const WRITE: u8 = 0x40;
const READ: u8 = 0x41;

struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    pins: Pins,
    /// The bench's drivers on P0 to P7, not driving.
    p: [DriverId; 8],
    /// The bench's drivers on A0 to A2, driving them low.
    address: [DriverId; 3],
}

/// One PCF8574 or PCF8574A, with A2 to A0 low, a pull-up on INT and
/// nothing on its P pins.
fn bench_of(sim: &mut Sim, variant: Variant, rails: Rails) -> Bench {
    let mut net = |name: String| sim.add_net(&name);
    let pins = Pins {
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        scl: net("SCL".into()),
        sda: net("SDA".into()),
        int: net("INT".into()),
        p: std::array::from_fn(|bit| net(format!("P{bit}"))),
    };
    let value = match variant {
        Variant::Pcf8574 => "PCF8574",
        Variant::Pcf8574A => "PCF8574A",
    };
    let u1 = sim.add_component("U1", Some(value));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), variant, pins, Timing::MAX);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    controller.quarter = QUARTER;
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    driver(pins.int, Drive::PullUp);
    let address = [pins.a0, pins.a1, pins.a2].map(|net| driver(net, Drive::Low));
    let p = pins.p.map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER));
    Bench { bench, controller, pins, p, address }
}

fn bench(sim: &mut Sim, rails: Rails) -> Bench {
    bench_of(sim, Variant::Pcf8574, rails)
}

/// Send a byte that the chip acknowledges. Returns when SCL rose in its
/// acknowledge clock: a quarter into the ninth of its clocks of four
/// quarters.
async fn send(controller: Controller, byte: u8) -> Time {
    let rise = controller.cx.now() + QUARTER * 33;
    assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    rise
}

/// Write `data` to the port (section 8.2). Returns when SCL rose in each
/// acknowledge, the address's first.
async fn write(controller: Controller, data: &[u8]) -> Vec<Time> {
    controller.start().await;
    let mut rises = Vec::new();
    for &byte in [WRITE].iter().chain(data) {
        rises.push(send(controller, byte).await);
    }
    controller.stop().await;
    rises
}

/// Read `count` bytes from the port (section 8.3). Returns them, and when
/// SCL rose in the acknowledge of the address.
async fn read(controller: Controller, count: usize) -> (Vec<u8>, Time) {
    controller.start().await;
    let rise = send(controller, READ).await;
    (controller.receive_all(count).await, rise)
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The changes of a net after time zero.
fn changes(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).iter().copied().filter(|&(time, _)| time > Time::ZERO).collect()
}

/// Each variant acknowledges its own fixed address bits followed by the levels
/// of A2, A1 and A0.
///
/// Tables 4 and 5: the PCF8574 answers to `0100` and the levels of A2, A1 and
/// A0, and the PCF8574A to `0111` and the same.
#[test]
fn each_variant_answers_to_its_own_addresses() {
    for (variant, fixed) in [(Variant::Pcf8574, 0x20), (Variant::Pcf8574A, 0x38)] {
        for pins in 0..8u8 {
            let mut sim = Sim::new();
            let rails = sim.add_rails("VCC", "GND");
            let bench = bench_of(&mut sim, variant, rails);
            for (bit, driver) in bench.address.into_iter().enumerate() {
                let high = pins >> bit & 1 != 0;
                sim.drive(driver, if high { Drive::High } else { Drive::Low });
            }
            let controller = bench.controller;
            let task = sim.build(bench.bench).spawn(move |_| async move {
                let mut answered = Vec::new();
                for address in 0..0x80u8 {
                    controller.start().await;
                    if controller.send(address << 1).await {
                        answered.push(address);
                    }
                    controller.stop().await;
                }
                answered
            });
            assert_eq!(sim.run_until(Time::from_ms(30)), Ok(Stop::Deadline));
            let answered = sim.take_result(&task).expect("the bench is done");
            assert_eq!(answered, [fixed | pins], "{variant:?} with {pins:03b}");
        }
    }
}

/// A floating address pin is a finding that stops the run.
///
/// Section 7.1: the address pins have no pull-ups, "so they must be externally
/// held HIGH or LOW". As nobody knows whether the chip answers then, the run
/// stops.
#[test]
fn a_floating_address_pin_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.address[2], Drive::HighZ);
    sim.allow(FindingKind::FloatingInput);
    let controller = bench.controller;
    sim.build(bench.bench).spawn(move |_| write(controller, &[0x00]));
    let undefined = ComponentFault::Undefined {
        what: "whether a PCF8574 answers with an address pin that is not a plain 0 or 1",
    };
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(in_u1(undefined)));
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::FloatingInput, "A2")]);
}

/// Every pin is an input pulled weakly high at power-on.
///
/// Section 8.4 and table 9 note 1: at power-on every pin is an input, held high
/// by a weak current source that an external low overcomes.
#[test]
fn every_pin_is_pulled_weakly_high_at_power_on() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[5], Drive::Low);
    assert_eq!(sim.run_until(us(1)), Ok(Stop::Deadline));
    let levels = bench.pins.p.map(|net| sim.nets().level(net));
    let mut expected = [Level::High; 8];
    expected[5] = Level::Low;
    assert_eq!(levels, expected);
}

/// Each byte written sets the pins within tv(Q) after the rising edge of its
/// acknowledge clock.
///
/// Section 8.2 and figure 8: the port takes each byte written at the write
/// pulse, the rising edge of its acknowledge clock. A 0 pulls a pin low and a 1
/// leaves it to the weak pull-up. Table 10: within tv(Q), 4 µs.
#[test]
fn each_byte_written_sets_the_pins_tv_q_after_its_acknowledge() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task =
        sim.build(bench.bench).spawn(move |_| write(controller, &[0b1010_0011, 0b1010_0111]));
    let rises = finish(&mut sim, &task);
    let p = |bit: usize| changes(&sim, bench.pins.p[bit]);
    assert_eq!(p(2), [(rises[1] + us(4), Level::Low), (rises[2] + us(4), Level::High)]);
    assert_eq!(p(4), [(rises[1] + us(4), Level::Low)]);
    assert_eq!(p(1), []);
}

/// A pin written 1 can be pulled low from outside.
///
/// Section 8.1: a pin written 1 is held high only by the weak pull-up, so that
/// something else can pull it low. The accelerator only speeds up its rising
/// edge.
#[test]
fn a_pin_written_1_can_be_pulled_low_from_outside() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[0], Drive::Low);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        write(controller, &[0xFF]).await;
        read(controller, 1).await.0
    });
    assert_eq!(finish(&mut sim, &task), [0xFE]);
}

/// A pin written 0 reads 0, though something outside pulls it up.
///
/// Section 8.3: a read gives "the actual state of the pin". A pin used as an
/// input must be written 1 first (section 8.2).
#[test]
fn a_pin_written_0_reads_0() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[3], Drive::PullUp);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        write(controller, &[0xF7]).await;
        read(controller, 1).await.0
    });
    assert_eq!(finish(&mut sim, &task), [0xF7]);
}

/// Each byte read gives the levels on the pins at the acknowledge before it.
///
/// Section 8.3 and figure 9: the read pulse in the acknowledge of the address,
/// and in each acknowledge from the controller, takes the levels that the next
/// byte sends.
#[test]
fn each_byte_read_gives_the_levels_at_the_acknowledge_before_it() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let (controller, p) = (bench.controller, bench.p);
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        controller.start().await;
        assert!(controller.send(READ).await);
        cx.drive(p[0], Drive::Low);
        let first = controller.receive(true).await;
        cx.drive(p[1], Drive::Low);
        let second = controller.receive(false).await;
        controller.stop().await;
        [first, second]
    });
    assert_eq!(finish(&mut sim, &task), [0xFF, 0xFE]);
}

/// A pin that changes within th(D) after a read pulse is a finding.
///
/// Figure 9 and table 10: the pins must hold their levels for th(D), 4 µs,
/// after a read pulse. A change sooner is lost.
#[test]
fn a_pin_changing_within_th_d_of_a_read_pulse_is_a_finding() {
    for (after, finding) in [(us(3), true), (us(4), false)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        let (controller, p) = (bench.controller, bench.p);
        sim.build(bench.bench).spawn(move |cx| async move {
            controller.start().await;
            for bit in (0..8).rev() {
                controller.clock(READ >> bit & 1 != 0).await;
            }
            // The acknowledge clock rises a quarter into it.
            controller.sda(true);
            controller.wait().await;
            controller.scl(true);
            cx.delay(after).await;
            cx.drive(p[6], Drive::Low);
        });
        let result = sim.run_until(Time::from_ms(1));
        if finding {
            let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
                result
            else {
                panic!("no finding")
            };
            assert_eq!((kind, by), (FindingKind::HoldTime, "th(D), read pulse to P changing"));
        } else {
            assert_eq!(result, Ok(Stop::Deadline));
        }
    }
}

/// INT is active from power-on while a pin is held low.
///
/// Section 8.5: "At power-on reset all ports are in Input mode and the initial
/// state of the ports is HIGH, therefore, for any port pin that is pulled LOW
/// or driven LOW by external source, the interrupt output will be active".
#[test]
fn int_is_active_from_power_on_while_a_pin_is_held_low() {
    for (drive, level) in [(Drive::Low, Level::Low), (Drive::HighZ, Level::High)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        sim.drive(bench.p[2], drive);
        assert_eq!(sim.run_until(us(1)), Ok(Stop::Deadline));
        assert_eq!(sim.nets().level(bench.pins.int), level);
    }
}

/// INT becomes active when a pin leaves its last read level and inactive when
/// it returns.
///
/// Section 8.5: an edge on a pin makes INT active, and it resets when "data on
/// the port is changed to the original setting". Table 10: INT is valid within
/// tv(INT), 4 µs.
#[test]
fn int_follows_a_pin_away_from_its_last_read_level_and_back() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.schedule_drive(bench.p[7], Drive::Low, us(100));
    sim.schedule_drive(bench.p[7], Drive::HighZ, us(200));
    assert_eq!(sim.run_until(us(300)), Ok(Stop::Deadline));
    assert_eq!(changes(&sim, bench.pins.int), [(us(104), Level::Low), (us(204), Level::High)]);
}

/// A read resets INT within trst(INT) after the acknowledge of its address.
///
/// Section 8.5: "The interrupt is reset (HIGH) in the Read mode on the rising
/// edge of the read from port pulse", in the acknowledge of the address (figure
/// 9). Table 10: within trst(INT), 4 µs.
#[test]
fn a_read_resets_int_trst_int_after_its_address_is_acknowledged() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[0], Drive::Low);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| read(controller, 1));
    let (bytes, rise) = finish(&mut sim, &task);
    assert_eq!(bytes, [0xFE]);
    assert_eq!(changes(&sim, bench.pins.int), [(rise + us(4), Level::High)]);
}

/// A write resets INT, and the pins it changes raise INT again.
///
/// Section 8.5: a write resets INT, always by the end of its write pulse. The
/// pins it changes then raise INT again, as "any rising or falling edge of the
/// port inputs" does.
#[test]
fn a_write_resets_int_and_the_pins_it_changes_raise_it_again() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        let mut rises = write(controller, &[0xFF]).await;
        cx.delay(us(100)).await;
        rises.extend(write(controller, &[0xFE]).await);
        rises
    });
    sim.schedule_drive(bench.p[4], Drive::Low, us(1));
    let rises = finish(&mut sim, &task);
    // The first write's address leaves INT unknown, its byte resets it.
    // The second write's byte pulls P0 low.
    assert_eq!(
        changes(&sim, bench.pins.int),
        [
            (us(5), Level::Low),
            (rises[0] + us(4), Level::Unknown),
            (rises[1] + us(4), Level::High),
            (rises[3] + us(8), Level::Low),
        ]
    );
}

/// A write of only an address leaves an active INT at a level nobody knows.
///
/// Section 8.5: a write "may" reset INT at the acknowledge of its address.
/// Nobody says whether it does, so INT stays unknown until a read or a write to
/// the port decides it.
#[test]
fn a_write_of_only_an_address_leaves_an_active_int_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[4], Drive::Low);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        let written = write(controller, &[]).await;
        (written[0], read(controller, 1).await)
    });
    let (written, (bytes, read)) = finish(&mut sim, &task);
    assert_eq!(bytes, [0xEF]);
    assert_eq!(
        changes(&sim, bench.pins.int),
        [(written + us(4), Level::Unknown), (read + us(4), Level::High)]
    );
}

/// A write of only an address leaves an inactive INT inactive.
///
/// Whether or not the acknowledge of the address resets INT (section 8.5), a
/// reset changes nothing then.
#[test]
fn a_write_of_only_an_address_leaves_an_inactive_int_alone() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| write(controller, &[]));
    finish(&mut sim, &task);
    assert_eq!(changes(&sim, bench.pins.int), []);
}

/// A byte that a STOP cuts short leaves the pins as they were.
///
/// Figure 9: a transfer that a STOP cuts short leaves the port as "data present
/// at the last acknowledge phase".
#[test]
fn a_byte_cut_short_by_a_stop_leaves_the_pins_alone() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        controller.start().await;
        assert!(controller.send(WRITE).await);
        assert!(controller.send(0x0F).await);
        for _ in 0..4 {
            controller.clock(false).await;
        }
        controller.stop().await;
    });
    finish(&mut sim, &task);
    let levels = bench.pins.p.map(|net| sim.nets().level(net));
    let expected: [Level; 8] =
        std::array::from_fn(|bit| if bit < 4 { Level::High } else { Level::Low });
    assert_eq!(levels, expected);
}

/// A START held for less than 4 µs is a finding.
///
/// Table 10: a START is held at least tHD;STA, 4 µs, as Standard-mode asks. The
/// chip runs at up to 100 kHz.
#[test]
fn a_start_held_under_4_us_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, mut controller, .. } = bench(&mut sim, rails);
    controller.quarter = Time::from_ns(3900);
    sim.build(bench).spawn(move |_| write(controller, &[0x00]));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        sim.run_until(Time::from_ms(1))
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::SetupTime, "tHD;STA, START to SCL falling"));
}

/// Reading a pin at a level nobody knows is a finding, and the bit goes out
/// unknown.
///
/// Section 8.3: a read sends the levels on the pins.
#[test]
fn reading_a_pin_at_an_unknown_level_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[1], Drive::Unknown);
    sim.allow(FindingKind::UnknownInput);
    let controller = bench.controller;
    let task = sim.build(bench.bench).spawn(move |_| async move {
        controller.start().await;
        send(controller, READ).await;
        let levels = controller.receive_levels(false).await;
        controller.stop().await;
        levels
    });
    let mut expected = [Level::High; 8];
    expected[6] = Level::Unknown;
    assert_eq!(finish(&mut sim, &task), expected);
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::UnknownInput, "P1")]);
}

/// A pin at an unknown level leaves INT unknown, unless another pin certainly
/// differs.
///
/// Section 8.5: INT is active while a pin differs from what the last read took.
#[test]
fn a_pin_at_an_unknown_level_leaves_int_unknown_unless_another_decides_it() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.schedule_drive(bench.p[1], Drive::Unknown, us(100));
    sim.schedule_drive(bench.p[2], Drive::Low, us(200));
    sim.schedule_drive(bench.p[2], Drive::HighZ, us(300));
    assert_eq!(sim.run_until(us(400)), Ok(Stop::Deadline));
    assert_eq!(
        changes(&sim, bench.pins.int),
        [(us(104), Level::Unknown), (us(204), Level::Low), (us(304), Level::Unknown)]
    );
}

/// A pin that a read took as unknown leaves INT unknown until a later read
/// takes a plain level.
///
/// Section 8.5: INT is active while a pin differs from what the last read took,
/// and an unknown level differs or not, nobody knows. That holds after the pin
/// settles.
#[test]
fn a_pin_read_at_an_unknown_level_leaves_int_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    sim.drive(bench.p[1], Drive::Unknown);
    sim.allow(FindingKind::UnknownInput);
    let (controller, p) = (bench.controller, bench.p);
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        controller.start().await;
        send(controller, READ).await;
        controller.receive_levels(false).await;
        controller.stop().await;
        cx.drive(p[1], Drive::HighZ);
    });
    finish(&mut sim, &task);
    assert_eq!(changes(&sim, bench.pins.int), []);
    assert_eq!(sim.nets().level(bench.pins.int), Level::Unknown);
}

/// The controller's not-acknowledge of the last byte takes no read pulse.
///
/// Figure 9: the controller's acknowledge takes a read pulse, its
/// not-acknowledge of the last byte does not. So a pin that changes in the last
/// byte keeps INT active.
#[test]
fn the_not_acknowledge_of_the_last_byte_takes_no_read_pulse() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let (controller, p) = (bench.controller, bench.p);
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        controller.start().await;
        send(controller, READ).await;
        controller.wait().await;
        cx.drive(p[3], Drive::Low);
        controller.receive(false).await;
        controller.stop().await;
    });
    finish(&mut sim, &task);
    assert_eq!(sim.nets().level(bench.pins.int), Level::Low);
}

/// Driving a pin written 0 high from outside is a short circuit.
///
/// Section 8.1: a pin written 0 is held low by a strong transistor, and driving
/// it high from outside "could potentially damage the part".
#[test]
fn driving_a_pin_written_0_high_is_a_short_circuit() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    let (controller, p) = (bench.controller, bench.p);
    sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, &[0xFE]).await;
        cx.drive(p[0], Drive::High);
    });
    let Err(Fault::ShortCircuit { net, components, .. }) = sim.run_until(Time::from_ms(1)) else {
        panic!("no short circuit");
    };
    assert_eq!(net, "P0");
    assert_eq!(components, [u1(), Component { reference: "bench".into(), value: None }]);
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("PCF8574".into()) }
}

/// `fault` as U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// A0 to A2 are on pins 1 to 3, P0 to P3 on 4 to 7, P4 to P7 on 9 to 12, INT on
/// 13, SCL on 14 and SDA on 15, with VSS on 8 and VDD on 16.
///
/// Table 3, DIP16 and SO16.
#[test]
fn the_pinout_follows_the_datasheet() {
    for part in [&PCF8574, &PCF8574A] {
        let package = part.package();
        let wiring = part.wiring(package_nets(package.pins));
        let Pins { a0, a1, a2, scl, sda, int, p } = pinout(&|pin| wiring.pins[pin]);
        let pins = [a0, a1, a2, int, scl, sda];
        assert_eq!(pins.map(pin_number), [1, 2, 3, 13, 14, 15]);
        assert_eq!(p.map(pin_number), [4, 5, 6, 7, 9, 10, 11, 12]);
        check_pinout(package, pins.into_iter().chain(p));
    }
}

/// Table 10: tVD;DAT is at most 3.4 µs, and tv(Q), tv(INT) and trst(INT) 4 µs.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let parameters =
        Parameters::new(PCF8574.parameters(&PCF8574.columns[0])).params(Param::Maximum);
    let timing = Timing::of(&parameters, &sim.build(u1));
    assert_eq!(timing, Timing::MAX);
    assert_eq!(timing.bus.output_valid, Time::from_ns(3400));
    assert_eq!([timing.output_valid, timing.interrupt_valid, timing.interrupt_reset], [us(4); 3]);
}

/// Tables 4 and 5: with A2 to A0 low, the PCF8574 is at 40h and the PCF8574A at
/// 70h.
#[test]
fn the_two_parts_answer_to_their_own_addresses() {
    for (part, answers) in [(&PCF8574, [true, false]), (&PCF8574A, [false, true])] {
        let mut bench = testing::Bench::new(part, None);
        bench.set(&["A0", "A1", "A2"], false);
        let controller = Controller { quarter: QUARTER, ..bench.i2c() };
        let task = bench.sim.build(bench.component).spawn(move |_| async move {
            let mut answered = [false; 2];
            for (answer, address) in answered.iter_mut().zip([0x40, 0x70]) {
                controller.start().await;
                *answer = controller.send(address).await;
                controller.stop().await;
            }
            answered
        });
        assert_eq!(bench.finish(&task), answers, "{}", part.names[0].0);
    }
}

/// Section 8.4: the power-on reset sets "all I/Os to inputs with weak current
/// source to VDD". Section 8.5: INT compares the pins with high then, so that a
/// pin held low makes it active.
#[test]
fn a_loss_of_power_resets_the_port() {
    let mut bench = testing::Bench::new(&PCF8574, None);
    bench.set(&["A0", "A1", "A2"], false);
    let controller = Controller { quarter: QUARTER, ..bench.i2c() };
    bench.sim.build(bench.component).spawn(move |_| async move {
        write(controller, &[0xF0]).await;
    });
    bench.run(Time::from_ms(5));
    assert_eq!((bench.level("P0"), bench.level("P7")), (Level::Low, Level::High));
    bench.power(false);
    bench.run(us(10));
    assert_eq!((bench.level("P0"), bench.level("P7")), (Level::Floating, Level::Floating));
    bench.power(true);
    bench.run(us(10));
    assert_eq!((bench.level("P0"), bench.level("P7")), (Level::High, Level::High));
    assert_eq!(bench.level("INT"), Level::Floating);
    bench.power(false);
    bench.set(&["P3"], false);
    bench.run(us(10));
    bench.power(true);
    bench.run(us(10));
    assert_eq!(bench.level("INT"), Level::Low);
}
