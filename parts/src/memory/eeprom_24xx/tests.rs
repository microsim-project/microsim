//! Tests of the 24XX256, which cite Microchip's 24AA256/24LC256/24FC256
//! data sheet, DS20001203W.
//!
//! What differs between the sizes has tests of each size in [`sizes`].

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::{Controller, QUARTER};

use super::{Eeprom, Pins, Size, Timing, add};

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// The byte at each address of the memory the benches start with.
fn image_byte(address: usize) -> u8 {
    (address * 7 + 3) as u8
}

/// The name of a 24XX EEPROM of `size`.
fn value(size: Size) -> &'static str {
    match size {
        Size::Kbit1 => "24XX01",
        Size::Kbit2 => "24XX02",
        Size::Kbit4 => "24XX04",
        Size::Kbit8 => "24XX08",
        Size::Kbit16 => "24XX16",
        Size::Kbit32 => "24XX32A",
        Size::Kbit64 => "24XX64",
        Size::Kbit128 => "24XX128",
        Size::Kbit256 => "24XX256",
        Size::Kbit512 => "24XX512",
        Size::Kbit1024 => "24XX1025",
    }
}

/// The fault that U1, an EEPROM of `size`, stopped the run with. It panics
/// on a fault of anything else.
fn of_u1(fault: Fault, size: Size) -> ComponentFault {
    let u1 = Component { reference: "U1".into(), value: Some(value(size).into()) };
    match fault {
        Fault::Component { component, fault } if component == u1 => fault,
        fault => panic!("not a fault of U1: {fault:?}"),
    }
}

/// Put a 24XX EEPROM of `size` on the board as U1, holding `memory`.
fn chip(
    sim: &mut Sim,
    pins: Pins,
    size: Size,
    timing: Timing,
    memory: Vec<u8>,
    rails: Rails,
) -> Eeprom {
    let component = sim.add_component("U1", Some(value(size)));
    sim.set_rails(component, rails);
    add(&mut sim.build(component), pins, size, timing, memory)
}

/// The nets of a bench.
struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    eeprom: Eeprom,
    pins: Pins,
    a0: DriverId,
    wp: DriverId,
}

mod described;
mod kbit1024;
mod sizes;
mod small;

const PAGE: usize = Size::Kbit256.page();

/// One 24LC256 as [`bench_of`] has it.
fn bench(sim: &mut Sim, rails: Rails) -> Bench {
    bench_of(sim, Size::Kbit256, rails)
}

/// One 24XX EEPROM of `size` with pull-ups on SCL and SDA, A2 to A0 and WP
/// low, and a controller that leaves the bus idle.
fn bench_of(sim: &mut Sim, size: Size, rails: Rails) -> Bench {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        a0: net("A0"),
        a1: net("A1"),
        a2: net("A2"),
        scl: net("SCL"),
        sda: net("SDA"),
        wp: net("WP"),
    };
    let memory = (0..size.bytes()).map(image_byte).collect();
    let eeprom = chip(sim, pins, size, Timing::VCC_2V5, memory, rails);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    let mut low = |net| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
        driver
    };
    let (a0, wp) = (low(pins.a0), low(pins.wp));
    low(pins.a1);
    low(pins.a2);
    Bench { bench, controller, eeprom, pins, a0, wp }
}

/// A write of `data` from `address`, to its STOP. Returns whether the
/// chip acknowledged every byte.
async fn write(controller: Controller, address: u16, data: &[u8]) -> bool {
    controller.start().await;
    let [high, low] = address.to_be_bytes();
    let mut acknowledged = true;
    for byte in [0xA0, high, low].iter().chain(data) {
        acknowledged &= controller.send(*byte).await;
    }
    controller.stop().await;
    acknowledged
}

/// A random read of `count` bytes from `address`: section 8.2, and
/// section 8.3 for more than one byte.
async fn read(controller: Controller, address: u16, count: usize) -> Vec<u8> {
    controller.start().await;
    let [high, low] = address.to_be_bytes();
    for byte in [0xA0, high, low] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(0xA1).await, "the chip acknowledges the read");
    controller.receive_all(count).await
}

/// A current address read of `count` bytes (section 8.1).
async fn read_current(controller: Controller, count: usize) -> Vec<u8> {
    controller.start().await;
    assert!(controller.send(0xA1).await, "the chip acknowledges the read");
    controller.receive_all(count).await
}

/// A control byte for a write on its own, then STOP: whether the chip
/// acknowledges it (section 7.0).
async fn poll(controller: Controller) -> bool {
    controller.start().await;
    let acknowledged = controller.send(0xA0).await;
    controller.stop().await;
    acknowledged
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The run of a bench that stops with a fault.
fn fault_of<F: Future<Output = ()> + Send + 'static>(
    bench_task: impl FnOnce(Controller) -> F,
) -> Fault {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| bench_task(controller));
    sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault")
}

/// What the findings of a run were, by kind and what noticed them.
fn findings(sim: &Sim) -> Vec<(FindingKind, &'static str)> {
    sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
}

/// A random read sends the byte at the address written before it.
///
/// Section 8.2: after a write of the word address, a START and the control byte
/// with R/W set, the chip "will then issue an Acknowledge and transmit the
/// 8-bit data word".
#[test]
fn a_random_read_sends_the_addressed_byte() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, 0x1234, 1));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x1234)]);
    assert_eq!(findings(&sim), []);
}

/// A sequential read sends the bytes that follow for as long as the controller
/// acknowledges.
///
/// Section 8.3: an acknowledge "directs the 24XX256 to transmit the next
/// sequentially addressed 8-bit word".
#[test]
fn a_sequential_read_sends_the_bytes_that_follow() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, 0x0100, 4));
    let expected: Vec<_> = (0x100..0x104).map(image_byte).collect();
    assert_eq!(finish(&mut sim, &task), expected);
}

/// A sequential read rolls over from the last address to the first.
///
/// Section 8.3: "The internal Address Pointer will automatically roll over from
/// address 7FFF to address 0000".
#[test]
fn a_sequential_read_rolls_over_from_the_last_address_to_the_first() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, 0x7FFE, 3));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x7FFE), image_byte(0x7FFF), image_byte(0)]);
}

/// A current address read sends the byte after the last one read.
///
/// Section 8.1: "if the previous read access was to address n", the "next
/// current address read operation would access data from address n + 1".
#[test]
fn a_current_address_read_follows_the_last_byte_read() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        read(controller, 0x0040, 2).await;
        read_current(controller, 2).await
    });
    assert_eq!(finish(&mut sim, &task), [image_byte(0x42), image_byte(0x43)]);
}

/// The top bit of the address high byte is ignored.
///
/// Section 5.0: "Because only A14…A0 are used, the upper address bits are a
/// “don’t care.”"
#[test]
fn the_top_bit_of_the_address_is_ignored() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, 0x8000 | 0x0123, 1));
    assert_eq!(finish(&mut sim, &task), [image_byte(0x0123)]);
}

/// The chip acknowledges only the control bytes whose Chip Select bits match
/// its A pins.
///
/// Section 5.0: "The Chip Select bits in the control byte must correspond to
/// the logic levels on the corresponding A2, A1 and A0 pins for the device to
/// respond."
#[test]
fn the_chip_answers_only_to_the_levels_of_its_address_pins() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut answers = Vec::new();
        for control in [0xA0, 0xA2, 0xA4, 0xB2] {
            controller.start().await;
            answers.push(controller.send(control).await);
            controller.stop().await;
        }
        answers
    });
    assert_eq!(finish(&mut sim, &task), [false, true, false, false]);
}

/// An open address pin is a finding when the chip compares a control byte with
/// it.
///
/// Section 2.1: the address pins "must be connected to either VCC or VSS".
#[test]
fn an_open_address_pin_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::FloatingInput);
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::HighZ);
    sim.build(bench).spawn(move |_| async move {
        poll(controller).await;
    });
    sim.run_until(us(200)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::FloatingInput, "24XX A0")]);
}

/// A byte write stores the byte at its address.
///
/// Section 6.1: a byte write is the control byte, the address high and low
/// bytes and the data, after which the "Stop condition. This initiates the
/// internal write cycle".
#[test]
fn a_byte_write_stores_the_byte() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let acknowledged = write(controller, 0x0200, &[0x5A]).await;
        controller.cx.delay(Time::from_ms(5)).await;
        (acknowledged, read(controller, 0x01FF, 3).await)
    });
    let (acknowledged, read) = finish(&mut sim, &task);
    assert!(acknowledged);
    assert_eq!(read, [image_byte(0x1FF), 0x5A, image_byte(0x201)]);
    assert_eq!(eeprom.memory(&mut sim)[0x200], 0x5A);
}

/// After a byte write, a current address read sends the byte after the one
/// written.
///
/// Section 6.1: "After a byte write command, the internal address counter will
/// point to the address location following the one that was just written."
#[test]
fn after_a_byte_write_a_current_address_read_sends_the_next_byte() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, 0x0200, &[0x5A]).await;
        controller.cx.delay(Time::from_ms(5)).await;
        read_current(controller, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [image_byte(0x201)]);
}

/// A page write that crosses the end of its page wraps to the start of that
/// page.
///
/// Section 6.2: the "six lower Address Pointer bits" increment, and a page
/// write that "attempts to write across a physical page boundary" wraps "to the
/// beginning of the current page".
#[test]
fn a_page_write_wraps_to_the_start_of_its_page() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        write(controller, 0x007E, &[1, 2, 3, 4]).await;
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    assert_eq!(memory[0x7E..0x80], [1, 2]);
    assert_eq!(memory[0x40..0x42], [3, 4]);
    assert_eq!(memory[0x80], image_byte(0x80));
}

/// A page write of more than a page keeps the last bytes sent.
///
/// Section 6.2: if the controller sends "more than 64 bytes prior to generating
/// the Stop condition, the address counter will roll over and the previously
/// received data will be overwritten".
#[test]
fn a_page_write_of_more_than_a_page_keeps_the_last_bytes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, .. } = bench(&mut sim, rails);
    let data: Vec<u8> = (0..PAGE as u8 + 2).collect();
    sim.build(bench).spawn(move |_| async move {
        write(controller, 0x0100, &data).await;
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    let mut expected: Vec<u8> = (0..PAGE as u8).collect();
    expected[..2].copy_from_slice(&[PAGE as u8, PAGE as u8 + 1]);
    assert_eq!(memory[0x100..0x140], expected);
}

/// The chip does not acknowledge its control byte until the write cycle is
/// over.
///
/// Section 7.0: "Since the device will not acknowledge during a write cycle,
/// this can be used to determine when the cycle is complete". Table 1-2,
/// parameter 17: TWC is 5 ms at most, which the model takes.
#[test]
fn the_chip_does_not_acknowledge_until_the_write_cycle_is_over() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        write(controller, 0x0000, &[0xAA]).await;
        let stop = cx.now() - QUARTER;
        let mut polls = 0;
        while !poll(controller).await {
            polls += 1;
        }
        (polls, cx.now() - stop)
    });
    let (polls, waited) = finish(&mut sim, &task);
    assert!(polls > 1);
    assert!(waited >= Time::from_ms(5));
    // A poll takes 22 quarters of SCL: its last is the first after the
    // cycle.
    assert!(waited < Time::from_ms(5) + QUARTER * 22 * 2);
}

/// A write while WP is high is acknowledged, writes nothing and leaves the chip
/// ready.
///
/// Section 6.1: with WP high, the chip "will acknowledge the command but no
/// write cycle will occur, no data will be written, and the device will
/// immediately accept a new command".
#[test]
fn a_write_while_write_protected_writes_nothing_and_leaves_the_chip_ready() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, wp, .. } = bench(&mut sim, rails);
    sim.drive(wp, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        let acknowledged = write(controller, 0x0300, &[0x11, 0x22]).await;
        (acknowledged, poll(controller).await)
    });
    assert_eq!(finish(&mut sim, &task), (true, true));
    assert_eq!(eeprom.memory(&mut sim)[0x300], image_byte(0x300));
}

/// WP is sampled at the STOP of a write, and a change less than TSU:WP before
/// it is a finding.
///
/// Section 6.3: "The WP pin is sampled at the Stop bit for every write
/// command". Table 1-2, parameter 11: TSU:WP is 600 ns at VCC of 2.5 V and
/// above.
#[test]
fn write_protect_is_sampled_at_the_stop_and_must_be_set_up_before_it() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, eeprom, pins, wp, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        for byte in [0xA0, 0x03, 0x00, 0x77] {
            controller.send(byte).await;
        }
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        cx.drive(wp, Drive::High);
        cx.delay(Time::from_ns(599)).await;
        controller.sda(true);
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    assert_eq!(eeprom.memory(&mut sim)[0x300], image_byte(0x300));
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.net)).collect();
    assert_eq!(found, [(FindingKind::SetupTime, Some(pins.wp))]);
}

/// The chip drives SDA TAA after the falling edge of SCL.
///
/// Table 1-2, parameter 13: TAA, output valid from clock, is 900 ns at most at
/// VCC of 2.5 V and above. The chip's acknowledge follows the falling edge of
/// SCL by that.
#[test]
fn the_chip_drives_sda_after_the_output_delay() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        for bit in (1..8).rev() {
            controller.clock(0xA0 >> bit & 1 != 0).await;
        }
        // The eighth bit, R/W, is 0. The controller lets go of SDA as SCL
        // falls at its end.
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        controller.wait().await;
        controller.scl(false);
        controller.sda(true);
        cx.now()
    });
    let fell = finish(&mut sim, &task);
    let history = sim.nets().history(pins.sda).to_vec();
    assert!(
        history
            .windows(2)
            .any(|pair| pair == [(fell, Level::High), (fell + Time::from_ns(900), Level::Low)]),
        "{history:?}"
    );
}

/// A clock faster than the chip allows is a finding.
///
/// Table 1-2, parameters 1 to 3: at VCC of 2.5 V and above, SCL runs at 400 kHz
/// at most, and is high for 600 ns and low for 1300 ns at least.
#[test]
fn a_clock_too_fast_for_the_chip_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let controller = Controller { quarter: Time::from_ns(500), ..controller };
    sim.build(bench).spawn(move |_| async move {
        poll(controller).await;
    });
    sim.run_until(us(100)).unwrap();
    let found = findings(&sim);
    for by in ["24XX FCLK, SCL period", "24XX TLOW, SCL low"] {
        assert!(found.contains(&(FindingKind::PulseDuration, by)), "{by} in {found:?}");
    }
    assert!(!found.contains(&(FindingKind::PulseDuration, "24XX THIGH, SCL high")));
}

/// SDA that changes less than TSU:DAT before SCL rises is a finding.
///
/// Table 1-2, parameter 9: TSU:DAT, from SDA to SCL rising, is 100 ns at least
/// at VCC of 2.5 V and above.
#[test]
fn data_that_changes_too_close_to_the_clock_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.wait().await;
        controller.sda(true);
        cx.delay(Time::from_ns(99)).await;
        controller.scl(true);
    });
    sim.run_until(us(100)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, "24XX TSU:DAT, SDA to SCL rising")]);
}

/// A START held for less than THD:STA is a finding.
///
/// Table 1-2, parameter 6: THD:STA, from a START to SCL falling, is 600 ns at
/// least at VCC of 2.5 V and above.
#[test]
fn a_start_held_too_briefly_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.wait().await;
        controller.sda(false);
        cx.delay(Time::from_ns(599)).await;
        controller.scl(false);
    });
    sim.run_until(us(100)).unwrap();
    let by = "24XX THD:STA, START to SCL falling";
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, by)]);
}

/// A START less than TBUF after a STOP is a finding.
///
/// Table 1-2, parameter 14: TBUF, the time the bus must be free before a new
/// transmission, is 1300 ns at least at VCC of 2.5 V and above.
#[test]
fn a_start_too_soon_after_a_stop_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::SetupTime);
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        controller.sda(true);
        cx.delay(Time::from_ns(1299)).await;
        controller.sda(false);
    });
    sim.run_until(us(100)).unwrap();
    assert_eq!(findings(&sim), [(FindingKind::SetupTime, "24XX TBUF, STOP to START")]);
}

/// A current address read before anything has set the address counter is
/// undefined.
///
/// Section 8.1 gives the address counter as that of the last word accessed, and
/// no value before any.
#[test]
fn a_read_before_the_address_counter_is_set_is_undefined() {
    let fault = fault_of(|controller| async move {
        read_current(controller, 1).await;
    });
    assert!(
        matches!(of_u1(fault, Size::Kbit256), ComponentFault::Undefined { what } if what.contains("address counter"))
    );
}

/// A START after the data of a write is undefined.
///
/// Sections 6.1 and 6.2 start a write cycle with a STOP after the data, and
/// section 8.2 ends a write with a START only after the address.
#[test]
fn data_followed_by_a_start_is_undefined() {
    let fault = fault_of(|controller| async move {
        controller.start().await;
        for byte in [0xA0, 0x00, 0x10, 0x99] {
            controller.send(byte).await;
        }
        controller.start().await;
    });
    assert!(
        matches!(of_u1(fault, Size::Kbit256), ComponentFault::Undefined { what } if what.contains("ended by a START"))
    );
}

/// A poll, a control byte for a write followed by a STOP, writes nothing.
///
/// Section 7.0: the controller polls with "a Start condition, followed by the
/// control byte for a write command", and sends "the Start bit and control
/// byte" again until the chip acknowledges, ending each with a STOP as figure
/// 7-1 does.
#[test]
fn a_poll_with_a_stop_after_the_control_byte_writes_nothing() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| poll(controller));
    assert!(finish(&mut sim, &task));
    let memory = eeprom.memory(&mut sim);
    assert!(memory.iter().enumerate().all(|(address, &byte)| byte == image_byte(address)));
}
