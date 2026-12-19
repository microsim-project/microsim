//! Tests of the 24XX1025, which cite Microchip's 24AA1025/24LC1025/24FC1025
//! data sheet, DS20001941M.

use microsim_core::sim::net::{Drive, DriverId, Rails, Resistances};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{ComponentFault, ComponentId};

use super::{chip, findings, of_u1};
use crate::memory::eeprom_24xx::{Eeprom, Pins, Size, Timing};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;

/// The byte at each address of the memory the benches start with, which
/// differs between the halves at the same address bytes.
fn image_byte(address: usize) -> u8 {
    ((address * 7) ^ (address >> 8) ^ ((address >> 16) * 0x55)) as u8
}

/// The drivers of a bench's A pins.
struct AddressPins {
    a0: DriverId,
    a2: DriverId,
}

/// One 24LC1025 with pull-ups on SCL and SDA, A2 high, A1, A0 and WP low,
/// and a controller that leaves the bus idle.
fn bench(sim: &mut Sim, rails: Rails) -> (ComponentId, Controller, Eeprom, AddressPins) {
    let mut net = |name: &str| sim.add_net(name);
    let pins = Pins {
        a0: net("A0"),
        a1: net("A1"),
        a2: net("A2"),
        scl: net("SCL"),
        sda: net("SDA"),
        wp: net("WP"),
    };
    let memory = (0..Size::Kbit1024.bytes()).map(image_byte).collect();
    let eeprom = chip(sim, pins, Size::Kbit1024, Timing::VCC_2V5, memory, rails);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    let mut drive = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Resistances::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let a0 = drive(pins.a0, Drive::Low);
    drive(pins.a1, Drive::Low);
    let a2 = drive(pins.a2, Drive::High);
    drive(pins.wp, Drive::Low);
    (bench, controller, eeprom, AddressPins { a0, a2 })
}

/// The control byte with block select bit B0, chip select bits A1 and A0
/// from `chip`, and R/W set for a read.
fn control(b0: u8, chip: u8, read: bool) -> u8 {
    0xA0 | b0 << 3 | chip << 1 | u8::from(read)
}

/// A write of `data` from `address` in the half `b0` of chip 0, to its
/// STOP. Returns whether the chip acknowledged every byte.
async fn write(controller: Controller, b0: u8, address: u16, data: &[u8]) -> bool {
    controller.start().await;
    let [high, low] = address.to_be_bytes();
    let mut acknowledged = true;
    for byte in [control(b0, 0, false), high, low].iter().chain(data) {
        acknowledged &= controller.send(*byte).await;
    }
    controller.stop().await;
    acknowledged
}

/// A random read of `count` bytes from `address` in the half `b0` of chip
/// `chip`, or `None` if the chip does not acknowledge its control byte.
async fn read(
    controller: Controller,
    b0: u8,
    chip: u8,
    address: u16,
    count: usize,
) -> Option<Vec<u8>> {
    controller.start().await;
    if !controller.send(control(b0, chip, false)).await {
        controller.stop().await;
        return None;
    }
    let [high, low] = address.to_be_bytes();
    for byte in [high, low] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(control(b0, chip, true)).await, "the chip acknowledges the read");
    Some(controller.receive_all(count).await)
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// Block select bit B0 of the control byte is address bit 16.
///
/// Section 5.0: "The next bit of the control byte is the block select bit (B0).
/// This bit acts as the A16 address bit".
#[test]
fn block_select_bit_b0_is_address_bit_16() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let low = read(controller, 0, 0, 0x1234, 1).await;
        let high = read(controller, 1, 0, 0x1234, 1).await;
        (low, high)
    });
    let (low, high) = finish(&mut sim, &task);
    assert_ne!(image_byte(0x1234), image_byte(0x11234));
    assert_eq!((low, high), (Some(vec![image_byte(0x1234)]), Some(vec![image_byte(0x11234)])));
}

/// The chip acknowledges only the control bytes whose Chip Select bits match A1
/// and A0.
///
/// Section 5.0: the "next two bits of the control byte are the Chip Select bits
/// (A1, A0)", which "must correspond to the logic levels on the corresponding
/// A1 and A0 pins for the device to respond".
#[test]
fn the_chip_answers_only_to_the_levels_of_a1_and_a0() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, _, pins) = bench(&mut sim, rails);
    sim.drive(pins.a0, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut answered = Vec::new();
        for chip in 0..4 {
            answered.push(read(controller, 0, chip, 0x0010, 1).await.is_some());
        }
        answered
    });
    assert_eq!(finish(&mut sim, &task), [false, true, false, false]);
    assert_eq!(findings(&sim), []);
}

/// A2 not tied high is undefined.
///
/// Section 2.2: A2 "must be tied to VCC in order for this device to operate. If
/// left floating or tied to VSS, device operation will be undefined."
#[test]
fn a2_not_tied_high_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, _, pins) = bench(&mut sim, rails);
    sim.drive(pins.a2, Drive::Low);
    sim.build(bench).spawn(move |_| async move {
        read(controller, 0, 0, 0x0010, 1).await;
    });
    let fault = sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault");
    assert!(
        matches!(of_u1(fault, Size::Kbit1024), ComponentFault::Undefined { what } if what.contains("A2"))
    );
}

/// A sequential read rolls over from the end of its half of the memory to the
/// start of that half.
///
/// Section 8.3: "The internal Address Pointer will automatically roll over from
/// address 0FFFFh to address 00000h", and "from address 1FFFFh to address
/// 10000h".
#[test]
fn a_sequential_read_rolls_over_within_its_half() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let low = read(controller, 0, 0, 0xFFFF, 2).await;
        let high = read(controller, 1, 0, 0xFFFF, 2).await;
        (low, high)
    });
    let (low, high) = finish(&mut sim, &task);
    assert_eq!(low, Some(vec![image_byte(0x0FFFF), image_byte(0x00000)]));
    assert_eq!(high, Some(vec![image_byte(0x1FFFF), image_byte(0x10000)]));
}

/// A page write wraps within its page of 128 bytes.
///
/// Section 6.2: "the seven lower Address Pointer bits, which form the byte
/// counter, are internally incremented", and a page write across a page
/// boundary wraps "to the beginning of the current page".
#[test]
fn a_page_write_wraps_within_128_bytes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, eeprom, _) = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        assert!(write(controller, 1, 0x02FE, &[1, 2, 3, 4]).await);
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    assert_eq!(memory[0x102FE..0x10300], [1, 2]);
    assert_eq!(memory[0x10280..0x10282], [3, 4]);
    assert_eq!(memory[0x10300], image_byte(0x10300));
    assert_eq!(memory[0x002FE], image_byte(0x002FE));
}

/// A poll with the control byte of the write is acknowledged only after the
/// write cycle.
///
/// Section 7.0: "If the device is still busy with the write cycle, then no ACK
/// will be returned". Table 1-2, parameter 16: TWC is 5 ms at most, which the
/// model takes.
#[test]
fn a_poll_with_the_control_byte_of_the_write_is_acknowledged_after_the_write_cycle() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        assert!(write(controller, 1, 0x0000, &[0xAA]).await);
        let written = cx.now();
        let mut polls = 0;
        loop {
            controller.start().await;
            let acknowledged = controller.send(control(1, 0, false)).await;
            controller.stop().await;
            if acknowledged {
                return (polls, cx.now() - written);
            }
            polls += 1;
        }
    });
    let (polls, after) = finish(&mut sim, &task);
    assert!(polls > 0);
    assert!(after >= Time::from_ms(5) && after < Time::from_ms(6), "{after:?}");
}

/// A poll with a control byte other than the write's during the write cycle is
/// undefined.
///
/// Section 6.1: the chip does not acknowledge "as long as the control byte
/// being polled matches the control byte that was used to initiate the write".
/// Section 7.0: "Care must be taken when polling". Neither says what the chip
/// does with another control byte.
#[test]
fn a_poll_with_another_control_byte_during_the_write_cycle_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        assert!(write(controller, 1, 0x0000, &[0xAA]).await);
        controller.start().await;
        controller.send(control(0, 0, false)).await;
        controller.stop().await;
    });
    let fault = sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault");
    assert!(
        matches!(of_u1(fault, Size::Kbit1024), ComponentFault::Undefined { what } if what.contains("write cycle"))
    );
}

/// A current address read whose B0 differs from the address counter's is
/// undefined.
///
/// Figure 8-1 shows B0 in the control byte of a current address read, and
/// section 8.1 gives the read the address counter, without saying which wins
/// when they differ.
#[test]
fn a_read_with_a_block_bit_other_than_the_counters_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        assert!(write(controller, 1, 0x0040, &[]).await);
        controller.start().await;
        controller.send(control(0, 0, true)).await;
        controller.receive_all(1).await;
    });
    let fault = sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault");
    assert!(
        matches!(of_u1(fault, Size::Kbit1024), ComponentFault::Undefined { what } if what.contains("block select bits"))
    );
}
