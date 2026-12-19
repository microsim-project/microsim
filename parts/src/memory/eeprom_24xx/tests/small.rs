//! Tests of the sizes up to 16 Kbit, with one address byte and block select
//! bits.
//!
//! Each test cites the data sheet of its size: DS20001711P for the
//! 24XX01, DS20001709P for the 24XX02, DS20001708R for the 24XX04,
//! DS20001710Q for the 24XX08 and DS20001703R for the 24XX16.

use microsim_core::sim::net::{Drive, DriverId, Level, Rails, Resistances};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{ComponentFault, ComponentId};

use super::{chip, findings, of_u1};
use crate::memory::eeprom_24xx::{Eeprom, Pins, Size, Timing};
use microsim_logic::i2c;
use microsim_logic::i2c::testing::Controller;

/// The byte at each address of the memory the benches start with, which
/// differs between blocks at the same address byte.
fn image_byte(address: usize) -> u8 {
    (address * 7 + (address >> 8) * 101 + 3) as u8
}

/// One EEPROM of `size` with pull-ups on SCL and SDA, WP low, its A pins
/// left open, and a controller that leaves the bus idle. Returns the
/// controller, the EEPROM and the driver of WP.
fn bench(sim: &mut Sim, size: Size, rails: Rails) -> (ComponentId, Controller, Eeprom, DriverId) {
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
    let eeprom = chip(sim, pins, size, Timing::VCC_2V5_UP_TO_16_KBIT, memory, rails);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
    let wp = sim.build(bench).add_driver(pins.wp, Resistances::PLACEHOLDER);
    sim.drive(wp, Drive::Low);
    (bench, controller, eeprom, wp)
}

/// The control byte with the three bits after the control code set to
/// `bits`, and R/W set for a read.
fn control(bits: u8, read: bool) -> u8 {
    0xA0 | bits << 1 | u8::from(read)
}

/// A write of `data` from `address` with the three bits `bits`, to its
/// STOP. Returns whether the chip acknowledged every byte.
async fn write(controller: Controller, bits: u8, address: u8, data: &[u8]) -> bool {
    controller.start().await;
    let mut acknowledged = true;
    for byte in [control(bits, false), address].iter().chain(data) {
        acknowledged &= controller.send(*byte).await;
    }
    controller.stop().await;
    acknowledged
}

/// A random read of `count` bytes from `address` with the three bits
/// `bits`, as the levels of their bits.
async fn read(controller: Controller, bits: u8, address: u8, count: usize) -> Vec<[Level; 8]> {
    controller.start().await;
    for byte in [control(bits, false), address] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(control(bits, true)).await, "the chip acknowledges the read");
    let mut levels = Vec::new();
    for left in (0..count).rev() {
        levels.push(controller.receive_levels(left > 0).await);
    }
    controller.stop().await;
    levels
}

/// The levels of a byte that the chip sends.
fn levels_of(byte: u8) -> [Level; 8] {
    std::array::from_fn(|bit| if byte << bit & 0x80 != 0 { Level::High } else { Level::Low })
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// What random reads of one byte, each from a block and an address given
/// with the three bits to send, read from a chip of `size`.
fn read_each(size: Size, reads: &'static [(u8, u8)]) -> Vec<u8> {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, size, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut bytes = Vec::new();
        for &(bits, address) in reads {
            let [levels] = read(controller, bits, address, 1).await[..] else { unreachable!() };
            bytes.push(
                levels
                    .iter()
                    .fold(0, |byte, level| byte << 1 | u8::from(level.bit() == Some(true))),
            );
        }
        bytes
    });
    let bytes = finish(&mut sim, &task);
    assert_eq!(findings(&sim), [], "the A pins are not used");
    bytes
}

/// A 24XX01 ignores its A pins, the three bits after the control code and the
/// top address bit.
///
/// DS20001711P sections 2.1 and 5.0: the A pins "are not used by the 24XX01"
/// and may be left floating, the three bits after the control code are "don't
/// cares", and "Because only A6…A0 are used, the upper address bit is a “don’t
/// care”".
#[test]
fn a_24xx01_ignores_its_a_pins_the_three_bits_and_the_top_address_bit() {
    let bytes = read_each(Size::Kbit1, &[(0b000, 0x12), (0b101, 0x12), (0b111, 0x92)]);
    assert_eq!(bytes, [image_byte(0x12); 3]);
}

/// A 24XX02 ignores its A pins and the three bits after the control code.
///
/// DS20001709P sections 2.1 and 5.0: the A pins "are not used by the 24XX02",
/// the three bits after the control code are "don't care" bits, and "The word
/// address byte uses all eight bits".
#[test]
fn a_24xx02_ignores_its_a_pins_and_the_three_bits() {
    let bytes = read_each(Size::Kbit2, &[(0b000, 0xF2), (0b110, 0xF2), (0b011, 0x12)]);
    assert_eq!(bytes, [image_byte(0xF2), image_byte(0xF2), image_byte(0x12)]);
}

/// A 24XX04 takes the lowest of the three bits after the control code as its
/// block.
///
/// DS20001708R sections 2.1 and 5.0: the A pins are not used, the next two bits
/// "are “don’t cares”", and "The last bit, B0", selects one of "two 256-word
/// blocks", in effect "the Most Significant bit of the word address".
#[test]
fn a_24xx04_takes_the_lowest_bit_as_its_block() {
    let bytes = read_each(Size::Kbit4, &[(0b000, 0x12), (0b001, 0x12), (0b111, 0x12)]);
    assert_eq!(bytes, [image_byte(0x012), image_byte(0x112), image_byte(0x112)]);
}

/// A 24XX08 takes the lowest two of the three bits after the control code as
/// its block.
///
/// DS20001710Q sections 2.1 and 5.0: the A pins are not used, the next bit "is
/// a “don’t care”", and "The last two bits, B1 and B0", select one of "four
/// 256-word blocks", in effect "the Most Significant bits of the word address".
#[test]
fn a_24xx08_takes_the_two_lowest_bits_as_its_block() {
    let bytes = read_each(Size::Kbit8, &[(0b010, 0x34), (0b011, 0x34), (0b111, 0x34)]);
    assert_eq!(bytes, [image_byte(0x234), image_byte(0x334), image_byte(0x334)]);
}

/// A 24XX16 takes all three bits after the control code as its block.
///
/// DS20001703R sections 2.1 and 5.0: the A pins are not used, and the three
/// bits are "the block-select bits (B2, B1, B0)", which select one of "eight
/// 256-word blocks" and are "the three Most Significant bits of the word
/// address".
#[test]
fn a_24xx16_takes_all_three_bits_as_its_block() {
    let bytes = read_each(Size::Kbit16, &[(0b000, 0x56), (0b101, 0x56), (0b111, 0xFF)]);
    assert_eq!(bytes, [image_byte(0x056), image_byte(0x556), image_byte(0x7FF)]);
}

/// A sequential read of a 24XX16 goes on from one block into the next.
///
/// DS20001703R section 8.3: the Address Pointer "allows the entire memory
/// contents to be serially read during one operation".
#[test]
fn a_24xx16_reads_on_from_one_block_into_the_next() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, Size::Kbit16, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, 0b010, 0xFF, 2));
    assert_eq!(
        finish(&mut sim, &task),
        [levels_of(image_byte(0x2FF)), levels_of(image_byte(0x300))]
    );
}

/// A write of four bytes from the second last address of the page at
/// `start`, given as the three bits and the address byte, and what the
/// memory holds after it.
fn write_across_a_page(size: Size, bits: u8, start: u8, page: u8) -> Vec<u8> {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, eeprom, _) = bench(&mut sim, size, rails);
    sim.build(bench).spawn(move |_| async move {
        assert!(write(controller, bits, start + page - 2, &[1, 2, 3, 4]).await);
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    eeprom.memory(&mut sim)
}

/// Check that the memory holds 1 and 2 at the end of the page at `start`,
/// 3 and 4 at its beginning, and the image elsewhere.
fn check_wrapped(memory: &[u8], start: usize, page: usize) {
    assert_eq!(memory[start + page - 2..start + page], [1, 2]);
    assert_eq!(memory[start..start + 2], [3, 4]);
    assert_eq!(memory[start + 2], image_byte(start + 2));
    assert_eq!(memory[start + page], image_byte(start + page));
}

/// A page write to a 24XX01 wraps within its page of 8 bytes.
///
/// DS20001711P section 6.2: "the three lower-order Address Pointer bits, which
/// form the byte counter, are internally incremented", and a page write across
/// a page boundary wraps "to the beginning of the current page".
#[test]
fn a_24xx01_page_write_wraps_within_8_bytes() {
    check_wrapped(&write_across_a_page(Size::Kbit1, 0, 0x40, 8), 0x40, 8);
}

/// A page write to a 24XX02 wraps within its page of 8 bytes.
///
/// DS20001709P section 6.2: "the three lower-order Address Pointer bits" are
/// incremented, and a page write across a page boundary wraps "to the beginning
/// of the current page".
#[test]
fn a_24xx02_page_write_wraps_within_8_bytes() {
    check_wrapped(&write_across_a_page(Size::Kbit2, 0, 0xC0, 8), 0xC0, 8);
}

/// A page write to a 24XX04 wraps within its page of 16 bytes.
///
/// DS20001708R section 6.2: "the four lower-order Address Pointer bits" are
/// incremented, and a page write across a page boundary wraps "to the beginning
/// of the current page".
#[test]
fn a_24xx04_page_write_wraps_within_16_bytes() {
    check_wrapped(&write_across_a_page(Size::Kbit4, 0b001, 0x40, 16), 0x140, 16);
}

/// A page write to a 24XX08 wraps within its page of 16 bytes.
///
/// DS20001710Q section 6.2: "the four lower-order Address Pointer bits" are
/// incremented, and a page write across a page boundary wraps "to the beginning
/// of the current page".
#[test]
fn a_24xx08_page_write_wraps_within_16_bytes() {
    check_wrapped(&write_across_a_page(Size::Kbit8, 0b011, 0x40, 16), 0x340, 16);
}

/// A page write to a 24XX16 wraps within its page of 16 bytes.
///
/// DS20001703R section 6.2: "the four lower-order Address Pointer bits" are
/// incremented, and a page write across a page boundary wraps "to the beginning
/// of the current page".
#[test]
fn a_24xx16_page_write_wraps_within_16_bytes() {
    check_wrapped(&write_across_a_page(Size::Kbit16, 0b110, 0x40, 16), 0x640, 16);
}

/// Nobody knows what follows the last address up to 16 Kbit.
///
/// Section 8.3 of DS20001711P, DS20001709P, DS20001708R, DS20001710Q and
/// DS20001703R has the Address Pointer allow "the entire memory contents to
/// be serially read", and does not say what comes after the last address.
#[test]
fn nobody_knows_what_a_read_sends_after_the_last_address() {
    for (size, bits, last) in [
        (Size::Kbit1, 0, 0x7F),
        (Size::Kbit2, 0, 0xFF),
        (Size::Kbit4, 0b001, 0xFF),
        (Size::Kbit8, 0b011, 0xFF),
        (Size::Kbit16, 0b111, 0xFF),
    ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (bench, controller, ..) = bench(&mut sim, size, rails);
        let task = sim.build(bench).spawn(move |_| read(controller, bits, last, 3));
        let end = size.bytes() - 1;
        let unknown = [Level::Unknown; 8];
        assert_eq!(
            finish(&mut sim, &task),
            [levels_of(image_byte(end)), unknown, unknown],
            "{size:?}"
        );
    }
}

/// The data sheets show block select bits in the control byte of a current
/// address read, and give it the address counter, without saying which
/// wins when they differ.
///
/// DS20001703R sections 5.0 and 8.1, and figure 8-1.
#[test]
fn a_read_with_block_bits_other_than_the_counters_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, ..) = bench(&mut sim, Size::Kbit16, rails);
    sim.build(bench).spawn(move |_| async move {
        assert!(write(controller, 0b010, 0x10, &[]).await);
        controller.start().await;
        controller.send(control(0b011, true)).await;
        controller.receive_levels(false).await;
    });
    let fault = sim.run_until(Time::from_ms(50)).expect_err("the run stops with a fault");
    assert!(
        matches!(of_u1(fault, Size::Kbit16), ComponentFault::Undefined { what } if what.contains("block select bits"))
    );
}

/// Up to 16 Kbit the bus timing is that of the larger sizes, but TSU:WP is not
/// checked.
///
/// Table 1-2 of DS20001711P, DS20001709P, DS20001708R, DS20001710Q and
/// DS20001703R gives the same bus timing at 2.5 V and above as the larger
/// sizes, and TSU:WP for the 24FC parts only.
#[test]
fn up_to_16_kbit_the_timing_is_the_same_but_wp_is_not_checked() {
    let timing = Timing::VCC_2V5_UP_TO_16_KBIT;
    assert_eq!(timing.bus, Timing::VCC_2V5.bus);
    assert_eq!(timing.write_cycle, Time::from_ms(5));
    assert_eq!(timing.wp_setup, None);

    // WP falls just before the STOP, which the larger sizes find.
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (bench, controller, eeprom, wp) = bench(&mut sim, Size::Kbit2, rails);
    sim.drive(wp, Drive::High);
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        for byte in [control(0, false), 0x20, 0x55] {
            controller.send(byte).await;
        }
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        controller.wait().await;
        cx.drive(wp, Drive::Low);
        cx.delay(Time::from_ns(1)).await;
        controller.sda(true);
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    assert_eq!(findings(&sim), []);
    assert_eq!(eeprom.memory(&mut sim)[0x20], 0x55);
}
