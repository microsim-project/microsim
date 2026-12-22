//! Tests cite Microchip's MCP23017/MCP23S17 data sheet, DS20001952D.
//!
//! What the two parts share beyond the bus is tested on the MCP23017. These
//! tests cover the SPI interface and what sets the MCP23S17 apart.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{LABELS, MCP23S17, Pins, Timing, add, pinout};
use crate::testing::{check_pinout, package_nets, pin_number};
use microsim_proto::spi;
use microsim_proto::spi::testing::{Controller, HALF};

use crate::description::testing;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// Register addresses with IOCON.BANK = 0 (table 3-5).
const IODIRA: u8 = 0x00;
const IPOLA: u8 = 0x02;
const GPINTENA: u8 = 0x04;
const DEFVALA: u8 = 0x06;
const IOCON: u8 = 0x0A;
const IOCON_BANK_1: u8 = 0x05;
const GPPUA: u8 = 0x0C;
const GPIOA: u8 = 0x12;
const GPIOB: u8 = 0x13;
const OLATA: u8 = 0x14;
const OLATB: u8 = 0x15;
const OLATA_BANK_1: u8 = 0x0A;

/// The opcodes for the chip with A2 to A0 at 0 (figure 3-7).
const WRITE: u8 = 0x40;
const READ: u8 = 0x41;

struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    pins: Pins,
    /// The bench's drivers on GPA0 to GPA7 and GPB0 to GPB7, not driving.
    gp: [DriverId; 16],
    reset: DriverId,
    a0: DriverId,
}

/// One MCP23S17 at VDD = 2.7 V or more, with A2 to A0 low, RESET high and
/// nothing on its GP pins, and a controller in SPI mode 0,0 at 5 MHz.
fn bench(sim: &mut Sim, rails: Rails) -> Bench {
    bench_with(sim, Timing::VDD_2V7, rails)
}

fn bench_with(sim: &mut Sim, timing: Timing, rails: Rails) -> Bench {
    let mut net = |name: String| sim.add_net(&name);
    let gpa: [NetId; 8] = std::array::from_fn(|bit| net(format!("GPA{bit}")));
    let gpb: [NetId; 8] = std::array::from_fn(|bit| net(format!("GPB{bit}")));
    let pins = Pins {
        cs: net("CS".into()),
        sck: net("SCK".into()),
        si: net("SI".into()),
        so: net("SO".into()),
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        reset: net("RESET".into()),
        int_a: net("INTA".into()),
        int_b: net("INTB".into()),
        gpa,
        gpb,
    };
    let u1 = sim.add_component("U1", Some("MCP23S17"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bus = spi::Pins { cs: pins.cs, clk: pins.sck, di: pins.si, r#do: pins.so };
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), bus);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let a0 = driver(pins.a0, Drive::Low);
    driver(pins.a1, Drive::Low);
    driver(pins.a2, Drive::Low);
    let reset = driver(pins.reset, Drive::High);
    let gp = std::array::from_fn(|index| {
        let net = if index < 8 { gpa[index] } else { gpb[index - 8] };
        sim.build(bench).add_driver(net, Electrical::PLACEHOLDER)
    });
    Bench { bench, controller, pins, gp, reset, a0 }
}

/// Write `data` from register `register` (section 3.2.3.1).
async fn write(controller: Controller, register: u8, data: &[u8]) {
    write_as(controller, WRITE, register, data).await;
}

/// Write `data` from register `register` with the opcode `opcode`.
async fn write_as(controller: Controller, opcode: u8, register: u8, data: &[u8]) {
    let bytes: Vec<u8> = [opcode, register].iter().chain(data).copied().collect();
    controller.ask(&bytes, 0).await;
}

/// Read `count` bytes from register `register` (section 3.2.3.2).
async fn read(controller: Controller, register: u8, count: usize) -> Vec<Option<u8>> {
    controller.ask(&[READ, register], count).await
}

/// Run the simulation until the bench is done and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The changes of a net after time zero.
fn changes(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).iter().copied().filter(|&(time, _)| time > Time::ZERO).collect()
}

/// What stops a run, if it is a finding: its kind and what noticed it.
fn finding(sim: &mut Sim) -> Option<(FindingKind, &'static str)> {
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) => {
            Some((kind, by))
        }
        Ok(Stop::Deadline) => None,
        other => panic!("unexpected {other:?}"),
    }
}

/// When SCK rises for bit `bit` of the first transfer, counted from 0,
/// with the controller at its usual pace: CS falls at HALF, and each bit
/// has SCK low for HALF, then high for HALF.
fn rise(bit: u64) -> Time {
    HALF * (2 * bit + 2)
}

/// When SCK falls after bit `bit` of the first transfer.
fn fall(bit: u64) -> Time {
    rise(bit) + HALF
}

/// IODIR resets to all ones and the other registers to all zeros.
///
/// Tables 3-4 and 3-5 give these POR/RST values.
#[test]
fn the_registers_reset_to_their_power_on_values() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, IODIRA, 18));
    let mut expected = vec![Some(0); 18];
    expected[..2].copy_from_slice(&[Some(0xFF), Some(0xFF)]);
    assert_eq!(finish(&mut sim, &task), expected);
}

/// A write takes the opcode, the register's address and data, and a read sends
/// data from the address.
///
/// Sections 3.2.3.1 and 3.2.3.2, and figure 3-7.
#[test]
fn a_write_and_a_read_take_the_opcode_and_then_the_register_address() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, OLATB, &[0xA5]).await;
        read(controller, OLATB, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0xA5)]);
}

/// With IOCON.HAEN clear, the chip answers to A2 to A0 at 0, whatever its
/// address pins.
///
/// Register 3-5: "If disabled (HAEN = 0), the device's hardware address is A2 =
/// A1 = A0 = 0." HAEN is 0 at power-on.
#[test]
fn with_haen_clear_the_chip_answers_to_address_0_whatever_its_pins() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        write_as(controller, 0x40, OLATA, &[0x11]).await;
        write_as(controller, 0x42, OLATA, &[0x22]).await;
        let mut answers = controller.ask(&[0x41, OLATA], 1).await;
        answers.extend(controller.ask(&[0x43, OLATA], 1).await);
        answers
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x11), None]);
}

/// With IOCON.HAEN set, the chip answers only to the levels of its address
/// pins.
///
/// Section 3.3.2 and register 3-5: "If enabled (HAEN = 1), the device's
/// hardware address matches the address pins."
#[test]
fn with_haen_set_the_chip_answers_only_to_its_address_pins() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, IOCON, &[0x08]).await;
        write_as(controller, 0x40, OLATA, &[0x33]).await;
        write_as(controller, 0x42, OLATA, &[0x44]).await;
        let mut answers = controller.ask(&[0x41, OLATA], 1).await;
        answers.extend(controller.ask(&[0x43, OLATA], 1).await);
        answers
    });
    assert_eq!(finish(&mut sim, &task), [None, Some(0x44)]);
}

/// An address pin that floats is a finding, even with IOCON.HAEN clear.
///
/// Section 3.3.2: "The address pins should be externally biased even if
/// disabled (IOCON.HAEN = 0)." Table 2-1: they "must be externally biased".
#[test]
fn a_floating_address_pin_is_a_finding_even_with_haen_clear() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::HighZ);
    sim.build(bench).spawn(move |_| write(controller, OLATA, &[0x00]));
    assert_eq!(finding(&mut sim), Some((FindingKind::FloatingInput, "MCP23S17 A0")));
}

/// A chip that the opcode does not address leaves the rest of the transfer
/// alone, though it holds a register address and data.
///
/// Section 3.3: "To address a device, the corresponding address bits in the
/// control byte must match the pin state."
#[test]
fn a_chip_not_addressed_ignores_the_rest_of_the_transfer() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        // `0101 000`: not this part's fixed bits.
        write_as(controller, 0x50, OLATA, &[0x41, OLATA, 0xFF]).await;
        read(controller, OLATA, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x00)]);
}

/// A chip that the opcode does not address still holds SCK to THI and TLO for
/// the rest of the transfer.
///
/// Table 1-4 sets no condition on the opcode for parameters 8 and 9.
#[test]
fn a_chip_not_addressed_still_checks_the_clock() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        controller.select().await;
        controller.send(&[0x50]).await;
        cx.delay(HALF).await;
        cx.drive(controller.clk, Drive::High);
        cx.delay(ns(44)).await;
        cx.drive(controller.clk, Drive::Low);
        controller.deselect().await;
    });
    assert_eq!(finding(&mut sim), Some((FindingKind::PulseDuration, "MCP23S17 THI, SCK high")));
}

/// SO is at high impedance but while a read sends, valid at most 45 ns after
/// SCK falls, and released at most 100 ns after CS rises.
///
/// Figure 1-5: SO is high-impedance while SI is clocked in. Table 1-4,
/// parameter 12: TV, output valid from clock low, is 45 ns at most at 2.7 V to
/// 5.5 V. Parameter 14: TDIS, output disable time, is 100 ns at most.
#[test]
fn so_is_driven_only_while_a_read_sends() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, IODIRA, 1));
    assert_eq!(finish(&mut sim, &task), [Some(0xFF)]);
    // The first bit goes out at the falling edge after the address, the
    // sixteenth bit. CS rises HALF after the last falling edge.
    let deselected = fall(23) + HALF;
    assert_eq!(
        changes(&sim, pins.so),
        [(fall(15) + ns(45), Level::High), (deselected + ns(100), Level::Floating)]
    );
}

/// At VDD from 1.8 V, SO is valid at most 90 ns after SCK falls.
///
/// Table 1-4, parameter 12: TV is 90 ns at most at 1.8 V to 5.5 V.
#[test]
fn so_is_valid_later_at_1v8() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench_with(&mut sim, Timing::VDD_1V8, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, IODIRA, 1));
    assert_eq!(finish(&mut sim, &task), [Some(0xFF)]);
    assert_eq!(changes(&sim, pins.so)[0], (fall(15) + ns(90), Level::High));
}

/// Sequential operation moves on to the next register after each byte, and
/// rolls over to 00h after the last.
///
/// Section 3.2.3.3: "the host clocks the next byte pointed to by the Address
/// Pointer", and "Address Pointer will roll over to address zero after reaching
/// the last register address."
#[test]
fn sequential_operation_moves_on_after_each_byte_and_rolls_over() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, DEFVALA, &[0x01, 0x02, 0x03]).await;
        let mut read_back = read(controller, DEFVALA, 3).await;
        write(controller, OLATB, &[0x55, 0xFF]).await;
        read_back.extend(read(controller, OLATB, 2).await);
        read_back
    });
    assert_eq!(
        finish(&mut sim, &task),
        [Some(0x01), Some(0x02), Some(0x03), Some(0x55), Some(0xFF)]
    );
}

/// In byte mode with IOCON.BANK clear, the address toggles between the
/// registers of a pair.
///
/// Section 3.2.1 and table 3-3: with SEQOP set and BANK clear, the address
/// pointer "toggles between associated A/B register pairs".
#[test]
fn byte_mode_toggles_between_a_pair() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, IOCON, &[0x20]).await;
        write(controller, IPOLA, &[0x01, 0x02, 0x03]).await;
        read(controller, IPOLA, 3).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x03), Some(0x02), Some(0x03)]);
}

/// A byte that CS cuts short is not written.
///
/// Section 3.2.3.3: "The sequence ends by the raising of CS." A byte is written
/// with its last bit (figure 1-7).
#[test]
fn a_byte_cut_short_by_cs_is_not_written() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.select().await;
        controller.send(&[WRITE, OLATA, 0x5A]).await;
        for _ in 0..7 {
            controller.clock(true).await;
        }
        controller.deselect().await;
        read(controller, OLATA, 2).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x5A), Some(0x00)]);
}

/// An output takes the level of its latch at most 500 ns after the rising edge
/// of SCK of the last bit.
///
/// Section 3.4 and table 1-5, parameter 50: TGPOV, serial data to output valid,
/// is 500 ns at most, from the last bit of the byte (figure 1-7).
#[test]
fn an_output_follows_its_latch_after_the_output_delay() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| write(controller, IODIRA, &[0xFE]));
    sim.run_until(Time::from_ms(1)).unwrap();
    assert_eq!(changes(&sim, pins.gpa[0]), [(rise(23) + ns(500), Level::Low)]);
}

/// GPA7 and GPB7 are inputs as well as outputs: GPIO reads them, and they can
/// interrupt.
///
/// Table 2-1: they are output only on the MCP23017, and bidirectional on the
/// MCP23S17.
#[test]
fn pin_7_is_an_input_too() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, gp, .. } = bench(&mut sim, rails);
    for driver in &gp[..8] {
        sim.drive(*driver, Drive::Low);
    }
    sim.drive(gp[7], Drive::High);
    let task = sim.build(bench).spawn(move |cx| async move {
        let gpio = read(controller, GPIOA, 1).await;
        write(controller, GPINTENA, &[0x80]).await;
        cx.drive(gp[7], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        (gpio, cx.level(pins.int_a))
    });
    assert_eq!(finish(&mut sim, &task), (vec![Some(0x80)], Level::Low));
}

/// Port A driven low by the bench, with interrupt-on-change on GPA0 and
/// GPA0 then driven high, so that INTA is active.
async fn interrupt_on_gpa0(controller: Controller, gp: [DriverId; 16]) {
    write(controller, GPINTENA, &[0x01]).await;
    controller.cx.drive(gp[0], Drive::High);
    controller.cx.delay(Time::from_us(10)).await;
}

fn port_a_low(sim: &mut Sim, gp: &[DriverId; 16]) {
    for driver in &gp[..8] {
        sim.drive(*driver, Drive::Low);
    }
}

/// Reading GPIO clears the interrupt at most 600 ns after the rising edge of
/// SCK that takes its last bit.
///
/// Section 3.6.4: "The interrupt condition is cleared after the LSb of the data
/// is clocked out during a read command of GPIO or INTCAP." Table 1-5,
/// parameter 51: TINTD, interrupt pin disable time, is 600 ns at most.
#[test]
fn reading_gpio_clears_the_interrupt_once_its_last_bit_is_taken() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, gp, .. } = bench(&mut sim, rails);
    port_a_low(&mut sim, &gp);
    let task = sim.build(bench).spawn(move |cx| async move {
        interrupt_on_gpa0(controller, gp).await;
        let active = cx.level(pins.int_a);
        controller.select().await;
        controller.send(&[READ, GPIOA]).await;
        let gpio = controller.receive().await;
        // SCK rose HALF before the end of the last clock.
        let lsb_taken = cx.now() - HALF;
        controller.deselect().await;
        (active, gpio, lsb_taken)
    });
    let (active, gpio, lsb_taken) = finish(&mut sim, &task);
    assert_eq!((active, gpio), (Level::Low, Some(0x01)));
    assert_eq!(changes(&sim, pins.int_a).last(), Some(&(lsb_taken + ns(600), Level::High)));
}

/// A read of GPIO that CS cuts short before its last bit leaves the interrupt
/// active.
///
/// Section 3.6.4: the condition is cleared "after the LSb of the data is
/// clocked out".
#[test]
fn a_read_cut_short_before_its_last_bit_leaves_the_interrupt() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, gp, .. } = bench(&mut sim, rails);
    port_a_low(&mut sim, &gp);
    let task = sim.build(bench).spawn(move |cx| async move {
        interrupt_on_gpa0(controller, gp).await;
        controller.select().await;
        controller.send(&[READ, GPIOA]).await;
        for _ in 0..7 {
            controller.clock(false).await;
        }
        controller.deselect().await;
        cx.delay(Time::from_us(10)).await;
        cx.level(pins.int_a)
    });
    assert_eq!(finish(&mut sim, &task), Level::Low);
}

/// What the chip loads after the last byte the controller takes, as SCK falls
/// before CS rises, reports nothing: neither floating inputs it would read nor
/// an address with no register.
///
/// Figure 1-6: in SPI mode 0,0, SCK falls after the last bit before CS rises.
/// Section 3.2.3.3: the next byte is "pointed to by the Address Pointer", here
/// GPIOB after GPIOA, and 0Bh, with no register when IOCON.BANK is set (section
/// 3.5.6), after 0Ah.
#[test]
fn a_byte_loaded_but_not_taken_reports_nothing() {
    // Port B floats: reading it is a finding, loading it is not.
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench: id, controller, gp, .. } = bench(&mut sim, rails);
    port_a_low(&mut sim, &gp);
    let task = sim.build(id).spawn(move |_| read(controller, GPIOA, 1));
    assert_eq!(finish(&mut sim, &task), [Some(0x00)]);
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench: id, controller, .. } = bench(&mut sim, rails);
    sim.build(id).spawn(move |_| read(controller, GPIOB, 1));
    assert_eq!(finding(&mut sim), Some((FindingKind::FloatingInput, "MCP23S17 GPB0")));
    // With BANK set, OLATA is at 0Ah and nothing at 0Bh.
    let read_bank_1 = |count| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench: id, controller, pins, .. } = bench(&mut sim, rails);
        sim.build(id).spawn(move |_| async move {
            write(controller, IOCON, &[0x80]).await;
            read(controller, OLATA_BANK_1, count).await;
            read(controller, IOCON_BANK_1, 1).await;
        });
        let stop = sim.run_until(Time::from_ms(1));
        (stop, sim.nets().level(pins.so))
    };
    assert_eq!(read_bank_1(1).0, Ok(Stop::Deadline));
    let (stop, so) = read_bank_1(2);
    let fault = stop.expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("register address"))
    );
    // The byte that the chip has no register for is sent as unknown.
    assert_eq!(so, Level::Unknown);
}

/// In SPI mode 1,1, a transfer before CS has been toggled once after power-up
/// is undefined.
///
/// Note 1 of figure 1-5: "When using SPI Mode 1,1 the CS pin needs to be
/// toggled once before the first communication after power-up." What the chip
/// does otherwise, it does not say.
#[test]
fn in_mode_1_1_cs_must_be_toggled_once_after_power_up() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let setup = bench(&mut sim, rails);
    let controller = setup.controller.in_mode_3(&mut sim);
    sim.build(setup.bench).spawn(move |_| write(controller, OLATA, &[0x01]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("mode 1,1"))
    );

    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let setup = bench(&mut sim, rails);
    let controller = setup.controller.in_mode_3(&mut sim);
    let task = sim.build(setup.bench).spawn(move |_| async move {
        controller.select().await;
        controller.deselect().await;
        write(controller, OLATA, &[0x01]).await;
        read(controller, OLATA, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x01)]);
}

/// In SPI mode 0,0, the first transfer after power-up needs no toggle.
///
/// Note 1 of figure 1-5 is about mode 1,1 only.
#[test]
fn in_mode_0_0_the_first_transfer_works() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, GPPUA, &[0x0F]).await;
        read(controller, GPPUA, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [Some(0x0F)]);
}

/// SCK high or low for less than THI and TLO is a finding.
///
/// Table 1-4, parameters 8 and 9: THI and TLO are 45 ns at least at 2.7 V to
/// 5.5 V, and 90 ns at 1.8 V to 5.5 V.
#[test]
fn sck_high_or_low_shorter_than_thi_and_tlo_is_a_finding() {
    let clocked = |timing: Timing, half: Time| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench_with(&mut sim, timing, rails);
        let controller = Controller { half, ..controller };
        sim.build(bench).spawn(move |_| write(controller, OLATA, &[0x00]));
        finding(&mut sim)
    };
    let high = Some((FindingKind::PulseDuration, "MCP23S17 THI, SCK high"));
    assert_eq!(clocked(Timing::VDD_2V7, ns(45)), None);
    assert_eq!(clocked(Timing::VDD_2V7, ns(44)), high);
    assert_eq!(clocked(Timing::VDD_1V8, ns(90)), None);
    assert_eq!(clocked(Timing::VDD_1V8, ns(89)), high);

    // SCK low for less, high long enough.
    let low_for = |timing: Timing, low: Time| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench_with(&mut sim, timing, rails);
        sim.build(bench).spawn(move |cx| async move {
            controller.select().await;
            for _ in 0..2 {
                cx.drive(controller.clk, Drive::High);
                cx.delay(HALF).await;
                cx.drive(controller.clk, Drive::Low);
                cx.delay(low).await;
            }
            controller.deselect().await;
        });
        finding(&mut sim)
    };
    let low = Some((FindingKind::PulseDuration, "MCP23S17 TLO, SCK low"));
    assert_eq!(low_for(Timing::VDD_2V7, ns(45)), None);
    assert_eq!(low_for(Timing::VDD_2V7, ns(44)), low);
    assert_eq!(low_for(Timing::VDD_1V8, ns(90)), None);
    assert_eq!(low_for(Timing::VDD_1V8, ns(89)), low);
}

/// SI changing less than TSU before SCK rises is a finding.
///
/// Table 1-4, parameter 4: TSU, data setup time, is 10 ns at least at 2.7 V to
/// 5.5 V, and 20 ns at 1.8 V to 5.5 V.
#[test]
fn si_changing_less_than_tsu_before_sck_rises_is_a_finding() {
    let set_up = |timing: Timing, setup: Time| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench_with(&mut sim, timing, rails);
        sim.build(bench).spawn(move |cx| async move {
            controller.select().await;
            cx.delay(HALF).await;
            cx.drive(controller.di, Drive::High);
            cx.delay(setup).await;
            cx.drive(controller.clk, Drive::High);
            cx.delay(HALF).await;
            controller.deselect().await;
        });
        finding(&mut sim)
    };
    let found = Some((FindingKind::SetupTime, "MCP23S17 TSU, SI to SCK rising"));
    assert_eq!(set_up(Timing::VDD_2V7, ns(10)), None);
    assert_eq!(set_up(Timing::VDD_2V7, ns(9)), found);
    assert_eq!(set_up(Timing::VDD_1V8, ns(20)), None);
    assert_eq!(set_up(Timing::VDD_1V8, ns(19)), found);
}

/// CS high for less than TCSD between transfers is a finding.
///
/// Table 1-4, parameter 3: TCSD, CS disable time, is 50 ns at least at 2.7 V to
/// 5.5 V, and 100 ns at 1.8 V to 5.5 V.
#[test]
fn cs_high_shorter_than_tcsd_is_a_finding() {
    let deselected = |timing: Timing, high: Time| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, .. } = bench_with(&mut sim, timing, rails);
        sim.build(bench).spawn(move |cx| async move {
            controller.select().await;
            cx.delay(HALF).await;
            cx.drive(controller.cs, Drive::High);
            cx.delay(high).await;
            cx.drive(controller.cs, Drive::Low);
            cx.delay(HALF).await;
            controller.deselect().await;
        });
        finding(&mut sim)
    };
    let found = Some((FindingKind::PulseDuration, "MCP23S17 TCSD, CS high"));
    assert_eq!(deselected(Timing::VDD_2V7, ns(50)), None);
    assert_eq!(deselected(Timing::VDD_2V7, ns(49)), found);
    assert_eq!(deselected(Timing::VDD_1V8, ns(100)), None);
    assert_eq!(deselected(Timing::VDD_1V8, ns(99)), found);
}

/// A transfer to the chip while RESET is low is undefined.
///
/// The data sheet does not say what the chip does on the bus while RESET holds
/// it in reset.
#[test]
fn a_transfer_during_reset_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, reset, .. } = bench(&mut sim, rails);
    sim.drive(reset, Drive::Low);
    sim.build(bench).spawn(move |_| write(controller, OLATA, &[0x00]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("in reset"))
    );
}

/// A RESET pulse shorter than 1 µs is a finding, named for the MCP23S17.
///
/// Table 1-2, parameter 30: TRSTL, the RESET pulse width, is 1 µs at least.
#[test]
fn a_reset_pulse_too_short_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, reset, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(Time::from_us(10)).await;
        cx.drive(reset, Drive::Low);
        cx.delay(ns(999)).await;
        cx.drive(reset, Drive::High);
    });
    assert_eq!(finding(&mut sim), Some((FindingKind::PulseDuration, "MCP23S17 TRSTL, RESET low")));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("MCP23S17".into()) }
}

/// The fault U1 stopped the run with. It panics on a fault of anything else.
fn of_u1(fault: Fault) -> ComponentFault {
    match fault {
        Fault::Component { component, fault } if component == u1() => fault,
        fault => panic!("not a fault of U1: {fault:?}"),
    }
}

/// GPB0 to GPB7 are on pins 1 to 8, CS on 11, SCK on 12, SI on 13, SO on 14, A0
/// to A2 on 15 to 17, RESET on 18, INTB on 19, INTA on 20 and GPA0 to GPA7 on
/// 21 to 28, with VDD on 9 and VSS on 10.
///
/// Table 2-1, SOIC, SPDIP and SSOP.
#[test]
fn the_pinout_follows_the_datasheet() {
    let package = MCP23S17.package();
    let wiring = MCP23S17.wiring(package_nets(package.pins));
    let Pins { cs, sck, si, so, a0, a1, a2, reset, int_a, int_b, gpa, gpb } =
        pinout(&|pin| wiring.pins[pin]);
    let pins = [cs, sck, si, so, a0, a1, a2, reset, int_b, int_a];
    assert_eq!(pins.map(pin_number), [11, 12, 13, 14, 15, 16, 17, 18, 19, 20]);
    assert_eq!(gpa.map(pin_number), [21, 22, 23, 24, 25, 26, 27, 28]);
    assert_eq!(gpb.map(pin_number), [1, 2, 3, 4, 5, 6, 7, 8]);
    check_pinout(package, pins.into_iter().chain(gpa).chain(gpb));
}

/// Table 1-4: TV is at most 90 ns from 1.8 V and 45 ns from 2.7 V, and TDIS 100
/// ns. Tables 1-2 and 1-5 have the rest.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    for (column, timing) in MCP23S17.columns.iter().zip([Timing::VDD_1V8, Timing::VDD_2V7]) {
        let parameters = Parameters::new(MCP23S17.parameters(column)).params(Param::Maximum);
        assert_eq!(timing.with(&parameters, &sim.build(u1)), timing);
    }
    assert_eq!(MCP23S17.columns[1].from.as_volts(), 2.7);
}

/// An MCP23S17 from its description at `volts`, with A0 to A2 low and RESET
/// high, and a controller on its bus.
fn described(volts: f64) -> (testing::Bench, Controller) {
    let mut bench = testing::Bench::at(&MCP23S17, volts, None);
    bench.set(&["A0", "A1", "A2"], false);
    bench.set(&["RESET"], true);
    let [cs, clk, di, r#do] = ["CS", "SCK", "SI", "SO"].map(|name| bench.pin(name));
    let bus = spi::Pins { cs, clk, di, r#do };
    let controller = Controller::on(&mut bench.sim.build(bench.component), bus);
    (bench, controller)
}

/// Table 1-4: SCK is high and low for at least 90 ns below 2.7 V, and 45 ns
/// from there. The controller holds it for 60 ns.
#[test]
fn a_clock_too_fast_for_the_supply_is_a_finding() {
    let too_fast = |volts| {
        let (mut bench, controller) = described(volts);
        bench.sim.allow(FindingKind::PulseDuration);
        let controller = Controller { half: ns(60), ..controller };
        bench.sim.build(bench.component).spawn(move |_| write(controller, IODIRA, &[0]));
        bench.run(Time::from_us(100));
        bench.findings().iter().any(|(_, by)| *by == LABELS.clock.high)
    };
    assert_eq!([1.8, 2.6, 2.7, 5.5].map(too_fast), [true, true, false, false]);
}

/// Section 3.1: the power-on reset holds the chip in reset. Table 3-5: IODIR is
/// FFh then, all inputs, and OLAT 00h.
#[test]
fn a_loss_of_power_resets_the_registers() {
    let (mut bench, controller) = described(5.0);
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        write(controller, IODIRA, &[0]).await;
        write(controller, OLATA, &[0xFF]).await;
        cx.until(Time::from_ms(10)).await;
        (read(controller, IODIRA, 1).await, read(controller, OLATA, 1).await)
    });
    bench.run(Time::from_ms(5));
    assert_eq!(bench.level("GPA0"), Level::High);
    bench.power(false);
    bench.run(Time::from_ms(1));
    assert_eq!(bench.level("GPA0"), Level::Floating);
    bench.power(true);
    assert_eq!(bench.finish(&task), (vec![Some(0xFF)], vec![Some(0)]));
}
