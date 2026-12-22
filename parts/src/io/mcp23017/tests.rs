//! Tests cite Microchip's MCP23017/MCP23S17 data sheet, DS20001952D.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{MCP23017, Pins, Timing, add, pinout};
use crate::testing::{check_pinout, package_nets, pin_number};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use crate::description::testing;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// Register addresses with IOCON.BANK = 0 (table 3-5).
const IODIRA: u8 = 0x00;
const IPOLA: u8 = 0x02;
const GPINTENA: u8 = 0x04;
const DEFVALA: u8 = 0x06;
const INTCONA: u8 = 0x08;
const IOCON: u8 = 0x0A;
const GPPUA: u8 = 0x0C;
const INTFA: u8 = 0x0E;
const INTCAPA: u8 = 0x10;
const GPIOA: u8 = 0x12;
const OLATA: u8 = 0x14;
const OLATB: u8 = 0x15;

/// The controller's address for the chip with A2 to A0 low: `0100 000`.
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

/// One MCP23017 at VDD = 2.7 V or more, with A2 to A0 low, RESET high and
/// nothing on its GP pins.
fn bench(sim: &mut Sim, rails: Rails) -> Bench {
    let mut net = |name: String| sim.add_net(&name);
    let gpa: [NetId; 8] = std::array::from_fn(|bit| net(format!("GPA{bit}")));
    let gpb: [NetId; 8] = std::array::from_fn(|bit| net(format!("GPB{bit}")));
    let pins = Pins {
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        scl: net("SCL".into()),
        sda: net("SDA".into()),
        reset: net("RESET".into()),
        int_a: net("INTA".into()),
        int_b: net("INTB".into()),
        gpa,
        gpb,
    };
    let u1 = sim.add_component("U1", Some("MCP23017"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, Timing::VDD_2V7);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller =
        Controller::on(&mut sim.build(bench), i2c::Pins { scl: pins.scl, sda: pins.sda });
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

/// Write `data` from register `address` (section 3.2.2.1).
async fn write(controller: Controller, address: u8, data: &[u8]) {
    controller.start().await;
    for &byte in [WRITE, address].iter().chain(data) {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.stop().await;
}

/// Read `count` bytes from register `address` (section 3.2.2.2).
async fn read(controller: Controller, address: u8, count: usize) -> Vec<u8> {
    set_pointer(controller, address).await;
    controller.receive_all(count).await
}

/// A write of the register's address, then a repeated START and the
/// control byte of a read.
async fn set_pointer(controller: Controller, address: u8) {
    controller.start().await;
    for byte in [WRITE, address] {
        assert!(controller.send(byte).await, "the chip acknowledges {byte:#04x}");
    }
    controller.start().await;
    assert!(controller.send(READ).await, "the chip acknowledges the read");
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

/// The times at which SCL rose.
fn scl_rises(sim: &Sim, pins: &Pins) -> Vec<Time> {
    changes(sim, pins.scl)
        .into_iter()
        .filter(|&(_, level)| level == Level::High)
        .map(|(t, _)| t)
        .collect()
}

/// IODIR resets to all ones and the other registers to all zeros.
///
/// Tables 3-4 and 3-5 give these POR/RST values. Register 3-8 gives INTCAP as
/// "x", unknown, at power-on. The model takes the tables.
#[test]
fn the_registers_reset_to_their_power_on_values() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, IODIRA, 18));
    let mut expected = vec![0; 18];
    expected[..2].copy_from_slice(&[0xFF, 0xFF]);
    assert_eq!(finish(&mut sim, &task), expected);
}

/// The chip acknowledges only the address `0100` followed by the levels of A2,
/// A1 and A0.
///
/// Section 3.3.1 and figure 3-4.
#[test]
fn the_chip_answers_only_to_the_levels_of_its_address_pins() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::High);
    let task = sim.build(bench).spawn(move |_| async move {
        let mut answers = Vec::new();
        for control in [0x40, 0x42, 0x44, 0x60] {
            controller.start().await;
            answers.push(controller.send(control).await);
            controller.stop().await;
        }
        answers
    });
    assert_eq!(finish(&mut sim, &task), [false, true, false, false]);
}

/// An address pin that floats is a finding.
///
/// Table 2-1: A0, A1 and A2 "must be externally biased".
#[test]
fn a_floating_address_pin_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, a0, .. } = bench(&mut sim, rails);
    sim.drive(a0, Drive::HighZ);
    sim.build(bench).spawn(move |_| write(controller, OLATA, &[0x00]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(
            fault,
            Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::FloatingInput, by: "A0", .. },
                ..
            }
        ),
        "{fault:?}"
    );
}

/// An output pin takes the level of its latch at most 500 ns after the last bit
/// of the byte.
///
/// Section 3.4: "Writing to the OLATn register forces the associated output
/// drivers to drive to the level in OLATn." Table 1-5, parameter 50: TGPOV,
/// serial data to output valid, is 500 ns at most, from the last bit of the
/// byte (figure 1-7).
#[test]
fn an_output_follows_its_latch_after_the_output_delay() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        write(controller, IODIRA, &[0x00]).await;
        write(controller, OLATA, &[0x02]).await;
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    let low = changes(&sim, pins.gpa[1]);
    assert_eq!(low.len(), 2, "{low:?}");
    // Low once IODIR makes it an output, high once OLAT is written, each
    // TGPOV after a rising edge of SCL.
    let rises = scl_rises(&sim, &pins);
    for (time, _) in &low {
        assert!(rises.contains(&(*time - ns(500))), "{time} is not 500 ns after a clock");
    }
    assert_eq!([low[0].1, low[1].1], [Level::Low, Level::High]);
}

/// An input floats until its GPPU bit turns its pull-up on.
///
/// Section 3.5.1: IODIR makes all pins inputs at power-on. Section 3.5.7: a set
/// GPPU bit pulls the input up.
#[test]
fn an_input_floats_until_its_pull_up_is_on() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        let before = cx.level(pins.gpa[3]);
        write(controller, GPPUA, &[0x08]).await;
        cx.delay(Time::from_us(1)).await;
        (before, cx.level(pins.gpa[3]))
    });
    assert_eq!(finish(&mut sim, &task), (Level::Floating, Level::High));
}

/// A write to GPIO writes OLAT.
///
/// Section 3.4: "Writing to the GPIOn register actually causes a write to the
/// latches (OLATn)."
#[test]
fn writing_gpio_writes_the_latch() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, GPIOA, &[0x5A]).await;
        read(controller, OLATA, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [0x5A]);
}

/// GPIO reads the levels on the pins, with the inputs whose IPOL bit is set
/// inverted.
///
/// Sections 3.5.10 and 3.5.2.
#[test]
fn gpio_reads_the_pins_with_the_inputs_inverted_by_ipol() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, gp, .. } = bench(&mut sim, rails);
    for (bit, high) in [true, false, true, true, false, false, true].into_iter().enumerate() {
        sim.drive(gp[bit], if high { Drive::High } else { Drive::Low });
    }
    let task = sim.build(bench).spawn(move |_| async move {
        // Pin 7 an output, driving 0.
        write(controller, IODIRA, &[0x7F]).await;
        write(controller, IPOLA, &[0x03]).await;
        read(controller, GPIOA, 1).await
    });
    assert_eq!(finish(&mut sim, &task), [0b0100_1110]);
}

/// Pin 7 configured as an input reads as an unknown level.
///
/// Table 2-1: GPA7 is output only on the MCP23017, and section 3.5.1 says IO7
/// must be set to 0. What it reads as an input, nobody says.
#[test]
fn pin_7_as_an_input_reads_as_a_level_nobody_knows() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, gp, .. } = bench(&mut sim, rails);
    for driver in &gp[..7] {
        sim.drive(*driver, Drive::Low);
    }
    let task = sim.build(bench).spawn(move |_| async move {
        set_pointer(controller, GPIOA).await;
        let levels = controller.receive_levels(false).await;
        controller.stop().await;
        levels
    });
    let levels = finish(&mut sim, &task);
    assert_eq!(levels[0], Level::Unknown);
    assert_eq!(levels[1..], [Level::Low; 7]);
}

/// Reading GPIO while an input floats is a finding.
///
/// Section 3.5.10: GPIO "reflects the value on the port", which a floating
/// input does not have.
#[test]
fn reading_a_floating_input_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::FloatingInput);
    let Bench { bench, controller, gp, .. } = bench(&mut sim, rails);
    for driver in &gp[1..7] {
        sim.drive(*driver, Drive::Low);
    }
    sim.build(bench).spawn(move |_| async move {
        set_pointer(controller, GPIOA).await;
        controller.receive_levels(false).await;
        controller.stop().await;
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::FloatingInput, "GPA0")]);
}

/// In Sequential mode the pointer rolls over from the last register to address
/// 00h.
///
/// Section 3.2.1: the pointer increments after each byte and "rolls over to
/// address 00h after accessing the last register", OLATB at 15h with BANK = 0
/// (table 3-5).
#[test]
fn sequential_reads_roll_over_after_the_last_register() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, OLATA, &[0x11, 0x22]).await;
        read(controller, OLATA, 3).await
    });
    assert_eq!(finish(&mut sim, &task), [0x11, 0x22, 0xFF]);
}

/// In Byte mode with BANK = 0 the pointer toggles between the A and B register
/// of a pair.
///
/// Section 3.2.1: Byte mode with BANK = 0 "causes the address pointer to toggle
/// between associated A/B register pairs".
#[test]
fn byte_mode_toggles_between_a_pair_with_bank_0() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, OLATA, &[0x11, 0x22]).await;
        // SEQOP.
        write(controller, IOCON, &[0x20]).await;
        read(controller, OLATA, 4).await
    });
    assert_eq!(finish(&mut sim, &task), [0x11, 0x22, 0x11, 0x22]);
}

/// In Byte mode with BANK = 1 the pointer stays on one register.
///
/// Section 3.2.1: Byte mode "does not increment its internal address counter".
/// Table 3-4: with BANK = 1, OLATA is at 0Ah and IOCON at 05h and 15h.
#[test]
fn byte_mode_stays_on_one_register_with_bank_1() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, OLATA, &[0x33]).await;
        // BANK and SEQOP.
        write(controller, IOCON, &[0xA0]).await;
        let olat = read(controller, 0x0A, 3).await;
        (olat, read(controller, 0x15, 1).await)
    });
    assert_eq!(finish(&mut sim, &task), (vec![0x33; 3], vec![0xA0]));
}

/// Writing on past IOCON after setting BANK reaches an address with no
/// register, which is undefined.
///
/// Section 3.5.6: after writing BANK with the pointer incrementing, "the
/// internal address now points to 0Bh which is an invalid address when the BANK
/// bit is set".
#[test]
fn writing_on_past_bank_reaches_an_address_with_no_register() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| write(controller, IOCON, &[0x80, 0x00]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("register address"))
    );
}

/// Writes to unimplemented and read-only bits change nothing.
///
/// Register 3-5: bit 0 of IOCON is unimplemented and reads as 0. Section 3.5.8:
/// INTF is read-only, and "Writes to this register will be ignored."
#[test]
fn unimplemented_and_read_only_bits_ignore_writes() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        write(controller, IOCON, &[0x03]).await;
        write(controller, INTFA, &[0xFF]).await;
        [read(controller, IOCON, 1).await, read(controller, INTFA, 1).await]
    });
    assert_eq!(finish(&mut sim, &task), [[0x02], [0x00]]);
}

/// A read before any write has set the register pointer is undefined.
///
/// The data sheet gives the pointer no value until a write sets it.
#[test]
fn a_read_before_the_pointer_is_set_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(READ).await;
        controller.receive_all(1).await;
    });
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("register pointer"))
    );
}

/// Port A as inputs but pin 7, which drives 0, with GPA0 to GPA6 driven
/// high by the bench.
fn inputs_high(sim: &mut Sim, bench: &Bench) {
    for driver in &bench.gp[..7] {
        sim.drive(*driver, Drive::High);
    }
}

/// A change on an input with interrupt-on-change enabled captures the port and
/// drives INTA active.
///
/// Sections 3.6.2 and 3.6.4: the change "captures the value of the port and
/// copies it into INTCAP", sets its INTF bit, and activates INTA, active low by
/// default (register 3-5). Table 1-5, parameter 53: TGPINT, IOC event to INT
/// active, is 600 ns at most.
#[test]
fn a_change_on_an_input_raises_the_interrupt_and_captures_the_port() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    inputs_high(&mut sim, &bench);
    let Bench { controller, pins, gp, .. } = bench;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, IODIRA, &[0x7F]).await;
        write(controller, GPINTENA, &[0x04]).await;
        cx.delay(Time::from_us(10)).await;
        let changed = cx.now();
        cx.drive(gp[2], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        (changed, read(controller, INTFA, 3).await)
    });
    let (changed, read) = finish(&mut sim, &task);
    // INTFA, INTFB, then INTCAPA: pins 0 to 6 high but 2, pin 7 low.
    assert_eq!(read, [0x04, 0x00, 0b0111_1011]);
    assert_eq!(changes(&sim, pins.int_a)[0], (changed + ns(600), Level::Low));
}

/// Reading INTCAP releases the interrupt pin at most 600 ns after its LSb.
///
/// Section 3.6.4: "The interrupt condition is cleared after the LSb of the data
/// is clocked out during a read command of GPIO or INTCAP." Table 1-5,
/// parameter 51: TINTD, interrupt pin disable time, is 600 ns at most.
#[test]
fn reading_intcap_clears_the_interrupt() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    inputs_high(&mut sim, &bench);
    let Bench { controller, pins, gp, .. } = bench;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, IODIRA, &[0x7F]).await;
        write(controller, GPINTENA, &[0x01]).await;
        cx.drive(gp[0], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        set_pointer(controller, INTCAPA).await;
        for _ in 0..8 {
            controller.clock(true).await;
        }
        // SCL fell a quarter ago, after the LSb.
        let lsb_out = cx.now() - controller.quarter;
        controller.clock(true).await;
        controller.stop().await;
        lsb_out
    });
    let lsb_out = finish(&mut sim, &task);
    assert_eq!(changes(&sim, pins.int_a).last(), Some(&(lsb_out + ns(600), Level::High)));
}

/// A change while the interrupt is active raises a new interrupt only once the
/// first is cleared.
///
/// Section 3.6.4: "Subsequent interrupt conditions on the port will not cause
/// an interrupt to occur as long as the interrupt is not cleared", and the
/// note: after reading GPIO "the interrupt will clear and then set due to the
/// pending IOC, causing the INTCAP register to update".
#[test]
fn a_change_while_the_interrupt_is_active_waits_until_it_is_cleared() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    inputs_high(&mut sim, &bench);
    let Bench { controller, gp, .. } = bench;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, IODIRA, &[0x7F]).await;
        write(controller, GPINTENA, &[0x03]).await;
        cx.drive(gp[0], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        cx.drive(gp[1], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        let first = read(controller, INTFA, 1).await;
        read(controller, GPIOA, 1).await;
        (first, read(controller, INTFA, 3).await)
    });
    let (first, second) = finish(&mut sim, &task);
    assert_eq!(first, [0x01]);
    // INTFA, INTFB and INTCAPA of the interrupt that the read raised.
    assert_eq!(second, [0x02, 0x00, 0b0111_1100]);
}

/// An interrupt from a comparison with DEFVAL stays active while the pin
/// differs from DEFVAL.
///
/// Section 3.6.5, item 2, and figure 3-9: with INTCON set, the pin is compared
/// with DEFVAL, and "The interrupt condition will remain as long as the
/// condition exists, regardless if the INTCAP or GPIO is read."
#[test]
fn an_interrupt_from_defval_remains_while_the_pin_differs() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let bench = bench(&mut sim, rails);
    inputs_high(&mut sim, &bench);
    let Bench { controller, pins, gp, .. } = bench;
    let task = sim.build(bench.bench).spawn(move |cx| async move {
        write(controller, IODIRA, &[0x7F]).await;
        write(controller, DEFVALA, &[0x01]).await;
        write(controller, INTCONA, &[0x01]).await;
        write(controller, GPINTENA, &[0x01]).await;
        cx.drive(gp[0], Drive::Low);
        cx.delay(Time::from_us(10)).await;
        read(controller, GPIOA, 1).await;
        cx.delay(Time::from_us(10)).await;
        let still = cx.level(pins.int_a);
        cx.drive(gp[0], Drive::High);
        read(controller, GPIOA, 1).await;
        cx.delay(Time::from_us(10)).await;
        (still, cx.level(pins.int_a))
    });
    assert_eq!(finish(&mut sim, &task), (Level::Low, Level::High));
}

/// IOCON sets whether the interrupt pins are active-low, active-high,
/// open-drain or mirrored.
///
/// Register 3-5: ODR makes INT open-drain, overriding INTPOL. INTPOL makes it
/// active-high. Section 3.6.1.1: with MIRROR, "any interrupt will cause both
/// pins to go active".
#[test]
fn iocon_sets_how_the_interrupt_pins_drive() {
    for (iocon, inactive, active) in [
        (0x00, [Level::High; 2], [Level::Low, Level::High]),
        (0x02, [Level::Low; 2], [Level::High, Level::Low]),
        (0x04, [Level::Floating; 2], [Level::Low, Level::Floating]),
        (0x06, [Level::Floating; 2], [Level::Low, Level::Floating]),
        (0x40, [Level::High; 2], [Level::Low; 2]),
    ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let bench = bench(&mut sim, rails);
        inputs_high(&mut sim, &bench);
        let Bench { controller, pins, gp, .. } = bench;
        let task = sim.build(bench.bench).spawn(move |cx| async move {
            write(controller, IOCON, &[iocon]).await;
            write(controller, IODIRA, &[0x7F]).await;
            write(controller, GPINTENA, &[0x01]).await;
            cx.delay(Time::from_us(10)).await;
            let inactive = [cx.level(pins.int_a), cx.level(pins.int_b)];
            cx.drive(gp[0], Drive::Low);
            cx.delay(Time::from_us(10)).await;
            (inactive, [cx.level(pins.int_a), cx.level(pins.int_b)])
        });
        assert_eq!(finish(&mut sim, &task), (inactive, active), "IOCON {iocon:#04x}");
    }
}

/// Enabling interrupt-on-change on pin 7 is undefined.
///
/// Table 2-1 and section 3.5.1: pin 7 is output only, so it cannot interrupt as
/// an input.
#[test]
fn interrupt_on_change_on_pin_7_as_an_input_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |_| write(controller, GPINTENA, &[0x80]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("pin 7")));
}

/// Pin 7 is still output only after RESET.
///
/// Table 2-1: GPA7 and GPB7 are output only on the MCP23017, whatever the
/// registers hold.
#[test]
fn pin_7_is_still_output_only_after_reset() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, reset, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.drive(reset, Drive::Low);
        cx.delay(Time::from_us(2)).await;
        cx.drive(reset, Drive::High);
        cx.delay(Time::from_us(10)).await;
        write(controller, GPINTENA, &[0x80]).await;
    });
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("pin 7")));
}

/// RESET low restores the registers and puts the outputs in high impedance
/// within 1 µs.
///
/// Table 2-1: RESET is the hardware reset. Tables 3-4 and 3-5 give the
/// registers' POR/RST values. Table 1-2, parameter 34: TIOZ, output
/// high-impedance from RESET low, is 1 µs at most.
#[test]
fn reset_restores_the_registers_and_releases_the_outputs() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, pins, reset, .. } = bench(&mut sim, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        write(controller, IODIRA, &[0x00]).await;
        write(controller, OLATA, &[0x01]).await;
        cx.delay(Time::from_us(10)).await;
        let low = cx.now();
        cx.drive(reset, Drive::Low);
        cx.delay(Time::from_us(2)).await;
        cx.drive(reset, Drive::High);
        cx.delay(Time::from_us(10)).await;
        (low, read(controller, IODIRA, 1).await)
    });
    let (low, iodir) = finish(&mut sim, &task);
    assert_eq!(iodir, [0xFF]);
    assert_eq!(changes(&sim, pins.gpa[0]).last(), Some(&(low + Time::from_us(1), Level::Floating)));
}

/// A RESET pulse shorter than 1 µs is a finding.
///
/// Table 1-2, parameter 30: TRSTL, the RESET pulse width, is 1 µs at least.
#[test]
fn a_reset_pulse_too_short_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(FindingKind::PulseDuration);
    let Bench { bench, reset, .. } = bench(&mut sim, rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(Time::from_us(10)).await;
        cx.drive(reset, Drive::Low);
        cx.delay(ns(999)).await;
        cx.drive(reset, Drive::High);
    });
    sim.run_until(Time::from_us(100)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::PulseDuration, "TRSTL, RESET low")]);
}

/// A transfer on the bus while RESET is low is undefined.
///
/// The data sheet does not say what the chip does on the bus while RESET holds
/// it in reset.
#[test]
fn a_transfer_during_reset_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, reset, .. } = bench(&mut sim, rails);
    sim.drive(reset, Drive::Low);
    sim.build(bench).spawn(move |_| write(controller, OLATB, &[0x00]));
    let fault = sim.run_until(Time::from_ms(1)).expect_err("the run stops");
    assert!(
        matches!(of_u1(fault), ComponentFault::Undefined { what } if what.contains("in reset"))
    );
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("MCP23017".into()) }
}

/// The fault U1 stopped the run with. It panics on a fault of anything else.
fn of_u1(fault: Fault) -> ComponentFault {
    match fault {
        Fault::Component { component, fault } if component == u1() => fault,
        fault => panic!("not a fault of U1: {fault:?}"),
    }
}

/// GPB0 to GPB7 are on pins 1 to 8, SCL on 12, SDA on 13, A0 to A2 on 15 to 17,
/// RESET on 18, INTB on 19, INTA on 20 and GPA0 to GPA7 on 21 to 28, with VDD
/// on 9 and VSS on 10. Pins 11 and 14 are not connected.
///
/// Table 2-1, SOIC, SPDIP and SSOP.
#[test]
fn the_pinout_follows_the_datasheet() {
    let package = MCP23017.package();
    let wiring = MCP23017.wiring(package_nets(package.pins));
    let Pins { a0, a1, a2, scl, sda, reset, int_a, int_b, gpa, gpb } =
        pinout(&|pin| wiring.pins[pin]);
    let pins = [scl, sda, a0, a1, a2, reset, int_b, int_a];
    assert_eq!(pins.map(pin_number), [12, 13, 15, 16, 17, 18, 19, 20]);
    assert_eq!(gpa.map(pin_number), [21, 22, 23, 24, 25, 26, 27, 28]);
    assert_eq!(gpb.map(pin_number), [1, 2, 3, 4, 5, 6, 7, 8]);
    let unconnected = [11, 14].map(package_nets(package.pins));
    check_pinout(package, pins.into_iter().chain(gpa).chain(gpb).chain(unconnected));
}

/// Table 1-3: TAA is at most 3.45 µs from 1.8 V, and 0.9 µs from 2.7 V. Tables
/// 1-2 and 1-5: TGPOV is at most 500 ns, TGPIV 450 ns, TINTD and TGPINT 600 ns
/// and TIOZ 1 µs.
#[test]
fn each_delay_has_a_parameter() {
    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    for (column, timing) in MCP23017.columns.iter().zip([Timing::VDD_1V8, Timing::VDD_2V7]) {
        let parameters = Parameters::new(MCP23017.parameters(column)).params(Param::Maximum);
        assert_eq!(timing.with(&parameters, &sim.build(u1)), timing);
    }
    assert_eq!(Timing::VDD_1V8.bus.output_valid, ns(3450));
    assert_eq!(MCP23017.columns[1].from.as_volts(), 2.7);
}

/// Table 1-3: SCL runs at up to 100 kHz below 2.7 V, and 400 kHz from there.
/// The controller runs it at 200 kHz.
#[test]
fn a_clock_too_fast_for_the_supply_is_a_finding() {
    let too_fast = |volts| {
        let mut bench = described(volts);
        for kind in [FindingKind::PulseDuration, FindingKind::SetupTime] {
            bench.sim.allow(kind);
        }
        let controller = Controller { quarter: ns(1250), ..bench.i2c() };
        bench.sim.build(bench.component).spawn(move |_| async move {
            controller.start().await;
            controller.send(WRITE).await;
        });
        bench.run(Time::from_ms(1));
        bench.findings().iter().any(|(_, by)| *by == "FCLK, SCL period")
    };
    assert_eq!([1.8, 2.6, 2.7, 5.5].map(too_fast), [true, true, false, false]);
}

/// An MCP23017 from its description at `volts`, with A0 to A2 low and RESET
/// high.
fn described(volts: f64) -> testing::Bench {
    let mut bench = testing::Bench::at(&MCP23017, volts, None);
    bench.set(&["A0", "A1", "A2"], false);
    bench.set(&["RESET"], true);
    bench
}

/// Section 3.1: the power-on reset holds the chip in reset. Table 3-5: IODIR is
/// FFh then, all inputs, and OLAT 00h.
#[test]
fn a_loss_of_power_resets_the_registers() {
    let mut bench = described(5.0);
    let controller = bench.i2c();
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
    for pin in ["GPA0", "INTA"] {
        assert_eq!(bench.level(pin), Level::Floating, "{pin}");
    }
    bench.power(true);
    assert_eq!(bench.finish(&task), (vec![0xFF], vec![0]));
    assert_eq!((bench.level("GPA0"), bench.level("INTA")), (Level::Floating, Level::High));
}
