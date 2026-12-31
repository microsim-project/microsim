//! Power-up and the resets, section 7.

use super::*;

/// Section 7: "After Phase 2 is complete the device is ready for operation",
/// which takes a reset.
#[test]
fn a_command_before_the_first_reset_stops_the_run() {
    let mut rig = Rig::cold(Timing::STANDARD);
    rig.wait(Time::from_us(200));
    let what = "a command to an APS6408L before the reset that ends its power-up";
    let fault = rig.try_transfer(&command(READ, 0));
    assert_eq!(fault, Err(ComponentFault::Undefined { what }));
}

/// Figure 1: tPU of 150 µs comes before the pulse, so one before does not
/// initialise the chip.
#[test]
fn a_reset_pulse_during_the_power_up_does_not_end_it() {
    let mut rig = Rig::cold(Timing::STANDARD);
    rig.wait(Time::from_us(149));
    rig.reset_pulse(Time::from_us(5));
    rig.wait(Time::from_us(2));
    assert!(rig.try_transfer(&command(READ, 0)).is_err());
}

/// The edges of a Global Reset with `clocks`.
fn global_reset(clocks: usize) -> Vec<Driven> {
    vec![Driven { byte: Some(GLOBAL_RESET), mask: None }; 2 * clocks]
}

/// Section 7.2: "The command frame is made of 4 clocked CE# lows". RESET#
/// "can be left floating" (table 2).
#[test]
fn global_reset_ends_the_power_up() {
    let mut rig = Rig::cold(Timing::STANDARD);
    rig.wait(Time::from_us(150));
    assert_eq!(rig.sim.nets().level(rig.pins.reset), Level::High);
    rig.transfer(&global_reset(4));
    rig.wait(Time::from_us(2));
    rig.write(WRITE, 0, &[1, 2]);
    assert_eq!(rig.memory(0, 2), known(&[1, 2]));
    assert_eq!(rig.findings(), []);
}

/// Section 7.2: "Global Reset command can be used ONLY as Power-up
/// initialization", and has four clocks.
#[test]
fn a_global_reset_that_is_not_allowed_stops_the_run() {
    let what = "Global Reset (FFh) of an APS6408L after its initialisation";
    let fault = Rig::new().try_transfer(&global_reset(4));
    assert_eq!(fault, Err(ComponentFault::Undefined { what }));
    let mut rig = Rig::cold(Timing::STANDARD);
    rig.wait(Time::from_us(150));
    let what = "Global Reset (FFh) of an APS6408L with less than four clocks";
    assert_eq!(rig.try_transfer(&global_reset(3)), Err(ComponentFault::Undefined { what }));
}

/// Table 28: tPU before Global Reset, and tRST after it.
#[test]
fn a_global_reset_or_a_command_too_soon_is_a_finding() {
    let mut rig = Rig::cold(Timing::STANDARD).lenient();
    rig.wait(Time::from_us(149));
    rig.transfer(&global_reset(4));
    rig.wait(Time::from_ns(1_900));
    rig.write(WRITE, 0, &[1, 2]);
    assert_eq!(
        rig.findings(),
        [
            (FindingKind::SetupTime, "Global Reset after power-up (tPU)"),
            (FindingKind::SetupTime, "a command after a reset (tRST)"),
        ]
    );
}

/// Section 7.1: RESET# may "reset all register contents. Memory content is not
/// guaranteed."
#[test]
fn a_reset_restores_the_registers_and_loses_the_memory() {
    let mut rig = Rig::new();
    rig.write(WRITE, 0, &[1, 2]);
    rig.register_write(0, 0b0010_1000);
    rig.register_write(8, 0);
    rig.reset_pulse(Time::from_us(1));
    rig.wait(Time::from_us(2));
    assert_eq!(rig.memory(0, 2), [None, None]);
    assert_eq!(rig.read(REGISTER_READ, 8, 2), known(&[0x05, 0x09]));
    assert_eq!(rig.findings(), []);
}

/// Table 28: tRP, 1 µs. Section 7.1 has RESET# only "when CE#=high".
#[test]
fn a_short_reset_is_a_finding_and_one_in_a_command_stops_the_run() {
    let mut rig = Rig::new().lenient();
    rig.reset_pulse(ns(999));
    rig.wait(Time::from_us(2));
    assert_eq!(rig.findings(), [(FindingKind::PulseDuration, "RESET# low (tRP)")]);
    rig.sim.drive(rig.ce, Drive::Low);
    rig.wait(ns(100));
    rig.sim.drive(rig.reset, Drive::Low);
    let what = "RESET# of an APS6408L low while CE# is";
    assert_eq!(rig.step(ns(1)), Err(ComponentFault::Undefined { what }));
}

/// What a read was to drive when the power went does not come when it returns.
#[test]
fn a_read_that_lost_its_power_drives_nothing_after_it() {
    let mut rig = Rig::new();
    rig.sim.allow(FindingKind::Unpowered);
    rig.write(WRITE, 0, &[1, 2]);
    rig.sim.drive(rig.ce, Drive::Low);
    let mut edges = command(READ, 0);
    edges.resize(15, Driven::default());
    for (n, &driven) in edges.iter().enumerate() {
        rig.wait(ns(3));
        rig.drive(driven);
        rig.wait(ns(2));
        rig.sim.drive(rig.clk, if n % 2 == 0 { Drive::High } else { Drive::Low });
    }
    rig.wait(ns(1));
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_us(1));
    rig.sim.drive(rig.ce, Drive::High);
    let gone = rig.sim.now();
    rig.sim.source_set(rig.supply, 3.0);
    rig.wait(Time::from_us(1));
    let history = rig.sim.nets().history(rig.pins.dqs);
    assert!(history.iter().all(|&(at, _)| at < gone), "{history:?}");
}

/// The chip starts anew when its supply returns.
#[test]
fn power_up_starts_anew_after_a_loss_of_power() {
    let mut rig = Rig::new();
    rig.sim.allow(FindingKind::Unpowered);
    rig.write(WRITE, 0, &[1, 2]);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_us(10));
    rig.sim.source_set(rig.supply, 3.0);
    rig.wait(Time::from_us(150));
    assert_eq!(rig.memory(0, 2), [None, None]);
    assert!(rig.try_transfer(&command(READ, 0)).is_err());
}
