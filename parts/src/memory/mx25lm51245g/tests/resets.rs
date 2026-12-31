//! Power, the resets, and deep power-down.

use super::*;

/// Every volatile bit away from its default.
fn unsettled() -> Rig {
    let mut rig = Rig::with(&counted(0, 64));
    rig.program(0x100, &[1]);
    rig.program(0x100, &[0]);
    rig.status_write(0b0100, 0b1010);
    rig.write(&rig.at(0x12, 0, &[0]), ns(10));
    rig.write(&[0xC0, 1], ns(10));
    rig.read(0x100, 1);
    rig.cr2_write(DUMMIES, 1);
    rig.cr2_write(0x400, 1);
    rig.cr2_write(0x500, 1);
    rig.mode_set(Mode::Str);
    rig.send(&[WREN, WREN]);
    rig.command(WREN);
    rig
}

/// Sections 9 and 13: the volatile bits return to their defaults, and the
/// non-volatile ones stay.
fn settled_check(rig: &mut Rig) {
    rig.mode = Mode::Spi;
    assert_eq!(rig.register(RDSR), 0b0100);
    assert_eq!(rig.register(RDCR), 0b1111);
    assert_eq!(rig.register(RDSCUR), 0);
    for address in [MODES, DUMMIES, 0x400, 0x500, 0x800, CRC_STATUS] {
        assert_eq!(rig.cr2_read(address), Some(0), "{address:08X}h");
    }
    assert_eq!(rig.read(15, 2), known(&[15, 16]));
}

/// Section 13, table 19.
#[test]
fn a_reset_by_reset_returns_the_volatile_bits() {
    let mut rig = unsettled();
    rig.reset_pulse(Time::from_us(10));
    rig.wait(Time::from_us(25));
    settled_check(&mut rig);
    assert_eq!(rig.findings(), []);
}

/// Section 10-30: Reset-Enable, then Reset.
#[test]
fn a_reset_by_instructions_returns_the_volatile_bits() {
    let mut rig = unsettled();
    rig.command(0x66);
    rig.command(0x99);
    rig.wait(Time::from_us(40));
    settled_check(&mut rig);
    assert_eq!(rig.findings(), []);
}

/// Section 14: "The device is at the following states after power-up".
#[test]
fn a_loss_of_power_returns_the_volatile_bits() {
    let mut rig = unsettled();
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_ms(1));
    rig.sim.source_set(rig.supply, 3.0);
    rig.wait(Time::from_ms(4));
    settled_check(&mut rig);
}

/// Section 10-30: "If the Reset command is executed before the Reset-Enable
/// command is executed, or any other command is executed after the Reset-Enable
/// command, the Reset-Enable is disabled."
#[test]
fn a_reset_needs_reset_enable_right_before() {
    let mut rig = Rig::new();
    rig.command(WREN);
    rig.command(0x99);
    assert_eq!(rig.register(RDSR), 0b10);
    rig.command(0x66);
    rig.command(0x00);
    rig.command(0x99);
    assert_eq!(rig.register(RDSR), 0b10);
    rig.command(0x66);
    rig.send(&[0x99, 0]);
    assert_eq!(rig.register(RDSR), 0b10);
    rig.send(&[0x66, 0]);
    rig.command(0x99);
    assert_eq!(rig.register(RDSR), 0b10);
}

/// Sections 10-30 and 13: "data could be lost".
#[test]
fn a_reset_during_a_write_is_undefined() {
    let busy = || {
        let mut rig = Rig::new();
        rig.command(WREN);
        rig.send(&rig.at(0x12, 0, &[1]));
        rig
    };
    let mut rig = busy();
    rig.command(0x66);
    let what = undefined(rig.try_send(&[0x99], 0, 0));
    assert_eq!(what, "Reset Memory (99h) of an MX25LM51245G that is busy");
    let mut rig = busy();
    rig.sim.drive(rig.reset, Drive::Low);
    let what = undefined(rig.step(ns(100)));
    assert_eq!(what, "RESET# of an MX25LM51245G low while it is busy");
}

/// The datasheet does not say what a write leaves that a loss of power ends.
#[test]
fn power_after_a_write_that_was_cut_short_has_no_model() {
    let mut rig = Rig::new();
    rig.command(WREN);
    rig.send(&rig.at(0x12, 0, &[1]));
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_ms(2));
    rig.sim.source_set(rig.supply, 3.0);
    let what = unmodelled(rig.step(Time::from_us(1)));
    assert_eq!(what, "a write of an MX25LM51245G that a loss of power cut short");
}

/// The write is over before the power goes.
#[test]
fn a_finished_write_survives_a_loss_of_power() {
    let mut rig = Rig::new();
    rig.program(0, &[1]);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_ms(2));
    rig.sim.source_set(rig.supply, 3.0);
    rig.wait(Time::from_ms(4));
    assert_eq!(rig.read(0, 1), [Some(1)]);
}

/// Table 2, note 1: RESET# has a pull-up, and may stay unconnected.
#[test]
fn an_unconnected_reset_is_high() {
    let mut rig = Rig::new();
    assert_eq!(rig.level_at(rig.pins.reset, rig.sim.now()), Level::High);
    assert_eq!(rig.register(RDCR), 0b111);
}

/// Section 10-22: the instructions are ignored, until CS# is low for tCRDP,
/// and tRES1 after it.
#[test]
fn deep_power_down_ends_with_the_next_select() {
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[0x55, 0x55]);
        rig.command(0xB9);
        rig.wait(Time::from_us(10));
        assert_eq!(rig.read(0, 1), [None]);
        rig.wait(Time::from_us(30));
        assert_eq!(rig.read(0, 1), [Some(0x55)]);
        assert_eq!(rig.findings(), []);
    }
}
