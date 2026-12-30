//! Tests of ES0587 rev 6 section 2.2.1 on the STM32U545RET6Q, whose package is
//! an LQFP: "the LSE crystal oscillator clock frequency can be incorrect when
//! PC13 is toggling in input or output".

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::backup::{LSEBYP, LSEON, LSION};
use super::backup_tests::{bdcr_write, clock, unlocked, with_clock};
use super::pc13::ERRATUM;
use super::tests::{chip, pass};
use crate::stm32u545::Standalone;
use crate::testing::crystal_place;

const GPIOC: u32 = 0x4202_0800;

/// A driver of the board's on PC13, which is low.
fn pc13_drive(mcu: &mut Standalone) -> DriverId {
    let (rails, net) = (mcu.rails, mcu.pad("PC13").unwrap());
    let mut u3 = mcu.sim.component_build("U3", None).on(rails);
    let driver = u3.driver_add(net, Electrical::PLACEHOLDER);
    mcu.sim.allow(FindingKind::Erratum);
    step(mcu, driver, Drive::Low);
    driver
}

fn step(mcu: &mut Standalone, driver: DriverId, drive: Drive) {
    mcu.sim.drive(driver, drive);
    pass(mcu, Time::from_us(10));
}

/// How often the erratum was reported.
fn found(mcu: &Standalone) -> usize {
    mcu.sim.findings().iter().filter(|finding| finding.by == ERRATUM).count()
}

fn with_crystal() -> Standalone {
    let mut mcu = unlocked(chip());
    crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    mcu
}

#[test]
fn a_transition_on_pc13_disturbs_the_lse_from_a_crystal() {
    let mut mcu = with_crystal();
    let driver = pc13_drive(&mut mcu);
    // Not while the LSE is off.
    step(&mut mcu, driver, Drive::High);
    bdcr_write(&mut mcu, LSEON).unwrap();
    pass(&mut mcu, Time::from_ms(2));
    assert_eq!(found(&mcu), 0);
    step(&mut mcu, driver, Drive::Low);
    assert_eq!(found(&mcu), 1);
    step(&mut mcu, driver, Drive::High);
    assert_eq!(found(&mcu), 2);
    // A pin that floats has not toggled, until it is at the other level.
    step(&mut mcu, driver, Drive::HighZ);
    step(&mut mcu, driver, Drive::High);
    assert_eq!(found(&mcu), 2);
    step(&mut mcu, driver, Drive::HighZ);
    step(&mut mcu, driver, Drive::Low);
    assert_eq!(found(&mcu), 3);
    // A clock is reported once.
    step(&mut mcu, driver, clock(1_000));
    // Something else has the chip poll RCC meanwhile.
    bdcr_write(&mut mcu, LSEON | LSION).unwrap();
    pass(&mut mcu, Time::from_ms(5));
    assert_eq!(found(&mcu), 4);
    step(&mut mcu, driver, Drive::Low);
    step(&mut mcu, driver, clock(1_000));
    assert_eq!(found(&mcu), 5);
    // The LSE off again, and what PC13 did meanwhile forgotten.
    step(&mut mcu, driver, Drive::Low);
    bdcr_write(&mut mcu, LSION).unwrap();
    pass(&mut mcu, Time::from_us(200));
    step(&mut mcu, driver, Drive::High);
    bdcr_write(&mut mcu, LSEON).unwrap();
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(found(&mcu), 5);
}

/// "in input or output".
#[test]
fn an_output_on_pc13_disturbs_the_lse_too() {
    let mut mcu = with_crystal();
    mcu.sim.allow(FindingKind::Erratum);
    let moder = mcu.read(GPIOC, Size::Word).unwrap();
    mcu.write(GPIOC, Size::Word, moder & !(0b11 << 26) | 1 << 26).unwrap();
    bdcr_write(&mut mcu, LSEON).unwrap();
    pass(&mut mcu, Time::from_us(10));
    for (level, count) in [(1 << 13, 1), (1 << 13, 1), (0, 2)] {
        mcu.write(GPIOC + 0x14, Size::Word, level).unwrap();
        pass(&mut mcu, Time::from_us(10));
        assert_eq!(found(&mcu), count);
    }
}

/// "The external clock input (LSE bypass) is not impacted by this limitation."
#[test]
fn pc13_leaves_a_bypassed_lse_alone() {
    let (mut mcu, _) = with_clock(32_768);
    let driver = pc13_drive(&mut mcu);
    bdcr_write(&mut mcu, LSEBYP | LSEON).unwrap();
    pass(&mut mcu, Time::from_us(100));
    step(&mut mcu, driver, Drive::High);
    assert_eq!(found(&mcu), 0);
}
