//! Tests of the LPGPIO on the whole STM32U545: RM0456 rev 7 chapter 14. That
//! the LPDMA uses it in Stop mode is tested with the Stop modes.

use microsim_core::sim::Time;
use microsim_core::{Fault, FindingKind};

use super::*;
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::Standalone;

const LPGPIO1: u32 = 0x4602_0000;
const RCC: u32 = 0x4602_0C00;
const GPIOA: u32 = 0x4202_0000;

/// The pins of P0 to P15: DS14216 rev 5 tables 28 and 29. The LQFP64 lacks
/// PD13, PE0, PE2 and PE3.
const PADS: [(char, u32); 16] = [
    ('A', 1),
    ('A', 3),
    ('A', 6),
    ('B', 1),
    ('B', 10),
    ('C', 2),
    ('D', 13),
    ('D', 2),
    ('C', 10),
    ('B', 0),
    ('C', 12),
    ('B', 3),
    ('B', 4),
    ('E', 0),
    ('E', 2),
    ('E', 3),
];

fn port(letter: char) -> u32 {
    GPIOA + 0x400 * (letter as u32 - 'A' as u32)
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn modify(mcu: &mut Standalone, addr: u32, clear: u32, set: u32) {
    let value = read(mcu, addr) & !clear | set;
    write(mcu, addr, value);
}

/// The chip with the clocks of LPGPIO1 and the ports.
fn clocked() -> Standalone {
    let mut mcu = chip();
    clock(&mut mcu);
    mcu
}

fn clock(mcu: &mut Standalone) {
    modify(mcu, RCC + 0x94, 0, 1);
    modify(mcu, RCC + 0x8C, 0, 0b1_1111);
}

/// Give the pin of `line` the function `af`, without the pull that PB3 and PB4
/// have after a reset.
fn select(mcu: &mut Standalone, line: usize, af: u32) {
    let (letter, pin) = PADS[line];
    let port = port(letter);
    modify(mcu, port + 0x20 + 4 * (pin / 8), 0xF << (4 * (pin % 8)), af << (4 * (pin % 8)));
    modify(mcu, port + 0x0C, 0b11 << (2 * pin), 0);
    modify(mcu, port, 0b11 << (2 * pin), 0b10 << (2 * pin));
}

fn level(mcu: &Standalone, line: usize) -> Level {
    let (letter, pin) = PADS[line];
    mcu.nets().level(mcu.pad(&format!("P{letter}{pin}")).unwrap())
}

/// Have the pin of `line` driven from outside.
fn outside(mcu: &mut Standalone, line: usize) -> DriverId {
    let (letter, pin) = PADS[line];
    let net = mcu.pad(&format!("P{letter}{pin}")).unwrap();
    let part = mcu.sim.component_add(format!("bench {line}"), None);
    mcu.sim.rails_set(part, mcu.rails);
    mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
}

/// Section 14.4: the reset values, also after LPGPIO1RST, bit 0 of
/// RCC_AHB3RSTR (section 11.8.24), and a system reset, which let the pins go.
#[test]
fn the_registers_start_at_0() {
    let mut mcu = clocked();
    for reset in [false, true] {
        for register in REGISTERS {
            assert_eq!(read(&mut mcu, LPGPIO1 + register.offset), 0, "{}", register.name);
        }
        select(&mut mcu, 0, 11);
        write(&mut mcu, LPGPIO1 + reg::ODR, 0xFFFF_FFFF);
        write(&mut mcu, LPGPIO1 + reg::MODER, 0xFFFF_FFFF);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::ODR), 0xFFFF);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::MODER), 0xFFFF);
        assert_eq!(level(&mcu, 0), Level::High);
        if reset {
            mcu.reset(Reset::Software).unwrap();
            clock(&mut mcu);
        } else {
            for reset in [1, 0] {
                write(&mut mcu, RCC + 0x6C, reset);
            }
        }
        assert_eq!(level(&mcu, 0), Level::Floating);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::ODR), 0);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::MODER), 0);
    }
}

/// Section 14.3.1: "the I/O can be driven by the LPGPIO output data register",
/// and "the I/O value can be read in the LPGPIO input data register". Section
/// 14.4.1: MODEy at 1 is "Output mode".
#[test]
fn each_line_drives_and_reads_its_pin() {
    for (line, (letter, pin)) in PADS.into_iter().enumerate() {
        let mut mcu = clocked();
        let bit = 1 << line;
        write(&mut mcu, LPGPIO1 + reg::ODR, bit);
        write(&mut mcu, LPGPIO1 + reg::MODER, bit);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0, "the pin is not the LPGPIO's yet");
        select(&mut mcu, line, 11);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), bit, "P{line}");
        // The port reads the pin too.
        let idr = port(letter) + 0x10;
        assert_eq!(read(&mut mcu, idr) >> pin & 1, 1);
        write(&mut mcu, LPGPIO1 + reg::ODR, 0);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0);
        assert_eq!(read(&mut mcu, idr) >> pin & 1, 0);
        if mcu.pad(&format!("P{letter}{pin}")).is_err() {
            assert!([6, 13, 14, 15].contains(&line));
            continue;
        }
        assert_eq!(level(&mcu, line), Level::Low, "P{line}");

        write(&mut mcu, LPGPIO1 + reg::MODER, 0);
        assert_eq!(level(&mcu, line), Level::Floating);
        // Nor does ODR drive it in input mode.
        write(&mut mcu, LPGPIO1 + reg::ODR, bit);
        assert_eq!(level(&mcu, line), Level::Floating);
        let driver = outside(&mut mcu, line);
        for (drive, value) in [(Drive::High, bit), (Drive::Low, 0)] {
            mcu.drive(driver, drive);
            pass(&mut mcu, Time::from_us(1));
            assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), value, "P{line}");
        }
    }
}

/// DS14216 rev 5 section 3.14: "open-drain or push-pull depending on GPIO
/// configuration". The port's pull-up holds a released pin.
#[test]
fn the_port_has_the_output_open_drain() {
    let mut mcu = clocked();
    select(&mut mcu, 0, 11);
    modify(&mut mcu, GPIOA + 0x04, 0, 1 << 1);
    write(&mut mcu, LPGPIO1 + reg::MODER, 1);
    assert_eq!(level(&mcu, 0), Level::Low);
    write(&mut mcu, LPGPIO1 + reg::ODR, 1);
    assert_eq!(level(&mcu, 0), Level::Floating);
    modify(&mut mcu, GPIOA + 0x0C, 0, 0b01 << 2);
    assert_eq!(level(&mcu, 0), Level::High);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 1);
}

/// Sections 14.3.4, 14.4.4 and 14.4.5: BSRR sets and resets, "the set action
/// takes the priority", BRR resets, "Writing 0 to these bits has no effect",
/// and they read 0. LPGPIO_IDR is read-only.
#[test]
fn bsrr_and_brr_change_single_bits() {
    let mut mcu = clocked();
    for (register, value, odr) in [
        (reg::ODR, 0x00FF, 0x00FF),
        (reg::BSRR, 0x000F_0F00, 0x0FF0),
        (reg::BSRR, 0x8001_8001, 0x8FF1),
        (reg::BSRR, 0, 0x8FF1),
        (reg::BRR, 0xFFFF_8001, 0x0FF0),
        (reg::IDR, 0xFFFF, 0x0FF0),
    ] {
        write(&mut mcu, LPGPIO1 + register, value);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::ODR), odr, "{register:#x}: {value:#x}");
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::BSRR), 0);
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::BRR), 0);
    }
}

/// Section 14.4: "The peripheral registers can be written in word, half-word or
/// byte mode."
#[test]
fn bytes_and_halfwords_reach_a_part_of_a_register() {
    let mut mcu = clocked();
    for (register, size, value, odr) in [
        (reg::ODR, Size::Half, 0x1234, 0x1234),
        (reg::ODR, Size::Byte, 0x56, 0x1256),
        (reg::ODR + 1, Size::Byte, 0x78, 0x7856),
        (reg::ODR + 2, Size::Half, 0xFFFF, 0x7856),
        (reg::BSRR + 1, Size::Byte, 0x80, 0xF856),
        (reg::BSRR + 2, Size::Half, 0x0006, 0xF850),
        (reg::BRR + 1, Size::Byte, 0xF0, 0x0850),
    ] {
        mcu.write(LPGPIO1 + register, size, value).unwrap();
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::ODR), odr, "{register:#x}");
    }
    assert_eq!(mcu.read(LPGPIO1 + reg::ODR + 1, Size::Byte), Ok(0x08));
    assert_eq!(mcu.read(LPGPIO1 + reg::ODR, Size::Byte), Ok(0x50));
    assert_eq!(mcu.read(LPGPIO1 + reg::ODR + 2, Size::Half), Ok(0));
}

/// A floating pin of a line is a finding, if something on the board is
/// connected to it. One that does not select the function is not, and its line
/// reads 0.
#[test]
fn only_the_floating_pins_of_its_lines_are_findings() {
    let mut mcu = clocked();
    mcu.sim.allow(FindingKind::FloatingInput);
    let drivers = [0, 1, 2].map(|line| outside(&mut mcu, line));
    for af in [0, 10] {
        select(&mut mcu, 0, af);
        mcu.drive(drivers[0], Drive::High);
        pass(&mut mcu, Time::from_us(1));
        assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0);
    }
    select(&mut mcu, 0, 11);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 1);
    // The function alone does not make it the LPGPIO's.
    modify(&mut mcu, GPIOA, 0b11 << 2, 0);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0);
    modify(&mut mcu, GPIOA, 0, 0b10 << 2);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 1);
    // Nothing is connected to P3's pin.
    select(&mut mcu, 3, 11);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 1);
    assert_eq!(mcu.sim.findings(), []);
    select(&mut mcu, 1, 11);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 1);
    let [finding] = mcu.sim.findings() else { panic!("one line floats") };
    assert_eq!(finding.net, mcu.pad("PA3").ok());
    assert_eq!(finding.by, "the LPGPIO's input data register");
}

/// A pin at a level that nobody knows is a finding.
#[test]
fn a_pin_at_an_unknown_level_is_a_finding() {
    let mut mcu = clocked();
    mcu.sim.allow(FindingKind::UnknownInput);
    let driver = outside(&mut mcu, 0);
    mcu.drive(driver, Drive::Unknown);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0);
    assert_eq!(mcu.sim.findings().len(), 0);
    select(&mut mcu, 0, 11);
    assert_eq!(read(&mut mcu, LPGPIO1 + reg::IDR), 0);
    assert_eq!(mcu.sim.findings()[0].kind, FindingKind::UnknownInput);
}

/// Section 11.8.32: LPGPIO1EN is bit 0 of RCC_AHB3ENR. The pins keep what they
/// have without it.
#[test]
fn what_the_lpgpio_does_not_have_is_refused() {
    let off = "LPGPIO1 with its clock disabled in RCC_AHB3ENR";
    let mut mcu = clocked();
    select(&mut mcu, 0, 11);
    write(&mut mcu, LPGPIO1 + reg::ODR, 1);
    write(&mut mcu, LPGPIO1 + reg::MODER, 1);
    modify(&mut mcu, RCC + 0x94, 1, 0);
    let refused: Result<u32, Fault> = refusal_of("LPGPIO1", off);
    assert_eq!(mcu.read(LPGPIO1 + reg::IDR, Size::Word), refused);
    assert_eq!(mcu.write(LPGPIO1 + reg::ODR, Size::Word, 0), refusal_of("LPGPIO1", off));
    assert_eq!(level(&mcu, 0), Level::High);
    let mut mcu = clocked();
    assert!(mcu.read(LPGPIO1 + 0x04, Size::Word).is_err());
    assert!(mcu.write(LPGPIO1 + 0x0C, Size::Word, 0).is_err());
}
