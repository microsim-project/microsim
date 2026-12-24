//! Tests of the GPIO ports of the STM32U545, on the whole chip: RM0456 rev 7
//! chapter 13.

use microsim_core::Fault;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};

use super::*;
use crate::rcc::u5::tests::{chip, refusal_of};

const AHB2ENR1: u32 = 0x4602_0C8C;
const GPIOA: u32 = 0x4202_0000;
const GPIOB: u32 = 0x4202_0400;
const GPIOC: u32 = 0x4202_0800;
const GPIOG: u32 = 0x4202_1800;
const GPIOH: u32 = 0x4202_1C00;

const MODER: u32 = 0x00;
const OTYPER: u32 = 0x04;
const OSPEEDR: u32 = 0x08;
const PUPDR: u32 = 0x0C;
const IDR: u32 = 0x10;
const BSRR: u32 = 0x18;
const LCKR: u32 = 0x1C;
const AFRH: u32 = 0x24;
const BRR: u32 = 0x28;
const HSLVR: u32 = 0x2C;
const SECCFGR: u32 = 0x30;

/// The chip with every port clocked.
fn with_ports() -> Standalone {
    let mut mcu = chip();
    enable(&mut mcu, 0xDF);
    mcu
}

/// Clock the ports of `bits` in RCC_AHB2ENR1, which clocks the SRAMs too.
fn enable(mcu: &mut Standalone, bits: u32) {
    let clocked = read(mcu, AHB2ENR1);
    write(mcu, AHB2ENR1, clocked | bits).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) -> Result<(), Fault> {
    mcu.write(addr, Size::Word, value)
}

/// A driver outside the chip on `pin`.
fn driver_on(mcu: &mut Standalone, pin: &str) -> DriverId {
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let net = mcu.pad(pin).unwrap();
    mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER)
}

/// Sections 13.4.1, 13.4.3 and 13.4.4: every pin resets to analog mode but the
/// debug port's, PA13 to PA15, PB3 and PB4, which are in alternate-function
/// mode, with the pulls of section 13.3.1. Ports G and H have 2 and 3 pins.
#[test]
fn the_pins_reset_to_analog_mode_but_for_the_debug_port() {
    let mut mcu = with_ports();
    for (port, moder, ospeedr, pupdr) in [
        (GPIOA, 0xABFF_FFFF, 0x0C00_0000, 0x6400_0000),
        (GPIOB, 0xFFFF_FEBF, 0x0000_00C0, 0x0000_0100),
        (GPIOC, 0xFFFF_FFFF, 0, 0),
        (GPIOG, 0xFFFF_FFF0, 0, 0),
        (GPIOH, 0x0000_00CF, 0, 0),
    ] {
        let registers = [MODER, OSPEEDR, PUPDR].map(|offset| read(&mut mcu, port + offset));
        assert_eq!(registers, [moder, ospeedr, pupdr], "{port:#010X}");
    }
}

/// Section 13.3.1: "PA15: JTDI in pull-up", "PA14: JTCK/SWCLK in pull-down",
/// "PA13: JTMS/SWDIO in pull-up" and "PB4: NJTRST in pull-up".
#[test]
fn the_debug_pins_have_pulls_from_reset() {
    let mcu = chip();
    for (pad, level) in
        [("PA15", Level::High), ("PA14", Level::Low), ("PA13", Level::High), ("PB4", Level::High)]
    {
        assert_eq!(mcu.nets().level(mcu.pad(pad).unwrap()), level, "{pad}");
    }
}

/// Section 13.4.1: MODER's 01 makes a pin an output, and section 13.4.7: BSRR
/// sets it and resets it. BRR of section 13.4.11 resets it too.
#[test]
fn a_port_drives_its_pins() {
    let mut mcu = with_ports();
    let pa5 = mcu.pad("PA5").unwrap();
    write(&mut mcu, GPIOA, 0xABFF_F7FF).unwrap();
    for (offset, value, level) in [
        (BSRR, 1 << 5, Level::High),
        (BSRR, 1 << 21, Level::Low),
        (BSRR, 1 << 5, Level::High),
        (BRR, 1 << 5, Level::Low),
    ] {
        write(&mut mcu, GPIOA + offset, value).unwrap();
        assert_eq!(mcu.nets().level(pa5), level);
    }
}

/// Section 13.4.2: OTYPER's 1 makes an output open drain, where section 13.3.1
/// has "only the low level is driven".
#[test]
fn an_open_drain_output_drives_the_low_level_only() {
    let mut mcu = with_ports();
    let pa5 = mcu.pad("PA5").unwrap();
    write(&mut mcu, GPIOA + OTYPER, 1 << 5).unwrap();
    write(&mut mcu, GPIOA, 0xABFF_F7FF).unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Low);
    write(&mut mcu, GPIOA + BSRR, 1 << 5).unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Floating);
}

/// Section 13.4.1: MODER's 00 makes a pin an input, and section 13.4.5: IDR
/// reads its level. In analog mode, section 13.3.12: "Read access to the input
/// data register gets the value 0".
#[test]
fn a_port_reads_its_pins_once_they_are_inputs() {
    let mut mcu = with_ports();
    let button = driver_on(&mut mcu, "PC13");
    mcu.drive(button, Drive::High);
    assert_eq!(read(&mut mcu, GPIOC + IDR), 0);
    write(&mut mcu, GPIOC, 0xF3FF_FFFF).unwrap();
    for (drive, idr) in [(Drive::High, 1 << 13), (Drive::Low, 0)] {
        mcu.drive(button, drive);
        assert_eq!(read(&mut mcu, GPIOC + IDR), idr);
    }
}

/// Section 13.4.13: "When the system is not secure (TZEN = 0), this register
/// is RAZ/WI".
#[test]
fn seccfgr_reads_0_and_ignores_writes_without_trustzone() {
    let mut mcu = with_ports();
    for port in [GPIOA, GPIOG, GPIOH] {
        assert_eq!(read(&mut mcu, port + SECCFGR), 0);
        write(&mut mcu, port + SECCFGR, 0xFFFF).unwrap();
        assert_eq!(read(&mut mcu, port + SECCFGR), 0);
    }
}

/// Section 13.4.12: HSLVR resets to 0. Setting a bit "may be destructive" with
/// the supply above 2.7 V, and is active only with a user option bit set.
#[test]
fn what_a_port_does_not_model_is_refused() {
    let mut mcu = with_ports();
    assert_eq!(read(&mut mcu, GPIOA + HSLVR), 0);
    write(&mut mcu, GPIOA + HSLVR, 0).unwrap();
    for (offset, what) in [
        (HSLVR, "the high-speed low-voltage mode of a pin (GPIO HSLVR)"),
        (LCKR, "locking the GPIO configuration (LCKR)"),
    ] {
        assert_eq!(write(&mut mcu, GPIOA + offset, 1), refusal_of("GPIOA", what));
    }
}

/// Section 11.8.30: AHB2ENR1 clocks the ports, and none after reset.
#[test]
fn a_port_needs_its_clock() {
    let mut mcu = chip();
    let off = "a GPIO port with its clock disabled in RCC";
    assert_eq!(mcu.read(GPIOC, Size::Word), refusal_of("GPIOC", off));
    enable(&mut mcu, 1 << 2);
    assert_eq!(read(&mut mcu, GPIOC), 0xFFFF_FFFF);
    assert_eq!(mcu.read(GPIOA, Size::Word), refusal_of("GPIOA", off));
}

/// DS14216 rev 5 table 29: EVENTOUT is AF15 of PC13. It has no model, so that
/// its level is unknown.
#[test]
fn a_pin_on_an_output_without_a_model_has_an_unknown_level() {
    let mut mcu = with_ports();
    write(&mut mcu, GPIOC + AFRH, 0xF << 20).unwrap();
    write(&mut mcu, GPIOC, 0xFBFF_FFFF).unwrap();
    assert_eq!(mcu.nets().level(mcu.pad("PC13").unwrap()), Level::Unknown);
}
