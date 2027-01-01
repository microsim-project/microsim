//! Tests of the CH32V003 against its Reference Manual V1.9 ("RM") and its
//! Datasheet V1.8 ("DS").

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use super::*;
use crate::testing::*;

/// DS table 1-1: every part has 16 KB of flash and 2 KB of SRAM. RM figure 1-2:
/// they are at 0x0800_0000 and 0x2000_0000.
#[test]
fn every_part_can_be_built_and_has_16_kb_of_flash_and_2_kb_of_sram() {
    let chip = v003::ch32v003().unwrap();
    assert_eq!(chip.parts.len(), 4);
    for listed in chip.parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let expected = ((0x0800_0000, 16 << 10), (0x2000_0000, 2 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {:?}", listed.name, built.err());
    }
}

/// RM figure 1-2: the flash is at address 0 too.
#[test]
fn the_flash_is_at_address_0_too() {
    let mut mcu = chip();
    let word = read(&mut mcu, 0x0800_0000);
    assert_eq!((word, read(&mut mcu, 0)), (0x13, 0x13));
}

/// RM sections 15.2.1 and 15.2.2: the size of the flash in Kbytes and the
/// unique ID can be read as bytes, half-words and words.
#[test]
fn the_electronic_signature_can_be_read_at_every_width() {
    let mut mcu = chip_of(Config::new(device()).unique_id(b"0123456789AB").unwrap());
    assert_eq!(mcu.read(0x1FFF_F7E0, Size::Half).unwrap(), 16);
    assert_eq!(mcu.read(0x1FFF_F7E8, Size::Byte).unwrap(), 0x30);
    assert_eq!(mcu.read(0x1FFF_F7EA, Size::Half).unwrap(), 0x3332);
    assert_eq!(read(&mut mcu, 0x1FFF_F7F0), u32::from_le_bytes(*b"89AB"));
}

/// DBGMCU_GetCHIPID in WCH's SDK lists them. The other vendor's bytes have no
/// model.
#[test]
fn each_part_has_its_chip_id() {
    for (name, id) in [
        ("CH32V003F4P6", 0x0030_0500),
        ("CH32V003F4U6", 0x0031_0500),
        ("CH32V003A4M6", 0x0032_0500),
        ("CH32V003J4M6", 0x0033_0500),
    ] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mut mcu = chip_of(Config::new(device));
        assert_eq!(read(&mut mcu, 0x1FFF_F7C4), id, "{name}");
        for addr in [0x1FFF_F7C0, 0x1FFF_F7C8, 0x1FFF_F7DC] {
            assert!(mcu.read(addr, Size::Word).is_err(), "{addr:#x}");
        }
    }
}

/// Every peripheral of the description has a model, and a register that it
/// lacks is refused.
#[test]
fn every_peripheral_has_a_model_and_other_registers_are_refused_by_name() {
    for peripheral in v003::ch32v003().unwrap().peripherals {
        assert!((v003::FAMILY.model)(&peripheral.kind).is_some(), "{}", peripheral.name);
    }
    let mut mcu = chip();
    refused(&mut mcu, 0x4002_3804, 0, "EXTEN");
    let fault = mcu.read(0x4002_3804, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("EXTEN"), "{fault}");
}

/// RM section 16.3.1, and figure 1-2: the boot loader is above the flash.
#[test]
fn a_wrong_latency_and_the_boot_loader_are_refused_by_name() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, FLASH_ACTLR), 0);
    refused(&mut mcu, FLASH_ACTLR, 2, "LATENCY");
    refused(&mut mcu, FLASH_ACTLR, 1 << 2, "reserved bit in FLASH_ACTLR");
    let fault = mcu.read(0x1FFF_F000, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("boot loader"), "{fault}");
}

/// RM section 3.2.2: a low level at NRST resets the chip. RM table 16-4: PD7 is
/// not NRST if RST_MODE is 11.
#[test]
fn a_low_level_at_pd7_resets_the_chip_if_it_is_nrst() {
    for (rst_mode, resets) in [(0b00, true), (0b01, true), (0b10, true), (0b11, false)] {
        let mut mcu = chip_of(Config::new(device()).option("RST_MODE", rst_mode));
        let driver = bench(&mut mcu, "PD7");
        mcu.drive(driver, Drive::Low);
        wait(&mut mcu, Time::from_us(100));
        assert_eq!(mcu.chip.held_in_reset(), resets, "{rst_mode:02b}");
    }
}

/// DS table 3-4: the chip stays in reset for 300 µs after another reset than
/// the one at power-on, for which the table names no exception.
#[test]
fn an_internal_reset_holds_the_chip_for_300_us() {
    for cause in [Reset::Software, Reset::Watchdog, Reset::WindowWatchdog, Reset::LowPower] {
        let mut mcu = chip();
        mcu.reset(cause).unwrap();
        wait(&mut mcu, Time::from_us(299));
        assert!(mcu.chip.held_in_reset(), "{cause:?}");
        wait(&mut mcu, Time::from_us(2));
        assert!(!mcu.chip.held_in_reset(), "{cause:?}");
    }
}

/// DS table 3-4, and RM section 3.2.2: "Low signal on NRST pin (external
/// reset)" is one of the other resets. The model counts from the rising edge.
#[test]
fn the_chip_stays_in_reset_for_300_us_after_nrst_rises() {
    let mut mcu = chip_of(Config::new(device()).option("RST_MODE", 0b10));
    let driver = bench(&mut mcu, "PD7");
    mcu.drive(driver, Drive::Low);
    wait(&mut mcu, Time::from_us(100));
    mcu.drive(driver, Drive::HighZ);
    wait(&mut mcu, Time::from_us(299));
    assert!(mcu.chip.held_in_reset());
    // Another pulse counts anew.
    mcu.drive(driver, Drive::Low);
    wait(&mut mcu, Time::from_us(1));
    mcu.drive(driver, Drive::HighZ);
    wait(&mut mcu, Time::from_us(299));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_us(2));
    assert!(!mcu.chip.held_in_reset());
}

/// The time is a parameter of the chip.
#[test]
fn the_time_of_other_resets_can_be_set() {
    let time = Time::from_us(50);
    let config = Config::new(device()).param_force("tRSTTEMPO(other)", time).unwrap();
    let mut mcu = chip_of(config);
    mcu.reset(Reset::Software).unwrap();
    wait(&mut mcu, Time::from_us(49));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_us(2));
    assert!(!mcu.chip.held_in_reset());
}
