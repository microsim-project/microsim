//! Tests of the CH32V003 against its Reference Manual V1.9 ("RM") and its
//! Datasheet V1.8 ("DS").

use microsim_core::peripheral::Size;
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

/// Every peripheral that the description has and no model takes is on the bus.
#[test]
fn a_peripheral_without_a_model_is_refused_by_name() {
    let mut mcu = chip();
    for (address, name) in [
        (0x4000_0000, "TIM2"),
        (0x4000_2C00, "WWDG"),
        (0x4000_3000, "IWDG"),
        (0x4000_5400, "I2C1"),
        (0x4000_7000, "PWR"),
        (0x4001_0400, "EXTI"),
        (0x4001_2400, "ADC1"),
        (0x4001_2C00, "TIM1"),
        (0x4001_3000, "SPI1"),
        (0x4001_3800, "USART1"),
        (0x4002_0000, "DMA1"),
        (0x4002_3800, "EXTEN"),
    ] {
        refused(&mut mcu, address, 0, name);
        let fault = mcu.read(address, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(name), "{fault}");
    }
}

/// RM section 16.3: only FLASH_ACTLR has a model. RM figure 1-2: the option
/// bytes and the boot loader are above the flash.
#[test]
fn the_flashs_other_registers_and_areas_are_refused_by_name() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, FLASH_ACTLR), 0);
    refused(&mut mcu, FLASH_ACTLR, 2, "LATENCY");
    refused(&mut mcu, FLASH_ACTLR, 1 << 2, "reserved bit in FLASH_ACTLR");
    for (offset, name) in [(0x04, "KEYR"), (0x10, "CTLR"), (0x1C, "OBR"), (0x24, "MODEKEYR")] {
        refused(&mut mcu, FLASH_ACTLR + offset, 0, name);
    }
    for (address, text) in [(0x1FFF_F000, "boot loader"), (0x1FFF_F800, "option bytes")] {
        let fault = mcu.read(address, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(text), "{fault}");
    }
}

/// RM table 16-4: with IWDGSW clear the hardware starts the IWDG, which has no
/// model.
#[test]
fn options_without_a_model_are_refused() {
    for (option, value) in [("IWDGSW", 0), ("STANDYRST", 0)] {
        let built = Standalone::new(Config::new(device()).option(option, value));
        assert!(built.is_err(), "{option}");
    }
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
