//! Tests of the PY32F032's SPI interfaces against the PY32F032 Reference Manual
//! (Chinese) V0.3 ("RM") and Datasheet V0.11 ("DS"). SPI1 is on PA4 to PA7 in
//! AF0. What they share with the PY32F040's is tested there.

use super::f040::{chip_of, controller_on, drive, looped_on, send, target_on, wait};
use super::*;
use crate::py32f032;
use crate::spi::i2s::{CONTROLLER as I2S_CONTROLLER, I2SE, I2SMOD};
use crate::testing::Bench;

const SPI2: u32 = 0x4000_3800;

fn chip() -> Bench {
    chip_of(py32f032::device())
}

/// The chip with SPI2, on PB6 (MISO, AF3), PB7 (MOSI, AF1) and PB8 (SCK, AF1).
fn chip2() -> Bench {
    let mut b = Bench::with(Config::new(py32f032::device()), SPI2);
    b.or(RCC_IOPENR, 0b11).or(0x4002_103C, 1 << 14);
    b
}

/// Run HCLK at 72 MHz, from the PLL, which multiplies the HSI's 8 MHz by 9: RM
/// section 8.7.4.
fn from_pll(b: &mut Bench) {
    for (address, value) in [
        (0x4002_2000, 2),                // FLASH_ACR: LATENCY
        (0x4002_100C, (9 - 2) << 2),     // RCC_PLLCFGR: PLLMUL
        (0x4002_1000, 1 << 24 | 1 << 8), // RCC_CR: PLLON and HSION
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    let ready = b.mcu.now() + Time::from_us(100);
    b.mcu.advance_to(ready).unwrap();
    b.mcu.write(0x4002_1008, Size::Word, 2).unwrap(); // RCC_CFGR: the PLL
}

/// RM section 30.5.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = chip();
    // SPI_DR has nothing to read.
    for register in F032_REGISTERS.iter().filter(|register| register.name != "DR") {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 30.5.2: SPI_CR2 has bits 15, 7:4 and 2:0, and the others are
/// reserved. FRF, bit 15, selects TI mode, which the model does not have.
#[test]
fn cr2_has_frf_and_no_reserved_bits() {
    let bits = TXEIE | RXNEIE | ERRIE | SSOE | TXDMAEN | RXDMAEN;
    assert_eq!(chip().set(reg::CR2, bits | CLRTXFIFO).read(reg::CR2), bits);
    for bit in (8..15).chain([3]) {
        assert!(chip().refused(reg::CR2, 1 << bit).contains("reserved"), "bit {bit}");
    }
    assert!(chip().refused(reg::CR2, 1 << 15).contains("the SPI's TI mode (SPI_CR2 FRF)"));
}

/// DS table 5-41: fSCK is 36 MHz at most in master mode. PCLK is 72 MHz, and
/// BR 000 halves it. RM section 30.5.1.
#[test]
fn a_controllers_sck_may_be_36_mhz() {
    let mut b = controller_on(chip());
    from_pll(&mut b);
    b.set(reg::CR1, MSTR | SSM | SSI).set(reg::CR1, MSTR | SSM | SSI | SPE);
    send(&mut b, Size::Byte, 1);
    wait(&mut b, 1, 8);
    assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xFF));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// DS table 5-41: a target's fSCK is 24 MHz at most, for which note 2 needs a
/// PCLK of 48 MHz or more: half of it.
#[test]
fn a_target_takes_an_sck_of_pclk_over_2() {
    let mut b = target_on(chip(), RXONLY, 1, 1);
    b.at(290);
    assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xFF));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// DS table 5-41: tdis(SO) is at least 2.5 Tpclk.
#[test]
fn a_target_releases_miso_three_cycles_after_nss() {
    let mut b = chip();
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, moder & !(3 << 8) | 2 << 8).unwrap();
    let nss = drive(&mut b, "PA4", Drive::Low);
    drive(&mut b, "PA5", Drive::Low);
    drive(&mut b, "PA7", Drive::Low);
    b.at(50).set(reg::CR1, SPE);
    send(&mut b, Size::Byte, 0x80);
    let miso = b.mcu.pad("PA6").unwrap();
    assert_eq!(b.at(100).mcu.nets().level(miso), Level::High);
    b.mcu.drive(nss, Drive::High);
    assert_eq!(b.at(102).mcu.nets().level(miso), Level::High);
    assert_eq!(b.at(104).mcu.nets().level(miso), Level::Floating);
}

/// RM chapter 30 has the CRC on SPI1, and section 30.2.1 among the features of
/// the SPI, and does not say that SPI2 lacks it. F4h is the check value of
/// CRC-8/SMBUS, which has the polynomial 7 of section 30.5.5.
#[test]
fn both_interfaces_have_the_crc() {
    let cr1 = CONTROLLER | CRCEN;
    let mut b = looped_on(chip());
    b.set(reg::CR1, cr1).set(reg::CR1, cr1 | SPE);
    for byte in b"123456789" {
        send(&mut b, Size::Byte, u32::from(*byte));
        wait(&mut b, 1, 8);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(u32::from(*byte)));
    }
    assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0xF4, 0xF4));
    let mut b = chip2();
    assert_eq!(b.read(reg::CRCPR), 7);
    assert_eq!(b.set(reg::CR1, CRCEN).read(reg::CR1), CRCEN);
}

/// The same chapter, for I2S on SPI1.
#[test]
fn spi1_has_i2s_mode() {
    let words = [0x8EAA, 0x3355];
    let mut b = chip();
    b.at(10);
    i2s::enable(&mut b, SPI1, I2S_CONTROLLER);
    i2s::send(&mut b, &words);
    assert!(i2s::at_rises(&b, "PA7", 10).contains(&i2s::digits(&words)));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// RM chapter 30: SPI2 "does not support I2S". Its registers for that read 0.
/// They take a 0, as Puya's HAL clears I2SMOD on every SPI (`HAL_SPI_Init`),
/// and nothing else.
#[test]
fn spi2_has_no_i2s_mode() {
    for offset in [reg::I2SCFGR, reg::I2SPR] {
        let mut b = chip2();
        assert_eq!(b.set(offset, 0).read(offset), 0, "{offset:#x}");
        assert!(b.refused(offset, I2SMOD | I2SE).contains("SPI2"), "{offset:#x}");
    }
}

/// RM section 30.3.9.4, with the requests of section 10.1.3 and the interrupts
/// of section 12.1.3.
#[test]
fn the_dma_and_the_interrupts_serve_both_interfaces() {
    const GPIOB: u32 = 0x5000_0400;
    const DIR: u32 = 1 << 5;
    const MINC: u32 = 1 << 10;
    for (mut b, base, miso, mosi, [rx, tx], irq) in
        [(chip(), SPI1, "PA6", "PA7", [3, 4], 25), (chip2(), SPI2, "PB6", "PB7", [5, 6], 26)]
    {
        b.or(RCC_APBENR2, 1).or(RCC_AHBENR, 1);
        let moder = b.mcu.read(GPIOB, Size::Word).unwrap() & !(0b11_1111 << 12);
        for (address, value) in [
            (GPIOB + 0x20, 0x13 << 24), // AFRL
            (GPIOB + 0x24, 1),          // AFRH
            (GPIOB, moder | 0b10_1010 << 12),
            (0x4001_0008, 0x3F << 16 | rx | tx << 8), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x4433_2211),
            (0x2000_0200, 0),
            (0x4002_000C, 4), // DMA channel 1: four bytes from SPI_DR
            (0x4002_0010, base + reg::DR),
            (0x4002_0014, 0x2000_0200),
            (0x4002_0008, MINC),
            (0x4002_0008, MINC | 1),
            (0x4002_0020, 4), // channel 2: four bytes to it
            (0x4002_0024, base + reg::DR),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, MINC | DIR),
            (0x4002_001C, MINC | DIR | 1),
        ] {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        drive(&mut b, miso, Drive::High);
        b.set(reg::CR2, RXDMAEN | TXDMAEN).set(reg::CR1, CONTROLLER | SPE);
        wait(&mut b, 4, 8);
        assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0xFFFF_FFFF));
        let mosi = b.mcu.pad(mosi).unwrap();
        assert_eq!(b.mcu.nets().level(mosi), Level::Low, "the last bit of 44h");
        assert!(!b.requests(irq));
        b.set(reg::CR2, TXEIE);
        let next = b.mcu.cycles() + 1;
        assert!(b.at(next).requests(irq));
    }
}
