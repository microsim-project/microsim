//! Tests of the PY32F031's SPI interfaces against the PY32F031 Reference Manual
//! V0.6 ("RM") and Datasheet V1.1 ("DS"). SPI1 is on PA4 to PA7 in AF0 (DS
//! table 3-3). What they share with the PY32F040's is tested there.

use super::f040::{chip_of, controller_on, drive, looped_on, send, target_on, wait};
use super::*;
use crate::py32f031;
use crate::spi::i2s::{CONTROLLER as I2S_CONTROLLER, I2SE, I2SMOD};
use crate::testing::Bench;

const SPI2: u32 = 0x4000_3800;

fn chip() -> Bench {
    chip_of(py32f031::device())
}

/// The chip with SPI2, on PB6 (MISO, AF3), PB7 (MOSI, AF1) and PB8 (SCK, AF1):
/// DS table 3-4.
fn chip2() -> Bench {
    let mut b = Bench::with(Config::new(py32f031::device()), SPI2);
    b.or(RCC_IOPENR, 0b11).or(0x4002_103C, 1 << 14);
    b
}

/// Run HCLK from the PLL, which `pllcfgr` has double or triple the HSI's 24
/// MHz: RM sections 4.7.1, 8.6.2 and 8.6.4.
fn from_pll(b: &mut Bench, pllcfgr: u32) {
    let hsi = b.mcu.read(0x1FFF_0F10, Size::Word).unwrap();
    for (address, value) in [
        (0x4002_1004, 0x0100_0000 | hsi), // RCC_ICSCR
        (0x4002_2000, 0x702),             // FLASH_ACR: LATENCY
        (0x4002_100C, pllcfgr),           // RCC_PLLCFGR
        (0x4002_1000, 1 << 24 | 1 << 8),  // RCC_CR: PLLON and HSION
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    let ready = b.mcu.now() + Time::from_us(100);
    b.mcu.advance_to(ready).unwrap();
    b.mcu.write(0x4002_1008, Size::Word, 2).unwrap(); // RCC_CFGR: the PLL
}

/// RM section 29.5.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = chip();
    // SPI_DR has nothing to read.
    for register in F031_REGISTERS.iter().filter(|register| register.name != "DR") {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 29.5.2: SPI_CR2 has bits 7:4 and 2:0. The others are reserved, of
/// which 10:8 are set after reset. Puya's SVD resets them to 0.
/// The model takes either, and has them read 1.
#[test]
fn the_reserved_bits_of_cr2_that_reset_sets_may_be_cleared() {
    let mut b = chip();
    for value in [0, 0x700] {
        assert_eq!(b.set(reg::CR2, value | TXDMAEN).read(reg::CR2), 0x700 | TXDMAEN);
    }
    for bit in (11..16).chain([3]) {
        assert!(chip().refused(reg::CR2, 1 << bit).contains("reserved"), "bit {bit}");
    }
}

/// DS table 5-41: fSCK is 24 MHz at most for "Simultaneous transmit and
/// receive", and 36 MHz for "Transmit only or receive only". PCLK is 48 or 72
/// MHz.
#[test]
fn sck_is_faster_in_one_direction() {
    for (pllcfgr, cr1, fine) in [
        (0b0000, 0, true),
        (0b0100, 0, false),
        (0b0100, RXONLY, true),
        (0b0100, BIDIMODE | BIDIOE, true),
        (0b0100, BIDIMODE, true),
    ] {
        let mut b = controller_on(chip());
        if cr1 & BIDIMODE != 0 && cr1 & BIDIOE == 0 {
            drive(&mut b, "PA7", Drive::High);
        }
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        from_pll(&mut b, pllcfgr);
        b.set(reg::CR1, MSTR | SSM | SSI | cr1).set(reg::CR1, MSTR | SSM | SSI | SPE | cr1);
        if cr1 & RXONLY == 0 && (cr1 & BIDIMODE == 0 || cr1 & BIDIOE != 0) {
            send(&mut b, Size::Byte, 1);
        }
        wait(&mut b, 1, 8);
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.is_empty(), fine, "{pllcfgr:#b} {cr1:#x}: {findings:?}");
    }
}

/// RM section 29.2.1: "Slave mode frequency (Max fPCLK/4)".
#[test]
fn a_target_takes_an_sck_of_pclk_over_4() {
    for (half, fine) in [(2, true), (1, false)] {
        let mut b = target_on(chip(), RXONLY, half, 1);
        b.at(290);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xFF));
        assert_eq!(b.mcu.sim.findings().is_empty(), fine, "SCK is PCLK / {}", 2 * half);
    }
}

/// RM chapter 29: "The SPI1 module includes I2S and SPI CRC functions". F4h is
/// the check value of CRC-8/SMBUS, which has the polynomial 7 of section
/// 29.5.5.
#[test]
fn spi1_has_the_crc() {
    let cr1 = CONTROLLER | CRCEN;
    let mut b = looped_on(chip());
    b.set(reg::CR1, cr1).set(reg::CR1, cr1 | SPE);
    for byte in b"123456789" {
        send(&mut b, Size::Byte, u32::from(*byte));
        wait(&mut b, 1, 8);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(u32::from(*byte)));
    }
    assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0xF4, 0xF4));
}

/// The same, for I2S. RM section 29.5.9: SPI_I2SPR is 0 after reset, and an
/// I2SDIV of 0 and 1 "is prohibited", so a controller sets it first.
#[test]
fn spi1_has_i2s_mode() {
    let words = [0x8EAA, 0x3355];
    let mut b = chip();
    assert!(b.refused(reg::I2SCFGR, I2SMOD | I2S_CONTROLLER | I2SE).contains("I2S"));
    let mut b = chip();
    b.set(reg::I2SPR, 2).at(10);
    i2s::enable(&mut b, SPI1, I2S_CONTROLLER);
    i2s::send(&mut b, &words);
    assert!(i2s::at_rises(&b, "PA7", 10).contains(&i2s::digits(&words)));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// RM chapter 29: "the SPI2 module does not include I2S and SPI CRC functions."
/// Its registers for them read 0. They take a 0, as Puya's HAL clears I2SMOD on
/// every SPI (`HAL_SPI_Init`), and nothing else.
#[test]
fn spi2_has_no_crc_and_no_i2s_mode() {
    for offset in (reg::CRCPR..=reg::I2SPR).step_by(4) {
        let mut b = chip2();
        assert_eq!(b.set(offset, 0).read(offset), 0, "{offset:#x}");
        assert!(b.refused(offset, 1).contains("SPI2"), "{offset:#x}");
    }
    assert!(chip2().refused(reg::CR1, CRCEN).contains("reserved"));
}

/// RM section 29.3.9.4, with the requests of section 10.1.3 and the interrupts
/// of section 12.1.3.
#[test]
fn the_dma_and_the_interrupts_serve_both_interfaces() {
    const GPIOB: u32 = 0x5000_0400;
    for (mut b, base, miso, mosi, [rx, tx], irq) in
        [(chip(), SPI1, "PA6", "PA7", [2, 1], 25), (chip2(), SPI2, "PB6", "PB7", [4, 3], 26)]
    {
        b.or(RCC_APBENR2, 1).or(RCC_AHBENR, 1);
        let moder = b.mcu.read(GPIOB, Size::Word).unwrap() & !(0b11_1111 << 12);
        for (address, value) in [
            (GPIOB + 0x20, 0x13 << 24), // AFRL
            (GPIOB + 0x24, 1),          // AFRH
            (GPIOB, moder | 0b10_1010 << 12),
            (0x4001_0008, rx | tx << 8), // SYSCFG_CFGR3: channels 1 and 2
            (0x2000_0100, 0x4433_2211),
            (0x2000_0200, 0),
            (0x4002_000C, 4), // DMA channel 1: four bytes from SPI_DR
            (0x4002_0010, base + reg::DR),
            (0x4002_0014, 0x2000_0200),
            (0x4002_0008, 1 << 7 | 1),
            (0x4002_0020, 4), // channel 2: four bytes to it
            (0x4002_0024, base + reg::DR),
            (0x4002_0028, 0x2000_0100),
            (0x4002_001C, 1 << 7 | 1 << 4 | 1),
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
