//! Tests of the PY32F002B-C's SPI interface against the PY32F002B-C Reference
//! Manual V1.0 ("RM"). SCK is on PB0, MISO on PA1 and MOSI on PA0, all AF0
//! (PY32F002B-C Datasheet V1.1 table 3-4). What it shares with the PY32F002B's
//! is tested there.

use microsim_core::sim::net::DriverId;

use super::*;
use crate::py32f002b_c;
use crate::testing::Bench;

const GPIOB: u32 = 0x5000_0400;

/// The chip with SPI1 on its pins, and a driver on `pin` that holds it high.
fn chip_with(pin: &str) -> (Bench, DriverId) {
    let mut b = Bench::with(Config::new(py32f002b_c::device()), SPI1);
    b.or(RCC_IOPENR, 0b11).or(RCC_APBENR2, 1 << 12);
    for (port, pins) in [(GPIOA, 0b1111), (GPIOB, 0b11)] {
        let moder = b.mcu.read(port, Size::Word).unwrap();
        b.mcu.write(port, Size::Word, moder & !pins | 0b1010 & pins).unwrap();
    }
    let driver = drive(&mut b, pin, Drive::High);
    (b, driver)
}

/// A driver outside the chip on `pin`.
fn drive(b: &mut Bench, pin: &str, level: Drive) -> DriverId {
    let net = b.mcu.pad(pin).unwrap();
    let outside = b.mcu.sim.component_add("outside", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, level);
    driver
}

/// The chip as a controller, whose MISO is high.
fn chip() -> Bench {
    chip_with("PA1").0
}

fn send(b: &mut Bench, size: Size, value: u32) {
    b.mcu.write(SPI1 + reg::DR, size, value).unwrap();
}

/// Run for the time of `frames` frames of `bits` bits, and a bit more.
fn wait(b: &mut Bench, frames: u64, bits: u64) {
    let until = b.mcu.cycles() + frames * bits * 2 * HALF + 10;
    b.at(until);
}

/// RM section 21.4.2: SPI_CR2 has TXEIE, RXNEIE, ERRIE, CLRTXFIFO and SSOE, and
/// neither SLVFM nor DS.
#[test]
fn cr2_has_clrtxfifo_and_no_slvfm() {
    let bits = TXEIE | RXNEIE | ERRIE | SSOE;
    assert_eq!(chip().set(reg::CR2, bits | CLRTXFIFO).read(reg::CR2), bits);
    for bit in (0..16).map(|bit| 1 << bit).filter(|bit| (bits | CLRTXFIFO) & bit == 0) {
        assert!(chip().refused(reg::CR2, bit).contains("this chip lacks"), "{bit:#x}");
    }
}

/// RM section 21.4.2, CLRTXFIFO: "1: Clear TXFIFO", "Set by software and reset
/// by hardware". "This bit should be written only when SPI is disabled (SPE =
/// '0') for valid operation."
#[test]
fn clrtxfifo_empties_txfifo_while_the_interface_is_off() {
    let mut b = chip();
    b.set(reg::CR1, CONTROLLER);
    send(&mut b, Size::Byte, 0x12);
    send(&mut b, Size::Byte, 0x34);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), 1 << 11);
    b.set(reg::CR2, CLRTXFIFO);
    assert_eq!((b.read(reg::CR2), b.read(reg::SR)), (0, TXE));
    b.set(reg::CR1, CONTROLLER | SPE);
    wait(&mut b, 2, 8);
    assert_eq!(b.read(reg::SR), TXE, "nothing was sent");
    assert!(b.refused(reg::CR2, CLRTXFIFO).contains("CLRTXFIFO while SPE is set"));
}

/// RM section 21.2: "Two embedded Rx and Tx FIFOs with a depth of 2 and a width
/// of 16 bits (8 bits width when the data frame is set to 8 bits)". Section
/// 21.3.9.1: "RXFIFO can store up to two data frames", and TXE is set "when the
/// TXFIFO level is less than or equal to half of its capacity".
///
/// The same section has "32-bit embedded FIFOs", which would hold four frames
/// of 8 bits, as the PY32F002B's do.
#[test]
fn a_fifo_holds_two_frames() {
    for (dff, size, bits) in [(0, Size::Byte, 8), (DFF, Size::Half, 16)] {
        let mut b = chip();
        b.set(reg::CR1, CONTROLLER | dff);
        assert_eq!(b.read(reg::SR) & (TXE | FTLVL), TXE);
        send(&mut b, size, 1);
        assert_eq!(b.read(reg::SR) & (TXE | FTLVL), TXE | 1 << 11);
        send(&mut b, size, 2);
        assert_eq!(b.read(reg::SR) & (TXE | FTLVL), 1 << 11);
        let full = b.mcu.write(SPI1 + reg::DR, size, 3).unwrap_err().to_string();
        assert!(full.contains("TXFIFO full"), "{full}");
        b.set(reg::CR1, CONTROLLER | dff | SPE);
        wait(&mut b, 2, bits);
        assert_eq!(b.read(reg::SR), TXE | RXNE | 1 << 9, "{bits} bits");
        // A third is lost.
        send(&mut b, size, 3);
        wait(&mut b, 1, bits);
        assert_eq!(b.read(reg::SR) & OVR, OVR, "{bits} bits");
        for _ in 0..2 {
            assert_eq!(b.read(reg::SR) & RXNE, RXNE);
            assert_eq!(b.mcu.read(SPI1 + reg::DR, size), Ok((1 << bits) - 1));
        }
        assert_eq!(b.read(reg::SR) & (RXNE | FRLVL), 0);
    }
}

/// RM section 21.3.9.4: with frames of 8 bits, "Two data frames are sent after
/// the single 16-bit access the SPI_DR register". They fit only in an empty
/// TXFIFO.
#[test]
fn a_half_word_packs_two_frames_into_an_empty_txfifo() {
    let mut b = chip();
    b.set(reg::CR1, CONTROLLER);
    send(&mut b, Size::Half, 0x040A);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), 1 << 11);
    b.set(reg::CR2, CLRTXFIFO);
    send(&mut b, Size::Byte, 0x0A);
    let text = b.mcu.write(SPI1 + reg::DR, Size::Half, 0x040A).unwrap_err().to_string();
    assert!(text.contains("room for one in TXFIFO"), "{text}");
}

/// RM section 21.4.1, BR: "In slave mode, the fastest baud rate only supports
/// fPCLK/8."
#[test]
fn a_target_takes_an_sck_of_pclk_over_8_at_most() {
    for (half, fine) in [(4, true), (3, false)] {
        // MISO, PA1, is the target's to drive.
        let (mut b, mosi) = chip_with("PA0");
        let sck = drive(&mut b, "PB0", Drive::Low);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.at(100).set(reg::CR1, RXONLY | SSM | SPE);
        for bit in 0..8 {
            for (edge, level) in [(1, Drive::High), (2, Drive::Low)] {
                let time = b.mcu.time_of_cycle(200 + half * (2 * bit + edge));
                b.mcu.driver_schedule(sck, level, time);
            }
        }
        let _ = mosi;
        b.at(300);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xFF));
        assert_eq!(b.mcu.sim.findings().is_empty(), fine, "SCK is PCLK / {}", 2 * half);
    }
}
