//! Tests of the PY32F002B's SPI interface against the PY32F002B Reference
//! Manual V1.0 ("RM"). SCK is on PB0, MISO on PA1 and MOSI on PA0, all AF0
//! (PY32F002B Datasheet V1.8 tables 3-4 and 3-5). What it shares with the
//! PY32F030's is tested there.

use super::*;
use crate::py32f002b;
use crate::testing::Bench;

const GPIOB: u32 = 0x5000_0400;

/// The chip with SPI1 on its pins, and MISO held high from outside.
fn chip() -> Bench {
    let mut b = Bench::with(Config::new(py32f002b::device()), SPI1);
    b.or(RCC_IOPENR, 0b11).or(RCC_APBENR2, 1 << 12);
    for (port, pins) in [(GPIOA, 0b1111), (GPIOB, 0b11)] {
        let moder = b.mcu.read(port, Size::Word).unwrap();
        b.mcu.write(port, Size::Word, moder & !pins | 0b1010 & pins).unwrap();
    }
    let miso = b.mcu.pad("PA1").unwrap();
    let outside = b.mcu.sim.add_component("outside", None);
    b.mcu.sim.set_rails(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().add_driver(miso, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, Drive::High);
    b
}

/// Run until RXNE is set, and give the cycles that took.
fn received(b: &mut Bench) -> u64 {
    let start = b.mcu.cycles();
    while b.read(reg::SR) & RXNE == 0 {
        let next = b.mcu.cycles() + 1;
        assert!(next < start + 10_000, "SPI_SR is {:#x}", b.read(reg::SR));
        b.at(next);
    }
    b.mcu.cycles() - start
}

/// The bits that went out on MOSI since `cycle`, by the rising edges of SCK.
fn sent(b: &Bench, cycle: u64) -> Vec<u8> {
    let (nets, clock) = (b.mcu.nets(), b.mcu.chip.clock());
    let [sck, mosi] = ["PB0", "PA0"].map(|pin| b.mcu.pad(pin).unwrap());
    let from = clock.time_of_edge(cycle);
    let rises = nets.history(sck).iter().filter(|&&(at, to)| at > from && to == Level::High);
    rises.map(|&(at, _)| u8::from(nets.level_at(mosi, at) == Level::High)).collect()
}

/// RM section 21.4.1, DFF: "0: Send/receive using 8-bit data frame format", "1:
/// Send/receive using 16-bit data frame format". RXNE comes with one frame of
/// either, as SPI_CR2 has no FRXTH (section 21.4.2).
///
/// Section 21.3.6.2 has DS in SPI_CR2 select the size, but the register map of
/// section 21.4.5 reserves it. Puya's header agrees with the map.
#[test]
fn dff_makes_a_frame_16_bits_and_rxne_takes_one_frame() {
    for (dff, size, value, bits) in [(0, Size::Byte, 0xA5, 8), (DFF, Size::Half, 0xA53C, 16)] {
        let mut b = chip();
        b.set(reg::CR1, CONTROLLER | dff | SPE).at(100);
        b.mcu.write(SPI1 + reg::DR, size, value).unwrap();
        // The frame starts a cycle after the write.
        assert_eq!(received(&mut b), 1 + 2 * HALF * bits, "{bits} bits");
        let expected: Vec<u8> = (0..bits).rev().map(|bit| (value >> bit & 1) as u8).collect();
        assert_eq!(sent(&b, 100), expected);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, size), Ok((1 << bits) - 1));
        assert_eq!(b.read(reg::SR) & RXNE, 0);
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// RM section 21.4.1, DFF: "This bit can only be written if SPI disables
/// (SPE=0), otherwise an error occurs."
#[test]
fn dff_can_change_only_with_the_interface_off() {
    let mut b = chip();
    b.set(reg::CR1, CONTROLLER | SPE);
    assert!(b.refused(reg::CR1, CONTROLLER | SPE | DFF).contains("changing DFF"));
    b.set(reg::CR1, CONTROLLER).set(reg::CR1, CONTROLLER | DFF);
    assert_eq!(b.read(reg::CR1), CONTROLLER | DFF);
}

/// RM section 21.4.2: SPI_CR2 has SLVFM, TXEIE, RXNEIE, ERRIE and SSOE.
#[test]
fn cr2_has_no_bits_for_the_dma_the_frame_and_the_threshold() {
    let bits = SLVFM | TXEIE | RXNEIE | ERRIE | SSOE;
    assert_eq!(chip().set(reg::CR2, bits).read(reg::CR2), bits);
    for bit in (0..16).map(|bit| 1 << bit).filter(|bit| bits & bit == 0) {
        assert!(chip().refused(reg::CR2, bit).contains("this chip lacks"), "{bit:#x}");
    }
}
