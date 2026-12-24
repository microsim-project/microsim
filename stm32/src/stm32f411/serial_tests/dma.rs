//! Tests of the USARTs, the SPIs and the I2Cs with the DMA, on every stream
//! that RM0383 rev 4 tables 27 and 28 give them.
//!
//! PCLK1 and PCLK2 are the HSI's 16 MHz. The DMA moves bytes to and from the
//! data registers, as ST's HAL has it.

use microsim_core::pin::{In, Out};
use microsim_core::sim::Time;
use microsim_core::sim::net::Electrical;
use microsim_parts::buffer::{Timing, buffer};

use super::i2c::{Bus, I2C1, I2C1_PINS, I2C2, I2C2_PINS, I2C3, I2C3_PINS, READ, WRITE};
use super::*;
use crate::dma::f4::{DMDIS, EN, FEIF, FLAGS_AT, HTIF, MINC, TCIF, TO_PERIPHERAL, reg as dma};
use crate::i2c::f4::{self as i2c, reg as i2c_reg};
use crate::spi::f4::{self as spi, reg as spi_reg};
use crate::usart::f4::{self as usart, reg as usart_reg};

/// RM0383 rev 4 table 1.
const DMA1: u32 = 0x4002_6000;
const DMA2: u32 = 0x4002_6400;

const SOURCE: u32 = 0x2000_0400;
const DESTINATION: u32 = 0x2000_0800;

/// A stream and the channel that it serves a request on.
type Stream = (u32, u32);

/// PSIZE and MSIZE of 16 bits.
const HALVES: u32 = 1 << 11 | 1 << 13;

/// The chip with GPIOA to GPIOE, the DMAs and every peripheral of a serial
/// interface clocked: sections 6.3.9, 6.3.11 and 6.3.12.
fn clocked() -> Standalone {
    let mut mcu = sleeping();
    clock_dma(&mut mcu);
    write(&mut mcu, RCC + 0x40, 0b11 << 14 | 1 << 17);
    write(&mut mcu, RCC_APB2ENR, 1 << 20 | 0b11 << 12 | 0b11 << 4);
    mcu
}

fn clock_dma(mcu: &mut Standalone) {
    write(mcu, RCC_AHB1ENR, 0x1F | 0b11 << 21);
}

/// Set a stream of `dma` up between `par` and `memory`, with `cr`, and enable
/// it.
fn stream(
    mcu: &mut Standalone,
    base: u32,
    (x, channel): Stream,
    [par, memory, count]: [u32; 3],
    cr: u32,
) {
    let at = base + dma::STRIDE * x;
    write(mcu, at + dma::PAR, par);
    write(mcu, at + dma::M0AR, memory);
    write(mcu, at + dma::NDTR, count);
    write(mcu, at + dma::CR, channel << 25 | MINC | cr | EN);
}

/// The flags of stream `x`, as those of stream 0.
fn flags(mcu: &mut Standalone, base: u32, x: u32) -> u32 {
    let register = if x < 4 { dma::LISR } else { dma::HISR };
    read(mcu, base + register) >> FLAGS_AT[x as usize % 4] & 0x3F
}

/// Wait for stream `x` to be done, `cycles` at most.
#[track_caller]
fn done(mcu: &mut Standalone, base: u32, x: u32, cycles: u64) {
    let end = mcu.cycles() + cycles;
    while flags(mcu, base, x) & TCIF == 0 {
        assert!(mcu.cycles() < end, "stream {x} is not done");
        wait(mcu, 1);
    }
}

fn fill(mcu: &mut Standalone, bytes: &[u8]) {
    for (i, &byte) in (0..).zip(bytes) {
        mcu.write(SOURCE + i, Size::Byte, byte.into()).unwrap();
    }
}

fn received(mcu: &mut Standalone, count: u32) -> Vec<u8> {
    (0..count).map(|i| mcu.read(DESTINATION + i, Size::Byte).unwrap() as u8).collect()
}

/// Wire the pin `from` to `to`.
fn wire(mcu: &mut Standalone, from: &str, to: &str) {
    let [from, to] = [from, to].map(|pin| mcu.pad(pin).unwrap());
    let component = mcu.sim.add_component("wire", None);
    mcu.sim.set_rails(component, mcu.rails);
    let mut bench = mcu.sim.build(component);
    let from = In::new(&bench, from);
    let to = Out::delayed(&mut bench, to, Time::ZERO, Electrical::PLACEHOLDER);
    buffer(
        &mut bench,
        from,
        [],
        |_| Some(true),
        to,
        Timing::same(Time::ZERO, Time::ZERO, Time::ZERO),
    );
}

/// The DMA sends a block through each USART and takes it from its receiver.
///
/// RM0383 rev 4 section 19.3.13: data are loaded "to the USART_DR register
/// whenever the TXE bit is set", and from it "whenever a data byte is
/// received". TC is clear until the last frame's end.
#[test]
fn the_dma_sends_and_receives_through_each_usart() {
    let usart1 = (0x4001_1000, DMA2, ["PA9", "PA10"], 7);
    let usart2 = (0x4000_4400, DMA1, ["PA2", "PA3"], 7);
    let usart6 = (USART6, DMA2, ["PC6", "PC7"], 8);
    let cases: [(_, Stream, Stream); 6] = [
        (usart1, (7, 4), (2, 4)),
        (usart1, (7, 4), (5, 4)),
        (usart2, (6, 4), (5, 4)),
        (usart2, (6, 4), (7, 6)),
        (usart6, (6, 5), (1, 5)),
        (usart6, (7, 5), (2, 5)),
    ];
    for ((base, dma, pins, af), tx, rx) in cases {
        let mut mcu = clocked();
        for pin in pins {
            alternate(&mut mcu, pin, af);
        }
        wire(&mut mcu, pins[0], pins[1]);
        fill(&mut mcu, b"stream");
        write(&mut mcu, base + usart_reg::BRR, 16);
        write(&mut mcu, base + usart_reg::CR1, usart::UE | usart::TE | usart::RE);
        let dr = base + usart_reg::DR;
        stream(&mut mcu, dma, rx, [dr, DESTINATION, 6], 0);
        stream(&mut mcu, dma, tx, [dr, SOURCE, 6], TO_PERIPHERAL);
        // The first item is in the FIFO before TXE requests it.
        wait(&mut mcu, 10);
        // Step 6 of the section: "Clear the TC bit in the SR register by
        // writing 0 to it."
        write(&mut mcu, base + usart_reg::SR, !usart::TC & 0x3FF);
        write(&mut mcu, base + usart_reg::CR3, usart::DMAT | usart::DMAR);
        done(&mut mcu, dma, tx.0, 8 * 160);
        assert_eq!(read(&mut mcu, base + usart_reg::SR) & usart::TC, 0, "{base:#x} {tx:?}");
        done(&mut mcu, dma, rx.0, 3 * 160);
        assert_eq!(received(&mut mcu, 6), b"stream", "{base:#x} {tx:?} {rx:?}");
        assert_eq!(flags(&mut mcu, dma, tx.0), TCIF | HTIF);
        assert_eq!(flags(&mut mcu, dma, rx.0), TCIF | HTIF);
        wait(&mut mcu, 20);
        assert_ne!(read(&mut mcu, base + usart_reg::SR) & usart::TC, 0);
    }
}

/// An SPI with its base, its DMA, and SCK, MISO and MOSI with their functions.
type Spi = (u32, u32, [(&'static str, u32); 3]);

/// DS10314 rev 8 table 9.
const SPI1: Spi = (0x4001_3000, DMA2, [("PA5", 5), ("PA6", 5), ("PA7", 5)]);
const SPI2: Spi = (0x4000_3800, DMA1, [("PB13", 5), ("PB14", 5), ("PB15", 5)]);
const SPI3: Spi = (0x4000_3C00, DMA1, [("PC10", 6), ("PC11", 6), ("PC12", 6)]);
const SPI4: Spi = (0x4001_3400, DMA2, [("PB13", 6), ("PA11", 6), ("PA1", 5)]);
const SPI5: Spi = (0x4001_5000, DMA2, [("PB0", 6), ("PA12", 6), ("PA10", 6)]);

/// A controller with software NSS, SSI high, and SCK at fPCLK / 2.
const CONTROLLER: u32 = spi::MSTR | spi::SSM | spi::SSI;

/// The chip with an SPI on its pins, MOSI wired to MISO, and the bytes 1 to 8
/// as the source.
fn spi_looped((_, _, pins): Spi) -> Standalone {
    let mut mcu = clocked();
    for (pin, af) in pins {
        alternate(&mut mcu, pin, af);
    }
    wire(&mut mcu, pins[2].0, pins[1].0);
    fill(&mut mcu, &[1, 2, 3, 4, 5, 6, 7, 8]);
    mcu
}

/// The DMA sends a block through each SPI, and takes what comes in meanwhile.
///
/// RM0383 rev 4 section 20.3.9: "a DMA request is issued each time TXE is set
/// to 1", and "each time RXNE is set to 1".
#[test]
fn the_dma_sends_and_receives_through_each_spi() {
    let cases: [(Spi, Stream, Stream); 10] = [
        (SPI1, (3, 3), (0, 3)),
        (SPI1, (5, 3), (2, 3)),
        (SPI1, (2, 2), (0, 3)),
        (SPI2, (4, 0), (3, 0)),
        (SPI3, (5, 0), (0, 0)),
        (SPI3, (7, 0), (2, 0)),
        (SPI4, (1, 4), (0, 4)),
        (SPI4, (4, 5), (3, 5)),
        (SPI5, (4, 2), (3, 2)),
        (SPI5, (6, 7), (5, 7)),
    ];
    for (spi, tx, rx) in cases {
        for (dff, sizes, items) in [(0, 0, 8), (spi::DFF, HALVES, 4)] {
            let (base, dma, _) = spi;
            let mut mcu = spi_looped(spi);
            let dr = base + spi_reg::DR;
            stream(&mut mcu, dma, rx, [dr, DESTINATION, items], sizes);
            stream(&mut mcu, dma, tx, [dr, SOURCE, items], sizes | TO_PERIPHERAL);
            wait(&mut mcu, 10);
            write(&mut mcu, base + spi_reg::CR1, CONTROLLER | dff | spi::SPE);
            write(&mut mcu, base + spi_reg::CR2, spi::RXDMAEN | spi::TXDMAEN);
            done(&mut mcu, dma, rx.0, 400);
            assert_eq!(received(&mut mcu, 9), [1, 2, 3, 4, 5, 6, 7, 8, 0], "{base:#x} {tx:?}");
            assert_eq!(flags(&mut mcu, dma, rx.0), TCIF | HTIF, "{base:#x} {rx:?}");
        }
    }
}

/// The DMA keeps an SPI supplied at its fastest: SCK runs through eight frames
/// without a gap.
///
/// RM0383 rev 4 section 20.3.9: "To operate at its maximum speed, the SPI needs
/// to be fed with the data for transmission and the data received on the Rx
/// buffer should be read to avoid overrun." SCK at PCLK2 / 2 has an edge each
/// cycle.
#[test]
fn the_dma_keeps_sck_running_at_the_highest_rate() {
    let mut mcu = spi_looped(SPI1);
    let dr = SPI1.0 + spi_reg::DR;
    stream(&mut mcu, DMA2, (0, 3), [dr, DESTINATION, 8], 0);
    stream(&mut mcu, DMA2, (3, 3), [dr, SOURCE, 8], TO_PERIPHERAL);
    wait(&mut mcu, 10);
    write(&mut mcu, SPI1.0 + spi_reg::CR2, spi::RXDMAEN | spi::TXDMAEN);
    let from = mcu.cycles();
    write(&mut mcu, SPI1.0 + spi_reg::CR1, CONTROLLER | spi::SPE);
    wait(&mut mcu, 200);
    let edges: Vec<_> = edges(&mcu, "PA5", from + 2).iter().map(|&(cycle, _)| cycle).collect();
    assert_eq!(edges.len(), 128);
    assert_eq!(edges[127] - edges[0], 127);
    assert_eq!(received(&mut mcu, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
}

/// With CRCEN the CRC follows the DMA's last item, without CRCNEXT, and
/// firmware reads the one that comes in.
///
/// RM0383 rev 4 section 20.3.9: "the transmission and reception of the CRC at
/// the end of communication are automatic that is without using the bit
/// CRCNEXT. After the CRC reception, the CRC must be read in the SPI_DR
/// register to clear the RXNE flag."
#[test]
fn the_crc_follows_the_dmas_last_item() {
    let mut mcu = spi_looped(SPI1);
    let base = SPI1.0;
    stream(&mut mcu, DMA2, (0, 3), [base + spi_reg::DR, DESTINATION, 8], 0);
    stream(&mut mcu, DMA2, (3, 3), [base + spi_reg::DR, SOURCE, 8], TO_PERIPHERAL);
    wait(&mut mcu, 10);
    write(&mut mcu, base + spi_reg::CR2, spi::RXDMAEN | spi::TXDMAEN);
    write(&mut mcu, base + spi_reg::CR1, CONTROLLER | spi::CRCEN);
    write(&mut mcu, base + spi_reg::CR1, CONTROLLER | spi::CRCEN | spi::SPE);
    wait(&mut mcu, 300);
    assert_eq!(read(&mut mcu, base + spi_reg::SR), spi::TXE | spi::RXNE, "nine frames");
    let crc = read(&mut mcu, base + spi_reg::DR);
    // The CRC-8 of the bytes 1 to 8 with the polynomial 07h.
    assert_eq!(crc, 0x3E);
    assert_eq!(read(&mut mcu, base + spi_reg::TXCRCR), crc);
    assert_eq!(received(&mut mcu, 9), [1, 2, 3, 4, 5, 6, 7, 8, 0]);
}

/// The CRC of an SPI that only receives is refused with the DMA, as section
/// 20.3.9 does not say how the SPI tells the last frame of the data.
#[test]
fn the_crc_of_a_receiver_with_the_dma_is_refused() {
    let mut mcu = clocked();
    write(&mut mcu, SPI1.0 + spi_reg::CR2, spi::RXDMAEN);
    let cr1 = CONTROLLER | spi::RXONLY | spi::CRCEN;
    write(&mut mcu, SPI1.0 + spi_reg::CR1, cr1);
    let refused = mcu.write(SPI1.0 + spi_reg::CR1, Size::Word, cr1 | spi::SPE);
    let text = refused.unwrap_err().to_string();
    assert!(text.contains("the CRC of an SPI that only receives, with the DMA"), "{text}");
}

/// The DMA writes a block to an EEPROM on each I2C and reads it back. With LAST
/// the controller answers the last byte with a NACK, and without it goes on to
/// the next.
///
/// RM0383 rev 4 section 18.3.8: the DMA sends EOT_1 "corresponding to the last
/// but one data byte", and with LAST "I2C automatically sends a NACK after the
/// next byte following EOT_1".
#[test]
fn the_dma_works_an_eeprom_on_each_i2c() {
    let cases: [(_, _, Stream, Stream); 7] = [
        (I2C1, I2C1_PINS, (1, 0), (0, 1)),
        (I2C1, I2C1_PINS, (6, 1), (5, 1)),
        (I2C1, I2C1_PINS, (7, 1), (0, 1)),
        (I2C2, I2C2_PINS, (7, 7), (2, 7)),
        (I2C2, I2C2_PINS, (7, 7), (3, 7)),
        (I2C3, I2C3_PINS, (4, 3), (1, 1)),
        (I2C3, I2C3_PINS, (5, 6), (2, 3)),
    ];
    for (base, pins, tx, rx) in cases {
        for last in [i2c::LAST, 0] {
            let mut bus = Bus::new(base, pins);
            let _eeprom = bus.eeprom();
            clock_dma(&mut bus.mcu);
            bus.set_up();
            // The address 0x1234, and four bytes.
            fill(&mut bus.mcu, &[0x12, 0x34, 0xA5, 0x5A, 0xC3, 0x3C]);
            stream(&mut bus.mcu, DMA1, tx, [base + i2c_reg::DR, SOURCE, 6], TO_PERIPHERAL);
            bus.or(i2c_reg::CR2, i2c::DMAEN).address(WRITE).addressed();
            done(&mut bus.mcu, DMA1, tx.0, 8 * 9 * 160);
            bus.until(i2c::BTF).or(i2c_reg::CR1, i2c::STOP).idle();
            let cr2 = bus.get(i2c_reg::CR2);
            bus.set(i2c_reg::CR2, cr2 & !i2c::DMAEN);
            // tWC, the write cycle, is 5 ms at most.
            wait(&mut bus.mcu, 16_000 * 6);
            bus.address(WRITE).addressed().send(0x12).send(0x34).until(i2c::BTF);
            stream(&mut bus.mcu, DMA1, rx, [base + i2c_reg::DR, DESTINATION, 4], 0);
            bus.or(i2c_reg::CR2, i2c::DMAEN | last).or(i2c_reg::CR1, i2c::ACK);
            bus.address(READ).addressed();
            done(&mut bus.mcu, DMA1, rx.0, 8 * 9 * 160);
            wait(&mut bus.mcu, 12 * 160);
            let more = bus.get(i2c_reg::SR1) & i2c::RXNE != 0;
            assert_eq!(more, last == 0, "{base:#x} {rx:?}: a fifth byte");
            assert_eq!(received(&mut bus.mcu, 5), [0xA5, 0x5A, 0xC3, 0x3C, 0]);
            bus.no_findings();
        }
    }
}

/// A USART that requests before its stream is enabled sets FEIF, as TXE is set
/// from reset, and its data go out all the same.
///
/// AN4031 rev 3 section 4.3, and RM0383 rev 4 section 9.3.18: "the data are not
/// lost".
#[test]
fn a_peripheral_enabled_before_its_stream_sets_feif() {
    for fcr in [0, DMDIS] {
        let mut mcu = clocked();
        alternate(&mut mcu, "PC6", 8);
        fill(&mut mcu, &[0x55; 4]);
        write(&mut mcu, USART6 + usart_reg::BRR, 16);
        write(&mut mcu, USART6 + usart_reg::CR1, usart::UE | usart::TE);
        write(&mut mcu, USART6 + usart_reg::CR3, usart::DMAT);
        write(&mut mcu, DMA2 + dma::STRIDE * 6 + dma::FCR, fcr);
        let dr = USART6 + usart_reg::DR;
        stream(&mut mcu, DMA2, (6, 5), [dr, SOURCE, 4], TO_PERIPHERAL);
        done(&mut mcu, DMA2, 6, 6 * 160);
        assert_eq!(flags(&mut mcu, DMA2, 6), TCIF | HTIF | FEIF, "{fcr:#x}");
    }
}
