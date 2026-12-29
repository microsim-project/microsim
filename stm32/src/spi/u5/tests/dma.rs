//! Tests of the SPI with GPDMA1 and LPDMA1.

use super::*;
use crate::dma::u5 as dma;
use crate::dma::u5::reg as dma_reg;

/// RM0456 rev 7 table 6.
pub const GPDMA1: u32 = 0x4002_0000;
pub const LPDMA1: u32 = 0x4602_5000;
const AHB3ENR: u32 = 0x4602_0C94;
/// SRAM1 and SRAM4.
pub const SOURCE: u32 = 0x2000_1000;
pub const DESTINATION: u32 = 0x2000_1800;
pub const LP_SOURCE: u32 = 0x2800_0000;
pub const LP_DESTINATION: u32 = 0x2800_0100;

/// A channel's transfer of `bytes` in items of `width`.
pub struct Item {
    pub tr1: u32,
    pub request: u32,
    pub from: u32,
    pub to: u32,
    pub bytes: u32,
}

impl Bench {
    /// Enable channel `x` of the DMA at `base`.
    pub fn channel(&mut self, base: u32, x: u32, item: &Item) {
        let base = base + dma_reg::STRIDE * x;
        self.poke(base + dma_reg::TR1, item.tr1).poke(base + dma_reg::TR2, item.request);
        self.poke(base + dma_reg::SAR, item.from).poke(base + dma_reg::DAR, item.to);
        self.poke(base + dma_reg::BR1, item.bytes).poke(base + dma_reg::CR, dma::EN);
    }

    /// The bytes that channel 0 of GPDMA1 has written, of a block of `bytes`:
    /// those that it has read, but for those in its FIFO.
    fn written(&mut self, bytes: u32) -> u32 {
        let read = bytes - self.peek(GPDMA1 + dma_reg::BR1);
        read - ((self.peek(GPDMA1 + dma_reg::SR) & dma::FIFOL) >> dma::FIFOL.trailing_zeros())
    }

    fn is_through(&mut self, base: u32, x: u32) -> bool {
        self.peek(base + dma_reg::STRIDE * x + dma_reg::SR) & dma::TCF != 0
    }
}

/// The DMA feeds the SPI and empties it, a packet for each TXP and RXP, and
/// after EOT the rest of RxFIFO.
///
/// RM0456 rev 7 section 68.4.14: "a series of DMA requests is triggered each
/// time TXP is set", and "When EOT is set at the end of the transfer and the
/// last data packet is incomplete, then DMA request is activated automatically
/// according to RXWNE and RXPLVL". Table 137: 6 is spi1_rx_dma and 7
/// spi1_tx_dma.
#[test]
fn the_gpdma_moves_the_packets() {
    let data: Vec<u32> = (0..12).map(|word| 0x0302_0100 + word * 0x0404_0404).collect();
    // Bytes and words, in packets of one, of four and of eight, with a last
    // packet that is full or not.
    for (width, frames, count) in [(0, 1, 48), (0, 4, 47), (2, 4, 48), (2, 8, 44)] {
        let mut b = bench();
        b.or(AHB1ENR, 1 << 0);
        for (i, &word) in (0..).zip(&data) {
            b.poke(SOURCE + 4 * i, word);
        }
        let cfg1 = BYTES | packet(frames);
        b.configure(cfg1 | RXDMAEN, CONTROLLER, count);
        let step = |inc| inc | width | width << 16;
        let (tx, rx) = (SPI1 + reg::TXDR, SPI1 + reg::RXDR);
        let from = Item {
            tr1: step(dma::SINC),
            request: 7 | dma::DREQ,
            from: SOURCE,
            to: tx,
            bytes: count,
        };
        let to = Item { tr1: step(dma::DINC), request: 6, from: rx, to: DESTINATION, bytes: count };
        b.channel(GPDMA1, 0, &to);
        b.channel(GPDMA1, 1, &from);
        b.set(reg::CFG1, cfg1 | RXDMAEN | TXDMAEN).enable(0).start();
        b.until(EOT);
        b.wait(100);
        assert!(b.is_through(GPDMA1, 0) && b.is_through(GPDMA1, 1), "{width} {frames}");
        assert_eq!(b.get(reg::SR) & (OVR | RXP | RXPLVL | RXWNE), 0);
        for (i, &word) in (0..count / 4).zip(&data) {
            assert_eq!(b.peek(DESTINATION + 4 * i), word, "{width} {frames}");
        }
        b.clean();
    }
}

/// TXP requests only the frames of its packet, and TXTF ends the requests.
#[test]
fn a_packet_is_requested_at_a_time() {
    let mut b = bench();
    b.or(AHB1ENR, 1 << 0).configure(BYTES | packet(3) | TXDMAEN, CONTROLLER, 20);
    let item = Item {
        tr1: dma::SINC,
        request: 7 | dma::DREQ,
        from: SOURCE,
        to: SPI1 + reg::TXDR,
        bytes: 40,
    };
    b.channel(GPDMA1, 0, &item);
    b.enable(0).wait(400);
    // Five packets of three fit in the 16 bytes of TxFIFO, and no sixth.
    assert_eq!(b.written(40), 15);
    b.start();
    b.until(EOT);
    assert_eq!(b.written(40), 20);
    assert!(b.has(TXTF));
}

/// RXP requests a whole packet, also if the DMA takes it in several items.
#[test]
fn a_received_packet_is_moved_whole() {
    let mut b = bench();
    b.or(AHB1ENR, 1 << 0).configure(BYTES | packet(4) | RXDMAEN, CONTROLLER, 0);
    let (from, to) = (SPI1 + reg::RXDR, DESTINATION);
    b.channel(GPDMA1, 0, &Item { tr1: dma::DINC, request: 6, from, to, bytes: 4 });
    b.enable(0).send(Size::Word, 0x0403_0201).start();
    b.until(RXP);
    b.wait(100);
    assert!(b.is_through(GPDMA1, 0));
    assert_eq!(b.peek(DESTINATION), 0x0403_0201);
}

/// The DMA waits at least four cycles between two items of a packet.
///
/// AN5593 rev 9 section 2.6: "at least four AHB clock cycles must occur between
/// two occurrences of a same peripheral request".
#[test]
fn the_items_of_a_packet_are_four_cycles_apart() {
    let mut b = bench();
    b.or(AHB1ENR, 1 << 0).configure(BYTES | packet(8) | TXDMAEN, CONTROLLER, 0);
    let item = Item {
        tr1: dma::SINC,
        request: 7 | dma::DREQ,
        from: SOURCE,
        to: SPI1 + reg::TXDR,
        bytes: 40,
    };
    b.channel(GPDMA1, 0, &item);
    b.enable(0);
    let mut writes = Vec::new();
    while writes.len() < 8 {
        b.wait(1);
        if b.written(40) as usize > writes.len() {
            writes.push(b.now());
        }
    }
    assert!(writes.windows(2).all(|pair| pair[1] - pair[0] >= 4), "{writes:?}");
}

/// The LPDMA serves SPI3.
///
/// RM0456 rev 7 table 148: 2 is spi3_rx_dma and 3 spi3_tx_dma.
#[test]
fn the_lpdma_serves_spi3() {
    let mut b = bench();
    // SPI3 has MOSI and MISO on PB5 and PB4, which this board does not loop.
    b.or(AHB3ENR, 1 << 9).spi = SPI3;
    b.poke(LP_SOURCE, 0x4433_2211);
    b.configure(BYTES, CONTROLLER | comm(0b01), 4);
    let item = Item { tr1: dma::SINC, request: 3, from: LP_SOURCE, to: SPI3 + reg::TXDR, bytes: 4 };
    b.channel(LPDMA1, 0, &item);
    b.set(reg::CFG1, BYTES | TXDMAEN).enable(0).start();
    b.until(EOT);
    assert!(b.is_through(LPDMA1, 0));

    // It receives from a MISO that the board holds high.
    let miso = b.mcu.pad("PB4").unwrap();
    let miso = b.driver(miso);
    b.drive_at(miso, true, b.now() + 2);
    b.wait(2 * HALF).disable();
    b.or(AHB2ENR1, 1 << 1);
    let moder = b.peek(GPIOB) & !(0b11 << 8);
    b.poke(GPIOB + 0x20, 6 << 16).poke(GPIOB, moder | 0b10 << 8);
    b.configure(BYTES | RXDMAEN, CONTROLLER | comm(0b10), 4);
    let item =
        Item { tr1: dma::DINC, request: 2, from: SPI3 + reg::RXDR, to: LP_DESTINATION, bytes: 4 };
    b.channel(LPDMA1, 1, &item);
    b.set(reg::IFCR, EOT | TXTF).enable(0).start();
    b.until(EOT);
    b.wait(20);
    assert!(b.is_through(LPDMA1, 1));
    assert_eq!(b.peek(LP_DESTINATION), u32::MAX);
}

const GPIOB: u32 = 0x4202_0400;
