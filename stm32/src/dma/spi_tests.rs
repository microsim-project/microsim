//! DMA tests with SPI1 making the requests, on a whole STM32C031 whose core
//! sleeps while the test reads and writes registers at chosen cycles.
//!
//! SPI1 is a controller on PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF0,
//! and SCK at fPCLK / 8. A buffer on the board loops MOSI back to MISO. Its
//! requests reach the DMA through the DMAMUX: line 16 for RX and 17 for TX
//! (RM0490 rev 6 table 49).

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};
use microsim_parts::buffer::{Timing, buffer};

use super::*;
use crate::spi;
use crate::stm32c031::{Config, device};

const DMA: u32 = 0x4002_0000;
const DMAMUX: u32 = 0x4002_0800;
const SPI1: u32 = 0x4001_3000;
/// RM0490 rev 6 table 49.
const SPI1_RX: u32 = 16;
const SPI1_TX: u32 = 17;

const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

/// A controller with software NSS, SSI high, and SCK at fPCLK / 8: BR 2.
const CONTROLLER: u32 = spi::MSTR | spi::SSM | spi::SSI | 2 << 3;
/// CR2 for 8-bit frames, with RXNE at a byte.
const BYTES: u32 = 7 << 8 | spi::FRXTH;
/// CR2 for 8-bit frames, with RXNE at two bytes.
const PAIRS: u32 = 7 << 8;

/// Bytes, one after the other in memory, to SPIx_DR and from it.
const SEND: u32 = DIR | MINC;
const RECEIVE: u32 = MINC;
/// Half-words to and from memory and SPIx_DR.
const HALVES: u32 = 1 << 10 | 1 << 8;

fn at_channel(x: u32, register: u32) -> u32 {
    register + reg::STRIDE * (x - 1)
}

struct Bench {
    mcu: Standalone,
}

/// A C031 sleeping in a WFI loop, with GPIOA, SPI1 and DMA1 clocked, SPI1
/// on its pins, and MOSI looped back to MISO.
fn bench() -> Bench {
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(&mut mcu, 0x4002_1034, 1); // IOPENR: GPIOA
    w(&mut mcu, 0x4002_1038, 1 | 1 << 8); // AHBENR: DMA1, and FLASH as after reset
    w(&mut mcu, 0x4002_1040, 1 << 12); // APBENR2: SPI1
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(0xFF << 8) | 0xAA << 8); // PA4 to PA7: AF0
    let (mosi, miso) = (mcu.pin("PA7").unwrap(), mcu.pin("PA6").unwrap());
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let mut bench = mcu.sim.build(bench);
    let mosi = In::new(&bench, mosi);
    let output = Out::delayed(&mut bench, miso, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut bench, mosi, [], |_| Some(true), output, timing);
    Bench { mcu }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn sr(&mut self) -> u32 {
        self.read(SPI1 + spi::reg::SR)
    }

    fn ndt(&mut self, x: u32) -> u32 {
        self.read(DMA + at_channel(x, reg::CNDTR))
    }

    fn fill(&mut self, addr: u32, bytes: &[u8]) -> &mut Self {
        for (i, &byte) in (0..).zip(bytes) {
            self.mcu.write(addr + i, Size::Byte, byte.into()).unwrap();
        }
        self
    }

    fn bytes(&mut self, addr: u32, count: u32) -> Vec<u8> {
        (0..count).map(|i| self.mcu.read(addr + i, Size::Byte).unwrap() as u8).collect()
    }

    /// Route request line `line` to channel `x` through the DMAMUX, and set
    /// the channel up to move `count` items between SPIx_DR and memory at
    /// `memory`, then enable it with `ccr`.
    fn channel(&mut self, x: u32, line: u32, memory: u32, count: u32, ccr: u32) -> &mut Self {
        self.set(DMAMUX + 4 * (x - 1), line)
            .set(DMA + at_channel(x, reg::CPAR), SPI1 + spi::reg::DR)
            .set(DMA + at_channel(x, reg::CMAR), memory)
            .set(DMA + at_channel(x, reg::CNDTR), count)
            .set(DMA + at_channel(x, reg::CCR), ccr | EN)
    }

    /// Set up a transfer of `count` items each way, as section 27.5.9 orders
    /// it: RXDMAEN, the channels, TXDMAEN, and then SPE.
    fn exchange(&mut self, cr2: u32, count: u32, ccr: u32) {
        self.exchange_with(CONTROLLER, cr2, count, ccr);
    }

    fn exchange_with(&mut self, cr1: u32, cr2: u32, count: u32, ccr: u32) {
        self.set(SPI1 + spi::reg::CR1, cr1);
        self.set(SPI1 + spi::reg::CR2, cr2 | spi::RXDMAEN);
        self.channel(2, SPI1_RX, DESTINATION, count, RECEIVE | ccr);
        self.channel(1, SPI1_TX, SOURCE, count, SEND | ccr);
        self.set(SPI1 + spi::reg::CR2, cr2 | spi::RXDMAEN | spi::TXDMAEN);
        self.set(SPI1 + spi::reg::CR1, cr1 | spi::SPE);
    }
}

/// With TXDMAEN, TXE requests a write of SPIx_DR. The channel, enabled at
/// cycle 100, writes its first byte at 104, and goes on while TXE is set:
/// while TXFIFO holds two bytes or fewer.
///
/// RM0490 rev 6 section 27.5.9: "In transmission, a DMA request is issued
/// each time TXE is set to 1. The DMA then writes to the SPIx_DR register."
/// Note 4 to figures 289 to 292: "As the TXE signal is at an active level,
/// data transfers to TxFIFO start, until TxFIFO becomes full or the DMA
/// transfer completes."
#[test]
fn txe_with_txdmaen_requests_a_write() {
    let mut b = bench();
    b.fill(SOURCE, &[1, 2, 3, 4, 5]);
    b.set(SPI1 + spi::reg::CR1, CONTROLLER).set(SPI1 + spi::reg::CR2, BYTES | spi::TXDMAEN);
    b.at(100).channel(1, SPI1_TX, SOURCE, 5, SEND);
    b.at(103);
    assert_eq!(b.sr() & spi::FTLVL, 0);
    b.at(104);
    assert_eq!(b.sr() & spi::FTLVL, 1 << 11, "a quarter full");
    b.at(200);
    assert_eq!((b.ndt(1), b.sr() & (spi::FTLVL | spi::TXE)), (2, 0b11 << 11));
}

/// Without TXDMAEN and RXDMAEN, SPI1 makes no requests.
///
/// RM0490 rev 6 section 27.5.9: "A DMA access is requested when the TXDMAEN or
/// RXDMAEN enable bit in the SPIx_CR2 register is set."
#[test]
fn without_txdmaen_there_is_no_request() {
    let mut b = bench();
    b.fill(SOURCE, &[1]);
    b.set(SPI1 + spi::reg::CR1, CONTROLLER).set(SPI1 + spi::reg::CR2, BYTES);
    b.at(100).channel(1, SPI1_TX, SOURCE, 1, SEND);
    b.at(200);
    assert_eq!((b.ndt(1), b.sr() & spi::FTLVL), (1, 0));
}

/// Two channels exchange a block of bytes with the loop on the board: one
/// writes each byte to SPIx_DR on TXE, and the other reads each received
/// byte on RXNE. More bytes than the FIFOs hold go through, so the requests
/// follow the frames.
///
/// RM0490 rev 6 section 27.5.9: "In reception, a DMA request is issued each
/// time RXNE is set to 1. The DMA then reads the SPIx_DR register", and the
/// order of the steps "When starting communication using DMA".
#[test]
fn two_channels_exchange_a_block() {
    let mut b = bench();
    let block = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99];
    b.fill(SOURCE, &block);
    b.at(100).exchange(BYTES, 9, 0);
    b.at(2000);
    assert_eq!((b.ndt(1), b.ndt(2)), (0, 0));
    assert_eq!(b.bytes(DESTINATION, 9), block);
    assert_eq!(b.sr() & (spi::BSY | spi::OVR | spi::FRLVL | spi::FTLVL), 0);
}

/// With PSIZE 16 bits and frames of up to 8 bits, each item is two frames:
/// the channel's first write fills half of TXFIFO.
///
/// RM0490 rev 6 section 27.5.9, "Packing with DMA": "If the DMA channel PSIZE
/// value is equal to 16-bit and SPI data size is less than or equal to 8-bit,
/// then packing mode is enabled."
#[test]
fn half_words_pack_two_frames() {
    let mut b = bench();
    let block = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    b.fill(SOURCE, &block);
    b.set(SPI1 + spi::reg::CR1, CONTROLLER).set(SPI1 + spi::reg::CR2, PAIRS | spi::TXDMAEN);
    b.at(100).channel(1, SPI1_TX, SOURCE, 4, SEND | HALVES);
    b.at(104);
    assert_eq!(b.sr() & spi::FTLVL, 0b10 << 11, "half full");
    let mut b = bench();
    b.fill(SOURCE, &block);
    b.at(100).exchange(PAIRS, 4, HALVES);
    b.at(2000);
    assert_eq!((b.ndt(1), b.ndt(2)), (0, 0));
    assert_eq!(b.bytes(DESTINATION, 8), block);
}

/// Reading two packed frames with RXNE at a byte takes one more byte than
/// RXFIFO holds, which is a finding.
///
/// RM0490 rev 6 section 27.5.9: "RxFIFO threshold setting and the following
/// read access must be always kept aligned at the receiver side, as data can
/// be lost if it is not in line."
#[test]
fn packed_reads_with_rxne_at_a_byte_are_a_finding() {
    let mut b = bench();
    b.fill(SOURCE, &[0x11, 0x22]);
    b.at(100).exchange(BYTES, 1, HALVES);
    let text = b.mcu.advance_to(b.mcu.time_of_cycle(1000)).unwrap_err().to_string();
    assert!(text.contains("SPIx_DR with too little in RXFIFO"), "{text}");
}

/// With LDMA_TX and LDMA_RX, the last half-word of a block has one frame, so an
/// odd number of frames goes through, whatever DS up to 8 bits and at the
/// fastest SCK too.
///
/// RM0490 rev 6 section 27.5.9, "Packing with DMA": "If data packing mode is
/// used and the number of data to transfer is not a multiple of two, the
/// LDMA_TX/LDMA_RX bits must be set. The SPI then considers only one data for
/// the transmission or reception to serve the last DMA transfer".
#[test]
fn ldma_moves_an_odd_number_of_packed_frames() {
    let block = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    let speeds = [(2, 7), (0, 7), (2, 4), (0, 3)];
    for ((br, ds), frames) in speeds.into_iter().flat_map(|at| (1..=8u32).map(move |n| (at, n))) {
        let mut b = bench();
        b.fill(SOURCE, &block).fill(DESTINATION, &[0; 8]);
        let odd = if frames % 2 == 1 { spi::LDMA_TX | spi::LDMA_RX } else { 0 };
        let cr1 = spi::MSTR | spi::SSM | spi::SSI | br << 3;
        b.at(100).exchange_with(cr1, ds << 8 | odd, frames.div_ceil(2), HALVES);
        b.at(2000);
        assert_eq!(b.sr() & (spi::BSY | spi::OVR | spi::FRLVL | spi::FTLVL), 0, "{frames}");
        let mask = 0xFFu8 >> (7 - ds);
        let mut expected = block.map(|byte| byte & mask);
        expected[frames as usize..].fill(0);
        assert_eq!(b.bytes(DESTINATION, 8), expected, "BR {br}, DS {ds}");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// In circular mode, the last half-word of every block has one frame.
///
/// RM0490 rev 6 section 27.5.9, as above.
#[test]
fn ldma_goes_for_each_block_of_a_circular_channel() {
    let mut b = bench();
    b.fill(SOURCE, &[0x11, 0x22, 0x33, 0x44]);
    b.at(100).exchange(7 << 8 | spi::LDMA_TX | spi::LDMA_RX, 2, HALVES | CIRC);
    let mosi = b.mcu.pin("PA7").unwrap();
    let sck = b.mcu.pin("PA5").unwrap();
    b.at(1000);
    let nets = b.mcu.nets();
    let rising = nets.history(sck).iter().filter(|&&(_, level)| level == Level::High);
    let sent: Vec<bool> =
        rising.map(|&(time, _)| nets.level_before(mosi, time) == Level::High).take(72).collect();
    let expected: Vec<bool> = [0x11u8, 0x22, 0x33]
        .iter()
        .flat_map(|byte| (0..8).rev().map(move |bit| byte >> bit & 1 != 0))
        .collect();
    assert_eq!(sent, expected.repeat(3));
    assert_eq!(b.bytes(DESTINATION, 4), [0x11, 0x22, 0x33, 0]);
}

/// LDMA_TX and LDMA_RX leave the accesses of the CPU alone.
///
/// RM0490 rev 6 section 27.9.2: "This bit is used in data packing mode, to
/// define if the total number of data to transmit by DMA is odd or even."
#[test]
fn ldma_leaves_the_cpu_alone() {
    let mut b = bench();
    let cr2 = spi::LDMA_TX | spi::LDMA_RX | spi::TXDMAEN | spi::RXDMAEN;
    b.set(SPI1 + spi::reg::CR2, PAIRS | cr2);
    b.set(SPI1 + spi::reg::CR1, CONTROLLER | spi::SPE);
    b.set(SPI1 + spi::reg::DR, 0x2211).at(300);
    assert_eq!(b.sr() & (spi::RXNE | spi::FRLVL), spi::RXNE | 0b10 << 9);
    assert_eq!(b.read(SPI1 + spi::reg::DR), 0x2211);
}
