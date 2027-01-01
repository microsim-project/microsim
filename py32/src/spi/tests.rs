//! SPI tests against the PY32F030 Reference Manual V1.6 ("RM"), on a whole
//! PY32F030 whose core sleeps while the test reads and writes registers at
//! chosen cycles, as a debugger would. SPI1 is on PA4 (NSS), PA5 (SCK), PA6
//! (MISO) and PA7 (MOSI), with AF0. Most tests loop MOSI back to MISO through
//! a buffer on the board. HCLK and PCLK run at 8 MHz.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentId, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::buffer::{Timing, buffer};
use microsim_parts::memory::w25q16jv::{self, Part};

use super::*;
use crate::py32f030::{Config, Standalone, device};

mod f002b;
mod f002b_c;
mod f031;
mod f032;
mod f040;
mod f040_e;
mod gate;
mod i2s;
mod l090;
mod target;

const SPI1: u32 = 0x4001_3000;
const GPIOA: u32 = 0x5000_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;
/// SPI1's interrupt. RM section 12.1.3.
const IRQ: u32 = 25;

/// A controller with software NSS, SSI high, and SCK at fPCLK / 8: BR 2.
const CONTROLLER: u32 = MSTR | SSM | SSI | 2 << 3;
/// Half a period of SCK with BR 2, in cycles: 2² PCLK periods.
const HALF: u64 = 4;
const RCC_AHBENR: u32 = 0x4002_1038;
/// RCC_AHBENR out of reset, with the clocks of the flash and the SRAM. RM
/// section 8.6.14.
const AHBENR_RESET: u32 = 0x300;
/// SYSCFG_CFGR3 with SPI1_TX for channel 1 and SPI1_RX for channel 2.
const DMA_MAP: u32 = 0b00010 << 8 | 0b00001;
/// CR2 for 8-bit frames, with RXNE at a byte.
const BYTES: u32 = FRXTH;
/// CR2 for 16-bit frames.
const SIXTEEN: u32 = DS;

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
    /// The test bench, which drives the board from outside the chip.
    bench: ComponentId,
    nss: NetId,
    sck: NetId,
    miso: NetId,
    mosi: NetId,
}

/// The board, running `firmware`, with nothing on SPI1's pins.
fn board(firmware: &[u8]) -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(firmware, EM_ARM).unwrap()).unwrap();
    let [nss, sck, miso, mosi] = ["PA4", "PA5", "PA6", "PA7"].map(|pin| mcu.pad(pin).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    Bench { mcu, bench, nss, sck, miso, mosi }
}

/// The board sleeping, with SPI1 clocked and on its pins, and MOSI looped
/// back to MISO.
fn bench() -> Bench {
    let mut b = board(SLEEP);
    let mut bench = b.mcu.sim.build(b.bench);
    let (mosi, miso) = (In::new(&bench, b.mosi), b.miso);
    let output = Out::delayed(&mut bench, miso, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut bench, mosi, [], |_| Some(true), output, timing);
    b.set_up();
    b
}

impl Bench {
    /// Clock GPIOA and SPI1, and put PA4 to PA7 in alternate-function
    /// mode with AF0.
    fn set_up(&mut self) {
        let mcu = &mut self.mcu;
        mcu.write(RCC_IOPENR, Size::Word, 1).unwrap();
        mcu.write(RCC_APBENR2, Size::Word, 1 << 12).unwrap();
        let moder = mcu.read(GPIOA, Size::Word).unwrap();
        mcu.write(GPIOA, Size::Word, moder & !(0xFF << 8) | 0xAA << 8).unwrap();
    }

    /// Have DMA channel 1 send `items` from 2000_0100h, which has the bytes 11h
    /// to 88h, and channel 2 receive as many to 2000_0200h with a higher
    /// priority, with `ccr` in both DMA_CCRs.
    fn dma(&mut self, items: u32, ccr: u32) {
        let mut word = |addr, value| self.mcu.write(addr, Size::Word, value).unwrap();
        word(RCC_AHBENR, AHBENR_RESET | 1);
        word(RCC_APBENR2, 1 << 12 | 1); // SPI1 and SYSCFG
        word(0x4001_001C, DMA_MAP); // SYSCFG_CFGR3
        word(0x2000_0100, 0x4433_2211);
        word(0x2000_0104, 0x8877_6655);
        word(0x2000_0200, 0);
        word(0x2000_0204, 0);
        for (channel, memory, own) in [(1, 0x2000_0200, 1 << 12 | 1 << 7), (0, 0x2000_0100, 0x90)] {
            let at = 0x4002_0000 + 0x14 * channel;
            word(at + 0x10, SPI1 + reg::DR); // DMA_CPAR
            word(at + 0x14, memory); // DMA_CMAR
            word(at + 0x0C, items); // DMA_CNDTR
            word(at + 0x08, own | ccr | 1); // DMA_CCR
        }
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(SPI1 + offset, Size::Half, value)
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.write(offset, value).unwrap_err().to_string()
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(SPI1 + offset, Size::Half).unwrap()
    }

    /// Write a byte to SPI_DR.
    fn send(&mut self, byte: u8) -> &mut Self {
        self.mcu.write(SPI1 + reg::DR, Size::Byte, u32::from(byte)).unwrap();
        self
    }

    /// Read a byte from SPI_DR.
    fn receive(&mut self) -> u8 {
        self.mcu.read(SPI1 + reg::DR, Size::Byte).unwrap() as u8
    }

    /// Run until a bit of `flags` is set in SPI_SR, or cleared with
    /// `set` false, and return the first cycle at which it reads so.
    fn until(&mut self, flags: u32, set: bool) -> u64 {
        for _ in 0..100_000 {
            if (self.read(reg::SR) & flags != 0) == set {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("SPI_SR is {:#x}", self.read(reg::SR));
    }

    /// The cycles at which `net` changed after `from`, with its new
    /// levels.
    fn edges(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(net).iter();
        let edges = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        edges.filter(|&(cycle, _)| cycle > from).collect()
    }

    fn level(&self, net: NetId) -> Level {
        self.mcu.nets().level(net)
    }

    /// Have the board send `bytes` on `net`, MSB first, to a controller in
    /// mode 0 with [`HALF`] whose first frame starts at `start`.
    fn answer(&mut self, net: NetId, start: u64, bytes: &[u8]) {
        let driver = self.mcu.sim.build(self.bench).driver_add(net, Electrical::PLACEHOLDER);
        for (bit, cycle) in bytes.iter().copied().flat_map(bits).zip((start..).step_by(8)) {
            let drive = if bit == 1 { Drive::High } else { Drive::Low };
            let time = self.mcu.time_of_cycle(cycle);
            self.mcu.driver_schedule(driver, drive, time);
        }
    }

    /// The SPI1 interrupt requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() & 1 << IRQ != 0
    }

    /// The level of MOSI at each of the given cycles, as bits.
    fn mosi_at(&self, cycles: impl IntoIterator<Item = u64>) -> Vec<u8> {
        let clock = self.mcu.chip.clock();
        let nets = self.mcu.nets();
        let level = |cycle| nets.level_at(self.mosi, clock.time_of_edge(cycle));
        cycles.into_iter().map(|cycle| u8::from(level(cycle) == Level::High)).collect()
    }
}

/// The SCK edges of `bits` periods from `start` with SCK idle at `idle`.
fn clock(start: u64, half: u64, bits: u64, idle: Level) -> Vec<(u64, Level)> {
    let active = if idle == Level::High { Level::Low } else { Level::High };
    let edge = |n: u64| (start + n * half, if n % 2 == 1 { active } else { idle });
    (1..=2 * bits).map(edge).collect()
}

fn bits(byte: u8) -> Vec<u8> {
    (0..8).rev().map(|bit| byte >> bit & 1).collect()
}

/// With CPOL and CPHA clear, SCK idles low, MOSI has each bit from the
/// trailing edge before it, MSB first, and the leading edge captures it.
/// The frame starts the cycle after the write, and its byte is in RXFIFO
/// as it ends.
///
/// RM section 27.3.6.1: "If CPOL is reset, the SCK pin has a low state", and
/// "If CPHA is reset, the first edge of SCK captures the first transmitted data
/// bit". Section 27.4.1, BR: "010: fPCLK/8".
#[test]
fn mode_0_captures_on_the_rising_edge() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.level(b.sck), Level::Low);
    let written = b.now();
    b.send(0xA5);
    let received = b.until(RXNE, true);
    let start = written + 1;
    let end = start + 16 * HALF;
    assert_eq!(received, end);
    assert_eq!(b.edges(b.sck, written), clock(start, HALF, 8, Level::Low));
    let captures = (0..8).map(|bit| start + (2 * bit + 1) * HALF);
    assert_eq!(b.mosi_at(captures), bits(0xA5));
    assert_eq!(b.receive(), 0xA5);
    assert_eq!(b.read(reg::SR) & (RXNE | BSY), 0);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// With CPHA set, the first half period is idle, MOSI has each bit from
/// the leading edge, and the trailing edge captures it.
///
/// RM section 27.3.6.1: "If CPHA is set, the second edge of SCK captures the
/// first data bit transmitted".
#[test]
fn mode_1_captures_on_the_falling_edge() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | CPHA | SPE);
    let written = b.now();
    b.send(0x3C);
    b.until(RXNE, true);
    let start = written + 1;
    assert_eq!(b.edges(b.sck, written), clock(start, HALF, 8, Level::Low));
    let captures = (0..8).map(|bit| start + (2 * bit + 2) * HALF);
    assert_eq!(b.mosi_at(captures), bits(0x3C));
    let mosi = b.edges(b.mosi, written);
    assert_eq!(mosi[0].0, start + HALF, "the first bit at the first edge");
    assert_eq!(b.receive(), 0x3C);
}

/// With CPOL set, SCK idles high, in both phases.
///
/// RM section 27.3.6.1: "If CPOL is set, the SCK pin has a high IDLE state."
#[test]
fn modes_2_and_3_idle_high() {
    for (cpha, byte) in [(0, 0x96), (CPHA, 0x69)] {
        let mut b = bench();
        b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | CPOL | cpha | SPE);
        assert_eq!(b.level(b.sck), Level::High);
        let written = b.now();
        b.send(byte);
        b.until(RXNE, true);
        assert_eq!(b.edges(b.sck, written), clock(written + 1, HALF, 8, Level::High));
        assert_eq!(b.receive(), byte);
    }
}

/// BR divides PCLK by 2 to 256.
///
/// RM section 27.4.1: "000: fPCLK/2" to "111: fPCLK/256".
#[test]
fn br_divides_pclk() {
    for br in [0, 7] {
        let mut b = bench();
        b.set(reg::CR2, BYTES).set(reg::CR1, MSTR | SSM | SSI | br << 3 | SPE);
        let written = b.now();
        b.send(0xFF);
        b.until(RXNE, true);
        let half = 1 << br;
        assert_eq!(b.edges(b.sck, written), clock(written + 1, half, 8, Level::Low));
    }
}

/// LSBFIRST shifts the least significant bit first.
///
/// RM section 27.4.1, LSBFIRST: "1: Data is transmitted with the LSB first."
#[test]
fn lsbfirst_shifts_the_lowest_bit_first() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | LSBFIRST | SPE);
    let written = b.now();
    b.send(0x01);
    b.until(RXNE, true);
    let captures = (0..8).map(|bit| written + 1 + (2 * bit + 1) * HALF);
    assert_eq!(b.mosi_at(captures), [1, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(b.receive(), 0x01);
}

/// DS makes a frame 16 bits instead of 8, and SPI_DR a half-word.
///
/// RM section 27.4.2, DS: "0: 8-bit data frame transmission", "1: 16-bit data
/// frame transmission". Section 27.4.4: "For 16-bit data frame, the data
/// register is 16-bit, and the entire DR [15:0] is used for transmit and
/// receive."
#[test]
fn ds_makes_a_frame_16_bits() {
    let mut b = bench();
    b.set(reg::CR2, SIXTEEN).set(reg::CR1, CONTROLLER | SPE);
    let written = b.now();
    b.set(reg::DR, 0x1234);
    b.until(RXNE, true);
    assert_eq!(b.edges(b.sck, written), clock(written + 1, HALF, 16, Level::Low));
    let captures = (0..16).map(|bit| written + 1 + (2 * bit + 1) * HALF);
    assert_eq!(b.mosi_at(captures), [bits(0x12), bits(0x34)].concat());
    assert_eq!(b.read(reg::DR), 0x1234);
}

/// SSOE may change only while SPE is clear, and DS only while no frame is under
/// way. The other bits may change at any time.
///
/// RM section 27.3.7 sets DS and SSOE up in step 3, before SPE is set.
#[test]
fn spi_cr2_changes_follow_section_27_3_7() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let text = b.refused(reg::CR2, BYTES | SSOE);
    assert!(text.contains("changing SSOE while SPE is set"), "{text}");
    b.set(reg::DR, 0xFFFF).set(reg::CR2, BYTES | TXEIE);
    let text = b.refused(reg::CR2, SIXTEEN);
    assert!(text.contains("changing DS while SPI is busy"), "{text}");
}

/// Bits 8 to 10 of SPI_CR2 ignore writes, so the data sizes of Puya's HAL,
/// 0700h and 0F00h, select 8 and 16 bits.
///
/// RM section 27.4.2: "10:8 Reserved", which the register's diagram marks "R".
#[test]
fn bits_8_to_10_of_spi_cr2_ignore_writes() {
    let mut b = bench();
    assert_eq!(b.set(reg::CR2, 0x0700).read(reg::CR2), 0);
    assert_eq!(b.set(reg::CR2, 0x0F00).read(reg::CR2), DS);
}

/// SLVFM is kept, and changes nothing for a controller.
///
/// RM section 27.4.2, SLVFM: "Slave fast mode enable".
#[test]
fn slvfm_does_nothing_for_a_controller() {
    let mut b = bench();
    b.set(reg::CR2, BYTES | SLVFM).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::CR2), BYTES | SLVFM);
    let written = b.now();
    b.send(0xA5);
    assert_eq!(b.until(RXNE, true), written + 1 + 16 * HALF);
    assert_eq!(b.receive(), 0xA5);
}

/// A half-word written with frames of 8 bits sends two frames, the
/// low byte first, and a half-word read takes two. Without FRXTH, RXNE
/// waits for both.
///
/// RM section 27.3.9.4: "data packing is used automatically when any read or
/// write 16-bit access is performed on the SPIx_DR register", and "First, SPI
/// uses the pattern stored in the low-order bits of the word being accessed,
/// followed by the high-order bits." Section 27.4.2, FRXTH: "0: RXNE event is
/// generated if the FIFO level is greater than or equal to 1/2 (16-bit)".
#[test]
fn a_half_word_packs_two_frames() {
    let mut b = bench();
    b.set(reg::CR2, 0).set(reg::CR1, CONTROLLER | SPE);
    let written = b.now();
    b.set(reg::DR, 0x1E2D);
    let first_end = written + 1 + 16 * HALF;
    b.at(first_end + 1);
    assert_eq!(b.read(reg::SR) & (RXNE | FRLVL), 1 << 9, "a quarter, no RXNE yet");
    let received = b.until(RXNE, true);
    assert_eq!(received, first_end + 16 * HALF);
    let captures = (0..16).map(|bit| written + 1 + (2 * bit + 1) * HALF);
    let expected: Vec<u8> = [bits(0x2D), bits(0x1E)].concat();
    assert_eq!(b.mosi_at(captures), expected);
    assert_eq!(b.read(reg::DR), 0x1E2D);
}

/// TXE is set while TXFIFO holds two bytes or fewer, and FTLVL gives its level.
/// With TXE clear it takes no more, so it holds three frames of 8 bits.
///
/// RM section 27.3.9.1: "This event is triggered when the TXFIFO level is less
/// than or equal to half of its capacity. OtheRWise TXE is cleared and the
/// TXFIFO is considered as full", and "TXFIFO can only store up to three when
/// the data frame format is not greater than 8 bits." Section 27.4.3, FTLVL:
/// "11: FIFO full (considered as FULL when the FIFO threshold is greater than
/// 1/2)".
#[test]
fn txfifo_takes_three_bytes() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), TXE);
    for (byte, level) in (1..).zip([TXE | 1 << 11, TXE | 2 << 11, 3 << 11]) {
        b.send(byte);
        assert_eq!(b.read(reg::SR) & (TXE | FTLVL), level, "after byte {byte}");
    }
    let text = b.mcu.write(SPI1 + reg::DR, Size::Byte, 4).unwrap_err().to_string();
    assert!(text.contains("SPI1"), "{text}");
    assert!(text.contains("writing SPI_DR with TXFIFO full"), "{text}");
}

/// TXFIFO takes two frames of 16 bits.
///
/// RM section 27.3.9.1: "All SPI data transactions pass through the 32-bit
/// embedded FIFOs."
#[test]
fn txfifo_takes_two_half_words() {
    let mut b = bench();
    b.set(reg::CR2, SIXTEEN).set(reg::CR1, CONTROLLER).set(reg::DR, 0x1122);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), TXE | 2 << 11);
    b.set(reg::DR, 0x3344);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), 3 << 11);
    b.set(reg::CR1, CONTROLLER | SPE).until(BSY, false);
    assert_eq!([b.read(reg::DR), b.read(reg::DR)], [0x1122, 0x3344]);
}

/// The controller starts once SPE is set with TXFIFO holding a frame, and
/// sends frames without a gap while TXFIFO has more. BSY is set until the
/// last ends.
///
/// RM section 27.3.8: "The master at full-duplex (or in any transmit-only mode)
/// starts to communicate when the SPI is enabled and TXFIFO is not empty".
/// Section 27.3.9.2: "The clock signal is provided continuously by the master
/// until TXFIFO becomes empty". Section 27.3.9.1: "When the clock signal runs
/// continuously, the BSY flag stays set between data frames at master".
#[test]
fn frames_follow_each_other_while_txfifo_has_them() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER);
    b.send(0x11).send(0x22).send(0x33);
    let enabled = b.now();
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::SR) & BSY, BSY);
    let idle = b.until(BSY, false);
    let start = enabled + 1;
    assert_eq!(idle, start + 3 * 16 * HALF);
    assert_eq!(b.edges(b.sck, enabled), clock(start, HALF, 24, Level::Low));
    assert_eq!(b.read(reg::SR) & FRLVL, 3 << 9);
    assert_eq!([b.receive(), b.receive(), b.receive()], [0x11, 0x22, 0x33]);
    assert_eq!(b.read(reg::SR) & (FRLVL | RXNE), 0);
}

/// A frame that RXFIFO has no room for is lost, and sets OVR, which a read
/// of SPI_DR followed by one of SPI_SR clears. OVR requests the
/// interrupt with ERRIE.
///
/// RM section 27.3.11.2: "When an overrun condition occurs, the newly
/// received value does not overwrite the previous one in the
/// RXFIFO", and "Clearing the OVR bit is done by a read access to the
/// SPI_DR register followed by a read access to the SPI_SR register."
#[test]
fn a_frame_without_room_sets_ovr() {
    let mut b = bench();
    b.set(reg::CR2, BYTES | ERRIE).set(reg::CR1, CONTROLLER | SPE);
    for byte in 1..=3 {
        b.send(byte);
    }
    for byte in 4..=5 {
        b.until(TXE, true);
        b.send(byte);
    }
    let overrun = b.until(OVR, true);
    assert!(!b.requested(overrun) && b.requested(overrun + 1));
    b.until(BSY, false);
    assert_eq!(b.read(reg::SR) & OVR, OVR, "only a read of SPI_DR first clears it");
    assert_eq!(b.receive(), 1);
    assert_eq!(b.read(reg::SR) & OVR, 0);
    assert_eq!([b.receive(), b.receive(), b.receive()], [2, 3, 4]);
}

/// TXE requests the interrupt with TXEIE, and RXNE with RXNEIE, from the
/// cycle after the flag rises.
///
/// RM table 27-1.
#[test]
fn txe_and_rxne_request_the_interrupt() {
    let mut b = bench();
    b.set(reg::CR2, BYTES | RXNEIE).set(reg::CR1, CONTROLLER | SPE);
    b.send(0x42);
    let received = b.until(RXNE, true);
    assert!(!b.requested(received) && b.requested(received + 1));
    b.receive();
    assert!(!b.requested(b.now() + 1));
    b.set(reg::CR2, BYTES | TXEIE);
    assert!(b.requested(b.now() + 1), "TXE is set with TXFIFO empty");
}

/// A controller whose SSI is low with SSM sets MODF, which clears SPE and
/// MSTR. An access to SPI_SR and then a write to SPI_CR1 clears MODF,
/// and SPE and MSTR cannot be set before.
///
/// RM section 27.3.11.1: "Mode fault occurs when the master device
/// has its internal NSS signal (NSS pin in NSS hardware mode, or SSI bit
/// in NSS software mode) pulled low", "The SPE bit is cleared", "The MSTR
/// bit is cleared", and "Make a read or write access to the SPIx_SR
/// register while the MODF bit is set." "Then write to the SPIx_CR1
/// register."
#[test]
fn ssi_low_in_a_controller_is_a_mode_fault() {
    let mut b = bench();
    b.set(reg::CR2, BYTES | ERRIE).set(reg::CR1, MSTR | SSM | SPE);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), 0);
    assert!(b.requested(b.now() + 1));
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), 0, "no access to SPI_SR yet");
    assert_eq!(b.read(reg::SR) & MODF, MODF);
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), SPE | MSTR);
    assert_eq!(b.read(reg::SR) & MODF, 0);
}

/// With SSOE and without SSM, NSS is low while SPE is set.
///
/// RM section 27.3.5: "The NSS signal is driven low as soon as
/// the SPI is enabled in master mode (SPE=1), and is kept low until the SPI
/// is disabled (SPE =0)."
#[test]
fn ssoe_drives_nss_low_while_spe_is_set() {
    let mut b = bench();
    let nss = b.nss;
    let pull = b.mcu.sim.build(b.bench).driver_add(nss, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(pull, Drive::PullUp);
    b.set(reg::CR2, BYTES | SSOE).set(reg::CR1, MSTR | 2 << 3);
    let later = b.now() + 2;
    assert_eq!(b.at(later).level(nss), Level::High);
    b.set(reg::CR1, MSTR | 2 << 3 | SPE);
    let later = b.now() + 2;
    assert_eq!(b.at(later).level(nss), Level::Low);
    b.set(reg::CR1, MSTR | 2 << 3);
    let later = b.now() + 2;
    assert_eq!(b.at(later).level(nss), Level::High);
}

/// Clearing SPE releases the pins to the GPIO's setting: SCK and MOSI
/// float in alternate-function mode.
///
/// RM section 27.3.9.7, note 1: "If SPI
/// is disabled the SPI peripheral is disconnected from GPIO logic, so the
/// levels at these lines depends on GPIO setting exclusively."
#[test]
fn clearing_spe_releases_the_pins() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | CPOL | SPE);
    b.send(0x81);
    b.until(BSY, false);
    assert_eq!((b.level(b.sck), b.level(b.mosi)), (Level::High, Level::High));
    b.set(reg::CR1, CONTROLLER | CPOL);
    let later = b.now() + 2;
    b.at(later);
    assert_eq!((b.level(b.sck), b.level(b.mosi)), (Level::Floating, Level::Floating));
    assert_eq!(b.receive(), 0x81, "RXFIFO keeps its data");
}

/// A floating MISO at a capture edge is a finding.
///
/// RM section 27.3.6.1: "On the occurrence of clock change type, the data is
/// latched."
#[test]
fn a_floating_miso_is_a_finding() {
    let mut b = board(SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let written = b.now();
    b.send(0);
    let capture = written + 1 + HALF;
    let deadline = b.mcu.time_of_cycle(capture + HALF + 1);
    let text = b.mcu.advance_to(deadline).unwrap_err().to_string();
    assert!(text.contains("SPI1_MISO"), "{text}");
    assert!(text.contains("an SPI controller"), "{text}");
}

/// Settings the model does not cover are faults, and so are the reserved bits.
///
/// RM sections 27.4.1 and 27.4.2.
#[test]
fn unmodelled_settings_are_faults() {
    let mut b = bench();
    for (offset, value, what) in [
        (reg::CR1, CONTROLLER | RXONLY | BIDIMODE, "RXONLY together with BIDIMODE"),
        (reg::CR1, CONTROLLER | 1 << 11, "a reserved bit of SPI_CR1"),
        (reg::CR1, CONTROLLER | 1 << 12, "a reserved bit of SPI_CR1"),
        (reg::CR1, CONTROLLER | 1 << 13, "a reserved bit of SPI_CR1"),
        (reg::CR2, 1 << 3, "a reserved bit of SPI_CR2"),
        (reg::CR2, 1 << 4, "a reserved bit of SPI_CR2"),
        (0x10, 7, "0x10"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains("SPI1") && text.contains(what), "{what}: {text}");
    }
}

/// Receive-only mode (RXONLY) clocks SCK as soon as SPE is set, without
/// waiting for TXFIFO, and MOSI stays an input.
///
/// RM section 27.3.2.3: "The clock signal is generated continuously as long as
/// the SPI is enabled." Section 27.3.9.1: "These FIFOs are used in all SPI
/// modes except for receiver-only mode".
#[test]
fn receive_only_mode_clocks_in_without_txfifo() {
    let mut b = board(SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES);
    let start = b.now() + 1;
    b.answer(b.miso, start, &[0xA5, 0x3C]);
    b.set(reg::CR1, CONTROLLER | RXONLY | SPE);
    let end = start + 16 * HALF;
    assert_eq!(b.until(RXNE, true), end);
    assert_eq!(b.receive(), 0xA5);
    assert_eq!(b.level(b.mosi), Level::Floating);
    // The second frame is under way.
    b.at(end + 3 * HALF).set(reg::CR1, CONTROLLER | RXONLY);
    let text = b.refused(reg::CR1, CONTROLLER | RXONLY | SPE);
    assert!(text.contains("setting SPE before the last frame"), "{text}");
    assert_eq!(b.until(BSY, false), end + 16 * HALF + 1);
    assert_eq!(b.receive(), 0x3C);
    b.at(end + 40 * HALF);
    assert_eq!(b.level(b.sck), Level::Floating);
    assert_eq!(b.edges(b.sck, start)[..32], clock(start, HALF, 16, Level::Low));
    assert_eq!(b.read(reg::SR) & (RXNE | OVR), 0);
}

/// Clearing RXONLY stops the clock too, with SPE still set. SPI_DR takes no
/// data in a receive-only mode, which does not use TXFIFO.
///
/// RM section 27.3.2.3: "The only way to stop the clock is to clear the RXONLY
/// bit or the SPE bit and wait until the incoming pattern from the MISO pin is
/// finished".
#[test]
fn clearing_rxonly_stops_the_clock_after_the_frame() {
    let mut b = board(SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES);
    let start = b.now() + 1;
    b.answer(b.miso, start, &[0x96]);
    b.set(reg::CR1, CONTROLLER | RXONLY | SPE);
    let text = b.mcu.write(SPI1 + reg::DR, Size::Byte, 1).unwrap_err().to_string();
    assert!(text.contains("writing SPI_DR in a receive-only mode"), "{text}");
    b.at(start + 3 * HALF).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.until(BSY, false), start + 16 * HALF);
    assert_eq!(b.receive(), 0x96);
    b.at(start + 40 * HALF);
    assert_eq!(b.edges(b.sck, start), clock(start, HALF, 8, Level::Low));
}

/// RXONLY and BIDIMODE cannot be set together: they choose the direction of
/// the same data line in two different ways.
#[test]
fn rxonly_and_bidimode_together_are_refused() {
    let mut b = bench();
    let text = b.refused(reg::CR1, CONTROLLER | RXONLY | BIDIMODE);
    assert!(text.contains("RXONLY together with BIDIMODE"), "{text}");
}

/// A half-duplex controller that sends drives MOSI and receives nothing: a
/// frame leaves RXFIFO empty and does not set OVR.
///
/// RM section 27.4.1, BIDIOE: "1: Output enabled (transmit-only mode)."
#[test]
fn half_duplex_transmit_does_not_receive() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | BIDIMODE | BIDIOE | SPE);
    let written = b.now();
    b.send(0xC3);
    b.until(BSY, false);
    assert_eq!(b.edges(b.sck, written), clock(written + 1, HALF, 8, Level::Low));
    assert_eq!(b.mosi_at((0..8).map(|bit| written + 1 + (2 * bit + 1) * HALF)), bits(0xC3));
    assert_eq!(b.read(reg::SR) & (RXNE | OVR), 0);
}

/// A half-duplex controller that receives reads the bidirectional line, which
/// is the MOSI pin, and never sets BSY.
///
/// RM section 27.4.1, BIDIOE: "0: Output disabled (receive-only mode)".
/// Section 27.3.10.3: BSY is held low "in the bidirectional receive mode of
/// master mode (MSTR=1, BDM=1 and BDOE=0)".
#[test]
fn half_duplex_receive_reads_mosi_and_keeps_bsy_low() {
    let mut b = board(SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES);
    let start = b.now() + 1;
    b.answer(b.mosi, start, &[0xA5]);
    b.set(reg::CR1, CONTROLLER | BIDIMODE | SPE);
    for half in 1..16 {
        assert_eq!(b.at(start + half * HALF).read(reg::SR) & BSY, 0, "held low during reception");
    }
    let text = b.refused(reg::CR1, CONTROLLER | BIDIMODE | BIDIOE | SPE);
    assert!(text.contains("changing the direction of the transfer"), "{text}");
    b.set(reg::CR1, CONTROLLER | BIDIMODE);
    assert_eq!(b.until(RXNE, true), start + 16 * HALF);
    assert_eq!(b.receive(), 0xA5);
}

/// Pulling NSS low while a controller watches it, with SSM and SSOE clear, is
/// a mode fault, as SSI low is with SSM set.
///
/// RM section 27.3.5: "If the NSS pin is pulled low in this mode, the SPI
/// enters master mode fault state".
#[test]
fn nss_low_is_a_mode_fault_for_a_controller_that_watches_it() {
    let mut b = bench();
    let nss = b.nss;
    let pull = b.mcu.sim.build(b.bench).driver_add(nss, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(pull, Drive::PullUp);
    b.set(reg::CR2, BYTES | ERRIE).set(reg::CR1, MSTR | SPE);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), SPE | MSTR);
    b.mcu.sim.drive(pull, Drive::Low);
    let later = b.now() + 2;
    b.at(later);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), 0);
    assert_eq!(b.read(reg::SR) & MODF, MODF);
    assert!(b.requested(later));
}

/// A mode fault stops a frame that is under way.
///
/// RM section 27.3.11.1: "The SPE bit is cleared. This blocks all output from
/// the device and disables the SPI interface."
#[test]
fn a_mode_fault_stops_the_frame() {
    let mut b = bench();
    let nss = b.nss;
    let driver = b.mcu.sim.build(b.bench).driver_add(nss, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(driver, Drive::High);
    let later = b.now() + 2;
    b.at(later).set(reg::CR2, BYTES).set(reg::CR1, MSTR | 2 << 3 | SPE);
    let start = b.now() + 1;
    b.send(0xFF).at(start + 5 * HALF);
    b.mcu.sim.drive(driver, Drive::Low);
    b.at(start + 6 * HALF);
    assert_eq!(b.read(reg::SR) & (MODF | BSY), MODF);
    assert_eq!(b.level(b.sck), Level::Floating);
    b.at(start + 20 * HALF);
    assert_eq!(b.read(reg::SR) & RXNE, 0);
}

/// Raise HCLK to 48 MHz off the PLL, as RM sections 4.5, 4.8.1 and 8.6 have
/// firmware do it.
fn raise_to_48_mhz(mcu: &mut Standalone) {
    const RCC: u32 = 0x4002_1000;
    const FLASH_ACR: u32 = 0x4002_2000;
    let icscr = mcu.read(RCC + 4, Size::Word).unwrap() & !0xFFFF | 0x90FF; // HSI at 24 MHz
    mcu.write(RCC + 4, Size::Word, icscr).unwrap();
    mcu.write(FLASH_ACR, Size::Word, 1).unwrap(); // LATENCY
    mcu.write(RCC, Size::Word, 1 << 24 | 1 << 8).unwrap(); // PLLON, HSION
    let now = mcu.time_of_cycle(mcu.cycles());
    mcu.advance_to(now + Time::from_us(40)).unwrap(); // tLOCK, at most
    mcu.write(RCC + 8, Size::Word, 2).unwrap(); // SW: the PLL
}

/// SCK faster than 12 MHz is a finding, and 12 MHz itself is not.
///
/// PY32F030 Datasheet V1.8 table 5-35, fSCK: 12 MHz at most, on every part of
/// the series.
#[test]
fn an_sck_above_12_mhz_is_a_finding() {
    let mut b = bench();
    raise_to_48_mhz(&mut b.mcu);
    b.set(reg::CR2, BYTES).set(reg::CR1, MSTR | SSM | SSI | 1 << 3 | SPE); // BR 1: 12 MHz
    b.send(0);
    b.until(RXNE, true);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    b.receive();
    b.set(reg::CR1, MSTR | SSM | SSI | SPE); // BR 0: 24 MHz
    let text = b.mcu.write(SPI1 + reg::DR, Size::Byte, 0).unwrap_err().to_string();
    assert!(text.contains("SPI1_SCK"), "{text}");
    assert!(text.contains("faster than its maximum clock frequency"), "{text}");
}

/// Changes that the manual rules out while SPE is set, or while a frame is
/// under way, are faults.
///
/// RM section 27.3.6.1: "SPI must be disabled (SPE = 0) before CPOL/CPHA is
/// changed." Section 27.4.1: BR, MSTR and LSBFIRST "should not be changed when
/// communication is ongoing". Section 27.3.9.3: "When the SPI is disabled at
/// the master transmitter while a frame transaction is ongoing or next data
/// frame is stored in TXFIFO, the SPI behavior is not guaranteed."
#[test]
fn changes_while_the_spi_works_are_faults() {
    let mut b = bench();
    b.set(reg::CR2, SIXTEEN).set(reg::CR1, CONTROLLER | SPE);
    let text = b.refused(reg::CR1, CONTROLLER | CPOL | SPE);
    assert!(text.contains("changing CPOL or CPHA while SPE is set"), "{text}");
    b.set(reg::DR, 0xFFFF);
    let text = b.refused(reg::CR1, CONTROLLER | 3 << 3 | SPE);
    assert!(text.contains("changing BR, MSTR or LSBFIRST while SPI is busy"), "{text}");
    let text = b.refused(reg::CR1, CONTROLLER);
    assert!(text.contains("clearing SPE while a frame is under way"), "{text}");
}

/// SPI_DR takes no byte with frames of 16 bits.
///
/// RM section 27.4.4: "For 16-bit data frame, the data register is 16-bit".
#[test]
fn a_byte_access_to_spi_dr_with_16_bit_frames_is_a_fault() {
    let mut b = bench();
    b.set(reg::CR2, SIXTEEN).set(reg::CR1, CONTROLLER | SPE);
    let text = b.mcu.write(SPI1 + reg::DR, Size::Byte, 1).unwrap_err().to_string();
    assert!(text.contains("a byte access to SPI_DR with frames of 16 bits"), "{text}");
    let text = b.mcu.read(SPI1 + reg::DR, Size::Byte).unwrap_err().to_string();
    assert!(text.contains("a byte access to SPI_DR with frames of 16 bits"), "{text}");
}

/// Reading more than RXFIFO holds is a finding. Allowed, the read gives what is
/// there with zeroes above.
///
/// RM section 27.3.9.1: "A read access to the SPIx_DR register must be managed
/// by the RXNE event."
#[test]
fn a_read_that_rxfifo_has_too_little_for_is_a_finding() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let text = b.mcu.read(SPI1 + reg::DR, Size::Half).unwrap_err().to_string();
    assert!(text.contains("SPI_DR with too little in RXFIFO"), "{text}");

    let mut b = bench();
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::DR), 0);
    b.send(0xA5).until(BSY, false);
    assert_eq!(b.read(reg::DR), 0xA5);
    assert_eq!(b.read(reg::SR) & (RXNE | FRLVL), 0);
    assert_eq!(b.mcu.sim.findings().len(), 2);
}

/// A word access reaches a 16-bit register, with the 16 bits after it, which
/// take no 1. Only SPI_DR takes a byte.
///
/// RM section 27.4: "The SPI registers have to be accessed by 16 bits and 32
/// bits, and the DR registers support 32 bits, 16 bits and 8 bits."
#[test]
fn registers_take_half_words_and_words() {
    let mut b = bench();
    b.mcu.write(SPI1 + reg::CR2, Size::Word, BYTES).unwrap();
    assert_eq!(b.mcu.read(SPI1 + reg::CR2, Size::Word).unwrap(), BYTES);
    let text = b.mcu.write(SPI1 + reg::CR2, Size::Word, 1 << 16 | BYTES).unwrap_err().to_string();
    assert!(text.contains("a reserved bit of an SPI register"), "{text}");
    let text = b.mcu.read(SPI1 + reg::CR1, Size::Byte).unwrap_err().to_string();
    assert!(text.contains("a byte access to an SPI register other than DR"), "{text}");
}

/// The DMA moves bytes through SPI1 both ways, on the lines that SYSCFG_CFGR3
/// gives its channels.
///
/// RM section 27.3.9.5: "In transmission, a DMA request is issued each time TXE
/// is set to 1. The DMA then writes to the SPIx_DR register. In reception, a
/// DMA request is issued each time RXNE is set to 1. The DMA then reads the
/// SPIx_DR register." Section 10.1.3: DMA1_MAP and DMA2_MAP "00001: SPI1_TX"
/// and "00010: SPI1_RX".
#[test]
fn the_dma_moves_bytes_both_ways() {
    let mut b = bench();
    b.dma(8, 0);
    b.set(reg::CR2, BYTES | RXDMAEN | TXDMAEN).set(reg::CR1, CONTROLLER | SPE);
    let start = b.now();
    b.at(start + 8 * 16 * HALF + 40);
    assert_eq!(b.read(reg::SR) & (BSY | OVR | FRLVL | FTLVL), 0);
    assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x4433_2211));
    assert_eq!(b.mcu.read(0x2000_0204, Size::Word), Ok(0x8877_6655));
    let sck = b.edges(b.sck, start);
    assert_eq!(sck, clock(sck[0].0 - HALF, HALF, 64, Level::Low), "without a gap");
}

/// The DMA packs two frames in each half-word, and with LDMA_TX and LDMA_RX one
/// in the last.
///
/// RM section 27.3.9.6: "If data packing mode is used and the number of data to
/// transfer is not a multiple of two, the LDMA_TX/LDMA_RX bits must be set. The
/// SPI then considers only one data for the transmission or reception to serve
/// the last DMA transfer."
#[test]
fn the_dma_moves_an_odd_number_of_packed_frames() {
    let sent = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    for (br, frames) in [2, 0].into_iter().flat_map(|br| (1..=8).map(move |n| (br, n))) {
        let mut b = bench();
        let items = u32::div_ceil(frames, 2);
        // PSIZE and MSIZE of 16 bits.
        b.dma(items, 0b0101 << 8);
        let odd = if frames % 2 == 1 { LDMA_TX | LDMA_RX } else { 0 };
        b.set(reg::CR2, RXDMAEN | TXDMAEN | odd);
        b.set(reg::CR1, MSTR | SSM | SSI | br << 3 | SPE);
        let start = b.now();
        b.at(start + 8 * 16 * HALF + 40);
        assert_eq!(b.read(reg::SR) & (BSY | OVR | FRLVL | FTLVL), 0, "{frames} frames");
        assert_eq!(b.edges(b.sck, start).len() as u32, 16 * frames);
        let received: Vec<u32> =
            (0..8).map(|at| b.mcu.read(0x2000_0200 + at, Size::Byte).unwrap()).collect();
        let (data, rest) = received.split_at(frames as usize);
        assert_eq!(data, &sent[..frames as usize]);
        assert!(rest.iter().all(|&byte| byte == 0), "{frames} frames: {received:X?}");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// In circular mode, the last half-word of every block has one frame.
///
/// RM section 27.3.9.6, as above.
#[test]
fn the_dma_sends_an_odd_number_of_packed_frames_again_and_again() {
    let mut b = bench();
    b.dma(2, 0b0101 << 8 | 1 << 5);
    b.set(reg::CR2, RXDMAEN | TXDMAEN | LDMA_TX | LDMA_RX).set(reg::CR1, CONTROLLER | SPE);
    let start = b.now();
    b.at(start + 9 * 16 * HALF + 8);
    let edges: Vec<u64> = b.edges(b.sck, start).iter().map(|&(cycle, _)| cycle).collect();
    let captures = edges.iter().step_by(2).take(72);
    let nets = b.mcu.nets();
    let level = |&cycle| nets.level_before(b.mosi, b.mcu.time_of_cycle(cycle));
    let high: Vec<u8> = captures.map(|cycle| u8::from(level(cycle) == Level::High)).collect();
    assert_eq!(high, [0x11, 0x22, 0x33].map(bits).concat().repeat(3));
    assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x0033_2211));
}

/// LDMA_TX and LDMA_RX change only while SPE is clear, and leave the accesses
/// of the CPU alone.
///
/// RM section 27.4.2: "This bit needs to be written when SPE = 0."
#[test]
fn ldma_is_for_the_dma_and_set_before_spe() {
    let mut b = bench();
    b.set(reg::CR2, LDMA_TX | LDMA_RX | TXDMAEN | RXDMAEN).set(reg::CR1, CONTROLLER | SPE);
    b.set(reg::DR, 0x2211);
    b.until(RXNE, true);
    assert_eq!(b.read(reg::DR), 0x2211);
    let text = b.refused(reg::CR2, TXDMAEN | RXDMAEN);
    assert!(text.contains("changing LDMA_TX or LDMA_RX while SPE is set"), "{text}");
}

/// SPI2 has registers, a gate and an interrupt of its own.
///
/// RM section 12.1.3 gives SPI1 interrupt 25, and SPI2 26.
#[test]
fn spi2_is_apart_from_spi1() {
    const SPI2: u32 = 0x4000_3800;
    let mut b = bench();
    b.set(reg::CR2, BYTES | TXEIE);
    let text = b.mcu.read(SPI2 + reg::SR, Size::Half).unwrap_err().to_string();
    assert!(text.contains("with its clock disabled in RCC"), "{text}");
    b.mcu.write(0x4002_103C, Size::Word, 1 << 14).unwrap(); // RCC_APBENR1
    assert_eq!(b.mcu.read(SPI2 + reg::CR2, Size::Half), Ok(0));
    assert_eq!(b.mcu.chip.io.interrupts(b.now() + 1).low() >> 25 & 3, 1);
    b.mcu.write(SPI2 + reg::CR2, Size::Half, TXEIE).unwrap();
    assert_eq!(b.mcu.chip.io.interrupts(b.now() + 1).low() >> 25 & 3, 3);
}

/// No document says what a register does without its clock. `HAL_SPI_DeInit` of
/// Puya's HAL 1.5.0 clears SPE, whether or not the clock has ever been on.
#[test]
fn cr1_at_0_reads_as_0_without_the_clock() {
    const SPI2: u32 = 0x4000_3800;
    let mut b = bench();
    assert_eq!(b.mcu.read(SPI2 + reg::CR1, Size::Word), Ok(0));
    assert_eq!(b.mcu.write(SPI2 + reg::CR1, Size::Word, 0), Ok(()));
    let text = b.mcu.write(SPI2 + reg::CR1, Size::Word, SPE).unwrap_err().to_string();
    assert!(text.contains("clock disabled"), "{text}");
}

/// Board with a W25Q16JV on SPI1, with /CS on PA4 as a GPIO output.
fn flash_board(firmware: &[u8]) -> Bench {
    let mut b = board(firmware);
    let rails = b.mcu.rails;
    let sim = &mut b.mcu.sim;
    let wp = sim.net_add("WP");
    let hold = sim.net_add("HOLD");
    for net in [wp, hold] {
        let driver = sim.build(b.bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::High);
    }
    let pins = w25q16jv::Pins { cs: b.nss, clk: b.sck, di: b.mosi, r#do: b.miso, wp, hold };
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, w25q16jv::Timing::MAX_3V0, &[]);
    let pull = sim.build(b.bench).driver_add(b.nss, Electrical::PLACEHOLDER);
    sim.drive(pull, Drive::PullUp);
    b
}

/// Reads the W25Q16JV's JEDEC ID through SPI1 at fPCLK / 2, and puts the
/// manufacturer ID and then the memory type at 2000_0200h.
const JEDEC_ID: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040 @ RCC_APBENR2: SPI1EN
        ldr r1, =0x1000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA
        movs r1, #0x10
        str r1, [r0, #0x18] @ BSRR: PA4 high
        ldr r1, [r0, #0xC]  @ PUPDR: PA6 pulled up, as DO floats at times
        ldr r2, =0x3000
        bics r1, r2
        ldr r2, =0x1000
        orrs r1, r2
        str r1, [r0, #0xC]
        ldr r1, [r0]        @ MODER: PA4 output, PA5 to PA7 AF0
        ldr r2, =0xFF00
        bics r1, r2
        ldr r2, =0xA900
        orrs r1, r2
        str r1, [r0]
        ldr r3, =0x40013000 @ SPI1
        ldr r1, =0x1000     @ CR2: FRXTH, 8-bit
        strh r1, [r3, #4]
        ldr r1, =0x0344     @ CR1: SSM, SSI, SPE, MSTR, fPCLK / 2
        strh r1, [r3]
        ldr r1, =0x00100000
        str r1, [r0, #0x18] @ BSRR: PA4 low
        movs r1, #0x9F
        strb r1, [r3, #0xC]
        movs r4, #3
    send:
        ldrh r1, [r3, #8]   @ until TXE
        movs r2, #2
        tst r1, r2
        beq send
        movs r1, #0
        strb r1, [r3, #0xC]
        subs r4, #1
        bne send
        bl take             @ the byte for 9Fh
        bl take
        mov r4, r1
        bl take
        mov r5, r1
        bl take
    busy:
        ldrh r1, [r3, #8]
        movs r2, #0x80
        tst r1, r2
        bne busy
        movs r1, #0x10
        str r1, [r0, #0x18] @ BSRR: PA4 high
        lsls r5, r5, #8
        orrs r4, r5
        ldr r2, =0x20000200
        str r4, [r2]
    sleep:
        wfi
        b sleep
    take:
        ldrh r1, [r3, #8]
        movs r2, #1
        tst r1, r2
        beq take
        ldrb r1, [r3, #0xC]
        bx lr
    "
);

/// Firmware reads the W25Q16JV's JEDEC ID through SPI1 at fPCLK / 2 in
/// mode 0: the manufacturer ID EFh, and the memory type 40h of the -IQ.
///
/// W25Q16JV rev H, "Read JEDEC ID (9Fh)", page 47: "The JEDEC assigned
/// Manufacturer ID byte for Winbond (EFh) and two Device ID bytes, Memory
/// Type (ID15-ID8) and Capacity (ID7-ID0) are then shifted out on the
/// falling edge of CLK".
#[test]
fn firmware_reads_the_flash_jedec_id() {
    let mut b = flash_board(JEDEC_ID);
    assert_eq!(b.mcu.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x40EF));
}
