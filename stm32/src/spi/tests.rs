//! SPI1 tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would. SPI1 is on
//! PA4 (NSS), PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF0. Most tests
//! loop MOSI back to MISO through a buffer on the board. HCLK and PCLK run
//! at 12 MHz.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_loader::{EM_ARM, parse_elf};
use microsim_parts::buffer::{Timing, buffer};
use microsim_parts::memory::w25q16jv::{self, Part};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

mod gate;
mod target;
mod ti;

const SPI1: u32 = 0x4001_3000;
const GPIOA: u32 = 0x5000_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;
/// SPI1's interrupt. RM0490 rev 6 table 56.
const IRQ: u32 = 25;

/// A controller with software NSS, SSI high, and SCK at fPCLK / 8: BR 2.
const CONTROLLER: u32 = MSTR | SSM | SSI | 2 << 3;
/// Half a period of SCK with BR 2, in cycles: 2² PCLK periods.
const HALF: u64 = 4;
/// CR2 for 8-bit frames, with RXNE at a byte.
const BYTES: u32 = 7 << 8 | FRXTH;
/// CR2 for 16-bit frames.
const SIXTEEN: u32 = 0xF << 8;

/// SPI1 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "SPI1".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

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

fn on_c031() -> Config {
    Config::new(device()).skip_start_up()
}

/// The board with a chip, running `firmware`, with nothing on SPI1's pins.
fn board(config: Config, firmware: &[u8]) -> Bench {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(firmware, EM_ARM).unwrap()).unwrap();
    let [nss, sck, miso, mosi] = ["PA4", "PA5", "PA6", "PA7"].map(|pin| mcu.pad(pin).unwrap());
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    Bench { mcu, bench, nss, sck, miso, mosi }
}

/// The board sleeping, with SPI1 clocked and on its pins, and MOSI looped
/// back to MISO.
fn bench() -> Bench {
    let mut b = board(on_c031(), SLEEP);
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

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(SPI1 + offset, Size::Half).unwrap()
    }

    /// Write a byte to SPIx_DR.
    fn send(&mut self, byte: u8) -> &mut Self {
        self.mcu.write(SPI1 + reg::DR, Size::Byte, u32::from(byte)).unwrap();
        self
    }

    /// Read a byte from SPIx_DR.
    fn receive(&mut self) -> u8 {
        self.mcu.read(SPI1 + reg::DR, Size::Byte).unwrap() as u8
    }

    /// Run until a bit of `flags` is set in SPIx_SR, or cleared with
    /// `set` false, and return the first cycle at which it reads so.
    fn until(&mut self, flags: u32, set: bool) -> u64 {
        for _ in 0..100_000 {
            if (self.read(reg::SR) & flags != 0) == set {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("SPIx_SR is {:#x}", self.read(reg::SR));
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
        let driver = self.mcu.sim.build(self.bench).add_driver(net, Electrical::PLACEHOLDER);
        for (bit, cycle) in bytes.iter().copied().flat_map(bits).zip((start..).step_by(8)) {
            let drive = if bit == 1 { Drive::High } else { Drive::Low };
            let time = self.mcu.time_of_cycle(cycle);
            self.mcu.schedule_drive(driver, drive, time);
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
/// RM0490 rev 6 section 27.5.6: "If CPOL is reset, the SCK pin has a
/// low-level idle state", and with CPHA reset "the first edge on the SCK
/// pin captures the first data bit transacted". Section 27.9.1, BR: "010:
/// fPCLK/8".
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
/// RM0490 rev 6 section 27.5.6: "If the CPHA bit is set, the second edge on
/// the SCK pin captures the first data bit transacted".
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
/// RM0490 rev 6 section 27.5.6: "If CPOL is set, the SCK pin has a
/// high-level idle state."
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
/// RM0490 rev 6 section 27.9.1: "000: fPCLK/2" to "111: fPCLK/256".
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
/// RM0490 rev 6 section 27.9.1, LSBFIRST: "1: data is transmitted /
/// received with the LSB first".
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

/// DS sets the frame from 4 to 16 bits. Frames over 8 bits take a
/// half-word, and the unused bits of SPIx_DR are ignored when written and
/// read as zero.
///
/// RM0490 rev 6 section 27.9.2, DS: "0011: 4-bit" to "1111: 16-bit".
/// Section 27.9.4: "Unused bits are ignored when writing to the register,
/// and read as zero when the register is read."
#[test]
fn ds_sets_the_frame_size() {
    for (ds, written, read) in [(3u32, 0xFF, 0x0F), (0xB, 0xFABC, 0x0ABC), (0xF, 0x1234, 0x1234)] {
        let mut b = bench();
        b.set(reg::CR2, ds << 8 | FRXTH).set(reg::CR1, CONTROLLER | SPE);
        let at = b.now();
        let size = if ds > 7 { Size::Half } else { Size::Byte };
        b.mcu.write(SPI1 + reg::DR, size, written).unwrap();
        b.until(RXNE, true);
        let rising = b.edges(b.sck, at).iter().filter(|e| e.1 == Level::High).count();
        assert_eq!(rising as u32, ds + 1);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, size).unwrap(), read);
    }
}

/// A DS that is not used reads back as 8-bit.
///
/// RM0490 rev 6 section 27.9.2: "If software attempts to write one of the
/// “Not used” values, they are forced to the value “0111” (8-bit)".
#[test]
fn a_ds_that_is_not_used_is_forced_to_8_bits() {
    let mut b = bench();
    for ds in 0..3 {
        b.set(reg::CR2, FRXTH | ds << 8);
        assert_eq!(b.read(reg::CR2), FRXTH | 7 << 8, "the other bits stay");
    }
}

/// Bit 15 of SPIx_CR2 is reserved. SSOE, NSSP, FRF, LDMA_TX and LDMA_RX may
/// change only while SPE is clear, and DS only while no frame is under way. The
/// other bits may change at any time.
///
/// RM0490 rev 6 section 27.9.2: "Bit 15 Reserved, must be kept at reset
/// value." Section 27.5.7 sets DS and SSOE up before SPE is set, in step 3. Of
/// NSSP and FRF section 27.9.2 says "This bit must be written only when the SPI
/// is disabled", and of LDMA_TX and LDMA_RX "It has to be written when the SPI
/// is disabled".
#[test]
fn spix_cr2_changes_follow_section_27_5_7() {
    let mut b = bench();
    assert_eq!(b.write(reg::CR2, BYTES | 1 << 15), refused("a reserved bit of SPIx_CR2"));
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.write(reg::CR2, BYTES | SSOE), refused("changing SSOE while SPE is set"));
    assert_eq!(b.write(reg::CR2, BYTES | NSSP), refused("changing NSSP while SPE is set"));
    assert_eq!(b.write(reg::CR2, BYTES | FRF), refused("changing FRF while SPE is set"));
    for bit in [LDMA_TX, LDMA_RX] {
        let what = "changing LDMA_TX or LDMA_RX while SPE is set";
        assert_eq!(b.write(reg::CR2, BYTES | bit), refused(what));
    }
    b.set(reg::DR, 0xFFFF).set(reg::CR2, BYTES | TXEIE);
    assert_eq!(b.write(reg::CR2, SIXTEEN), refused("changing DS while SPI is busy"));
}

/// A half-word written with frames of up to 8 bits sends two frames, the
/// low byte first, and a half-word read takes two. Without FRXTH, RXNE
/// waits for both.
///
/// RM0490 rev 6 section 27.5.9, "Data packing": "data packing is used
/// automatically when any read or write 16-bit access is performed on the
/// SPIx_DR register", and "the SPI operates using the pattern stored in the
/// LSB of the accessed word, then with the other half stored in the MSB."
/// Section 27.9.2, FRXTH: "0: RXNE event is generated if the FIFO level is
/// greater than or equal to 1/2 (16-bit)".
#[test]
fn a_half_word_packs_two_frames() {
    let mut b = bench();
    b.set(reg::CR2, 7 << 8).set(reg::CR1, CONTROLLER | SPE);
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

/// TXFIFO takes data while TXE is set, which is while it holds two bytes or
/// fewer, so three single bytes, or four as two half-words. FTLVL gives its
/// level.
///
/// RM0490 rev 6 section 27.5.10: "The TXE flag is set when transmission
/// TXFIFO has enough space to store data to send" and "stays high until the
/// TXFIFO level is lower or equal to 1/2 of the FIFO depth". Section
/// 27.9.3, FTLVL: "11: FIFO full (considered as FULL when the FIFO
/// threshold is greater than 1/2)". Section 27.5.9: "Otherwise TXE is cleared
/// and the TXFIFO is considered as full. In this way, RXFIFO can store up to
/// four data frames, whereas TXFIFO can only store up to three when the data
/// frame format is not greater than 8 bits."
#[test]
fn txe_and_ftlvl_follow_txfifo() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), TXE);
    let levels = [TXE | 1 << 11, TXE | 2 << 11, 3 << 11];
    for (byte, level) in (1..).zip(levels) {
        b.send(byte);
        assert_eq!(b.read(reg::SR) & (TXE | FTLVL), level, "after byte {byte}");
    }
    assert_eq!(
        b.mcu.write(SPI1 + reg::DR, Size::Byte, 4),
        refused("writing SPIx_DR with TXFIFO full")
    );
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER);
    b.set(reg::DR, 0x0201).set(reg::DR, 0x0403);
    assert_eq!(b.read(reg::SR) & (TXE | FTLVL), 3 << 11);
}

/// The controller starts once SPE is set with TXFIFO holding a frame, and
/// sends frames without a gap while TXFIFO has more. BSY is set until the
/// last ends.
///
/// RM0490 rev 6 section 27.5.8: "The master at full-duplex (or in any
/// transmit-only mode) starts to communicate when the SPI is enabled and
/// TXFIFO is not empty". Section 27.5.9: "The clock signal is provided
/// continuously by the master until TXFIFO becomes empty". Section 27.5.10:
/// "When the next transmission can be handled immediately by the master
/// [...] the BSY flag remains set to '1' between transfers".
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
/// of SPIx_DR followed by one of SPIx_SR clears. OVR requests the
/// interrupt with ERRIE.
///
/// RM0490 rev 6 section 27.5.11: "When an overrun condition occurs, the
/// newly received value does not overwrite the previous one in the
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
    assert_eq!(b.read(reg::SR) & OVR, OVR, "only a read of SPIx_DR first clears it");
    assert_eq!(b.receive(), 1);
    assert_eq!(b.read(reg::SR) & OVR, 0);
    assert_eq!([b.receive(), b.receive(), b.receive()], [2, 3, 4]);
}

/// TXE requests the interrupt with TXEIE, and RXNE with RXNEIE, from the
/// cycle after the flag rises.
///
/// RM0490 rev 6 table 136.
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
/// MSTR. An access to SPIx_SR and then a write to SPIx_CR1 clears MODF,
/// and SPE and MSTR cannot be set before.
///
/// RM0490 rev 6 section 27.5.11: "Mode fault occurs when the master device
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
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), 0, "no access to SPIx_SR yet");
    assert_eq!(b.read(reg::SR) & MODF, MODF);
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::CR1) & (SPE | MSTR), SPE | MSTR);
    assert_eq!(b.read(reg::SR) & MODF, 0);
}

/// With SSOE and without SSM, NSS is low while SPE is set.
///
/// RM0490 rev 6 section 27.5.5: "The NSS signal is driven low as soon as
/// the SPI is enabled in master mode (SPE=1), and is kept low until the SPI
/// is disabled (SPE =0)."
#[test]
fn ssoe_drives_nss_low_while_spe_is_set() {
    let mut b = bench();
    let nss = b.nss;
    let pull = b.mcu.sim.build(b.bench).add_driver(nss, Electrical::PLACEHOLDER);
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

/// With NSSP, NSS falls a period of SCK before the edge that samples the first
/// bit of a frame, rises a period after the one that samples the last, and
/// stays high for a period between frames.
///
/// RM0490 rev 6 section 27.5.12: "an NSS pulse is generated between two
/// consecutive data frame transfers when NSS stays at high level for the
/// duration of one clock period at least", and figure 293 has the times.
/// Section 27.9.2, NSSP: "In the case of a single data transfer, it forces the
/// NSS pin high level after the transfer."
#[test]
fn nssp_pulses_nss_between_frames() {
    for cpol in [0, CPOL] {
        let mut b = bench();
        b.set(reg::CR2, BYTES | SSOE | NSSP).set(reg::CR1, MSTR | 2 << 3 | cpol | SPE);
        let settled = b.now() + 2;
        b.at(settled);
        assert_eq!(b.level(b.nss), Level::High);
        let written = b.now();
        b.send(0xA5).send(0x3C);
        let period = 2 * HALF;
        let first = written + 1 + period;
        let next = first + 10 * period;
        let idle = b.until(BSY, false);
        assert_eq!(idle, next + 9 * period, "once NSS has been high for a period");
        let nss = [
            (first - period, Level::Low),
            (first + 8 * period, Level::High),
            (next - period, Level::Low),
            (next + 8 * period, Level::High),
        ];
        assert_eq!(b.edges(b.nss, written), nss);
        let level = if cpol == 0 { Level::Low } else { Level::High };
        let frames = [first, next].map(|sample| clock(sample - HALF, HALF, 8, level));
        assert_eq!(b.edges(b.sck, written), frames.concat());
        assert_eq!((b.receive(), b.receive()), (0xA5, 0x3C));
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// With CPHA, NSSP does nothing.
///
/// RM0490 rev 6 section 27.9.2, NSSP: "It has no meaning if CPHA = ’1’".
#[test]
fn nssp_does_nothing_with_cpha() {
    let mut b = bench();
    b.set(reg::CR2, BYTES | SSOE | NSSP).set(reg::CR1, MSTR | 2 << 3 | CPHA | SPE);
    let written = b.now() + 2;
    b.at(written).send(1).send(2).until(BSY, false);
    assert_eq!(b.edges(b.nss, written), []);
    assert_eq!(b.edges(b.sck, written), clock(written + 1, HALF, 16, Level::Low));
}

/// Clearing SPE before the next frame of a receive-only mode with NSS pulses is
/// the same finding as without: SCK has not sampled a bit since RXNE rose.
///
/// ES0568 rev 4 section 2.10.1, as in
/// [`clearing_spe_right_after_rxne_rises_is_a_finding`].
#[test]
fn clearing_spe_in_an_nss_pulse_after_rxne_rises_is_a_finding() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES | SSOE | NSSP);
    let start = b.now() + 1 + HALF;
    b.answer(b.miso, start, &[0; 2]);
    b.set(reg::CR1, MSTR | 2 << 3 | RXONLY | SPE);
    let received = b.until(RXNE, true);
    assert_eq!(received, start + 16 * HALF);
    b.at(received + 2 * HALF);
    let text = b.write(reg::CR1, MSTR | 2 << 3 | RXONLY).unwrap_err().to_string();
    assert!(text.contains("ES0568 rev 4 section 2.10.1"), "{text}");
}

/// Clearing SPE releases the pins to the GPIO's setting: SCK and MOSI
/// float in alternate-function mode.
///
/// RM0490 rev 6 section 27.5.9, "Communication diagrams", note 1: "If SPI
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
/// RM0490 rev 6 section 27.5.6: "Data are latched on each occurrence of
/// this clock transition type."
#[test]
fn a_floating_miso_is_a_finding() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let written = b.now();
    b.send(0);
    let capture = written + 1 + HALF;
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(capture + HALF + 1));
    let finding = ComponentFault::Finding {
        kind: FindingKind::FloatingInput,
        net: Some("SPI1_MISO_IN".into()),
        time: b.mcu.time_of_cycle(capture),
        by: "an SPI controller",
    };
    assert_eq!(result, Err(in_u1(finding)));
}

/// Settings the model does not cover are faults, and so are the changes
/// section 27.9 rules out while SPE is set or the SPI is busy.
///
/// RM0490 rev 6 section 27.5.6: "Prior to changing the CPOL/CPHA bits the
/// SPI must be disabled by resetting the SPE bit." Section 27.5.7: "RXONLY and
/// BIDIMODE cannot be set at the same time". Section 27.9.1: BR,
/// MSTR and LSBFIRST "should not be changed when communication is ongoing".
/// Section 27.9: "The peripheral registers can be accessed by half-words
/// (16-bit) or words (32-bit). SPI_DR in addition can be accessed by 8-bit
/// access."
#[test]
fn unmodelled_settings_are_faults() {
    let mut b = bench();
    assert_eq!(b.write(reg::CR1, CONTROLLER | CRCEN), refused("SPI CRC (CRCEN, CRCNEXT)"));
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | RXONLY | BIDIMODE),
        refused("RXONLY together with BIDIMODE")
    );
    assert_eq!(
        b.write(reg::CR2, FRF | 4 << 8),
        refused("TI mode (FRF) with frames of 4 or 5 bits")
    );
    assert_eq!(b.write(reg::I2SCFGR, 1 << 11), refused("I2S mode (I2SMOD)"));
    assert_eq!(
        b.mcu.read(SPI1 + reg::CR1, Size::Byte),
        refused("a byte access to an SPI register other than DR")
    );
    b.set(reg::CR2, 0xF << 8).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(
        b.mcu.write(SPI1 + reg::DR, Size::Byte, 1),
        refused("a byte write to SPIx_DR with frames of more than 8 bits")
    );
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | CPOL | SPE),
        refused("changing CPOL or CPHA while SPE is set")
    );
    b.set(reg::DR, 0xFFFF);
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | 3 << 3 | SPE),
        refused("changing BR, MSTR or LSBFIRST while SPI is busy")
    );
    assert_eq!(
        b.write(reg::CR1, CONTROLLER),
        refused("clearing SPE while a frame is under way or waits in TXFIFO")
    );
}

/// Receive-only mode (RXONLY) clocks SCK as soon as SPE is set, without
/// waiting for TXFIFO, and MOSI stays an input. BSY is set until the end of the
/// frame in which SPE is cleared.
///
/// RM0490 rev 6 section 27.5.2: "In the master configuration, the MOSI output
/// is disabled and the pin can be used as a GPIO. The clock signal is generated
/// continuously as long as the SPI is enabled." Section 27.5.8: "the clock
/// starts running immediately after SPI is enabled."
#[test]
fn receive_only_mode_clocks_in_without_txfifo() {
    let mut b = board(on_c031(), SLEEP);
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
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | RXONLY | SPE),
        refused("setting SPE before the last frame since it was cleared has ended")
    );
    assert_eq!(b.until(BSY, false), end + 16 * HALF + 1);
    assert_eq!(b.receive(), 0x3C);
    b.at(end + 40 * HALF);
    assert_eq!(b.level(b.sck), Level::Floating);
    assert_eq!(b.edges(b.sck, start)[..32], clock(start, HALF, 16, Level::Low));
    assert_eq!(b.read(reg::SR) & (RXNE | OVR), 0);
}

/// Clearing RXONLY stops the clock too, with SPE still set. SPIx_DR takes no
/// data in a receive-only mode, as no document says what becomes of it.
///
/// RM0490 rev 6 section 27.5.2: "The only way to stop the clock is to clear the
/// RXONLY bit or the SPE bit and wait until the incoming pattern from the MISO
/// pin is finished".
#[test]
fn clearing_rxonly_stops_the_clock_after_the_frame() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES);
    let start = b.now() + 1;
    b.answer(b.miso, start, &[0x96]);
    b.set(reg::CR1, CONTROLLER | RXONLY | SPE);
    assert_eq!(
        b.mcu.write(SPI1 + reg::DR, Size::Byte, 1),
        refused("writing SPIx_DR in a receive-only mode")
    );
    b.at(start + 3 * HALF).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.until(BSY, false), start + 16 * HALF);
    assert_eq!(b.receive(), 0x96);
    b.at(start + 40 * HALF);
    assert_eq!(b.edges(b.sck, start), clock(start, HALF, 8, Level::Low));
}

/// A receive-only mode has to end before the last bit of a frame starts.
///
/// RM0490 rev 6 section 27.5.9: "This must occur in specific time window within
/// last data frame transaction just between the sampling time of its first bit
/// and before its last bit transfer starts (in order to receive a complete
/// number of expected data frames and to prevent any additional “dummy” data
/// reading after the last valid data frame)."
#[test]
fn a_receive_only_mode_ends_before_the_last_bit() {
    for (after, in_time) in [(14 * HALF - 1, true), (14 * HALF, false)] {
        for cr1 in [CONTROLLER | RXONLY, CONTROLLER | SPE] {
            let mut b = board(on_c031(), SLEEP);
            b.set_up();
            b.set(reg::CR2, BYTES);
            let start = b.now() + 1;
            b.answer(b.miso, start, &[0x96]);
            b.set(reg::CR1, CONTROLLER | RXONLY | SPE).at(start + after);
            let late = "ending a receive-only mode (SPE, RXONLY) once the last bit of a frame \
                        has started";
            assert_eq!(b.write(reg::CR1, cr1), if in_time { Ok(()) } else { refused(late) });
        }
    }
}

/// Clearing SPE between the rise of RXNE and the next sampling edge of SCK is a
/// finding.
///
/// ES0418 rev 6 section 2.14.1 and ES0568 rev 4 section 2.10.1: "The BSY flag
/// may remain high upon disabling the SPI while operating in: [...] master
/// receive-only mode (simplex receive or half-duplex bidirectional receive
/// phase) and an SCK strobing edge has not occurred since the transition of the
/// RXNE flag from low to high."
#[test]
fn clearing_spe_right_after_rxne_rises_is_a_finding() {
    for (cpha, after, fine) in
        [(0, 0, false), (0, HALF - 1, false), (0, HALF, true), (CPHA, 2 * HALF - 2, false)]
    {
        let mut b = board(on_c031(), SLEEP);
        b.set_up();
        b.set(reg::CR2, BYTES);
        let (miso, first) = (b.miso, b.now() + 1);
        b.answer(miso, first, &[0; 3]);
        b.set(reg::CR1, CONTROLLER | cpha | RXONLY | SPE);
        let received = b.until(RXNE, true);
        b.at(received + after);
        let result = b.write(reg::CR1, CONTROLLER | cpha | RXONLY);
        if fine {
            assert_eq!(result, Ok(()));
        } else {
            let text = result.unwrap_err().to_string();
            assert!(text.contains("ES0568 rev 4 section 2.10.1"), "{text}");
        }
    }
}

/// A half-duplex controller that sends drives MOSI and receives nothing: a
/// frame leaves RXFIFO empty and does not set OVR.
///
/// RM0490 rev 6 section 27.9.1, BIDIOE: "1: Output enabled (transmit-only
/// mode)".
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
/// is the MOSI pin.
///
/// RM0490 rev 6 section 27.9.1, BIDIOE: "0: Output disabled (receive-only
/// mode)", and "In master mode, the MOSI pin is used".
#[test]
fn half_duplex_receive_reads_mosi() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES);
    let start = b.now() + 1;
    b.answer(b.mosi, start, &[0xA5]);
    b.set(reg::CR1, CONTROLLER | BIDIMODE | SPE);
    assert_eq!(b.at(start + 13 * HALF).read(reg::SR) & BSY, BSY);
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | BIDIMODE | BIDIOE | SPE),
        refused(
            "changing the direction of the transfer (BIDIMODE, BIDIOE, RXONLY) while SPI is busy"
        )
    );
    b.set(reg::CR1, CONTROLLER | BIDIMODE);
    assert_eq!(b.until(RXNE, true), start + 16 * HALF);
    assert_eq!(b.receive(), 0xA5);
    assert_eq!(b.until(BSY, false), start + 16 * HALF + 1);
}

/// Pulling NSS low while a controller watches it, with SSM and SSOE clear, is
/// a mode fault, as SSI low is with SSM set.
///
/// RM0490 rev 6 section 27.5.5: "If the NSS pin is pulled low in this mode, the
/// SPI enters master mode fault state".
#[test]
fn nss_low_is_a_mode_fault_for_a_controller_that_watches_it() {
    let mut b = bench();
    let nss = b.nss;
    let pull = b.mcu.sim.build(b.bench).add_driver(nss, Electrical::PLACEHOLDER);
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
/// RM0490 rev 6 section 27.5.11: "The SPE bit is cleared. This blocks all
/// output from the device and disables the SPI interface."
#[test]
fn a_mode_fault_stops_the_frame() {
    let mut b = bench();
    let nss = b.nss;
    let driver = b.mcu.sim.build(b.bench).add_driver(nss, Electrical::PLACEHOLDER);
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

/// Reading more than RXFIFO holds is a finding. Allowed, the read gives what is
/// there with zeroes above.
///
/// RM0490 rev 6 section 27.5.9: "A read access to the SPIx_DR register must be
/// managed by the RXNE event."
#[test]
fn a_read_that_rxfifo_has_too_little_for_is_a_finding() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let text = b.mcu.read(SPI1 + reg::DR, Size::Half).unwrap_err().to_string();
    assert!(text.contains("SPIx_DR with too little in RXFIFO"), "{text}");

    let mut b = bench();
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.read(reg::DR), 0);
    b.send(0xA5).until(BSY, false);
    assert_eq!(b.read(reg::DR), 0xA5);
    assert_eq!(b.read(reg::SR) & (RXNE | FRLVL), 0);
    assert_eq!(b.mcu.sim.findings().len(), 2);
}

/// A word access reaches a 16-bit register, with the 16 bits after it,
/// which take no 1.
///
/// RM0490 rev 6 section 27.9: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)."
#[test]
fn a_word_access_reaches_the_register() {
    let mut b = bench();
    b.mcu.write(SPI1 + reg::CR2, Size::Word, BYTES).unwrap();
    assert_eq!(b.mcu.read(SPI1 + reg::CR2, Size::Word).unwrap(), BYTES);
    assert_eq!(
        b.mcu.write(SPI1 + reg::CR2, Size::Word, 1 << 16 | BYTES),
        refused("a reserved bit of an SPI register")
    );
}

/// Board with a W25Q16JV on SPI1, with /CS on PA4 as a GPIO output.
fn flash_board(firmware: &[u8]) -> Bench {
    let mut b = board(on_c031(), firmware);
    let rails = b.mcu.rails;
    let sim = &mut b.mcu.sim;
    let wp = sim.add_net("WP");
    let hold = sim.add_net("HOLD");
    for net in [wp, hold] {
        let driver = sim.build(b.bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::High);
    }
    let pins = w25q16jv::Pins { cs: b.nss, clk: b.sck, di: b.mosi, r#do: b.miso, wp, hold };
    let u2 = sim.add_component("U2", Some("W25Q16JV"));
    sim.set_rails(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, w25q16jv::Timing::MAX_3V0, &[]);
    let pull = sim.build(b.bench).add_driver(b.nss, Electrical::PLACEHOLDER);
    sim.drive(pull, Drive::PullUp);
    b
}

/// Reads the W25Q16JV's JEDEC ID through SPI1 at fPCLK / 2, and shows the
/// manufacturer ID on PB0 to PB7 and the memory type on PB8 to PB15.
const JEDEC_ID: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA, GPIOB
        movs r1, #3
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
        ldr r2, =0x50000400 @ GPIOB_MODER: outputs
        ldr r1, =0x55555555
        str r1, [r2]
        ldr r3, =0x40013000 @ SPI1
        ldr r1, =0x1700     @ CR2: FRXTH, 8-bit
        strh r1, [r3, #4]
        ldr r1, =0x0344     @ CR1: SSM, SSI, SPE, MSTR, fPCLK / 2
        strh r1, [r3]
        ldr r1, =0x00100000
        str r1, [r0, #0x18] @ BSRR: PA4 low
        movs r1, #0x9F
        strb r1, [r3, #0xC]
        movs r1, #0
        strb r1, [r3, #0xC]
        strb r1, [r3, #0xC]
        strb r1, [r3, #0xC]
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
        ldr r2, =0x50000414 @ GPIOB_ODR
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
    let shown = (0..16).fold(0u16, |word, bit| {
        let pin = b.mcu.pad(&format!("PB{bit}")).unwrap();
        match b.mcu.nets().level(pin) {
            Level::High => word | 1 << bit,
            Level::Low => word,
            level => panic!("PB{bit} is {level:?}"),
        }
    });
    assert_eq!(shown, 0x40EF);
}

/// Clearing SPE while a frame waits in TXFIFO, with TXE clear, is a fault.
///
/// ES0418 rev 6 section 2.14.1 and ES0568 rev 4 section 2.10.1: "The BSY
/// flag may remain high upon disabling the SPI while operating in: master
/// transmit mode and the TXE flag is low (data register full)."
#[test]
fn clearing_spe_while_txe_is_clear_is_a_fault() {
    let mut b = bench();
    b.set(reg::CR1, CONTROLLER | SPE).set(reg::DR, 0xFFFF).set(reg::DR, 0xFFFF);
    assert_eq!(b.read(reg::SR) & TXE, 0);
    assert_eq!(
        b.write(reg::CR1, CONTROLLER),
        refused("clearing SPE while a frame is under way or waits in TXFIFO")
    );
}
