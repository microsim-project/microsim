//! SPI tests against the CH32V003 Reference Manual V1.9 ("RM") and the CH32V003
//! Datasheet V1.8 ("DS"), at the pins of a whole chip whose core runs a loop.
//!
//! SCK is on PC5, MOSI on PC6, MISO on PC7 and NSS on PC1: DS table 2-1. HCLK
//! is at the 8 MHz after a reset, and SCK at 500 kHz with BR at 011, so that a
//! bit lasts 2 us.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_stm32::spi::f4::*;

use crate::ch32v003::Standalone;
use crate::testing::*;

const SPI1: u32 = 0x4001_3000;
const HSCR: u32 = 0x24;
const DMA1: u32 = 0x4002_0000;
const RCC_AHBPCENR: u32 = 0x4002_1014;
const IRQ: u32 = 33;

/// GPIOx_CFGLR's four bits of a pin.
const FLOATING: u32 = 0b0100;
const MULTIPLEXED: u32 = 0b1011;

/// HCLK / 16.
const SLOW: u32 = 0b011 << 3;
const BIT: Time = Time::from_us(2);
/// A controller whose NSS pin is free.
const CONTROLLER: u32 = MSTR | SSM | SSI | SLOW;

/// A chip with the clocks of the ports and of SPI1 on, and the pins `outputs`
/// of port C multiplexed.
fn spi(outputs: &[u32]) -> Standalone {
    let mut mcu = chip();
    set(&mut mcu, RCC_APB2PCENR, 1 << 12 | 0b11_0101);
    pins_set_up(&mut mcu, GPIOC, &[1, 5, 6, 7], FLOATING);
    pins_set_up(&mut mcu, GPIOC, outputs, MULTIPLEXED);
    mcu
}

/// SPI1 as a controller with `cr1`, enabled, and a driver on MISO.
fn controller(cr1: u32) -> (Standalone, DriverId) {
    let mut mcu = spi(&[5, 6]);
    let miso = bench(&mut mcu, "PC7");
    mcu.drive(miso, Drive::Low);
    reg_set(&mut mcu, reg::CR1, CONTROLLER | cr1);
    reg_set(&mut mcu, reg::CR1, CONTROLLER | cr1 | SPE);
    (mcu, miso)
}

#[track_caller]
fn reg_set(mcu: &mut Standalone, offset: u32, value: u32) {
    set(mcu, SPI1 + offset, value);
}

#[track_caller]
fn reg_read(mcu: &mut Standalone, offset: u32) -> u32 {
    read(mcu, SPI1 + offset)
}

fn drive(mcu: &mut Standalone, driver: DriverId, high: bool) {
    mcu.drive(driver, if high { Drive::High } else { Drive::Low });
}

/// The bits of `data`, of which there are `count`, the highest first.
fn bits(data: u32, count: u32) -> Vec<bool> {
    (0..count).rev().map(|bit| data >> bit & 1 != 0).collect()
}

/// Put `data` on `miso` as a target would, from the start of a frame on: each
/// bit a quarter of a bit before the edge that a controller captures it at.
fn answer(mcu: &mut Standalone, miso: DriverId, data: &[bool], cpha: bool) {
    let quarter = Time::from_ns(500);
    let start = mcu.now() + if cpha { quarter * 3 } else { quarter };
    for (index, &bit) in (0..).zip(data) {
        let drive = if bit { Drive::High } else { Drive::Low };
        mcu.driver_schedule(miso, drive, start + BIT * index);
    }
    wait(mcu, BIT * data.len() as u64 + quarter * 3);
}

/// The times at which `pad` went to `level` since `since`.
fn edges(mcu: &Standalone, pad: &str, level: Level, since: Time) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap()).iter();
    history.filter(|&&(time, to)| time > since && to == level).map(|&(time, _)| time).collect()
}

/// What `pad` had just before each of `times`.
fn sampled(mcu: &Standalone, pad: &str, times: &[Time]) -> Vec<bool> {
    let net = mcu.pad(pad).unwrap();
    times.iter().map(|&time| mcu.nets().level_before(net, time) == Level::High).collect()
}

fn requested(mcu: &Standalone) -> bool {
    mcu.chip.io.interrupts(mcu.cycles()).low() >> IRQ & 1 != 0
}

/// RM table 14-2.
#[test]
fn registers_read_their_reset_values() {
    let mut mcu = spi(&[]);
    let offsets = [reg::CR1, reg::CR2, reg::SR, reg::DR, reg::CRCPR, reg::RXCRCR, reg::TXCRCR];
    let values = offsets.map(|offset| reg_read(&mut mcu, offset));
    assert_eq!(values, [0, 0, 2, 0, 7, 0, 0]);
}

/// RM section 14.3.1: SCK is high in the idle state with CPOL, and data is
/// sampled at the second edge with CPHA, or else at the first. RM figures 14-2
/// to 14-5: the MSB comes first.
#[test]
fn a_controller_exchanges_a_byte_in_each_mode() {
    for mode in [0, CPOL, CPHA, CPOL | CPHA] {
        let (mut mcu, miso) = controller(mode);
        let (cpha, idle_high) = (mode & CPHA != 0, mode & CPOL != 0);
        wait(&mut mcu, BIT);
        let idle = if idle_high { Level::High } else { Level::Low };
        assert_eq!(level(&mcu, "PC5"), idle, "mode {mode}");
        let start = mcu.now();
        reg_set(&mut mcu, reg::DR, 0xA7);
        answer(&mut mcu, miso, &bits(0x53, 8), cpha);
        wait(&mut mcu, BIT);
        assert_eq!(reg_read(&mut mcu, reg::DR), 0x53, "mode {mode}");
        let captures = if cpha == idle_high { Level::High } else { Level::Low };
        let captures = edges(&mcu, "PC5", captures, start);
        assert_eq!(sampled(&mcu, "PC6", &captures), bits(0xA7, 8), "mode {mode}");
        assert_eq!(level(&mcu, "PC5"), idle, "mode {mode}");
    }
}

/// RM section 14.3.1: with DFF a frame has 16 bits, and with LSBFIRST the LSB
/// comes first.
#[test]
fn a_frame_can_have_16_bits_and_the_lowest_bit_first() {
    for lsb_first in [0, LSBFIRST] {
        let (mut mcu, miso) = controller(DFF | lsb_first);
        let order = |data| {
            let mut bits = bits(data, 16);
            if lsb_first != 0 {
                bits.reverse();
            }
            bits
        };
        let start = mcu.now();
        reg_set(&mut mcu, reg::DR, 0xA703);
        answer(&mut mcu, miso, &order(0x5311), false);
        wait(&mut mcu, BIT);
        assert_eq!(reg_read(&mut mcu, reg::DR), 0x5311);
        let captures = edges(&mcu, "PC5", Level::High, start);
        assert_eq!(sampled(&mcu, "PC6", &captures), order(0xA703));
    }
}

/// RM section 14.3.1: BR has SCK at HCLK / 2 to HCLK / 256.
#[test]
fn br_divides_hclk() {
    for br in 0..8 {
        let mut mcu = spi(&[5, 6]);
        let miso = bench(&mut mcu, "PC7");
        mcu.drive(miso, Drive::Low);
        reg_set(&mut mcu, reg::CR1, MSTR | SSM | SSI | br << 3 | SPE);
        reg_set(&mut mcu, reg::DR, 0);
        let start = mcu.now();
        wait(&mut mcu, Time::from_ns(125) * (2 << br) * 9);
        let rises = edges(&mcu, "PC5", Level::High, start);
        assert_eq!(rises.len(), 8, "{br}");
        assert_eq!(rises[7] - rises[0], Time::from_ns(125) * (2 << br) * 7, "{br}");
    }
}

/// RM section 14.2.2: TXE is set as the data goes to the shift register, and
/// RXNE "when the last sample clock edge of the data word comes". RM section
/// 14.3.3: BSY is set while the SPI communicates, and reading SPI_DATAR clears
/// RXNE.
#[test]
fn the_flags_follow_a_frame() {
    let (mut mcu, _) = controller(0);
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);
    reg_set(&mut mcu, reg::DR, 0x12);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE | BSY);
    reg_set(&mut mcu, reg::DR, 0x34);
    assert_eq!(reg_read(&mut mcu, reg::SR), BSY);
    // The last bit is sampled 15 us after the start, and the next frame starts
    // after 16.
    wait(&mut mcu, Time::from_us(13));
    assert_eq!(reg_read(&mut mcu, reg::SR), BSY);
    wait(&mut mcu, Time::from_us(2) - Time::from_ns(500));
    assert_eq!(reg_read(&mut mcu, reg::SR), BSY | RXNE);
    reg_read(&mut mcu, reg::DR);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE | BSY);
    wait(&mut mcu, Time::from_us(16));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE | RXNE);
}

/// RM section 14.2.7: data that comes while the receive buffer is full sets
/// OVR. "Reading the data register and then reading the status register will
/// eliminate this bit."
#[test]
fn an_overrun_is_cleared_by_reading_the_data_and_then_the_status() {
    let (mut mcu, miso) = controller(0);
    drive(&mut mcu, miso, true);
    reg_set(&mut mcu, reg::DR, 0);
    wait(&mut mcu, BIT * 9);
    drive(&mut mcu, miso, false);
    reg_set(&mut mcu, reg::DR, 0);
    wait(&mut mcu, BIT * 9);
    assert_eq!(reg_read(&mut mcu, reg::SR) & (OVR | RXNE), OVR | RXNE);
    assert_eq!(reg_read(&mut mcu, reg::SR) & OVR, OVR);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0xFF);
    reg_read(&mut mcu, reg::SR);
    assert_eq!(reg_read(&mut mcu, reg::SR) & (OVR | RXNE), 0);
}

/// RM section 14.2.7: a controller whose NSS pin is pulled low has a mode
/// fault, and MSTR is cleared (section 14.2.1). MODF is cleared by an access to
/// SPI_STATR and then a write of SPI_CTLR1.
#[test]
fn an_nss_that_falls_is_a_mode_fault() {
    let mut mcu = spi(&[5, 6]);
    let nss = bench(&mut mcu, "PC1");
    mcu.drive(nss, Drive::High);
    wait(&mut mcu, BIT);
    reg_set(&mut mcu, reg::CR2, ERRIE);
    reg_set(&mut mcu, reg::CR1, MSTR | SLOW | SPE);
    wait(&mut mcu, BIT);
    assert_eq!((reg_read(&mut mcu, reg::SR), requested(&mcu)), (TXE, false));
    mcu.drive(nss, Drive::Low);
    wait(&mut mcu, BIT);
    assert_eq!((reg_read(&mut mcu, reg::SR), requested(&mcu)), (TXE | MODF, true));
    assert_eq!(reg_read(&mut mcu, reg::CR1), SLOW);
    // Whether it can set SPE and MSTR at the same time is not known.
    refused(&mut mcu, SPI1 + reg::CR1, MSTR | SLOW | SPE, "clears MODF");
}

#[test]
fn a_write_of_ctlr1_clears_modf() {
    let mut mcu = spi(&[]);
    reg_set(&mut mcu, reg::CR1, MSTR | SSM | SPE);
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE | MODF);
    reg_set(&mut mcu, reg::CR1, SSM | SSI);
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);
    reg_set(&mut mcu, reg::CR1, MSTR | SSM | SSI | SPE);
    assert_eq!(reg_read(&mut mcu, reg::CR1), MSTR | SSM | SSI | SPE);
}

/// RM section 14.2.1: with SSOE the NSS pin is pulled down by a controller. RM
/// section 7.2.11: SPI1_RM moves NSS from PC1 to PC0.
#[test]
fn a_controller_drives_nss_with_ssoe() {
    for (remap, pad, number) in [(0, "PC1", 1), (1, "PC0", 0)] {
        let mut mcu = spi(&[5, 6]);
        set(&mut mcu, AFIO_PCFR1, remap);
        pins_set_up(&mut mcu, GPIOC, &[number], MULTIPLEXED);
        reg_set(&mut mcu, reg::CR2, SSOE);
        reg_set(&mut mcu, reg::CR1, MSTR | SLOW | SPE);
        wait(&mut mcu, BIT);
        assert_eq!(level(&mcu, pad), Level::Low, "{pad}");
    }
}

/// RM section 14.2.4: with BIDIMODE a controller uses the MOSI pin alone, and
/// BIDIOE "controls the transmission direction".
#[test]
fn a_controller_in_half_duplex_mode_uses_mosi_both_ways() {
    let (mut mcu, _) = controller(BIDIMODE | BIDIOE);
    let start = mcu.now();
    reg_set(&mut mcu, reg::DR, 0xC9);
    wait(&mut mcu, BIT * 9);
    let captures = edges(&mcu, "PC5", Level::High, start);
    assert_eq!(sampled(&mcu, "PC6", &captures), bits(0xC9, 8));
    assert_eq!(reg_read(&mut mcu, reg::SR), TXE);

    let mut mcu = spi(&[5]);
    let mosi = bench(&mut mcu, "PC6");
    mcu.drive(mosi, Drive::High);
    reg_set(&mut mcu, reg::CR1, CONTROLLER | BIDIMODE | SPE);
    wait(&mut mcu, BIT * 8);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0xFF);
}

/// RM section 14.2.4: RXONLY "sets the SPI module to receive-only simplex mode,
/// releasing a data pin".
#[test]
fn a_controller_that_only_receives_releases_mosi() {
    let (mut mcu, miso) = controller(RXONLY);
    drive(&mut mcu, miso, true);
    wait(&mut mcu, BIT * 9);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0xFF);
    assert_eq!(level(&mcu, "PC6"), Level::Floating);
}

/// RM section 14.2.5: CRCNEXT has the CRC of the data sent follow it, and
/// CRCERR is set if what comes in then is not the CRC of the data received. The
/// CRC-8 of 0x31 with the polynomial 0x07 of SPI_CRCR is 0x97.
#[test]
fn the_crc_follows_the_data_and_checks_what_came_in() {
    for (crc, error) in [(0x97, 0), (0x96, CRCERR)] {
        let (mut mcu, miso) = controller(CRCEN);
        let start = mcu.now();
        reg_set(&mut mcu, reg::DR, 0x31);
        reg_set(&mut mcu, reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE);
        answer(&mut mcu, miso, &bits(0x3100 | crc, 16), false);
        wait(&mut mcu, BIT);
        let captures = edges(&mcu, "PC5", Level::High, start);
        assert_eq!(sampled(&mcu, "PC6", &captures), bits(0x3197, 16));
        let crcs = [reg::TXCRCR, reg::RXCRCR].map(|offset| reg_read(&mut mcu, offset));
        assert_eq!(crcs, [0x97, 0x97]);
        assert_eq!(reg_read(&mut mcu, reg::SR) & CRCERR, error, "{crc:#x}");
        // RM section 14.3.3 has CRCERR cleared by writing 0.
        reg_set(&mut mcu, reg::SR, 0);
        assert_eq!(reg_read(&mut mcu, reg::SR) & CRCERR, 0);
    }
}

/// RM section 14.2.3: a target follows the controller's SCK while NSS is low,
/// and RXNE is set after the last sampling edge.
#[test]
fn a_target_exchanges_a_byte_in_each_mode() {
    for mode in [0, CPOL, CPHA, CPOL | CPHA] {
        let mut mcu = spi(&[7]);
        let [nss, sck, mosi] = ["PC1", "PC5", "PC6"].map(|pad| bench(&mut mcu, pad));
        let (idle_high, cpha) = (mode & CPOL != 0, mode & CPHA != 0);
        drive(&mut mcu, nss, true);
        drive(&mut mcu, sck, idle_high);
        drive(&mut mcu, mosi, false);
        wait(&mut mcu, BIT);
        reg_set(&mut mcu, reg::CR1, mode | SPE);
        reg_set(&mut mcu, reg::DR, 0xA7);
        assert_eq!(level(&mcu, "PC7"), Level::Floating, "nothing drives MISO");
        drive(&mut mcu, nss, false);
        wait(&mut mcu, BIT);
        let half = Time::from_us(1);
        let mut sent = Vec::new();
        for bit in bits(0x53, 8) {
            if cpha {
                drive(&mut mcu, sck, !idle_high);
            }
            drive(&mut mcu, mosi, bit);
            wait(&mut mcu, half);
            sent.push(level(&mcu, "PC7") == Level::High);
            assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, 0, "mode {mode}");
            drive(&mut mcu, sck, idle_high == cpha);
            wait(&mut mcu, half);
            if !cpha {
                drive(&mut mcu, sck, idle_high);
            }
        }
        assert_eq!(sent, bits(0xA7, 8), "mode {mode}");
        // DS table 3-22: tdis(SO).
        wait(&mut mcu, half);
        drive(&mut mcu, nss, true);
        wait(&mut mcu, half);
        assert_eq!(level(&mcu, "PC7"), Level::Floating, "mode {mode}");
        assert_eq!(reg_read(&mut mcu, reg::SR) & RXNE, RXNE, "mode {mode}");
        assert_eq!(reg_read(&mut mcu, reg::DR), 0x53, "mode {mode}");
    }
}

/// RM table 6-1: the SPI's interrupt is number 33. RM section 14.3.2: TXEIE and
/// RXNEIE enable it for TXE and RXNE.
#[test]
fn the_flags_request_the_interrupt() {
    let (mut mcu, _) = controller(0);
    reg_set(&mut mcu, reg::CR2, TXEIE);
    wait(&mut mcu, Time::from_us(1));
    assert!(requested(&mcu));
    reg_set(&mut mcu, reg::CR2, RXNEIE);
    wait(&mut mcu, Time::from_us(1));
    assert!(!requested(&mcu));
    reg_set(&mut mcu, reg::DR, 0);
    wait(&mut mcu, BIT * 9);
    assert!(requested(&mcu));
}

/// RM table 8-2: SPI1_TX is on channel 3 of the DMA and SPI1_RX on channel 2.
#[test]
fn the_dma_moves_what_is_sent_and_received() {
    let (mut mcu, miso) = controller(0);
    drive(&mut mcu, miso, true);
    set(&mut mcu, RCC_AHBPCENR, 1 << 2 | 1);
    set(&mut mcu, 0x2000_0100, 0x4433_2211);
    // Memory increments, bytes. DIR and MINC: RM section 8.3.3.
    for (channel, memory, cfgr) in [(2, 0x2000_0200, 0x81), (3, 0x2000_0100, 0x91)] {
        let base = DMA1 + 0x14 * (channel - 1);
        set(&mut mcu, base + 0x10, SPI1 + reg::DR);
        set(&mut mcu, base + 0x14, memory);
        set(&mut mcu, base + 0x0C, 4);
        set(&mut mcu, base + 0x08, cfgr);
    }
    let start = mcu.now();
    reg_set(&mut mcu, reg::CR2, TXDMAEN | RXDMAEN);
    wait(&mut mcu, BIT * 34);
    let captures = edges(&mcu, "PC5", Level::High, start);
    assert_eq!(sampled(&mcu, "PC6", &captures), bits(0x1122_3344, 32));
    assert_eq!(read(&mut mcu, 0x2000_0200), 0xFFFF_FFFF);
}

/// The documents do not say what these do.
#[test]
fn what_the_documents_leave_open_is_refused() {
    let mut mcu = spi(&[]);
    refused(&mut mcu, SPI1 + HSCR, 1, "HSCR");
    // RM section 14.3.1: "LSB is only supported by SPI as host".
    refused(&mut mcu, SPI1 + reg::CR1, SPE | LSBFIRST, "LSB first");
    // RM section 14.3.1: CRCEN "can only be used in full-duplex mode".
    refused(&mut mcu, SPI1 + reg::CR1, CRCEN | RXONLY, "CRC");
    refused(&mut mcu, SPI1 + reg::CR2, 1 << 4, "reserved bit");
    reg_set(&mut mcu, reg::CR1, CONTROLLER | DFF | SPE);
    let fault = mcu.write(SPI1 + reg::DR, Size::Byte, 0).unwrap_err().to_string();
    assert!(fault.contains("a byte access"), "{fault}");
}

/// ch32fun's example spi_slave writes 0 to SPI_CTLR1 before it enables the
/// clock. Any other access is refused.
#[test]
fn without_a_clock_only_ctlr1_at_0_can_be_written() {
    let mut mcu = chip();
    reg_set(&mut mcu, reg::CR1, 0);
    refused(&mut mcu, SPI1 + reg::CR1, SPE, "clock disabled");
}
