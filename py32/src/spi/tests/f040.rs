//! Tests of the PY32F040's SPI interfaces against the PY32F040 Reference
//! Manual V0.2 ("RM"). SPI1 has SCK on PA5, MISO on PA6 and MOSI on PA7, all
//! AF0 (PY32F040 Datasheet V1.1 table 3-3). What it shares with the
//! PY32F002B-C's is tested there.

use microsim_core::sim::net::DriverId;

use super::*;
use crate::py32f040;
use crate::testing::Bench;

const PINS: [&str; 3] = ["PA5", "PA6", "PA7"];

/// The chip with SPI1 on its pins.
fn chip() -> Bench {
    chip_of(py32f040::device())
}

/// The same with `device`, which has it as the PY32F040 does.
pub(super) fn chip_of(device: &'static Description) -> Bench {
    let mut b = Bench::with(Config::new(device), SPI1);
    b.or(RCC_IOPENR, 0b11).or(RCC_APBENR2, 1 << 12);
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, moder & !(0xFC << 8) | 0xA8 << 8).unwrap();
    b
}

/// A driver outside the chip on `pin`.
pub(super) fn drive(b: &mut Bench, pin: &str, level: Drive) -> DriverId {
    let net = b.mcu.pad(pin).unwrap();
    let outside = b.mcu.sim.component_add("outside", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, level);
    driver
}

/// The chip as a controller, whose MISO is high.
fn controller() -> Bench {
    controller_on(chip())
}

pub(super) fn controller_on(mut b: Bench) -> Bench {
    drive(&mut b, PINS[1], Drive::High);
    b
}

/// MOSI looped back to MISO, by a board at the pins.
fn looped() -> Bench {
    looped_on(chip())
}

pub(super) fn looped_on(b: Bench) -> Bench {
    looped_at(b, PINS[1], PINS[2])
}

/// The same with MISO and MOSI on other pins.
pub(super) fn looped_at(mut b: Bench, miso: &str, mosi: &str) -> Bench {
    let [miso, mosi] = [miso, mosi].map(|pin| b.mcu.pad(pin).unwrap());
    let component = b.mcu.sim.component_add("loop", None);
    b.mcu.sim.rails_set(component, b.mcu.rails);
    let mut board = b.mcu.sim.build(component);
    let input = In::new(&board, mosi);
    let output = Out::delayed(&mut board, miso, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut board, input, [], |_| Some(true), output, timing);
    b
}

pub(super) fn send(b: &mut Bench, size: Size, value: u32) {
    b.mcu.write(SPI1 + reg::DR, size, value).unwrap();
}

/// Run for the time of `frames` frames of `bits` bits, and a bit more.
pub(super) fn wait(b: &mut Bench, frames: u64, bits: u64) {
    let until = b.mcu.cycles() + frames * bits * 2 * HALF + 10;
    b.at(until);
}

/// RM section 29.5.2: SPI_CR2 has the bits 7:4 and 2:0.
#[test]
fn cr2_has_no_reserved_bits() {
    let bits = TXEIE | RXNEIE | ERRIE | SSOE | TXDMAEN | RXDMAEN;
    assert_eq!(chip().set(reg::CR2, bits | CLRTXFIFO).read(reg::CR2), bits);
    for bit in (8..16).chain([3]) {
        assert!(chip().refused(reg::CR2, 1 << bit).contains("reserved"), "bit {bit}");
    }
}

/// RM section 29.2.1: FIFOs "with a depth of 4 and a width of 16 bits (8 bits
/// when the data frame is set to 8 bits)". Section 29.3.9.1: with TXE clear,
/// above a half, "the TXFIFO is considered as full". Section 29.5.3 has FTLVL
/// and FRLVL in quarters, and FTLVL at 3 above a half.
///
/// Section 29.3.9.1 has "32-bit embedded FIFOs" and Datasheet V1.1 section 2.23
/// "Two 32-bit Rx and Tx FIFOs", for two frames of 16 bits. The Chinese
/// reference manual V0.4, which is newer, has the four frames in that section.
#[test]
fn a_fifo_holds_four_frames() {
    for (dff, size, bits) in [(0, Size::Byte, 8), (DFF, Size::Half, 16)] {
        let mut b = controller();
        b.set(reg::CR1, CONTROLLER | dff);
        for sent in 0..3 {
            assert_eq!(b.read(reg::SR), TXE | sent << 11, "{bits} bits, {sent} sent");
            send(&mut b, size, sent);
        }
        assert_eq!(b.read(reg::SR), 3 << 11, "{bits} bits");
        let full = b.mcu.write(SPI1 + reg::DR, size, 3).unwrap_err().to_string();
        assert!(full.contains("TXFIFO full"), "{full}");
        b.set(reg::CR1, CONTROLLER | dff | SPE);
        wait(&mut b, 3, bits);
        assert_eq!(b.read(reg::SR), TXE | RXNE | 3 << 9, "{bits} bits");
        send(&mut b, size, 3);
        wait(&mut b, 1, bits);
        assert_eq!(b.read(reg::SR) & OVR, 0, "{bits} bits");
        // A fifth is lost.
        send(&mut b, size, 3);
        wait(&mut b, 1, bits);
        assert_eq!(b.read(reg::SR) & OVR, OVR, "{bits} bits");
        for left in [3, 2, 1, 0] {
            assert_eq!(b.mcu.read(SPI1 + reg::DR, size), Ok((1 << bits) - 1));
            let sr = b.read(reg::SR);
            assert_eq!(sr & FRLVL, left << 9);
            assert_eq!(sr & RXNE != 0, left > 0);
        }
    }
}

/// RM section 29.5.1, DFF, and figure 29-8: frames of either size go out MSB
/// first and come back.
#[test]
fn frames_of_8_and_16_bits_are_shifted() {
    for (dff, size, value) in [(0, Size::Byte, 0xA5), (DFF, Size::Half, 0xA5C3)] {
        let mut b = looped();
        b.set(reg::CR1, CONTROLLER | dff).set(reg::CR1, CONTROLLER | dff | SPE);
        send(&mut b, size, value);
        wait(&mut b, 1, 16);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, size), Ok(value));
    }
}

/// The Chinese reference manual V0.4 section 29.3.9.1 has accesses match the
/// width of a frame. RM figure 29-9 has two frames of 8 bits in one access, and
/// section 29.5.4 has "Unused bits" ignored.
#[test]
fn an_access_to_dr_has_the_size_of_a_frame() {
    for (dff, size) in [(0, Size::Half), (DFF, Size::Byte)] {
        let mut b = controller();
        b.set(reg::CR1, CONTROLLER | dff);
        let text = b.mcu.write(SPI1 + reg::DR, size, 1).unwrap_err().to_string();
        assert!(text.contains("access to SPI_DR with frames of"), "{text}");
        assert!(b.mcu.read(SPI1 + reg::DR, size).is_err());
    }
}

/// Puya's LL library reads a byte with a word access (`LL_SPI_ReceiveData8`).
/// However the interface takes that, one frame in RXFIFO is what it gives.
#[test]
fn a_word_reads_a_byte_that_is_alone_in_rxfifo() {
    for size in [Size::Half, Size::Word] {
        let mut b = looped();
        b.set(reg::CR1, CONTROLLER | SPE);
        send(&mut b, Size::Byte, 0xA5);
        wait(&mut b, 1, 8);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, size), Ok(0xA5));
        send(&mut b, Size::Byte, 0x5A);
        send(&mut b, Size::Byte, 0x11);
        wait(&mut b, 2, 8);
        assert!(b.mcu.read(SPI1 + reg::DR, size).is_err(), "two frames");
    }
}

/// Application note AN1034E V1.7 section 12: "the SPI->SR.BSY bit is cleared
/// during the last clock period". It stays set if another frame waits.
#[test]
fn bsy_clears_in_the_last_period_of_sck() {
    let mut b = controller();
    b.set(reg::CR1, CONTROLLER | SPE);
    let start = b.mcu.cycles() + 1;
    send(&mut b, Size::Byte, 1);
    send(&mut b, Size::Byte, 2);
    let period = 2 * HALF;
    for (cycle, busy) in [(7 * period, true), (15 * period - 1, true), (15 * period, false)] {
        assert_eq!(b.at(start + cycle).read(reg::SR) & BSY != 0, busy, "{cycle}");
    }
    let text = b.refused(reg::CR1, CONTROLLER);
    assert!(text.contains("clearing SPE while a frame is under way"), "{text}");
    b.at(start + 16 * period).set(reg::CR1, CONTROLLER);
}

/// Have HCLK and PCLK come from the PLL, which doubles the HSI's 24 MHz with an
/// RCC_PLLCFGR of 0b0010, and triples it with 0b0110.
pub(super) fn run_from_pll(b: &mut Bench, pllcfgr: u32) {
    let icscr = b.mcu.read(0x4002_1004, Size::Word).unwrap() & !0xFFFF;
    for (address, value) in [
        (0x4002_1004, icscr | 0x9080),   // RCC_ICSCR: the HSI at 24 MHz
        (0x4002_2000, 0x702),            // FLASH_ACR: LATENCY
        (0x4002_100C, pllcfgr),          // RCC_PLLCFGR: the HSI, doubled or tripled
        (0x4002_1000, 1 << 24 | 1 << 8), // RCC_CR: PLLON and HSION
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    let ready = b.mcu.now() + Time::from_us(100);
    b.mcu.advance_to(ready).unwrap();
    b.mcu.write(0x4002_1008, Size::Word, 2).unwrap(); // RCC_CFGR: the PLL
}

/// PY32F040 Datasheet V1.1 table 5-39: fSCK of a controller is 24 MHz at most.
/// HCLK is 48 MHz or 72 MHz, off the PLL, as RM sections 4.7.1 and 8.5.4 have
/// it.
#[test]
fn a_controllers_sck_is_24_mhz_at_most() {
    for (pllcfgr, fine) in [(0b0010, true), (0b0110, false)] {
        let mut b = controller();
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        run_from_pll(&mut b, pllcfgr);
        b.set(reg::CR1, MSTR | SSM | SSI | SPE);
        send(&mut b, Size::Byte, 1);
        wait(&mut b, 1, 8);
        assert_eq!(b.mcu.sim.findings().is_empty(), fine, "PLLCFGR {pllcfgr:#06b}");
    }
}

/// SPI1 as a target that `cr1` sets up, with a controller at PA5 and PA7 whose
/// SCK has half periods of `half` cycles, and which sends `frames` frames of
/// ones from cycle 200, 100 cycles apart.
fn target(cr1: u32, half: u64, frames: u64) -> Bench {
    target_on(chip(), cr1, half, frames)
}

/// The same on the chip of `b`.
pub(super) fn target_on(mut b: Bench, cr1: u32, half: u64, frames: u64) -> Bench {
    drive(&mut b, PINS[2], Drive::High);
    let sck = drive(&mut b, PINS[0], Drive::Low);
    b.mcu.sim.allow(FindingKind::ClockFrequency);
    b.mcu.sim.allow(FindingKind::Erratum);
    b.at(100).set(reg::CR1, cr1 | SSM | SPE);
    for frame in 0..frames {
        for edge in 0..16 {
            let level = if edge % 2 == 0 { Drive::High } else { Drive::Low };
            let time = b.mcu.time_of_cycle(200 + 100 * frame + half * (edge + 1));
            b.mcu.driver_schedule(sck, level, time);
        }
    }
    b
}

/// RM section 29.2.1: "Slave mode frequency up to fPCLK/4". Datasheet V1.1
/// table 5-39 has 18 MHz, which is that with PCLK at 72 MHz.
#[test]
fn a_target_takes_an_sck_of_pclk_over_4() {
    for (half, fine) in [(2, true), (1, false)] {
        let mut b = target(RXONLY, half, 1);
        b.at(290);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xFF));
        assert_eq!(b.mcu.sim.findings().is_empty(), fine, "SCK is PCLK / {}", 2 * half);
    }
}

/// Application note AN1034E V1.7 section 12: "When SPI is used as a slave
/// transmitter, it is necessary to clear SPI_EN to 0 and then set SPI_EN to 1
/// before sending each frame of data."
#[test]
fn a_target_that_sends_two_frames_without_spe_toggled_is_a_finding() {
    for (toggles, findings) in [(false, 1), (true, 0)] {
        let mut b = target(0, 4, 2);
        send(&mut b, Size::Byte, 1);
        b.at(290);
        if toggles {
            b.set(reg::CR1, SSM).set(reg::CR1, SSM | SPE);
        }
        send(&mut b, Size::Byte, 2);
        b.at(400);
        let kinds = b.mcu.sim.findings().iter().map(|finding| finding.kind);
        assert_eq!(kinds.collect::<Vec<_>>(), vec![FindingKind::Erratum; findings]);
    }
}

/// RM section 29.3.9.4, with the requests of section 10.1.3 and the interrupts
/// of section 12.1.3: a DMA channel writes what TXE asks for, and another reads
/// what RXNE has.
#[test]
fn the_dma_serves_both_interfaces() {
    // SPI2 has SCK on PB13, MISO on PB14 and MOSI on PB15.
    for (base, clock, port, pins, [rx, tx], irq) in [
        (SPI1, (RCC_APBENR2, 12), GPIOA, PINS, [3, 4], 25),
        (0x4000_3800, (0x4002_103C, 14), 0x5000_0400, ["PB13", "PB14", "PB15"], [5, 6], 26),
    ] {
        let mut b = Bench::with(Config::new(py32f040::device()), base);
        b.or(RCC_IOPENR, 0b11).or(RCC_APBENR2, 1).or(clock.0, 1 << clock.1).or(RCC_AHBENR, 1);
        let first: u32 = pins[0][2..].parse().unwrap();
        let moder = b.mcu.read(port, Size::Word).unwrap() & !(0b11_1111 << (2 * first));
        b.mcu.write(port, Size::Word, moder | 0b10_1010 << (2 * first)).unwrap();
        drive(&mut b, pins[1], Drive::High);
        for (address, value) in [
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
        b.set(reg::CR2, RXDMAEN | TXDMAEN).set(reg::CR1, CONTROLLER | SPE);
        wait(&mut b, 4, 8);
        assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0xFFFF_FFFF));
        let mosi = b.mcu.pad(pins[2]).unwrap();
        assert_eq!(b.mcu.nets().level(mosi), Level::Low, "the last bit of 44h");
        assert!(!b.requests(irq));
        b.set(reg::CR2, TXEIE);
        let next = b.mcu.cycles() + 1;
        assert!(b.at(next).requests(irq));
    }
}

// ---- the CRC ----

/// A controller with the CRC, whose MISO is MOSI.
const CHECKED: u32 = CONTROLLER | CRCEN;

/// RM section 29.3.13.2 and section 29.5.7: "123456789" and its CRC. With the
/// polynomial 07h of reset that is CRC-8/SMBUS, whose check value is F4h.
/// SPI_RXCRCR gets the same from the loop, so that the CRC fits.
#[test]
fn crcnext_sends_the_crc_after_the_data() {
    let mut b = looped();
    b.set(reg::CR1, CHECKED).set(reg::CR1, CHECKED | SPE);
    for (index, byte) in b"123456789".iter().enumerate() {
        send(&mut b, Size::Byte, u32::from(*byte));
        if index == 8 {
            b.set(reg::CR1, CHECKED | SPE | CRCNEXT);
        }
        wait(&mut b, 1, 8);
        assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(u32::from(*byte)));
    }
    wait(&mut b, 1, 8);
    assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0xF4, 0xF4));
    assert_eq!(b.read(reg::SR) & (RXNE | CRCERR), RXNE);
    assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xF4));
    assert_eq!(b.read(reg::CR1), CHECKED | SPE);
}

/// RM sections 29.5.5 to 29.5.7: with frames of 16 bits the CRC has 16 bits.
/// 1021h is the polynomial of CRC-16/XMODEM, whose CRC of the bytes 31h 32h is
/// 20B5h.
#[test]
fn sixteen_bit_frames_have_a_crc_of_16_bits() {
    let mut b = looped();
    b.set(reg::CRCPR, 0x1021).set(reg::CR1, CHECKED | DFF).set(reg::CR1, CHECKED | DFF | SPE);
    send(&mut b, Size::Half, 0x3132);
    wait(&mut b, 1, 16);
    assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0x20B5, 0x20B5));
    // CRCEN set again starts afresh.
    b.set(reg::CR1, CHECKED | DFF).set(reg::CR1, CONTROLLER | DFF);
    b.set(reg::CR1, CHECKED | DFF);
    assert_eq!((b.read(reg::TXCRCR), b.read(reg::RXCRCR)), (0, 0));
}

/// RM section 29.3.13.2 and section 29.5.3, CRCERR: set if the frame that comes
/// in with the CRC does not match SPI_RXCRCR, and cleared by writing 0. Section
/// 29.5.2, ERRIE: it requests the interrupt.
#[test]
fn a_crc_that_does_not_match_sets_crcerr() {
    let mut b = controller();
    b.set(reg::CR2, ERRIE).set(reg::CR1, CHECKED).set(reg::CR1, CHECKED | SPE);
    send(&mut b, Size::Byte, 0x12);
    b.set(reg::CR1, CHECKED | SPE | CRCNEXT);
    wait(&mut b, 1, 8);
    assert_eq!(b.read(reg::SR) & CRCERR, 0);
    wait(&mut b, 1, 8);
    // MISO is high, and the CRC-8 of FFh is F3h.
    assert_eq!((b.read(reg::RXCRCR), b.read(reg::SR) & CRCERR), (0xF3, CRCERR));
    assert!(b.requests(IRQ));
    b.set(reg::SR, 0);
    assert_eq!(b.read(reg::SR) & CRCERR, 0);
    let next = b.mcu.cycles() + 1;
    assert!(!b.at(next).requests(IRQ));
}

/// RM section 29.3.13.3: with the DMA "the sending and receiving of CRC at the
/// end of communication is done automatically". The receiver's channel may
/// count the CRC.
#[test]
fn the_dma_has_the_crc_sent_after_its_last_item() {
    let mut b = looped();
    b.or(RCC_APBENR2, 1).or(RCC_AHBENR, 1);
    for (address, value) in [
        (0x4001_0008, 3 | 4 << 8),
        (0x2000_0100, 0x3433_3231),
        (0x4002_000C, 5),
        (0x4002_0010, SPI1 + reg::DR),
        (0x4002_0014, 0x2000_0200),
        (0x4002_0008, 1 << 7 | 1),
        (0x4002_0020, 4),
        (0x4002_0024, SPI1 + reg::DR),
        (0x4002_0028, 0x2000_0100),
        (0x4002_001C, 1 << 7 | 1 << 4 | 1),
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    b.set(reg::CR2, RXDMAEN | TXDMAEN).set(reg::CR1, CHECKED).set(reg::CR1, CHECKED | SPE);
    wait(&mut b, 6, 8);
    assert_eq!(b.mcu.read(0x2000_0200, Size::Word), Ok(0x3433_3231));
    let crc = b.read(reg::TXCRCR);
    assert_eq!(b.mcu.read(0x2000_0204, Size::Byte), Ok(crc));
    assert_eq!(b.read(reg::SR), TXE);
}

/// RM section 29.3.13.2, with a target: it sends its CRC once CRCNEXT is set
/// and TXFIFO is empty.
#[test]
fn a_target_sends_its_crc_too() {
    let mut b = target(CRCEN, 4, 2);
    send(&mut b, Size::Byte, 0x31);
    b.at(290).set(reg::CR1, CRCEN | CRCNEXT | SSM | SPE);
    let miso = b.mcu.pad(PINS[1]).unwrap();
    let mut out = 0;
    for bit in 0..8 {
        b.at(300 + 8 * bit + 5);
        out = out << 1 | u32::from(b.mcu.nets().level(miso) == Level::High);
    }
    b.at(400);
    assert_eq!(out, b.read(reg::TXCRCR));
    // MOSI is high, as in `a_crc_that_does_not_match_sets_crcerr`.
    assert_eq!((b.read(reg::RXCRCR), b.read(reg::SR) & CRCERR), (0xF3, CRCERR));
}

/// RM section 29.5.1: CRCEN "can only be written when SPI is disabled" and
/// "only be used in full duplex mode". Section 29.5.5: "even values are not
/// supported". Section 29.5.6: a CRC read with BSY set is likely wrong.
#[test]
fn what_the_crc_excludes_is_refused() {
    let refused = |cr1, what| {
        let text = chip().refused(reg::CR1, cr1);
        assert!(text.contains(what), "{text}");
    };
    refused(CRCEN | RXONLY, "RXONLY");
    refused(CRCEN | BIDIMODE, "BIDIMODE");
    refused(CRCEN | LSBFIRST, "LSBFIRST");
    refused(CRCNEXT, "without CRCEN");
    assert!(chip().refused(reg::CRCPR, 0x1020).contains("even"));
    assert!(chip().refused(reg::TXCRCR, 0).contains("read-only"));
    let mut b = controller();
    b.set(reg::CR1, CONTROLLER | SPE);
    assert!(b.refused(reg::CR1, CHECKED | SPE).contains("changing CRCEN"));
    send(&mut b, Size::Byte, 0);
    assert!(b.unreadable(reg::TXCRCR).contains("BSY"));
}
