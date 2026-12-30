//! Tests of SPI1 to SPI5 against RM0383 rev 4 chapter 20, on the whole chip.
//! What they share with the PY32's SPI is tested in `microsim-py32`.
//!
//! PCLK1 and PCLK2 are the HSI's 16 MHz unless a test says otherwise. SCK has
//! fPCLK / 8, half periods of 4 cycles.

use microsim_core::pin::{In, Out};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{ComponentId, FindingKind};
use microsim_parts::buffer::{Timing, buffer};
use microsim_parts::memory::w25q16jv::{self, Part};

use super::*;
use crate::spi::f4::i2s::I2SMOD;
use crate::spi::f4::*;

/// RM0383 rev 4 table 1.
const SPI1: u32 = 0x4001_3000;
const SPI2: u32 = 0x4000_3800;
const SPI3: u32 = 0x4000_3C00;
const SPI4: u32 = 0x4001_3400;
const SPI5: u32 = 0x4001_5000;

/// RCC_APB1ENR, with SPI2EN and SPI3EN: section 6.3.11. RCC_APB2ENR has SPI1EN,
/// SPI4EN and SPI5EN: section 6.3.12.
const RCC_APB1ENR: u32 = RCC + 0x40;
const APB1_SPIS: u32 = 0b11 << 14;
const APB2_SPIS: u32 = 1 << 20 | 0b11 << 12;

/// SCK, MISO and MOSI of an SPI on the LQFP64, with their functions: DS10314
/// rev 8 table 9.
type Pins = [(&'static str, u32); 3];
const SPI1_PINS: Pins = [("PA5", 5), ("PA6", 5), ("PA7", 5)];
const SPI2_PINS: Pins = [("PB13", 5), ("PB14", 5), ("PB15", 5)];
const SPI3_PINS: Pins = [("PC10", 6), ("PC11", 6), ("PC12", 6)];
const SPI4_PINS: Pins = [("PB13", 6), ("PA11", 6), ("PA1", 5)];
const SPI5_PINS: Pins = [("PB0", 6), ("PA12", 6), ("PA10", 6)];

/// SPI1's NSS, on AF5.
const NSS: &str = "PA4";

/// A controller with software NSS, SSI high, and SCK at fPCLK / 8: BR 2.
const CONTROLLER: u32 = MSTR | SSM | SSI | 2 << 3;
/// Half a period of SCK, in cycles.
const HALF: u64 = 4;
/// A frame of 8 bits, in cycles.
const FRAME: u64 = 16 * HALF;

/// The chip with the clocks of the SPIs on, and one of them on its pins.
struct Bench {
    mcu: Standalone,
    base: u32,
    /// The test bench, which drives the board from outside the chip.
    bench: ComponentId,
    sck: NetId,
    miso: NetId,
    mosi: NetId,
}

impl Bench {
    fn new(base: u32, pins: Pins) -> Bench {
        let mut mcu = sleeping();
        write(&mut mcu, RCC_APB1ENR, APB1_SPIS);
        write(&mut mcu, RCC_APB2ENR, APB2_SPIS);
        for (pin, af) in pins {
            alternate(&mut mcu, pin, af);
        }
        let [sck, miso, mosi] = pins.map(|(pin, _)| mcu.pad(pin).unwrap());
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        Bench { mcu, base, bench, sck, miso, mosi }
    }

    fn spi1() -> Bench {
        Bench::new(SPI1, SPI1_PINS)
    }

    /// SPI1 with MOSI looped back to MISO through a buffer.
    fn looped() -> Bench {
        let mut b = Bench::spi1();
        b.join();
        b
    }

    fn join(&mut self) {
        let mut bench = self.mcu.sim.build(self.bench);
        let mosi = In::new(&bench, self.mosi);
        let output = Out::delayed(&mut bench, self.miso, Time::ZERO, Electrical::PLACEHOLDER);
        let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
        buffer(&mut bench, mosi, [], |_| Some(true), output, timing);
    }

    /// Drive `net` from outside the chip.
    fn hold(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.sim.build(self.bench).driver_add(net, Electrical::PLACEHOLDER);
        self.mcu.sim.drive(driver, drive);
        driver
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        write(&mut self.mcu, self.base + offset, value);
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        read(&mut self.mcu, self.base + offset)
    }

    /// The text of the fault, or of the finding, that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(self.base + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn wait(&mut self, cycles: u64) -> &mut Self {
        let cycle = self.now() + cycles;
        self.at(cycle)
    }

    /// Run until a bit of `flags` is set in SPI_SR, or cleared with `set`
    /// false, and return the first cycle at which it reads so.
    #[track_caller]
    fn until(&mut self, flags: u32, set: bool) -> u64 {
        for _ in 0..100_000 {
            if (self.get(reg::SR) & flags != 0) == set {
                return self.now();
            }
            self.wait(1);
        }
        panic!("SPI_SR is {:#x}", self.get(reg::SR));
    }

    /// Send `data` and return what came in, as section 20.3.5 has it.
    fn exchange(&mut self, data: u32) -> u32 {
        self.until(TXE, true);
        self.set(reg::DR, data).until(RXNE, true);
        self.get(reg::DR)
    }

    /// The kinds of the findings so far.
    fn findings(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// The edges of SCK after `from`, by cycle.
    fn clock(&self, from: u64) -> Vec<u64> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.sck).iter();
        let edges = history.filter(|(_, level)| matches!(level, Level::High | Level::Low));
        let cycles = edges.map(|&(time, _)| clock.edge_at_or_after(time));
        cycles.filter(|&cycle| cycle > from).collect()
    }
}

/// DS10314 rev 8 table 9 has the pins, and RM0383 rev 4 section 20.3.3 the way
/// to send: a byte goes out on MOSI, and comes in on MISO.
#[test]
fn each_spi_sends_and_receives_on_its_pins() {
    for (base, pins) in [
        (SPI1, SPI1_PINS),
        (SPI2, SPI2_PINS),
        (SPI3, SPI3_PINS),
        (SPI4, SPI4_PINS),
        (SPI5, SPI5_PINS),
    ] {
        let mut b = Bench::new(base, pins);
        b.join();
        b.set(reg::CR1, CONTROLLER | SPE);
        assert_eq!((b.exchange(0xA5), b.exchange(0x3C)), (0xA5, 0x3C), "{base:#x}");
        b.until(BSY, false);
        assert_eq!(b.clock(0).len(), 32, "{base:#x}");
        assert_eq!(b.findings(), []);
    }
}

/// RM0383 rev 4 table 1: SPI2 and SPI3 are on APB1, and the others on APB2.
/// Section 20.5.1, BR: 010 is fPCLK / 8. PCLK1 is HCLK / 2, and PCLK2 HCLK / 4.
#[test]
fn spi2_and_spi3_run_on_pclk1_and_the_others_on_pclk2() {
    for (base, pins, divider) in [
        (SPI1, SPI1_PINS, 4),
        (SPI2, SPI2_PINS, 2),
        (SPI3, SPI3_PINS, 2),
        (SPI4, SPI4_PINS, 4),
        (SPI5, SPI5_PINS, 4),
    ] {
        let mut b = Bench::new(base, pins);
        b.join();
        // PPRE2 and PPRE1: section 6.3.3.
        write(&mut b.mcu, RCC_CFGR, 0b101 << 13 | 0b100 << 10);
        b.set(reg::CR1, CONTROLLER | SPE).exchange(0x55);
        let edges = b.clock(0);
        assert_eq!(edges[1] - edges[0], divider * HALF, "{base:#x}");
    }
}

/// RM0383 rev 4 table 37. TXE is set after reset, and requests the interrupt
/// with TXEIE (section 20.5.2).
#[test]
fn each_spi_requests_its_interrupt() {
    for (base, line) in [(SPI1, 35), (SPI2, 36), (SPI3, 51), (SPI4, 84), (SPI5, 85)] {
        let mut b = Bench::new(base, SPI1_PINS);
        b.set(reg::CR2, TXEIE).wait(1);
        assert_eq!(*b.mcu.chip.io.interrupts(b.now()), Lines::line(line), "{base:#x}");
    }
}

/// RM0383 rev 4 section 20.5.1, DFF: 1 is a "16-bit data frame format". The
/// whole of SPI_DR is used for it (section 20.5.4).
#[test]
fn dff_makes_a_frame_16_bits() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | DFF).set(reg::CR1, CONTROLLER | DFF | SPE);
    assert_eq!(b.exchange(0xA53C), 0xA53C);
    b.until(BSY, false);
    assert_eq!(b.clock(0).len(), 32);
}

/// RM0383 rev 4 section 20.5.4: "For an 8-bit data frame, the buffers are 8-bit
/// and only the LSB of the register (SPI_DR\[7:0\]) is used". The upper half
/// "is forced to 0" as it is read.
#[test]
fn a_frame_of_8_bits_uses_the_low_byte_of_spi_dr() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.exchange(0x12A5), 0xA5);
    b.wait(2 * FRAME);
    assert_eq!(b.get(reg::SR), TXE, "it was one frame");
}

/// ST's HAL accesses SPI_DR by bytes for frames of 8 bits. RM0383 rev 4 section
/// 2.1.7: the bridge has a byte on every lane, so SPI_DR takes it. On an
/// STM32F411RET6 a frame of 16 bits has the byte twice, and reading a byte
/// gives the low one and clears RXNE.
#[test]
fn spi_dr_takes_bytes() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE);
    b.mcu.write(SPI1 + reg::DR, Size::Byte, 0xA5).unwrap();
    b.until(RXNE, true);
    assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xA5));

    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | DFF | SPE);
    b.mcu.write(SPI1 + reg::DR, Size::Byte, 0x3C).unwrap();
    b.until(RXNE, true);
    assert_eq!(b.get(reg::DR), 0x3C3C);
    b.wait(2 * FRAME).set(reg::DR, 0xABCD).until(RXNE, true);
    assert_eq!(b.mcu.read(SPI1 + reg::DR, Size::Byte), Ok(0xCD));
    assert_eq!(b.get(reg::SR) & RXNE, 0);
}

/// RM0383 rev 4 section 20.5.4: "a read from the data register returns the
/// value held in the Rx buffer." ST's HAL reads SPI_DR so to clear OVR.
#[test]
fn spi_dr_keeps_what_was_read() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE);
    assert_eq!(b.get(reg::DR), 0);
    b.exchange(0xA5);
    assert_eq!((b.get(reg::DR), b.get(reg::SR) & RXNE), (0xA5, 0));
    assert_eq!(b.findings(), []);
}

/// RM0383 rev 4 section 20.3.5: "The software must ensure that the TXE flag is
/// set to 1 before attempting to write to the Tx buffer. Otherwise, it
/// overwrites the data previously written to the Tx buffer."
#[test]
fn a_write_with_txe_clear_overwrites_the_tx_buffer() {
    let mut b = Bench::looped();
    b.mcu.sim.allow(FindingKind::Busy);
    b.set(reg::CR1, CONTROLLER | SPE).set(reg::DR, 0x11).wait(2);
    b.set(reg::DR, 0x22);
    assert_eq!(b.get(reg::SR) & TXE, 0, "the buffer holds one frame");
    assert_eq!(b.findings(), []);
    b.set(reg::DR, 0x33);
    assert_eq!(b.findings(), [FindingKind::Busy]);
    let received: Vec<_> = (0..2)
        .map(|_| {
            b.until(RXNE, true);
            b.get(reg::DR)
        })
        .collect();
    assert_eq!(received, [0x11, 0x33]);
    b.wait(2 * FRAME);
    assert_eq!(b.get(reg::SR), TXE);
}

/// RM0383 rev 4 section 20.3.5: "During discontinuous communications, there is
/// a 2 APB clock period delay between the write operation to SPI_DR and the BSY
/// bit setting."
#[test]
fn bsy_rises_two_periods_of_pclk_after_the_write_of_spi_dr() {
    for (ppre2, divider) in [(0, 1), (0b100, 2)] {
        let mut b = Bench::looped();
        write(&mut b.mcu, RCC_CFGR, ppre2 << 13);
        b.set(reg::CR1, CONTROLLER | SPE);
        for _ in 0..2 {
            b.set(reg::DR, 0xA5);
            let written = b.now();
            assert_eq!(b.until(BSY, true) - written, 2 * divider);
            b.until(BSY, false);
        }
    }
}

/// RM0383 rev 4 section 20.3.7: with continuous transfers "in master mode, the
/// BSY flag is kept high during all the transfers".
#[test]
fn bsy_stays_set_between_continuous_frames() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE).set(reg::DR, 0x11).until(TXE, true);
    b.set(reg::DR, 0x22);
    let started = b.until(BSY, true);
    assert!(b.until(BSY, false) - started > 2 * FRAME - 4);
}

/// RM0383 rev 4 section 20.3.5: "The RXNE flag (Rx buffer not empty) is set on
/// the last sampling clock edge", which is the leading one with CPHA clear.
#[test]
fn rxne_rises_at_the_edge_that_captures_the_last_bit() {
    for (cpha, edge) in [(0, 14), (CPHA, 15)] {
        let mut b = Bench::looped();
        b.set(reg::CR1, CONTROLLER | cpha | SPE).set(reg::DR, 0xA5);
        let rose = b.until(RXNE, true);
        assert_eq!(b.get(reg::DR), 0xA5);
        b.until(BSY, false);
        assert_eq!(rose, b.clock(0)[edge] + 1);
    }
}

/// RM0383 rev 4 section 20.3.5: "After transmitting two data items in
/// transmit-only mode, the OVR flag is set in the SPI_SR register since the
/// received data are never read." Section 20.3.10: the Rx buffer keeps the
/// first, and a read of SPI_DR and then of SPI_SR clears OVR.
#[test]
fn two_frames_that_are_not_read_set_ovr() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE).set(reg::DR, 0x11).until(TXE, true);
    assert_eq!(b.get(reg::SR) & OVR, 0);
    b.set(reg::DR, 0x22).until(OVR, true);
    assert_eq!(b.get(reg::DR), 0x11);
    assert_eq!(b.get(reg::SR) & (OVR | RXNE), 0);
}

/// RM0383 rev 4 section 20.3.4: in receive-only mode "the communication starts
/// immediately and stops when the SPE bit is cleared and the current reception
/// stops". Section 20.3.8 has SPE cleared a period of SCK after the RXNE of the
/// frame before the last.
#[test]
fn a_receive_only_controller_ends_with_the_frame_under_way() {
    let mut b = Bench::spi1();
    let miso = b.miso;
    b.hold(miso, Drive::High);
    b.set(reg::CR1, CONTROLLER | RXONLY | SPE).until(RXNE, true);
    assert_eq!(b.get(reg::DR), 0xFF);
    b.wait(2 * HALF).set(reg::CR1, CONTROLLER | RXONLY).until(RXNE, true);
    b.wait(4 * FRAME);
    assert_eq!(b.clock(0).len(), 32);
    assert_eq!(b.get(reg::SR), TXE | RXNE);
    assert_eq!(b.findings(), []);
}

/// RM0383 rev 4 section 20.3.7: BSY "is kept low during reception" in "master
/// mode / bidirectional receive mode".
#[test]
fn bsy_stays_low_while_a_bidirectional_controller_receives() {
    let mut b = Bench::spi1();
    let mosi = b.mosi;
    b.hold(mosi, Drive::High);
    b.set(reg::CR1, CONTROLLER | BIDIMODE | SPE);
    for _ in 0..FRAME {
        assert_eq!(b.wait(1).get(reg::SR) & BSY, 0);
    }
    assert_eq!(b.get(reg::DR), 0xFF);
}

/// ES0287 rev 6 section 2.11.1: the BSY flag "may remain high upon disabling
/// the SPI while operating in" "master receive-only mode (simplex receive or
/// half-duplex bidirectional receive phase) and an SCK strobing edge has not
/// occurred since the transition of the RXNE flag from low to high".
#[test]
fn clearing_spe_right_after_rxne_rises_is_a_finding() {
    for mode in [RXONLY, BIDIMODE, RXONLY | CPHA] {
        for (delay, found) in [(0, true), (2 * HALF - 2, true), (2 * HALF, false)] {
            let mut b = Bench::spi1();
            b.mcu.sim.allow(FindingKind::Erratum);
            for net in [b.miso, b.mosi] {
                b.hold(net, Drive::PullUp);
            }
            b.set(reg::CR1, CONTROLLER | mode | SPE).until(RXNE, true);
            b.wait(delay).set(reg::CR1, CONTROLLER | mode);
            assert_eq!(!b.findings().is_empty(), found, "{mode:#x} after {delay} cycles");
        }
    }
}

/// ES0287 rev 6 section 2.11.1: the same goes for "master transmit mode and the
/// TXE flag is low". What becomes of the data, no document says.
#[test]
fn clearing_spe_with_data_in_the_tx_buffer_is_a_fault() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | SPE).set(reg::DR, 1).until(TXE, true);
    b.set(reg::DR, 2);
    let text = b.refused(reg::CR1, CONTROLLER);
    assert!(text.contains("clearing SPE while a frame is under way"), "{text}");
}

/// ES0287 rev 6 section 2.11.2: "the communication clock starts upon setting
/// the MSTR bit even though the SPI is disabled, if transiting from
/// receive-only (RXONLY = 1) or half-duplex receive (BIDIMODE = 1 and BIDIOE =
/// 0) slave mode to master mode", but not with SPE set at the same time.
#[test]
fn a_receive_only_target_that_becomes_a_controller_without_spe_is_a_finding() {
    for (target, controller, found) in [
        (SSM | RXONLY, CONTROLLER, true),
        (SSM | BIDIMODE, CONTROLLER, true),
        (SSM | BIDIMODE | BIDIOE, CONTROLLER, false),
        (SSM, CONTROLLER, false),
        (SSM | RXONLY, CONTROLLER | SPE, false),
    ] {
        let mut b = Bench::spi1();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(reg::CR1, target).set(reg::CR1, controller);
        assert_eq!(!b.findings().is_empty(), found, "{target:#x} to {controller:#x}");
    }
}

/// SPI1 as a target, whose NSS, SCK and MOSI the test drives.
struct Target {
    b: Bench,
    nss: DriverId,
    sck: DriverId,
    mosi: DriverId,
    half: u64,
}

impl Target {
    /// SPI1 with `cr1` and SPE, and NSS high.
    fn new(cr1: u32) -> Target {
        let mut b = Bench::spi1();
        alternate(&mut b.mcu, NSS, 5);
        let nss = b.mcu.pad(NSS).unwrap();
        let nss = b.hold(nss, Drive::High);
        let (sck, mosi) = (b.sck, b.mosi);
        let (sck, mosi) = (b.hold(sck, Drive::Low), b.hold(mosi, Drive::Low));
        b.wait(4).set(reg::CR1, cr1).set(reg::CR1, cr1 | SPE);
        Target { b, nss, sck, mosi, half: HALF }
    }

    fn drive(&mut self, driver: DriverId, high: bool, cycle: u64) {
        let time = self.b.mcu.time_of_cycle(cycle);
        self.b.mcu.driver_schedule(driver, if high { Drive::High } else { Drive::Low }, time);
    }

    /// Have NSS fall, and let 10 cycles pass.
    fn select(&mut self) {
        let now = self.b.now();
        self.drive(self.nss, false, now + 1);
        self.b.wait(10);
    }

    /// Have the controller send `byte` in mode 0 from the next cycle on, and
    /// return the cycles of the edges of SCK that capture its bits.
    fn clock(&mut self, byte: u8) -> [u64; 8] {
        let (start, half) = (self.b.now() + 1, self.half);
        std::array::from_fn(|index| {
            let at = start + 2 * half * index as u64;
            self.drive(self.mosi, byte >> (7 - index) & 1 != 0, at);
            self.drive(self.sck, true, at + half);
            self.drive(self.sck, false, at + 2 * half);
            at + half
        })
    }

    /// What the controller finds on MISO at the edges `captures`, which have
    /// passed.
    fn miso(&self, captures: [u64; 8]) -> u8 {
        let nets = self.b.mcu.nets();
        captures.iter().fold(0, |byte, &cycle| {
            let level = nets.level_before(self.b.miso, self.b.mcu.time_of_cycle(cycle));
            assert!(matches!(level, Level::High | Level::Low), "{level:?} at {cycle}");
            byte << 1 | u8::from(level == Level::High)
        })
    }
}

/// RM0383 rev 4 section 20.3.2: a target with hardware NSS sends its Tx buffer
/// on MISO, and has what came in on MOSI in its Rx buffer.
#[test]
fn a_target_exchanges_bytes() {
    let mut t = Target::new(0);
    t.b.set(reg::DR, 0xC3);
    t.select();
    let captures = t.clock(0xA5);
    t.b.until(TXE, true);
    t.b.set(reg::DR, 0x3C).until(RXNE, true);
    assert_eq!(t.b.get(reg::DR), 0xA5);
    t.b.wait(3 * HALF);
    assert_eq!(t.miso(captures), 0xC3);
    let captures = t.clock(0x5A);
    t.b.wait(FRAME + 4);
    assert_eq!((t.miso(captures), t.b.get(reg::DR)), (0x3C, 0x5A));
    assert_eq!(t.b.findings(), []);
}

/// RM0383 rev 4 section 20.3.8: "You can disable the SPI (write SPE=1) at any
/// time: the current transfer completes before the SPI is effectively
/// disabled", and BSY tells when. The workaround of ES0287 rev 6 section 2.11.5
/// has a target that sends do so too.
#[test]
fn a_target_finishes_its_frame_after_spe_is_cleared() {
    for mode in [RXONLY, 0] {
        let mut t = Target::new(mode);
        if mode == 0 {
            t.b.set(reg::DR, 0xC3);
        }
        t.select();
        let captures = t.clock(0xA5);
        t.b.wait(FRAME / 2).set(reg::CR1, mode);
        assert_eq!(t.b.get(reg::SR) & (BSY | TXE), BSY | TXE);
        t.b.until(BSY, false);
        assert_eq!(t.b.get(reg::DR), 0xA5);
        if mode == 0 {
            assert_eq!(t.miso(captures), 0xC3);
        }
        t.b.wait(FRAME);
        t.clock(0xFF);
        t.b.wait(2 * FRAME);
        assert_eq!(t.b.get(reg::SR), TXE, "it is disabled");
        t.b.set(reg::CR1, mode | SPE);
        assert_eq!(t.b.findings(), []);
    }
}

/// DS10314 rev 8 table 60: tdis(SO) is 5 to 12 ns, less than a cycle.
#[test]
fn a_target_releases_miso_as_nss_rises() {
    let mut t = Target::new(0);
    t.b.set(reg::DR, 0xFF);
    t.select();
    assert_eq!(t.b.mcu.nets().level(t.b.miso), Level::High);
    let rises = t.b.now() + 2;
    t.drive(t.nss, true, rises);
    t.b.at(rises + 2);
    assert_eq!(t.b.mcu.nets().level(t.b.miso), Level::Floating);
}

/// No document says what an NSS that rises in the middle of a frame does. On an
/// STM32F411RET6 it has MISO released at once, the bits so far are lost without
/// RXNE, and BSY stays set. The next frame is whole, in both directions.
#[test]
fn an_nss_that_rises_in_a_frame_ends_it() {
    for (new, sent) in [(None, 0xC3), (Some(0x3C), 0x3C)] {
        let mut t = Target::new(0);
        t.b.set(reg::DR, 0xC3);
        t.select();
        // Four bits, and NSS half a period after the last edge.
        let start = t.clock(0xFF)[0] - HALF;
        let rises = start + 8 * HALF + HALF / 2;
        t.drive(t.nss, true, rises);
        t.b.at(rises + 2);
        assert_eq!(t.b.mcu.nets().level(t.b.miso), Level::Floating);
        t.b.wait(2 * FRAME);
        assert_eq!(t.b.get(reg::SR), TXE | BSY);
        if let Some(new) = new {
            t.b.set(reg::DR, new);
        }
        t.select();
        let captures = t.clock(0x96);
        t.b.wait(FRAME + HALF);
        assert_eq!(t.b.get(reg::SR), TXE | RXNE);
        assert_eq!((t.miso(captures), t.b.get(reg::DR)), (sent, 0x96));
        assert_eq!(t.b.findings(), []);
    }
}

/// RM0383 rev 4 section 20.3.7: BSY "is cleared ... when the SPI is disabled".
#[test]
fn clearing_spe_ends_the_bsy_of_a_frame_that_was_cut_short() {
    let mut t = Target::new(0);
    t.b.set(reg::DR, 0xC3);
    t.select();
    let rises = t.clock(0xFF)[3] + HALF + HALF / 2;
    t.drive(t.nss, true, rises);
    t.b.wait(2 * FRAME).set(reg::CR1, 0);
    assert_eq!(t.b.get(reg::SR), TXE);
}

/// What the CRC has after such a frame was not measured, nor what SSI does.
#[test]
fn a_frame_cut_short_with_a_crc_or_by_ssi_is_a_fault() {
    let mut t = Target::new(CRCEN);
    t.b.set(reg::DR, 0xC3);
    t.select();
    let rises = t.clock(0xFF)[3] + HALF + HALF / 2;
    t.drive(t.nss, true, rises);
    let time = t.b.mcu.time_of_cycle(rises + 4);
    let text = t.b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("in the middle of a frame with CRCEN set"), "{text}");

    let mut t = Target::new(SSM);
    t.b.set(reg::DR, 0xC3);
    t.clock(0xFF);
    t.b.wait(FRAME / 2 + 2);
    t.b.mcu.write(SPI1 + reg::CR1, Size::Word, SSM | SSI | SPE).unwrap();
    let time = t.b.mcu.time_of_cycle(t.b.now() + 4);
    let text = t.b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("in the middle of a frame"), "{text}");
}

/// DS10314 rev 8 table 60: tsu(NSS) is 3 TPCLK, and th(NSS) 2 TPCLK. PCLK2 is
/// HCLK / 8 here, so that a cycle of HCLK more or less does not count.
#[test]
fn nss_too_close_to_sck_is_a_finding() {
    for (setup, hold, expected) in
        [(4, 3, None), (2, 3, Some(FindingKind::SetupTime)), (4, 1, Some(FindingKind::HoldTime))]
    {
        let mut t = Target::new(RXONLY);
        t.b.set(reg::CR1, RXONLY);
        write(&mut t.b.mcu, RCC_CFGR, 0b110 << 13);
        t.b.mcu.sim.allow(FindingKind::SetupTime);
        t.b.mcu.sim.allow(FindingKind::HoldTime);
        t.b.set(reg::CR1, RXONLY | SPE);
        t.half = 8 * HALF;
        let falls = t.b.now() + 80;
        t.drive(t.nss, false, falls);
        t.b.at(falls + 8 * setup - t.half - 1);
        let captures = t.clock(0xA5);
        t.drive(t.nss, true, captures[7] + t.half + 8 * hold);
        t.b.at(captures[7] + 200);
        assert_eq!(t.b.findings(), Vec::from_iter(expected), "{setup} and {hold}");
        assert_eq!(t.b.get(reg::DR), 0xA5);
    }
}

/// RM0383 rev 4 section 20.2.1: "Slave mode frequency (fPCLK/2 max)".
#[test]
fn a_target_takes_an_sck_of_pclk_over_2() {
    for (ppre2, fine) in [(0, true), (0b100, false)] {
        let mut t = Target::new(RXONLY);
        t.b.set(reg::CR1, RXONLY);
        write(&mut t.b.mcu, RCC_CFGR, ppre2 << 13);
        t.b.mcu.sim.allow(FindingKind::ClockFrequency);
        t.b.set(reg::CR1, RXONLY | SPE);
        t.select();
        t.half = 1;
        t.clock(0xA5);
        t.b.wait(30);
        assert_eq!(t.b.get(reg::DR), 0xA5);
        assert_eq!(t.b.findings().is_empty(), fine);
    }
}

/// HCLK and PCLK2 at 100 MHz, and PCLK1 at 50 MHz, off the PLL: RM0383 rev 4
/// sections 5.4.1, 3.8.1, 6.3.1, 6.3.2 and 6.3.3.
fn at_100_mhz(b: &mut Bench) {
    write(&mut b.mcu, RCC_APB1ENR, APB1_SPIS | 1 << 28);
    write(&mut b.mcu, 0x4000_7000, 0b11 << 14); // PWR_CR: VOS
    write(&mut b.mcu, 0x4002_3C00, 3); // FLASH_ACR: 3 wait states
    write(&mut b.mcu, RCC + 0x04, 0x2400_1908); // RCC_PLLCFGR
    let cr = read(&mut b.mcu, RCC) | 1 << 24;
    write(&mut b.mcu, RCC, cr);
    while read(&mut b.mcu, RCC) & 1 << 25 == 0 || read(&mut b.mcu, 0x4000_7004) & 1 << 14 == 0 {
        b.wait(100);
    }
    write(&mut b.mcu, RCC_CFGR, 0b100 << 10 | 0b10);
    b.wait(100);
}

/// DS10314 rev 8 table 60: at 3.3 V a controller reaches 50 MHz, and a target
/// 38 MHz if it sends and 50 MHz if it only receives.
#[test]
fn a_target_that_sends_takes_an_sck_of_38_mhz_at_most() {
    let mut b = Bench::looped();
    at_100_mhz(&mut b);
    b.set(reg::CR1, MSTR | SSM | SSI | SPE);
    assert_eq!(b.exchange(0xA5), 0xA5);
    assert_eq!(b.findings(), []);

    for (mode, fine) in [(RXONLY, true), (0, false)] {
        let mut t = Target::new(mode);
        t.b.set(reg::CR1, mode);
        at_100_mhz(&mut t.b);
        t.b.mcu.sim.allow(FindingKind::ClockFrequency);
        t.b.set(reg::CR1, mode | SPE);
        if mode == 0 {
            t.b.set(reg::DR, 0xC3);
        }
        t.select();
        t.half = 1;
        t.clock(0xA5);
        t.b.wait(30);
        assert_eq!(t.b.findings().is_empty(), fine, "{mode:#x}");
    }
}

/// RM0383 rev 4 section 20.3.6: with CRCNEXT set after the last data, "the
/// SPI_TXCRCR value is transmitted" at its end. With the polynomial 07h of
/// reset the CRC is CRC-8/SMBUS, whose check value for "123456789" is F4h.
#[test]
fn the_crc_follows_the_last_data() {
    let mut b = Bench::looped();
    b.set(reg::CR1, CONTROLLER | CRCEN).set(reg::CR1, CONTROLLER | CRCEN | SPE);
    for &byte in b"12345678" {
        b.exchange(byte.into());
    }
    b.set(reg::DR, b'9'.into()).set(reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE);
    let received = [(); 2].map(|()| {
        b.until(RXNE, true);
        b.get(reg::DR)
    });
    b.until(BSY, false);
    assert_eq!(received, [b'9'.into(), 0xF4]);
    assert_eq!((b.get(reg::TXCRCR), b.get(reg::RXCRCR)), (0xF4, 0xF4));
    assert_eq!(b.get(reg::SR), TXE);
}

/// RM0383 rev 4 section 20.3.6: "In receiver only mode, set the bit CRCNEXT
/// just after the reception of the second to last data". The frame after the
/// last data is the CRC, and CRCERR is set if it does not match. The CRC of two
/// bytes of 0 is 0, and that of two of FFh is 24h.
#[test]
fn a_receive_only_controller_checks_the_crc() {
    for mode in [RXONLY, BIDIMODE] {
        for (level, error, crc) in [(Drive::Low, 0, 0), (Drive::High, CRCERR, 0x24)] {
            let mut b = Bench::spi1();
            for net in [b.miso, b.mosi] {
                b.hold(net, level);
            }
            let cr1 = CONTROLLER | mode | CRCEN;
            b.set(reg::CR1, cr1).set(reg::CR1, cr1 | SPE).until(RXNE, true);
            b.get(reg::DR);
            b.set(reg::CR1, cr1 | SPE | CRCNEXT).until(RXNE, true);
            b.get(reg::DR);
            b.wait(2 * HALF).set(reg::CR1, cr1).until(RXNE, true);
            assert_eq!(b.get(reg::SR) & CRCERR, error, "{mode:#x} {level:?}");
            b.wait(FRAME);
            assert_eq!(b.get(reg::RXCRCR), crc, "the CRC is not part of itself");
        }
    }
}

/// ES0287 rev 6 section 2.11.3: "When the CRC is enabled, the CRC calculation
/// is wrong if the polynomial is even." Without it the polynomial does not
/// matter.
#[test]
fn an_even_polynomial_is_a_finding_with_crcen() {
    let mut b = Bench::looped();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(reg::CRCPR, 10).set(reg::CR1, CONTROLLER | SPE);
    b.exchange(0xA5);
    b.until(BSY, false);
    assert_eq!(b.findings(), []);
    b.set(reg::CR1, CONTROLLER).set(reg::CR1, CONTROLLER | CRCEN);
    assert_eq!(b.findings(), [FindingKind::Erratum]);
}

/// RM0383 rev 4 section 20.3.6: "the CRC is sensitive to the SCK slave input
/// clock as soon as CRCEN is set, and this, whatever the value of the SPE bit".
/// Clearing CRCEN and setting it again clears the CRC.
#[test]
fn an_sck_that_a_target_without_spe_does_not_follow_disturbs_its_crc() {
    for clears in [false, true] {
        let mut t = Target::new(RXONLY | CRCEN);
        t.b.set(reg::CR1, RXONLY | CRCEN);
        t.clock(0xA5);
        t.b.wait(2 * FRAME);
        if clears {
            t.b.set(reg::CR1, 0);
        }
        t.b.set(reg::CR1, RXONLY | CRCEN).set(reg::CR1, RXONLY | CRCEN | SPE);
        t.select();
        t.clock(0);
        let time = t.b.mcu.time_of_cycle(t.b.now() + 2 * FRAME);
        let ran = t.b.mcu.advance_to(time);
        if clears {
            assert_eq!((ran, t.b.get(reg::RXCRCR)), (Ok(Stop::Deadline), 0));
        } else {
            let text = ran.unwrap_err().to_string();
            assert!(text.contains("whose CRC counts an SCK"), "{text}");
        }
    }
}

/// An SCK that runs while an enabled target is not selected leaves its CRC
/// alone.
///
/// RM0383 rev 4 section 20.3.6 has the CRC calculated "even if a high level is
/// applied on the NSS pin". An STM32F411RET6 kept SPI_RXCRCR at 0 over a frame
/// with SSI high, and had the CRC of the next frame alone after it. That of 3Ch
/// is B4h.
#[test]
fn an_sck_for_another_target_leaves_the_crc_alone() {
    let mut t = Target::new(RXONLY | CRCEN);
    t.clock(0xA5);
    t.b.wait(2 * FRAME);
    assert_eq!(t.b.get(reg::RXCRCR), 0);
    t.select();
    t.clock(0x3C);
    t.b.wait(2 * FRAME);
    assert_eq!((t.b.get(reg::RXCRCR), t.b.get(reg::DR)), (0xB4, 0x3C));
}

/// A low NSS makes a mode fault, which clears SPE and MSTR. A read of SPI_SR
/// and then a write to SPI_CR1 clears MODF, and that write sets neither bit.
/// The next one does, with NSS high again.
///
/// RM0383 rev 4 section 20.3.10: "The SPE and MSTR bits can be restored to
/// their original state after this clearing sequence." An STM32F411RET6 does
/// not set them in it, here with NSS still low.
#[test]
fn the_write_that_clears_modf_sets_neither_spe_nor_mstr() {
    let mut b = Bench::spi1();
    alternate(&mut b.mcu, NSS, 5);
    let nss = b.mcu.pad(NSS).unwrap();
    let nss = b.hold(nss, Drive::High);
    let on = 5 << 3 | MSTR | SPE;
    b.wait(4).set(reg::CR1, on);
    assert_eq!((b.get(reg::SR) & MODF, b.get(reg::CR1)), (0, on));
    b.mcu.drive(nss, Drive::Low);
    b.wait(4);
    assert_eq!((b.get(reg::SR) & MODF, b.get(reg::CR1)), (MODF, 5 << 3));
    b.set(reg::CR1, on);
    assert_eq!((b.get(reg::SR) & MODF, b.get(reg::CR1)), (0, 5 << 3));
    b.mcu.drive(nss, Drive::High);
    b.wait(4).set(reg::CR1, on);
    assert_eq!((b.get(reg::SR) & MODF, b.get(reg::CR1)), (0, on));
}

/// RM0383 rev 4 section 20.5.2: bits 3 and 8 to 15 of SPI_CR2 are reserved. FRF
/// is TI mode, and I2SMOD in SPI_I2SCFGR is I2S mode (section 20.5.8).
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (offset, value, what) in [
        (reg::CR2, 1 << 3, "a reserved bit of SPI_CR2"),
        (reg::CR2, 1 << 8, "a reserved bit of SPI_CR2"),
        (reg::CR2, FRF, "the SPI's TI mode (SPI_CR2 FRF)"),
        (reg::I2SCFGR, I2SMOD, "the SPI's I2S mode (SPI_I2SCFGR I2SMOD)"),
        (reg::CR1, CRCEN | LSBFIRST, "an SPI's CRC (CRCEN) with LSBFIRST set"),
    ] {
        let text = Bench::spi1().refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
    let mut b = Bench::spi1();
    b.set(reg::CR2, 0xE7);
    assert_eq!(b.get(reg::CR2), 0xE7);
}

/// RM0383 rev 4 section 6.3.12: SPI1EN gates its clock.
#[test]
fn an_access_without_the_clock_is_a_fault() {
    let mut b = Bench::spi1();
    write(&mut b.mcu, RCC_APB2ENR, 0);
    let text = b.mcu.read(SPI1, Size::Word).unwrap_err().to_string();
    assert!(text.contains("an SPI interface with its clock disabled in RCC"), "{text}");
}

/// SPI1 reads the W25Q16JV's JEDEC ID at fPCLK / 2 in mode 0.
///
/// W25Q16JV rev H, "Read JEDEC ID (9Fh)", page 47: "The JEDEC assigned
/// Manufacturer ID byte for Winbond (EFh) and two Device ID bytes, Memory Type
/// (ID15-ID8) and Capacity (ID7-ID0) are then shifted out on the falling edge
/// of CLK".
#[test]
fn spi1_reads_the_flash_jedec_id() {
    let mut b = Bench::spi1();
    let rails = b.mcu.rails;
    let [cs, wp, hold] = ["CS", "WP", "HOLD"].map(|name| b.mcu.sim.net_add(name));
    let [cs_driver, ..] = [cs, wp, hold].map(|net| b.hold(net, Drive::High));
    let miso = b.miso;
    b.hold(miso, Drive::PullUp);
    let pins = w25q16jv::Pins { cs, clk: b.sck, di: b.mosi, r#do: b.miso, wp, hold };
    let u2 = b.mcu.sim.component_add("U2", Some("W25Q16JV"));
    b.mcu.sim.rails_set(u2, rails);
    let timing = w25q16jv::Timing::MAX_3V0;
    w25q16jv::add(&mut b.mcu.sim.build(u2), pins, Part::Iq, timing, &[]);
    b.set(reg::CR1, MSTR | SSM | SSI | SPE).wait(10);
    b.mcu.sim.drive(cs_driver, Drive::Low);
    b.wait(10).exchange(0x9F);
    assert_eq!([0; 3].map(|byte| b.exchange(byte)), [0xEF, 0x40, 0x15]);
    assert_eq!(b.findings(), []);
}
