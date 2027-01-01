//! Tests of SPI1 on a whole STM32U545 whose core sleeps, while the test reads
//! and writes registers at chosen cycles, as a debugger would.
//!
//! SPI1 is on PA4 (NSS), PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF5
//! (DS14216 rev 5 table 28). Most tests loop MOSI back to MISO through a buffer
//! on the board. HCLK and PCLK run at 4 MHz, as after a reset.

use microsim_asm::thumb_asm;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::buffer::{Timing, buffer};
use microsim_parts::memory::w25q16jv::{self, Part};

use super::*;
use crate::rcc::u5::kernels::tests::{hsi16_start, select};
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::tests::pass;
use crate::stm32u545::{Config, Param, Standalone, device};

mod dma;
mod rdy;
mod target;
mod ti;
mod triggers;

/// RM0456 rev 7 table 6.
const SPI1: u32 = 0x4001_3000;
const SPI3: u32 = 0x4600_2000;
const GPIOA: u32 = 0x4202_0000;
/// RCC_AHB1ENR, RCC_AHB2ENR1, RCC_APB2ENR and RCC_APB3ENR (sections 11.8.30 to
/// 11.8.36).
const AHB1ENR: u32 = 0x4602_0C88;
const AHB2ENR1: u32 = 0x4602_0C8C;
const APB2ENR: u32 = 0x4602_0CA4;
const APB3ENR: u32 = 0x4602_0CA8;
const SPI1EN: u32 = 1 << 12;
/// RCC_CFGR2, with PPRE2 in bits 8 to 10 (section 11.8.7).
const CFGR2: u32 = 0x4602_0C20;
/// SPI1's interrupt: section 22 table 186.
const IRQ: u32 = 59;

/// SPI_CFG1 for SCK at fPCLK / 8 and frames of `bits`, in packets of one.
const fn frames(bits: u32) -> u32 {
    2 << 28 | 7 << 16 | (bits - 1)
}
const BYTES: u32 = frames(8);
/// Half a period of that SCK, in cycles.
const HALF: u64 = 4;
/// SPI_CFG2 of a controller with software NSS.
const CONTROLLER: u32 = MASTER | SSM;
/// SPI_CFG2 of one that drives NSS.
const DRIVES_NSS: u32 = MASTER | SSOE;

const fn packet(frames: u32) -> u32 {
    (frames - 1) << 5
}

const fn midi(periods: u32) -> u32 {
    periods << 4
}

const fn comm(mode: u32) -> u32 {
    mode << 17
}

struct Bench {
    mcu: Standalone,
    /// The test bench, which drives the board from outside the chip.
    bench: ComponentId,
    /// The base of the interface that the test uses.
    spi: u32,
    nss: NetId,
    sck: NetId,
    miso: NetId,
    mosi: NetId,
}

/// The chip with its core asleep.
fn asleep() -> Standalone {
    asleep_on(device())
}

fn asleep_on(device: &'static Description) -> Standalone {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu
}

/// The board with `mcu` and nothing on SPI1's pins.
fn board_of(mut mcu: Standalone) -> Bench {
    let [nss, sck, miso, mosi] = ["PA4", "PA5", "PA6", "PA7"].map(|pin| mcu.pad(pin).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    Bench { mcu, bench, spi: SPI1, nss, sck, miso, mosi }
}

/// The same, with SPI1 clocked and on its pins.
fn board(mcu: Standalone) -> Bench {
    let mut b = board_of(mcu);
    b.or(AHB2ENR1, 1 << 0).or(APB2ENR, SPI1EN).or(APB3ENR, 1 << 5);
    b.poke(GPIOA + 0x20, 0x5555 << 16);
    let moder = b.peek(GPIOA) & !(0xFF << 8);
    b.poke(GPIOA, moder | 0xAA << 8);
    b
}

/// The board with MOSI looped back to MISO.
fn bench() -> Bench {
    looped(asleep())
}

fn looped(mcu: Standalone) -> Bench {
    let mut b = board(mcu);
    let mut bench = b.mcu.sim.build(b.bench);
    let (mosi, miso) = (In::new(&bench, b.mosi), b.miso);
    let output = Out::delayed(&mut bench, miso, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut bench, mosi, [], |_| Some(true), output, timing);
    b
}

/// What a model refused with `fault`.
fn what(fault: Fault) -> String {
    match fault {
        Fault::Component {
            fault: ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { what }, .. },
            ..
        } => what.into(),
        fault => panic!("{fault:?}"),
    }
}

/// The kind of the finding that stopped the run, and what it says.
fn finding(fault: Fault) -> (FindingKind, String) {
    match fault {
        Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. } => {
            (kind, by.to_string())
        }
        fault => panic!("{fault:?}"),
    }
}

impl Bench {
    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.spi + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(self.spi + offset)
    }

    /// What the model refuses in writing `value` to a register.
    fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.write(offset, value).unwrap_err())
    }

    /// Set SPI_CFG1, SPI_CFG2 with SSI high, and TSIZE.
    fn configure(&mut self, cfg1: u32, cfg2: u32, tsize: u32) -> &mut Self {
        self.set(reg::CR1, SSI).set(reg::CFG1, cfg1).set(reg::CFG2, cfg2).set(reg::CR2, tsize)
    }

    /// Set or clear SPE, with `bits` of SPI_CR1.
    fn enable(&mut self, bits: u32) -> &mut Self {
        self.set(reg::CR1, SSI | SPE | bits)
    }

    fn disable(&mut self) -> &mut Self {
        self.set(reg::CR1, SSI)
    }

    /// Set CSTART, a cycle after what was written before, as a CPU would, and
    /// return the cycle at which a frame can start.
    fn start(&mut self) -> u64 {
        self.wait(1);
        let cr1 = self.get(reg::CR1);
        self.set(reg::CR1, cr1 | CSTART);
        self.now() + 1
    }

    fn send(&mut self, size: Size, value: u32) -> &mut Self {
        self.mcu.write(self.spi + reg::TXDR, size, value).unwrap();
        self
    }

    fn receive(&mut self, size: Size) -> u32 {
        self.mcu.read(self.spi + reg::RXDR, size).unwrap()
    }

    /// Whether SPI_SR has all of `flags`.
    fn has(&mut self, flags: u32) -> bool {
        self.get(reg::SR) & flags == flags
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    /// Let the chip run up to `cycle`.
    #[track_caller]
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    /// Let the chip run for `cycles`.
    #[track_caller]
    fn wait(&mut self, cycles: u64) -> &mut Self {
        self.at(self.now() + cycles)
    }

    /// Let the chip run up to `cycle`, and return the fault that stops it.
    #[track_caller]
    fn stops(&mut self, cycle: u64) -> Fault {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.advance_to(time).unwrap_err()
    }

    /// Run until SPI_SR has one of `flags`, and return the first cycle at which
    /// it reads so.
    #[track_caller]
    fn until(&mut self, flags: u32) -> u64 {
        for _ in 0..100_000 {
            if self.get(reg::SR) & flags != 0 {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("SPI_SR is {:#x}", self.get(reg::SR));
    }

    /// The cycles at which `net` changed after `from`, with its new levels.
    fn edges(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(net).iter();
        let edges = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        edges.filter(|&(cycle, _)| cycle > from).collect()
    }

    fn level(&self, net: NetId) -> Level {
        self.mcu.nets().level(net)
    }

    /// The levels of `net` at the edges of SCK to `to` after `from`.
    fn sampled(&self, net: NetId, to: Level, from: u64) -> Vec<u8> {
        let clock = self.mcu.chip.clock();
        let at = |cycle| self.mcu.nets().level_at(net, clock.time_of_edge(cycle));
        let edges = self.edges(self.sck, from).into_iter().filter(|edge| edge.1 == to);
        edges.map(|(cycle, _)| u8::from(at(cycle) == Level::High)).collect()
    }

    /// Have the board drive `net`.
    fn driver(&mut self, net: NetId) -> DriverId {
        self.mcu.sim.build(self.bench).driver_add(net, Electrical::PLACEHOLDER)
    }

    fn drive_at(&mut self, driver: DriverId, high: bool, cycle: u64) {
        let time = self.mcu.time_of_cycle(cycle);
        let drive = if high { Drive::High } else { Drive::Low };
        self.mcu.driver_schedule(driver, drive, time);
    }

    fn interrupt(&self) -> bool {
        self.mcu.chip.io.interrupts(self.now()).contains(IRQ)
    }

    fn clean(&self) {
        assert!(self.mcu.sim.findings().is_empty(), "{:?}", self.mcu.sim.findings());
    }
}

/// The SCK edges of `bits` periods from `start` with SCK idle at `idle`.
fn clock(start: u64, half: u64, bits: u64, idle: Level) -> Vec<(u64, Level)> {
    let active = if idle == Level::High { Level::Low } else { Level::High };
    let edge = |n: u64| (start + n * half, if n % 2 == 1 { active } else { idle });
    (1..=2 * bits).map(edge).collect()
}

/// The low `count` bits.
const fn mask(count: u32) -> u32 {
    u32::MAX >> (32 - count)
}

/// The `count` low bits of `value`, the highest first.
fn bits(value: u32, count: u32) -> Vec<u8> {
    (0..count).rev().map(|bit| (value >> bit & 1) as u8).collect()
}

// ---- the kernel clock ----

/// RM0456 rev 7 section 11.8.46: 01 selects SYSCLK, 10 the HSI16 and 11 MSIK as
/// SPI1's kernel clock. Section 68.8.3: MBR 100 divides it by 32, whatever the
/// prescaler of the APB.
#[test]
fn a_controller_runs_on_the_kernel_clock_that_rcc_selects() {
    for (value, half_ns) in [(0b01, 4_000), (0b10, 1_000), (0b11, 8_000)] {
        let mut b = bench();
        // RCC_ICSCR1, with MSIK in range 5, 2 MHz, and PPRE2 at 2.
        b.poke(0x4602_0C08, 0x4580_0000).or(CFGR2, 0b100 << 8);
        hsi16_start(&mut b.mcu);
        select(&mut b.mcu, (0xA4, SPI1EN), 0xE0, 0b11 << 20, value);
        b.configure(4 << 28 | 7 << 16 | 7, CONTROLLER, 2).enable(0);
        b.send(Size::Half, 0xC5_3A);
        let start = b.mcu.sim.now();
        b.start();
        b.until(EOT);
        let history = b.mcu.nets().history(b.sck).iter();
        let edges: Vec<_> = history.map(|edge| edge.0).filter(|&time| time > start).collect();
        assert!(edges.len() >= 31, "{}", edges.len());
        for pair in edges.windows(2) {
            assert_eq!((pair[1] - pair[0]).as_ps(), half_ns * 1000, "{value:b}");
        }
        assert_eq!(b.receive(Size::Half), 0xC5_3A);
        b.clean();
    }
}

// ---- frames ----

/// A transfer of two bytes in each mode of CPOL and CPHA.
///
/// RM0456 rev 7 section 68.8.4: with CPOL "SCK signal is at 1 when idle", and
/// with CPHA "the second clock transition is the first data capture edge".
/// Section 68.8.6: EOT is set "when TSIZE number of data have been transmitted
/// and/or received", which ES0587 rev 6 section 2.18.7 has "upon sampling the
/// last data bit". Section 68.8.1: it clears CSTART.
#[test]
fn a_controller_exchanges_bytes_in_each_mode() {
    for (cfg2, idle, capture) in [
        (0, Level::Low, Level::High),
        (CPHA, Level::Low, Level::Low),
        (CPOL, Level::High, Level::Low),
        (CPOL | CPHA, Level::High, Level::High),
    ] {
        let mut b = bench();
        b.configure(BYTES, CONTROLLER | cfg2, 2).enable(0);
        assert_eq!(b.level(b.sck), idle);
        b.send(Size::Byte, 0xA5).send(Size::Byte, 0x3C);
        assert_eq!(b.get(reg::SR), TXTF | 2 << 16, "nothing begins without CSTART");
        let start = b.start();
        let received = b.until(RXP);
        let last = if cfg2 & CPHA == 0 { 15 } else { 16 };
        assert_eq!(received, start + last * HALF + 1);
        assert_eq!(b.get(reg::SR) >> 16, 1, "CTSIZE");
        assert_eq!(b.until(EOT), start + (16 + last) * HALF + 1);
        assert_eq!(b.get(reg::CR1), SSI | SPE);
        b.at(start + 40 * HALF);
        assert_eq!(b.edges(b.sck, start - 1), clock(start, HALF, 16, idle));
        let sent = [bits(0xA5, 8), bits(0x3C, 8)].concat();
        assert_eq!(b.sampled(b.mosi, capture, start), sent);
        assert_eq!((b.receive(Size::Byte), b.receive(Size::Byte)), (0xA5, 0x3C));
        b.clean();
    }
}

/// MBR divides the kernel clock, here PCLK, by 2 to 256.
///
/// RM0456 rev 7 section 68.8.3: "000: SPI master clock/2" to "111: SPI master
/// clock/256".
#[test]
fn mbr_divides_the_clock() {
    for (mbr, cpha) in [(0, 0), (0, CPHA), (7, 0)] {
        let mut b = bench();
        b.configure(mbr << 28 | 7 << 16 | 7, CONTROLLER | cpha, 2).enable(0);
        b.send(Size::Half, 0x5A0F);
        let start = b.start();
        b.until(EOT);
        b.at(start + (34 << mbr));
        assert_eq!(b.edges(b.sck, start - 1), clock(start, 1 << mbr, 16, Level::Low));
        assert_eq!(b.receive(Size::Half), 0x5A0F);
    }
}

/// With BPASS SCK has the frequency of the kernel clock, whatever MBR.
///
/// Section 68.8.3: "bypass of the prescaler at master baud rate clock
/// generator".
#[test]
fn bpass_has_sck_at_the_kernel_clock() {
    for (ppre, half) in [(0b100, 1), (0b101, 2)] {
        for cpha in [0, CPHA] {
            let mut b = bench();
            b.or(CFGR2, ppre << 8);
            b.configure(BYTES | BPASS, CONTROLLER | cpha, 2).enable(0).send(Size::Half, 0xC5_3A);
            let start = b.start();
            b.until(EOT);
            b.wait(4);
            assert_eq!(b.edges(b.sck, start), clock(start, half, 16, Level::Low));
            assert_eq!(b.receive(Size::Half), 0xC5_3A);
            b.clean();
        }
    }
    let mut b = bench();
    b.configure(BYTES | BPASS, CONTROLLER, 1);
    let what = "an SPI's BPASS with a kernel clock whose high time the model does not follow";
    assert_eq!(b.refused(reg::CR1, SSI | SPE), what);
    // Section 68.4.10: a target does not take it into account.
    let mut b = bench();
    b.configure(BYTES | BPASS, SSM, 1).enable(0);
}

/// DSIZE sets a frame of 4 to 32 bits, and unused bits are nothing.
///
/// RM0456 rev 7 section 68.4.12: "Unused bits are discarded on the transmitter
/// side and padded with zeros on the receiver side."
#[test]
fn dsize_sets_the_bits_of_a_frame() {
    for size in [4, 7, 8, 9, 16, 17, 24, 25, 32] {
        let mut b = bench();
        b.configure(frames(size), CONTROLLER, 1).enable(0);
        b.send(Size::Word, 0xFEDC_BA98);
        let start = b.start();
        assert_eq!(b.until(EOT), start + (2 * u64::from(size) - 1) * HALF + 1);
        assert_eq!(b.receive(Size::Word), 0xFEDC_BA98 & mask(size), "{size}");
    }
}

/// LSBFRST sends the lowest bit first.
///
/// RM0456 rev 7 section 68.8.4: "1: LSB transmitted first".
#[test]
fn lsbfrst_shifts_the_lowest_bit_first() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER | LSBFRST, 1).enable(0).send(Size::Byte, 0x07);
    let start = b.start();
    b.until(EOT);
    assert_eq!(b.sampled(b.mosi, Level::High, start), [1, 1, 1, 0, 0, 0, 0, 0]);
    assert_eq!(b.receive(Size::Byte), 0x07);
}

/// MIDI separates the frames by periods of SCK.
///
/// RM0456 rev 7 section 68.8.4: "minimum time delay (expressed in SPI clock
/// cycles periods) inserted between two consecutive data frames".
#[test]
fn midi_separates_the_frames() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER | midi(3), 2).enable(0).send(Size::Half, 0);
    let start = b.start();
    b.until(EOT);
    b.at(start + 50 * HALF);
    let second = clock(start + (16 + 6) * HALF, HALF, 8, Level::Low);
    let edges = [clock(start, HALF, 8, Level::Low), second].concat();
    assert_eq!(b.edges(b.sck, start), edges);
}

/// IOSWP swaps MOSI and MISO.
///
/// RM0456 rev 7 section 68.8.4: "Original MISO pin becomes MOSI and original
/// MOSI pin becomes MISO."
#[test]
fn ioswp_swaps_the_data_pins() {
    let mut b = board(asleep());
    let mosi = b.driver(b.mosi);
    b.drive_at(mosi, true, b.now() + 2);
    b.wait(5);
    b.configure(BYTES, CONTROLLER | IOSWP, 1).enable(0).send(Size::Byte, 0x81);
    let start = b.start();
    b.until(EOT);
    assert_eq!(b.sampled(b.miso, Level::High, start), bits(0x81, 8));
    assert_eq!(b.receive(Size::Byte), 0xFF);
}

/// COMM has a controller only send or only receive, or do either on MOSI.
///
/// RM0456 rev 7 sections 68.4.4, 68.8.1 and 68.8.4. Section 68.4.11: "In any
/// master receive-only mode, the master starts to communicate … after the SPI
/// is enabled and the CSTART bit is set." Section 68.4.14: "in transmit-only
/// mode, RXP and OVR are never set".
#[test]
fn comm_and_hddir_give_the_direction() {
    // Simplex transmitter: nothing comes in.
    let mut b = bench();
    b.configure(BYTES, CONTROLLER | comm(0b01), 2).enable(0).send(Size::Half, 0x1234);
    b.start();
    b.until(EOT);
    assert_eq!(b.get(reg::SR), EOT | TXC | TXTF);

    // Simplex receiver: MOSI is free, and TxFIFO not in use.
    let mut b = board(asleep());
    let miso = b.driver(b.miso);
    b.drive_at(miso, true, b.now() + 2);
    b.wait(5);
    b.configure(BYTES, CONTROLLER | comm(0b10), 2).enable(0);
    let what = b.refused(reg::TXDR, 1);
    assert_eq!(what, "writing SPI_TXDR in a receive-only mode");
    let start = b.start();
    assert_eq!(b.until(EOT), start + 31 * HALF + 1);
    assert_eq!(b.level(b.mosi), Level::Floating);
    assert_eq!(b.receive(Size::Half), 0xFFFF);

    // Half duplex on MOSI.
    for hddir in [HDDIR, 0] {
        let mut b = board(asleep());
        b.configure(BYTES, CONTROLLER | comm(0b11), 1).enable(hddir);
        if hddir == 0 {
            let mosi = b.driver(b.mosi);
            b.drive_at(mosi, true, b.now() + 2);
        } else {
            b.send(Size::Byte, 0x42);
        }
        let start = b.start();
        b.until(EOT);
        let (line, received) = if hddir == 0 { (0xFF, 0xFF) } else { (0x42, 0) };
        assert_eq!(b.sampled(b.mosi, Level::High, start), bits(line, 8));
        assert_eq!(b.receive(Size::Byte), received);
        assert_eq!(b.level(b.miso), Level::Floating);
        b.clean();
    }
}

/// A MISO that floats is a finding.
#[test]
fn a_floating_miso_is_a_finding() {
    let mut b = board(asleep());
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0);
    let start = b.start();
    let (kind, by) = finding(b.stops(start + 100));
    assert_eq!((kind, &*by), (FindingKind::FloatingInput, BY));
}

/// SCK above 75 MHz is a finding below 2.7 V, and 80 MHz is none above.
///
/// DS14216 rev 5 table 136, fSCK in master mode and voltage range 1.
#[test]
fn sck_has_a_limit() {
    let mut b = looped(to_160_mhz(asleep()));
    b.configure(7 << 16 | 7, CONTROLLER, 1).enable(0).send(Size::Byte, 1);
    b.start();
    b.until(EOT);
    b.clean();
    assert_eq!(b.receive(Size::Byte), 1);
    let limit = |vdd| controller::fastest(Some(vdd));
    assert_eq!([limit(2_699_999), limit(2_700_000)], [75_000_000, 80_000_000]);
}

/// Firmware reads the JEDEC ID of a W25Q16JV on SPI1, as one word in each
/// direction, with SCK at fPCLK / 2 and NSS as the flash's /CS.
///
/// W25Q16JV datasheet revision H, "Read JEDEC ID (9Fh)", which gives EFh, 40h
/// and 15h.
#[test]
fn firmware_reads_the_id_of_a_flash() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x46020C80 @ RCC
            ldr r1, [r0, #0x0C]
            movs r2, #1
            orrs r1, r2
            str r1, [r0, #0x0C] @ AHB2ENR1: GPIOA
            ldr r1, =0x1000
            str r1, [r0, #0x24] @ APB2ENR: SPI1
            ldr r0, =0x42020000 @ GPIOA
            ldr r1, =0x55550000
            str r1, [r0, #0x20] @ AFRL: PA4 to PA7 AF5
            ldr r1, =0xABFFAAFF
            str r1, [r0]        @ MODER
            ldr r1, =0x1000
            str r1, [r0, #0x0C] @ PUPDR: PA6 pulled up
            ldr r0, =0x40013000 @ SPI1
            ldr r1, =0x00070067
            str r1, [r0, #0x08] @ CFG1: fPCLK / 2, packets of 4 bytes
            ldr r1, =0x20400000
            str r1, [r0, #0x0C] @ CFG2: MASTER, SSOE
            movs r1, #4
            str r1, [r0, #0x04] @ TSIZE
            movs r1, #1
            str r1, [r0]        @ SPE
            movs r1, #0x9F
            str r1, [r0, #0x20] @ TXDR
            ldr r1, =0x201
            str r1, [r0]        @ CSTART
        1:
            ldr r1, [r0, #0x14]
            lsls r1, r1, #28    @ EOT
            bpl 1b
            ldr r1, [r0, #0x30] @ RXDR
            ldr r2, =0x20000800
            str r1, [r2]
        2:
            wfi
            b 2b
    "
    );
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let mut b = board_of(mcu);
    let rails = b.mcu.rails;
    let sim = &mut b.mcu.sim;
    let [wp, hold] = ["WP", "HOLD"].map(|name| sim.net_add(name));
    for net in [wp, hold] {
        let driver = sim.build(b.bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::High);
    }
    let pins = w25q16jv::Pins { cs: b.nss, clk: b.sck, di: b.mosi, r#do: b.miso, wp, hold };
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, w25q16jv::Timing::MAX_3V0, &[]);
    let pull = b.driver(b.nss);
    b.mcu.sim.drive(pull, Drive::PullUp);
    assert_eq!(b.mcu.advance_to(Time::from_us(200)), Ok(Stop::Deadline));
    assert_eq!(b.peek(0x2000_0800) >> 8, 0x15_40EF);
    b.clean();
}

// ---- the FIFOs ----

/// A FIFO holds 16 bytes, of which a frame takes one for each 8 bits.
///
/// RM0456 rev 7 section 68.4.12: "if the FIFO capacity is 16 bytes, it
/// accommodates up to five 24-bit frames." Table 696: SPI3 has 8 bytes.
#[test]
fn a_fifo_holds_16_bytes() {
    for (size, count) in [(4, 16), (8, 16), (9, 8), (16, 8), (17, 5), (24, 5), (25, 4), (32, 4)] {
        let mut b = bench();
        b.configure(frames(size), CONTROLLER, 0).enable(0);
        let access = if size <= 8 { Size::Byte } else { Size::Word };
        let access = if (9..=16).contains(&size) { Size::Half } else { access };
        for _ in 0..count {
            assert!(b.has(TXP), "{size}");
            b.send(access, 0);
        }
        assert!(!b.has(TXP), "{size}");
        let addr = SPI1 + reg::TXDR;
        let refused = what(b.mcu.write(addr, access, 0).unwrap_err());
        assert_eq!(refused, "writing SPI_TXDR with TxFIFO full");
    }
}

/// An access to the data registers packs as many frames as fit in it, the
/// lowest first, and one of less than a frame is refused.
///
/// RM0456 rev 7 section 68.4.12: "the SPI operates using the lowest significant
/// byte or half-word first", and "FIFO data accesses of less than the
/// configured data size are forbidden."
#[test]
fn an_access_packs_frames() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 7).enable(0);
    b.send(Size::Word, 0x4433_2211).send(Size::Half, 0x6655).send(Size::Byte, 0x77);
    b.start();
    b.until(EOT);
    assert_eq!(b.receive(Size::Byte), 0x11);
    assert_eq!(b.receive(Size::Word), 0x5544_3322);
    assert_eq!(b.receive(Size::Half), 0x7766);

    let mut b = bench();
    b.configure(frames(12), CONTROLLER, 2).enable(0).send(Size::Word, 0xFABC_F123);
    b.start();
    b.until(EOT);
    assert_eq!(b.receive(Size::Word), 0x0ABC_0123);

    for (size, access) in [(9, Size::Byte), (17, Size::Half), (32, Size::Half)] {
        let mut b = bench();
        b.configure(frames(size), CONTROLLER, 1).enable(0);
        let refusal = "an access to SPI_TXDR or SPI_RXDR of less than a frame";
        let addr = SPI1 + reg::TXDR;
        assert_eq!(what(b.mcu.write(addr, access, 0).unwrap_err()), refusal);
        let addr = SPI1 + reg::RXDR;
        assert_eq!(what(b.mcu.read(addr, access).unwrap_err()), refusal);
    }
}

/// TXP, RXP and DXP follow packets of FTHLV frames, and the last packet what
/// TSIZE leaves.
///
/// RM0456 rev 7 section 68.4.12: "at least one complete data packet can be read
/// from the RxFIFO", and "If the last packet is not aligned with the packet
/// size, the TXP and EOT occupancy events are … related … to the number of
/// remaining data".
#[test]
fn the_flags_count_packets() {
    let mut b = bench();
    b.configure(BYTES | packet(4), CONTROLLER, 18).enable(0);
    for written in (0..12).step_by(4) {
        assert!(b.has(TXP), "{written}");
        b.send(Size::Word, 0);
    }
    b.send(Size::Byte, 0);
    assert!(!b.has(TXP), "room for three frames");
    let start = b.start();
    let frame = 16 * HALF;
    assert_eq!(b.until(TXP), start, "a frame has gone to the shift register");
    b.send(Size::Word, 0);
    assert!(!b.has(TXP));
    assert_eq!(b.until(RXP), start + 4 * frame - HALF + 1);
    assert!(b.has(TXP | DXP), "room for the last frame");
    assert_eq!(b.get(reg::SR) & TXTF, 0);
    b.send(Size::Byte, 0);
    assert!(b.has(TXTF));
    assert_eq!(b.get(reg::SR) & (TXP | DXP), 0);
    for _ in 0..4 {
        b.until(RXP);
        b.receive(Size::Word);
    }
    b.until(EOT);
    assert_eq!(b.get(reg::SR) & (RXP | RXWNE | RXPLVL), 2 << 13);
}

/// TXTF clears TXPIE and DXPIE, and what is written past TSIZE is discarded.
///
/// RM0456 rev 7 sections 68.8.6 and 68.4.12: "the redundant writes and reads
/// are discarded".
#[test]
fn txtf_ends_the_writes() {
    let mut b = bench();
    b.configure(BYTES | packet(4), CONTROLLER, 3).enable(0);
    b.set(reg::IER, IER_BITS).send(Size::Word, 0x4433_2211);
    assert_eq!(b.get(reg::IER), IER_BITS & !(TXP | DXP));
    assert!(b.has(TXTF));
    b.send(Size::Byte, 0x55).start();
    b.until(EOT);
    assert_eq!(b.receive(Size::Word), 0x0033_2211);
    b.set(reg::IFCR, TXTF);
    assert!(!b.has(TXTF));
}

/// RM0456 rev 7 section 68.8.7: a 1 clears a flag. Embassy writes 1 to the
/// reserved bits of SPI_IFCR too.
#[test]
fn ifcr_clears_every_flag_at_once() {
    let mut b = bench();
    b.configure(BYTES | packet(4), CONTROLLER, 3).enable(0);
    b.send(Size::Word, 0x4433_2211).start();
    b.until(EOT);
    assert!(b.has(TXTF));
    b.set(reg::IFCR, u32::MAX);
    assert!(!b.has(TXTF) && !b.has(EOT));
}

/// RXWNE and RXPLVL count what is in RxFIFO.
///
/// RM0456 rev 7 section 68.8.6: RXWNE is set with "at least four bytes", and
/// RXPLVL "gives number of remaining data frames", which are "always read as
/// 00" above 16 bits.
#[test]
fn rxwne_and_rxplvl_count_the_frames() {
    let levels = [
        (8, 0, 0),
        (8, 1, 1 << 13),
        (8, 2, 2 << 13),
        (8, 3, 3 << 13),
        (8, 4, RXWNE),
        (8, 7, RXWNE | 3 << 13),
        (16, 1, 1 << 13),
        (16, 2, RXWNE),
        (24, 1, 0),
        (24, 2, RXWNE),
        (32, 1, RXWNE),
    ];
    for (size, count, level) in levels {
        let mut b = bench();
        b.configure(frames(size), CONTROLLER, count.max(1)).enable(0);
        for _ in 0..count {
            let access = if size == 8 { Size::Byte } else { Size::Word };
            b.send(if size == 16 { Size::Half } else { access }, 0);
        }
        if count > 0 {
            b.start();
            b.until(EOT);
        }
        assert_eq!(b.get(reg::SR) & (RXWNE | RXPLVL), level, "{count} of {size}");
    }
}

/// Reads of an empty RxFIFO, or with SPE clear, give 0.
///
/// RM0456 rev 7 section 68.4.12: "the redundant data are read as zero". Section
/// 68.8.1: with SPE clear the "receive data register is read zero", and "all
/// the FIFOs content is flushed".
#[test]
fn an_empty_fifo_reads_as_zero() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0xFF);
    assert_eq!(b.receive(Size::Word), 0);
    b.start();
    b.until(EOT);
    b.wait(2 * HALF).disable();
    assert_eq!(b.receive(Size::Byte), 0);
    b.enable(0);
    assert_eq!(b.receive(Size::Byte), 0);
    assert_eq!(b.get(reg::SR), TXP | TXTF | 1 << 16);
    b.disable();
    assert_eq!(b.refused(reg::TXDR, 0), "writing SPI_TXDR while SPE is clear");
}

/// A frame that RxFIFO has no room for is lost, with OVR set, and so are those
/// after it until OVR is cleared.
///
/// RM0456 rev 7 section 68.5.2: "The newly received value is discarded and all
/// data transmitted subsequently are lost."
#[test]
fn an_overrun_loses_what_follows() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 0).enable(0);
    let start = b.start();
    for frame in 0..17 {
        b.send(Size::Byte, frame);
        b.at(start + 1 + (u64::from(frame) + 1) * 18 * HALF);
    }
    assert!(b.has(OVR));
    for frame in 0..16 {
        assert_eq!(b.receive(Size::Byte), frame);
    }
    b.send(Size::Byte, 0x20);
    b.wait(20 * HALF);
    assert_eq!(b.get(reg::SR) & (RXP | OVR), OVR);
    b.set(reg::IFCR, OVR).send(Size::Byte, 0x21);
    b.wait(20 * HALF);
    assert_eq!(b.get(reg::SR) & (RXP | OVR), RXP);
    assert_eq!(b.receive(Size::Byte), 0x21);
}

// ---- a transfer's course ----

/// SCK stops while TxFIFO is empty, and TXC follows the bus with TSIZE at 0.
///
/// RM0456 rev 7 section 68.4.12: "When an automatic suspension occurs, the
/// master stops providing the clock" until data come. Section 68.8.6: TXC
/// "raises each time the TxFIFO becomes empty and there is no activity on the
/// bus".
#[test]
fn an_endless_transfer_waits_for_data() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 0).enable(0);
    assert!(b.has(TXC));
    let start = b.start();
    b.at(start + 50);
    assert!(b.edges(b.sck, start).is_empty());
    for _ in 0..2 {
        b.send(Size::Byte, 0x99);
        assert!(!b.has(TXC));
        let start = b.now() + 1;
        assert_eq!(b.until(TXC), start + 16 * HALF);
        assert_eq!(b.edges(b.sck, start), clock(start, HALF, 8, Level::Low));
        assert_eq!(b.get(reg::CR1) & CSTART, CSTART);
        b.wait(33);
    }
    assert_eq!(b.get(reg::SR) & EOT, 0);
}

/// CSUSP ends a transfer after the frame that is under way.
///
/// RM0456 rev 7 section 68.8.1: "the CSTART bit is reset at the end of the
/// current frame and communication is suspended", and CSUSP "reads as zero".
/// Section 68.4.13: "The data received but not read remain stored in RxFIFO".
#[test]
fn csusp_ends_a_transfer_after_the_frame() {
    let mut b = board(asleep());
    let miso = b.driver(b.miso);
    b.drive_at(miso, true, b.now() + 2);
    b.wait(5);
    b.configure(BYTES, CONTROLLER | comm(0b10), 0).enable(0);
    let start = b.start();
    b.at(start + 20 * HALF).set(reg::CR1, SSI | SPE | CSUSP);
    assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART);
    assert_eq!(b.until(SUSP), start + 32 * HALF);
    assert_eq!(b.get(reg::CR1), SSI | SPE);
    b.at(start + 60 * HALF);
    assert_eq!(b.edges(b.sck, start).len(), 32);
    assert_eq!(b.receive(Size::Half), 0xFFFF);
    // SUSP stays as SPE is cleared, and has to be cleared by SPI_IFCR.
    let what = "setting an SPI's CSTART after a transfer without clearing SUSP and SPE";
    assert_eq!(b.refused(reg::CR1, SSI | SPE | CSTART), what);
    b.disable().enable(0);
    assert!(b.has(SUSP));
    assert_eq!(b.refused(reg::CR1, SSI | SPE | CSTART), what);
    b.set(reg::IFCR, SUSP);
    let start = b.start();
    assert_eq!(b.until(RXP), start + 15 * HALF + 1);
}

/// A transfer that CSUSP ends has no MIDI after its last frame, nor a pulse of
/// NSS, and the next needs SPE cleared even with SUSP cleared.
#[test]
fn csusp_ends_nss_after_the_frame() {
    for ssom in [0, SSOM] {
        let mut b = bench();
        b.configure(BYTES, DRIVES_NSS | ssom | midi(5), 0).enable(0).send(Size::Half, 0);
        let start = b.start();
        b.at(start + 5).set(reg::CR1, SSI | SPE | CSUSP);
        // NSS comes a period of SCK before its first edge.
        let end = start + 17 * HALF;
        assert_eq!(b.until(SUSP), end);
        b.wait(60 * HALF);
        assert_eq!(b.edges(b.nss, start), [(end + HALF, Level::High)], "{ssom:#x}");
        assert_eq!(b.edges(b.sck, start).last(), Some(&(end, Level::Low)));
        b.set(reg::IFCR, SUSP);
        let what = "setting an SPI's CSTART after a transfer without clearing SUSP and SPE";
        assert_eq!(b.refused(reg::CR1, SSI | SPE | CSTART), what);
        b.clean();
    }
}

/// CSUSP ends a transfer that waits for data at once.
#[test]
fn csusp_ends_a_transfer_that_waits() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 0).enable(0);
    let start = b.start();
    b.at(start + 10).set(reg::CR1, SSI | SPE | CSUSP);
    assert_eq!(b.until(SUSP), start + 11);
    let what = "setting an SPI's CSUSP without a controller's transfer under way";
    assert_eq!(b.refused(reg::CR1, SSI | SPE | CSUSP), what);
}

/// MASRX stops SCK while RxFIFO is full, until SUSP is cleared.
///
/// RM0456 rev 7 section 68.8.1: "SPI flow is suspended temporary on RxFIFO full
/// condition, before reaching overrun condition", and "After software clearing
/// of the SUSP bit, the communication resumes".
#[test]
fn masrx_suspends_a_full_receiver() {
    let mut b = bench();
    b.configure(frames(32), CONTROLLER, 6).enable(MASRX);
    for word in 0..4 {
        b.send(Size::Word, word);
    }
    let start = b.start();
    b.at(start + 70 * HALF).send(Size::Word, 4).send(Size::Word, 5);
    assert_eq!(b.until(SUSP), start + 4 * 64 * HALF);
    b.wait(100);
    assert_eq!(b.edges(b.sck, start).len(), 4 * 64);
    assert_eq!(b.get(reg::SR) & (OVR | EOT), 0);
    // With RxFIFO still full it is suspended again.
    b.set(reg::IFCR, SUSP).wait(1);
    assert!(b.has(SUSP));
    assert_eq!((b.receive(Size::Word), b.receive(Size::Word)), (0, 1));
    b.set(reg::IER, 0).wait(100);
    assert_eq!(b.edges(b.sck, start).len(), 4 * 64);
    b.set(reg::IFCR, SUSP);
    b.until(EOT);
    for word in 2..6 {
        assert_eq!(b.receive(Size::Word), word);
    }
}

/// Frames too short for MASRX are refused, unless MIDI makes up for it.
///
/// RM0456 rev 7 section 68.8.1: "not quite reliable when size of data drops
/// below 8 bits".
#[test]
fn masrx_needs_eight_periods_a_frame() {
    for (idle, is_refused) in [(0, true), (2, true), (3, false)] {
        let mut b = bench();
        b.configure(frames(5), CONTROLLER | midi(idle), 0).enable(MASRX);
        b.start();
        for _ in 0..17 {
            b.until(TXP);
            b.send(Size::Byte, 0);
        }
        if is_refused {
            let refused = what(b.stops(b.now() + 400 * HALF));
            assert_eq!(refused, "an SPI suspended by MASRX with DSIZE and MIDI below 8 periods");
        } else {
            b.until(SUSP);
        }
    }
}

/// The next transfer needs SPE cleared and set, which clears EOT.
///
/// RM0456 rev 7 section 68.8.6: "To restart the internal state machine
/// properly, SPI is strongly suggested to be disabled and re-enabled before
/// next transfer starts". "EOT is cleared when SPI is re-enabled".
#[test]
fn a_transfer_needs_the_spi_enabled_again() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 1).start();
    b.until(EOT);
    b.wait(2 * HALF);
    assert_eq!(b.get(reg::SR), RXP | EOT | TXC | TXTF | 1 << 13);
    let what = b.refused(reg::CR1, SSI | SPE | CSTART);
    assert_eq!(what, "setting an SPI's CSTART after a transfer without clearing SUSP and SPE");
    b.disable();
    assert_eq!(b.get(reg::SR), TXP | EOT | TXC | TXTF);
    b.enable(0);
    assert_eq!(b.get(reg::SR), TXP | TXTF | 1 << 16);
    b.send(Size::Byte, 2).start();
    b.until(EOT);
    assert_eq!(b.receive(Size::Byte), 2);
}

/// Clearing SPE during a frame stops it, and releases the pins, or has them
/// at their idle levels with AFCNTR.
///
/// RM0456 rev 7 section 68.4.12, caution: "the clock is stopped even if the
/// current frame transmission is not complete". Section 68.4.13, "Controlling
/// the I/Os".
#[test]
fn clearing_spe_stops_a_frame() {
    for (afcntr, sck, nss) in
        [(0, Level::Floating, Level::Floating), (AFCNTR, Level::High, Level::High)]
    {
        let mut b = bench();
        b.configure(BYTES, DRIVES_NSS | CPOL | afcntr, 2);
        assert_eq!((b.level(b.sck), b.level(b.nss)), (sck, nss));
        b.enable(0).send(Size::Half, 0);
        let start = b.start();
        b.at(start + 7 * HALF);
        assert_eq!(b.level(b.nss), Level::Low);
        b.disable();
        assert_eq!((b.level(b.sck), b.level(b.nss)), (sck, nss));
        b.wait(100);
        assert_eq!(b.edges(b.sck, b.now() - 99), []);
        assert_eq!(b.get(reg::SR), TXP | TXC | TXTF);
        b.clean();
    }
}

/// SPE cleared after EOT, before the last edge of SCK or of NSS, is a finding.
///
/// ES0587 rev 6 section 2.18.7: "the device operating as a master then
/// generates an asymmetric last SCK pulse (with CPHA = 0)".
#[test]
fn clearing_spe_right_after_eot_is_a_finding() {
    for (cfg2, wait, is_early) in [
        (CONTROLLER, 0, true),
        (CONTROLLER, HALF, false),
        (CONTROLLER | CPHA, 0, false),
        (DRIVES_NSS, 2 * HALF - 2, true),
        (DRIVES_NSS | CPHA, 0, true),
        (DRIVES_NSS, 2 * HALF, false),
    ] {
        let mut b = bench();
        b.configure(BYTES, cfg2, 1).enable(0).send(Size::Byte, 0).start();
        let eot = b.until(EOT);
        let result = b.at(eot + wait).write(reg::CR1, SSI);
        if is_early {
            let (kind, by) = finding(result.unwrap_err());
            assert_eq!(kind, FindingKind::Erratum);
            assert!(by.contains("2.18.7"), "{by}");
        } else {
            assert_eq!(result, Ok(()), "{cfg2:#x}");
        }
    }
}

// ---- NSS ----

/// SSOE drives NSS from CSTART to after the last frame, and MSSI delays SCK.
///
/// RM0456 rev 7 section 68.4.7: "the NSS signal is driven to the active level
/// as soon as the master transfer starts (CSTART = 1) and it is kept active
/// until its EOT flag is set". Figure 853: a period lies between NSS and SCK,
/// and MSSI more. Section 68.8.4: SSIOP gives the active level.
#[test]
fn ssoe_drives_nss() {
    for (ssiop, active, inactive) in
        [(0, Level::Low, Level::High), (SSIOP, Level::High, Level::Low)]
    {
        for (cpha, mssi) in [(0, 0), (0, 3), (CPHA, 0), (CPHA, 15)] {
            let mut b = bench();
            b.configure(BYTES, DRIVES_NSS | ssiop | cpha | mssi, 2).enable(0);
            assert_eq!(b.level(b.nss), inactive);
            b.send(Size::Half, 0);
            let start = b.start();
            b.until(EOT);
            b.wait(3 * HALF);
            let sck = b.edges(b.sck, start - 1);
            let period = if cpha == 0 { 2 * HALF } else { HALF };
            assert_eq!(sck[0].0, start + u64::from(mssi) * 2 * HALF + period);
            let end = sck.last().unwrap().0 + HALF;
            assert_eq!(b.edges(b.nss, start - 1), [(start, active), (end, inactive)]);
            b.clean();
        }
    }
}

/// SSOM has NSS pulse between frames, a period less than MIDI.
///
/// RM0456 rev 7 section 68.4.7: "the NSS is pulsed inactive between data
/// frames, and kept inactive for a number of SPI clock periods defined by the
/// MIDI value decremented by one", if "MIDI > 1".
#[test]
fn ssom_pulses_nss_between_frames() {
    for (periods, pulse) in [(0, 0), (1, 0), (2, 1), (5, 4)] {
        let mut b = bench();
        b.configure(BYTES, DRIVES_NSS | SSOM | midi(periods), 2).enable(0);
        b.send(Size::Half, 0);
        let start = b.start();
        b.until(EOT);
        b.wait(3 * HALF);
        let nss = b.edges(b.nss, start);
        if pulse == 0 {
            assert_eq!(nss.len(), 1, "{periods}");
            continue;
        }
        let sck = b.edges(b.sck, start);
        assert_eq!(nss[0], (sck[15].0 + HALF, Level::High));
        assert_eq!(nss[1], (nss[0].0 + pulse * 2 * HALF, Level::Low));
        assert_eq!(sck[16].0, nss[1].0 + 2 * HALF);
        assert_eq!(nss.len(), 3);
    }
}

/// A controller that sees NSS active takes a mode fault.
///
/// RM0456 rev 7 section 68.5.2: "The MODF bit is set", "The SPE bit is forced
/// to zero" and "The MASTER bit is cleared". Section 68.8.6: IOLOCK is reset
/// too, "and setting SPE again is blocked until MODF is cleared".
#[test]
fn an_active_nss_is_a_mode_fault() {
    // By SSI, which is active if it is SSIOP.
    for (ssi, ssiop) in [(0, 0), (SSI, SSIOP)] {
        let mut b = bench();
        b.set(reg::CR1, ssi ^ SSI).set(reg::CFG2, CONTROLLER | ssiop);
        b.set(reg::CR1, ssi ^ SSI | SPE | IOLOCK);
        assert_eq!(b.get(reg::SR) & MODF, 0);
        b.set(reg::CR1, ssi | SPE);
        assert_eq!(b.get(reg::SR), MODF | TXP | TXC);
        assert_eq!((b.get(reg::CR1), b.get(reg::CFG2)), (ssi, SSM | ssiop));
        assert_eq!(b.level(b.sck), Level::Floating);
        b.set(reg::CR1, ssi ^ SSI | SPE);
        assert_eq!(b.get(reg::CR1), ssi ^ SSI, "SPE cannot be set");
        b.set(reg::IFCR, MODF).set(reg::CR1, ssi ^ SSI | SPE);
        assert_eq!(b.get(reg::CR1), ssi ^ SSI | SPE);
    }
    // By the pin, in the middle of a frame.
    let mut b = bench();
    let nss = b.driver(b.nss);
    b.drive_at(nss, true, b.now() + 2);
    b.wait(5);
    b.configure(BYTES, MASTER, 1).enable(0).send(Size::Byte, 0);
    let start = b.start();
    b.drive_at(nss, false, start + 30);
    b.at(start + 29);
    assert_eq!(b.get(reg::SR) & MODF, 0);
    b.at(start + 31);
    assert!(b.has(MODF));
    assert_eq!((b.get(reg::CR1), b.get(reg::CFG2)), (SSI, 0));
    b.clean();
    // SSOE keeps the controller from seeing it.
    let mut b = bench();
    b.set(reg::CFG2, MASTER | SSOE).set(reg::CR1, SPE);
    assert_eq!(b.get(reg::SR) & MODF, 0);
}

/// MODF does not request the interrupt that MODFIE enables, which is a finding.
///
/// ES0587 rev 6 section 2.18.2.
#[test]
fn a_mode_fault_has_no_interrupt() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 0).enable(0).set(reg::IER, MODF);
    let (kind, by) = finding(b.write(reg::CR1, SPE).unwrap_err());
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.18.2"), "{by}");
}

/// An NSS that floats is a finding with SPE set.
#[test]
fn a_floating_nss_is_a_finding() {
    let mut b = bench();
    b.set(reg::CFG2, MASTER);
    let (kind, _) = finding(b.write(reg::CR1, SPE).unwrap_err());
    assert_eq!(kind, FindingKind::FloatingInput);
}

// ---- interrupts ----

/// Each flag requests the interrupt with its enable, a cycle after it rises,
/// and none does with SPE clear.
///
/// RM0456 rev 7 table 702 and section 68.7: "When SPI is disabled, all the
/// pending interrupt requests are blocked".
#[test]
fn the_flags_request_the_interrupt() {
    // EOTIE enables EOT, SUSP and TXC.
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).set(reg::IER, TXP);
    b.wait(5);
    assert!(!b.interrupt());
    b.enable(0);
    assert!(!b.interrupt());
    b.wait(1);
    assert!(b.interrupt());
    b.set(reg::IER, RXP).wait(1);
    assert!(!b.interrupt());
    b.send(Size::Byte, 0).start();
    b.until(RXP);
    assert!(!b.interrupt());
    b.wait(1);
    assert!(b.interrupt());
    b.receive(Size::Byte);
    b.set(reg::IER, TXTF).wait(1);
    assert!(b.interrupt());
    b.set(reg::IER, EOT | TXTF).set(reg::IFCR, TXTF).wait(1);
    assert!(b.interrupt());
    b.set(reg::IFCR, EOT).wait(1);
    assert!(!b.interrupt());
    assert_eq!(b.get(reg::SR) & TXC, 0, "TXC follows EOT with TSIZE");
    // TXC and SUSP go with EOTIE.
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 0).enable(0).set(reg::IER, EOT);
    b.wait(2);
    assert!(b.interrupt());
}

/// TXC is clear while a receiver's transfer waits for its first frame.
///
/// RM0456 rev 7 section 68.8.6: TXC is set while "there is no activity on the
/// bus". The model takes MSSI for activity.
#[test]
fn txc_is_clear_in_an_endless_reception() {
    let mut b = bench();
    b.configure(BYTES, DRIVES_NSS | comm(0b10) | MSSI, 0).enable(0);
    assert!(b.has(TXC));
    let start = b.start();
    b.at(start + 5);
    assert!(!b.has(TXC));
}

// ---- the CRC ----

/// The CRC goes out after TSIZE frames, and is checked as it comes in.
///
/// RM0456 rev 7 section 68.5.3. The check values are those that the catalogues
/// of CRCs have for "123456789": F4h for CRC-8 with 107h, and 31C3h for
/// CRC-16/XMODEM, whose polynomial the section gives as 11021h, and FEE8h for
/// CRC-16/GSM's register, which has ones at the start as 29B1h for IBM-3740.
#[test]
fn the_crc_follows_the_data() {
    let crc32 = 0x04C1_1DB7;
    for (polynomial, cr1, crcsize, crc) in [
        (0x107, 0, 8, 0xF4),
        (0x1_1021, 0, 16, 0x31C3),
        (0x1_1021, TCRCINI | RCRCINI, 16, 0x29B1),
        // CRC-32/BZIP2 is FC891918h with its bits inverted at the end.
        (crc32, TCRCINI | RCRCINI | CRC33_17, 32, !0xFC89_1918),
    ] {
        let mut b = bench();
        b.configure(BYTES & !CRCSIZE | CRCEN | (crcsize - 1) << 16, CONTROLLER, 9);
        b.set(reg::CRCPOLY, polynomial).enable(cr1);
        for byte in b"123456789" {
            b.send(Size::Byte, u32::from(*byte));
        }
        let start = b.start();
        let end = start + (2 * (72 + u64::from(crcsize)) - 1) * HALF + 1;
        assert_eq!(b.until(EOT), end, "EOT waits for the CRC");
        assert_eq!((b.get(reg::TXCRC), b.get(reg::RXCRC)), (crc, crc));
        assert_eq!(b.get(reg::SR) & CRCE, 0);
        let sent = b.sampled(b.mosi, Level::High, start).split_off(72);
        assert_eq!(sent, bits(crc, crcsize));
        for byte in b"123456789" {
            assert_eq!(b.receive(Size::Byte), u32::from(*byte));
        }
        assert_eq!(b.get(reg::SR) & (RXP | RXPLVL), 0, "the CRC is not in RxFIFO");
        b.wait(2 * HALF).set(reg::CR1, SSI | cr1);
        let initial = if cr1 & TCRCINI == 0 { 0 } else { mask(crcsize) };
        assert_eq!((b.get(reg::TXCRC), b.get(reg::RXCRC)), (initial, initial));
        b.clean();
    }
}

/// CRCSIZE takes the highest bits of the CRC, or adds zeros to it.
///
/// RM0456 rev 7 section 68.5.3: "how many most significant bits from the CRC
/// calculation registers are transferred", and "the bits unused at the
/// calculation are transferred and expected all zero at the end of the CRC
/// frame".
#[test]
fn crcsize_shortens_or_pads_the_crc() {
    for (polynomial, crcsize, crc) in [(0x1_1021, 8, 0x31), (0x107, 16, 0xF400)] {
        let mut b = bench();
        b.configure(BYTES & !CRCSIZE | CRCEN | (crcsize - 1) << 16, CONTROLLER, 9);
        b.set(reg::CRCPOLY, polynomial).enable(0);
        for byte in b"123456789" {
            b.send(Size::Byte, u32::from(*byte));
        }
        let start = b.start();
        b.until(EOT);
        let sent = b.sampled(b.mosi, Level::High, start).split_off(72);
        assert_eq!(sent, bits(crc, crcsize));
        assert_eq!(b.get(reg::SR) & CRCE, 0);
    }
}

/// A CRC that does not match sets CRCE, which SPE set again clears.
///
/// RM0456 rev 7 sections 68.5.2 and 68.8.6.
#[test]
fn a_wrong_crc_sets_crce() {
    let mut b = board(asleep());
    let miso = b.driver(b.miso);
    b.drive_at(miso, true, b.now() + 2);
    b.wait(5);
    b.configure(BYTES | CRCEN, CONTROLLER | comm(0b10), 2).enable(0).set(reg::IER, CRCE);
    b.start();
    b.until(EOT);
    assert!(b.has(CRCE));
    b.wait(1);
    assert!(b.interrupt());
    b.wait(2 * HALF).disable().enable(0);
    assert_eq!(b.get(reg::SR) & CRCE, 0);
}

/// Settings of the CRC that the manual rules out are refused.
///
/// RM0456 rev 7 section 68.5.3.
#[test]
fn the_crcs_settings_are_checked() {
    for (cfg1, cfg2, tsize, polynomial, refusal) in [
        (BYTES, 0, 0, 0x107, "an SPI's CRC with TSIZE at 0 or its most"),
        (BYTES, 0, 0xFFFF, 0x107, "an SPI's CRC with TSIZE at 0 or its most"),
        (frames(9), 0, 1, 0x107, "an SPI's CRCSIZE that is no multiple of DSIZE"),
        (BYTES, 0, 1, 0x87, "an SPI's CRC polynomial that is not longer than DSIZE"),
        (BYTES, LSBFRST, 1, 0x107, "an SPI's CRC (CRCEN) with LSBFRST set"),
    ] {
        let mut b = bench();
        b.configure(cfg1 | CRCEN, CONTROLLER | cfg2, tsize).set(reg::CRCPOLY, polynomial);
        assert_eq!(b.refused(reg::CR1, SSI | SPE), refusal);
        assert_eq!(b.get(reg::CR1), SSI);
    }
}

/// A last frame received with TSIZE and CRCSIZE below 7 is a finding, unless
/// CRCEN is set.
///
/// ES0587 rev 6 section 2.18.1.
#[test]
fn a_short_crcsize_corrupts_the_last_data() {
    let short = frames(4) & !CRCSIZE | 3 << 16;
    for cfg1 in [short, frames(4) & !CRCSIZE | 6 << 16] {
        let mut b = bench();
        b.configure(cfg1, CONTROLLER, 2).enable(0).send(Size::Half, 0).start();
        let (kind, by) = finding(b.stops(b.now() + 200));
        assert_eq!(kind, FindingKind::Erratum);
        assert!(by.contains("2.18.1"), "{by}");
    }
    for (cfg1, cfg2, tsize) in [
        (short | CRCEN, CONTROLLER, 2),
        (short, CONTROLLER | comm(0b01), 2),
        (short, CONTROLLER, 0),
        (frames(4), CONTROLLER, 2),
    ] {
        let mut b = bench();
        b.configure(cfg1, cfg2, tsize).enable(0).send(Size::Half, 0).start();
        b.wait(200);
        b.clean();
    }
}

// ---- the registers ----

/// SPE and IOLOCK protect the settings, but for the DMA's enables.
///
/// RM0456 rev 7 sections 68.8.1 to 68.8.4: IOLOCK is "cleared by hardware
/// exclusively whenever the SPE bit is changed from 1 to 0".
#[test]
fn spe_and_iolock_protect_the_settings() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).set(reg::CR1, SSI | IOLOCK).set(reg::CR1, SSI);
    assert_eq!(b.get(reg::CR1), SSI | IOLOCK);
    b.set(reg::CFG2, 0);
    assert_eq!(b.get(reg::CFG2), CONTROLLER);
    b.enable(0).set(reg::CFG1, TXDMAEN | RXDMAEN).set(reg::CFG2, 0);
    b.set(reg::CRCPOLY, 1).set(reg::UDRDR, 1).set(reg::AUTOCR, 1 << 20);
    assert_eq!(b.get(reg::CFG1), BYTES | TXDMAEN | RXDMAEN);
    assert_eq!(b.get(reg::CFG2), CONTROLLER);
    assert_eq!((b.get(reg::CRCPOLY), b.get(reg::UDRDR), b.get(reg::AUTOCR)), (0x107, 0, 0));
    assert_eq!(b.refused(reg::CR2, 2), "changing an SPI's TSIZE while SPE is set");
    b.disable();
    assert_eq!(b.get(reg::CR1), SSI);
    b.enable(0).set(reg::CR1, SSI | SPE | IOLOCK);
    assert_eq!(b.get(reg::CR1), SSI | SPE);
    let what = "changing HDDIR, TCRCINI, RCRCINI or CRC33_17 while SPE is set";
    for bit in [HDDIR, TCRCINI, RCRCINI, CRC33_17] {
        assert_eq!(b.refused(reg::CR1, SSI | SPE | bit), what);
    }
}

/// The registers keep the bits that they have, and what has no model is
/// refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.set(reg::UDRDR, u32::MAX).set(reg::AUTOCR, 0x1F << 16).set(reg::RXDR, 1);
    assert_eq!((b.get(reg::UDRDR), b.get(reg::AUTOCR)), (u32::MAX, 0x1F << 16));
    assert_eq!((b.get(reg::TXDR), b.get(reg::IFCR), b.get(reg::RXDR)), (0, 0, 0));
    for (offset, value, refusal) in [
        (reg::CR1, 1 << 17, RESERVED),
        (reg::CR1, CSTART, "setting an SPI's CSTART with SPE clear"),
        (reg::CR1, CSTART | SPE, "setting an SPI's CSTART with SPE clear"),
        (reg::CR2, 1 << 16, RESERVED),
        (reg::CFG1, 1 << 29 | 1 << 21, RESERVED),
        (reg::CFG2, 1 << 27, RESERVED),
        (reg::CFG2, 2 << 19, RESERVED),
        (reg::CFG2, AFCNTR, "the pins of an SPI target with SPE clear (SPI_CFG2 AFCNTR)"),
        (reg::IER, 1 << 10, RESERVED),
        (reg::AUTOCR, 1, RESERVED),
    ] {
        assert_eq!(b.refused(offset, value), refusal);
    }
    b.set(reg::CFG1, 7 << 16 | 2);
    assert_eq!(b.refused(reg::CR1, SPE), "an SPI's DSIZE below 3, which is \"not used\"");
    let what_packet = "an SPI's packet (FTHLV and DSIZE) of more than half of the FIFO";
    for (size, most) in [(8, 8), (16, 4), (24, 2), (32, 2)] {
        b.disable().set(reg::CFG1, frames(size) | packet(most)).enable(0).disable();
        b.set(reg::CFG1, frames(size) | packet(most + 1));
        assert_eq!(b.refused(reg::CR1, SPE), what_packet, "{size}");
    }
    let halfword = what(b.mcu.read(SPI1 + reg::SR, Size::Half).unwrap_err());
    assert_eq!(halfword, "a byte or halfword access to an SPI register other than the data's");
}

/// SPI3 has a limited set of features.
///
/// RM0456 rev 7 table 696 and the notes of sections 68.8.2 to 68.8.14: frames
/// of 8 or 16 bits, a FIFO of 8 bytes, 10 bits of TSIZE, no CTSIZE, and CRCs of
/// 8 or 16 bits.
#[test]
fn spi3_has_fewer_features() {
    let mut b = bench();
    b.spi = SPI3;
    b.set(reg::CR1, SSI).set(reg::CFG1, 0);
    assert_eq!(b.get(reg::CFG1), 7 << 16 | 7);
    b.set(reg::CFG1, 8 << 16 | 8);
    assert_eq!(b.get(reg::CFG1), 15 << 16 | 15);
    for bit in [1 << 4, 1 << 7, 1 << 8, 1 << 20] {
        assert_eq!(b.refused(reg::CFG1, bit), RESERVED);
    }
    assert_eq!(b.refused(reg::CR2, 1 << 10), RESERVED);
    b.set(reg::CRCPOLY, 0x1234_1021).set(reg::UDRDR, u32::MAX);
    assert_eq!((b.get(reg::CRCPOLY), b.get(reg::UDRDR)), (0x1021, 0xFFFF));
    b.set(reg::CFG1, BYTES | packet(4)).set(reg::CFG2, CONTROLLER).set(reg::CR2, 20).enable(0);
    assert_eq!(b.get(reg::SR), TXP, "no CTSIZE");
    b.send(Size::Word, 0).send(Size::Byte, 0);
    assert!(!b.has(TXP));
    b.disable().set(reg::CFG1, frames(16) | CRCEN | 15 << 16).set(reg::CR2, 0x3FF);
    assert_eq!(b.refused(reg::CR1, SSI | SPE), "an SPI's CRC with TSIZE at 0 or its most");
    b.set(reg::CR2, 1).set(reg::CRCPOLY, 0x1021);
    let what = "an SPI's CRC polynomial that is not longer than DSIZE";
    assert_eq!(b.refused(reg::CR1, SSI | SPE), what);
    // With CRC33_17 the polynomial has 17 bits, so the ones have 16.
    b.set(reg::CR1, SSI | SPE | CRC33_17 | TCRCINI);
    assert_eq!((b.get(reg::TXCRC), b.get(reg::RXCRC)), (0xFFFF, 0));
}

/// The SPI needs its clock, whose loss in a transfer is a finding, and a reset
/// by RCC ends what it does.
#[test]
fn rcc_clocks_and_resets_the_spi() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0).start();
    b.wait(10);
    let enr = b.peek(APB2ENR);
    let (kind, by) = finding(b.mcu.write(APB2ENR, Size::Word, enr & !SPI1EN).unwrap_err());
    assert_eq!((kind, &*by), (FindingKind::ClockStopped, BY));

    // The last edge of SCK is still to come after EOT.
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0).start();
    b.until(EOT);
    let (kind, _) = finding(b.mcu.write(APB2ENR, Size::Word, enr & !SPI1EN).unwrap_err());
    assert_eq!(kind, FindingKind::ClockStopped);

    // With a prescaler PCLK need not have an edge where the SPI goes on.
    let mut b = bench();
    b.poke(CFGR2, 0b100 << 8);
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0).start();
    b.wait(10);
    let refused = what(b.mcu.write(APB2ENR, Size::Word, enr & !SPI1EN).unwrap_err());
    assert_eq!(refused, "stopping the clock of a busy SPI with an APB prescaler above 1");

    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0).start();
    b.wait(10);
    let rstr = APB2ENR - 0x28;
    b.poke(rstr, SPI1EN).poke(rstr, 0);
    // Neither its clock nor the prescaler is held any more.
    b.poke(APB2ENR, enr & !SPI1EN).poke(APB2ENR, enr);
    b.poke(CFGR2, 0b100 << 8).poke(CFGR2, 0);
    assert_eq!((b.get(reg::CR1), b.get(reg::CFG1)), (0, 7 << 16 | 7));
    assert_eq!(b.level(b.sck), Level::Floating);
    b.wait(100);
    b.configure(BYTES, CONTROLLER, 1).enable(0).send(Size::Byte, 0x5A).start();
    b.until(EOT);
    assert_eq!(b.receive(Size::Byte), 0x5A);
    b.wait(2 * HALF).disable().poke(APB2ENR, enr & !SPI1EN);
    let refused = what(b.mcu.read(SPI1 + reg::SR, Size::Word).unwrap_err());
    assert_eq!(refused, "an SPI interface with its clock disabled in RCC");
}
