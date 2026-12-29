//! The SPI on an STM8S103F3 and an STM8S105, at the 2 MHz of reset, where a
//! cycle of fMASTER lasts 0.5 µs. SCK is on PC5, MOSI on PC6 and MISO on
//! PC7, and on the STM8S105 NSS is on PE5 (DS6120 rev 15 table 6, DS5855
//! rev 16 table 6). Most tests set the SPI up through the debugger while the
//! core sleeps, with MOSI looped back to MISO through a buffer on the board.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, ComponentId, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;
use microsim_parts::buffer::{Timing, buffer};
use microsim_parts::memory::w25q16jv::{self, Part};

use crate::chip::{Config, Standalone};
use crate::description::Description;
use crate::halt::tests::{in_chip, of_u1};
use crate::{stm8s103, stm8s105};

/// The SPI's registers. DS6120 rev 15 table 8.
const SPI: u32 = 0x5200;
const SPI_CR1: u32 = SPI;
const SPI_CR2: u32 = SPI + 1;
const SPI_ICR: u32 = SPI + 2;
const SPI_SR: u32 = SPI + 3;
const SPI_DR: u32 = SPI + 4;
const SPI_CRCPR: u32 = SPI + 5;
const SPI_RXCRCR: u32 = SPI + 6;
const SPI_TXCRCR: u32 = SPI + 7;
const PC_CR1: u32 = 0x500D;
const CLK_PCKENR1: u32 = 0x50C7;

/// The SPI's interrupt. DS6120 rev 15 table 10.
const IRQ: u32 = 10;

/// A master with software NSS, SSI high, and SCK at fMASTER / 8: BR 2.
const MASTER: u32 = MSTR | 2 << 3;
/// Half a period of SCK with BR 2, in cycles: 2² cycles of fMASTER.
const HALF: u64 = 4;
/// CR2 for a master with software NSS.
const SOFTWARE_NSS: u32 = SSM | SSI;

/// The most cycles a test runs for.
const MAX_CYCLES: u64 = 10_000;

/// SPI_CR1's bits. RM0016 rev 14 section 20.4.1.
const SPE: u32 = 1 << 6;
const MSTR: u32 = 1 << 2;
const CPOL: u32 = 1 << 1;
const CPHA: u32 = 1 << 0;
const LSBFIRST: u32 = 1 << 7;
/// SPI_CR2's bits. Section 20.4.2.
const SSM: u32 = 1 << 1;
const SSI: u32 = 1 << 0;
/// SPI_ICR's bits. Section 20.4.3.
const TXIE: u32 = 1 << 7;
const RXIE: u32 = 1 << 6;
const ERRIE: u32 = 1 << 5;
/// SPI_SR's bits. Section 20.4.4.
const BSY: u32 = 1 << 7;
const OVR: u32 = 1 << 6;
const MODF: u32 = 1 << 5;
const TXE: u32 = 1 << 1;
const RXNE: u32 = 1 << 0;

/// The SPI refusing something it does not model.
fn refused(what: &'static str) -> Result<(), ComponentFault> {
    Err(ComponentFault::Peripheral {
        peripheral: "SPI".into(),
        fault: PeripheralFault::Unmodelled { what },
    })
}

struct Bench {
    mcu: Standalone,
    sck: NetId,
    mosi: NetId,
    miso: NetId,
    /// The component that the test's drivers belong to.
    bench: ComponentId,
}

/// A chip of `device` running `hex` from power-on.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// A chip of `device` running `hex`, whose core sleeps in WFI, with SCK,
/// MOSI and MISO
/// push-pull and MISO pulled up, as PC_CR1 makes them (RM0016 rev 14
/// section 11.8.1), and nothing on its pins.
fn board_running(device: &'static Description, hex: &str) -> Bench {
    let mut mcu = chip_of(device, hex);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.write(PC_CR1, Size::Byte, 0xE0).unwrap();
    let [sck, mosi, miso] = ["PC5", "PC6", "PC7"].map(|pin| mcu.pad(pin).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    Bench { mcu, sck, mosi, miso, bench }
}

/// A chip of `device` whose core sleeps in WFI.
fn board_of(device: &'static Description) -> Bench {
    board_running(device, stm8_asm!("wfi"))
}

/// Sleeps in WFI, with a handler for the SPI's interrupt, IRQ 10, at
/// vector 12 (RM0016 rev 14 section 6.1), that returns at once.
const HANDLED: &str = stm8_asm!(
    "
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int start
        int handler
    start:
        wfi
        jra start
    handler:
        iret
    "
);

/// An idle STM8S103F3 with MOSI looped back to MISO.
fn bench() -> Bench {
    bench_running(stm8_asm!("wfi"))
}

/// [`bench`], running `hex`.
fn bench_running(hex: &str) -> Bench {
    let mut b = board_running(stm8s103::device(), hex);
    let mut bench = b.mcu.sim.build(b.bench);
    let (mosi, miso) = (In::new(&bench, b.mosi), b.miso);
    let output = Out::delayed(&mut bench, miso, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut bench, mosi, [], |_| Some(true), output, timing);
    // The buffer drives MISO, so PC7 needs no pull-up.
    b.set(PC_CR1, 0x60);
    b
}

/// An idle STM8S103F3 as master with software NSS, `cr1` in CR1.
fn master(cr1: u32) -> Bench {
    let mut b = bench();
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | cr1 | SPE);
    b
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn now(&self) -> u64 {
        self.mcu.cycles()
    }

    fn write(&mut self, addr: u32, value: u32) -> Result<(), ComponentFault> {
        self.mcu.write(addr, Size::Byte, value).map_err(of_u1)
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.write(addr, value).unwrap();
        self
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Byte).unwrap()
    }

    /// Run until a bit of `flags` is set in SPI_SR, or cleared with `set`
    /// false, and return the first cycle at which it reads so.
    fn until(&mut self, flags: u32, set: bool) -> u64 {
        for _ in 0..MAX_CYCLES {
            if (self.read(SPI_SR) & flags != 0) == set {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("SPI_SR is {:#x}", self.read(SPI_SR));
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

    /// The level of `net` at each of the given cycles, as bits.
    fn bits_at(&self, net: NetId, cycles: impl IntoIterator<Item = u64>) -> Vec<u8> {
        let clock = self.mcu.chip.clock();
        let nets = self.mcu.nets();
        let level = |cycle| nets.level_at(net, clock.time_of_edge(cycle));
        cycles.into_iter().map(|cycle| u8::from(level(cycle) == Level::High)).collect()
    }

    /// The SPI's interrupt requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() & 1 << IRQ != 0
    }

    /// A driver from the board on `net`, driving `drive` from now.
    fn driver(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.nets_mut().driver_add(net, self.bench, Electrical::PLACEHOLDER);
        let now = self.mcu.time_of_cycle(self.now());
        self.mcu.driver_schedule(driver, drive, now);
        let next = self.now() + 1;
        self.at(next);
        driver
    }

    fn findings(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// The SCK edges of `bits` periods from `start`, with SCK idle at `idle`.
fn clock(start: u64, half: u64, bits: u64, idle: Level) -> Vec<(u64, Level)> {
    let active = if idle == Level::High { Level::Low } else { Level::High };
    let edge = |n: u64| (start + n * half, if n % 2 == 1 { active } else { idle });
    (1..=2 * bits).map(edge).collect()
}

/// The bits of `byte`, MSB first.
fn bits(byte: u8) -> Vec<u8> {
    (0..8).rev().map(|bit| byte >> bit & 1).collect()
}

/// RM0016 rev 14 section 20.4: the registers' reset values. SR resets to
/// 0x02, TXE, and CRCPR to 0x07.
#[test]
fn the_registers_reset_to_rm0016s_values() {
    let mut b = bench();
    let values = [SPI_CR1, SPI_CR2, SPI_ICR, SPI_SR, SPI_DR, SPI_CRCPR].map(|addr| b.read(addr));
    assert_eq!(values, [0x00, 0x00, 0x00, 0x02, 0x00, 0x07]);
}

/// With CPOL and CPHA clear, SCK idles low, MOSI has each bit from the
/// falling edge before it, MSB first, and the rising edge samples it. BSY
/// and TXE rise 2 cycles after the write, the byte's first edge comes half
/// a period later, and RXNE rises a cycle after the last sampling edge.
///
/// RM0016 rev 14 section 20.3.1: "If CPOL is reset, SCK pin has a low
/// level idle state", and with CPHA reset "the first edge on the SCK pin
/// ... is the MSBit capture strobe". Section 20.4.1, BR: "010: fMASTER/8".
/// Section 20.3.5: "there is a 2 CPU clock period delay between the write
/// operation to SPI_DR and the BSY bit setting", TXE "is set when the data
/// is transferred from the Tx buffer to the shift register", and RXNE "is
/// set on the last sampling clock edge".
#[test]
fn mode_0_shifts_on_falling_edges_and_samples_on_rising_ones() {
    let mut b = master(0);
    assert_eq!(b.level(b.sck), Level::Low);
    let written = b.now();
    b.set(SPI_DR, 0xA5);
    assert_eq!(b.read(SPI_SR) & (BSY | TXE), 0);
    let start = written + 2;
    assert_eq!(b.until(BSY | TXE, true), start);
    assert_eq!(b.read(SPI_SR) & (BSY | TXE), BSY | TXE);
    assert_eq!(b.until(RXNE, true), start + 15 * HALF + 1);
    assert_eq!(b.until(BSY, false), start + 16 * HALF);
    assert_eq!(b.edges(b.sck, written), clock(start, HALF, 8, Level::Low));
    let samples = (0..8).map(|bit| start + (2 * bit + 1) * HALF);
    assert_eq!(b.bits_at(b.mosi, samples), bits(0xA5));
    assert_eq!(b.read(SPI_DR), 0xA5);
    assert_eq!(b.read(SPI_SR) & (RXNE | BSY), 0);
    assert_eq!(b.findings(), []);
}

/// With CPHA set, MOSI has each bit from the rising edge, and the falling
/// edge that follows samples it.
///
/// RM0016 rev 14 section 20.3.1: "If CPHA bit is set, the second edge on
/// the SCK pin (falling edge if the CPOL bit is reset ...) is the MSBit
/// capture strobe."
#[test]
fn mode_1_shifts_on_rising_edges_and_samples_on_falling_ones() {
    let mut b = master(CPHA);
    let written = b.now();
    b.set(SPI_DR, 0x3C);
    let start = written + 2;
    assert_eq!(b.until(RXNE, true), start + 16 * HALF + 1);
    assert_eq!(b.edges(b.sck, written), clock(start, HALF, 8, Level::Low));
    let samples = (0..8).map(|bit| start + (2 * bit + 2) * HALF);
    assert_eq!(b.bits_at(b.mosi, samples), bits(0x3C));
    assert_eq!(b.edges(b.mosi, written)[0].0, start + HALF, "the first bit at the first edge");
    assert_eq!(b.read(SPI_DR), 0x3C);
}

/// With CPOL set, SCK idles high, in both phases.
///
/// RM0016 rev 14 section 20.3.1: "If CPOL is set, SCK pin has a high level
/// idle state."
#[test]
fn cpol_idles_sck_high() {
    for (cpha, byte) in [(0, 0x96), (CPHA, 0x69)] {
        let mut b = master(CPOL | cpha);
        assert_eq!(b.level(b.sck), Level::High);
        let written = b.now();
        b.set(SPI_DR, byte);
        b.until(RXNE, true);
        b.until(BSY, false);
        assert_eq!(b.edges(b.sck, written), clock(written + 2, HALF, 8, Level::High));
        assert_eq!(b.read(SPI_DR), byte);
    }
}

/// BR divides fMASTER by 2 to 256.
///
/// RM0016 rev 14 section 20.4.1: "000: fMASTER/2" to "111: fMASTER/256".
#[test]
fn br_divides_fmaster_by_2_to_256() {
    for br in [0, 7] {
        let mut b = bench();
        b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MSTR | br << 3 | SPE);
        let written = b.now();
        b.set(SPI_DR, 0xFF);
        b.until(RXNE, true);
        b.until(BSY, false);
        let half = 1 << br;
        assert_eq!(b.edges(b.sck, written), clock(written + 2, half, 8, Level::Low));
    }
}

/// LSBFIRST shifts the least significant bit first.
///
/// RM0016 rev 14 section 20.4.1, LSBFIRST: "1: LSB is transmitted first".
#[test]
fn lsbfirst_shifts_the_least_significant_bit_first() {
    let mut b = master(LSBFIRST);
    let written = b.now();
    b.set(SPI_DR, 0x0F);
    b.until(RXNE, true);
    let samples = (0..8).map(|bit| written + 2 + (2 * bit + 1) * HALF);
    assert_eq!(b.bits_at(b.mosi, samples), [1, 1, 1, 1, 0, 0, 0, 0]);
    assert_eq!(b.read(SPI_DR), 0x0F);
}

/// A byte written while one is shifted out follows it at once: SCK runs on
/// without a gap and BSY stays set.
///
/// RM0016 rev 14 section 20.3.5: "if the software is fast enough to detect
/// each TXE rising edge ... and to immediately write the SPI_DR register
/// before the ongoing data transfer is complete ... there is no
/// discontinuity in the generation of the SPI clock between each data and
/// the BSY bit will never be reset between each data transfer."
#[test]
fn a_byte_written_during_another_follows_it_without_a_gap() {
    let mut b = master(0);
    let written = b.now();
    b.set(SPI_DR, 0x12);
    let start = b.until(TXE, true);
    b.set(SPI_DR, 0x34);
    assert_eq!(b.read(SPI_SR) & TXE, 0);
    assert_eq!(b.until(RXNE, true), start + 15 * HALF + 1);
    assert_eq!(b.read(SPI_DR), 0x12);
    b.at(start + 16 * HALF);
    assert_eq!(b.read(SPI_SR) & (BSY | TXE), BSY | TXE);
    assert_eq!(b.until(RXNE, true), start + 31 * HALF + 1);
    assert_eq!(b.read(SPI_DR), 0x34);
    assert_eq!(b.until(BSY, false), start + 32 * HALF);
    assert_eq!(b.edges(b.sck, written), clock(start, HALF, 16, Level::Low));
}

/// A byte that arrives with RXNE set is lost and sets OVR. DR keeps the
/// byte before it. A read of SR clears OVR only after a read of DR.
///
/// RM0016 rev 14 section 20.3.9: "the receiver buffer contents will not be
/// updated with the newly received data ... A read to the SPI_DR register
/// returns this byte", and "Clearing the OVR bit is done by a read access
/// to the SPI_DR register followed by a read access to the SPI_SR
/// register."
#[test]
fn a_byte_that_arrives_with_rxne_set_is_lost_and_sets_ovr() {
    let mut b = master(0);
    b.set(SPI_DR, 0x11);
    b.until(TXE, true);
    b.set(SPI_DR, 0x22);
    b.until(OVR, true);
    b.until(BSY, false);
    assert_eq!(b.read(SPI_SR) & OVR, OVR, "a read of SR alone keeps OVR");
    assert_eq!(b.read(SPI_DR), 0x11);
    assert_eq!(b.read(SPI_SR) & (OVR | RXNE), 0);
}

/// Each flag requests the interrupt with its enable bit, from the cycle
/// after it rises.
///
/// RM0016 rev 14 section 20.3.11, table 46: TXE with TXIE, RXNE with RXIE,
/// and MODF and OVR with ERRIE.
#[test]
fn txe_rxne_and_ovr_request_the_interrupt_with_their_enable_bits() {
    let mut b = bench_running(HANDLED);
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE);
    let cycle = b.now();
    b.set(SPI_ICR, TXIE);
    assert!(!b.requested(cycle) && b.requested(cycle + 1), "TXE is set");
    b.set(SPI_ICR, RXIE);
    b.set(SPI_DR, 0x5A);
    let rxne = b.until(RXNE, true);
    assert!(!b.requested(rxne) && b.requested(rxne + 1));
    b.set(SPI_DR, 0x5A);
    b.until(OVR, true);
    b.set(SPI_ICR, ERRIE);
    let cycle = b.now();
    assert!(b.requested(cycle + 1), "OVR is set");
    b.read(SPI_DR);
    b.read(SPI_SR);
    assert!(!b.requested(cycle + 2));
}

/// A master whose SSI is cleared under SSM sets MODF, and SPE and MSTR
/// clear, which releases its pins. SPE and MSTR cannot be set again until
/// an access to SR and then a write to CR1 clear MODF.
///
/// RM0016 rev 14 section 20.3.9: "Master mode fault occurs when the master
/// device has ... SSI bit low (in NSS software mode)": "The SPE bit is
/// reset ... The MSTR bit is reset", "Use the following software sequence
/// to clear the MODF bit: 1. Make a read or write access to the SPI_SR
/// register while the MODF bit is set. 2. Then write to the SPI_CR1
/// register", and "hardware does not allow you to set the SPE and MSTR bits
/// while the MODF bit is set."
#[test]
fn a_master_whose_ssi_clears_sets_modf_and_stops() {
    let mut b = master(0);
    assert_eq!(b.level(b.sck), Level::Low);
    b.set(SPI_CR2, SSM);
    assert_eq!(b.read(SPI_CR1) & (SPE | MSTR), 0);
    assert_eq!(b.level(b.sck), Level::High, "released to PC5's pull-up");
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE);
    assert_eq!(b.read(SPI_CR1) & (SPE | MSTR), 0, "MODF keeps them clear");
    assert_eq!(b.read(SPI_SR) & MODF, MODF);
    b.set(SPI_CR1, MASTER | SPE);
    assert_eq!(b.read(SPI_SR) & MODF, 0);
    assert_eq!(b.read(SPI_CR1) & (SPE | MSTR), SPE | MSTR);
    assert_eq!(b.level(b.sck), Level::Low);
}

/// A master with hardware NSS sets MODF when NSS goes low.
///
/// RM0016 rev 14 section 20.3.9: "Master mode fault occurs when the master
/// device has its NSS pin pulled low (in NSS hardware mode)".
#[test]
fn a_master_with_hardware_nss_sets_modf_when_nss_goes_low() {
    let mut b = board_of(stm8s105::device());
    let nss = b.mcu.pad("PE5").unwrap();
    let driver = b.driver(nss, Drive::High);
    b.set(SPI_CR1, MASTER | SPE);
    assert_eq!(b.read(SPI_CR1) & SPE, SPE);
    let now = b.now();
    let at = b.mcu.time_of_cycle(now + 3) + Time::from_ns(200);
    b.mcu.driver_schedule(driver, Drive::Low, at);
    b.at(now + 3);
    assert_eq!(b.read(SPI_SR) & MODF, 0);
    b.at(now + 4);
    assert_eq!(b.read(SPI_SR) & MODF, MODF);
    assert_eq!(b.read(SPI_CR1) & (SPE | MSTR), 0);
}

/// On the STM8S103, NSS is only on PA3, with the option bit AFR1 set
/// (DS6120 rev 15 table 6), so hardware NSS reads no pin with the option
/// bytes as shipped.
#[test]
fn hardware_nss_is_undefined_where_no_pin_carries_it() {
    let mut b = bench();
    let fault = b.write(SPI_CR1, MASTER | SPE);
    assert!(
        matches!(fault, Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "SPI"),
        "{fault:?}"
    );
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE);
    assert!(
        matches!(b.write(SPI_CR2, 0), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "SPI")
    );
}

/// A slave selected through SSI takes MOSI on the rising edges of SCK and
/// shifts DR out on MISO from the falling ones, MSB first. The first edge
/// sets TXE and BSY, the last sampling edge RXNE, and the last edge clears
/// BSY.
///
/// RM0016 rev 14 section 20.3.2: "In NSS Software mode, set the SSM bit
/// and clear the SSI bit", "Clear the MSTR bit and set the SPE bit", and
/// "the MOSI pin is a data input and the MISO pin is a data output".
/// Section 20.3.5: "the data is parallel loaded from the Tx buffer into the
/// 8-bit shift register during the first bit transmission".
#[test]
fn a_slave_shifts_dr_out_on_miso_as_sck_clocks_mosi_in() {
    let mut b = board_of(stm8s103::device());
    let sck = b.driver(b.sck, Drive::Low);
    let mosi = b.driver(b.mosi, Drive::Low);
    b.set(SPI_CR2, SSM).set(SPI_CR1, SPE).set(SPI_DR, 0x3C);
    assert_eq!(b.read(SPI_SR) & (TXE | BSY), 0);
    let start = b.now() + 2;
    let time = |edge: u64| b.mcu.time_of_cycle(start + edge * HALF) + Time::from_ns(200);
    let times: Vec<Time> = (0..=16).map(time).collect();
    for (bit, level) in bits(0xA5).into_iter().enumerate() {
        let drive = if level == 1 { Drive::High } else { Drive::Low };
        b.mcu.driver_schedule(mosi, drive, times[2 * bit]);
        b.mcu.driver_schedule(sck, Drive::High, times[2 * bit + 1]);
        b.mcu.driver_schedule(sck, Drive::Low, times[2 * bit + 2]);
    }
    b.at(start + HALF + 1);
    assert_eq!(b.read(SPI_SR) & (TXE | BSY), TXE | BSY);
    b.at(start + 15 * HALF + 1);
    assert_eq!(b.read(SPI_SR) & (RXNE | BSY), RXNE | BSY);
    b.at(start + 16 * HALF + 1);
    assert_eq!(b.read(SPI_SR) & (RXNE | BSY), RXNE);
    assert_eq!(b.read(SPI_DR), 0xA5);
    let nets = b.mcu.nets();
    let sampled = (0..8).map(|bit| nets.level_at(b.miso, times[2 * bit + 1]));
    let sampled: Vec<u8> = sampled.map(|level| u8::from(level == Level::High)).collect();
    assert_eq!(sampled, bits(0x3C));
    assert_eq!(b.findings(), []);
}

/// A slave whose DR was not written for a byte puts a level nobody knows on
/// MISO, and one that is not selected leaves MISO to its port.
///
/// RM0016 rev 14 section 20.3.5: "The software must have written the data
/// to be sent before the SPI master device initiates the transfer." Section
/// 20.3.2, note: "The SPI_MISO pin is controlled by the SPI peripheral only
/// when the NSS signal is active and the device is selected as slave."
#[test]
fn a_slave_drives_miso_only_when_selected_and_written() {
    let mut b = board_of(stm8s103::device());
    b.driver(b.sck, Drive::Low);
    b.set(SPI_CR2, SSM | SSI).set(SPI_CR1, SPE);
    assert_eq!(b.level(b.miso), Level::High, "PC7's pull-up");
    b.set(SPI_CR2, SSM);
    assert_eq!(b.level(b.miso), Level::Unknown);
    b.set(SPI_DR, 0x80);
    assert_eq!(b.level(b.miso), Level::High);
    b.set(SPI_CR2, SSM | SSI);
    assert_eq!(b.level(b.miso), Level::High, "PC7's pull-up");
}

/// A slave deselected in the middle of a byte faults, as RM0016 does not
/// say what it does then.
#[test]
fn a_slave_deselected_in_the_middle_of_a_byte_faults() {
    let mut b = board_of(stm8s105::device());
    let nss = b.mcu.pad("PE5").unwrap();
    let nss = b.driver(nss, Drive::Low);
    let sck = b.driver(b.sck, Drive::Low);
    b.driver(b.mosi, Drive::Low);
    b.set(SPI_CR1, SPE).set(SPI_DR, 0);
    let now = b.now();
    let at = |cycle: u64| b.mcu.time_of_cycle(cycle) + Time::from_ns(200);
    let (rise, deselect) = (at(now + 2), at(now + 6));
    b.mcu.driver_schedule(sck, Drive::High, rise);
    b.mcu.driver_schedule(nss, Drive::High, deselect);
    let fault = b.mcu.advance_to(b.mcu.time_of_cycle(now + 10));
    assert_eq!(
        fault,
        Err(in_chip(
            stm8s105::PART,
            ComponentFault::Peripheral {
                peripheral: "SPI".into(),
                fault: PeripheralFault::Unmodelled {
                    what: "the SPI deselected as slave in the middle of a byte"
                },
            }
        ))
    );
}

/// SCK edges closer than a cycle of fMASTER are a finding.
///
/// RM0016 rev 14 section 20.2: "Slave mode frequency (fMASTER/2 max.)".
#[test]
fn a_slaves_sck_above_fmaster_over_2_is_a_finding() {
    let mut b = board_of(stm8s103::device());
    let sck = b.driver(b.sck, Drive::Low);
    b.driver(b.mosi, Drive::Low);
    b.set(SPI_CR2, SSM).set(SPI_CR1, SPE).set(SPI_DR, 0);
    let start = b.mcu.time_of_cycle(b.now() + 2);
    for edge in 0..16 {
        let drive = if edge % 2 == 0 { Drive::High } else { Drive::Low };
        b.mcu.driver_schedule(sck, drive, start + Time::from_ns(300 * edge));
    }
    let end = b.now() + 20;
    b.mcu.sim.allow(FindingKind::ClockFrequency);
    b.at(end);
    assert!(b.findings().contains(&FindingKind::ClockFrequency), "{:?}", b.findings());
}

/// CRC, 1-line bidirectional mode and receive-only mode are not modelled.
#[test]
fn crc_bidirectional_and_receive_only_modes_fault() {
    let mut b = bench();
    for (cr2, what) in [
        (1 << 7, "1-line bidirectional mode (CR2.BDM)"),
        (1 << 5, "CRC (CR2.CRCEN, CRCNEXT)"),
        (1 << 2, "receive-only mode (CR2.RXONLY)"),
    ] {
        assert_eq!(b.write(SPI_CR2, cr2), refused(what));
    }
}

/// Writes that RM0016 rules out fault: DR with SPE clear, or over a byte
/// waiting in the Tx buffer, CPOL or CPHA with SPE set, and BR during a
/// byte.
///
/// RM0016 rev 14 section 20.3.5: "The software must ensure that TXE flag is
/// set to 1 before attempting to write into the Tx buffer." Section 20.3.1,
/// note 1: "Prior to changing the CPOL/CPHA bits the SPI must be disabled".
/// Section 20.4.1, BR: "These bits should not be changed when the
/// communication is ongoing."
#[test]
fn writes_that_rm0016_rules_out_fault() {
    let mut b = bench();
    assert_eq!(b.write(SPI_DR, 0), refused("writing DR while SPE is clear"));
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE);
    assert_eq!(
        b.write(SPI_CR1, MASTER | CPOL | SPE),
        refused("changing CPOL or CPHA while SPE is set")
    );
    b.set(SPI_DR, 0);
    assert_eq!(
        b.write(SPI_DR, 0),
        refused("writing DR while TXE is clear, over the byte waiting to be sent")
    );
    assert_eq!(
        b.write(SPI_CR1, MSTR | SPE),
        refused("changing BR, MSTR or LSBFIRST during a byte")
    );
    assert_eq!(
        b.write(SPI_CR1, MASTER),
        refused("clearing SPE during a byte, or with one waiting in DR")
    );
    b.until(TXE, true);
    b.until(BSY, false);
    b.set(SPI_CR1, MASTER);
    assert_eq!(b.read(SPI_CR1), MASTER);
}

/// RXCRCR and TXCRCR reset to 0x00 in RM0016 rev 14 sections 20.4.7 and
/// 20.4.8, and in DS7147 rev 10 table 9, but to 0xFF in DS6120 rev 15 and
/// DS5855 rev 16 table 8 and DS5839 rev 13 table 9, so a read of either is
/// undefined.
#[test]
fn a_read_of_rxcrcr_or_txcrcr_is_undefined() {
    let mut b = bench();
    for addr in [SPI_RXCRCR, SPI_TXCRCR] {
        let read = b.mcu.read(addr, Size::Byte).map_err(of_u1);
        assert!(
            matches!(read, Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "SPI"),
            "{read:?}"
        );
    }
}

/// The registers need the SPI's clock, PCKEN11 in CLK_PCKENR1.
///
/// RM0016 rev 14 section 9.9.7, table 17: PCKEN11 gates the SPI.
#[test]
fn the_spi_needs_its_clock_gate() {
    let mut b = bench();
    b.set(CLK_PCKENR1, 0xFD);
    assert_eq!(
        b.write(SPI_CR2, 0),
        refused("an access with the SPI's clock gated off in CLK_PCKENR1")
    );
}

/// RM0016 rev 14 section 9.5: firmware has to "disable properly the
/// peripheral using the appropriate bit, before stopping the corresponding
/// clock", so closing the gate of a master with SPE set is a finding.
/// Section 20.3.10 table 45 has a slave go on detecting SCK without fMASTER
/// in Halt mode, which the model does not, so closing a slave's faults.
#[test]
fn gating_off_the_clock_of_an_enabled_spi() {
    let mut b = bench();
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE);
    let Err(ComponentFault::Finding { kind, by, .. }) = b.write(CLK_PCKENR1, 0xFD) else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::ClockStopped, "SPI"));

    let mut b = bench();
    b.set(SPI_CR2, SSM).set(SPI_CR1, SPE);
    let what = "stopping the SPI's clock in slave mode";
    assert_eq!(
        b.write(CLK_PCKENR1, 0xFD),
        Err(ComponentFault::Peripheral {
            peripheral: "CLK".into(),
            fault: PeripheralFault::Unmodelled { what }
        })
    );
}

/// RM0016 rev 14 section 20.3.10 table 45: in Halt mode, which stops
/// fMASTER, "communication resumes when the device is woken up", as it does
/// behind a closed gate (section 9.5). Closing the gate in the middle of a
/// byte holds SCK, and the byte goes on once the gate opens, each from the
/// chip's next edge.
#[test]
fn a_master_holds_its_byte_while_its_clock_is_stopped() {
    let mut b = master(0);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    let written = b.now();
    b.set(SPI_DR, 0xA5);
    let start = written + 2;
    let closed = start + 3 * HALF;
    b.at(closed).set(CLK_PCKENR1, 0xFD);
    b.at(closed + 40).set(CLK_PCKENR1, 0xFF);
    let held = clock(start, HALF, 8, Level::Low);
    let held = held.into_iter().map(|(cycle, level)| match cycle > closed {
        true => (cycle + 40, level),
        false => (cycle, level),
    });
    b.at(start + 16 * HALF + 41);
    assert_eq!(b.edges(b.sck, written), held.collect::<Vec<_>>());
    assert_eq!(b.read(SPI_DR), 0xA5);
}

/// Reads the W25Q16JV's JEDEC ID at fMASTER / 2, with /CS on PA4, and shows
/// the manufacturer ID on PB0 to PB7 and the memory type on PD0 to PD7,
/// leaving out PD1, SWIM's.
const JEDEC_ID: &str = stm8_asm!(
    "
        int start
    start:
        mov 0x5000, #0x10   ; PA_ODR: PA4 high
        mov 0x5002, #0x10   ; PA_DDR: PA4 an output
        mov 0x5003, #0x10   ; PA_CR1: push-pull
        mov 0x500D, #0xE0   ; PC_CR1: SCK and MOSI push-pull, MISO pulled up
        mov 0x5007, #0xFF   ; PB_DDR: outputs
        mov 0x5008, #0xFF   ; PB_CR1: push-pull
        mov 0x5011, #0xFD   ; PD_DDR: outputs but PD1
        mov 0x5012, #0xFF   ; PD_CR1: push-pull, and PD1 pulled up
        mov 0x5201, #0x03   ; SPI_CR2: SSM, SSI
        mov 0x5200, #0x44   ; SPI_CR1: SPE, MSTR, fMASTER / 2
        bres 0x5000, #4     ; /CS low
        ld a, #0x9F
        call xfer
        clr a
        call xfer
        ld 0x5005, a        ; PB_ODR: the manufacturer ID
        clr a
        call xfer
        ld 0x500F, a        ; PD_ODR: the memory type
        clr a
        call xfer
    busy:
        btjt 0x5203, #7, busy
        bset 0x5000, #4     ; /CS high
    sleep:
        wfi
        jra sleep
    xfer:
        ld 0x5204, a
    take:
        btjf 0x5203, #0, take
        ld a, 0x5204
        ret
    "
);

/// Firmware reads the W25Q16JV's JEDEC ID in mode 0: the manufacturer ID
/// EFh, and the memory type 40h of the -IQ.
///
/// W25Q16JV rev H, "Read JEDEC ID (9Fh)", page 47: "The JEDEC assigned
/// Manufacturer ID byte for Winbond (EFh) and two Device ID bytes, Memory
/// Type (ID15-ID8) and Capacity (ID7-ID0) are then shifted out on the
/// falling edge of CLK".
#[test]
fn firmware_reads_the_flash_jedec_id() {
    let mut mcu = chip_of(stm8s105::device(), JEDEC_ID);
    let [cs, clk, di, r#do] = ["PA4", "PC5", "PC6", "PC7"].map(|pin| mcu.pad(pin).unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let wp = sim.net_add("WP");
    let hold = sim.net_add("HOLD");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    for net in [wp, hold] {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::High);
    }
    let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
    let u2 = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(u2, rails);
    w25q16jv::add(&mut sim.build(u2), pins, Part::Iq, w25q16jv::Timing::MAX_3V0, &[]);
    assert_eq!(mcu.advance_to(Time::from_us(300)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let port = |port: char| {
        (0..8).filter(|&bit| !(port == 'D' && bit == 1)).fold(0u8, |byte, bit| {
            let pin = mcu.pad(&format!("P{port}{bit}")).unwrap();
            match mcu.nets().level(pin) {
                Level::High => byte | 1 << bit,
                Level::Low => byte,
                level => panic!("P{port}{bit} is {level:?}"),
            }
        })
    };
    assert_eq!((port('B'), port('D')), (0xEF, 0x40));
}

/// The master samples MISO by its voltage. 2.5 V on the chip on 5 V is
/// above VIL, at most 0.3 VDD, and below VIH, at least 0.7 VDD, by DS6120
/// rev 15 table 38, so each sample is a finding.
#[test]
fn miso_between_the_thresholds_is_a_finding() {
    let mut b = board_of(stm8s103::device());
    b.mcu.volts_set(5.0);
    let gnd = b.mcu.rails.gnd;
    b.mcu.sim.source_add(b.miso, gnd, 2.5);
    b.mcu.sim.allow(FindingKind::UnknownInput);
    b.set(SPI_CR2, SOFTWARE_NSS).set(SPI_CR1, MASTER | SPE).set(SPI_DR, 0xA5);
    b.until(RXNE, true);
    let findings = b.mcu.sim.findings();
    assert!(!findings.is_empty());
    for finding in findings {
        let seen = (finding.kind, finding.net, finding.by);
        assert_eq!(seen, (FindingKind::UnknownInput, Some(b.miso), "the SPI"));
    }
}
