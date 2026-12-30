//! I2C1 tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would. A PCF8574
//! with A2 to A0 low, at address 0x20, is on PB6 (SCL) and PB7 (SDA), which
//! the board pulls up.
//!
//! HCLK and PCLK run at 12 MHz, so I2CCLK is 83.3 ns. [`TIMING`] gives
//! tPRESC = 3 cycles, tSCLL = 60 cycles, tSCLH = 57 cycles, tSDADEL = 7
//! cycles and tSCLDEL = 15 cycles, and the model's tSYNC is 3 cycles: SCL is
//! low for 63 cycles and high for 60, a period of 10.25 µs.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Nets, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::io::pcf8574::{self, Pins, Timing, Variant};

use super::*;
use crate::dma;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

const I2C1: u32 = 0x4000_5400;
const GPIOB: u32 = 0x5000_0400;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
/// I2C1's interrupt. RM0490 rev 6 table 56.
const IRQ: u32 = 23;

/// PRESC 2, SCLDEL 4, SDADEL 2, SCLH 18, SCLL 19.
const TIMING: u32 = 0x2042_1213;
/// The cycles of the timing, as the module's documentation works them out.
const SYNC: u64 = 3;
const SCLL: u64 = 60;
const SCLH: u64 = 57;
const SDADEL: u64 = 7;
const SCLDEL: u64 = 15;

/// The PCF8574's 7-bit address in SADD[7:1].
const PCF8574: u32 = 0x20 << 1;

/// I2C1 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "I2C1".into(),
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
    scl: NetId,
    sda: NetId,
    p: [NetId; 8],
}

/// The board, running `firmware`, with I2C1's clock and pins set up if
/// `set_up`.
fn board(firmware: &[u8], set_up: bool) -> Bench {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(firmware, EM_ARM).unwrap()).unwrap();
    let (scl, sda) = (mcu.pad("PB6").unwrap(), mcu.pad("PB7").unwrap());
    let p = expander(&mut mcu.sim, mcu.rails, scl, sda);
    let mut b = Bench { mcu, scl, sda, p };
    if set_up {
        b.set_up();
    }
    b
}

/// Add a PCF8574 at address 0x20 on `scl` and `sda`, with their pull-ups, and
/// return P0 to P7.
pub(super) fn expander(sim: &mut Sim, rails: Rails, scl: NetId, sda: NetId) -> [NetId; 8] {
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut driven = |net: NetId, drive: Drive| {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
    };
    driven(scl, Drive::PullUp);
    driven(sda, Drive::PullUp);
    let mut net = |name: String| sim.net_add(name);
    let pins = Pins {
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        scl,
        sda,
        int: net("INT".into()),
        p: std::array::from_fn(|bit| net(format!("P{bit}"))),
    };
    for address in [pins.a0, pins.a1, pins.a2] {
        let driver = sim.build(bench).driver_add(address, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
    }
    let int = sim.build(bench).driver_add(pins.int, Electrical::PLACEHOLDER);
    sim.drive(int, Drive::PullUp);
    let u2 = sim.component_add("U2", Some("PCF8574"));
    sim.rails_set(u2, rails);
    pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
    pins.p
}

/// The board sleeping, with I2C1 enabled.
fn bench() -> Bench {
    let mut b = board(SLEEP, true);
    b.set(reg::TIMINGR, TIMING).set(reg::CR1, PE);
    b
}

/// What P7 to P0 show, as a byte.
pub(super) fn port(nets: &Nets, p: &[NetId; 8]) -> u8 {
    p.iter().enumerate().fold(0, |byte, (bit, &net)| match nets.level(net) {
        Level::High => byte | 1 << bit,
        Level::Low => byte,
        level => panic!("P{bit} is {level:?}"),
    })
}

impl Bench {
    /// Clock GPIOB and I2C1, and put PB6 and PB7 in open-drain mode with
    /// AF6.
    fn set_up(&mut self) {
        let mcu = &mut self.mcu;
        mcu.write(RCC_IOPENR, Size::Word, 0b10).unwrap();
        mcu.write(RCC_APBENR1, Size::Word, 1 << 21).unwrap();
        let moder = mcu.read(GPIOB, Size::Word).unwrap();
        mcu.write(GPIOB, Size::Word, moder & !(0xF << 12) | 0b1010 << 12).unwrap();
        mcu.write(GPIOB + 0x04, Size::Word, 0b11 << 6).unwrap(); // OTYPER
        mcu.write(GPIOB + 0x20, Size::Word, 0x66 << 24).unwrap(); // AFRL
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
        self.mcu.write(I2C1 + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(I2C1 + offset, Size::Word).unwrap()
    }

    /// Run until a bit of `flags` is set in I2C_ISR, and return the first
    /// cycle at which it reads so.
    fn until(&mut self, flags: u32) -> u64 {
        for _ in 0..100_000 {
            if self.read(reg::ISR) & flags != 0 {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("I2C_ISR is {:#x}, without {flags:#x}", self.read(reg::ISR));
    }

    /// The cycles at which `net` changed after `from`, with its new
    /// levels.
    fn edges(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(net).iter();
        let edges = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        edges.filter(|&(cycle, _)| cycle > from).collect()
    }

    /// What P7 to P0 show, as a byte.
    fn port(&self) -> u8 {
        port(self.mcu.nets(), &self.p)
    }

    /// Write `byte` to the PCF8574 with AUTOEND, waiting for TXIS and
    /// STOPF.
    fn byte_write(&mut self, byte: u8) {
        self.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
        self.until(TXIS);
        self.set(reg::TXDR, u32::from(byte));
        self.until(STOPF);
        self.set(reg::ICR, STOPCF);
    }

    /// The I2C1 interrupt requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() & 1 << IRQ != 0
    }
}

/// A write of one byte with AUTOEND: START, the address, TXIS for the byte,
/// the byte, and a STOP that sets STOPF. The PCF8574 shows the byte on its
/// pins.
///
/// RM0490 rev 6 section 25.4.9, "Controller transmitter": "the TXIS flag is
/// set after each byte transmission, after the ninth SCL pulse when an ACK
/// is received", and "In automatic end mode (AUTOEND = 1), a STOP condition
/// is automatically sent." PCF8574 rev 5 section 8.2: a write sets the
/// pins.
#[test]
fn a_write_sends_the_address_and_the_byte_and_a_stop() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    assert_eq!(b.read(reg::ISR) & (BUSY | TXIS), 0);
    b.until(TXIS);
    assert_eq!(b.read(reg::CR2) & START, 0, "START is cleared once the address is sent");
    assert_eq!(b.read(reg::ISR) & (BUSY | TXE), BUSY | TXE);
    b.set(reg::TXDR, 0x5A);
    assert_eq!(b.read(reg::ISR) & TXIS, 0, "the only byte is written");
    b.until(STOPF);
    assert_eq!(b.read(reg::ISR) & (BUSY | NACKF | TXE), TXE);
    let later = b.now() + 1000;
    assert_eq!(b.at(later).port(), 0x5A);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// SCL is low for tSYNC and then tSCLL, high for tSYNC and then tSCLH, and
/// SDA changes tSDADEL after SCL falls is detected. A START holds SDA low
/// for tSCLH before SCL falls.
///
/// RM0490 rev 6 section 25.4.9: "I2C releases SCL to high level once the
/// SCLL counter reaches the value programmed", counting "from the SCL low
/// level internal detection", and "ties SCL to low level once the SCLH
/// counter reaches the value programmed", counting from "the SCL high level
/// internal detection". Section 25.4.5: "tSDADEL = SDADEL x tPRESC +
/// tI2CCLK". Section 25.9.5: "SCLH is also used to generate tSU:STO and
/// tHD:STA timing."
#[test]
fn scl_and_sda_follow_the_timing_register() {
    let mut b = bench();
    let start = b.now();
    b.set(reg::TXDR, 0xFF);
    b.write_byte_preloaded();
    let scl = b.edges(b.scl, start);
    let sda = b.edges(b.sda, start);
    let (sda_fell, scl_fell) = (sda[0], scl[0]);
    assert_eq!(sda_fell.1, Level::Low);
    assert_eq!(scl_fell, (sda_fell.0 + SCLH, Level::Low), "tHD;STA");
    assert_eq!(scl[1], (scl_fell.0 + SYNC + SCLL, Level::High), "low");
    assert_eq!(scl[2], (scl[1].0 + SYNC + SCLH, Level::Low), "high");
    // The address's first bit, 0, comes tSDADEL after SCL falls: SDA was low.
    // Its second, 1, after the next fall.
    let rise = sda.iter().find(|&&(_, level)| level == Level::High).unwrap();
    assert_eq!(rise.0, scl[2].0 + SYNC + SDADEL);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

impl Bench {
    /// [`Bench::byte_write`] with the byte already in I2C_TXDR.
    fn write_byte_preloaded(&mut self) {
        self.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
        self.until(STOPF);
        self.set(reg::ICR, STOPCF);
    }
}

/// A byte written to I2C_TXDR before START goes out without TXIS.
///
/// RM0490 rev 6 section 25.4.7, "Transmission": "If the I2C_TXDR register
/// is not empty (TXE = 0), its content is copied into the shift register
/// after the ninth SCL pulse".
#[test]
fn a_byte_written_before_start_goes_out_without_txis() {
    let mut b = bench();
    b.set(reg::TXDR, 0x3C);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let stopped = b.until(STOPF | TXIS);
    assert_eq!(b.read(reg::ISR) & (TXIS | STOPF), STOPF, "at {stopped}");
    let later = b.now() + 1000;
    assert_eq!(b.at(later).port(), 0x3C);
}

/// While I2C_TXDR is empty and a byte is due, the controller holds SCL low.
///
/// RM0490 rev 6 section 25.4.7: "If TXE = 1, which means that no data is
/// written yet in I2C_TXDR, the SCL line is stretched low until I2C_TXDR is
/// written. The stretch starts after the ninth SCL pulse."
#[test]
fn scl_is_held_low_until_the_byte_is_written() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let asked = b.until(TXIS);
    let late = asked + 5000;
    b.at(late);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low);
    b.set(reg::TXDR, 0x81);
    b.until(STOPF);
    // The first bit, 1, is already on SDA, as the PCF8574 released it after
    // its ACK. SCL rises tSCLDEL after the byte is written.
    let scl = b.edges(b.scl, late - 1);
    assert_eq!(scl[0], (late + SCLDEL, Level::High));
    let sda = b.edges(b.sda, late - 1);
    assert!(sda[0].0 > scl[0].0, "{sda:?}");
    assert_eq!(b.at(b.now() + 1000).port(), 0x81);
}

/// A read of one byte: RXNE with the levels on the PCF8574's pins, a NACK
/// for the last byte, and a STOP.
///
/// RM0490 rev 6 section 25.4.9, "Controller receiver": "the RXNE flag is
/// set after each byte reception, after the eighth SCL pulse", and in
/// automatic end mode "a NACK and a STOP are automatically sent after the
/// last received byte". PCF8574 rev 5 section 8.3: a read gives the pins'
/// levels.
#[test]
fn a_read_takes_a_byte_and_ends_with_a_nack_and_a_stop() {
    let mut b = bench();
    b.byte_write(0xC3);
    b.set(reg::CR2, PCF8574 | RD_WRN | 1 << 16 | AUTOEND | START);
    b.until(RXNE);
    assert_eq!(b.read(reg::RXDR), 0xC3);
    assert_eq!(b.read(reg::ISR) & RXNE, 0, "reading I2C_RXDR clears RXNE");
    b.until(STOPF);
    assert_eq!(b.read(reg::ISR) & NACKF, 0, "the controller's NACK sets no NACKF");
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// An address nobody acknowledges sets NACKF, sends a STOP and sets no
/// TXIS.
///
/// RM0490 rev 6 section 25.4.9: "When a NACK is received, the TXIS flag is
/// not set and a STOP condition is automatically sent. The NACKF flag of
/// the I2C_ISR register is set."
#[test]
fn an_address_nobody_acknowledges_sets_nackf_and_stops() {
    let mut b = bench();
    b.set(reg::CR1, PE | NACKIE);
    b.set(reg::CR2, 0x21 << 1 | 1 << 16 | AUTOEND | START);
    let nacked = b.until(NACKF);
    assert!(!b.requested(nacked), "from the next cycle");
    assert!(b.requested(nacked + 1));
    b.until(STOPF);
    assert_eq!(b.read(reg::ISR) & (TXIS | BUSY | NACKF), NACKF);
    assert_eq!(b.read(reg::CR2) & START, 0);
    b.set(reg::ICR, NACKCF | STOPCF);
    assert_eq!(b.read(reg::ISR) & (NACKF | STOPF), 0);
}

/// Without AUTOEND the controller sets TC and holds SCL low after the
/// NBYTES, until START sends a repeated START for the next transfer.
///
/// RM0490 rev 6 section 25.4.9: "In software end mode (AUTOEND = 0), the TC
/// flag is set and the SCL line is stretched low", and "Setting the START
/// bit clears the TC flag and sends the START condition on the bus."
#[test]
fn without_autoend_tc_waits_for_a_repeated_start() {
    let mut b = bench();
    b.set(reg::CR1, PE | TCIE);
    b.set(reg::CR2, PCF8574 | 1 << 16 | START);
    b.until(TXIS);
    b.set(reg::TXDR, 0x96);
    let complete = b.until(TC);
    assert!(b.requested(complete + 1));
    let later = complete + 2000;
    b.at(later);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low, "held low");
    assert_eq!(b.read(reg::ISR) & (BUSY | STOPF), BUSY);
    // Only RM0456 rev 7 section 65.7.3, of the STM32U5, says what that does.
    let both = b.write(reg::CR2, PCF8574 | 1 << 16 | START | STOP);
    assert_eq!(both, refused("setting START and STOP together"));
    b.set(reg::CR2, PCF8574 | RD_WRN | 1 << 16 | AUTOEND | START);
    assert_eq!(b.read(reg::ISR) & TC, 0);
    b.until(RXNE);
    assert_eq!(b.read(reg::RXDR), 0x96);
    b.until(STOPF);
    // One STOP, at the end: SDA rose while SCL was high only once.
    let scl = b.edges(b.scl, later);
    let sda = b.edges(b.sda, later);
    let high = |cycle: u64| scl.iter().rev().find(|&&(at, _)| at <= cycle).map(|e| e.1);
    let stops =
        sda.iter().filter(|&&(at, level)| level == Level::High && high(at) == Some(Level::High));
    assert_eq!(stops.count(), 1);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// With RELOAD the controller sets TCR after the NBYTES and holds SCL low
/// until NBYTES is written again.
///
/// RM0490 rev 6 section 25.4.7: "the TCR flag is set when the number of
/// bytes programmed in NBYTES[7:0] is transferred ... SCL is stretched as
/// long as the TCR flag is set. TCR is cleared by software when
/// NBYTES[7:0] is written to a non-zero value."
#[test]
fn with_reload_tcr_waits_for_more_bytes() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 1 << 16 | RELOAD | START);
    b.until(TXIS);
    b.set(reg::TXDR, 0x11);
    b.until(TCR);
    b.at(b.now() + 2000);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low, "held low");
    assert_eq!(b.port(), 0x11);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND);
    assert_eq!(b.read(reg::ISR) & TCR, 0);
    b.until(TXIS);
    b.set(reg::TXDR, 0x22);
    b.until(STOPF);
    assert_eq!(b.at(b.now() + 1000).port(), 0x22);
}

/// A controller receiver holds SCL low before the ninth clock while RXNE
/// is set, until I2C_RXDR is read.
///
/// RM0490 rev 6 section 25.4.7, "Reception": "If RXNE = 1, which means that
/// the previous received data byte has not yet been read, the SCL line is
/// stretched low until I2C_RXDR is read. The stretch occurs between the
/// eighth and the ninth SCL pulse".
#[test]
fn scl_is_held_low_until_the_last_byte_is_read() {
    let mut b = bench();
    b.byte_write(0xFF);
    b.set(reg::CR2, PCF8574 | RD_WRN | 2 << 16 | AUTOEND | START);
    let first = b.until(RXNE);
    // The second byte's eight clocks take less than 1100 cycles.
    let waiting = first + 3000;
    b.at(waiting);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low, "held low");
    assert_eq!(b.read(reg::ISR) & STOPF, 0);
    assert_eq!(b.read(reg::RXDR), 0xFF);
    b.until(RXNE);
    assert_eq!(b.read(reg::RXDR), 0xFF);
    b.until(STOPF);
}

/// Setting STOP during a transfer ends it after the current byte.
///
/// RM0490 rev 6 section 25.9.2, STOP: "1: STOP generation after current
/// byte transfer".
#[test]
fn stop_ends_a_transfer_after_the_current_byte() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 3 << 16 | START);
    b.until(TXIS);
    b.set(reg::TXDR, 0x42);
    b.until(TXIS);
    b.set(reg::CR2, PCF8574 | 3 << 16 | STOP);
    b.until(STOPF);
    assert_eq!(b.read(reg::CR2) & STOP, 0, "cleared by the STOP");
    assert_eq!(b.read(reg::ISR) & (TC | BUSY), 0);
    assert_eq!(b.at(b.now() + 1000).port(), 0x42);
}

/// TXIS requests the interrupt with TXIE, and RXNE with RXIE, from the
/// cycle after the flag rises.
///
/// RM0490 rev 6 table 122: TXIS with TXIE and RXNE with RXIE are I2C_EV
/// interrupts.
#[test]
fn txis_and_rxne_request_the_interrupt() {
    let mut b = bench();
    b.set(reg::CR1, PE | TXIE | RXIE);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let asked = b.until(TXIS);
    assert!(!b.requested(asked) && b.requested(asked + 1));
    b.set(reg::TXDR, 0xFF);
    assert!(!b.requested(b.now() + 1), "TXIS is cleared by the write");
    b.until(STOPF);
    b.set(reg::ICR, STOPCF);
    b.set(reg::CR2, PCF8574 | RD_WRN | 1 << 16 | AUTOEND | START);
    let received = b.until(RXNE);
    assert!(!b.requested(received) && b.requested(received + 1));
    b.read(reg::RXDR);
    assert!(!b.requested(b.now() + 1));
}

/// Clearing PE releases the lines and clears the flags and START and STOP.
///
/// RM0490 rev 6 section 25.4.6: clearing PE "has the effect of releasing
/// the SCL and SDA lines. Internal state machines are reset and the
/// communication control bits and the status bits revert to their reset
/// values."
#[test]
fn clearing_pe_releases_the_lines_and_clears_the_flags() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    b.until(TXIS);
    b.at(b.now() + 100);
    assert_eq!(b.mcu.nets().level(b.scl), Level::Low);
    b.set(reg::CR1, 0);
    b.at(b.now() + 10);
    assert_eq!(b.mcu.nets().level(b.scl), Level::High);
    assert_eq!(b.mcu.nets().level(b.sda), Level::High);
    assert_eq!(b.read(reg::ISR), TXE);
    assert_eq!(b.read(reg::CR2) & (START | STOP), 0);
    // A new transfer works.
    b.mcu.sim.allow(FindingKind::PulseDuration);
    b.mcu.sim.allow(FindingKind::SetupTime);
    b.set(reg::CR1, PE);
    b.byte_write(0x24);
    assert_eq!(b.at(b.now() + 1000).port(), 0x24);
}

/// A line that floats, as without a pull-up, is a finding.
#[test]
fn a_line_without_a_pull_up_is_a_finding() {
    let mut b = board(SLEEP, false);
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 21).unwrap();
    b.set(reg::TIMINGR, TIMING).set(reg::CR1, PE);
    // PB6 and PB7 are still analog: the input signals float.
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let at = b.now();
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(at + 100));
    let fault = |net: &str| ComponentFault::Finding {
        kind: FindingKind::FloatingInput,
        net: Some(net.into()),
        // The bus has been free since reset, so the START waits only for
        // the low time that stands in for tBUF.
        time: b.mcu.time_of_cycle(at.max(SCLL)),
        by: "an I2C controller",
    };
    assert_eq!(result, Err(in_u1(fault("I2C1_SCL_IN"))));
}

/// A byte or half-word write is the word that the APB bridge makes of it,
/// with its data in every lane, and a narrow read gives the lanes of its
/// address. The copies that land in reserved bits are dropped, so a byte
/// written to I2C_TXDR, as the DMA does, is no fault.
///
/// Sources disagree, and no hardware test settles it: RM0490 rev 6 section
/// 25.9 says "The registers are accessed by words (32-bit)", and section 2.1
/// that "when a 16- or 8-bit access is performed on an APB register, the
/// access is transformed into a 32-bit access: the bridge duplicates the 16-
/// or 8-bit data to feed the 32-bit vector". The model follows section 2.1.
#[test]
fn a_narrow_access_is_the_bridges_word() {
    let mut b = board(SLEEP, true);
    assert_eq!(b.mcu.write(I2C1 + reg::TIMINGR, Size::Half, 0x1213), Ok(()));
    assert_eq!(b.read(reg::TIMINGR), 0x1013_1213, "bits 27:24 are reserved");
    assert_eq!(b.mcu.read(I2C1 + reg::TIMINGR + 3, Size::Byte), Ok(0x10));
    assert_eq!(b.mcu.read(I2C1 + reg::TIMINGR + 2, Size::Half), Ok(0x1013));
    b.set(reg::CR1, PE);
    assert_eq!(b.mcu.write(I2C1 + reg::TXDR, Size::Byte, 0xAB), Ok(()));
    assert_eq!(b.read(reg::TXDR), 0xAB);
    assert_eq!(b.mcu.write(I2C1 + reg::ICR, Size::Byte, STOPCF), Ok(()), "bits 29 and 21");
    assert_eq!(
        b.mcu.write(I2C1 + reg::CR1 + 3, Size::Byte, 0x01),
        refused("a reserved bit of I2C_CR1"),
        "bits 31:24 are reserved, and the access's own"
    );
    assert_eq!(
        b.mcu.write(I2C1 + reg::CR1, Size::Byte, STOPIE),
        refused("SMBus (SMBHEN, SMBDEN, ALERTEN, PECEN)"),
        "the copy in reserved bit 13 is dropped, and the one in SMBDEN is refused"
    );
    // START, with copies in SADD, NBYTES and reserved bit 29.
    assert_eq!(b.mcu.write(I2C1 + reg::CR2 + 1, Size::Byte, START >> 8), Ok(()));
    assert_eq!(b.read(reg::CR2), 0x20 << 16 | START | 0x20);
}

/// RM0490 rev 6 section 6.4.14: I2C1EN in RCC_APBENR1 clocks I2C1, whose
/// registers the model refuses while it is off.
#[test]
fn the_registers_need_the_clock() {
    let mut b = board(SLEEP, true);
    b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
    assert_eq!(
        b.mcu.read(I2C1 + reg::CR1, Size::Word),
        refused("an I2C interface with its clock disabled in RCC")
    );
}

/// Settings the model does not cover are faults, and so are the changes
/// sections 25.4.5 and 25.9 allow only while PE is clear.
///
/// RM0490 rev 6 section 25.9.5: I2C_TIMINGR "must be configured when the I2C
/// peripheral is disabled (PE = 0)." Section 25.9.11: TXDATA "can be written
/// only when TXE = 1."
#[test]
fn unmodelled_settings_are_faults() {
    let mut b = bench();
    assert_eq!(
        b.write(reg::CR1, PE | NOSTRETCH),
        refused("I2C target byte control and NOSTRETCH (SBC, NOSTRETCH)")
    );
    assert_eq!(b.write(reg::CR1, PE | WUPEN), refused("I2C wake-up from Stop mode (WUPEN)"));
    assert_eq!(
        b.write(reg::CR1, PE | 1 << 8),
        refused("changing the I2C noise filters while PE is set")
    );
    assert_eq!(b.write(reg::CR2, ADD10), refused("I2C 10-bit addressing (ADD10, HEAD10R)"));
    assert_eq!(b.write(reg::TIMINGR, 0), refused("changing I2C_TIMINGR while PE is set"));
    assert_eq!(b.write(reg::TIMEOUTR, 1 << 15), refused("SMBus timeouts (TIMOUTEN, TEXTEN)"));
    assert_eq!(b.write(reg::CR2, STOP), refused("setting STOP outside an I2C transfer"));
    b.set(reg::TXDR, 1);
    assert_eq!(b.write(reg::TXDR, 2), refused("writing I2C_TXDR while TXE is clear"));
    b.set(reg::ISR, TXE);
    assert_eq!(b.read(reg::ISR) & TXE, TXE, "writing TXE flushes I2C_TXDR");
    b.set(reg::CR2, PCF8574 | 1 << 16 | START);
    assert_eq!(
        b.write(reg::CR2, PCF8574 | 2 << 16 | START),
        refused("changing SADD, RD_WRN or NBYTES while START is set")
    );
}

/// A START with an SCL low time of four I2CCLK periods or less is a fault.
///
/// RM0490 rev 6 section 25.4.3: "tI2CCLK < (tLOW - tfilters) / 4".
#[test]
fn a_timing_that_breaks_the_clock_requirements_is_a_fault() {
    let mut b = board(SLEEP, true);
    b.set(reg::CR1, PE);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let at = b.now() + 10;
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(at));
    let what = "an SCL low time of four I2CCLK periods or less (RM0490 section 25.4.3)";
    assert_eq!(result, refused(what));
}

/// Reads I2C_RXDR from the PCF8574 after writing it 0xA5, and shows the
/// byte on PA0 to PA7.
const EXPANDER: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA, GPIOB
        movs r1, #3
        str r1, [r0]
        ldr r0, =0x4002103C @ RCC_APBENR1: I2C1EN
        ldr r1, =0x00200000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA0 to PA7 outputs
        ldr r1, =0xEBFF5555
        str r1, [r0]
        ldr r0, =0x50000400 @ GPIOB
        ldr r1, [r0]        @ MODER: PB6 and PB7 alternate
        ldr r2, =0xF000
        bics r1, r2
        ldr r2, =0xA000
        orrs r1, r2
        str r1, [r0]
        movs r1, #0xC0      @ OTYPER: open-drain
        str r1, [r0, #4]
        ldr r1, =0x66000000 @ AFRL: AF6
        str r1, [r0, #0x20]
        ldr r0, =0x40005400 @ I2C1
        ldr r1, =0x20421213
        str r1, [r0, #0x10] @ TIMINGR
        movs r1, #1
        str r1, [r0]        @ CR1: PE
        ldr r1, =0x02012040 @ CR2: AUTOEND, NBYTES 1, START, 0x20
        str r1, [r0, #4]
    txis:
        ldr r1, [r0, #0x18]
        movs r2, #2
        tst r1, r2
        beq txis
        movs r1, #0xA5
        str r1, [r0, #0x28] @ TXDR
    stop1:
        ldr r1, [r0, #0x18]
        movs r2, #0x20
        tst r1, r2
        beq stop1
        str r2, [r0, #0x1C] @ ICR: STOPCF
        ldr r1, =0x02012440 @ CR2: AUTOEND, NBYTES 1, START, RD_WRN, 0x20
        str r1, [r0, #4]
    rxne:
        ldr r1, [r0, #0x18]
        movs r2, #4
        tst r1, r2
        beq rxne
        ldr r1, [r0, #0x24] @ RXDR
        ldr r2, =0x50000014 @ GPIOA_ODR
        str r1, [r2]
    sleep:
        wfi
        b sleep
    "
);

/// Firmware writes a byte to the PCF8574 through I2C1 and reads it back
/// from its pins.
///
/// PCF8574 rev 5 section 8.1: a pin written 1 is pulled high weakly, and
/// one written 0 driven low. Section 8.3: a read gives their levels.
#[test]
fn firmware_writes_and_reads_the_expander() {
    let mut b = board(EXPANDER, false);
    assert_eq!(b.mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    assert_eq!(b.port(), 0xA5);
    let shown = (0..8).fold(0u8, |byte, bit| {
        let pin = b.mcu.pad(&format!("PA{bit}")).unwrap();
        match b.mcu.nets().level(pin) {
            Level::High => byte | 1 << bit,
            Level::Low => byte,
            level => panic!("PA{bit} is {level:?}"),
        }
    });
    assert_eq!(shown, 0xA5);
}

// ---- DMA ----

const DMA: u32 = 0x4002_0000;
const DMAMUX: u32 = 0x4002_0800;
/// RM0490 rev 6 table 49.
const I2C1_RX: u32 = 10;
const I2C1_TX: u32 = 11;
const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

impl Bench {
    /// Clock DMA1, route request line `line` to channel `x`, and set the
    /// channel up to move `count` bytes between I2C1's register `register`
    /// and memory at `memory`, then enable it with `ccr`.
    fn channel(&mut self, x: u32, line: u32, register: u32, memory: u32, count: u32, ccr: u32) {
        use crate::dma::EN;
        use crate::dma::reg::*;
        let at = |offset: u32| DMA + offset + STRIDE * (x - 1);
        let mcu = &mut self.mcu;
        mcu.write(0x4002_1038, Size::Word, 1 | 1 << 8).unwrap(); // AHBENR: DMA1, FLASH
        mcu.write(DMAMUX + 4 * (x - 1), Size::Word, line).unwrap();
        mcu.write(at(CPAR), Size::Word, I2C1 + register).unwrap();
        mcu.write(at(CMAR), Size::Word, memory).unwrap();
        mcu.write(at(CNDTR), Size::Word, count).unwrap();
        mcu.write(at(CCR), Size::Word, ccr | EN).unwrap();
    }

    fn ndt(&mut self, x: u32) -> u32 {
        let offset = dma::reg::CNDTR + dma::reg::STRIDE * (x - 1);
        self.mcu.read(DMA + offset, Size::Word).unwrap()
    }
}

/// With TXDMAEN, TXIS requests a write of I2C_TXDR. The DMA writes the byte
/// four cycles after TXIS rises: two of arbitration and two to read the byte
/// from SRAM. The bytes go out, and AUTOEND ends the transfer.
///
/// RM0490 rev 6 section 25.7.1: "Data is loaded from an SRAM area configured
/// through the DMA peripheral … to the I2C_TXDR register whenever the TXIS
/// bit is set." AN2548 rev 9 sections 5.1.1, 5.1.2 and 5.2 for the cycles.
#[test]
fn txis_with_txdmaen_requests_a_write() {
    let mut b = bench();
    for (i, byte) in (0..).zip([0x12, 0x34, 0x56]) {
        b.mcu.write(SOURCE + i, Size::Byte, byte).unwrap();
    }
    b.channel(1, I2C1_TX, reg::TXDR, SOURCE, 3, dma::DIR | dma::MINC);
    b.set(reg::CR1, PE | TXDMAEN);
    b.set(reg::CR2, PCF8574 | 3 << 16 | AUTOEND | START);
    let txis = b.until(TXIS);
    assert_eq!(b.at(txis + 3).ndt(1), 3);
    assert_eq!(b.at(txis + 4).ndt(1), 2, "the DMA wrote I2C_TXDR");
    // The byte went to the shifter at once, so TXIS rose again, and the
    // channel served it after the acknowledge: arbitration from txis + 7.
    assert_eq!(b.read(reg::ISR) & TXIS, TXIS);
    assert_eq!(b.at(txis + 10).ndt(1), 2);
    assert_eq!(b.at(txis + 11).ndt(1), 1);
    b.until(STOPF);
    assert_eq!((b.ndt(1), b.read(reg::ISR) & NACKF), (0, 0));
    let later = b.now() + 1000;
    assert_eq!(b.at(later).port(), 0x56);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// With RXDMAEN, RXNE requests a read of I2C_RXDR, two cycles after RXNE
/// rises, which clears RXNE.
///
/// RM0490 rev 6 section 25.7.2: "Data is loaded from the I2C_RXDR register to
/// an SRAM area … whenever the RXNE bit is set." AN2548 rev 9 section 5.1.1
/// for the cycles.
#[test]
fn rxne_with_rxdmaen_requests_a_read() {
    let mut b = bench();
    b.byte_write(0xC3);
    b.channel(2, I2C1_RX, reg::RXDR, DESTINATION, 2, dma::MINC);
    b.set(reg::CR1, PE | RXDMAEN);
    b.set(reg::CR2, PCF8574 | RD_WRN | 2 << 16 | AUTOEND | START);
    let rxne = b.until(RXNE);
    assert_eq!(b.at(rxne + 1).read(reg::ISR) & RXNE, RXNE);
    assert_eq!(b.at(rxne + 2).read(reg::ISR) & RXNE, 0, "the DMA read I2C_RXDR");
    b.until(STOPF);
    let received = [0, 1].map(|i| b.mcu.read(DESTINATION + i, Size::Byte).unwrap());
    assert_eq!((received, b.ndt(2)), ([0xC3, 0xC3], 0));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// Writing I2C_CR1 during a transfer with PE kept set, here to enable an
/// interrupt, leaves the transfer running.
///
/// RM0490 rev 6 section 25.9.1: of the bits of I2C_CR1, only NOSTRETCH,
/// ANFOFF and DNF "can be programmed only when the I2C peripheral is disabled
/// (PE = 0)".
#[test]
fn writing_cr1_with_pe_set_leaves_a_transfer_running() {
    let mut b = bench();
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    b.until(BUSY);
    b.set(reg::CR1, PE | TXIE);
    b.until(TXIS);
    b.set(reg::TXDR, 0x5A);
    b.until(STOPF);
    let later = b.now() + 1000;
    assert_eq!(b.at(later).port(), 0x5A);
}

/// Without TXDMAEN, TXIS makes no request: the channel moves nothing, and
/// the controller holds SCL low for the byte.
///
/// RM0490 rev 6 section 25.7.1: "DMA … can be enabled for transmission by
/// setting the TXDMAEN bit of the I2C_CR1 register."
#[test]
fn without_txdmaen_txis_makes_no_request() {
    let mut b = bench();
    b.channel(1, I2C1_TX, reg::TXDR, SOURCE, 1, dma::DIR);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let txis = b.until(TXIS);
    assert_eq!(b.at(txis + 100).read(reg::ISR) & TXIS, TXIS);
    assert_eq!(b.ndt(1), 1);
}

/// Bench a driver on SDA, released.
fn sda_driver(b: &mut Bench) -> DriverId {
    let rails = b.mcu.rails;
    let sim = &mut b.mcu.sim;
    let probe = sim.component_add("probe", None);
    sim.rails_set(probe, rails);
    sim.build(probe).driver_add(b.sda, Electrical::PLACEHOLDER)
}

/// When SCL rises for the ninth clock of a transfer to an address nobody
/// answers, started at `start`.
fn ninth_rise(start: u64) -> u64 {
    let mut b = bench();
    b.set(reg::CR2, 0x21 << 1 | AUTOEND | START);
    b.until(NACKF);
    let rises = b.edges(b.scl, start).into_iter().filter(|&(_, level)| level == Level::High);
    rises.map(|(cycle, _)| cycle).nth(8).unwrap()
}

/// A target that pulls SDA low one I2CCLK period before SCL rises for the
/// ninth clock acknowledges.
///
/// ES0418 rev 6 section 2.11.1 and ES0568 rev 4 section 2.8.1: the chip
/// reads SDA wrong only when the data setup time is shorter than one I2CCLK
/// period.
#[test]
fn sda_set_up_one_i2cclk_period_before_scl_rises_is_read() {
    let mut b = bench();
    let start = b.now();
    let rise = ninth_rise(start);
    let driver = sda_driver(&mut b);
    // I2CCLK is PCLK, one cycle here.
    b.mcu.driver_schedule(driver, Drive::Low, b.mcu.time_of_cycle(rise - 1));
    b.set(reg::CR2, 0x21 << 1 | AUTOEND | START);
    b.at(rise + SYNC + 1);
    assert_eq!(b.read(reg::ISR) & NACKF, 0);
}

/// A target that changes SDA less than one I2CCLK period before SCL rises
/// is a finding: the chip would read the bit before.
///
/// ES0418 rev 6 section 2.11.1 and ES0568 rev 4 section 2.8.1: "The device
/// does not correctly sample the I2C-bus SDA line when tSU;DAT is smaller
/// than one I2C kernel clock (I2C-bus peripheral clock) period: the previous
/// SDA value is sampled instead of the current one."
#[test]
fn sda_set_up_for_less_than_one_i2cclk_period_is_a_finding() {
    let mut b = bench();
    let start = b.now();
    let rise = ninth_rise(start);
    let driver = sda_driver(&mut b);
    let late = b.mcu.time_of_cycle(rise) - Time::from_ns(40);
    b.mcu.driver_schedule(driver, Drive::Low, late);
    b.set(reg::CR2, 0x21 << 1 | AUTOEND | START);
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(rise + SYNC + 1));
    let finding = ComponentFault::Finding {
        kind: FindingKind::SetupTime,
        net: Some("I2C1_SDA_IN".into()),
        time: b.mcu.time_of_cycle(rise),
        by: "an I2C controller",
    };
    assert_eq!(result, Err(in_u1(finding)));
}

/// An own address can be on, as ST's HAL has it for every I2C, and a transfer
/// as a controller works as before. Another controller's START after it makes
/// the I2C follow the bus as a target, with BUSY set.
#[test]
fn a_transfer_as_a_controller_works_while_an_own_address_is_on() {
    for on in [0, OA_EN] {
        let mut b = bench();
        b.set(reg::OAR1, on | 0x42).set(reg::CR2, NACK);
        b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START).set(reg::TXDR, 0xA5);
        b.mcu.run_until(Time::from_us(300)).unwrap();
        assert_eq!(b.read(reg::ISR) & (STOPF | NACKF | BUSY), STOPF);
        assert_eq!(b.read(reg::CR2) & NACK, 0, "cleared by the STOP");
        let sda = b.mcu.pad("PB7").unwrap();
        let other = b.mcu.sim.component_add("other", None);
        b.mcu.sim.rails_set(other, b.mcu.rails);
        let driver = b.mcu.sim.build(other).driver_add(sda, Electrical::PLACEHOLDER);
        b.mcu.driver_schedule(driver, Drive::Low, Time::from_us(310));
        assert_eq!(b.mcu.run_until(Time::from_us(320)), Ok(Stop::Halted));
        assert_eq!(b.read(reg::ISR) & BUSY, if on == 0 { 0 } else { BUSY });
    }
}

/// RM0490 rev 6 sections 25.9.3 and 25.9.4: "can be written only when OA1EN =
/// 0".
#[test]
fn own_addresses_change_only_while_they_are_off() {
    let mut b = bench();
    b.set(reg::OAR1, OA_EN | 0x42);
    let refusal = refused("changing an own address while it is on (OA1EN, OA2EN)");
    assert_eq!(b.write(reg::OAR1, OA_EN | 0x44), refusal);
    b.set(reg::OAR1, 0x42).set(reg::OAR1, 0x44);
    let refusal = refused("a 10-bit own address (I2C_OAR1 OA1MODE)");
    assert_eq!(b.write(reg::OAR1, OA_EN | OA1MODE | 0x44), refusal);
    assert_eq!(b.write(reg::OAR1, 1 << 11), refused("a reserved bit of I2C_OAR1"));
    assert_eq!(b.write(reg::OAR2, 1), refused("a reserved bit of I2C_OAR2"));
}

/// SMBus timeouts are a fault.
///
/// ES0418 rev 6 section 2.11.7 and ES0568 rev 4 section 2.8.5: when an SMBus
/// timeout expires while the chip, as a target, holds SDA low, it reports
/// the timeout but "fails to release SDA".
#[test]
fn smbus_timeouts_are_a_fault() {
    let mut b = bench();
    assert_eq!(b.write(reg::TIMEOUTR, 1 << 15), refused("SMBus timeouts (TIMOUTEN, TEXTEN)"));
}

/// ADDRCF clears START, which calls a START off that waits for the bus free
/// time, and no transfer that has begun.
///
/// RM0490 rev 6 section 25.9.8: "Writing 1 to this bit also clears the START
/// bit in the I2C_CR2 register."
#[test]
fn addrcf_calls_off_a_start_that_waits() {
    let command = PCF8574 | 1 << 16 | AUTOEND;
    let mut b = bench();
    b.set(reg::TXDR, 0x5A).set(reg::CR2, command | START).until(STOPF);
    b.set(reg::ICR, STOPCF).set(reg::TXDR, 0xA5).set(reg::CR2, command | START);
    let waits = b.now() + SCLL / 2;
    b.at(waits).set(reg::ICR, ADDRCF);
    assert_eq!(b.read(reg::CR2), command);
    let later = b.now() + 5000;
    b.at(later);
    assert_eq!((b.port(), b.read(reg::ISR)), (0x5A, 0));
    b.set(reg::CR2, command | START);
    let sent = b.now() + 200;
    b.at(sent).set(reg::ICR, ADDRCF);
    assert_eq!(b.read(reg::CR2), command);
    b.until(STOPF);
    assert_eq!(b.port(), 0xA5);
}

// ---- without the clock ----

const RCC_CFGR: u32 = 0x4002_1008;

/// Stop or start I2C1's clock after the edge of `cycle`.
fn gate(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    b.at(cycle).mcu.write(RCC_APBENR1, Size::Word, if on { 1 << 21 } else { 0 })
}

/// A transfer stands still without the clock, wherever that stops, and goes on
/// where it was. The target gets its byte. That is a finding.
///
/// RM0490 rev 6 section 5.3.1: "The HCLK and PCLK to individual peripherals and
/// memories can be stopped (clock gating) at any time to reduce the power
/// consumption".
#[test]
fn a_transfer_stands_still_without_the_clock() {
    let whole = {
        let mut b = bench();
        let start = b.now();
        b.set(reg::TXDR, 0x5A).set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
        b.until(STOPF) - start
    };
    // A prime step, so that the stops are at every phase of SCL.
    for after in (1..whole).step_by(19) {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::ClockStopped);
        let start = b.now();
        b.set(reg::TXDR, 0x5A).set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
        gate(&mut b, false, start + after).unwrap();
        let levels = |b: &Bench| (b.mcu.nets().level(b.scl), b.mcu.nets().level(b.sda));
        // The target may still answer an edge that came before.
        b.at(start + after + 100);
        let held = levels(&b);
        b.at(start + after + 499);
        assert_eq!(levels(&b), held, "{after}");
        gate(&mut b, true, start + after + 500).unwrap();
        // The detection of SCL starts late if it rose without the clock.
        let took = b.until(STOPF) - start;
        assert!((whole + 490..=whole + 500).contains(&took), "{after}: {took}, not {whole}");
        assert_eq!((b.port(), b.read(reg::ISR) & NACKF), (0x5A, 0), "{after}");
        let findings: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
        assert_eq!(findings, [(FindingKind::ClockStopped, "an I2C controller")], "{after}");
    }
}

/// The I2C may lose its clock between transfers with PE set, and works once it
/// is back.
#[test]
fn an_idle_i2c_may_lose_its_clock() {
    let mut b = bench();
    b.byte_write(0x12);
    let now = b.now();
    gate(&mut b, false, now).unwrap();
    gate(&mut b, true, now + 100).unwrap();
    b.byte_write(0x34);
    assert_eq!(b.port(), 0x34);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// The gate is after the APB prescaler (RM0490 rev 6 figure 9), whose phase a
/// busy I2C would have to keep. A reset of the I2C alone lets go of the clocks.
#[test]
fn a_busy_i2c_on_a_divided_clock_keeps_it() {
    let mut b = board(SLEEP, true);
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::TIMINGR, TIMING).set(reg::CR1, PE);
    b.set(reg::CR2, PCF8574 | 1 << 16 | AUTOEND | START);
    let now = b.now();
    let refusal = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled {
            what: "stopping the clock of a busy I2C with an APB prescaler above 1",
        },
    }));
    assert_eq!(gate(&mut b, false, now + 200), refusal);
    for value in [1 << 21, 0] {
        b.mcu.write(0x4002_102C, Size::Word, value).unwrap(); // RCC_APBRSTR1
    }
    assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0), Ok(()));
    assert_eq!(gate(&mut b, false, now + 210), Ok(()));
}

/// On SYSCLK, I2CCLK keeps its timing with the APB prescaler at 2, where on
/// PCLK it would halve.
///
/// RM0490 rev 6 section 6.4.20: I2C1SEL 01 selects SYSCLK.
#[test]
fn on_sysclk_i2c1_keeps_its_timing_with_an_apb_prescaler() {
    let mut b = board(SLEEP, true);
    b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
    b.mcu.write(0x4002_1054, Size::Word, 0b01 << 12).unwrap(); // RCC_CCIPR
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 21).unwrap();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::TIMINGR, TIMING).set(reg::CR1, PE);
    let start = b.now();
    b.set(reg::TXDR, 0xFF);
    b.write_byte_preloaded();
    let scl = b.edges(b.scl, start);
    assert_eq!(scl[1].0 - scl[0].0, SYNC + SCLL, "low");
    assert_eq!(scl[2].0 - scl[1].0, SYNC + SCLH, "high");
    assert_eq!(b.port(), 0xFF);
}

/// On HSIKER at HSI48 / 4, the 12 MHz of HCLK, I2CCLK keeps its timing with
/// the APB prescaler at 2, where on PCLK it would halve.
///
/// RM0490 rev 6 section 6.4.20: I2C1SEL 10 selects HSIKER. Section 6.4.1:
/// HSIKERDIV 011 divides HSI48 by 4.
#[test]
fn on_hsiker_i2c1_keeps_its_timing_with_an_apb_prescaler() {
    let mut b = board(SLEEP, true);
    b.mcu.write(RCC_APBENR1, Size::Word, 0).unwrap();
    b.mcu.write(0x4002_1000, Size::Word, 0x0000_1560).unwrap(); // RCC_CR HSIKERDIV
    b.mcu.write(0x4002_1054, Size::Word, 0b10 << 12).unwrap(); // RCC_CCIPR
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 21).unwrap();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::TIMINGR, TIMING).set(reg::CR1, PE);
    let start = b.now();
    b.set(reg::TXDR, 0xFF);
    b.write_byte_preloaded();
    let scl = b.edges(b.scl, start);
    assert_eq!(scl[1].0 - scl[0].0, SYNC + SCLL, "low");
    assert_eq!(scl[2].0 - scl[1].0, SYNC + SCLH, "high");
    assert_eq!(b.port(), 0xFF);
}

/// RCC refuses a change of I2C1's kernel clock while I2C1 is clocked, as the
/// model takes it as PE is set.
#[test]
fn i2c1sel_changes_only_while_i2c1_is_not_clocked() {
    let mut b = board(SLEEP, true);
    let refusal = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled {
            what: "a change of the kernel clock of a USART or I2C in RCC_CCIPR while its clock \
                   is enabled in RCC",
        },
    }));
    assert_eq!(b.mcu.write(0x4002_1054, Size::Word, 0b01 << 12), refusal);
}

mod target;
