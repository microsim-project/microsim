//! The I2C on an STM8S103F3, with SCL on PB4 and SDA on PB5, both true
//! open drain (DS6120 rev 15 table 6), pulled up on the board. Most tests
//! set the I2C up through the debugger while the core sleeps, at the 2 MHz
//! of reset, where a cycle of fMASTER lasts 0.5 µs, for 100 kHz in standard
//! mode: FREQR 2, CCR 10 and TRISE 3 (RM0016 rev 14 sections 21.7.3,
//! 21.7.11 and 21.7.13). Some have a PCF8574 on the bus at address 0x20.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, ComponentId, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;
use microsim_parts::io::pcf8574::{self, Timing, Variant};
use microsim_proto::i2c::testing::Controller;
use microsim_proto::i2c::{self};

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_u1, named, of_u1};
use crate::stm8s103;

/// The I2C's registers. DS6120 rev 15 table 8.
const I2C: u32 = 0x5210;
const CR1: u32 = I2C;
const CR2: u32 = I2C + 0x01;
const FREQR: u32 = I2C + 0x02;
const OARL: u32 = I2C + 0x03;
const OARH: u32 = I2C + 0x04;
const DR: u32 = I2C + 0x06;
const SR1: u32 = I2C + 0x07;
const SR2: u32 = I2C + 0x08;
const SR3: u32 = I2C + 0x09;
const ITR: u32 = I2C + 0x0A;
const CCRL: u32 = I2C + 0x0B;
const CCRH: u32 = I2C + 0x0C;
const TRISER: u32 = I2C + 0x0D;
const PECR: u32 = I2C + 0x0E;
const CLK_CKDIVR: u32 = 0x50C6;
const CLK_PCKENR1: u32 = 0x50C7;

/// The I2C's interrupt. DS6120 rev 15 table 10.
const IRQ: u32 = 19;

/// CCR for 100 kHz at 2 MHz, in cycles: SCL is low for CCR and high for
/// CCR.
const CCR: u64 = 10;
/// TRISE at 2 MHz: 1000 ns over 500 ns, plus 1. Section 21.7.13.
const TRISE: u64 = 3;

/// The PCF8574's address, with A0 to A2 low, and the address bytes that
/// write and read it. PCF8574 datasheet figure 6.
const WRITE_PCF: u32 = 0x20 << 1;
const READ_PCF: u32 = 0x20 << 1 | 1;
/// An address nothing answers to.
const NOBODY: u32 = 0x27 << 1;

/// The most cycles a test runs for.
const MAX_CYCLES: u64 = 20_000;

/// I2C_CR1's bits. RM0016 rev 14 section 21.7.1.
const PE: u32 = 1 << 0;
/// I2C_CR2's bits. Section 21.7.2.
const SWRST: u32 = 1 << 7;
const POS: u32 = 1 << 3;
const ACK: u32 = 1 << 2;
const STOP: u32 = 1 << 1;
const START: u32 = 1 << 0;
/// I2C_SR1's bits. Section 21.7.7.
const TXE: u32 = 1 << 7;
const RXNE: u32 = 1 << 6;
const BTF: u32 = 1 << 2;
const ADDR: u32 = 1 << 1;
const SB: u32 = 1 << 0;
/// I2C_SR2's bits. Section 21.7.8.
const AF: u32 = 1 << 2;
/// I2C_SR3's bits. Section 21.7.9.
const TRA: u32 = 1 << 2;
const BUSY: u32 = 1 << 1;
const MSL: u32 = 1 << 0;
/// I2C_ITR's bits. Section 21.7.10.
const ITBUFEN: u32 = 1 << 2;
const ITEVTEN: u32 = 1 << 1;
const ITERREN: u32 = 1 << 0;
/// I2C_CCRH's bits. Section 21.7.12.
const FS: u32 = 1 << 7;
const DUTY: u32 = 1 << 6;
/// I2C_OARH's ADDCONF. Section 21.7.5.
const ADDCONF: u32 = 1 << 6;

/// The I2C refusing something it does not model.
fn refused(what: &'static str) -> Result<(), ComponentFault> {
    Err(ComponentFault::Peripheral {
        peripheral: "I2C".into(),
        fault: PeripheralFault::Unmodelled { what },
    })
}

struct Bench {
    mcu: Standalone,
    scl: NetId,
    sda: NetId,
    /// The PCF8574's P0 to P7, if it is on the bus.
    p: Option<[NetId; 8]>,
    /// The component that the test's drivers belong to.
    bench: ComponentId,
}

/// An STM8S103F3 running `hex` until its core sleeps in WFI, with SCL and
/// SDA pulled up, and a PCF8574 on the bus at 0x20 if `pcf`.
fn board(hex: &str, pcf: bool) -> Bench {
    board_with(Param::Typical, hex, pcf)
}

/// [`board`], with `param` of each of the chip's parameters.
fn board_with(param: Param, hex: &str, pcf: bool) -> Bench {
    let config = Config::new(stm8s103::device()).params(param).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    let (scl, sda) = (mcu.pad("PB4").unwrap(), mcu.pad("PB5").unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut driven = |net: NetId, drive: Drive| {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
    };
    driven(scl, Drive::PullUp);
    driven(sda, Drive::PullUp);
    let p = pcf.then(|| {
        let mut net = |name: String| sim.net_add(name);
        let pins = pcf8574::Pins {
            a0: net("A0".into()),
            a1: net("A1".into()),
            a2: net("A2".into()),
            scl,
            sda,
            int: net("INT".into()),
            p: std::array::from_fn(|bit| net(format!("P{bit}"))),
        };
        for net in [pins.a0, pins.a1, pins.a2] {
            let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
            sim.drive(driver, Drive::Low);
        }
        let int = sim.build(bench).driver_add(pins.int, Electrical::PLACEHOLDER);
        sim.drive(int, Drive::PullUp);
        let u2 = sim.component_add("U2", Some("PCF8574"));
        sim.rails_set(u2, rails);
        pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
        pins.p
    });
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    Bench { mcu, scl, sda, p, bench }
}

/// An idle STM8S103F3 with the I2C enabled at 100 kHz, and a PCF8574 on
/// the bus if `pcf`.
fn bench(pcf: bool) -> Bench {
    bench_running(stm8_asm!("wfi"), pcf)
}

/// [`bench`], running `hex`.
fn bench_running(hex: &str, pcf: bool) -> Bench {
    let mut b = board(hex, pcf);
    b.standard_mode();
    b
}

/// Sleeps in WFI, with a handler for the I2C's interrupt, IRQ 19, at
/// vector 21 (RM0016 rev 14 section 6.1), that returns at once.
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

impl Bench {
    /// FREQR 2, CCR 10 and TRISE 3, and PE.
    fn standard_mode(&mut self) -> &mut Self {
        self.set(FREQR, 2).set(CCRL, CCR as u32).set(TRISER, TRISE as u32).set(CR1, PE)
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

    /// Run until a bit of `flags` reads as set in `register`, and return
    /// the first cycle at which it does.
    fn until(&mut self, register: u32, flags: u32) -> u64 {
        for _ in 0..MAX_CYCLES {
            if self.read(register) & flags != 0 {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("{register:#x} is {:#x}", self.read(register));
    }

    /// Run until SR3 reads with none of `flags` set.
    fn until_clear(&mut self, flags: u32) -> u64 {
        for _ in 0..MAX_CYCLES {
            if self.read(SR3) & flags == 0 {
                return self.now();
            }
            let next = self.now() + 1;
            self.at(next);
        }
        panic!("SR3 is {:#x}", self.read(SR3));
    }

    /// Send a START, and run until the cycle after SB.
    fn start(&mut self) -> &mut Self {
        self.set(CR2, START);
        let sb = self.until(SR1, SB);
        self.at(sb + 1)
    }

    /// Send a START and `address`, run until ADDR, and clear it.
    fn address(&mut self, address: u32) -> &mut Self {
        self.start().set(DR, address);
        self.until(SR1, ADDR);
        self.read(SR3);
        self
    }

    /// The cycles at which `net` changed from `from` on, with its new
    /// levels.
    fn edges(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(net).iter();
        let edges = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        edges.filter(|&(cycle, _)| cycle >= from).collect()
    }

    fn level(&self, net: NetId) -> Level {
        self.mcu.nets().level(net)
    }

    /// The I2C's interrupt requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() & 1 << IRQ != 0
    }

    /// A driver from the board on `net`, driving `drive` from now.
    fn driver(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.nets_mut().driver_add(net, self.bench, Electrical::PLACEHOLDER);
        self.drive(driver, drive);
        driver
    }

    /// Drive `drive` with `driver` from now, and run a cycle.
    fn drive(&mut self, driver: DriverId, drive: Drive) {
        let now = self.mcu.time_of_cycle(self.now());
        self.mcu.driver_schedule(driver, drive, now);
        let next = self.now() + 1;
        self.at(next);
    }

    /// The PCF8574's pins, as a byte.
    fn port(&self) -> u8 {
        let p = self.p.unwrap();
        (0..8).fold(0, |byte, bit| byte | u8::from(self.level(p[bit]) == Level::High) << bit)
    }

    fn findings(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// The lengths of the low and high periods of SCL from `edges`, which
/// start with SCL falling.
fn periods(edges: &[(u64, Level)]) -> Vec<u64> {
    edges.windows(2).map(|pair| pair[1].0 - pair[0].0).collect()
}

/// RM0016 rev 14 section 21.7: the registers' reset values. TRISER resets
/// to 0x02, and SR3 to 0x00 with the bus idle.
#[test]
fn the_registers_reset_to_rm0016s_values() {
    let mut b = board(stm8_asm!("wfi"), false);
    let registers = [CR1, CR2, FREQR, OARL, OARH, DR, SR1, SR2, SR3, ITR, CCRL, CCRH, TRISER];
    let values = registers.map(|addr| b.read(addr));
    assert_eq!(values, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02]);
}

/// With PE clear, the I2C leaves the pins to the port, and the pull-ups
/// hold both lines high.
///
/// RM0016 rev 14 section 21.4.2: the interface "switches from Slave to
/// Master mode" only on a START, and section 21.7.1, PE: "0: Peripheral
/// disable".
/// The I2C catches up with the bus from what its pins did, which a stopped
/// clock would miss, and the model does not: closing its gate, PCKEN10
/// (RM0016 rev 14 section 9.9.7, table 17), with PE set faults.
#[test]
fn gating_off_the_clock_of_an_enabled_i2c_faults() {
    let mut b = bench(false);
    b.standard_mode();
    let what = "stopping the I2C's clock with PE set";
    assert_eq!(
        b.write(CLK_PCKENR1, 0xFE),
        Err(ComponentFault::Peripheral {
            peripheral: "CLK".into(),
            fault: PeripheralFault::Unmodelled { what }
        })
    );
}

#[test]
fn a_disabled_i2c_leaves_the_lines_to_the_pull_ups() {
    let mut b = board(stm8_asm!("wfi"), false);
    b.set(FREQR, 2).set(CCRL, CCR as u32).set(TRISER, TRISE as u32);
    assert_eq!((b.level(b.scl), b.level(b.sda)), (Level::High, Level::High));
    b.set(CR1, PE);
    let next = b.now() + 2;
    b.at(next);
    assert_eq!((b.level(b.scl), b.level(b.sda)), (Level::High, Level::High));
}

/// A START pulls SDA low while SCL is high, and SCL a high time, CCR
/// cycles, later. Then SB and MSL are set, START is cleared, and SCL stays
/// low.
///
/// RM0016 rev 14 section 21.4.2: "Setting the START bit causes the
/// interface to generate a Start condition and to switch to Master mode
/// (MSL bit set)", and "The SB bit is set by hardware". Section 21.7.2,
/// START: "Cleared by hardware when start is sent". Section 21.7.11, Thigh =
/// CCR × tCK in standard mode.
#[test]
fn a_start_pulls_sda_low_and_then_scl() {
    let mut b = bench(false);
    let from = b.now();
    b.set(CR2, START);
    let sb = b.until(SR1, SB);
    let sda = b.edges(b.sda, from);
    let scl = b.edges(b.scl, from);
    assert_eq!(sda.len(), 1, "{sda:?}");
    assert_eq!(sda[0].1, Level::Low);
    assert_eq!(scl, [(sda[0].0 + CCR, Level::Low)]);
    assert_eq!(sb, scl[0].0);
    assert_eq!(b.read(SR3), MSL | BUSY);
    assert_eq!(b.read(CR2) & START, 0);
    let later = b.now() + 5 * CCR;
    b.at(later);
    assert_eq!(b.level(b.scl), Level::Low, "SB stretches SCL");
    assert_eq!(b.findings(), []);
}

/// In standard mode, SCL is low for CCR cycles and high for CCR cycles,
/// and the address goes out MSB first, SDA changing a cycle after SCL
/// falls: 300 ns rounded up to cycles of 500 ns. After SB held SCL low, the
/// first bit goes out as the address is written, and SCL rises CCR − 1
/// cycles later, as in the clocks that follow.
///
/// RM0016 rev 14 section 21.7.11: "Standard mode: Thigh = CCR * tMASTER,
/// Tlow = CCR * tMASTER". DS6120 rev 15 table 44, note 4: "The device must
/// internally provide a hold time of at least 300 ns for the SDA signal".
#[test]
fn standard_mode_clocks_scl_low_and_high_for_ccr_cycles() {
    let mut b = bench(false);
    b.start();
    let from = b.now();
    b.set(DR, 0b1010_0100);
    b.until(SR2, AF);
    let scl = b.edges(b.scl, from);
    assert_eq!(scl.len(), 18, "nine clocks: {scl:?}");
    assert_eq!(scl[0], (from + CCR - 1, Level::High));
    assert!(periods(&scl).iter().all(|&period| period == CCR), "{scl:?}");
    let sda = b.edges(b.sda, from);
    assert_eq!(sda[0], (from, Level::High));
    let falls: Vec<u64> =
        scl.iter().filter(|&&(_, level)| level == Level::Low).map(|&(cycle, _)| cycle).collect();
    for &(cycle, _) in &sda[1..] {
        assert!(falls.contains(&(cycle - 1)), "SDA changes a cycle after SCL falls: {sda:?}");
    }
    let rises = scl.iter().filter(|&&(_, level)| level == Level::High);
    let clock = b.mcu.chip.clock();
    let level = |cycle| b.mcu.nets().level_at(b.sda, clock.time_of_edge(cycle));
    let sampled: Vec<u8> =
        rises.take(8).map(|&(cycle, _)| u8::from(level(cycle) == Level::High)).collect();
    assert_eq!(sampled, [1, 0, 1, 0, 0, 1, 0, 0]);
}

/// In fast mode with DUTY clear, SCL is low for 2 × CCR cycles and high
/// for CCR, and with DUTY set, low for 16 × CCR and high for 9 × CCR. At
/// 16 MHz, CCR 14 gives 381 kHz, and CCR 2 with DUTY 357 kHz.
///
/// RM0016 rev 14 section 21.7.11: "Fast mode: If DUTY = 0: Thigh = CCR *
/// tMASTER, Tlow = 2 * CCR * tMASTER. If DUTY = 1: (to reach 400 kHz) Thigh
/// = 9 * CCR * tMASTER, Tlow = 16 * CCR * tMASTER". Section 9.9.4: CKDIVR 0
/// runs fMASTER at HSI, 16 MHz.
#[test]
fn fast_mode_clocks_scl_with_a_duty_cycle() {
    for (ccrh, ccr, low, high) in [(FS, 14, 28, 14), (FS | DUTY, 2, 32, 18)] {
        let mut b = board(stm8_asm!("wfi"), false);
        b.set(CLK_CKDIVR, 0).set(FREQR, 16).set(CCRL, ccr).set(CCRH, ccrh);
        // 300 ns at 62.5 ns, plus 1.
        b.set(TRISER, 5).set(CR1, PE);
        b.start();
        let from = b.now();
        b.set(DR, NOBODY);
        b.until(SR2, AF);
        let scl = b.edges(b.scl, from);
        let expected: Vec<u64> =
            (1..scl.len()).map(|n| if n % 2 == 1 { high } else { low }).collect();
        assert_eq!(periods(&scl), expected, "CCRH {ccrh:#x}");
    }
}

/// An address that nobody acknowledges sets AF, and SCL stays low until
/// STOP. That pulls SDA low at once, releases SCL CCR − 1 cycles later, as
/// in a clock, and SDA a high time after that, and clears MSL and BUSY.
///
/// RM0016 rev 14 section 21.4.3: "Acknowledge failure (AF): This error
/// occurs when the interface detects a nonacknowledge bit. In this case: AF
/// is set ... a master must generate a Stop condition". Section 21.7.8: AF
/// is "Set by hardware when no acknowledge is returned".
#[test]
fn an_address_nobody_acknowledges_sets_af_and_waits_for_stop() {
    let mut b = bench(false);
    b.start().set(DR, NOBODY);
    let af = b.until(SR2, AF);
    assert_eq!(b.read(SR1) & ADDR, 0);
    b.at(af + 5 * CCR);
    assert_eq!(b.level(b.scl), Level::Low, "AF stretches SCL");
    let from = b.now();
    b.set(CR2, STOP);
    b.until_clear(BUSY);
    let rise = from + CCR - 1;
    assert_eq!(b.edges(b.scl, from), [(rise, Level::High)]);
    assert_eq!(b.edges(b.sda, from), [(from, Level::Low), (rise + CCR, Level::High)]);
    assert_eq!(b.read(SR3), 0);
    assert_eq!(b.read(CR2), 0, "STOP is cleared");
    b.set(SR2, 0);
    assert_eq!(b.read(SR2), 0, "AF is cleared by writing 0");
}

/// A master transmitter writes a byte to a PCF8574: ADDR with TRA after
/// the address's acknowledge, TXE once ADDR is cleared, the first byte
/// straight to the shift register, and BTF after it with nothing in DR.
/// The PCF8574 finds nothing wrong with the bus's timing.
///
/// RM0016 rev 14 section 21.4.2, "Master transmitter": "Following the
/// address transmission and after clearing ADDR, the master sends bytes
/// from the DR register to the SDA line via the internal shift register",
/// and "If TXE is set and a data byte was not written in the DR register
/// before the end of the last data transmission, BTF is set".
#[test]
fn a_master_transmitter_writes_a_byte_to_a_pcf8574() {
    let mut b = bench(true);
    b.start().set(DR, WRITE_PCF);
    b.until(SR1, ADDR);
    assert_eq!(b.read(SR3), MSL | BUSY | TRA);
    assert_eq!(b.read(SR1) & (TXE | ADDR), TXE, "TXE once ADDR is cleared");
    b.set(DR, 0x5A);
    assert_eq!(b.read(SR1) & TXE, TXE, "the first byte goes to the shift register");
    b.until(SR1, BTF);
    b.set(CR2, STOP);
    b.until_clear(BUSY);
    assert_eq!(b.port(), 0x5A);
    assert_eq!(b.read(SR3), 0);
    assert_eq!(b.findings(), []);
}

/// A byte written while another goes out waits in DR with TXE clear, and
/// moves to the shift register after that byte, which sets TXE again.
///
/// RM0016 rev 14 section 21.7.7, TXE: "Set when DR is empty in
/// transmission", and "Cleared by software writing to the DR register".
#[test]
fn a_second_byte_waits_in_dr_with_txe_clear() {
    let mut b = bench(true);
    b.address(WRITE_PCF).set(DR, 0x11).set(DR, 0x22);
    assert_eq!(b.read(SR1) & TXE, 0);
    b.until(SR1, TXE);
    assert_eq!(b.read(SR1) & BTF, 0);
    b.until(SR1, BTF);
    b.set(CR2, STOP);
    b.until_clear(BUSY);
    assert_eq!(b.port(), 0x22);
    assert_eq!(b.findings(), []);
}

/// Writing DR over a byte that waits there faults.
#[test]
fn writing_dr_with_txe_clear_faults() {
    let mut b = bench(true);
    b.address(WRITE_PCF).set(DR, 0x11).set(DR, 0x22);
    assert_eq!(
        b.write(DR, 0x33),
        refused("writing DR while TXE is clear, over the byte waiting to be sent")
    );
}

/// A master receiver of a single byte clears ACK before ADDR and sets STOP
/// after it, and gets the byte with a NACK, then the STOP.
///
/// RM0016 rev 14 section 21.4.2, "Closing the communication": "In case a
/// single byte is to be received, the Acknowledge deactivation and the
/// STOP condition generation are made just after EV6".
#[test]
fn a_master_receiver_reads_one_byte_from_a_pcf8574() {
    let mut b = bench(true);
    b.start().set(DR, READ_PCF);
    b.until(SR1, ADDR);
    assert_eq!(b.read(SR3), MSL | BUSY);
    b.set(CR2, STOP);
    b.until(SR1, RXNE);
    assert_eq!(b.read(DR), 0xFF, "the PCF8574's quasi-bidirectional pins read high");
    b.until_clear(BUSY);
    assert_eq!(b.read(SR3), 0);
    assert_eq!(b.read(SR1), 0);
    assert_eq!(b.findings(), []);
}

/// A master receiver of 2 bytes with POS: the ACK bit as the second byte
/// begins answers it, BTF holds SCL low with both bytes in, and STOP then
/// goes out at once.
///
/// RM0016 rev 14 section 21.4.2: "Case of two bytes to be received: Set
/// POS and ACK, Wait for the ADDR flag to be set, Clear ADDR, Clear ACK,
/// Wait for BTF to be set, Program STOP, Read DR twice". Section 21.7.2,
/// POS: "the ACK bit controls the (N)ACK of the next byte which will be
/// received in the shift register".
#[test]
fn a_master_receiver_reads_two_bytes_with_pos() {
    let mut b = bench(true);
    b.set(CR2, POS | ACK);
    b.start().set(DR, READ_PCF);
    b.until(SR1, ADDR);
    b.read(SR3);
    b.set(CR2, POS);
    let btf = b.until(SR1, BTF);
    b.at(btf + 3 * CCR);
    assert_eq!(b.level(b.scl), Level::Low, "BTF stretches SCL");
    b.set(CR2, POS | STOP);
    assert_eq!([b.read(DR), b.read(DR)], [0xFF, 0xFF]);
    assert_eq!(b.read(SR1) & (RXNE | BTF), 0);
    b.until_clear(BUSY);
    assert_eq!(b.findings(), []);
}

/// A slave that holds SCL low past the end of TRISE stops the high
/// counter, which then counts the rest of the high time from SCL rising.
///
/// RM0016 rev 14 section 21.4.2, "SCL master clock generation": "the
/// peripheral checks the SCL input from the bus at the end of the time
/// programmed in TRISE bits after the rising edge generation. If the SCL
/// line is low, it means that a slave is stretching the bus, and the high
/// level counter stops until the SCL line is detected high."
#[test]
fn a_slave_stretching_scl_delays_the_high_time() {
    let mut b = bench(false);
    b.start();
    let low = b.now();
    let slave = b.driver(b.scl, Drive::Low);
    b.set(DR, NOBODY);
    b.at(low + CCR + 4 * CCR);
    let released = b.now();
    b.drive(slave, Drive::HighZ);
    let from = released;
    b.until(SR2, AF);
    let scl = b.edges(b.scl, from);
    assert_eq!(scl[0], (released, Level::High));
    assert_eq!(scl[1], (released + CCR - TRISE, Level::Low));
}

/// The bus is busy from either line falling until a STOP, whoever drives
/// it, also with PE clear.
///
/// RM0016 rev 14 section 21.7.9, BUSY: "Set by hardware on detection of
/// SDA or SCL low, cleared by hardware on detection of a Stop condition.
/// This information is still updated when the interface is disabled
/// (PE=0)."
#[test]
fn busy_follows_the_bus_also_with_pe_clear() {
    let mut b = board(stm8_asm!("wfi"), false);
    let sda = b.driver(b.sda, Drive::Low);
    assert_eq!(b.read(SR3), BUSY);
    let scl = b.driver(b.scl, Drive::Low);
    b.drive(scl, Drive::HighZ);
    assert_eq!(b.read(SR3), BUSY);
    b.drive(sda, Drive::HighZ);
    assert_eq!(b.read(SR3), 0);
}

/// A START waits for another device's transfer to end with a STOP.
///
/// RM0016 rev 14 section 21.4.2: the interface generates a Start condition
/// "when the BUSY bit is cleared".
#[test]
fn a_start_waits_for_the_bus_to_be_free() {
    let mut b = board(stm8_asm!("wfi"), false);
    let scl = b.driver(b.scl, Drive::Low);
    b.standard_mode();
    b.set(CR2, START);
    let later = b.now() + 5 * CCR;
    b.at(later);
    assert_eq!(b.read(SR1) & SB, 0);
    let sda = b.driver(b.sda, Drive::Low);
    b.drive(scl, Drive::HighZ);
    let stop = b.now();
    b.drive(sda, Drive::HighZ);
    let from = b.now();
    b.until(SR1, SB);
    let falls = b.edges(b.sda, from);
    assert_eq!(falls.first().map(|&(_, level)| level), Some(Level::Low));
    assert!(falls[0].0 >= stop + CCR, "the bus is free for a low time: {falls:?}");
}

/// SB with ITEVTEN requests the interrupt from the cycle after it is set,
/// and so does AF with ITERREN. TXE and RXNE need ITBUFEN too.
///
/// RM0016 rev 14 section 21.6, table 50: SB, ADDR, BTF with ITEVTEN, TXE
/// and RXNE with ITEVTEN and ITBUFEN, and AF with ITERREN.
#[test]
fn the_flags_request_the_interrupt_as_itr_enables_them() {
    let mut b = bench_running(HANDLED, false);
    b.set(ITR, ITEVTEN);
    b.set(CR2, START);
    let sb = b.until(SR1, SB);
    assert!(!b.requested(sb));
    assert!(b.requested(sb + 1));
    b.set(ITR, ITERREN);
    assert!(!b.requested(b.now() + 1));
    b.set(DR, NOBODY);
    let af = b.until(SR2, AF);
    assert!(b.requested(af + 1));
    b.set(SR2, 0);
    assert!(!b.requested(b.now() + 1));

    let mut b = bench_running(HANDLED, true);
    b.set(ITR, ITEVTEN);
    b.address(WRITE_PCF);
    assert_eq!(b.read(SR1), TXE);
    assert!(!b.requested(b.now() + 1), "TXE needs ITBUFEN");
    b.set(ITR, ITEVTEN | ITBUFEN);
    assert!(b.requested(b.now() + 1));
}

/// A clearing sequence that skips its read of SR1 is undefined.
///
/// RM0016 rev 14 section 21.7.7: SB is "Cleared by software reading the SR1
/// register followed by writing the DR register".
#[test]
fn clearing_sb_without_reading_sr1_is_undefined() {
    let mut b = bench(false);
    b.set(CR2, START);
    b.until(SR3, MSL);
    let what = "an address written to DR without a read of SR1 after SB";
    assert_eq!(b.write(DR, NOBODY), Err(named("I2C", PeripheralFault::Undefined { what })));
}

/// A START needs FREQR to give fMASTER in MHz, and CCR at least 9 in
/// standard mode.
///
/// RM0016 rev 14 section 21.7.3: FREQR "must be programmed with the
/// peripheral input clock frequency", and section 21.7.7, note 8, on CCR
/// below 9.
#[test]
fn a_start_checks_the_clock_settings() {
    let mut b = board(stm8_asm!("wfi"), false);
    b.set(FREQR, 4).set(CCRL, CCR as u32).set(TRISER, TRISE as u32).set(CR1, PE);
    b.set(CR2, START);
    let next = b.now() + 2;
    let time = b.mcu.time_of_cycle(next);
    assert_eq!(
        b.mcu.advance_to(time),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "I2C".into(),
            fault: PeripheralFault::Unmodelled { what: "FREQR other than fMASTER in MHz" },
        }))
    );
    let mut b = board(stm8_asm!("wfi"), false);
    b.set(FREQR, 2).set(CCRL, 8).set(TRISER, TRISE as u32).set(CR1, PE);
    b.set(CR2, START);
    let next = b.now() + 2;
    let time = b.mcu.time_of_cycle(next);
    let Err(ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { what }, .. }) =
        b.mcu.advance_to(time).map_err(of_u1)
    else {
        panic!()
    };
    assert!(what.starts_with("standard mode with CCR below 9"), "{what}");
}

/// CCR and TRISE change only with PE clear.
///
/// RM0016 rev 14 section 21.7.11, note: "CCRL and CCRH registers must be
/// configured only when the I2C is disabled (PE = 0)", and section 21.7.13,
/// note: "TRISE[5:0] must be configured only when the I2C is disabled".
#[test]
fn changing_ccr_or_trise_with_pe_set_faults() {
    let mut b = bench(false);
    assert_eq!(b.write(CCRL, 20), refused("changing CCR with PE set"));
    assert_eq!(b.write(TRISER, 4), refused("changing TRISE with PE set"));
    assert_eq!(b.write(CCRL, CCR as u32), Ok(()), "writing the same value");
}

/// What the model leaves out faults: the software reset, PEC, a slave
/// without clock stretching, the general call, 10-bit addresses, and OARH
/// written without ADDCONF.
///
/// RM0016 rev 14 section 21.7.5: ADDCONF "must always be written as 1".
#[test]
fn what_the_model_leaves_out_faults() {
    let mut b = bench(false);
    assert_eq!(b.write(CR2, SWRST), refused("the software reset (CR2.SWRST)"));
    let what = "an I2C slave without clock stretching (CR1.NOSTRETCH)";
    assert_eq!(b.write(CR1, 1 << 7 | PE), refused(what));
    assert_eq!(b.write(CR1, 1 << 6 | PE), refused("the I2C general call (CR1.ENGC)"));
    assert_eq!(b.write(OARH, 1 << 7 | ADDCONF), refused("a 10-bit own address (OARH.ADDMODE)"));
    assert_eq!(b.write(PECR, 0), refused("PEC (PECR)"));
    assert_eq!(b.write(OARH, ADDCONF), Ok(()));
    assert!(
        matches!(b.write(OARH, 0), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "I2C")
    );
    b.start().set(DR, 0xF0);
    let next = b.now() + 2;
    let time = b.mcu.time_of_cycle(next);
    assert_eq!(
        b.mcu.advance_to(time),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "I2C".into(),
            fault: PeripheralFault::Unmodelled {
                what: "10-bit addresses (a header 11110xx in DR)"
            },
        }))
    );
}

// ---- slave ----

// The programs set the I2C up as slave at its own address 0x42 (OARL 0x84),
// at 2 MHz (FREQR 2), with PE and then ACK. RM0016 rev 14 sections 21.4.1,
// 21.7.4 and 21.7.5.

/// An STM8S103F3 running `hex`, with a controller on the bench on SCL, PB4,
/// and SDA, PB5, which puts pull-ups on them. `script` runs on the
/// controller from 100 µs on, and what it returns is returned.
fn controlled<T: Send + 'static, F>(
    hex: &str,
    script: impl FnOnce(Controller) -> F,
) -> (Standalone, T)
where
    F: Future<Output = T> + Send + 'static,
{
    controlled_with(Param::Typical, hex, script)
}

/// [`controlled`], with `param` of each of the chip's parameters.
fn controlled_with<T: Send + 'static, F>(
    param: Param,
    hex: &str,
    script: impl FnOnce(Controller) -> F,
) -> (Standalone, T)
where
    F: Future<Output = T> + Send + 'static,
{
    let config = Config::new(stm8s103::device()).params(param).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    let pins = i2c::Pins { scl: mcu.pad("PB4").unwrap(), sda: mcu.pad("PB5").unwrap() };
    let mut bench = mcu.sim.component_build("controller", None).on(mcu.rails);
    let controller = Controller::on(&mut bench, pins);
    let future = script(controller);
    let task = bench.spawn(|cx| async move {
        cx.delay(Time::from_us(100)).await;
        let result = future.await;
        cx.stop();
        result
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let result = mcu.sim.result_take(&task).unwrap();
    (mcu, result)
}

/// The byte of RAM at `addr`.
fn ram(mcu: &Standalone, addr: u32) -> Option<u8> {
    mcu.mem.peek(addr)
}

/// FREQR is for the nominal frequency of fMASTER, whether the HSI is at the
/// least or the highest frequency of DS6120 rev 15 table 34.
#[test]
fn freqr_is_for_the_nominal_frequency_of_the_hsi() {
    let slave = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
        jra .
        "
    );
    for param in [Param::Minimum, Param::Maximum] {
        let mut b = board_with(param, stm8_asm!("wfi"), false);
        b.standard_mode().set(CR2, START);
        b.until(SR1, SB);
        let (_, taken) = controlled_with(param, slave, |bus| async move {
            bus.start().await;
            bus.send(0x84).await
        });
        assert!(taken, "{param:?}");
    }
}

/// The longest time that SCL, PB4, stayed low.
fn longest_low(mcu: &Standalone) -> Time {
    let history = mcu.nets().history(mcu.pad("PB4").unwrap());
    let lows = history.windows(2).filter(|pair| pair[0].1 == Level::Low);
    lows.map(|pair| pair[1].0 - pair[0].0).max().unwrap_or(Time::ZERO)
}

/// RM0016 rev 14 section 21.4.1 and figure 103: a slave receiver
/// acknowledges its own address, sets ADDR (EV1), cleared by a read of SR1
/// and then of SR3, acknowledges each byte with ACK set and sets RXNE (EV2),
/// cleared by a read of DR, and the STOP sets STOPF (EV4), cleared by a read
/// of SR1 and then a write of CR2. The firmware keeps SR1 at ADDR, SR3, the
/// two bytes, SR1 at STOPF and SR1 after the write of CR2.
#[test]
fn a_slave_receives_what_a_master_writes_to_its_address() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
    addressed:
        btjf 0x5217, #1, addressed
        ld a, 0x5217
        ld 0x0000, a
        ld a, 0x5219
        ld 0x0001, a
    first:
        btjf 0x5217, #6, first
        ld a, 0x5216
        ld 0x0002, a
    second:
        btjf 0x5217, #6, second
        ld a, 0x5216
        ld 0x0003, a
    stopped:
        btjf 0x5217, #4, stopped
        ld a, 0x5217
        ld 0x0004, a
        mov 0x5211, #4
        ld a, 0x5217
        ld 0x0005, a
        jra .
        "
    );
    let (mcu, acks) = controlled(firmware, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x84).await, bus.send(0x12).await, bus.send(0x34).await];
        bus.stop().await;
        bus.wait().await;
        acks
    });
    assert_eq!(acks, [true; 3]);
    let kept: Vec<_> = (0..6).map(|addr| ram(&mcu, addr)).collect();
    // SR3: BUSY, and TRA clear as receiver.
    assert_eq!(
        kept,
        [Some(ADDR as u8), Some(BUSY as u8), Some(0x12), Some(0x34), Some(0x10), Some(0)]
    );
}

/// RM0016 rev 14 section 21.4.1: "The slave stretches SCL low until ADDR is
/// cleared". The firmware takes some 300 µs to.
#[test]
fn a_slave_holds_scl_low_until_addr_is_cleared() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
    addressed:
        btjf 0x5217, #1, addressed
        ldw x, #200
    delay:
        decw x
        jrne delay
        ld a, 0x5217
        ld a, 0x5219
    first:
        btjf 0x5217, #6, first
        ld a, 0x5216
        ld 0x0000, a
        jra .
        "
    );
    let (mcu, acks) = controlled(firmware, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x84).await, bus.send(0x5A).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 2]);
    assert_eq!(ram(&mcu, 0), Some(0x5A));
    let longest = longest_low(&mcu);
    assert!(longest > Time::from_us(250), "{longest:?}");
}

/// RM0016 rev 14 section 21.4.1: "If RXNE is set and the data in the DR
/// register is not read before the end of the next data reception, the BTF
/// bit is set and the interface waits until BTF is cleared, by reading the
/// SR1 register and then reading the DR register, stretching SCL low." The
/// firmware reads DR only after the second byte.
#[test]
fn a_slave_receiver_holds_scl_low_while_btf_is_set() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
    addressed:
        btjf 0x5217, #1, addressed
        ld a, 0x5217
        ld a, 0x5219
    held:
        btjf 0x5217, #2, held
        ldw x, #200
    delay:
        decw x
        jrne delay
        ld a, 0x5216
        ld 0x0000, a
        ld a, 0x5217
        ld a, 0x5216
        ld 0x0001, a
        jra .
        "
    );
    let (mcu, acks) = controlled(firmware, |bus| async move {
        bus.start().await;
        let acks = [bus.send(0x84).await, bus.send(0x12).await, bus.send(0x34).await];
        bus.stop().await;
        acks
    });
    assert_eq!(acks, [true; 3]);
    assert_eq!((ram(&mcu, 0), ram(&mcu, 1)), (Some(0x12), Some(0x34)));
    let longest = longest_low(&mcu);
    assert!(longest > Time::from_us(250), "{longest:?}");
}

/// RM0016 rev 14 section 21.4.1 and figure 102: addressed with R/W set, the
/// slave sets TRA, and after ADDR is cleared, TXE (EV3-1), holding SCL low
/// until DR is written. It sends each byte of DR, and the master's NACK of
/// the last sets AF (EV3-2). The STOP after it sets no STOPF (section
/// 21.7.7, note 4), and clears TXE (section 21.7.7). The firmware keeps SR3
/// after ADDR, SR2 at AF, and SR1 after the STOP.
#[test]
fn a_slave_transmits_what_a_master_reads_from_its_address() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
    addressed:
        btjf 0x5217, #1, addressed
        ld a, 0x5217
        ld a, 0x5219
        ld 0x0000, a
    first:
        btjf 0x5217, #7, first
        mov 0x5216, #0xA5
    second:
        btjf 0x5217, #7, second
        mov 0x5216, #0x5A
    third:
        btjf 0x5217, #7, third
        mov 0x5216, #0xFF
    failed:
        btjf 0x5218, #2, failed
        ld a, 0x5218
        ld 0x0001, a
        clr 0x5218
        ldw x, #200
    delay:
        decw x
        jrne delay
        ld a, 0x5217
        ld 0x0002, a
        jra .
        "
    );
    let (mcu, (ack, bytes)) = controlled(firmware, |bus| async move {
        bus.start().await;
        let ack = bus.send(0x85).await;
        (ack, bus.receive_all(2).await)
    });
    assert!(ack, "the address acknowledged");
    assert_eq!(bytes, [0xA5, 0x5A]);
    let kept: Vec<_> = (0..3).map(|addr| ram(&mcu, addr)).collect();
    assert_eq!(kept, [Some((TRA | BUSY) as u8), Some(AF as u8), Some(0)]);
}

/// RM0016 rev 14 section 21.4.1: an address that is not the interface's own
/// is not acknowledged: "the interface ignores it and waits for another
/// Start condition".
#[test]
fn a_slave_ignores_another_address() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
        jra .
        "
    );
    let (mut mcu, ack) = controlled(firmware, |bus| async move {
        bus.start().await;
        let ack = bus.send(0x90).await;
        bus.stop().await;
        ack
    });
    assert!(!ack);
    assert_eq!(mcu.read(SR1, Size::Byte), Ok(0));
}

/// RM0016 rev 14 section 21.7.10: ITEVTEN makes ADDR request the interrupt.
/// The handler at vector 21 keeps SR1, and clears ADDR.
#[test]
fn addr_with_itevten_requests_the_interrupt() {
    let firmware = stm8_asm!(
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
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
        mov 0x521A, #2
        rim
    idle:
        wfi
        jra idle
    handler:
        ld a, 0x5217
        ld 0x0000, a
        ld a, 0x5219
        iret
        "
    );
    let (mcu, ack) = controlled(firmware, |bus| async move {
        bus.start().await;
        let ack = bus.send(0x84).await;
        bus.stop().await;
        ack
    });
    assert!(ack);
    assert_eq!(ram(&mcu, 0), Some(ADDR as u8));
}

/// RM0016 rev 14 section 21.7.8: BERR is "a SDA rising or falling edge while
/// SCL is high, occurring in a non-valid position during a byte transfer",
/// which the model does not cover: a START three bits into the address.
#[test]
fn a_start_in_the_middle_of_a_byte_to_the_slave_faults() {
    let firmware = stm8_asm!(
        "
        mov 0x5212, #2
        mov 0x5213, #0x84
        mov 0x5214, #0x40
        mov 0x5210, #1
        mov 0x5211, #4
        jra .
        "
    );
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(firmware).unwrap()).unwrap();
    let pins = i2c::Pins { scl: mcu.pad("PB4").unwrap(), sda: mcu.pad("PB5").unwrap() };
    let mut bench = mcu.sim.component_build("controller", None).on(mcu.rails);
    let bus = Controller::on(&mut bench, pins);
    bench.spawn(|cx| async move {
        cx.delay(Time::from_us(100)).await;
        bus.start().await;
        for bit in [true, false, true] {
            bus.clock(bit).await;
        }
        bus.start().await;
    });
    let what = "a START in the middle of a byte to the I2C slave, a bus error (BERR)";
    assert_eq!(mcu.run_until(Time::from_secs(1)).map_err(of_u1), Err(refused(what).unwrap_err()));
}

/// Firmware that writes 0xA5 to a PCF8574 and reads its pins back to RAM
/// at 0x0000: the 1s that the PCF8574 holds weakly high and the 0s that it
/// pulls low. It runs at 2 MHz and 100 kHz, and the PCF8574 finds nothing
/// wrong with the bus's timing.
///
/// RM0016 rev 14 section 21.4.2: the sequences of figures 104 and 105, with
/// a single byte received.
#[test]
fn firmware_writes_and_reads_a_pcf8574() {
    let firmware = stm8_asm!(
        "
        I2C_CR1 = 0x5210
        I2C_CR2 = 0x5211
        I2C_FREQR = 0x5212
        I2C_DR = 0x5216
        I2C_SR1 = 0x5217
        I2C_SR3 = 0x5219
        I2C_CCRL = 0x521B
        I2C_TRISER = 0x521D
            mov I2C_FREQR, #2
            mov I2C_CCRL, #10
            mov I2C_TRISER, #3
            mov I2C_CR1, #1
            ; Write 0xA5.
            bset I2C_CR2, #0
        sb1:
            btjf I2C_SR1, #0, sb1
            mov I2C_DR, #0x40
        addr1:
            btjf I2C_SR1, #1, addr1
            ld a, I2C_SR3
            mov I2C_DR, #0xA5
        btf1:
            btjf I2C_SR1, #2, btf1
            bset I2C_CR2, #1
        stop1:
            btjt I2C_CR2, #1, stop1
            ; Read one byte: no ACK, and STOP after clearing ADDR.
            bset I2C_CR2, #0
        sb2:
            btjf I2C_SR1, #0, sb2
            mov I2C_DR, #0x41
        addr2:
            btjf I2C_SR1, #1, addr2
            ld a, I2C_SR3
            bset I2C_CR2, #1
        rxne:
            btjf I2C_SR1, #6, rxne
            ld a, I2C_DR
            ld 0x0000, a
        stop2:
            btjt I2C_CR2, #1, stop2
            wfi
        "
    );
    let b = board(firmware, true);
    assert_eq!(b.port(), 0xA5);
    assert_eq!(b.mcu.mem.peek(0x0000), Some(0xA5));
    assert_eq!(b.findings(), []);
}

/// The master reads SCL back by its voltage. 2.5 V on the chip on 5 V is
/// above VIL, at most 0.3 VDD, and below VIH, at least 0.7 VDD, by DS6120
/// rev 15 table 38, so a START on it is a finding. The model then takes
/// SCL for held low by another device, which it does not model.
#[test]
fn scl_between_the_thresholds_is_a_finding() {
    let mut b = bench(false);
    b.mcu.volts_set(5.0);
    let gnd = b.mcu.rails.gnd;
    b.mcu.sim.source_add(b.scl, gnd, 2.5);
    b.mcu.sim.allow(FindingKind::UnknownInput);
    b.set(CR2, START);
    let later = b.mcu.time_of_cycle(b.now() + 5 * CCR);
    let fault = of_u1(b.mcu.advance_to(later).unwrap_err());
    assert_eq!(Err(fault), refused("a START while another device holds the I2C bus"));
    let findings = b.mcu.sim.findings();
    assert!(findings.iter().any(|finding| finding.by == "an I2C master"), "{findings:?}");
    for finding in findings {
        assert_eq!((finding.kind, finding.net), (FindingKind::UnknownInput, Some(b.scl)));
    }
}

/// With PE set, the interface watches the bus for another device, so a
/// line between the thresholds is a finding when it changes to that level
/// and when PE is set while it is there. With PE clear it is none, so that
/// unused, floating pins on a board without I2C are none.
///
/// DS6120 rev 15 table 38: VIL at most 0.3 VDD, VIH at least 0.7 VDD, so
/// 2.5 V on a chip on 5 V is neither.
#[test]
fn sda_between_the_thresholds_with_pe_set_is_a_finding() {
    let mut b = bench(false);
    b.mcu.volts_set(5.0);
    b.mcu.sim.allow(FindingKind::UnknownInput);
    let gnd = b.mcu.rails.gnd;
    b.mcu.sim.source_add(b.sda, gnd, 2.5);
    let later = b.now() + 10;
    b.at(later);
    let seen: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.net, f.by)).collect();
    assert_eq!(seen, [(FindingKind::UnknownInput, Some(b.sda), "an I2C slave")]);
}

/// See [`sda_between_the_thresholds_with_pe_set_is_a_finding`].
#[test]
fn sda_between_the_thresholds_is_a_finding_once_pe_is_set() {
    let mut b = board(stm8_asm!("wfi"), false);
    b.mcu.volts_set(5.0);
    b.mcu.sim.allow(FindingKind::UnknownInput);
    let gnd = b.mcu.rails.gnd;
    b.mcu.sim.source_add(b.sda, gnd, 2.5);
    let later = b.now() + 10;
    b.at(later);
    assert_eq!(b.findings(), []);
    b.standard_mode();
    let later = b.now() + 10;
    b.at(later);
    let seen: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.net, f.by)).collect();
    assert_eq!(seen, [(FindingKind::UnknownInput, Some(b.sda), "an I2C slave")]);
}
