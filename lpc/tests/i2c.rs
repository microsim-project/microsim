//! The Flexcomm interfaces of the LPC55S69 with the I2C function, against the
//! user manual, UM11126 rev 2.8.

use std::ops::{Deref, DerefMut};

use Level::{High, Low};
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{ANACTRL, Bench, SYSCON};
use crate::dma::{BYTES, DMA0, DSTINC, FROM, INTA, SRCINC, TO};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const FCCLKSEL0: u32 = SYSCON + 0x2B0;
const FROHFDIV: u32 = SYSCON + 0x388;
const FC0_BIT: u32 = 1 << 11;

const FC0: u32 = 0x4008_6000;
const CFG: u32 = FC0 + 0x800;
const STAT: u32 = FC0 + 0x804;
const INTENSET: u32 = FC0 + 0x808;
const INTENCLR: u32 = FC0 + 0x80C;
const TIMEOUT: u32 = FC0 + 0x810;
const CLKDIV: u32 = FC0 + 0x814;
const INTSTAT: u32 = FC0 + 0x818;
const MSTCTL: u32 = FC0 + 0x820;
const MSTTIME: u32 = FC0 + 0x824;
const MSTDAT: u32 = FC0 + 0x828;
const SLVCTL: u32 = FC0 + 0x840;
const SLVDAT: u32 = FC0 + 0x844;
const SLVADR0: u32 = FC0 + 0x848;
const SLVADR1: u32 = FC0 + 0x84C;
const SLVADR3: u32 = FC0 + 0x854;
const SLVQUAL0: u32 = FC0 + 0x858;
const MONRXDAT: u32 = FC0 + 0x880;
const PSELID: u32 = FC0 + 0xFF8;
const PID: u32 = FC0 + 0xFFC;

/// CFG (table 607).
const MSTEN: u32 = 1;
const SLVEN: u32 = 1 << 1;
const TIMEOUTEN: u32 = 1 << 3;

/// STAT (table 608), with the states of the master and the slave (tables 609
/// and 610) in the bits next to their pending flags.
const MSTPENDING: u32 = 1;
const RECEIVE: u32 = 1 << 1 | MSTPENDING;
const TRANSMIT: u32 = 2 << 1 | MSTPENDING;
const ADDRESS_NACKED: u32 = 3 << 1 | MSTPENDING;
const DATA_NACKED: u32 = 4 << 1 | MSTPENDING;
const MSTARBLOSS: u32 = 1 << 4;
const MSTSTSTPERR: u32 = 1 << 6;
const SLVPENDING: u32 = 1 << 8;
const SLV_RX: u32 = 1 << 9;
const SLV_TX: u32 = 2 << 9;
const SLVNOTSTR: u32 = 1 << 11;
const SLVIDX_AT: u32 = 12;
const SLVSEL: u32 = 1 << 14;
const SLVDESEL: u32 = 1 << 15;
const EVENTTIMEOUT: u32 = 1 << 24;
const SCLTIMEOUT: u32 = 1 << 25;

/// MSTCTL (table 616) and SLVCTL (table 619).
const CONTINUE: u32 = 1;
const START: u32 = 1 << 1;
const STOP: u32 = 1 << 2;
const NACK: u32 = 1 << 1;

const SDA: &str = "PIO0_29";
const SCL: &str = "PIO0_30";
const DIGIMODE: u32 = 1 << 8;

/// The control byte of address 0x50 for a write.
const WRITE: u32 = 0xA0;
const READ: u32 = 0xA1;

fn us(count: u64) -> Time {
    Time::from_us(count)
}

/// A chip whose Flexcomm 0 is an I2C, on a bus with pull-ups, and the test
/// bench's drivers of the lines.
struct Bus {
    b: Bench,
    scl: DriverId,
    sda: DriverId,
}

impl Deref for Bus {
    type Target = Bench;

    fn deref(&self) -> &Bench {
        &self.b
    }
}

impl DerefMut for Bus {
    fn deref_mut(&mut self) -> &mut Bench {
        &mut self.b
    }
}

/// Flexcomm 0 with its clocks, from the 12 MHz FRO, and the function selected.
fn selected() -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    b.write(FCCLKSEL0, 2);
    b.write(PSELID, 3);
    b
}

/// An I2C with `cfg` in CFG, whose unit of time is 1 us, and whose SCL is low
/// for 5 us and high for 5 us.
fn i2c(cfg: u32) -> Bus {
    on_pins(selected(), cfg, [(29, SDA), (30, SCL)])
}

/// The same for the interface of `b`, on two pins, for SDA and SCL.
fn on_pins(mut b: Bench, cfg: u32, pins: [(u32, &str); 2]) -> Bus {
    let [sda, scl] = pins.map(|(pin, pad)| {
        let pull = b.driver_add(pad);
        b.drive(pull, Drive::PullUp);
        b.write(0x4000_1000 + 4 * pin, DIGIMODE | 1);
        b.driver_add(pad)
    });
    b.write(CLKDIV, 11);
    b.write(MSTTIME, 0x33);
    b.write(CFG, cfg);
    b.wait(us(20)).unwrap();
    Bus { b, scl, sda }
}

/// A slave at address 0x50.
fn slave() -> Bus {
    let mut bus = i2c(SLVEN);
    bus.write(SLVADR0, WRITE);
    bus
}

impl Bus {
    /// STAT without SLVNOTSTR, for tests of the master.
    fn stat(&mut self) -> u32 {
        self.read(STAT) & !SLVNOTSTR
    }

    /// Write a register, which ends in a finding.
    fn fails(&mut self, register: u32, value: u32) {
        assert!(self.b.0.write(register, Size::Word, value).is_err());
    }

    /// Have the test bench pull a line low, or let it go.
    fn scl_set(&mut self, high: bool) {
        let scl = self.scl;
        self.drive(scl, if high { Drive::HighZ } else { Drive::Low });
    }

    fn sda_set(&mut self, high: bool) {
        let sda = self.sda;
        self.drive(sda, if high { Drive::HighZ } else { Drive::Low });
    }

    /// Run until `pad` is at `level`.
    fn until(&mut self, pad: &str, level: Level) {
        for _ in 0..10_000 {
            if self.level(pad) == level {
                return;
            }
            self.wait(Time::from_ns(100)).unwrap();
        }
        panic!("{pad} does not become {level:?}");
    }

    // The test bench as a slave.

    /// Answer the clock that comes with SDA `high`, and let go of it once SCL
    /// falls again. Whether SDA was high in that clock.
    fn answer(&mut self, high: bool) -> bool {
        self.sda_set(high);
        self.until(SCL, High);
        self.wait(us(1)).unwrap();
        let seen = self.level(SDA) == High;
        self.until(SCL, Low);
        self.sda_set(true);
        seen
    }

    /// Take in a byte from the master, once SCL is low.
    fn byte_taken(&mut self) -> u32 {
        self.until(SCL, Low);
        (0..8).fold(0, |byte, _| byte << 1 | u32::from(self.answer(true)))
    }

    /// Have the master start with the control byte `address`, and acknowledge
    /// it.
    fn addressed(&mut self, address: u32) {
        self.write(MSTDAT, address);
        self.write(MSTCTL, START);
        self.until(SDA, Low);
        assert_eq!(self.byte_taken(), address);
        self.answer(false);
    }

    // The test bench as a master.

    fn start(&mut self) {
        self.sda_set(true);
        self.wait(us(2)).unwrap();
        self.scl_set(true);
        self.until(SCL, High);
        self.wait(us(5)).unwrap();
        self.sda_set(false);
        self.wait(us(5)).unwrap();
        self.scl_set(false);
    }

    fn stop(&mut self) {
        self.wait(us(2)).unwrap();
        self.sda_set(false);
        self.wait(us(3)).unwrap();
        self.scl_set(true);
        self.until(SCL, High);
        self.wait(us(5)).unwrap();
        self.sda_set(true);
        self.wait(us(5)).unwrap();
    }

    /// Have SDA be `high` and let SCL go, for as long as the slave holds it.
    fn bit_begin(&mut self, high: bool) {
        self.wait(us(2)).unwrap();
        self.sda_set(high);
        self.wait(us(3)).unwrap();
        self.scl_set(true);
    }

    /// Wait for SCL to rise, and pull it low after its high time. Whether SDA
    /// was high.
    fn bit_end(&mut self) -> bool {
        self.until(SCL, High);
        self.wait(us(5)).unwrap();
        let seen = self.level(SDA) == High;
        self.scl_set(false);
        seen
    }

    fn bit(&mut self, high: bool) -> bool {
        self.bit_begin(high);
        self.bit_end()
    }

    /// Send a byte, up to its last fall of SCL.
    fn byte_put(&mut self, byte: u32) {
        for n in (0..8).rev() {
            self.bit(byte >> n & 1 != 0);
        }
        self.wait(us(1)).unwrap();
    }

    /// Send a byte to the slave, have the program write `command` to SLVCTL,
    /// and give the clock of the acknowledge. Whether it is one.
    fn byte_given(&mut self, byte: u32, command: u32) -> bool {
        self.byte_put(byte);
        assert_ne!(self.read(STAT) & SLVPENDING, 0);
        self.write(SLVCTL, command);
        !self.bit(true)
    }

    /// Take a byte from the slave, and acknowledge it or not.
    fn byte_got(&mut self, acknowledge: bool) -> u32 {
        let byte = (0..8).fold(0, |byte, _| byte << 1 | u32::from(self.bit(true)));
        self.bit(!acknowledge);
        self.wait(us(1)).unwrap();
        byte
    }
}

/// The changes of `pad` from `start` on, each with the microseconds from
/// `start` to it.
fn changes(b: &Bench, pad: &str, start: Time) -> Vec<(u64, Level)> {
    let net = b.0.pad(pad).unwrap();
    let changes = b.0.sim.nets().changes_in(net, start..);
    changes
        .map(|change| {
            let after = (change.time - start).as_ps();
            // The bench acts between the ticks of the function clock.
            assert!((after + 200_000) % 1_000_000 < 400_000, "{pad} changes {after} ps on");
            ((after + 200_000) / 1_000_000, change.to)
        })
        .collect()
}

/// When `pad` last became low.
fn fall_of(b: &Bench, pad: &str) -> Time {
    let net = b.0.pad(pad).unwrap();
    let mut changes = b.0.sim.nets().changes_in(net, Time::ZERO..);
    changes.rfind(|change| change.to == Low).expect("the line was low").time
}

/// Table 606, and table 617 for MSTTIME, for which the first has 0.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = selected();
    for (register, value) in [
        (CFG, 0),
        (STAT, 0x801),
        (INTENSET, 0),
        (TIMEOUT, 0xFFFF),
        (CLKDIV, 0),
        (INTSTAT, 0),
        (MSTCTL, 0),
        (MSTTIME, 0x77),
        (MSTDAT, 0),
        (SLVCTL, 0),
        (SLVDAT, 0),
        (SLVADR0, 1),
        (SLVADR1, 1),
        (SLVADR0 + 8, 1),
        (SLVADR3, 1),
        (SLVQUAL0, 0),
        (PID, 0xE030_1300),
    ] {
        assert_eq!(b.read(register), value, "{register:#x}");
    }
}

/// Section 32.4.1.1 and table 617: "This corresponds to the parameter tLOW", as
/// tHD;STA does to the high time. SDA changes a unit after SCL falls, for which
/// the manual gives no time.
#[test]
fn a_master_sends_a_start_and_an_address() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    assert_eq!(bus.stat() & MSTPENDING, 0);
    bus.wait(us(1)).unwrap();
    let start = fall_of(&bus, SDA);
    let sda = bus.sda;
    let half = Time::from_ns(500);
    bus.drive_at(sda, vec![(start + us(85) + half, Drive::Low), (start + us(96), Drive::HighZ)]);
    bus.b.0.advance_to(start + us(95) - half).unwrap();
    assert_eq!(bus.stat() & MSTPENDING, 0);
    bus.wait(us(1)).unwrap();
    assert_eq!(bus.stat(), TRANSMIT);
    // The master stretches SCL for as long as the program needs.
    bus.wait(us(50)).unwrap();
    let mut clocks = vec![(5, Low)];
    clocks.extend((1..=9).flat_map(|n| [(10 * n, High), (10 * n + 5, Low)]));
    assert_eq!(changes(&bus, SCL, start), clocks);
    let bits = [(0, Low), (6, High), (16, Low), (26, High), (36, Low), (96, High)];
    assert_eq!(changes(&bus, SDA, start), bits);
    assert_eq!(bus.findings(), []);
}

/// Section 32.4.1.1, steps 4 to 7. Table 617: "tSU;STO and tHD;STA have the
/// same values" as the high time.
#[test]
fn a_master_writes_data_and_stops() {
    let mut bus = i2c(MSTEN);
    bus.addressed(WRITE);
    assert_eq!(bus.stat(), TRANSMIT);
    for byte in [0xDD, 0x01] {
        bus.write(MSTDAT, byte);
        bus.write(MSTCTL, CONTINUE);
        assert_eq!(bus.stat() & MSTPENDING, 0);
        assert_eq!(bus.byte_taken(), byte);
        bus.answer(false);
        assert_eq!(bus.stat(), TRANSMIT);
    }
    bus.wait(us(20)).unwrap();
    let start = bus.0.now();
    bus.write(MSTCTL, STOP);
    bus.wait(us(5)).unwrap();
    assert_eq!(bus.stat() & MSTPENDING, 0);
    bus.wait(us(2)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    assert_eq!(changes(&bus, SDA, start), [(0, Low), (6, High)]);
    assert_eq!(changes(&bus, SCL, start), [(1, High)]);
    assert_eq!(bus.findings(), []);
}

/// Table 609: "Received data is available. Address plus read was previously
/// sent and acknowledged by slave". Table 616: a stop is "preceded by a NACK to
/// the slave if the master is receiving data".
#[test]
fn a_master_acknowledges_what_it_reads_but_for_the_last_byte() {
    let mut bus = i2c(MSTEN);
    bus.addressed(READ);
    for (byte, command) in [(0xC5, CONTINUE), (0x3A, CONTINUE), (0x81, STOP)] {
        assert_eq!(bus.stat() & MSTPENDING, 0);
        for n in (0..8).rev() {
            assert_eq!(bus.stat() & MSTPENDING, 0);
            bus.answer(byte >> n & 1 != 0);
        }
        assert_eq!(bus.stat(), RECEIVE);
        assert_eq!(bus.read(MSTDAT), byte);
        bus.write(MSTCTL, command);
        let is_nack = bus.answer(true);
        assert_eq!(is_nack, command == STOP);
    }
    bus.until(SCL, High);
    assert_eq!(bus.level(SDA), Low);
    bus.wait(us(6)).unwrap();
    assert_eq!((bus.level(SDA), bus.stat()), (High, MSTPENDING));
    assert_eq!(bus.findings(), []);
}

/// Tables 608 and 609: "Send a stop or repeated start."
#[test]
fn a_nack_of_an_address_or_of_data_has_a_state_of_its_own() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTDAT, READ);
    bus.write(MSTCTL, START);
    bus.byte_taken();
    bus.answer(true);
    assert_eq!(bus.stat(), ADDRESS_NACKED);
    assert!(bus.refusal(MSTCTL, CONTINUE).contains("MSTSTATE"));

    let mut bus = i2c(MSTEN);
    bus.addressed(WRITE);
    bus.write(MSTDAT, 0x12);
    bus.write(MSTCTL, CONTINUE);
    bus.byte_taken();
    bus.answer(true);
    assert_eq!(bus.stat(), DATA_NACKED);
    bus.write(MSTCTL, STOP);
    bus.wait(us(20)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    assert_eq!(bus.level(SDA), High);
}

/// Table 616 and table 617: tSU;STA is "also controlled by MSTSCLLOW". It is
/// made longer than the high time here.
#[test]
fn a_repeated_start_has_the_low_time_to_set_up() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTTIME, 0x16);
    bus.addressed(WRITE);
    bus.wait(us(20)).unwrap();
    let start = bus.0.now();
    bus.write(MSTDAT, READ);
    bus.write(MSTCTL, START);
    bus.until(SCL, High);
    bus.until(SDA, Low);
    assert_eq!(bus.byte_taken(), READ);
    bus.answer(false);
    bus.answer(true);
    // SCL rises a unit after SDA was let go, and is high for 8 us and for the
    // hold time of 3 us.
    assert_eq!(changes(&bus, SCL, start)[..3], [(1, High), (12, Low), (20, High)]);
    assert_eq!(changes(&bus, SDA, start)[..2], [(9, Low), (13, High)]);
    assert_eq!(bus.findings(), []);
}

/// Table 616: STOP and START in the state to receive. That a repeated start
/// comes after a NACK too is what the I2C-bus specification needs.
#[test]
fn a_repeated_start_after_a_read_comes_after_a_nack() {
    let mut bus = i2c(MSTEN);
    bus.addressed(READ);
    (0..8).for_each(|_| assert!(bus.answer(true)));
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    assert!(bus.answer(true));
    bus.until(SCL, High);
    bus.until(SDA, Low);
    assert_eq!(bus.level(SCL), High);
    assert_eq!(bus.byte_taken(), WRITE);
}

/// Section 32.7.2.1 and table 626: 400 kHz of 24 MHz with a DIVVAL of 14 and
/// both multipliers 2.
#[test]
fn the_rate_is_that_of_the_manuals_table() {
    let mut b = selected();
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
    b.write(FROHFDIV, 3);
    b.write(FCCLKSEL0, 3);
    let mut bus = on_pins(b, MSTEN, [(29, SDA), (30, SCL)]);
    bus.write(CLKDIV, 14);
    bus.write(MSTTIME, 0);
    let start = bus.0.now();
    bus.addressed(WRITE);
    let net = bus.0.pad(SCL).unwrap();
    let nets = bus.0.sim.nets();
    let rises: Vec<_> = nets
        .changes_in(net, start..)
        .filter(|edge| edge.to == High)
        .map(|edge| edge.time)
        .collect();
    let period = (rises[8] - rises[0]).as_ps() / 8;
    assert!(period.abs_diff(2_500_000) < 100, "{period} ps");
    assert_eq!(bus.findings(), []);
}

/// Section 32.2: "Fast-mode Plus, up to 1 Mbits/s".
#[test]
fn an_scl_above_1_mhz_is_a_finding() {
    let mut bus = i2c(MSTEN);
    bus.write(CLKDIV, 2);
    bus.write(MSTTIME, 0);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.wait(us(5)).unwrap();
    assert_eq!(bus.findings(), []);

    let mut bus = i2c(MSTEN);
    bus.write(CLKDIV, 1);
    bus.write(MSTTIME, 0x10);
    bus.write(MSTDAT, WRITE);
    bus.fails(MSTCTL, START);
    assert_eq!(bus.findings(), [(FindingKind::SpeedGrade, "an SCL of an I2C above 1 MHz")]);
}

/// Table 617: "Other devices on the bus could lengthen this time." Section
/// 32.7.2: the master "monitors the line to make sure it actually did go high".
#[test]
fn a_slave_can_stretch_scl() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.until(SCL, Low);
    let start = bus.0.now();
    bus.scl_set(false);
    bus.wait(us(40)).unwrap();
    bus.scl_set(true);
    bus.wait(us(12)).unwrap();
    let after: Vec<_> = changes(&bus, SCL, start + us(1));
    assert_eq!(after, [(39, High), (44, Low), (49, High)]);
}

/// Table 617: "Other masters in a multi-master system could shorten this time."
#[test]
fn another_master_can_shorten_the_high_time() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.until(SCL, Low);
    bus.until(SCL, High);
    bus.wait(us(2)).unwrap();
    let start = bus.0.now();
    bus.scl_set(false);
    bus.wait(us(1)).unwrap();
    bus.scl_set(true);
    bus.wait(us(5)).unwrap();
    // Low for the 5 us of this master, from when the other one pulled it low.
    assert_eq!(changes(&bus, SCL, start), [(0, Low), (5, High)]);
}

/// Table 616: "A start will be generated on the I2C bus at the next allowed
/// time." Table 617: tBUF has the value of the low time.
#[test]
fn a_start_waits_until_the_bus_was_free_for_the_low_time() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTTIME, 0x16);
    bus.start();
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.byte_put(0x42);
    bus.bit(true);
    assert_eq!(bus.stat(), 0);
    bus.wait(us(2)).unwrap();
    bus.sda_set(false);
    bus.scl_set(true);
    bus.wait(us(5)).unwrap();
    let start = bus.0.now();
    bus.sda_set(true);
    bus.wait(us(15)).unwrap();
    assert_eq!(changes(&bus, SDA, start)[..2], [(0, High), (8, Low)]);
    assert_eq!(bus.byte_taken(), WRITE);
}

/// Table 608: "the master function has already stopped driving the bus and gone
/// to an idle state", and the flag "is also cleared automatically a 1 is
/// written to MSTCONTINUE".
#[test]
fn a_master_that_sends_a_1_where_another_sends_a_0_loses_the_bus() {
    for clear in [(STAT, MSTARBLOSS), (MSTCTL, CONTINUE)] {
        let mut bus = i2c(MSTEN);
        bus.write(INTENSET, MSTARBLOSS);
        bus.write(MSTDAT, WRITE);
        bus.write(MSTCTL, START);
        bus.until(SCL, Low);
        bus.scl_set(false);
        assert!(bus.bit(true));
        assert_eq!(bus.stat(), 0);
        bus.bit(false);
        assert_eq!(bus.stat(), 0);
        bus.bit(false);
        assert_eq!(bus.stat(), MSTPENDING | MSTARBLOSS);
        assert_eq!(bus.read(INTSTAT), MSTARBLOSS);
        // It does not drive the lines.
        bus.scl_set(true);
        bus.sda_set(true);
        bus.wait(us(1)).unwrap();
        assert_eq!((bus.level(SCL), bus.level(SDA)), (High, High));
        bus.write(clear.0, clear.1);
        assert_eq!(bus.stat(), MSTPENDING);
        assert_eq!(bus.read(INTSTAT), 0);
    }
}

/// Table 608: "A start or stop was detected at a time when it is not allowed by
/// the I2C specification."
#[test]
fn a_start_or_stop_in_a_bit_is_an_error() {
    for clear in [(STAT, MSTSTSTPERR), (MSTCTL, CONTINUE)] {
        let mut bus = i2c(MSTEN);
        bus.write(MSTDAT, WRITE);
        bus.write(MSTCTL, START);
        bus.until(SCL, Low);
        bus.until(SCL, High);
        bus.wait(us(2)).unwrap();
        bus.sda_set(false);
        bus.wait(us(1)).unwrap();
        assert_eq!(bus.stat(), MSTPENDING | MSTSTSTPERR);
        assert_eq!(bus.level(SCL), High);
        bus.write(clear.0, clear.1);
        assert_eq!(bus.stat(), MSTPENDING);
    }
}

/// Table 607: "When disabled, configurations settings for the master function
/// are not changed, but the master function is internally reset."
#[test]
fn turning_the_master_off_lets_go_of_the_bus() {
    let mut bus = i2c(MSTEN);
    bus.addressed(WRITE);
    assert_eq!((bus.level(SCL), bus.stat()), (Low, TRANSMIT));
    bus.write(CFG, 0);
    assert_eq!(bus.stat(), MSTPENDING);
    assert_eq!((bus.read(MSTTIME), bus.read(CLKDIV)), (0x33, 11));
    bus.wait(us(1)).unwrap();
    assert_eq!(bus.level(SCL), High);
    // There was no stop.
    bus.write(CFG, MSTEN);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.level(SCL), High);
    bus.sda_set(false);
    bus.wait(us(1)).unwrap();
    bus.sda_set(true);
    bus.wait(us(1)).unwrap();
    bus.until(SDA, Low);
    assert_eq!(bus.byte_taken(), WRITE);
}

/// Table 607: the reset is one also if the function is on again at once.
#[test]
fn turning_the_i2c_off_and_on_at_once_resets_it() {
    let mut bus = i2c(MSTEN);
    bus.write(MSTDAT, 0);
    bus.write(MSTCTL, START);
    bus.until(SCL, Low);
    bus.write(CFG, 0);
    bus.write(CFG, MSTEN);
    bus.wait(us(100)).unwrap();
    assert_eq!((bus.level(SCL), bus.level(SDA), bus.stat()), (High, High, MSTPENDING));

    let mut bus = slave();
    bus.start();
    bus.byte_put(WRITE);
    bus.write(CFG, 0);
    bus.write(CFG, SLVEN);
    bus.scl_set(true);
    bus.wait(us(5)).unwrap();
    assert_eq!((bus.level(SCL), bus.read(STAT)), (High, SLVNOTSTR | MSTPENDING));
    // It waits for a start.
    bus.byte_put(WRITE);
    assert_eq!(bus.read(STAT) & SLVPENDING, 0);
}

/// Section 32.4.2.1 and section 32.7.2.2.2: SCL is stretched "after an address
/// is received that complies with at least one slave address" and "after each
/// data byte received".
#[test]
fn a_slave_receives_bytes() {
    let mut bus = slave();
    bus.write(INTENSET, SLVPENDING | SLVDESEL);
    bus.start();
    assert_eq!(bus.read(STAT), SLVNOTSTR | MSTPENDING);
    bus.byte_put(WRITE);
    assert_eq!(bus.read(STAT), SLVPENDING | MSTPENDING);
    assert_eq!(bus.read(INTSTAT), SLVPENDING);
    assert_eq!(bus.read(SLVDAT), WRITE);
    // The acknowledge waits for the program.
    bus.bit_begin(true);
    bus.wait(us(50)).unwrap();
    assert_eq!((bus.level(SCL), bus.level(SDA)), (Low, High));
    let start = bus.0.now();
    bus.write(SLVCTL, CONTINUE);
    assert_eq!(bus.read(INTSTAT), 0);
    assert!(!bus.bit_end());
    // "Inserting one clock time of CLKDIV" (section 32.7.2.1).
    assert_eq!(changes(&bus, SDA, start), [(0, Low)]);
    assert_eq!(changes(&bus, SCL, start), [(1, High), (6, Low)]);
    bus.wait(us(1)).unwrap();
    assert_eq!(bus.read(STAT), SLVNOTSTR | SLVSEL | MSTPENDING);

    for (byte, command) in [(0x9C, CONTINUE), (0x35, NACK)] {
        assert_eq!(bus.byte_given(byte, command), command == CONTINUE);
        assert_eq!(bus.read(SLVDAT), byte);
        // "SLVSEL is not cleared if software NACKs data."
        assert_eq!(bus.read(STAT), SLV_RX | SLVNOTSTR | SLVSEL | MSTPENDING);
    }
    bus.stop();
    assert_eq!(bus.read(STAT), SLV_RX | SLVNOTSTR | SLVDESEL | MSTPENDING);
    assert_eq!(bus.read(INTSTAT), SLVDESEL);
    bus.write(STAT, SLVDESEL);
    assert_eq!(bus.read(INTSTAT), 0);
    assert_eq!(bus.findings(), []);
}

/// Section 32.4.2.2 and section 32.7.2.2.2: "after each data byte is sent and
/// the matching acknowledge is received from the master". Table 608: SLVSEL is
/// cleared "when the master NACKs slave data".
#[test]
fn a_slave_transmits_bytes_until_the_master_does_not_acknowledge() {
    let mut bus = slave();
    bus.start();
    assert!(bus.byte_given(READ, CONTINUE));
    for (byte, acknowledge) in [(0x5A, true), (0xE1, false)] {
        bus.wait(us(1)).unwrap();
        assert_eq!(bus.read(STAT), SLVPENDING | SLV_TX | SLVSEL | MSTPENDING);
        bus.write(SLVDAT, byte);
        bus.write(SLVCTL, CONTINUE);
        assert_eq!(bus.byte_got(acknowledge), byte);
    }
    assert_eq!(bus.read(STAT), SLV_TX | SLVNOTSTR | SLVDESEL | MSTPENDING);
    bus.stop();
    assert_eq!(bus.findings(), []);
}

/// Table 608: SLVSEL "is cleared when another address cycle presents an address
/// that does not match an enabled address".
#[test]
fn a_repeated_start_with_another_address_deselects_the_slave() {
    let mut bus = slave();
    bus.start();
    assert!(bus.byte_given(WRITE, CONTINUE));
    bus.start();
    assert_ne!(bus.read(STAT) & SLVSEL, 0);
    bus.byte_put(0x42);
    assert_eq!(bus.read(STAT), SLVNOTSTR | SLVDESEL | MSTPENDING);
    // No one acknowledges it, nor what follows.
    assert!(bus.bit(true));
    bus.byte_put(0x42);
    assert!(bus.bit(true));
}

/// Bit 3 of both control registers, and the channels of the requests of
/// Flexcomm 0 (table 415).
const DMA: u32 = 1 << 3;
const SLAVE_CHANNEL: u32 = 4;
const MASTER_CHANNEL: u32 = 5;

/// Table 616, MSTDMA, and section 32.7.7.1: "DMA transfers data and eventually
/// completes the transfer. Software causes a stop". Section 21.5.1: "The
/// MSTPENDING flag is not set when the DMA is handling an event."
#[test]
fn the_dma_transmits_for_a_master() {
    let mut bus = i2c(MSTEN);
    bus.dma_on();
    bus.write(INTENSET, MSTPENDING);
    bus.write(FROM, 0x33_2211);
    bus.addressed(WRITE);
    assert_eq!((bus.stat(), bus.read(INTSTAT)), (TRANSMIT, MSTPENDING));
    bus.requests_serve(MASTER_CHANNEL, [FROM + 2, MSTDAT], BYTES | SRCINC, 3);
    bus.wait(us(5)).unwrap();
    assert_eq!(bus.transfers_left(MASTER_CHANNEL), 3);
    bus.write(MSTCTL, DMA);
    assert_eq!(bus.read(MSTCTL), DMA);
    for byte in [0x11, 0x22, 0x33] {
        assert_eq!(bus.byte_taken(), byte);
        bus.answer(false);
        assert_eq!(bus.read(INTSTAT), 0);
    }
    assert_eq!(bus.read(DMA0 + INTA), 1 << MASTER_CHANNEL);
    // The state shows, and is pending once the DMA has no part in it.
    assert_eq!(bus.stat(), TRANSMIT & !MSTPENDING);
    bus.write(MSTCTL, 0);
    assert_eq!(bus.stat(), TRANSMIT);
    bus.write(MSTCTL, STOP);
    bus.wait(us(20)).unwrap();
    assert_eq!((bus.stat(), bus.level(SDA)), (MSTPENDING, High));
    assert_eq!(bus.findings(), []);
}

/// Section 32.7.7: "A received NACK (from a slave in master mode [...]) will
/// cause DMA to stop and an interrupt to be generated."
#[test]
fn a_nack_stops_the_dma_of_a_master() {
    let mut bus = i2c(MSTEN);
    bus.dma_on();
    bus.write(INTENSET, MSTPENDING);
    bus.addressed(WRITE);
    bus.requests_serve(MASTER_CHANNEL, [FROM + 2, MSTDAT], BYTES | SRCINC, 3);
    bus.write(MSTCTL, DMA);
    bus.byte_taken();
    bus.answer(true);
    bus.wait(us(20)).unwrap();
    assert_eq!((bus.stat(), bus.read(INTSTAT)), (DATA_NACKED, MSTPENDING));
    assert_eq!(bus.transfers_left(MASTER_CHANNEL), 2);
}

/// Table 616: with MSTDMA "the acknowledge is generated automatically", and it
/// may be set as the master starts. It "would be cleared by software
/// potentially at the same time as setting" MSTSTOP (section 32.6.9).
#[test]
fn the_dma_receives_for_a_master() {
    let mut bus = i2c(MSTEN);
    bus.dma_on();
    bus.write(TO, 0);
    bus.requests_serve(MASTER_CHANNEL, [MSTDAT, TO + 1], BYTES | DSTINC, 2);
    bus.write(MSTDAT, READ);
    bus.write(MSTCTL, START | DMA);
    bus.until(SDA, Low);
    assert_eq!(bus.byte_taken(), READ);
    bus.answer(false);
    for byte in [0xC5, 0x3A, 0x81] {
        (0..8).rev().for_each(|n| _ = bus.answer(byte >> n & 1 != 0));
        if byte != 0x81 {
            assert!(!bus.answer(true), "a NACK of {byte:#x}");
        }
    }
    // The last byte is the program's.
    bus.wait(us(20)).unwrap();
    assert_eq!((bus.read(TO), bus.stat()), (0x3AC5, RECEIVE & !MSTPENDING));
    bus.write(MSTCTL, 0);
    assert_eq!((bus.stat(), bus.read(MSTDAT)), (RECEIVE, 0x81));
    bus.write(MSTCTL, STOP);
    assert!(bus.answer(true));
    assert_eq!(bus.findings(), []);
}

/// Table 619, SLVDMA, and section 32.7.7.4: "DMA completes. Software sets
/// SLVNACK prior to receiving the final data byte."
#[test]
fn the_dma_receives_for_a_slave() {
    let mut bus = slave();
    bus.dma_on();
    bus.write(TO, 0);
    bus.requests_serve(SLAVE_CHANNEL, [SLVDAT, TO + 1], BYTES | DSTINC, 2);
    bus.start();
    assert!(bus.byte_given(WRITE, CONTINUE | DMA));
    assert_eq!(bus.read(SLVCTL), DMA);
    for byte in [0x9C, 0x47] {
        bus.byte_put(byte);
        assert_eq!(bus.read(STAT) & SLVPENDING, 0);
        assert!(!bus.bit(true), "a NACK of {byte:#x}");
    }
    assert_eq!((bus.read(TO), bus.read(DMA0 + INTA)), (0x479C, 1 << SLAVE_CHANNEL));
    bus.write(SLVCTL, 0);
    assert!(!bus.byte_given(0x12, NACK));
    assert_eq!(bus.read(SLVDAT), 0x12);
    bus.stop();
    assert_eq!(bus.findings(), []);
}

/// Section 32.7.7.3, and section 32.7.7: a NACK "from a master in slave mode"
/// stops the DMA.
#[test]
fn the_dma_transmits_for_a_slave_until_a_nack() {
    let mut bus = slave();
    bus.dma_on();
    bus.write(FROM, 0x33_E15A);
    bus.requests_serve(SLAVE_CHANNEL, [FROM + 2, SLVDAT], BYTES | SRCINC, 3);
    bus.start();
    assert!(bus.byte_given(READ, CONTINUE | DMA));
    for (byte, acknowledge) in [(0x5A, true), (0xE1, false)] {
        bus.wait(us(1)).unwrap();
        assert_eq!(bus.byte_got(acknowledge), byte);
    }
    assert_eq!(bus.read(STAT), SLV_TX | SLVNOTSTR | SLVDESEL | MSTPENDING);
    assert_eq!(bus.transfers_left(SLAVE_CHANNEL), 1);
    bus.stop();
    assert_eq!(bus.findings(), []);
}

/// Section 32.7.7: "A repeated start sensed on the bus will similarly cause DMA
/// to stop and an interrupt to be generated." Table 619: "SLVDMA can be cleared
/// at any time".
#[test]
fn only_the_data_of_a_slave_is_for_the_dma() {
    let mut bus = slave();
    bus.start();
    assert!(bus.byte_given(WRITE, CONTINUE | DMA));
    // The DMA has no channel that would take it.
    bus.byte_put(0x9C);
    assert_eq!(bus.read(STAT) & (SLVPENDING | SLV_RX), SLV_RX);
    bus.write(SLVCTL, 0);
    assert_eq!(bus.read(STAT) & (SLVPENDING | SLV_RX), SLVPENDING | SLV_RX);
    bus.write(SLVCTL, CONTINUE | DMA);
    assert!(!bus.bit(true));
    bus.start();
    bus.byte_put(READ);
    assert_eq!(bus.read(STAT) & (SLVPENDING | SLV_RX | SLV_TX), SLVPENDING);
}

/// SLVCTL (table 619) and SLVADR0 (table 621).
const AUTOACK: u32 = 1 << 8;
const AUTOMATCHREAD: u32 = 1 << 9;
const AUTONACK: u32 = 1 << 15;

/// Table 627. For the case of the acknowledge it has an interrupt of SLVPENDING
/// too, where table 619 has the header "ACKed immediately; this is used with
/// DMA to allow processing of the data without intervention". Here there is
/// none for the address.
#[test]
fn the_automatic_operation_acknowledges_the_expected_direction() {
    for (nack, control, header, pending, acknowledged) in [
        (0, 0, WRITE, true, false),
        (0, AUTOACK, READ, true, false),
        (0, AUTOACK | AUTOMATCHREAD, WRITE, true, false),
        (0, AUTOACK, WRITE, false, true),
        (AUTONACK, AUTOACK, WRITE, false, true),
        (AUTONACK, AUTOACK | AUTOMATCHREAD, READ, false, true),
        (AUTONACK, 0, WRITE, false, false),
        (AUTONACK, AUTOMATCHREAD, READ, false, false),
        (AUTONACK, AUTOACK, READ, false, false),
    ] {
        let case = format!("{nack:#x}, {control:#x}, {header:#x}");
        let mut bus = i2c(SLVEN);
        bus.write(SLVADR0, WRITE | nack);
        bus.write(SLVCTL, control);
        bus.start();
        bus.byte_put(header);
        assert_eq!(bus.read(STAT) & SLVPENDING != 0, pending, "{case}");
        // A pending slave stretches SCL, and has not answered.
        if !pending {
            assert_eq!(!bus.bit(true), acknowledged, "{case}");
        }
        let after = if acknowledged { control & !AUTOACK | DMA } else { control };
        assert_eq!(bus.read(SLVCTL), after, "{case}");
        assert_eq!(bus.read(STAT) & SLVSEL != 0, acknowledged, "{case}");
    }
}

/// Section 32.7.8: automatic operation is "to be used primarily in conjunction
/// with slave DMA".
#[test]
fn a_slave_receives_by_dma_without_the_program() {
    let mut bus = slave();
    bus.dma_on();
    bus.write(TO, 0);
    bus.requests_serve(SLAVE_CHANNEL, [SLVDAT, TO + 1], BYTES | DSTINC, 2);
    bus.write(SLVCTL, AUTOACK);
    bus.start();
    for byte in [WRITE, 0x9C, 0x47] {
        bus.byte_put(byte);
        assert!(!bus.bit(true), "a NACK of {byte:#x}");
    }
    bus.stop();
    assert_eq!(bus.read(TO), 0x479C);
    assert_eq!(bus.findings(), []);
}

/// Table 621: with AUTONACK "All incoming addresses are ignored (NACKed),
/// unless AUTOACK is set, it matches SLVADR0", where section 32.7.8 has its
/// cases only for "an address matching SLVADR0". Table 619 has AUTOACK for
/// SLVADR0 alone.
#[test]
fn the_automatic_operation_covers_the_other_addresses() {
    let mut bus = slave();
    bus.write(SLVADR1, 0x30 << 1);
    bus.write(SLVCTL, AUTOACK);
    assert_eq!(matched(&mut bus, 0x30), Some(1));
    bus.write(SLVADR0, WRITE | AUTONACK);
    assert_eq!(matched(&mut bus, 0x30), None);
}

/// Table 608: "when slave software decides to NACK a matched address".
#[test]
fn a_slave_can_refuse_its_address() {
    let mut bus = slave();
    bus.start();
    assert!(!bus.byte_given(WRITE, NACK));
    assert_eq!(bus.read(STAT), SLVNOTSTR | MSTPENDING);
    bus.byte_put(0x12);
    assert_eq!(bus.read(STAT), SLVNOTSTR | MSTPENDING);
}

/// Whether, and with which number in SLVIDX, a slave takes `address`.
fn matched(bus: &mut Bus, address: u32) -> Option<u32> {
    bus.start();
    bus.byte_put(address << 1);
    let stat = bus.read(STAT);
    let index = (stat & SLVPENDING != 0).then(|| {
        bus.write(SLVCTL, NACK);
        stat >> SLVIDX_AT & 3
    });
    bus.bit(true);
    bus.stop();
    index
}

/// Tables 608, 621 and 622.
#[test]
fn a_slave_has_four_addresses() {
    let mut bus = i2c(SLVEN);
    for (n, address) in [0x10, 0x23, 0, 0x7F].into_iter().enumerate() {
        assert_eq!(matched(&mut bus, address), None);
        bus.write(SLVADR0 + 4 * n as u32, address << 1);
        assert_eq!(matched(&mut bus, address), Some(n as u32));
    }
    assert_eq!(matched(&mut bus, 0x11), None);
}

/// Table 623.
#[test]
fn a_qualifier_widens_the_first_address() {
    let mut bus = i2c(SLVEN);
    bus.write(SLVADR0, 0x50 << 1);
    bus.write(SLVADR1, 0x30 << 1);
    // "Any bit in this field which is set to 1 will cause an automatic match of
    // the corresponding bit".
    bus.write(SLVQUAL0, 0x05 << 1);
    for (address, index) in
        [(0x50, Some(0)), (0x51, Some(0)), (0x55, Some(0)), (0x52, None), (0x30, Some(1))]
    {
        assert_eq!(matched(&mut bus, address), index, "{address:#x}");
    }
    assert_eq!(matched(&mut bus, 0x31), None);
    // "SLVADR0[7:1] <= received address <= SLVQUAL0[7:1]".
    bus.write(SLVQUAL0, 0x52 << 1 | 1);
    for (address, index) in
        [(0x4F, None), (0x50, Some(0)), (0x51, Some(0)), (0x52, Some(0)), (0x53, None)]
    {
        assert_eq!(matched(&mut bus, address), index, "{address:#x}");
    }
    // "A value of 0 causes the address in SLVADR0 to be used as-is".
    bus.write(SLVQUAL0, 1);
    assert_eq!(matched(&mut bus, 0x50), Some(0));
    assert_eq!(matched(&mut bus, 0x51), None);
}

/// Section 32.2: "No chip clocks are required in order to receive and compare
/// an address as a slave". Section 32.7.2.1: to answer it takes "one clock time
/// of CLKDIV".
#[test]
fn a_slave_without_a_clock_matches_its_address() {
    let mut bus = slave();
    bus.write(FCCLKSEL0, 7);
    bus.start();
    bus.byte_put(WRITE);
    assert_eq!(bus.read(STAT), SLVPENDING | MSTPENDING);
    assert_eq!(bus.findings(), []);
    bus.fails(SLVCTL, CONTINUE);
    assert_eq!(bus.findings(), [(FindingKind::ClockStopped, "I2C0")]);
}

/// Table 607: "the slave function is internally reset".
#[test]
fn turning_the_slave_off_lets_go_of_the_bus() {
    let mut bus = slave();
    bus.start();
    bus.byte_put(WRITE);
    bus.scl_set(true);
    bus.wait(us(5)).unwrap();
    assert_eq!(bus.level(SCL), Low);
    bus.write(CFG, 0);
    assert_eq!(bus.read(STAT), SLVNOTSTR | MSTPENDING);
    assert_eq!(bus.read(SLVADR0), WRITE);
    bus.wait(us(1)).unwrap();
    assert_eq!(bus.level(SCL), High);
}

/// Section 32.6.6 and table 613: "A time-out will occur after 32 counts of the
/// I2C function clock", which CLKDIV makes 1 us.
#[test]
fn a_bus_without_events_gives_a_time_out() {
    let mut bus = i2c(TIMEOUTEN);
    bus.write(TIMEOUT, 0x10);
    // "Hard-wired to 0xF".
    assert_eq!(bus.read(TIMEOUT), 0x1F);
    bus.write(INTENSET, EVENTTIMEOUT);
    // "No time-out is created when the I2C-bus is idle."
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    bus.sda_set(false);
    bus.wait(us(31)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    // SCL falls just in time.
    bus.scl_set(false);
    bus.wait(us(31)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    bus.scl_set(true);
    bus.wait(us(31)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    bus.wait(us(2)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING | EVENTTIMEOUT);
    assert_eq!(bus.read(INTSTAT), EVENTTIMEOUT);
    bus.write(STAT, EVENTTIMEOUT);
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    // A stop ends it.
    bus.sda_set(true);
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
}

/// Section 32.6.6: "SCLTIMEOUT checks only the time that the SCL signal remains
/// low while the bus is not idle."
#[test]
fn an_scl_that_stays_low_gives_a_time_out() {
    let mut bus = i2c(TIMEOUTEN);
    bus.write(TIMEOUT, 0x1F);
    bus.scl_set(false);
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    bus.scl_set(true);
    bus.wait(us(5)).unwrap();
    bus.start();
    bus.wait(us(31)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
    bus.wait(us(2)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING | EVENTTIMEOUT | SCLTIMEOUT);

    // Table 607: without TIMEOUTEN there is none.
    let mut bus = i2c(0);
    bus.write(TIMEOUT, 0xF);
    bus.start();
    bus.wait(us(100)).unwrap();
    assert_eq!(bus.stat(), MSTPENDING);
}

/// Table 613: "To change this value while I2C is in operation, disable all
/// time-outs, write a new value to TIMEOUT, then re-enable time-outs."
#[test]
fn another_time_out_while_it_counts_is_a_fault() {
    let mut bus = i2c(TIMEOUTEN);
    bus.start();
    assert!(bus.refusal(TIMEOUT, 0x1F).contains("TIMEOUT"));
    bus.write(CFG, 0);
    bus.write(TIMEOUT, 0x1F);
}

/// Section 32.2: "Independent master, slave, and monitor functions".
#[test]
fn the_master_can_talk_to_the_slave_of_its_own_interface() {
    let mut bus = i2c(MSTEN | SLVEN);
    bus.write(SLVADR0, WRITE);
    let wait = |bus: &mut Bus, flag: u32| {
        for _ in 0..1000 {
            if bus.read(STAT) & flag != 0 {
                return;
            }
            bus.wait(us(1)).unwrap();
        }
        panic!("{flag:#x} does not come");
    };
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    wait(&mut bus, SLVPENDING);
    bus.write(SLVCTL, CONTINUE);
    wait(&mut bus, MSTPENDING);
    bus.write(MSTDAT, 0x6B);
    bus.write(MSTCTL, CONTINUE);
    wait(&mut bus, SLVPENDING);
    assert_eq!(bus.read(SLVDAT), 0x6B);
    bus.write(SLVCTL, CONTINUE);
    wait(&mut bus, MSTPENDING);
    bus.write(MSTDAT, READ);
    bus.write(MSTCTL, START);
    wait(&mut bus, SLVPENDING);
    bus.write(SLVCTL, CONTINUE);
    bus.wait(us(20)).unwrap();
    wait(&mut bus, SLVPENDING);
    bus.write(SLVDAT, 0x94);
    bus.write(SLVCTL, CONTINUE);
    wait(&mut bus, MSTPENDING);
    assert_eq!((bus.stat() & 0xF, bus.read(MSTDAT)), (RECEIVE, 0x94));
    bus.write(MSTCTL, STOP);
    wait(&mut bus, MSTPENDING);
    bus.wait(us(5)).unwrap();
    assert_eq!(bus.read(STAT), SLV_TX | SLVNOTSTR | SLVDESEL | MSTPENDING);
    assert_eq!(bus.findings(), []);
}

/// Tables 611, 612 and 615.
#[test]
fn the_interrupts_are_the_enabled_flags_of_the_status() {
    let mut bus = i2c(MSTEN);
    assert_eq!(bus.read(INTSTAT), 0);
    bus.write(INTENSET, MSTPENDING);
    bus.write(INTENSET, SLVNOTSTR);
    assert_eq!(bus.read(INTENSET), MSTPENDING | SLVNOTSTR);
    assert_eq!(bus.read(INTSTAT), MSTPENDING | SLVNOTSTR);
    bus.write(INTENCLR, MSTPENDING);
    assert_eq!(bus.read(INTENSET), SLVNOTSTR);
    assert_eq!(bus.read(INTSTAT), SLVNOTSTR);
    assert!(bus.b.0.read(INTENCLR, Size::Word).is_err());
}

/// Table 601: "FCn_TXD_SCL_MISO_WS or FCn_RTS_SCL_SSEL1", and the same for SDA.
#[test]
fn the_lines_can_be_on_the_pins_of_rts_and_cts() {
    let mut bus = on_pins(selected(), MSTEN, [(31, "PIO0_31"), (32, "PIO1_0")]);
    bus.write(MSTDAT, WRITE);
    bus.write(MSTCTL, START);
    bus.wait(us(1)).unwrap();
    let start = fall_of(&bus, "PIO0_31");
    bus.wait(us(20)).unwrap();
    assert_eq!(changes(&bus, "PIO0_31", start), [(0, Low), (6, High), (16, Low)]);
    assert_eq!(changes(&bus, "PIO1_0", start), [(5, Low), (10, High), (15, Low), (20, High)]);
    // Both at once.
    let mut b = selected();
    b.write(0x4000_1000 + 4 * 30, DIGIMODE | 1 | 2 << 4);
    b.wait(us(1)).unwrap();
    b.write(0x4000_1000 + 4 * 32, DIGIMODE | 1 | 2 << 4);
    assert!(b.wait(us(1)).unwrap_err().to_string().contains("on two pins"));
}

/// The bus has no level of its own: section 32.7.2 has "the open drain bus
/// line".
#[test]
fn a_bus_without_pull_ups_is_a_finding() {
    let mut b = selected();
    for pin in [29, 30] {
        b.write(0x4000_1000 + 4 * pin, DIGIMODE | 1);
    }
    b.write(CLKDIV, 11);
    assert!(b.0.write(CFG, Size::Word, MSTEN).is_err());
    // SCL and SDA.
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "I2C0"); 2]);

    // Nor has a line without a pin.
    let mut b = selected();
    b.write(CFG, MSTEN);
    b.write(MSTDAT, WRITE);
    assert!(b.0.write(MSTCTL, Size::Word, START).is_err());
    assert_eq!(b.findings()[0], (FindingKind::FloatingInput, "I2C0"));
}

/// Section 32.4: the function clock is that of the Flexcomm interface.
#[test]
fn a_master_without_a_clock_is_a_finding() {
    let mut bus = i2c(MSTEN);
    bus.write(FCCLKSEL0, 7);
    bus.write(MSTDAT, WRITE);
    bus.fails(MSTCTL, START);
    assert_eq!(bus.findings(), [(FindingKind::ClockStopped, "I2C0")]);
}

/// Section 32.4: the function clock is that of the Flexcomm interface, so SCL
/// loses its rate in the middle of a byte.
#[test]
fn a_change_of_the_clock_in_a_transfer_is_a_finding() {
    for (source, kind) in [(3, FindingKind::ClockChanged), (7, FindingKind::ClockStopped)] {
        let mut bus = i2c(MSTEN);
        bus.write(AHBCLKCTRLSET2, 1 << 27);
        bus.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
        bus.write(FROHFDIV, 0);
        bus.write(MSTDAT, WRITE);
        bus.write(MSTCTL, START);
        bus.until(SCL, Low);
        assert_eq!(bus.findings(), []);
        bus.fails(FCCLKSEL0, source);
        assert_eq!(bus.findings(), [(kind, "I2C0")]);
    }
}

/// Table 598: "will be cleared if the Flexcomm Interface itself is reset".
#[test]
fn a_reset_of_the_interface_lets_go_of_the_bus() {
    let mut bus = i2c(MSTEN);
    bus.addressed(WRITE);
    bus.write(PRESETCTRLSET1, FC0_BIT);
    bus.write(PRESETCTRLCLR1, FC0_BIT);
    assert_eq!(bus.level(SCL), High);
    bus.write(PSELID, 3);
    assert_eq!(bus.read(STAT), 0x801);
    assert_eq!(bus.read(CLKDIV), 0);
}

/// Tables 607, 611, 616, 619 and 621 for what has no model. Table 616: "Only
/// write to this register when the master is pending", and table 619:
/// "SLVCONTINUE should not be set unless SLVPENDING = 1". Section 32.7.1: "Byte
/// and halfword writes are not supported".
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (register, value, why) in [
        (CFG, 1 << 2, "MONEN"),
        (CFG, 1 << 4, "MONCLKSTR"),
        (CFG, 1 << 5, "HSCAPABLE"),
        (INTENSET, 1 << 16, "monitor"),
        (MSTCTL, START | CONTINUE, "more than one"),
        (MSTCTL, CONTINUE, "MSTSTATE"),
        (MSTCTL, STOP, "MSTSTATE"),
        (SLVCTL, CONTINUE, "not pending"),
        (SLVADR1, 1 << 15, "reserved bit"),
        (INTSTAT, 0, "only read"),
        (MONRXDAT, 0, "I2C0"),
    ] {
        let refusal = i2c(MSTEN | SLVEN).refusal(register, value);
        assert!(refusal.contains(why), "{register:#x}: {refusal}");
    }
    assert!(i2c(SLVEN).refusal(MSTCTL, START).contains("not pending"));

    for (register, value, why) in [
        (MSTCTL, START, "not pending"),
        (MSTDAT, 0, "MSTDAT"),
        (CLKDIV, 1, "CLKDIV"),
        (MSTTIME, 0, "MSTTIME"),
    ] {
        let mut bus = i2c(MSTEN);
        bus.write(MSTDAT, WRITE);
        bus.write(MSTCTL, START);
        let refusal = bus.refusal(register, value);
        assert!(refusal.contains(why), "{register:#x}: {refusal}");
    }

    let mut bus = slave();
    bus.start();
    assert!(bus.byte_given(READ, CONTINUE));
    bus.wait(us(1)).unwrap();
    assert!(bus.refusal(SLVCTL, NACK).contains("transmits"));

    // NXP's driver of the DMA, `fsl_i2c_dma.c`, writes MSTDAT in bytes all the
    // same, which is for the DMA alone here.
    assert!(i2c(MSTEN).b.0.write(MSTDAT, Size::Byte, 1).is_err());
    assert!(i2c(SLVEN).b.0.write(SLVDAT, Size::Byte, 1).is_err());
}
