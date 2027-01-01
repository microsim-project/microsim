//! I2C tests against the PY32F030 Reference Manual V1.6 ("RM"), on
//! [`crate::testing`]'s bench. A 24LC256 at address 50h is on PB6 (SCL) and PB7
//! (SDA), which the board pulls up.
//!
//! PCLK runs at 8 MHz. [`Board::standard`] sets I2C_CCR to 40, so SCL is low
//! for 40 cycles and high for 40, and I2C_TRISE to 9, the example of section
//! 25.5.8. SDA changes three cycles after SCL falls.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Task, Time};
use microsim_parts::memory::eeprom_24xx::{self, Eeprom, Pins, Timing};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use super::*;
use crate::testing::{Bench, RCC_AHBENR, RCC_APBENR1};

const I2C: u32 = 0x4000_5400;
const GPIOB: u32 = 0x5000_0400;
const RCC_IOPENR: u32 = 0x4002_1034;
/// The I2C's interrupt. RM section 12.1.3.
const IRQ: u32 = 23;

/// The EEPROM's address byte for a write, and for a read.
const WRITE: u32 = 0xA0;
const READ: u32 = 0xA1;

struct Board {
    b: Bench,
    eeprom: Eeprom,
    scl: NetId,
    sda: NetId,
    /// Another device's drivers on SCL and SDA.
    other: [DriverId; 2],
}

/// What the EEPROM holds at `address` to begin with.
fn image(address: usize) -> u8 {
    (address * 7 + 0x31) as u8
}

/// The board with the I2C and its pins clocked and set up, and pull-ups on the
/// bus if `pulled_up`.
fn board_with(pulled_up: bool) -> Board {
    board_on(Bench::new(I2C), 6, pulled_up)
}

/// The same on a bench of any chip, where the pins are the I2C's in `af`.
fn board_on(b: Bench, af: u32, pulled_up: bool) -> Board {
    let mut b = b.enable(RCC_APBENR1, 1 << 21).enable(RCC_IOPENR, 0b10);
    let moder = b.mcu.read(GPIOB, Size::Word).unwrap();
    b.at(100); // The core sleeps from here on.
    for (address, value) in [
        (GPIOB + 0x04, 0b11 << 6),                    // OTYPER: open drain
        (GPIOB + 0x20, (af * 0x11) << 24),            // AFRL
        (GPIOB, moder & !(0xF << 12) | 0b1010 << 12), // MODER: alternate
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    board_at(b, ["PB6", "PB7"], pulled_up)
}

/// The same with the bus on `pads`, which are set up.
fn board_at(mut b: Bench, pads: [&str; 2], pulled_up: bool) -> Board {
    let [scl, sda] = pads.map(|pad| b.mcu.pad(pad).unwrap());
    let rails = b.mcu.rails;
    let sim = &mut b.mcu.sim;
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut net = |name: &str| sim.net_add(name);
    let pins = Pins { a0: net("A0"), a1: net("A1"), a2: net("A2"), scl, sda, wp: net("WP") };
    let mut driver = |net, drive| {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    for net in [pins.a0, pins.a1, pins.a2, pins.wp] {
        driver(net, Drive::Low);
    }
    if pulled_up {
        driver(scl, Drive::PullUp);
        driver(sda, Drive::PullUp);
    }
    let other = [scl, sda].map(|net| driver(net, Drive::HighZ));
    let u2 = sim.component_add("U2", Some("24LC256"));
    sim.rails_set(u2, rails);
    let size = eeprom_24xx::Size::Kbit256;
    let memory = (0..size.bytes()).map(image).collect();
    let eeprom = eeprom_24xx::add(&mut sim.build(u2), pins, size, Timing::VCC_2V5, memory);
    Board { b, eeprom, scl, sda, other }
}

/// The board with the I2C enabled at 100 kHz.
fn board() -> Board {
    let mut board = board_with(true);
    board.standard();
    board
}

impl Board {
    fn standard(&mut self) {
        self.b.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::TRISE, 9).set(reg::CR1, PE);
    }

    fn now(&self) -> u64 {
        self.b.mcu.cycles()
    }

    /// Let `cycles` pass.
    #[track_caller]
    fn wait(&mut self, cycles: u64) -> &mut Self {
        let now = self.now();
        self.b.at(now + cycles);
        self
    }

    #[track_caller]
    fn or(&mut self, offset: u32, bits: u32) -> &mut Self {
        let old = self.b.read(offset);
        self.b.set(offset, old | bits);
        self
    }

    #[track_caller]
    fn clear(&mut self, offset: u32, bits: u32) -> &mut Self {
        let old = self.b.read(offset);
        self.b.set(offset, old & !bits);
        self
    }

    /// Run until one of `flags` is set in I2C_SR1, and return the first cycle
    /// at which it reads so.
    #[track_caller]
    fn until(&mut self, flags: u32) -> u64 {
        for _ in 0..20_000 {
            if self.b.read(reg::SR1) & flags != 0 {
                return self.now();
            }
            self.wait(1);
        }
        panic!("I2C_SR1 is {:#x}, without {flags:#x}", self.b.read(reg::SR1));
    }

    /// Set START, and send the address byte once SB is set.
    #[track_caller]
    fn address(&mut self, byte: u32) -> &mut Self {
        self.or(reg::CR1, START).until(SB);
        self.b.set(reg::DR, byte);
        self
    }

    /// Wait for ADDR and clear it.
    #[track_caller]
    fn addressed(&mut self) -> &mut Self {
        self.until(ADDR);
        self.b.read(reg::SR2);
        self
    }

    /// Send a byte once TxE is set.
    #[track_caller]
    fn send(&mut self, byte: u32) -> &mut Self {
        self.until(TXE);
        self.b.set(reg::DR, byte);
        self
    }

    /// Set STOP, and wait for BUSY to clear.
    #[track_caller]
    fn stop(&mut self) -> &mut Self {
        self.or(reg::CR1, STOP).idle()
    }

    #[track_caller]
    fn idle(&mut self) -> &mut Self {
        for _ in 0..20_000 {
            if self.b.read(reg::SR2) & BUSY == 0 {
                return self;
            }
            self.wait(1);
        }
        panic!("I2C_SR2 is {:#x}", self.b.read(reg::SR2));
    }

    /// Point the EEPROM at `address`, and then address it for a read, with ACK
    /// set.
    #[track_caller]
    fn read_from(&mut self, address: u32) -> &mut Self {
        self.or(reg::CR1, ACK).address(WRITE).addressed();
        self.send(address >> 8).send(address & 0xFF).until(BTF);
        self.address(READ)
    }

    /// The EEPROM's bytes from `address`, once it has written them.
    fn memory(&mut self, address: usize, count: usize) -> Vec<u8> {
        self.wait(8_000 * 6);
        self.eeprom.memory(&mut self.b.mcu.sim)[address..address + count].to_vec()
    }

    /// The cycles at which `net` changed after `from`, with its new levels.
    fn edges(&self, net: NetId, from: u64) -> Vec<(u64, Level)> {
        let clock = self.b.mcu.chip.clock();
        let history = self.b.mcu.nets().history(net).iter();
        let edges = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
        edges.filter(|&(cycle, _)| cycle > from).collect()
    }

    /// The text of the fault or finding that stops the run within `cycles`.
    #[track_caller]
    fn stopped_within(&mut self, cycles: u64) -> String {
        let time = self.b.mcu.time_of_cycle(self.now() + cycles);
        self.b.mcu.advance_to(time).unwrap_err().to_string()
    }

    #[track_caller]
    fn no_findings(&self) {
        assert!(self.b.mcu.sim.findings().is_empty(), "{:?}", self.b.mcu.sim.findings());
    }
}

impl Board {
    /// A controller that runs `script` from 10 µs on.
    fn script<T, F>(&mut self, script: impl FnOnce(Controller) -> F + Send + 'static) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let rails = self.b.mcu.rails;
        let component = self.b.mcu.sim.component_add("M", Some("I2C controller"));
        self.b.mcu.sim.rails_set(component, rails);
        let mut sim = self.b.mcu.sim.build(component);
        let controller = Controller::on(&mut sim, i2c::Pins { scl: self.scl, sda: self.sda });
        sim.spawn(move |cx| async move {
            cx.delay(Time::from_us(10)).await;
            script(controller).await
        })
    }

    /// What the script returned, once it is done and the target has seen it.
    #[track_caller]
    fn done<T: 'static>(&mut self, task: &Task<T>) -> T {
        for _ in 0..50_000 {
            if let Some(result) = self.b.mcu.sim.result_take(task) {
                self.wait(2);
                return result;
            }
            self.wait(1);
        }
        panic!("the controller waits: I2C_SR1 is {:#x}", self.b.read(reg::SR1));
    }

    /// Read a byte from I2C_DR once RxNE is set.
    #[track_caller]
    fn take(&mut self) -> u32 {
        self.until(RXNE);
        self.b.read(reg::DR)
    }

    fn sr(&mut self) -> (u32, u32) {
        (self.b.read(reg::SR1), self.b.read(reg::SR2))
    }
}

/// A controller sends the address and bytes: SB, ADDR, TxE and BTF each come in
/// turn, and each sequence of section 25.3.5.4 clears its flag.
///
/// RM figure 25-5: "EV5: SB = 1, by reading SR1, and then writing data to the
/// DR register, the bit is cleared", "EV6: ADDR = 1, by reading SR1, and then
/// reading SR2, the bit is cleared", "EV8_1: TxE = 1, shift register is empty,
/// data register is empty", "EV8_2: TxE = 1, BTF = 1, Write the Stop bit
/// register, when the hardware sends the Stop bit, TxE and BTF are cleared".
#[test]
fn a_controller_writes_to_a_target() {
    let mut board = board();
    assert_eq!((board.b.read(reg::SR1), board.b.read(reg::SR2)), (0, 0));
    board.or(reg::CR1, START).until(SB);
    assert_eq!(board.b.read(reg::CR1), PE, "START is cleared as the START is sent");
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY);
    board.b.set(reg::DR, WRITE);
    assert_eq!(board.b.read(reg::SR1), 0);
    board.until(ADDR);
    assert_eq!(board.b.read(reg::SR1), ADDR, "no TxE during the address phase");
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY | TRA);
    board.wait(1);
    assert_eq!(board.b.read(reg::SR1), TXE);
    board.send(0x12).send(0x34).send(0x5A).send(0xC3).until(BTF);
    assert_eq!(board.b.read(reg::SR1), TXE | BTF);
    board.stop();
    assert_eq!((board.b.read(reg::SR1), board.b.read(reg::SR2)), (0, 0));
    assert_eq!(board.b.read(reg::CR1), PE, "STOP is cleared");
    assert_eq!(board.memory(0x1234, 3), [0x5A, 0xC3, image(0x1236)]);
    board.no_findings();
}

/// In standard mode SCL is low and high for CCR periods of PCLK each. A START
/// holds SDA low for the high time, and SDA changes 300 ns after SCL falls.
///
/// RM section 25.5.7: "Thigh = CCR x Tpclk, Tlow = CCR x Tpclk". The rest is
/// the model's.
#[test]
fn standard_mode_has_a_clock_of_two_ccr() {
    let mut board = board();
    let start = board.now();
    board.address(WRITE).until(ADDR);
    let (scl, sda) = (board.edges(board.scl, start), board.edges(board.sda, start - 1));
    assert_eq!(scl[0], (sda[0].0 + 40, Level::Low), "the START");
    // The address waits for SB. SCL rises 37 cycles after SDA has its first
    // bit.
    assert_eq!((scl[1].1, sda[1].1), (Level::High, Level::High));
    assert_eq!(scl[1].0, sda[1].0 + 37);
    for (index, pair) in scl[1..19].windows(2).enumerate() {
        assert_eq!(pair[1].0 - pair[0].0, 40, "edge {index}");
    }
    assert_eq!(sda[2], (scl[2].0 + 3, Level::Low), "the second bit");
    board.no_findings();
}

/// In fast mode the low time is twice the high time, or 16 to 9 with DUTY.
///
/// RM section 25.5.7: "DUTY = 0: T high = CCR x Tpclk, Tlow = 2 x CCR x Tpclk",
/// "DUTY = 1 ( to reach 400KHz): Thigh = 9 x CCR x Tpclk, Tlow = 16 x CCR x
/// Tpclk".
#[test]
fn fast_mode_has_a_longer_low_time() {
    for (ccr, high, low) in [(FS | 7, 7, 14), (FS | DUTY | 1, 9, 16)] {
        let mut board = board_with(true);
        board.b.set(reg::CR2, 8).set(reg::CCR, ccr).set(reg::TRISE, 3).set(reg::CR1, PE);
        let start = board.now();
        board.address(WRITE).until(ADDR);
        let scl = board.edges(board.scl, start);
        assert_eq!((scl[2].0 - scl[1].0, scl[3].0 - scl[2].0), (high, low));
        assert_eq!(scl[17].0 - scl[1].0, 8 * (high + low));
        board.no_findings();
    }
}

/// SCL is held low while SB, ADDR or BTF waits for software.
///
/// RM figure 25-5, note 1: "EV5, EV6, EV8_1 and EV8_2 events, stretch the low
/// level of SCL until the corresponding software sequence execution ends."
#[test]
fn scl_is_held_low_for_software() {
    let mut board = board();
    let quiet = |board: &mut Board, flag| {
        let since = board.until(flag);
        board.wait(1000);
        assert_eq!(board.edges(board.scl, since), [], "{flag:#x}");
        assert_eq!(board.b.mcu.nets().level(board.scl), Level::Low);
    };
    board.or(reg::CR1, START);
    quiet(&mut board, SB);
    board.b.set(reg::DR, WRITE);
    quiet(&mut board, ADDR);
    board.addressed();
    quiet(&mut board, TXE);
    board.b.set(reg::DR, 0);
    board.send(0);
    quiet(&mut board, BTF);
    board.stop().no_findings();
}

/// A byte written to I2C_DR while the one before it goes out follows it without
/// a gap, and BTF stays clear.
///
/// RM section 25.5.4: "if the next data to be transmitted can be written into
/// the DR register in time, the I2C module will maintain a continuous data
/// flow."
#[test]
fn a_byte_in_time_follows_without_a_gap() {
    let mut board = board();
    board.address(WRITE).addressed().send(0x00);
    let first = board.now();
    board.wait(10).send(0x10);
    assert_eq!(board.b.read(reg::SR1), 0, "TxE is clear with a byte waiting");
    let taken = board.until(TXE);
    assert_eq!(board.b.read(reg::SR1), TXE);
    let scl = board.edges(board.scl, first);
    // The ninth clock's fall is the 18th edge.
    assert_eq!(taken, scl[17].0);
    board.until(BTF);
    let scl = board.edges(board.scl, first);
    assert_eq!(scl[18].0 - scl[17].0, 40);
}

/// Reading one byte: ACK is cleared before ADDR, and STOP set after it.
///
/// RM figure 25-9: "EV6_3: ADDR = 1, write ACK = 0. First read the SR1
/// register, then read the SR2 register, clear the ADDR bit. After ADDR is
/// cleared, write STOP = 1".
#[test]
fn one_byte_is_read_with_a_nack_and_a_stop() {
    let mut board = board();
    board.read_from(0x0123).until(ADDR);
    assert_eq!(board.b.read(reg::SR1), ADDR);
    board.clear(reg::CR1, ACK).addressed();
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY, "TRA is clear in a read");
    board.or(reg::CR1, STOP).until(RXNE);
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x123)));
    assert_eq!(board.b.read(reg::SR1), 0);
    board.idle().no_findings();
}

/// Reading two bytes with POS: ACK, cleared once ADDR is, is for the second.
/// Both bytes are in when BTF is set, and can be read after STOP.
///
/// RM section 25.3.5.5: "In the case of 2 bytes reception: Set the POS and ACK
/// bits, Wait for ADDR to be set, Clear the ADDR bit, Clear the ACK bit, Wait
/// for BTF to be set, Write STOP bit, Read DR twice". Section 25.5.5, RxNE:
/// "When BTF is set, reading data does not clear the RxNE bit because the data
/// register is still full."
#[test]
fn two_bytes_are_read_with_pos() {
    let mut board = board();
    board.or(reg::CR1, POS).read_from(0x0200).addressed().clear(reg::CR1, ACK);
    board.until(BTF);
    assert_eq!(board.b.read(reg::SR1), BTF | RXNE);
    board.or(reg::CR1, STOP);
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x200)));
    assert_eq!(board.b.read(reg::SR1), RXNE);
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x201)));
    assert_eq!(board.b.read(reg::SR1), 0);
    board.idle().no_findings();
}

/// Reading more bytes, by the method for software that may be late: BTF holds
/// SCL low with two bytes in, so that ACK is cleared in time for the last.
///
/// RM section 25.3.5.5, "When 3 bytes are to be read": "BTF = 1, shift and data
/// registers are full", "Clear the ACK bit", "Read DataN-2 in DR register = >
/// This will start the reception of DataN in shift register".
#[test]
fn three_bytes_are_read_at_btf() {
    let mut board = board();
    board.read_from(0x0300).addressed().until(BTF);
    let full = board.now();
    board.wait(500);
    assert_eq!(board.edges(board.scl, full), [], "SCL is held low");
    board.clear(reg::CR1, ACK);
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x300)));
    assert_eq!(board.b.read(reg::SR1), RXNE, "BTF is clear, RxNE is not");
    board.until(BTF);
    board.or(reg::CR1, STOP);
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x301)));
    assert_eq!(board.b.read(reg::DR), u32::from(image(0x302)));
    board.idle().no_findings();
}

/// Reading bytes as they come: the last gets its NACK and the STOP from ACK and
/// STOP written after the one before it.
///
/// RM section 25.3.5.5, method 1: "In order to generate a NACK pulse after the
/// last byte is received, the ACK bit must be cleared after reading the
/// second-to-last data byte".
#[test]
fn bytes_are_read_as_they_come() {
    let mut board = board();
    board.read_from(0x0400).addressed();
    let mut read = Vec::new();
    for index in 0..4 {
        board.until(RXNE);
        assert_eq!(board.b.read(reg::SR1), RXNE);
        read.push(board.b.read(reg::DR) as u8);
        if index == 2 {
            board.clear(reg::CR1, ACK).or(reg::CR1, STOP);
        }
    }
    assert_eq!(read, [0x400, 0x401, 0x402, 0x403].map(image));
    board.idle().no_findings();
}

/// An address that nobody acknowledges sets AF, without ADDR. The controller
/// keeps the bus until STOP. Writing 0 clears AF, and 1 does not.
///
/// RM section 25.3.6.2: "If in master mode, software must generate a stop
/// condition or repeated start." Section 25.5.5, AF: "This bit is cleared by
/// software by writing 0", and ADDR: "This register will not be set after
/// receiving a NACK."
#[test]
fn an_address_without_an_answer_sets_af() {
    let mut board = board();
    board.address(0x42).until(AF);
    board.wait(500);
    assert_eq!(board.b.read(reg::SR1), AF);
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY);
    board.b.set(reg::SR1, AF);
    assert_eq!(board.b.read(reg::SR1), AF);
    // As Puya's HAL clears a flag: every other bit is 1, the reserved ones too.
    board.b.set(reg::SR1, !AF);
    assert_eq!(board.b.read(reg::SR1), 0);
    board.stop().no_findings();
    board.address(WRITE).addressed().stop().no_findings();
}

/// STOP set before ADDR is cleared waits for it, and then ends the transfer
/// without a byte, as Puya's HAL_I2C_IsDeviceReady does.
///
/// RM section 25.5.1, STOP: "Generate a stop condition after the current byte
/// transfer or after the current start condition is issued".
#[test]
fn a_stop_after_the_address_ends_the_transfer() {
    let mut board = board();
    board.address(WRITE).until(ADDR);
    board.or(reg::CR1, STOP).wait(500);
    assert_eq!(board.b.read(reg::SR1), ADDR);
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY | TRA);
    board.idle();
    assert_eq!(board.b.read(reg::SR1), 0);
    let mut board = self::board();
    board.or(reg::CR1, START).until(SB);
    board.stop();
    assert_eq!(board.b.read(reg::SR1), 0, "a STOP after the START");
}

/// START set in a transfer sends a repeated START after the byte under way: SDA
/// falls while SCL is high, without a STOP before.
///
/// RM section 25.3.5.2: "Setting the START bit in master mode will generate a
/// ReStart condition by hardware after the current byte is transmitted."
#[test]
fn start_in_a_transfer_sends_a_repeated_start() {
    let mut board = board();
    board.address(WRITE).addressed().send(0).send(0).until(TXE);
    let from = board.now();
    board.or(reg::CR1, START).until(SB);
    let scl = board.edges(board.scl, from);
    let sda = board.edges(board.sda, from);
    // Nine clocks for the byte, and one high time for the START.
    assert_eq!(scl.len(), 20);
    let start = sda.last().unwrap();
    assert_eq!(*start, (scl[18].0 + 40, Level::Low));
    assert_eq!(scl[19], (start.0 + 40, Level::Low));
    assert_eq!(board.b.read(reg::SR1), SB, "TxE and BTF are clear");
    assert_eq!(board.b.read(reg::SR2), MSL | BUSY);
}

/// A target that holds SCL low after its release stops the high time from TRISE
/// after the release until SCL rises.
///
/// RM section 25.3.5.1: "after the rising edge of SCL occurs, the master checks
/// the SCL signal from the bus when the time programmed in the TRISE register
/// arrives. If SCL is low, it means that the slave is stretching the SCL bus,
/// and the high-level counter stops counting until SCL is detected high."
#[test]
fn a_stretched_clock_keeps_the_rest_of_its_high_time() {
    let mut board = board();
    board.or(reg::CR1, START).until(SB);
    board.b.set(reg::DR, WRITE);
    let [scl, _] = board.other;
    board.b.mcu.drive(scl, Drive::Low);
    board.wait(300);
    board.b.mcu.drive(scl, Drive::HighZ);
    let released = board.now();
    board.until(ADDR);
    let edges = board.edges(board.scl, released - 1);
    assert_eq!(edges[0].1, Level::High);
    assert_eq!(edges[1].0 - edges[0].0, 40 - 9);
    assert_eq!(edges[3].0 - edges[2].0, 40, "the next clock is whole");
    board.no_findings();
}

/// ADDR is cleared by a read of I2C_SR2 after one of I2C_SR1 that found it set,
/// or right after one that did not. A read of I2C_SR2 alone does not clear it,
/// nor does one that follows other accesses, as in the interrupt handler of
/// Puya's HAL.
///
/// RM section 25.5.6: "Even if the ADDR flag is set after reading the I2C_SR1
/// register, reading the I2C_SR2 register after reading I2C_SR1 will clear the
/// ADDR flag."
#[test]
fn reading_sr1_and_then_sr2_clears_addr() {
    let mut board = board();
    board.address(WRITE);
    board.wait(1000);
    board.b.read(reg::SR2);
    assert_eq!(board.b.read(reg::SR1), ADDR);
    board.b.read(reg::CR1);
    board.b.read(reg::SR2);
    board.wait(1);
    assert_eq!(board.b.read(reg::SR1), TXE);

    let mut board = self::board();
    board.address(WRITE);
    assert_eq!(board.b.read(reg::SR1), 0);
    board.wait(1000);
    board.b.read(reg::SR2);
    board.wait(1);
    assert_eq!(board.b.read(reg::SR1), TXE);
}

/// ITEVTEN lets SB, ADDR and BTF request the interrupt, with ITBUFEN TxE and
/// RxNE too, and ITERREN lets AF, each from the edge after the flag rises.
///
/// RM table 25-1.
#[test]
fn flags_request_the_interrupt() {
    let mut board = board();
    board.or(reg::CR2, ITEVTEN).or(reg::CR1, START).until(SB);
    assert!(!board.b.requests(IRQ));
    assert!(board.wait(1).b.requests(IRQ), "SB");
    board.b.set(reg::DR, WRITE);
    assert!(!board.wait(1).b.requests(IRQ));
    board.until(ADDR);
    assert!(board.wait(1).b.requests(IRQ), "ADDR");
    board.addressed().until(TXE);
    assert!(!board.wait(1).b.requests(IRQ), "TxE without ITBUFEN");
    board.or(reg::CR2, ITBUFEN);
    assert!(board.wait(1).b.requests(IRQ), "TxE with ITBUFEN");
    board.clear(reg::CR2, ITBUFEN).send(0).send(0).until(BTF);
    assert!(board.wait(1).b.requests(IRQ), "BTF");
    board.stop();
    assert!(!board.wait(1).b.requests(IRQ));

    board.address(0x42).until(AF);
    assert!(!board.wait(1).b.requests(IRQ), "AF is not an event");
    board.or(reg::CR2, ITERREN);
    assert!(board.wait(1).b.requests(IRQ), "AF");
}

/// SYSCFG_CFGR3 with I2C_TX for DMA channel 1 and I2C_RX for channel 2. RM
/// section 10.1.3: "01001: I2C_TX", "01010: I2C_RX".
const DMA_MAP: u32 = 0b01010 << 8 | 0b01001;

impl Board {
    fn poke(&mut self, address: u32, value: u32) {
        self.b.mcu.write(address, Size::Word, value).unwrap();
    }

    /// Set DMA channel `x` up to move `count` bytes between I2C_DR and
    /// `memory`.
    fn dma(&mut self, x: u32, memory: u32, count: u32, ccr: u32) {
        self.b.or(RCC_AHBENR, 1).or(0x4002_1040, 1); // the DMA, and SYSCFG
        self.poke(0x4001_001C, DMA_MAP);
        let at = 0x4002_0000 + 0x14 * (x - 1);
        self.poke(at + 0x10, I2C + reg::DR);
        self.poke(at + 0x14, memory);
        self.poke(at + 0x0C, count);
        self.poke(at + 0x08, ccr | 1 << 7 | 1); // MINC and EN
    }
}

/// With DMAEN, TxE has the DMA write I2C_DR.
///
/// RM section 25.3.8.1: "As long as the TxE bit is set, the data will be loaded
/// into the I2C_DR register from the preset memory area by DMA."
#[test]
fn the_dma_sends_bytes() {
    let mut board = board();
    board.poke(0x2000_0100, 0x6655_0005);
    board.dma(1, 0x2000_0100, 4, 1 << 4);
    board.or(reg::CR2, DMAEN).address(WRITE).addressed().until(BTF);
    // The first BTF comes after the last byte: the DMA keeps up.
    board.stop();
    assert_eq!(board.memory(0x0500, 2), [0x55, 0x66]);
    board.no_findings();
}

/// With DMAEN, RxNE has the DMA read I2C_DR. With LAST the last byte of the
/// DMA's transfer is answered with a NACK, and the controller waits for STOP.
///
/// RM section 25.3.8: "If the LAST bit is set in the I2C_CR2 register, the
/// hardware will automatically send a NACK after sending the next byte after
/// EOT_1."
#[test]
fn the_dma_receives_bytes_and_last_answers_with_a_nack() {
    let mut board = board();
    board.read_from(0x0600).until(ADDR);
    board.dma(2, 0x2000_0200, 4, 0);
    board.or(reg::CR2, DMAEN | LAST).addressed();
    let from = board.now();
    board.wait(4 * 9 * 80 + 1000);
    let expected = u32::from_le_bytes([0x600, 0x601, 0x602, 0x603].map(image));
    assert_eq!(board.b.mcu.read(0x2000_0200, Size::Word), Ok(expected));
    let scl = board.edges(board.scl, from);
    assert_eq!(scl.len(), 4 * 18, "no byte after the last");
    assert_eq!(board.b.read(reg::SR1), 0);
    // SDA is high at the last rise of SCL, and low at the ninth.
    let level = |board: &Board, edge: usize| {
        let time = board.b.mcu.time_of_cycle(scl[edge].0);
        board.b.mcu.nets().level_at(board.sda, time)
    };
    assert_eq!((level(&board, 16), level(&board, 70)), (Level::Low, Level::High));
    board.stop().no_findings();
}

/// SWRST puts every register back and releases the lines, in a transfer too.
///
/// RM section 25.5.1, SWRST: "When set, I2C is in reset state", and "This bit
/// can be used to reinitialize I2C in error or locked state."
#[test]
fn swrst_resets_the_i2c() {
    let mut board = board();
    board.b.set(reg::OAR1, 0x42);
    board.address(WRITE).until(ADDR);
    board.b.set(reg::CR1, SWRST);
    assert_eq!(board.b.read(reg::CR1), SWRST);
    for offset in [reg::CR2, reg::OAR1, reg::SR1, reg::SR2, reg::CCR, reg::TRISE] {
        assert_eq!(board.b.read(offset), 0, "{offset:#x}");
    }
    let text = board.b.refused(reg::CR2, 8);
    assert!(text.contains("while SWRST is set"), "{text}");
    board.b.set(reg::CR1, 0);
    board.wait(100);
    // The EEPROM let SDA go as SCL rose and fell, or holds its ACK until then.
    assert_eq!(board.b.mcu.nets().level(board.scl), Level::High);
}

/// Clearing PE clears the flags, ACK and POS, and keeps the settings.
///
/// RM section 25.5.1, ACK and POS: "cleared by hardware when PE = 0". Section
/// 25.5.5, RxNE and AF: "by hardware when PE = 0".
#[test]
fn clearing_pe_clears_the_flags() {
    let mut board = board();
    board.address(0x42).until(AF);
    board.stop().or(reg::CR1, ACK | POS | ENGC);
    assert_eq!(board.b.read(reg::SR1), AF);
    board.clear(reg::CR1, PE);
    assert_eq!(board.b.read(reg::SR1), 0);
    assert_eq!(board.b.read(reg::CR1), ENGC);
    assert_eq!(board.b.read(reg::CCR), 40);
}

/// Writing I2C_CR1 while START or STOP is set is a finding.
///
/// RM section 25.5.1: "When the STOP/START/PEC bit is set, software should not
/// perform any write operations to I2C_CR1 until the hardware clears this bit".
#[test]
fn writing_cr1_with_start_set_is_a_finding() {
    let mut board = board();
    board.or(reg::CR1, START);
    let text = board.b.refused(reg::CR1, PE | START | ACK);
    assert!(text.contains("I2C_CR1, written with START or STOP still set"), "{text}");
}

/// Writing I2C_DR before its byte has gone out is a finding.
///
/// RM section 25.5.4, note 2: "The hardware does not handle write conflicts (if
/// TxE = 0, the data register can still be written)".
#[test]
fn overwriting_a_byte_in_dr_is_a_finding() {
    let mut board = board();
    board.address(WRITE).addressed().send(1).wait(10).send(2);
    let text = board.b.refused(reg::DR, 3);
    assert!(text.contains("I2C_DR, written with TxE clear"), "{text}");
}

/// A STOP while a byte is still in I2C_DR is a fault.
///
/// RM section 25.3.5.4: "When the TxE or BTF bit is set, the stop condition
/// should be scheduled on the EV8_2 event."
#[test]
fn a_stop_with_a_byte_waiting_is_a_fault() {
    let mut board = board();
    board.address(WRITE).addressed().send(1).wait(10).send(2).or(reg::CR1, STOP);
    let text = board.stopped_within(1000);
    assert!(text.contains("a byte in I2C_DR still to be sent"), "{text}");
}

/// Settings that the model does not cover, or that the manual rules out, are
/// faults.
///
/// RM section 25.5.7, note 5, and section 25.5.8: only "when PE = 0". Section
/// 25.5.1, PE: "In master mode, this bit must never be cleared until the
/// communication has ended."
#[test]
fn unmodelled_settings_are_faults() {
    let mut board = board();
    for (offset, value, what) in [
        (reg::CR1, PE | PEC, "packet error checking"),
        (reg::CR1, PE | ENPEC, "packet error checking"),
        (reg::CR1, PE | 1 << 13, "a reserved bit of I2C_CR1"),
        (reg::CR1, PE | START | STOP, "START and STOP together"),
        (reg::CR1, PE | STOP, "STOP outside an I2C transfer"),
        (reg::CR2, 8 | 1 << 13, "a reserved bit of I2C_CR2"),
        (reg::CR2, 9, "changing I2C_CR2's FREQ while PE is set"),
        (reg::OAR1, 1, "a reserved bit of I2C_OAR1"),
        (reg::DR, 0x55, "writing I2C_DR other than for SB or TxE"),
        (reg::CCR, 41, "changing I2C_CCR while PE is set"),
        (reg::CCR, 1 << 12, "a reserved bit of I2C_CCR"),
        (reg::TRISE, 10, "changing I2C_TRISE while PE is set"),
        (reg::TRISE, 1 << 6, "a reserved bit of I2C_TRISE"),
        (0x0C, 0, "0xc"),
    ] {
        let text = board.b.refused(offset, value).to_lowercase();
        assert!(text.contains(&what.to_lowercase()), "{what}: {text}");
    }
    let text = board.b.mcu.read(I2C + reg::CR1, Size::Byte).unwrap_err().to_string();
    assert!(text.contains("a byte access to an I2C register"), "{text}");
    board.or(reg::CR1, START);
    board.wait(60);
    let text = board.b.refused(reg::CR1, 0);
    assert!(text.contains("clearing PE during an I2C transfer"), "{text}");
}

/// The address needs a read of I2C_SR1 before it.
///
/// RM section 25.5.5, SB: "After the software reads the I2C_SR1 register, a
/// write to the data register will clear this bit".
#[test]
fn an_address_without_reading_sr1_is_a_fault() {
    let mut board = board();
    board.or(reg::CR1, START).wait(200);
    let text = board.b.refused(reg::DR, WRITE);
    assert!(text.contains("without reading I2C_SR1"), "{text}");
}

/// Settings of the clock that do not fit PCLK or the manual's limits are faults
/// at START.
///
/// RM section 25.5.2, FREQ: "This register must be configured with the value of
/// the APB clock frequency". Section 25.5.7, note 1: "The minimum allowed
/// setting is 0x04, and the minimum allowed in fast DUTY mode is 0x01".
#[test]
fn clock_settings_out_of_range_are_faults() {
    for (freq, ccr, trise, what) in [
        (0, 40, 9, "FREQ that is not PCLK's frequency"),
        (9, 40, 9, "FREQ that is not PCLK's frequency"),
        (8, 3, 1, "I2C_CCR below the least"),
        (8, FS | 3, 1, "I2C_CCR below the least"),
        (8, FS | DUTY, 1, "I2C_CCR below the least"),
        (8, 9, 9, "I2C_TRISE that is not below"),
    ] {
        let mut board = board_with(true);
        board.b.set(reg::CR2, freq).set(reg::CCR, ccr).set(reg::TRISE, trise);
        board.b.set(reg::CR1, PE | START);
        let text = board.stopped_within(1);
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// A bus without pull-ups is a finding, as SCL and SDA float.
#[test]
fn a_bus_without_pull_ups_is_a_finding() {
    let mut board = board_with(false);
    board.b.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::TRISE, 9).set(reg::CR1, PE);
    let text = board.b.refused(reg::CR1, PE | START);
    assert!(text.contains("I2C_SCL_IN") && text.contains("an I2C controller"), "{text}");
}

/// No document says what a register does without its clock. `HAL_I2C_DeInit` of
/// Puya's HAL 1.5.0 clears PE, whether or not the clock has ever been on.
#[test]
fn cr1_at_0_reads_as_0_without_the_clock() {
    let mut b = Bench::new(I2C);
    assert_eq!(b.read(reg::CR1), 0);
    b.set(reg::CR1, 0);
    assert!(b.refused(reg::CR1, PE).contains("clock disabled"));
}

/// The registers need the I2C's clock in RCC_APBENR1.
///
/// RM section 25.3.3.1: "The I2C peripheral clock must be configured and
/// enabled".
#[test]
fn the_registers_need_the_clock() {
    let mut b = Bench::new(I2C);
    let text = b.unreadable(reg::CR2);
    assert!(text.contains("an I2C interface with its clock disabled in RCC"), "{text}");
}

mod f031;
mod f032;
mod f040;
mod gate;
mod l090;
mod shared_bus;
mod smbus;
mod target;
