//! I2C tests against the CH32V003 Reference Manual V1.9 ("RM") and the CH32V003
//! Datasheet V1.8 ("DS"), at the pins of a whole chip whose core runs a loop. A
//! 24LC256 at address 50h is on PC2 (SCL) and PC1 (SDA), which the board pulls
//! up.
//!
//! HCLK is at the 8 MHz after a reset, and CCR at 40, so that SCL is low for 5
//! us and high for 5.
//!
//! What the I2C shares with the STM32F4's and the PY32s' is tested there.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Task, Time};
use microsim_core::{Finding, FindingKind};
use microsim_parts::memory::eeprom_24xx::{self, Eeprom, Pins, Timing};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;
use microsim_stm32::i2c::f4::*;

use crate::ch32v003::Standalone;
use crate::testing::*;

const I2C1: u32 = 0x4000_5400;
const DMA1: u32 = 0x4002_0000;
const RCC_AHBPCENR: u32 = 0x4002_1014;
const RCC_APB1PCENR: u32 = 0x4002_101C;
/// I2C1_EV and I2C1_ER, RM table 6-1.
const EVENT: u64 = 1 << 30;
const ERROR: u64 = 1 << 31;

/// GPIOx_CFGLR's four bits of a pin: open-drain multiplexed, RM table 7-5.
const MULTIPLEXED: u32 = 0b1101;

/// The EEPROM's address byte for a write, and for a read.
const WRITE: u32 = 0xA0;
const READ: u32 = 0xA1;
/// The I2C's own address as a target, the same way.
const OWN: u8 = 0x42;

const SRAM: u32 = 0x2000_0100;

struct Board {
    mcu: Standalone,
    eeprom: Eeprom,
    scl: NetId,
    sda: NetId,
}

/// What the EEPROM holds at `address` to begin with.
fn image(address: usize) -> u8 {
    (address * 7 + 0x31) as u8
}

/// The board, with the I2C on `scl` and `sda`, and its registers as after a
/// reset.
fn board_on(scl: &str, sda: &str) -> Board {
    let mut mcu = chip();
    set(&mut mcu, RCC_APB1PCENR, 1 << 21);
    set(&mut mcu, RCC_AHBPCENR, 1 << 2 | 1);
    let [scl, sda] = [scl, sda].map(|pad| mcu.pad(pad).unwrap());
    let rails = mcu.rails;
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    let mut tied = |net, drive| {
        let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
        bench.drive(driver, drive);
    };
    tied(scl, Drive::PullUp);
    tied(sda, Drive::PullUp);
    let [a0, a1, a2, wp] = ["A0", "A1", "A2", "WP"].map(|name| mcu.sim.net_add(name));
    for pin in [a0, a1, a2, wp] {
        let mut bench = mcu.sim.component_build("strap", None).on(rails);
        let driver = bench.driver_add(pin, Electrical::PLACEHOLDER);
        bench.drive(driver, Drive::Low);
    }
    let pins = Pins { a0, a1, a2, scl, sda, wp };
    let size = eeprom_24xx::Size::Kbit256;
    let memory = (0..size.bytes()).map(image).collect();
    let mut u2 = mcu.sim.component_build("U2", Some("24LC256")).on(rails);
    let eeprom = eeprom_24xx::add(&mut u2, pins, size, Timing::VCC_2V5, memory);
    Board { mcu, eeprom, scl, sda }
}

/// The board with the I2C enabled at 100 kHz.
fn board() -> Board {
    let mut board = board_on("PC2", "PC1");
    pins_set_up(&mut board.mcu, GPIOC, &[1, 2], MULTIPLEXED);
    board.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::CR1, PE);
    board
}

/// The board with the I2C listening to [`OWN`].
fn target() -> Board {
    let mut board = board();
    board.set(reg::OAR1, OWN.into()).set(reg::CR1, PE | ACK);
    board
}

impl Board {
    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        set(&mut self.mcu, I2C1 + offset, value);
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        read(&mut self.mcu, I2C1 + offset)
    }

    #[track_caller]
    fn or(&mut self, offset: u32, bits: u32) -> &mut Self {
        let old = self.read(offset);
        self.set(offset, old | bits)
    }

    #[track_caller]
    fn clear(&mut self, offset: u32, bits: u32) -> &mut Self {
        let old = self.read(offset);
        self.set(offset, old & !bits)
    }

    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32, text: &str) {
        refused(&mut self.mcu, I2C1 + offset, value, text);
    }

    /// Run until `done` says so.
    #[track_caller]
    fn run(&mut self, mut done: impl FnMut(&mut Self) -> bool) -> &mut Self {
        for _ in 0..20_000 {
            if done(self) {
                return self;
            }
            wait(&mut self.mcu, Time::from_ns(125));
        }
        panic!("I2C_STAR1 is {:#x}, I2C_STAR2 {:#x}", self.read(reg::SR1), self.read(reg::SR2));
    }

    /// Run until one of `flags` is set in I2C_STAR1.
    #[track_caller]
    fn until(&mut self, flags: u32) -> &mut Self {
        self.run(|board| board.read(reg::SR1) & flags != 0)
    }

    /// Set START, and send the address byte once SB is set.
    #[track_caller]
    fn address(&mut self, byte: u32) -> &mut Self {
        self.or(reg::CR1, START).until(SB).set(reg::DR, byte)
    }

    /// Wait for ADDR and clear it.
    #[track_caller]
    fn addressed(&mut self) -> &mut Self {
        self.until(ADDR).read(reg::SR2);
        self
    }

    /// Send a byte once TxE is set.
    #[track_caller]
    fn send(&mut self, byte: u32) -> &mut Self {
        self.until(TXE).set(reg::DR, byte)
    }

    /// Read a byte once RxNE is set.
    #[track_caller]
    fn take(&mut self) -> u32 {
        self.until(RXNE).read(reg::DR)
    }

    /// Set STOP, and wait for BUSY to clear.
    #[track_caller]
    fn stop(&mut self) -> &mut Self {
        self.or(reg::CR1, STOP).idle()
    }

    #[track_caller]
    fn idle(&mut self) -> &mut Self {
        self.run(|board| board.read(reg::SR2) & BUSY == 0)
    }

    /// Point the EEPROM at `address`, and then address it for a read, with ACK
    /// set.
    #[track_caller]
    fn read_from(&mut self, address: u32) -> &mut Self {
        self.or(reg::CR1, ACK).address(WRITE).addressed();
        self.send(address >> 8).send(address & 0xFF).until(BTF).address(READ)
    }

    /// The EEPROM's bytes from `address`, once it has written them.
    fn memory(&mut self, address: usize, count: usize) -> Vec<u8> {
        wait(&mut self.mcu, Time::from_ms(6));
        self.eeprom.memory(&mut self.mcu.sim)[address..address + count].to_vec()
    }

    fn sr(&mut self) -> (u32, u32) {
        (self.read(reg::SR1), self.read(reg::SR2))
    }

    /// The interrupts of the I2C that are requested.
    fn requests(&self) -> u64 {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & (EVENT | ERROR)
    }

    /// How long `net` kept each level, in nanoseconds, but for the first and
    /// the last.
    fn widths(&self, net: NetId) -> Vec<(Level, u64)> {
        let pairs = self.mcu.nets().history(net).windows(2);
        pairs.skip(1).map(|pair| (pair[0].1, (pair[1].0 - pair[0].0).as_ps() / 1000)).collect()
    }

    /// The text of the fault or finding that stops the run within 1 ms.
    #[track_caller]
    fn stopped(&mut self) -> String {
        let until = self.mcu.now() + Time::from_ms(1);
        self.mcu.advance_to(until).unwrap_err().to_string()
    }

    fn findings(&self) -> &[Finding] {
        self.mcu.sim.findings()
    }

    #[track_caller]
    fn no_findings(&self) {
        assert!(self.findings().is_empty(), "{:?}", self.findings());
    }

    /// A controller at 100 kHz that runs `script` from 10 us on.
    fn script<T, F>(&mut self, script: impl FnOnce(Controller) -> F + Send + 'static) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let rails = self.mcu.rails;
        let mut sim = self.mcu.sim.component_build("M", Some("I2C controller")).on(rails);
        let controller = Controller::on(&mut sim, i2c::Pins { scl: self.scl, sda: self.sda });
        sim.spawn(move |cx| async move {
            cx.delay(Time::from_us(10)).await;
            script(controller).await
        })
    }

    /// What the script returned, once it is done.
    #[track_caller]
    fn done<T: 'static>(&mut self, task: &Task<T>) -> T {
        let mut result = None;
        self.run(|board| {
            result = board.mcu.sim.result_take(task);
            result.is_some()
        });
        wait(&mut self.mcu, Time::from_us(1));
        result.unwrap()
    }

    /// Set up channel `x` of the DMA to move `count` bytes, and enable it.
    #[track_caller]
    fn dma(&mut self, x: u32, count: u32, cfgr: u32) {
        let channel = DMA1 + 0x14 * (x - 1);
        set(&mut self.mcu, channel + 0x10, I2C1 + reg::DR);
        set(&mut self.mcu, channel + 0x14, SRAM);
        set(&mut self.mcu, channel + 0x0C, count);
        // MINC and EN.
        set(&mut self.mcu, channel + 0x08, cfgr | 1 << 7 | 1);
    }
}

/// RM table 13-1.
#[test]
fn registers_read_their_reset_values() {
    let mut board = board_on("PC2", "PC1");
    for offset in (0..0x20).step_by(4) {
        assert_eq!(board.read(offset), 0, "{offset:#x}");
    }
}

/// A controller sends the address and bytes, and the sequences of RM figure
/// 13-4 clear the flags. TxE is set together with ADDR, for which ch32fun's
/// ssd1306_i2c.h waits before it reads I2C_STAR2.
///
/// RM figure 13-4: "EVT5: SB=1, reading SR1 and then writing the address to the
/// DR register will clear the event", "EVT6; ADDR=1, reading SR1 then reading
/// SR2 will clear the event", "EVT8_1: TxE=1, shift register empty, data
/// register empty, write DR register" and "EVT8_2: TxE=1, BTF=1, request to set
/// the stop bit. The TxE and BTF bits are cleared by hardware when the stop
/// condition is generated".
#[test]
fn a_controller_writes_to_a_target() {
    let mut board = board();
    board.or(reg::CR1, START).until(SB);
    assert_eq!(board.sr(), (SB, MSL | BUSY));
    board.set(reg::DR, WRITE);
    assert_eq!(board.read(reg::SR1), 0);
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR | TXE, MSL | BUSY | TRA));
    assert_eq!(board.read(reg::SR1), TXE);
    board.send(0x12).send(0x34).send(0x5A).send(0xC3).until(BTF);
    assert_eq!(board.read(reg::SR1), TXE | BTF);
    board.stop();
    assert_eq!(board.sr(), (0, 0));
    assert_eq!(board.memory(0x1234, 3), [0x5A, 0xC3, image(0x1236)]);
    board.no_findings();
}

/// A byte written to I2C_DATAR while ADDR is set goes out once it is cleared.
///
/// RM figure 13-4, note 1: "EVT5, EVT6, EVT9, EVT8_1 and EVT8_2 events elongate
/// the SCL low until the end of the corresponding software sequence."
#[test]
fn a_byte_written_with_addr_set_waits_for_addr_to_be_cleared() {
    let mut board = board();
    board.address(WRITE).until(ADDR).set(reg::DR, 0x12);
    wait(&mut board.mcu, Time::from_us(50));
    assert_eq!(board.mcu.nets().level(board.scl), Level::Low);
    board.addressed().send(0x34).send(0x5A).until(BTF).stop();
    assert_eq!(board.memory(0x1234, 1), [0x5A]);
    board.no_findings();
}

/// RM figure 13-5: "EVT7: RxNE=1, read DR register to clear the event" and
/// "EVT7_1: Set ACK=0 and STOP request", for the last byte.
#[test]
fn a_controller_reads_bytes_and_refuses_the_last() {
    let mut board = board();
    board.read_from(0x0400).until(ADDR);
    assert_eq!(board.sr(), (ADDR, MSL | BUSY), "a receiver has no TxE");
    let bytes = [board.take(), board.take()];
    board.clear(reg::CR1, ACK).or(reg::CR1, STOP);
    let last = board.take();
    assert_eq!([bytes[0], bytes[1], last], [0x400, 0x401, 0x402].map(|a| image(a).into()));
    board.idle().no_findings();
}

/// RM section 13.11.1, POS: "In order to NACK the 2nd byte, the ACK bit must be
/// cleared immediately after clearing the ADDR bit".
#[test]
fn two_bytes_are_read_with_pos() {
    let mut board = board();
    board.or(reg::CR1, POS).read_from(0x0500).addressed();
    board.clear(reg::CR1, ACK).until(BTF).or(reg::CR1, STOP);
    assert_eq!([board.take(), board.take()], [0x500, 0x501].map(|a| image(a).into()));
    board.idle().no_findings();
}

/// RM section 13.5.2: "AF will be set", and "the software must generate a stop
/// event if it is in master mode".
#[test]
fn an_address_without_an_answer_sets_af() {
    let mut board = board();
    board.address(0x90).until(AF);
    assert_eq!(board.sr(), (AF, MSL | BUSY));
    board.set(reg::SR1, 0xFFFF & !AF);
    assert_eq!(board.read(reg::SR1), 0);
    board.stop().no_findings();
}

/// RM section 13.11.8: CCR gives the low and the high time in standard mode. In
/// fast mode the low time is twice the high time, or 16/9 of it with DUTY. The
/// manual does not say how many periods of the clock CCR counts: the model has
/// the STM32F1's, as ch32fun's drivers do.
#[test]
fn ccr_and_duty_give_scls_times() {
    // At 8 MHz: standard mode, fast mode and fast mode with DUTY.
    for (ckcfgr, low, high) in [(40, 5000, 5000), (FS | 7, 1750, 875), (FS | DUTY | 1, 2000, 1125)]
    {
        let mut board = board();
        board.set(reg::CR1, 0).set(reg::CCR, ckcfgr).set(reg::CR1, PE);
        board.address(WRITE).until(ADDR);
        let widths = board.widths(board.scl);
        // The first low time waits for software.
        assert_eq!(widths.len(), 18, "{widths:?}");
        for pair in widths[2..].chunks(2) {
            assert_eq!(pair, [(Level::Low, low), (Level::High, high)], "{ckcfgr:#x}");
        }
        board.no_findings();
    }
}

/// DS table 3-21: tw(SCKL) is 1.2 us and tw(SCKH) 0.6 us at least in fast mode,
/// and 4.7 us and 4.0 us in standard mode.
#[test]
fn an_scl_that_is_too_fast_is_a_finding() {
    for (ckcfgr, is_right) in
        [(38, true), (37, false), (FS | 5, true), (FS | 4, false), (FS | DUTY | 1, true)]
    {
        let mut board = board();
        board.set(reg::CR1, 0).set(reg::CCR, ckcfgr).set(reg::CR1, PE).or(reg::CR1, START);
        if is_right {
            board.until(SB).no_findings();
        } else {
            let text = board.stopped();
            assert!(text.contains("an I2C controller"), "{ckcfgr:#x}: {text}");
            assert_eq!(board.findings()[0].kind, FindingKind::ClockFrequency);
        }
    }
}

/// RM section 13.11.2: FREQ "must be entered at the correct clock frequency to
/// produce the correct timing". It gives SDA its hold time, and nothing else.
#[test]
fn a_freq_that_is_not_hclks_is_a_finding() {
    let mut board = board();
    board.set(reg::CR1, 0).set(reg::CR2, 16).set(reg::CR1, PE).or(reg::CR1, START);
    let text = board.stopped();
    assert!(text.contains("SDA's hold time"), "{text}");
    assert_eq!(board.findings()[0].kind, FindingKind::UnknownFrequency);
}

/// The same once it is allowed: the transfer goes on.
#[test]
fn a_transfer_works_with_another_freq() {
    let mut board = board();
    board.mcu.sim.allow(FindingKind::UnknownFrequency);
    board.set(reg::CR1, 0).set(reg::CR2, 16).set(reg::CR1, PE);
    board.address(WRITE).addressed().send(0).send(0x20).send(0x77).until(BTF).stop();
    assert_eq!(board.memory(0x20, 1), [0x77]);
}

/// RM section 13.11.2: FREQ "must be set between 001000b and 110000b". The
/// least CCR is not in the manual.
#[test]
fn clocks_out_of_range_are_faults() {
    for (freq, ckcfgr, expected) in
        [(7, 40, "FREQ below the least"), (0, 40, "FREQ below the least"), (8, 0, "I2C_CCR below")]
    {
        let mut board = board();
        board.set(reg::CR1, 0).set(reg::CR2, freq).set(reg::CCR, ckcfgr).set(reg::CR1, PE);
        let text = board.or(reg::CR1, START).stopped();
        assert!(text.contains(expected), "{text}");
    }
}

/// RM section 13.3: the header 11110xx0 sets ADD10, and the second byte of the
/// address ADDR.
#[test]
fn a_controller_sends_a_10_bit_address() {
    let mut board = board();
    let rails = board.mcu.rails;
    let mut target = board.mcu.sim.component_build("target", None).on(rails);
    let sda = target.driver_add(board.sda, Electrical::PLACEHOLDER);
    // It holds SDA low in the ninth clock of each byte, from 2 us after SCL
    // fell the eighth time to 2 us after it did the ninth.
    let scl = board.scl;
    target.spawn(move |cx| async move {
        let mut falls = 0;
        loop {
            while cx.level(scl) != Level::High {
                cx.changed(scl).await;
            }
            while cx.level(scl) != Level::Low {
                cx.changed(scl).await;
            }
            // The first is that of the START.
            cx.delay(Time::from_us(2)).await;
            let acknowledges = falls > 0 && falls % 9 == 8;
            cx.drive(sda, if acknowledges { Drive::Low } else { Drive::HighZ });
            falls += 1;
        }
    });
    board.address(0b1111_0100).until(ADD10);
    assert_eq!(board.sr(), (ADD10, MSL | BUSY));
    board.set(reg::DR, 0x35).until(ADDR);
    assert_eq!(board.sr(), (ADDR | TXE, MSL | BUSY | TRA));
    board.send(0x5A).until(BTF).stop().no_findings();
}

/// RM figure 13-7: "EVT1; ADDR=1, reading SR1 then SR2 will erase the event",
/// "EVT2: RxNE=1, reading DR will clear the event" and "EVT4: STOPF=1, reading
/// SR1 and then writing CR1 register will clear the event".
#[test]
fn a_target_receives_bytes() {
    let mut board = target();
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(OWN).await, c.send(0x5A).await, c.send(0xC3).await];
        c.stop().await;
        answers
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY));
    assert_eq!((board.take(), board.take()), (0x5A, 0xC3));
    board.until(STOPF);
    assert_eq!(board.sr(), (STOPF, 0));
    board.set(reg::CR1, PE | ACK);
    assert_eq!(board.read(reg::SR1), 0);
    assert_eq!(board.done(&script), [true; 3]);
    board.no_findings();
}

/// RM figure 13-6: "EVT3_1: TxE=1, shift register empty, data register empty,
/// write DR" and "EVT3_2: AF=1, write '0' in AF bit of SR1 register to clear AF
/// bit".
#[test]
fn a_target_sends_bytes_until_a_nack() {
    let mut board = target();
    let script = board.script(|c| async move {
        c.start().await;
        (c.send(OWN + 1).await, c.receive_all(3).await)
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR | TXE, BUSY | TRA));
    board.send(0x5A).send(0xC3).send(0x99).until(AF);
    board.set(reg::SR1, 0xFFFF & !AF);
    assert_eq!(board.done(&script), (true, vec![0x5A, 0xC3, 0x99]));
    assert_eq!(board.sr(), (0, 0));
    board.no_findings();
}

/// RM section 13.11.4: ENDUAL has "ADD2 to be recognized as well", with DUALF
/// set for it. Section 13.11.1: ENGC answers the "broadcast address 00h", with
/// GENCALL.
#[test]
fn a_target_has_a_second_address_and_the_general_call() {
    for (address, expected) in
        [(OWN, Some(0)), (0x64, Some(DUALF)), (0, Some(GENCALL)), (0x66, None)]
    {
        let mut board = target();
        board.set(reg::OAR2, 0x64 | ENDUAL).or(reg::CR1, ENGC);
        let script = board.script(move |c| async move {
            c.start().await;
            c.send(address).await
        });
        if let Some(flags) = expected {
            board.until(ADDR);
            assert_eq!(board.sr(), (ADDR, BUSY | flags), "{address:#x}");
        }
        assert_eq!(board.done(&script), expected.is_some(), "{address:#x}");
        board.no_findings();
    }
}

/// I2C_AcknowledgedAddress_7bit in WCH's SDK is bit 14, which RM section
/// 13.11.3 has as reserved.
#[test]
fn a_target_answers_its_address_with_bit_14_of_oaddr1_set_too() {
    let mut board = target();
    board.set(reg::OAR1, 1 << 14 | u32::from(OWN));
    let script = board.script(|c| async move {
        c.start().await;
        c.send(OWN).await
    });
    board.addressed();
    assert!(board.done(&script));
}

/// RM section 13.11.3, ADDMODE: "10-bit slave address (does not respond to
/// 7-bit addresses)".
#[test]
fn a_target_answers_its_10_bit_address() {
    let mut board = target();
    board.set(reg::OAR1, ADDMODE | 0x235);
    let script = board.script(|c| async move {
        c.start().await;
        let short = c.send(0x34).await;
        c.start().await;
        let answers = [c.send(0b1111_0100).await, c.send(0x35).await, c.send(0x5A).await];
        c.stop().await;
        (short, answers)
    });
    board.addressed();
    assert_eq!(board.take(), 0x5A);
    assert_eq!(board.done(&script), (false, [true; 3]));
    board.no_findings();
}

/// RM section 13.8 and the bits of section 13.11.2: the events request one
/// interrupt with ITEVTEN, TxE and RxNE with ITBUFEN too, and the errors the
/// other with ITERREN.
#[test]
fn events_and_errors_have_interrupts_of_their_own() {
    let mut board = board();
    board.or(reg::CR1, START).until(SB);
    assert_eq!(board.requests(), 0);
    board.or(reg::CR2, ITEVTEN | ITERREN);
    wait(&mut board.mcu, Time::from_us(1));
    assert_eq!(board.requests(), EVENT, "SB");
    board.set(reg::DR, WRITE).addressed();
    wait(&mut board.mcu, Time::from_us(1));
    assert_eq!(board.requests(), 0, "TxE without ITBUFEN");
    board.or(reg::CR2, ITBUFEN);
    wait(&mut board.mcu, Time::from_us(1));
    assert_eq!(board.requests(), EVENT, "TxE");
    board.clear(reg::CR2, ITBUFEN).stop().address(0x90).until(AF);
    wait(&mut board.mcu, Time::from_us(1));
    assert_eq!(board.requests(), ERROR, "AF");
}

/// RM section 13.9 and table 8-2: TxE has channel 6 of the DMA write
/// I2C_DATAR.
#[test]
fn the_dma_sends_bytes() {
    let mut board = board();
    set(&mut board.mcu, SRAM, 0x6655_0005);
    // DIR: from memory.
    board.dma(6, 4, 1 << 4);
    board.or(reg::CR2, DMAEN).address(WRITE).addressed().until(BTF).stop();
    assert_eq!(board.memory(0x0500, 2), [0x55, 0x66]);
    board.no_findings();
}

/// RM section 13.9 and table 8-2: RxNE has channel 7 of the DMA read I2C_DATAR.
/// Section 13.11.2, LAST: "to permit the generation of a NACK on the last
/// received data".
#[test]
fn the_dma_receives_bytes_and_last_refuses_the_last() {
    let mut board = board();
    board.read_from(0x0600).until(ADDR);
    board.dma(7, 4, 0);
    board.or(reg::CR2, DMAEN | LAST).addressed();
    let from = board.mcu.now();
    wait(&mut board.mcu, Time::from_us(500));
    let expected = u32::from_le_bytes([0x600, 0x601, 0x602, 0x603].map(image));
    assert_eq!(read(&mut board.mcu, SRAM), expected);
    let scl = board.mcu.nets().history(board.scl).iter();
    let rises: Vec<Time> =
        scl.filter(|edge| edge.0 > from && edge.1 == Level::High).map(|edge| edge.0).collect();
    assert_eq!(rises.len(), 4 * 9, "no byte after the last");
    let sda = |index: usize| board.mcu.nets().level_at(board.sda, rises[index]);
    assert_eq!((sda(8), sda(35)), (Level::Low, Level::High));
    board.stop().no_findings();
}

/// RM section 13.10: the CRC-8 with "C=X8+X2+X+1" of "all information bytes,
/// including address and read/write bits". "In transmitting, enabling PEC adds
/// a byte of CRC8 calculation result after the last byte of data".
#[test]
fn the_packet_error_code_follows_the_last_byte() {
    let mut board = board();
    board.or(reg::CR1, ENPEC).address(WRITE).addressed();
    board.send(0x01).send(0x20).send(0x5A).until(TXE);
    let code = [0xA0_u8, 0x01, 0x20, 0x5A].iter().fold(0_u8, |code, byte| {
        (0..8).fold(code ^ byte, |code, _| code << 1 ^ if code & 0x80 != 0 { 7 } else { 0 })
    });
    assert_eq!(board.read(reg::SR2) >> 8, code.into());
    board.or(reg::CR1, PEC).until(BTF);
    assert_eq!(board.read(reg::CR1), PE | ENPEC, "PEC is cleared once it was sent");
    board.stop();
    assert_eq!(board.memory(0x0120, 3), [0x5A, code, image(0x0122)]);
    board.no_findings();
}

/// RM section 13.10: a receiver "will reply a NAK" to a wrong code, "and in
/// case of the main receiver, regardless of the correct check result".
#[test]
fn a_controller_refuses_the_code_though_it_is_right() {
    // The code of A0h, 01h, 20h, A1h and 5Ah.
    for (sent, error) in [(0x2A, 0), (0x2B, PECERR)] {
        let mut board = board();
        board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(sent).until(BTF);
        board.stop();
        wait(&mut board.mcu, Time::from_ms(6));
        board.or(reg::CR1, ENPEC).read_from(0x0120).addressed();
        assert_eq!(board.take(), 0x5A);
        // ACK stays set.
        board.or(reg::CR1, PEC);
        assert_eq!(board.take(), sent);
        assert_eq!(board.read(reg::SR1), error);
        let rises = board.mcu.nets().history(board.scl).len();
        wait(&mut board.mcu, Time::from_us(200));
        assert_eq!(board.mcu.nets().history(board.scl).len(), rises, "SCL is held low");
        board.stop().no_findings();
    }
}

/// RM section 7.2.11.4: PC2 and PC1 are SCL and SDA with I2C1_RM at 00, PD1 and
/// PD0 at 01, and PC5 and PC6 at 1x.
#[test]
fn afio_moves_the_pins() {
    const PD1_FREE: u32 = 0b100 << 24;
    let mappings = [
        (0, "PC2", "PC1", GPIOC, [1, 2]),
        (1 << 1 | PD1_FREE, "PD1", "PD0", GPIOD, [0, 1]),
        (1 << 22, "PC5", "PC6", GPIOC, [5, 6]),
        (1 << 22 | 1 << 1, "PC5", "PC6", GPIOC, [5, 6]),
    ];
    for (pcfr1, scl, sda, port, pins) in mappings {
        let mut board = board_on(scl, sda);
        set(&mut board.mcu, AFIO_PCFR1, pcfr1);
        pins_set_up(&mut board.mcu, port, &pins, MULTIPLEXED);
        board.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::CR1, PE);
        board.address(WRITE).addressed().send(0).send(0x20).send(0x77).until(BTF).stop();
        assert_eq!(board.memory(0x20, 1), [0x77], "{pcfr1:#x}");
    }
}

/// RM section 13.11.6 has ADDR as "RW0", and its text as cleared by reads of
/// the status registers only.
#[test]
fn writing_0_to_addr_is_a_fault() {
    let mut board = board();
    board.address(WRITE).until(ADDR);
    board.set(reg::SR1, 0xFFFF & !AF);
    assert_eq!(board.read(reg::SR1), ADDR | TXE);
    board.refused(reg::SR1, 0, "writing 0 to I2C_SR1's ADDR");
}

/// The reserved bits of RM section 13.11, and bits of SMBus mode, which section
/// 13.7 names and I2C_CTLR1 does not have.
#[test]
fn unmodelled_settings_are_faults() {
    let mut board = board_on("PC2", "PC1");
    for (offset, value, expected) in [
        (reg::CR1, 1 << 1, "SMBus mode"),
        (reg::CR1, 1 << 2, "a reserved bit of I2C_CR1"),
        (reg::CR1, 1 << 14, "a reserved bit of I2C_CR1"),
        (reg::CR2, 1 << 6, "a reserved bit of I2C_CR2"),
        (reg::OAR1, 1 << 13, "a reserved bit of I2C_OAR1"),
        (reg::OAR2, 1 << 8, "a reserved bit of I2C_OAR2"),
        (reg::DR, 1 << 8, "a reserved bit of I2C_DR"),
        (reg::CCR, 1 << 12, "a reserved bit of I2C_CCR"),
    ] {
        board.refused(offset, value, expected);
    }
    board.set(reg::CR2, DMAEN).refused(reg::CR1, ENPEC, "packet error checking with DMA");
}

/// RM section 13.3 has the time of the "rising edge register (R16_I2Cx_RTR)"
/// set up, but table 13-1 does not have the register.
#[test]
fn there_is_no_rise_time_register() {
    let mut board = board();
    for address in [I2C1 + 0x20, I2C1 + 0x24] {
        let fault = board.mcu.read(address, Size::Word).unwrap_err().to_string();
        assert!(fault.contains("I2C1"), "{fault}");
        refused(&mut board.mcu, address, 1, "I2C1");
    }
}

/// RM section 3.4.8: I2C1EN is the clock of the I2C. What an access without it
/// does is not in the manual.
#[test]
fn the_registers_need_the_clock() {
    let mut mcu = chip();
    refused(&mut mcu, I2C1 + reg::CR1, 0, "clock disabled in RCC");
}
