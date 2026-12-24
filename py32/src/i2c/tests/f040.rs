//! Tests of the PY32F040's I2C interfaces against the PY32F040 Reference Manual
//! V0.2 ("RM"). I2C1 is on PB6 and PB7 in AF1 (PY32F040 Datasheet V1.1 table
//! 3-4). What it shares with the PY32F030's is tested there.

use microsim_proto::i2c::testing::Controller;
use microsim_stm32::Config;

use super::*;
use crate::py32f040;

/// The address bytes for a write in I2C_OAR1 and I2C_OAR2.
const FIRST: u8 = 0x42;
const SECOND: u8 = 0x94;

/// I2C_OAR1 with [`FIRST`]. Bit 14 is 1 after reset.
const OAR1: u32 = 0x4000 | FIRST as u32;
/// I2C_OAR2 with [`SECOND`].
const OAR2: u32 = SECOND as u32 | ENDUAL;

fn chip(base: u32) -> Bench {
    Bench::with(Config::new(py32f040::device()), base)
}

/// The board of the PY32F030's tests with a PY32F040.
fn board() -> Board {
    let mut board = board_on(chip(I2C), 1, true);
    board.standard();
    board
}

/// The board with the I2C listening to both addresses.
fn target() -> Board {
    let mut board = board();
    board.b.set(reg::OAR1, OAR1).set(reg::OAR2, OAR2).set(reg::CR1, PE | ACK);
    board
}

/// RM section 28.5: I2C_OAR1 is 0x4000 after reset and the others are 0.
/// SWRST puts them back.
#[test]
fn the_address_registers_have_their_reset_values() {
    let mut board = board();
    assert_eq!((board.b.read(reg::OAR1), board.b.read(reg::OAR2)), (0x4000, 0));
    board.b.set(reg::OAR1, OAR1).set(reg::OAR2, OAR2);
    assert_eq!((board.b.read(reg::OAR1), board.b.read(reg::OAR2)), (OAR1, OAR2));
    board.b.set(reg::CR1, SWRST).set(reg::CR1, 0);
    assert_eq!((board.b.read(reg::OAR1), board.b.read(reg::OAR2)), (0x4000, 0));
}

/// Clearing PE keeps both addresses. RM sections 28.5.3 and 28.5.4 have no
/// "cleared by hardware when PE = 0".
#[test]
fn clearing_pe_keeps_the_addresses() {
    let mut board = target();
    board.b.set(reg::CR1, 0);
    assert_eq!((board.b.read(reg::OAR1), board.b.read(reg::OAR2)), (OAR1, OAR2));
}

/// The controller writes to an EEPROM and reads the bytes back, in the
/// sequences of the figures in RM section 28.3.5.
#[test]
fn a_controller_writes_and_reads_an_eeprom() {
    let mut board = board();
    board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(0xC3).until(BTF);
    board.stop();
    assert_eq!(board.memory(0x0120, 2), [0x5A, 0xC3]);
    board.read_from(0x0120).addressed();
    assert_eq!(board.take(), 0x5A);
    board.clear(reg::CR1, ACK).or(reg::CR1, STOP);
    assert_eq!(board.take(), 0xC3);
    board.idle().no_findings();
}

/// With ENDUAL the target answers both addresses, and DUALF tells the second
/// until the transfer ends or another begins.
///
/// RM section 28.5.4, ENDUAL: "1: In 7-bit address mode, both OAR1 and OAR2 are
/// recognised." Section 28.5.7, DUALF: "0: the received address matches OAR1;
/// 1: Received address matches OAR2. This register is cleared by hardware when
/// a stop condition or a repeated start condition is generated".
#[test]
fn a_target_answers_its_second_address() {
    let mut board = target();
    let script = board.script(|c| async move {
        c.start().await;
        let first = c.send(SECOND + 1).await;
        let byte = c.receive(false).await;
        c.start().await;
        let second = c.send(FIRST).await;
        c.start().await;
        let third = c.send(SECOND).await;
        c.stop().await;
        (first, byte, second, third)
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, DUALF | BUSY | TRA));
    board.send(0x6B).until(AF);
    board.b.set(reg::SR1, 0);
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY), "the first address");
    board.wait(1).until(ADDR);
    assert_eq!(board.sr(), (ADDR, DUALF | BUSY));
    assert_eq!(board.done(&script), (true, 0x6B, true, true));
    assert_eq!(board.sr(), (STOPF, 0));
    board.no_findings();
}

/// RM section 28.5.4, ENDUAL: "0: in 7-bit address mode, only OAR1 is
/// recognised".
#[test]
fn a_target_ignores_its_second_address_without_endual() {
    let mut board = target();
    board.b.set(reg::OAR2, u32::from(SECOND));
    let script = board.script(|c| async move {
        c.start().await;
        let answer = c.send(SECOND).await;
        c.stop().await;
        answer
    });
    assert!(!board.done(&script));
    assert_eq!(board.sr(), (0, 0));
}

/// A 10-bit address, its headers for a write and a read, and its other byte.
const TEN: u32 = 0x2A7;
const HEADER: u8 = 0b1111_0100;
const LOW: u8 = 0xA7;

/// The board with the I2C listening to [`TEN`], and to a second address that
/// 10-bit mode has no use for.
fn ten_bit_target() -> Board {
    let mut board = target();
    board.b.set(reg::OAR1, 0x4000 | ADDMODE | TEN);
    board
}

/// A 10-bit target answers a header with its two highest bits, and a second
/// byte with the others. ADDR is set after the second one.
///
/// RM figure 28-4: "S Header A Address A DATA1 A", with "EV1: ADDR = 1" after
/// "Address A".
#[test]
fn a_target_receives_at_a_10_bit_address() {
    let mut board = ten_bit_target();
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(HEADER).await, c.send(LOW).await, c.send(0x5A).await];
        c.stop().await;
        answers
    });
    // The header takes nine clocks and its ACK is over by the tenth.
    let start = board.edges(board.sda, 0).len();
    while board.edges(board.scl, 0).len() < start + 20 {
        board.wait(10);
        assert_eq!(board.b.read(reg::SR1), 0, "no flag for the header");
    }
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY));
    assert_eq!(board.take(), 0x5A);
    assert_eq!(board.done(&script), [true; 3]);
    assert_eq!(board.sr(), (STOPF, 0));
    board.no_findings();
}

/// After its address a 10-bit target answers a repeated START's header for a
/// read, and sends.
///
/// RM figure 28-3: "S Header A Address A", "SR1 address A DATA1 A", with EV1
/// after each.
#[test]
fn a_target_sends_from_a_10_bit_address() {
    let mut board = ten_bit_target();
    let script = board.script(|c| async move {
        c.start().await;
        let write = [c.send(HEADER).await, c.send(LOW).await];
        c.start().await;
        (write, c.send(HEADER | 1).await, c.receive_all(2).await)
    });
    board.addressed().wait(1);
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | TRA));
    board.send(0x5A).send(0xC3);
    assert_eq!(board.done(&script), ([true; 2], true, vec![0x5A, 0xC3]));
    board.no_findings();
}

/// A 10-bit target ignores other addresses: those with another header or second
/// byte, the header for a read without its address before it, and the 7-bit
/// ones.
///
/// RM section 28.5.3, ADDMODE: "1: 10-bit slave address (not responding to a
/// 7-bit address)". Section 28.5.4 has ENDUAL for "7-bit address mode". The
/// header for a read alone names no target (UM10204 rev 7.0 section 3.1.11).
#[test]
fn a_10_bit_target_ignores_other_addresses() {
    let mut board = ten_bit_target();
    let script = board.script(|c| async move {
        c.start().await;
        let header = c.send(HEADER | 2).await;
        c.start().await;
        let low = (c.send(HEADER).await, c.send(LOW + 1).await);
        c.start().await;
        let read = c.send(HEADER | 1).await;
        c.start().await;
        let second = c.send(SECOND).await;
        c.start().await;
        let seven = c.send(LOW & !1).await;
        c.stop().await;
        (header, low, read, second, seven)
    });
    assert_eq!(board.done(&script), (false, (true, false), false, false, false));
    assert_eq!(board.sr(), (0, 0));
}

/// A 7-bit target does not answer the header of a 10-bit address. RM section
/// 28.5.3, ADDMODE: "0: 7-bit slave address (does not respond to a 10-bit
/// address)".
#[test]
fn a_7_bit_target_ignores_a_10_bit_address() {
    let mut board = target();
    board.b.set(reg::OAR1, 0x4000 | TEN & !1);
    let script = board.script(|c| async move {
        c.start().await;
        let answer = c.send(HEADER).await;
        c.stop().await;
        answer
    });
    assert!(!board.done(&script));
}

/// Take a byte of the I2C's from SCL's falls on, as a target that answers with
/// an ACK.
async fn take(c: Controller) -> u8 {
    let mut byte = 0;
    for _ in 0..8 {
        edge(c, Level::High).await;
        byte = byte << 1 | u8::from(c.cx.level(c.sda_net) == Level::High);
        edge(c, Level::Low).await;
    }
    c.sda(false);
    edge(c, Level::High).await;
    edge(c, Level::Low).await;
    c.sda(true);
    byte
}

/// Give the I2C a byte, as a target.
async fn give(c: Controller, byte: u8) {
    for index in (0..8).rev() {
        c.sda(byte >> index & 1 != 0);
        edge(c, Level::High).await;
        edge(c, Level::Low).await;
    }
    c.sda(true);
    edge(c, Level::High).await;
    edge(c, Level::Low).await;
}

/// Wait for SCL to change to `level`.
async fn edge(c: Controller, level: Level) {
    while c.cx.level(c.scl_net) == level {
        c.cx.changed(c.scl_net).await;
    }
    while c.cx.level(c.scl_net) != level {
        c.cx.changed(c.scl_net).await;
    }
}

/// A controller sends a 10-bit address in two bytes: ADD10 comes after the
/// first and ADDR after the second. To read, it sends a repeated START and the
/// header again, with ADDR after that.
///
/// RM section 28.3.5.3: "The ADDR10 bit is set in hardware and an interrupt is
/// generated if the ITEVTEN bit is set. The master device then waits for a read
/// of the SR1 register, followed by a second address byte written to the DR",
/// and "Then a start condition is re-sent followed by the header byte
/// (11110xx1)."
#[test]
fn a_controller_sends_a_10_bit_address() {
    let mut board = board();
    let script = board.script(|c| async move {
        edge(c, Level::Low).await;
        let address = [take(c).await, take(c).await];
        // The clock of the repeated START.
        edge(c, Level::High).await;
        edge(c, Level::Low).await;
        let header = take(c).await;
        give(c, 0x5A).await;
        (address, header)
    });
    board.wait(200);
    board.or(reg::CR2, ITEVTEN).address(u32::from(HEADER)).until(ADD10);
    assert_eq!(board.sr(), (ADD10, BUSY | MSL));
    assert!(board.wait(1).b.requests(IRQ));
    board.wait(1000);
    assert_eq!(board.b.read(reg::SR1), ADD10, "SCL is held low for the second byte");
    board.b.set(reg::DR, u32::from(LOW));
    assert_eq!(board.b.read(reg::SR1), 0, "ADD10 is cleared");
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | MSL | TRA));
    board.address(u32::from(HEADER) | 1).until(ADDR);
    assert_eq!(board.sr(), (ADDR, BUSY | MSL));
    board.or(reg::CR1, STOP);
    assert_eq!(board.take(), 0x5A);
    assert_eq!(board.done(&script), ([HEADER, LOW], HEADER | 1));
    board.idle().no_findings();
}

/// A header or a second byte that no target answers sets AF, and ADD10 or ADDR
/// stay clear. RM section 28.5.6, ADD10: "This register is not set after a NACK
/// is received."
#[test]
fn a_10_bit_address_without_an_answer_sets_af() {
    let mut board = board();
    board.address(u32::from(HEADER)).until(AF);
    assert_eq!(board.b.read(reg::SR1), AF);
    board.stop();
    board.b.set(reg::SR1, 0);
    let now = board.now();
    board.script(|c| async move {
        edge(c, Level::Low).await;
        take(c).await;
    });
    board.b.at(now + 200);
    board.address(u32::from(HEADER)).until(ADD10);
    board.b.set(reg::DR, u32::from(LOW));
    board.until(AF);
    assert_eq!(board.b.read(reg::SR1), AF);
    board.stop().no_findings();
}

/// The second byte of the address needs a read of I2C_SR1 before it. RM section
/// 28.5.6, ADD10: "A write operation to the I2C_DR register will clear this bit
/// after the software reads the I2C_SR1 register".
#[test]
fn a_second_address_byte_without_reading_sr1_is_a_fault() {
    let mut board = board();
    board.script(|c| async move {
        edge(c, Level::Low).await;
        take(c).await;
    });
    board.wait(200);
    board.address(u32::from(HEADER)).wait(2000);
    let text = board.b.refused(reg::DR, u32::from(LOW));
    assert!(text.contains("without reading I2C_SR1"), "{text}");
}

/// I2C2 is another I2C, here a target on PB8 and PB9 in AF13, with interrupt 24
/// (RM section 12.1.3) and the DMA requests 17 and 18.
///
/// RM section 10.1.3: "010001: I2C2_RD", "010010: I2C2_WR".
#[test]
fn i2c2_receives_with_the_dma() {
    const I2C2: u32 = 0x4000_5800;
    let mut board = board_on(chip(I2C2), 1, true);
    board.b.or(RCC_APBENR1, 1 << 22).or(RCC_AHBENR, 1).or(0x4002_1040, 1);
    let moder = board.b.mcu.read(GPIOB, Size::Word).unwrap();
    for (address, value) in [
        (GPIOB + 0x04, 0b11 << 8),                    // OTYPER: open drain
        (GPIOB + 0x24, 0xDD),                         // AFRH: AF13
        (GPIOB, moder & !(0xF << 16) | 0b1010 << 16), // MODER: alternate
        (0x4001_0008, 17),                            // SYSCFG_CFGR3: DMA1_MAP
        (0x4002_0010, I2C2 + reg::DR),                // DMA_CPAR1
        (0x4002_0014, 0x2000_0100),                   // DMA_CMAR1
        (0x4002_000C, 2),                             // DMA_CNDTR1
        (0x4002_0008, 1 << 7 | 1),                    // DMA_CCR1: MINC and EN
    ] {
        board.poke(address, value);
    }
    let pins = ["PB8", "PB9"].map(|pin| board.b.mcu.pad(pin).unwrap());
    let rails = board.b.mcu.rails;
    let pull = board.b.mcu.sim.add_component("R", None);
    board.b.mcu.sim.set_rails(pull, rails);
    for net in pins {
        let driver = board.b.mcu.sim.build(pull).add_driver(net, Electrical::PLACEHOLDER);
        board.b.mcu.sim.drive(driver, Drive::PullUp);
    }
    [board.scl, board.sda] = pins;
    board.wait(10);
    board.b.set(reg::CR2, 8 | DMAEN | ITEVTEN).set(reg::OAR1, OAR1).set(reg::CR1, PE | ACK);
    board.wait(10);
    assert_eq!(board.sr(), (0, 0), "the bus is idle");
    let script = board.script(|c: Controller| async move {
        c.start().await;
        let answers = [c.send(FIRST).await, c.send(0x5A).await, c.send(0xC3).await];
        c.stop().await;
        answers
    });
    board.until(ADDR);
    assert!(board.wait(1).b.requests(24));
    board.addressed();
    assert_eq!(board.done(&script), [true; 3]);
    assert_eq!(board.b.mcu.read(0x2000_0100, Size::Half), Ok(0xC35A));
    board.no_findings();
}

/// What the PY32F040's I2C has and the model does not is refused, and so are
/// the reserved bits of RM sections 28.5.1 to 28.5.4.
///
/// Section 28.5.4 has OA2MSK in the figure of I2C_OAR2, but not in the table of
/// its bits, which has them as reserved.
#[test]
fn unmodelled_settings_are_faults() {
    let mut board = board_on(chip(I2C), 1, true);
    for (offset, value, expected) in [
        (reg::CR1, SMBUS, "SMBus mode"),
        (reg::CR1, ALERT, "SMBus mode"),
        (reg::CR1, ENPEC, "packet error checking"),
        (reg::CR1, 1 << 2, "a reserved bit of I2C_CR1"),
        (reg::CR1, 1 << 14, "a reserved bit of I2C_CR1"),
        (reg::CR2, 1 << 6, "a reserved bit of I2C_CR2"),
        (reg::OAR1, u32::from(FIRST), "clearing bit 14 of I2C_OAR1"),
        (reg::OAR1, 0x4001, "a reserved bit of I2C_OAR1"),
        (reg::OAR1, 0x4400, "a reserved bit of I2C_OAR1"),
        (reg::OAR1, 0xC400, "a reserved bit of I2C_OAR1"),
        (reg::OAR2, 1 << 8, "address mask (OA2MSK)"),
        (reg::OAR2, 1 << 11, "a reserved bit of I2C_OAR2"),
    ] {
        let text = board.b.refused(offset, value);
        assert!(text.contains(expected), "{offset:#x}: {text}");
    }
}
