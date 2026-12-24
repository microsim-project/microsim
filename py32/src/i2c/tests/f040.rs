//! Tests of the PY32F040's I2C interfaces against the PY32F040 Reference Manual
//! V0.2 ("RM"). I2C1 is on PB6 and PB7 in AF1 (PY32F040 Datasheet V1.1 table
//! 3-4). What it shares with the PY32F030's is tested there.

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
        (reg::OAR1, 0x4000 | ADDMODE, "10-bit addresses"),
        (reg::OAR1, 0x4001, "a reserved bit of I2C_OAR1"),
        (reg::OAR1, 0x4400, "a reserved bit of I2C_OAR1"),
        (reg::OAR2, 1 << 8, "address mask (OA2MSK)"),
        (reg::OAR2, 1 << 11, "a reserved bit of I2C_OAR2"),
    ] {
        let text = board.b.refused(offset, value);
        assert!(text.contains(expected), "{offset:#x}: {text}");
    }
}
