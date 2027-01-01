//! Tests of the PY32F032's I2C interface against the PY32F032 Reference Manual
//! (Chinese) V0.3 ("RM"). It is on PB6 and PB7 in AF6 (PY32F032 Datasheet V0.11
//! table 3-4). What it shares with the PY32F030's, the PY32F031's and the
//! PY32F040's is tested there.

use microsim_stm32::Config;

use super::f040::{edge, take};
use super::*;
use crate::py32f032;

/// The address bytes for a write in I2C_OAR1, I2C_OAR2 and I2C_OAR3.
const FIRST: u8 = 0x42;
const SECOND: u8 = 0x94;
const THIRD: u8 = 0x58;

/// The interrupt of the errors. RM section 12.1.3.
const ERRORS_IRQ: u32 = 24;

/// The board of the PY32F030's tests with a PY32F032.
fn board() -> Board {
    let mut board = board_on(Bench::with(Config::new(py32f032::device()), I2C), 6, true);
    board.b.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::TRISE, 9).set(reg::CR1, PE);
    board
}

/// The board with the I2C listening to its three addresses.
fn target() -> Board {
    let mut board = board();
    for (offset, address) in [(reg::OAR1, FIRST), (reg::OAR2, SECOND), (reg::OAR3, THIRD)] {
        let enable = if offset == reg::OAR1 { 0 } else { ENDUAL };
        board.b.set(offset, u32::from(address) | enable);
    }
    board.b.set(reg::CR1, PE | ACK);
    board
}

/// Address the target with `byte` for a write. Returns I2C_SR2 with ADDR set,
/// or `None` if it does not answer.
pub(super) fn answer(board: &mut Board, byte: u8) -> Option<u32> {
    let script = board.script(move |c| async move {
        c.start().await;
        let answer = c.send(byte).await;
        c.stop().await;
        answer
    });
    // Nine clocks of 80 cycles, and some for the START.
    let end = board.now() + 1000;
    let mut found = None;
    while found.is_none() && board.now() < end {
        board.wait(10);
        if board.b.read(reg::SR1) & ADDR != 0 {
            found = Some(board.b.read(reg::SR2));
        }
    }
    assert_eq!(board.done(&script), found.is_some());
    board.b.set(reg::CR1, PE | ACK);
    found
}

/// RM section 26.4: every register is 0 after reset, but I2C_TRISE, which is
/// 0x82.
#[test]
fn the_registers_have_their_reset_values() {
    let mut board = target();
    board.b.set(reg::CR1, SWRST).set(reg::CR1, 0);
    for register in F032_REGISTERS {
        assert_eq!(Some(board.b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 26.3.5.
#[test]
fn a_controller_writes_and_reads_an_eeprom() {
    let mut board = board();
    board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(0xC3).until(BTF);
    board.stop();
    assert_eq!(board.memory(0x0120, 2), [0x5A, 0xC3]);
    board.read_from(0x0120).addressed();
    assert_eq!(board.take(), 0x5A);
    board.no_findings();
}

/// RM table 26-1: SBIE for SB, ADDRIE for ADDR, STOPIE for STOPF, BTFIE for
/// BTF, RXIE for RxNE and TXIE for TxE, which are in I2C_CR2's bits 16 to 23
/// (section 26.4.2). ITERREN has the errors on the other interrupt.
#[test]
fn each_event_has_an_enable_of_its_own() {
    /// The enables that request the interrupt with the flags that are set.
    fn requested(board: &mut Board) -> u32 {
        let cr2 = board.b.read(reg::CR2);
        let mut found = 0;
        for enable in [16, 17, 18, 19, 20, 22, 23] {
            board.b.set(reg::CR2, cr2 | 1 << enable);
            assert!(!board.wait(2).b.requests(ERRORS_IRQ));
            found |= u32::from(board.b.requests(IRQ)) << enable;
        }
        board.b.set(reg::CR2, cr2);
        assert!(!board.wait(2).b.requests(IRQ));
        found
    }
    let mut board = board();
    board.or(reg::CR1, START).until(SB);
    assert_eq!(requested(&mut board), 1 << 16);
    board.b.read(reg::SR1);
    board.b.set(reg::DR, WRITE);
    board.until(ADDR);
    assert_eq!(requested(&mut board), 1 << 17);
    board.addressed();
    assert_eq!(requested(&mut board), 1 << 23, "TxE");
    board.send(0).until(BTF);
    assert_eq!(requested(&mut board), 1 << 23 | 1 << 18, "TxE and BTF");

    let mut board = target();
    let script = board.script(|c| async move {
        c.start().await;
        c.send(FIRST).await;
        c.send(0x5A).await;
        c.stop().await;
    });
    board.until(ADDR);
    board.b.read(reg::SR2);
    board.until(RXNE);
    assert_eq!(requested(&mut board), 1 << 22);
    board.done(&script);
    board.b.read(reg::DR);
    assert_eq!(requested(&mut board), 1 << 20, "STOPF");

    // A target answers the header of a 10-bit address.
    let mut board = self::board();
    let script = board.script(|c| async move {
        edge(c, Level::Low).await;
        take(c).await
    });
    board.wait(200).address(0b1111_0100).until(ADD10);
    assert_eq!(requested(&mut board), 1 << 19);
    assert_eq!(board.done(&script), 0b1111_0100);
}

/// RM table 26-1 and section 26.4.2: ITERREN is for AF, on the interrupt of the
/// errors.
#[test]
fn iterren_requests_the_interrupt_of_the_errors() {
    let mut board = board();
    board.or(reg::CR2, ITERREN).address(0x20).until(AF);
    board.wait(2);
    assert_eq!((board.b.requests(IRQ), board.b.requests(ERRORS_IRQ)), (false, true));
}

/// RM section 26.4.10: ENTRIPLE has the I2C answer I2C_OAR3's address, and
/// section 26.4.7: DUALF and TRIPLEF tell which it was.
#[test]
fn a_target_answers_three_addresses() {
    for (address, flag) in [(FIRST, 0), (SECOND, DUALF), (THIRD, TRIPLEF)] {
        let mut board = target();
        assert_eq!(answer(&mut board, address), Some(BUSY | SBUSY | flag), "{address:#x}");
        assert_eq!(board.b.read(reg::SR2), 0, "the STOP clears it");
        board.no_findings();
    }
    let mut board = target();
    assert_eq!(answer(&mut board, 0x30), None);
    board.b.set(reg::OAR3, u32::from(THIRD));
    assert_eq!(answer(&mut board, THIRD), None, "ENTRIPLE is off");
}

/// RM section 26.4.4: OA2MSK n leaves ADD2[n:1] out, and 7 answers any address
/// but the reserved ones, 0000xxx and 1111xxx.
#[test]
fn oa2msk_leaves_low_bits_of_the_second_address_out() {
    for mask in 0..8_u32 {
        let mut board = target();
        board.b.set(reg::OAR2, u32::from(SECOND) | mask << 8 | ENDUAL).set(reg::OAR3, 0);
        for bit in 1..8 {
            let address = SECOND ^ 1 << bit;
            let expected = (bit <= mask).then_some(BUSY | SBUSY | DUALF);
            assert_eq!(answer(&mut board, address), expected, "{mask} {address:#x}");
        }
        assert!(answer(&mut board, SECOND).is_some());
    }
    // Without a mask, a reserved address is as any other.
    for address in [0x0E, 0xF2] {
        for mask in 0..8 {
            let mut board = target();
            board.b.set(reg::OAR2, u32::from(address) | mask << 8 | ENDUAL);
            assert_eq!(answer(&mut board, address).is_some(), mask == 0, "{mask} {address:#x}");
        }
    }
}

/// RM section 26.4.7: SBUSY is set as a START is detected with MSL at 0, and
/// cleared by an address that does not match or a STOP.
#[test]
fn sbusy_tells_that_a_target_is_at_work() {
    let mut board = target();
    let script = board.script(|c| async move {
        c.start().await;
        let answer = c.send(0x30).await;
        c.stop().await;
        answer
    });
    while board.b.read(reg::SR2) & SBUSY == 0 {
        board.wait(1);
    }
    let start = board.now();
    assert_eq!(board.b.read(reg::SR2), BUSY | SBUSY);
    while board.b.read(reg::SR2) & SBUSY != 0 {
        board.wait(1);
    }
    // The address has eight clocks of 80 cycles.
    assert!((600..=720).contains(&(board.now() - start)));
    assert_eq!(board.b.read(reg::SR2), BUSY, "not its address");
    assert!(!board.done(&script));

    let mut board = self::board();
    board.address(WRITE).until(ADDR);
    assert_eq!(board.b.read(reg::SR2) & (MSL | SBUSY), MSL);
}

/// RM section 26.4.3: with ADDMODE the I2C answers 10-bit addresses alone.
#[test]
fn a_target_answers_a_10_bit_address() {
    let mut board = target();
    board.b.set(reg::OAR1, ADDMODE | 0x2A7);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(0b1111_0100).await, c.send(0xA7).await, c.send(0x5A).await];
        c.stop().await;
        answers
    });
    board.until(ADDR);
    board.b.read(reg::SR2);
    assert_eq!(board.take(), 0x5A);
    assert_eq!(board.done(&script), [true; 3]);
    board.no_findings();
}

/// RM sections 26.3.4 and 26.4.2: FREQ is 4 MHz at least, and 8 MHz in fast
/// mode.
#[test]
fn freq_has_a_least_value_in_each_mode() {
    for (divider, freq, ccr, fine) in [
        (0b100, 4, 20, true),
        (0b101, 2, 10, false),
        (0, 8, FS | 7, true),
        (0b100, 4, FS | 4, false),
    ] {
        let mut board = board();
        board.b.set(reg::CR1, 0);
        board.poke(0x4002_1008, divider << 12); // RCC_CFGR: PPRE
        board.b.set(reg::CR2, freq).set(reg::CCR, ccr).set(reg::TRISE, 2);
        board.b.set(reg::CR1, PE | START);
        if fine {
            board.until(SB);
        } else {
            let text = board.stopped_within(1000);
            assert!(text.contains("FREQ below the least"), "{text}");
        }
    }
}

/// RM section 26.3.8, with requests 0F for the RX and 10h for the TX (section
/// 10.1.3). With LAST the DMA's last byte gets a NACK.
#[test]
fn the_dma_moves_a_controllers_bytes() {
    const DIR: u32 = 1 << 5;
    const MINC: u32 = 1 << 10;
    let mut board = board();
    board.b.or(RCC_AHBENR, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
    for (address, value) in [
        (0x4001_0008, 0x3F << 16 | 0x0F | 0x10 << 8), // SYSCFG_CFGR3: channels 1 and 2
        (0x2000_0100, 0x6655_0005),
        (0x2000_0200, 0),
        (0x4002_000C, 2), // DMA channel 1: two bytes from I2C_DR
        (0x4002_0010, I2C + reg::DR),
        (0x4002_0014, 0x2000_0200),
        (0x4002_0008, MINC),
        (0x4002_0008, MINC | 1),
        (0x4002_0020, 4), // channel 2: four bytes to it
        (0x4002_0024, I2C + reg::DR),
        (0x4002_0028, 0x2000_0100),
        (0x4002_001C, MINC | DIR),
        (0x4002_001C, MINC | DIR | 1),
    ] {
        board.poke(address, value);
    }
    board.or(reg::CR2, DMAEN).address(WRITE).until(ADDR);
    board.addressed().until(BTF);
    board.stop();
    assert_eq!(board.memory(0x0500, 2), [0x55, 0x66]);
    board.clear(reg::CR2, DMAEN).read_from(0x0500);
    board.or(reg::CR2, DMAEN | LAST).addressed();
    board.wait(2000).or(reg::CR1, STOP);
    board.idle();
    assert_eq!(board.b.mcu.read(0x2000_0200, Size::Word), Ok(0x6655));
    board.no_findings();
}

/// RM section 26.4: what is reserved, and the wake-up from Stop mode.
#[test]
fn what_the_model_does_not_have_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, WUPEN, "WUPEN"),
        (reg::CR1, SMBUS, "reserved"),
        (reg::CR1, PEC, "reserved"),
        (reg::CR1, 1 << 20, "reserved"),
        (reg::CR2, 1 << 9, "reserved"),
        (reg::CR2, 1 << 10, "reserved"),
        (reg::CR2, 1 << 21, "reserved"),
        (reg::CR2, 1 << 24, "reserved"),
        (reg::OAR1, 1 << 14, "reserved"),
        (reg::OAR2, 1 << 11, "reserved"),
        (reg::OAR3, 1 << 8, "reserved"),
        (reg::CCR, 1 << 12, "reserved"),
        (reg::TRISE, 1 << 13, "reserved"),
    ] {
        let mut board = board();
        board.b.set(reg::CR1, 0);
        let text = board.b.refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
    // The time limit of a wake-up has no effect without one.
    let mut board = board();
    assert_eq!(board.b.set(reg::CR1, WKUP | PE).read(reg::CR1), WKUP | PE);
}
