//! Tests of the packet error checking of the PY32F040's I2Cs and of the SMBus
//! mode of its I2C1, against the PY32F040 Reference Manual V0.2 ("RM") and the
//! System Management Bus Specification 2.0 ("SMBus"). When software sets PEC is
//! from RM0383 rev 4 section 18.3.9.

use super::f040::{FIRST, board, chip, target};
use super::*;

/// What a millisecond has of the 8 MHz of HCLK and PCLK.
const MILLISECOND: u64 = 8_000;

const DR: u32 = 0x5A;

/// The packet error code in I2C_SR2.
fn code(board: &mut Board) -> u32 {
    board.b.read(reg::SR2) >> 8
}

/// SMBus section 5.4: the packet error code is "a CRC-8 error-checking byte,
/// calculated on all the message bytes (including addresses and read/write
/// bits)" with "the polynomial, C(x) = x8 + x2 + x1 + 1". RM section 28.5.7:
/// "When ENPEC=1, this register holds the value of the internal PEC."
#[test]
fn a_controller_sends_the_packet_error_code_after_the_last_byte() {
    let mut board = board();
    board.or(reg::CR1, ENPEC).address(WRITE).addressed().send(0x01).send(0x20).send(DR);
    // The TxE event of the last byte.
    board.until(TXE);
    board.or(reg::CR1, PEC).until(BTF);
    assert_eq!(board.b.read(reg::CR1), PE | ENPEC, "PEC is cleared once it was sent");
    board.stop();
    assert_eq!(board.memory(0x0120, 3), [0x5A, 0xBB, image(0x0122)]);
    board.no_findings();
}

/// The code is there without PEC too, and starts anew with a START. Without
/// ENPEC it is 0.
#[test]
fn i2c_sr2_has_the_packet_error_code_of_the_message() {
    let mut board = target();
    board.or(reg::CR1, ENPEC);
    for _ in 0..2 {
        let script = board.script(|c| async move {
            c.start().await;
            c.send(FIRST).await;
            c.send(0x5A).await;
            c.wait().await;
            c.stop().await;
        });
        board.addressed();
        board.take();
        assert_eq!(code(&mut board), 0xF0);
        board.done(&script);
    }
    board.clear(reg::CR1, ENPEC);
    assert_eq!(code(&mut board), 0);
}

/// SMBus section 5.4.1.3: "the PEC is computed over the entire message from the
/// first START condition", without the "Repeated START bits". The controller
/// NACKs the code as it does any last byte.
#[test]
fn a_controller_checks_the_code_of_a_message_with_a_repeated_start() {
    for (sent, is_right) in [(0x2A, true), (0x2B, false)] {
        let mut board = board();
        board.address(WRITE).addressed().send(0x01).send(0x20).send(DR).send(sent).until(BTF);
        board.stop();
        board.wait(6 * MILLISECOND).or(reg::CR1, ENPEC);
        board.read_from(0x0120).addressed();
        assert_eq!(board.take(), DR);
        board.clear(reg::CR1, ACK).or(reg::CR1, PEC | STOP);
        // The code goes to I2C_DR too.
        assert_eq!(board.take(), sent);
        let error = if is_right { 0 } else { PECERR };
        assert_eq!(board.idle().sr().0, error);
        assert_eq!(board.b.read(reg::CR1) & PEC, 0);
        board.b.set(reg::SR1, 0);
        assert_eq!(board.sr().0, 0, "software clears PECERR");
        board.no_findings();
    }
}

/// RM section 28.5.1, POS: "The PEC bit indicates that the next byte received
/// in the shift register is a PEC", and "the PEC bit must be set during the
/// ADDR stretch event after the POS bit is configured".
#[test]
fn with_pos_the_code_is_the_second_byte() {
    for (sent, error) in [(0x2A, 0), (0x2B, PECERR)] {
        let mut board = board();
        board.address(WRITE).addressed().send(0x01).send(0x20).send(DR).send(sent).until(BTF);
        board.stop();
        board.wait(6 * MILLISECOND).or(reg::CR1, ENPEC);
        board.or(reg::CR1, POS).read_from(0x0120).until(ADDR);
        board.or(reg::CR1, PEC);
        board.b.read(reg::SR1);
        board.b.read(reg::SR2);
        board.clear(reg::CR1, ACK).until(BTF);
        board.or(reg::CR1, STOP);
        assert_eq!((board.take(), board.take()), (DR, sent));
        assert_eq!(board.idle().sr().0, error);
        board.no_findings();
    }
}

/// RM section 28.5.6, PECERR: "0: No PEC error, return ACK after receiving PEC
/// (if ACK = 1). 1: There is a PEC error, and NACK is returned after receiving
/// PEC (regardless of the value of ACK)". Table 28-2: it requests the interrupt
/// with ITERREN.
#[test]
fn a_target_answers_a_wrong_code_with_a_nack() {
    for (sent, is_right) in [(0x99, true), (0x98, false)] {
        let mut board = target();
        board.or(reg::CR2, ITERREN).or(reg::CR1, ENPEC);
        let script = board.script(move |c| async move {
            c.start().await;
            let answers =
                [c.send(FIRST).await, c.send(0x5A).await, c.send(0xC3).await, c.send(sent).await];
            c.stop().await;
            answers
        });
        board.addressed();
        assert_eq!((board.take(), board.take()), (0x5A, 0xC3));
        board.or(reg::CR1, PEC);
        assert_eq!(board.take(), sent.into());
        assert_eq!(board.done(&script), [true, true, true, is_right]);
        assert_eq!(board.sr().0 & PECERR != 0, !is_right);
        assert_eq!(board.b.requests(IRQ), !is_right);
        board.no_findings();
    }
}

/// SMBus section 5.4.1.3: "During a slave transmit transfer, the slave
/// transmitter must respond to additional clocks after the last byte transfer
/// and furnish a PEC".
#[test]
fn a_target_sends_the_code_after_its_last_byte() {
    let mut board = target();
    board.or(reg::CR1, ENPEC);
    let script = board.script(|c| async move {
        c.start().await;
        c.send(FIRST).await;
        c.send(0x07).await;
        c.start().await;
        c.send(FIRST + 1).await;
        let bytes = c.receive_all(3).await;
        c.stop().await;
        bytes
    });
    board.addressed();
    assert_eq!(board.take(), 0x07);
    board.addressed().send(0x11).send(0x22).until(TXE);
    board.or(reg::CR1, PEC);
    assert_eq!(board.done(&script), [0x11, 0x22, 0xF9]);
    assert_eq!(board.b.read(reg::CR1) & PEC, 0);
    board.no_findings();
}

/// The I2C in SMBus mode as a target with `bits` of I2C_CR1.
fn smbus(bits: u32) -> Board {
    let mut board = target();
    board.or(reg::CR1, SMBUS | bits);
    board
}

/// Whether the target answers `address`, and its flags once it has.
fn answer(board: &mut Board, address: u8) -> Option<(u32, u32)> {
    let script = board.script(move |c| async move {
        c.start().await;
        let answer = c.send(address).await;
        c.stop().await;
        answer
    });
    for _ in 0..5_000 {
        if board.wait(1).b.read(reg::SR1) & ADDR != 0 {
            let flags = board.sr();
            assert!(board.done(&script));
            return Some(flags);
        }
    }
    assert!(!board.done(&script));
    None
}

/// RM section 28.5.7: SMBDEFAULT is set as "the default address of the SMBus
/// device is received when ENARP=1", and SMBHOST as the "SMBus host address
/// received when SMBTYPE=1 and ENARP=1". SMBus table 4 has them as 1100001 and
/// 0001000.
#[test]
fn with_enarp_a_target_answers_the_default_or_the_hosts_address() {
    let (default, host) = (0b1100_0010, 0b0001_0000);
    for (bits, address, flag) in [
        (ENARP, default, Some(SMBDEFAULT)),
        (ENARP | SMBTYPE, host, Some(SMBHOST)),
        (ENARP, host, None),
        (ENARP | SMBTYPE, default, None),
        (0, default, None),
        (SMBTYPE, host, None),
    ] {
        let flags = answer(&mut smbus(bits), address);
        assert_eq!(flags, flag.map(|flag| (ADDR, BUSY | flag)), "{bits:#x} {address:#x}");
    }
    let mut board = smbus(ENARP);
    assert!(answer(&mut board, default).is_some());
    assert_eq!(board.b.read(reg::SR2), 0, "the STOP clears SMBDEFAULT");
    let flags = answer(&mut smbus(ENARP), FIRST);
    assert_eq!(flags, Some((ADDR, BUSY)), "and its own address still");
}

/// Connect SMBA to PB5 in AF3 (PY32F040 Datasheet V1.1 table 3-4), which the
/// board pulls up, and return it with another device's driver.
fn alert_line(board: &mut Board) -> (NetId, DriverId) {
    let mcu = &mut board.b.mcu;
    for (offset, clear, set) in
        [(0x04, 0, 1 << 5), (0x20, 0xF << 20, 3 << 20), (0, 3 << 10, 2 << 10)]
    {
        let old = mcu.read(GPIOB + offset, Size::Word).unwrap();
        mcu.write(GPIOB + offset, Size::Word, old & !clear | set).unwrap();
    }
    let net = mcu.pad("PB5").unwrap();
    let bench = mcu.sim.add_component("alert", None);
    let rails = mcu.rails;
    mcu.sim.set_rails(bench, rails);
    let pull_up = mcu.sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(pull_up, Drive::PullUp);
    let other = mcu.sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(other, Drive::HighZ);
    (net, other)
}

/// RM section 28.5.1, ALERT: "1: Drive the SMBAlert pin to make it low.
/// Reminder response address header immediately following the ACK signal", and
/// "0: Release the SMBAlert pin to make it high", with a NACK. The address is
/// 0001100 (RM section 28.3.9.5), and SMBALERT tells of it (section 28.5.6).
#[test]
fn a_device_with_an_alert_pulls_smba_low_and_answers_the_response_address() {
    let mut board = smbus(0);
    let (smba, _) = alert_line(&mut board);
    board.wait(1);
    let level = |board: &Board| board.b.mcu.nets().level(smba);
    assert_eq!(level(&board), Level::High);
    assert_eq!(answer(&mut board, 0b0001_1001), None);
    board.or(reg::CR1, ALERT).wait(1);
    assert_eq!(level(&board), Level::Low);
    let script = board.script(|c| async move {
        c.start().await;
        let answer = c.send(0b0001_1001).await;
        let address = c.receive(false).await;
        c.stop().await;
        (answer, address)
    });
    board.until(ADDR);
    assert_eq!(board.sr(), (ADDR | SMBALERT, BUSY | TRA));
    board.clear(reg::CR1, ALERT).send(FIRST.into());
    assert_eq!(board.done(&script), (true, FIRST));
    assert_eq!(level(&board), Level::High);
    board.b.set(reg::SR1, 0);
    assert_eq!(board.sr().0, 0);
    // "Cleared by hardware when PE=0."
    board.or(reg::CR1, ALERT).clear(reg::CR1, PE).wait(1);
    assert_eq!((board.b.read(reg::CR1) & ALERT, level(&board)), (0, Level::High));
}

/// RM section 28.5.6, SMBALERT in "SMBus host mode": "1: SMBAlert alert event
/// generated at the pin".
#[test]
fn a_host_sees_smba_fall() {
    for (bits, flag) in [(SMBTYPE, SMBALERT), (0, 0)] {
        let mut board = smbus(bits);
        let (_, other) = alert_line(&mut board);
        board.wait(2);
        assert_eq!(board.sr().0, 0);
        board.b.mcu.drive(other, Drive::Low);
        board.wait(3);
        assert_eq!(board.sr().0, flag);
        board.b.set(reg::SR1, 0);
        board.wait(3);
        assert_eq!(board.sr().0, 0, "SMBA is still low");
    }
}

/// Run until TIMEOUT is set, and return after how many tenths of a millisecond
/// from now it was.
fn timeout(board: &mut Board) -> u64 {
    let step = MILLISECOND / 10;
    (0..400)
        .find(|_| board.wait(step).b.read(reg::SR1) & TIMEOUT != 0)
        .expect("a time-out within 40 ms")
}

/// RM section 28.5.6, TIMEOUT: "the cumulative clock extension time of the
/// master low exceeds 10ms", and then "in master mode: hardware issues a stop
/// condition". SMBus table 1 has that time as one within a byte, so that the
/// next has 10 ms again.
#[test]
fn a_controller_that_keeps_the_bus_waiting_for_10_ms_times_out_with_a_stop() {
    let mut board = board();
    board.or(reg::CR1, SMBUS).address(WRITE).addressed().until(TXE);
    for byte in [1, 2] {
        board.wait(6 * MILLISECOND);
        assert_eq!(board.sr().0 & TIMEOUT, 0);
        board.b.set(reg::DR, byte);
        board.until(BTF);
    }
    assert!((99..=100).contains(&timeout(&mut board)));
    board.idle();
    assert_eq!(board.sr(), (TIMEOUT, 0));
    let [scl, sda] = [board.scl, board.sda].map(|net| board.b.mcu.nets().level(net));
    assert_eq!((scl, sda), (Level::High, Level::High));
    board.b.set(reg::SR1, 0);
    // It can start again.
    board.address(WRITE).addressed().send(1).send(2).until(BTF);
    board.stop();
    board.no_findings();
}

/// RM section 28.5.6, TIMEOUT: "the duration for which SCL is low has reached
/// 25ms". The STOP follows once the other device lets go of SCL.
#[test]
fn a_controller_times_out_as_another_device_holds_scl_for_25_ms() {
    let mut board = board();
    board.or(reg::CR1, SMBUS | START).until(SB);
    board.b.set(reg::DR, WRITE);
    let [scl, _] = board.other;
    board.wait(100).b.mcu.drive(scl, Drive::Low);
    assert!((249..=250).contains(&timeout(&mut board)));
    assert_eq!(board.sr().1, MSL | BUSY);
    board.b.mcu.drive(scl, Drive::HighZ);
    board.idle();
    assert_eq!(board.sr(), (TIMEOUT, 0));
}

/// RM section 28.5.6, TIMEOUT: "the cumulative clock extension time of the
/// slave low exceeds 25ms", and then "the slave device resets communication and
/// the hardware releases the bus". It adds up over the bytes of a message.
#[test]
fn a_target_that_keeps_the_bus_waiting_for_25_ms_lets_go() {
    let mut board = smbus(0);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(FIRST).await, c.send(1).await, c.send(2).await, c.send(3).await];
        c.stop().await;
        c.start().await;
        let again = c.send(FIRST).await;
        c.stop().await;
        (answers, again)
    });
    board.until(ADDR);
    board.wait(15 * MILLISECOND).addressed().until(BTF);
    assert!((99..=100).contains(&timeout(&mut board)));
    assert_eq!(board.sr().0 & BTF, 0);
    board.b.read(reg::DR);
    board.b.set(reg::SR1, 0);
    // The byte after it finds nobody, and the next START the target again.
    board.addressed();
    assert_eq!(board.done(&script), ([true, true, true, false], true));
}

/// An SCL that is low for 25 ms sets TIMEOUT outside a transfer too, once.
#[test]
fn an_idle_target_times_out_once() {
    let mut board = smbus(0);
    let [scl, _] = board.other;
    board.b.mcu.drive(scl, Drive::Low);
    assert!((249..=250).contains(&timeout(&mut board)));
    board.b.set(reg::SR1, 0);
    board.wait(30 * MILLISECOND);
    assert_eq!(board.sr().0, 0);
}

/// RM section 28.5.6, TIMEOUT: "This function is only available in SMBUS mode."
#[test]
fn without_smbus_mode_there_is_no_time_limit() {
    let mut board = board();
    board.address(WRITE).addressed().wait(40 * MILLISECOND);
    assert_eq!(board.sr(), (TXE, MSL | BUSY | TRA));
}

/// What the manual does not tell of is refused. RM section 28.3.9: "The I2C1
/// module in this project supports SMbus/PMbus functionality."
#[test]
fn combinations_that_the_manual_does_not_describe_are_faults() {
    let mut board = board();
    for (value, expected) in [
        (PE | ENARP, "without SMBUS"),
        (PE | ALERT, "without SMBUS"),
        (PE | SMBUS | SMBTYPE | ALERT, "SMBus host"),
        (PE | PEC, "without ENPEC"),
    ] {
        let text = board.b.refused(reg::CR1, value);
        assert!(text.contains(expected), "{value:#x}: {text}");
    }
    board.or(reg::CR1, ENPEC);
    let text = board.b.refused(reg::CR2, 8 | DMAEN);
    assert!(text.contains("packet error checking with DMA"), "{text}");
    let mut second = chip(0x4000_5800).enable(RCC_APBENR1, 1 << 22);
    second.set(reg::CR1, ENPEC);
    let text = second.refused(reg::CR1, SMBUS);
    assert!(text.contains("SMBus mode"), "{text}");
}
