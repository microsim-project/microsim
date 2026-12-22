//! The I2C as one of two controllers on the bus, against sections 25.3.6.1 and
//! 25.3.6.3 of the PY32F030 Reference Manual V1.6 ("RM") and section 3.1 of
//! NXP's I²C specification, UM10204 rev 7.0.
//!
//! The other controller, from `microsim-logic`, sends its START within the hold
//! time of the I2C's, and pulls SCL low half as long after it. Its clock is as
//! fast as the I2C's, so the two run as one.

use microsim_logic::i2c::testing::Controller;

use super::*;

/// Wait for the I2C's START, and join it.
async fn join(c: Controller) {
    while c.cx.level(c.sda_net) == Level::High {
        c.cx.changed(c.sda_net).await;
    }
    c.sda(false);
    c.wait().await;
    c.scl(false);
    c.wait().await;
}

/// The controller that sends a 1 where the other sends a 0 loses the bus. ARLO
/// is set, MSL and TRA are clear, and the other's transfer goes on undisturbed.
/// START waits for the bus to be idle.
///
/// RM section 25.3.6.3: "The I2C interface automatically returns to slave mode
/// (MSL bit is cleared)", "Hardware release bus". UM10204 section 3.1.8: "No
/// information is lost during the arbitration process."
#[test]
fn a_controller_that_sends_the_first_1_loses_the_bus() {
    let mut board = board();
    let script = board.script(|c| async move {
        join(c).await;
        let answers = [c.send(WRITE as u8).await, c.send(0x12).await, c.send(0x34).await];
        let last = c.send(0x77).await;
        c.stop().await;
        (answers, last)
    });
    board.wait(200);
    board.address(WRITE | 0x04).until(ARLO);
    assert_eq!(board.sr(), (ARLO, BUSY));
    board.b.set(reg::SR1, 0);
    assert_eq!(board.b.read(reg::SR1), 0, "ARLO is cleared by writing 0");
    board.or(reg::CR1, START).wait(500);
    assert_eq!(board.b.read(reg::SR1), 0, "the bus is busy");
    board.until(SB);
    assert_eq!(board.done(&script), ([true; 3], true));
    board.b.set(reg::DR, 0x42);
    board.until(AF);
    board.stop();
    assert_eq!(board.memory(0x1234, 1), [0x77]);
    board.no_findings();
}

/// A controller that has lost the bus does not answer its own address in the
/// same transfer, but does after a repeated START.
///
/// RM section 25.3.6.3: "it cannot respond to its slave address in the same
/// transfer, but it can respond after the master that wins the bus sends a
/// repeated start condition". UM10204 section 3.1.8 wants a controller to
/// "switch over immediately to its target mode".
#[test]
fn a_controller_that_lost_answers_only_after_a_repeated_start() {
    let mut board = board();
    board.b.set(reg::OAR1, 0x42).set(reg::CR1, PE | ACK);
    let script = board.script(|c| async move {
        join(c).await;
        let first = c.send(0x42).await;
        c.start().await;
        let again = c.send(0x42).await;
        c.stop().await;
        (first, again)
    });
    board.wait(200);
    board.address(0x44).until(ARLO);
    board.until(ADDR);
    assert_eq!(board.sr(), (ARLO | ADDR, BUSY));
    assert_eq!(board.done(&script), (false, true));
    board.no_findings();
}

/// A controller that answers a byte with a NACK loses the bus to one that wants
/// another, and does not get the byte.
///
/// RM section 25.5.4, note 3: "If the ARLO event occurs while processing the
/// ACK pulse, the received byte will not be copied to the data register".
#[test]
fn a_nack_loses_to_an_ack() {
    let mut board = board();
    board.address(WRITE).addressed().send(0).send(0).until(BTF);
    board.stop();
    let script = board.script(|c| async move {
        join(c).await;
        c.send(READ as u8).await;
        c.receive_all(2).await
    });
    board.wait(200);
    board.address(READ).addressed().until(ARLO);
    assert_eq!(board.sr(), (ARLO, BUSY));
    assert_eq!(board.done(&script), [image(0), image(1)]);
    board.no_findings();
}

/// Another controller that pulls SCL low ends the high time of the I2C's clock,
/// and starts its whole low time.
///
/// UM10204 section 3.1.7: "a HIGH to LOW transition on the SCL line causes the
/// controllers concerned to start counting off their LOW period".
#[test]
fn another_controller_cuts_the_high_time_short() {
    let mut board = board();
    board.or(reg::CR1, START).until(SB);
    let from = board.now();
    board.b.set(reg::DR, WRITE);
    board.wait(37 + 20);
    let [scl, _] = board.other;
    board.b.mcu.drive(scl, Drive::Low);
    board.wait(10);
    board.b.mcu.drive(scl, Drive::HighZ);
    board.until(ADDR);
    let edges = board.edges(board.scl, from);
    let [(rise, _), (fall, _), (next, _), (end, _), ..] = edges[..] else { panic!("{edges:?}") };
    assert!((15..25).contains(&(fall - rise)), "{edges:?}");
    // The I2C sees SCL fall an edge of HCLK later.
    assert!((40..43).contains(&(next - fall)), "{edges:?}");
    assert_eq!(end - next, 40, "the next clock is whole");
    board.no_findings();
}

/// A START or STOP of another device in the middle of a byte sets BERR, and the
/// controller carries on.
///
/// RM section 25.3.6.1: "In master mode: the hardware does not release the bus,
/// and does not affect the current transmission status."
#[test]
fn a_start_in_a_controllers_byte_is_a_bus_error() {
    let mut board = board();
    board.or(reg::CR2, ITERREN).or(reg::CR1, START).until(SB);
    board.b.set(reg::DR, 0xFE);
    // SCL rises after 37 cycles, and SDA is read nine later.
    board.wait(37 + 20);
    let [_, sda] = board.other;
    assert_eq!(board.b.read(reg::SR1), 0);
    board.b.mcu.drive(sda, Drive::Low);
    board.wait(5);
    assert_eq!(board.sr(), (BERR, MSL | BUSY));
    assert!(board.b.requests(IRQ));
    board.b.mcu.drive(sda, Drive::HighZ);
    board.until(AF);
    assert_eq!(board.sr(), (BERR | AF, MSL | BUSY));
    board.b.set(reg::SR1, 0);
    board.stop().no_findings();
}

/// ARLO requests the interrupt with ITERREN.
///
/// RM table 25-1.
#[test]
fn losing_the_bus_requests_the_interrupt() {
    let mut board = board();
    board.or(reg::CR2, ITERREN).or(reg::CR1, START).until(SB);
    let [_, sda] = board.other;
    board.b.mcu.drive(sda, Drive::Low);
    board.b.set(reg::DR, 0xFE);
    board.until(ARLO);
    assert!(board.wait(1).b.requests(IRQ));
}

/// A STOP or a repeated START that another device prevents, by holding SDA low,
/// is a fault. A target that sends does so if it did not get a NACK.
///
/// UM10204 section 3.1.8: "There is an undefined condition if the arbitration
/// procedure is still in progress at the moment when one controller sends a
/// repeated START or a STOP condition while the other controller is still
/// sending data."
#[test]
fn a_stop_or_start_against_a_low_sda_is_a_fault() {
    for bit in [STOP, START] {
        let mut board = board();
        board.address(WRITE).addressed().send(0).until(BTF);
        let [_, sda] = board.other;
        board.b.mcu.drive(sda, Drive::Low);
        board.or(reg::CR1, bit);
        let text = board.stopped_within(200);
        assert!(text.contains("another device on the I2C bus prevents"), "{text}");
    }
}
