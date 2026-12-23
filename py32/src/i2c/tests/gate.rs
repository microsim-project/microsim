//! What the I2C does without its clock, once RCC_APBENR1 has stopped it. RM
//! section 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual
//! peripherals and memories can be stopped at any time to reduce power
//! consumption".

use microsim_core::FindingKind;

use super::*;

const I2CEN: u32 = 1 << 21;

/// SCL and SDA stand still without the clock, and the transfer goes on where it
/// was. That is a finding.
#[test]
fn a_transfer_stands_still_without_the_clock() {
    // The edges of SCL and SDA of an address, with the clock off for `off`
    // cycles after `after`.
    let edges = |after: u64, off: u64| {
        let mut board = board();
        board.b.mcu.sim.allow(FindingKind::ClockStopped);
        let start = board.now();
        board.address(WRITE);
        if off != 0 {
            let stop = start + after;
            assert_eq!(board.b.clocks(RCC_APBENR1, 0, stop), Ok(()));
            assert_eq!(board.b.clocks(RCC_APBENR1, I2CEN, stop + off), Ok(()));
        }
        board.addressed();
        board.send(0x12).send(0x34).send(0x5A).until(BTF);
        let nets = [board.scl, board.sda].map(|net| board.edges(net, start));
        board.stop();
        assert_eq!(board.memory(0x1234, 1), [0x5A]);
        assert_eq!(board.b.stopped().len(), usize::from(off != 0));
        (start, nets)
    };
    let (start, whole) = edges(0, 0);
    for after in [300, 333, 370] {
        let late = |(at, level)| (if at > start + after { at + 1000 } else { at }, level);
        let expected = whole.clone().map(|net| net.into_iter().map(late).collect::<Vec<_>>());
        assert_eq!(edges(after, 1000), (start, expected), "{after}");
    }
}

/// An I2C that takes part in no transfer may lose its clock, with PE set too.
/// It then does not see what others do on the bus (RM section 25.5.6: BUSY is
/// set and cleared "by hardware" that has no clock).
#[test]
fn an_idle_i2c_may_lose_its_clock() {
    let mut board = board();
    let now = board.now();
    assert_eq!(board.b.clocks(RCC_APBENR1, 0, now), Ok(()));
    board.wait(1);
    // A START, a clock of SCL and a STOP.
    for (line, drive) in [(1, Drive::Low), (0, Drive::Low), (0, Drive::HighZ), (1, Drive::HighZ)] {
        let driver = board.other[line];
        board.b.mcu.sim.drive(driver, drive);
        board.wait(50);
    }
    let now = board.now();
    assert_eq!(board.b.clocks(RCC_APBENR1, I2CEN, now), Ok(()));
    assert_eq!(board.wait(5).sr(), (0, 0));
    board.address(WRITE).addressed().send(0x12).send(0x34).send(0x5A).until(BTF);
    board.stop();
    assert_eq!(board.memory(0x1234, 1), [0x5A]);
    board.no_findings();
}

/// The phase of a divided PCLK is not modelled.
#[test]
fn a_transfer_on_a_divided_pclk_keeps_its_clock() {
    let mut board = board_with(true);
    board.b.mcu.write(0x4002_1008, Size::Word, 0b100 << 12).unwrap(); // RCC_CFGR: PPRE
    board.b.set(reg::CR2, 4).set(reg::CCR, 20).set(reg::TRISE, 5).set(reg::CR1, PE);
    board.or(reg::CR1, START);
    let now = board.now();
    let text = board.b.clocks(RCC_APBENR1, 0, now).unwrap_err();
    assert!(text.contains("a busy I2C with an APB prescaler above 1"), "{text}");
}
