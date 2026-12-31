//! What the card checks of its host.

use super::*;

/// Section 6.4.1.1: 1 ms and 74 clocks before the first command.
#[test]
fn a_first_command_too_early_is_a_finding() {
    let early = (FindingKind::Protocol, "1 ms before the first command");
    let clocks = (FindingKind::Protocol, "74 clocks before the first command");
    for (wait, count, found) in
        [(ms(1), 74, vec![]), (ms(1), 73, vec![clocks]), (Time::from_us(800), 74, vec![early])]
    {
        let mut rig = Rig::cold().lenient();
        rig.wait(wait);
        rig.clocks(count);
        rig.command(0, 0);
        assert_eq!(rig.argument(8, CONDITION), CONDITION);
        assert_eq!(rig.findings(), found);
    }
}

/// Section 4.4 and figure 3-1: 400 kHz for the identification, then 25 MHz, and
/// 50 MHz in high-speed mode.
#[test]
fn a_clock_too_fast_is_a_finding() {
    let mut rig = Rig::new().lenient();
    assert_eq!(rig.findings(), []);
    rig.half = ns(1249);
    rig.clocks(1);
    let found = (FindingKind::ClockFrequency, "CLK at 400 kHz until the card is identified");
    assert_eq!(rig.findings(), [found]);
    let mut rig = Rig::selected().lenient();
    rig.half = ns(19);
    rig.clocks(1);
    assert_eq!(rig.findings(), [(FindingKind::ClockFrequency, "CLK at 25 MHz")]);
    // Section 4.3.10.1: the card has 8 clocks to change its speed after CMD0.
    let mut rig = Rig::selected().lenient();
    rig.send(&token(0, 0));
    rig.clocks(8);
    assert_eq!(rig.findings(), []);
    rig.clocks(1);
    assert_eq!(rig.findings(), [found]);
}

/// The same after CMD6, and back.
#[test]
fn high_speed_allows_50_mhz() {
    let mut rig = Rig::selected();
    rig.r1(6, 0x80FF_FFF1);
    rig.block(64);
    rig.half = ns(10);
    rig.clocks(2);
    rig.r1(6, 0x80FF_FFF0);
    rig.block(64);
    rig.half = ns(20);
    rig.clocks(2);
    rig.r1(6, 0x80FF_FFF1);
    rig.block(64);
    rig.half = ns(10);
    rig.clocks(2);
    let mut rig = rig.lenient();
    rig.half = ns(9);
    rig.clocks(1);
    assert_eq!(rig.findings(), [(FindingKind::ClockFrequency, "CLK at 50 MHz")]);
}

/// In SPI mode the clocks with CS high are for other parts.
#[test]
fn a_fast_clock_for_another_part_is_no_finding() {
    let mut rig = Rig::on_spi();
    rig.deselect();
    rig.half = ns(10);
    rig.clocks(100);
    rig.half = ns(1250);
    rig.select();
    assert_eq!(rig.ask(8, CONDITION), 0x01);
    let mut rig = rig.lenient();
    rig.half = ns(1000);
    rig.clocks(2);
    let found = (FindingKind::ClockFrequency, "CLK at 400 kHz until the card is identified");
    assert_eq!(rig.findings()[0], found);
}

/// Section 5.3.3 has the sizes of cards, in steps of 512 Kbyte.
#[test]
fn a_size_that_no_card_has_is_refused() {
    for blocks in [0, SDHC_MIN - 1024, SDHC_MIN + 1, 66_945_024 + 1024, u32::MAX] {
        let result = std::panic::catch_unwind(|| drop(Rig::cold_with(blocks, Timing::TYPICAL)));
        assert!(result.is_err(), "{blocks}");
    }
}
