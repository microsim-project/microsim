//! Reads in SD mode: section 4.3.3.

use super::*;

/// A block has a start bit, its data, a CRC16 on each line and an end bit, and
/// after a single one the card returns to the transfer state.
#[test]
fn a_block_is_read_over_one_line_or_four() {
    for mut rig in [Rig::selected(), Rig::wide()] {
        assert_eq!(rig.r1(17, 2), TRANSFER);
        assert_eq!(rig.status(), SENDING);
        assert_eq!(rig.block(512), image_block(2));
        assert_eq!(rig.status(), TRANSFER);
        assert_eq!(rig.block_now(512), None);
    }
}

/// Section 4.6.2.1: the access time is "between the end bit of the read command
/// and the start bit of the data block", here TAAC, 1 ms.
#[test]
fn a_block_comes_after_the_access_time() {
    let mut rig = Rig::selected();
    rig.send(&token(17, 1));
    let end = rig.sim.now() - rig.half;
    rig.response(6).unwrap();
    rig.wait(end + ms(1) - rig.sim.now() - ns(100));
    assert!(!rig.is_busy());
    assert_eq!(rig.block_now(512), Some(image_block(1)));
    // The next block of several comes as long after the last.
    let mut rig = Rig::selected();
    rig.r1(18, 1);
    rig.block(512);
    assert_eq!(rig.block_now(512), None);
    assert_eq!(rig.block(512), image_block(2));
    rig.r1(12, 0);
}

/// "Blocks will be continuously transferred until a STOP_TRANSMISSION command
/// (CMD12) is issued. [...] The data transfer stops after the end bit of the
/// stop command."
#[test]
fn a_multiple_read_goes_on_until_cmd12() {
    let mut rig = Rig::wide();
    rig.r1(18, 1);
    for address in 1..5 {
        let expected = if address < 4 { image_block(address) } else { vec![0; 512] };
        assert_eq!(rig.block(512), expected);
    }
    rig.wait(ms(1));
    rig.clocks(100);
    assert_eq!(rig.r1(12, 0), SENDING);
    assert_eq!(rig.clock_with(None, None).1, [Level::High; 4]);
    assert_eq!(rig.status(), TRANSFER);
}

/// Table 4-35: CMD7 of another card ends a read too.
#[test]
fn deselecting_the_card_ends_a_read() {
    let mut rig = Rig::selected();
    rig.r1(18, 1);
    rig.wait(ms(1));
    rig.clocks(100);
    rig.command(7, 0);
    rig.wait(ms(1));
    assert_eq!(rig.block_now(512), None);
    assert_eq!(rig.status(), STAND_BY);
}

/// Table 4-42: OUT_OF_RANGE. A read from beyond the end does not start.
/// Section 4.3.3: one that comes to the end sets it, and waits for CMD12.
#[test]
fn a_read_beyond_the_end_is_out_of_range() {
    let mut rig = Rig::selected();
    assert_eq!(rig.r1(17, SDHC_MIN), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.r1(18, u32::MAX), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.status(), TRANSFER);
    assert_eq!(rig.r1(18, SDHC_MIN - 1), TRANSFER);
    assert_eq!(rig.block(512), [0; 512]);
    rig.wait(ms(1));
    assert_eq!(rig.block_now(512), None);
    assert_eq!(rig.r1(12, 0), SENDING | OUT_OF_RANGE);
    assert_eq!(rig.status(), TRANSFER);
}
