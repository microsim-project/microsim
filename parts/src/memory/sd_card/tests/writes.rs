//! Writes and erases in SD mode: sections 4.3.4 and 4.3.5.

use super::*;

/// The CRC status of a block that was taken, and of one that was not.
const TAKEN: Option<u8> = Some(0b010);
const NOT_TAKEN: Option<u8> = Some(0b101);

/// The card writes the block, holds DAT0 low for that long, and is in the
/// programming state.
#[test]
fn a_block_is_written_over_one_line_or_four() {
    for mut rig in [Rig::selected(), Rig::wide()] {
        assert_eq!(rig.r1(24, 2), TRANSFER);
        assert_eq!(rig.block_send(&pattern(1), false), TAKEN);
        assert!(rig.is_busy());
        assert_eq!(rig.status(), PROGRAMMING);
        rig.wait(ms(4) - Time::from_us(10));
        assert!(rig.is_busy());
        rig.wait(Time::from_us(10));
        assert_eq!(rig.status(), TRANSFER);
        assert!(!rig.is_busy());
        assert_eq!(rig.memory(2), pattern(1));
        assert_eq!((rig.memory(1), rig.memory(3)), (image_block(1), image_block(3)));
        rig.r1(17, 2);
        assert_eq!(rig.block(512), pattern(1));
    }
}

/// Section 4.4: "Without a clock edge, the card [...] will force the DAT line
/// down forever."
#[test]
fn the_end_of_busy_needs_a_clock() {
    let mut rig = Rig::selected();
    rig.r1(24, 0);
    rig.block_send(&pattern(1), false);
    rig.clocks(2);
    rig.wait(ms(100));
    assert_eq!(rig.sim.nets().level(rig.pins.dat[0]), Level::Low);
    rig.clocks(1);
    rig.wait(ns(20));
    assert_eq!(rig.sim.nets().level(rig.pins.dat[0]), Level::High);
}

/// "If the CRC fails, the card shall indicate the failure on the DAT line; the
/// transferred data will be discarded and not be written". Section 4.3: the
/// card moves to the "Transfer State (transfer failed)".
#[test]
fn a_block_with_a_wrong_crc_is_not_written() {
    for mut rig in [Rig::selected(), Rig::wide()] {
        rig.r1(24, 1);
        assert_eq!(rig.block_send(&pattern(1), true), NOT_TAKEN);
        assert!(!rig.is_busy());
        assert_eq!(rig.status(), TRANSFER);
        assert_eq!(rig.memory(1), image_block(1));
    }
}

/// Section 4.3.3: each line ends with an end bit of 1, and here DAT0 has a 0.
#[test]
fn a_block_without_its_end_bit_is_not_written() {
    for mut rig in [Rig::selected(), Rig::wide()] {
        rig.r1(24, 1);
        assert_eq!(rig.block_send_with(&pattern(1), false, 0b1110), NOT_TAKEN);
        assert_eq!(rig.memory(1), image_block(1));
    }
}

/// CMD25 writes blocks until CMD12, and ACMD22 tells how many (table 4-31).
/// Table 4-35: the card is in the receive-data state until CMD12, and programs
/// after it.
#[test]
fn a_multiple_write_goes_on_until_cmd12() {
    let mut rig = Rig::wide();
    rig.app(23, 3);
    assert_eq!(rig.r1(25, 1), TRANSFER);
    for seed in 0..3 {
        assert_eq!(rig.block_send(&pattern(seed), false), TAKEN);
        assert!(rig.is_busy());
        assert_eq!(rig.status(), RECEIVING);
        rig.wait(ms(4));
        assert_eq!(rig.status(), RECEIVING | READY_FOR_DATA);
    }
    assert_eq!(rig.r1(12, 0), RECEIVING | READY_FOR_DATA);
    assert!(rig.is_busy());
    assert_eq!(rig.status(), PROGRAMMING);
    rig.wait(ms(4));
    assert_eq!(rig.status(), TRANSFER);
    for seed in 0..3 {
        assert_eq!(rig.memory(1 + u32::from(seed)), pattern(seed));
    }
    rig.app(22, 0);
    assert_eq!(rig.block(4), [0, 0, 0, 3]);
    rig.r1(24, 1);
    rig.block_send(&pattern(4), false);
    rig.wait(ms(4));
    rig.app(22, 0);
    assert_eq!(rig.block(4), [0, 0, 0, 1]);
}

/// "All further transmitted blocks (in multiple block write mode) will be
/// ignored." ACMD22 counts those "without errors".
#[test]
fn blocks_after_one_with_a_wrong_crc_are_ignored() {
    let mut rig = Rig::selected();
    rig.r1(25, 0);
    assert_eq!(rig.block_send(&pattern(0), false), TAKEN);
    rig.wait(ms(4));
    rig.clocks(2);
    assert_eq!(rig.block_send(&pattern(1), true), NOT_TAKEN);
    rig.clocks(2);
    assert_eq!(rig.block_send(&pattern(2), false), None);
    rig.r1(12, 0);
    rig.wait(ms(4));
    assert_eq!((rig.memory(0), rig.memory(1)), (pattern(0), image_block(1)));
    rig.app(22, 0);
    assert_eq!(rig.block(4), [0, 0, 0, 1]);
}

/// Section 4.3: "All data write commands can be aborted any time by the stop
/// command". The block that it cuts short is not written.
#[test]
fn cmd12_within_a_block_drops_it() {
    let mut rig = Rig::selected();
    rig.r1(24, 0);
    rig.clock_with(None, Some(0));
    for _ in 0..100 {
        rig.clock_with(None, Some(1));
    }
    rig.r1(12, 0);
    rig.wait(ms(4));
    assert_eq!(rig.status(), TRANSFER);
    assert_eq!(rig.memory(0), image_block(0));
    rig.r1(24, 0);
    assert_eq!(rig.block_send(&pattern(1), false), TAKEN);
}

/// Table 4-42: OUT_OF_RANGE, for a write that starts beyond the end, and for
/// one that comes to it.
#[test]
fn a_write_beyond_the_end_is_out_of_range() {
    let mut rig = Rig::selected();
    assert_eq!(rig.r1(24, SDHC_MIN), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.status(), TRANSFER);
    rig.r1(25, SDHC_MIN - 1);
    assert_eq!(rig.block_send(&pattern(1), false), TAKEN);
    rig.wait(ms(4));
    rig.clocks(2);
    assert_eq!(rig.block_send(&pattern(2), false), None);
    assert_eq!(rig.r1(12, 0), RECEIVING | READY_FOR_DATA | OUT_OF_RANGE);
    assert_eq!(rig.memory(SDHC_MIN - 1), pattern(1));
}

/// Section 4.3: with CMD7 of another card, the card "will switch to the
/// Disconnect State and will release the DAT line", goes on, and with its own
/// will "reactivate the busy indication".
#[test]
fn a_card_goes_on_writing_when_it_is_deselected() {
    let mut rig = Rig::selected();
    rig.r1(24, 0);
    rig.block_send(&pattern(1), false);
    rig.command(7, 0);
    assert!(!rig.is_busy());
    assert_eq!(rig.status(), DISCONNECTED);
    assert_eq!(rig.r1(7, rig.address), DISCONNECTED);
    assert!(rig.is_busy());
    assert_eq!(rig.status(), PROGRAMMING);
    rig.command(7, 0);
    rig.wait(ms(4));
    assert_eq!(rig.status(), STAND_BY);
    assert_eq!(rig.r1(7, rig.address), STAND_BY);
    assert_eq!(rig.status(), TRANSFER);
}

/// CMD32, CMD33 and CMD38 erase the blocks from the first to the last. Table
/// 5-17: they are zeros after it.
#[test]
fn an_erase_leaves_zeros() {
    let mut rig = Rig::selected();
    assert_eq!(rig.r1(32, 1), TRANSFER);
    assert_eq!(rig.r1(33, 2), TRANSFER);
    // "An out of sequence command (except SEND_STATUS)".
    assert_eq!(rig.status(), TRANSFER);
    assert_eq!(rig.r1(38, 0), TRANSFER);
    assert!(rig.is_busy());
    assert_eq!(rig.status(), PROGRAMMING);
    rig.wait(ms(250));
    assert_eq!(rig.status(), TRANSFER);
    let blocks: Vec<_> = (0..4).map(|address| rig.memory(address)).collect();
    assert_eq!(blocks, [image_block(0), vec![0; 512], vec![0; 512], image_block(3)]);
}

/// "If an erase (CMD38) or address setting (CMD32, 33) command is received out
/// of sequence, the card shall set the ERASE_SEQ_ERROR bit in the status
/// register and reset the whole sequence."
#[test]
fn an_erase_out_of_sequence_is_an_error() {
    let error = TRANSFER | ERASE_SEQ_ERROR;
    let mut rig = Rig::selected();
    assert_eq!(rig.r1(38, 0), error);
    assert_eq!(rig.r1(33, 0), error);
    assert_eq!(rig.r1(32, 0), TRANSFER);
    assert_eq!(rig.r1(38, 0), error);
    assert_eq!(rig.r1(33, 0), error);
    assert_eq!(rig.r1(32, 0), TRANSFER);
    assert_eq!(rig.r1(32, 0), error);
    assert_eq!(rig.r1(33, 0), error);
    assert_eq!(rig.memory(0), image_block(0));
}

/// "The card shall set the ERASE_RESET status bit in the status register, reset
/// the erase sequence and execute the last command."
#[test]
fn another_command_ends_the_sequence_of_an_erase() {
    let mut rig = Rig::selected();
    rig.r1(32, 0);
    rig.r1(33, 0);
    assert_eq!(rig.r1(16, 512), TRANSFER | ERASE_RESET);
    assert_eq!(rig.status(), TRANSFER);
    assert_eq!(rig.r1(38, 0), TRANSFER | ERASE_SEQ_ERROR);
}

/// Table 4-42: ERASE_PARAM, "an invalid selection of write-blocks for erase",
/// and OUT_OF_RANGE.
#[test]
fn an_erase_of_no_range_is_an_error() {
    let mut rig = Rig::selected();
    rig.r1(32, 2);
    rig.r1(33, 1);
    assert_eq!(rig.r1(38, 0), TRANSFER | ERASE_PARAM);
    assert_eq!(rig.r1(32, SDHC_MIN), TRANSFER | OUT_OF_RANGE);
    rig.r1(32, 2);
    assert_eq!(rig.r1(33, SDHC_MIN), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.r1(38, 0), TRANSFER | ERASE_SEQ_ERROR);
    assert_eq!(rig.memory(2), image_block(2));
}

/// Section 4.3: "Resetting a card (using CMD0 or CMD15) will terminate any
/// pending or active programming operation. This may destroy the data contents
/// on the card."
#[test]
fn a_reset_of_a_card_that_writes_stops_the_run() {
    for index in [0, 15] {
        let mut rig = Rig::selected();
        rig.r1(24, 0);
        rig.block_send(&pattern(1), false);
        rig.command(index, rig.address);
        let what = "what a card holds that is reset while it writes or erases";
        assert_eq!(rig.undefined(), what);
    }
}

/// Section 4.3.3: data is safe without power "during all the conditions except
/// write or erase operations".
#[test]
fn a_loss_of_power_keeps_what_is_written() {
    for (wait, is_safe) in [(ms(4), true), (ms(3), false)] {
        let mut rig = Rig::selected();
        rig.r1(24, 0);
        rig.block_send(&pattern(1), false);
        rig.wait(wait);
        rig.sim.source_set(rig.supply, 0.0);
        rig.wait(ms(10));
        rig.sim.source_set(rig.supply, 3.3);
        rig.wait(ms(1));
        if !is_safe {
            let what = "what a card holds that lost its power while it wrote or erased";
            assert_eq!(rig.undefined(), what);
            continue;
        }
        rig.half = ns(1250);
        rig.clocks(74);
        rig.identify();
        rig.r1(7, rig.address);
        rig.r1(17, 0);
        assert_eq!(rig.block(512), pattern(1));
    }
}
