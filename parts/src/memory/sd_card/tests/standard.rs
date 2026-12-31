//! Cards of standard capacity, SDSC: section 4.3.14.

use super::registers::field;
use super::*;

/// 32 Mbyte, 1 Gbyte and 2 Gbyte.
const SMALL: u32 = 65_536;
const GBYTE: u32 = 2_097_152;

impl Rig {
    /// A card of `blocks` in the transfer state.
    fn of(blocks: u32) -> Rig {
        let mut rig = Rig::cold_with(blocks, Timing::TYPICAL);
        rig.start();
        rig
    }
}

/// Table 5-4, and section 5.3.2: "BLOCKNR = (C_SIZE+1) * MULT", where MULT is 4
/// times 2 to the power of C_SIZE_MULT, and blocks of 1024 bytes for more than
/// 1 Gbyte.
#[test]
fn the_csd_of_version_1_has_the_size_of_the_card() {
    for (blocks, length, factor, c_size, c_size_mult) in [
        (4, 9, 1, 0, 0),
        (16_384, 9, 1, 4095, 0),
        (SMALL, 9, 1, 4095, 2),
        // The example of the section has a C_SIZE_MULT of 3.
        (2001 * 32, 9, 1, 4001, 2),
        (GBYTE, 9, 1, 4095, 7),
        (GBYTE + 1024, 10, 2, 2048, 7),
        (SDSC_MAX, 10, 2, 4055, 7),
    ] {
        assert_eq!((c_size + 1) * (4 << c_size_mult) * factor, blocks);
        let csd = Rig::of(blocks).csd();
        let fields = [
            (127, 126, 0b00),
            (125, 120, 0),
            (119, 112, 0x0E),
            (111, 104, 0),
            (103, 96, 0x32),
            (83, 80, length),
            (79, 79, 1),
            (78, 74, 0),
            (73, 62, c_size),
            (49, 47, c_size_mult),
            (46, 46, 1),
            (45, 39, 127),
            (38, 32, 31),
            (31, 31, 1),
            (30, 29, 0),
            (28, 26, 0b010),
            (25, 22, length),
            (21, 8, 0),
            (0, 0, 1),
        ];
        for (high, low, value) in fields {
            assert_eq!(field(&csd, high, low), value, "{blocks} [{high}:{low}]");
        }
        let bits = csd[..15].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
        assert_eq!(csd[15] >> 1, crc7(bits, 120));
    }
}

/// Table 5-4 has CCC as 01x110110101b, without class 6. Table 4.3.7-4 has that
/// class "accepted if supported" on SDSC cards, and section 5.3.2 the
/// WP_GRP_ENABLE that goes with it. The model's card has the class, and says
/// so.
#[test]
fn the_csd_of_version_1_has_the_class_of_write_protection() {
    assert_eq!(field(&Rig::of(SMALL).csd(), 95, 84), 0b0101_1111_0101);
}

/// Table 4-48 has the largest allocation unit for each capacity.
#[test]
fn the_allocation_unit_follows_the_capacity() {
    for (mbyte, unit) in [(64, 6), (65, 7), (256, 7), (257, 8), (512, 8), (513, 9), (1024, 9)] {
        let mut rig = Rig::of(mbyte * 2048);
        rig.app(13, 0);
        assert_eq!(rig.block(64)[10] >> 4, unit, "{mbyte}");
    }
}

#[test]
#[should_panic(expected = "there is no SD card of 5 blocks")]
fn a_size_that_no_csd_has_is_refused() {
    Rig::cold_with(5, Timing::TYPICAL);
}

/// Between the largest SDSC card and the least SDHC card.
#[test]
#[should_panic(expected = "there is no SD card of 4194304 blocks")]
fn a_size_between_the_capacities_is_refused() {
    Rig::cold_with(4_194_304, Timing::TYPICAL);
}

/// Section 4.2.3: "Standard Capacity SD Memory Card ignores HCS", and "CCS=0
/// means that the card is SDSC". It needs no CMD8.
#[test]
fn a_host_of_version_1_finds_the_card() {
    let mut rig = Rig::cold_with(SMALL, Timing::TYPICAL);
    rig.warm_up();
    assert_eq!(rig.conditions(0x00FF_8000), Some(0x00FF_8000));
    rig.wait(ms(10));
    assert_eq!(rig.conditions(0x00FF_8000), Some(0x80FF_8000));

    let mut rig = Rig::cold_with(SMALL, Timing::TYPICAL);
    rig.warm_up();
    rig.select();
    rig.ask(0, 0);
    rig.ask_app(41, 0);
    rig.wait(ms(10));
    assert_eq!(rig.ask_app(41, 0), 0x00);
    assert_eq!(rig.ask(58, 0), 0x00);
    assert_eq!(rig.bytes(4), [0x80, 0xFF, 0x80, 0]);
}

/// "Argument 0200h is byte address 0200h in the SDSC".
#[test]
fn addresses_are_in_bytes() {
    let mut rig = Rig::of(SMALL);
    assert_eq!(rig.r1(17, 0x200), TRANSFER);
    assert_eq!(rig.block(512), image_block(1));
    assert_eq!(rig.r1(18, 0x400), TRANSFER);
    assert_eq!((rig.block(512), rig.block(512)), (image_block(2), image_block(3)));
    rig.r1(12, 0);
    assert_eq!(rig.r1(24, 0x600), TRANSFER);
    assert_eq!(rig.block_send(&pattern(1), false), Some(0b010));
    rig.wait(ms(4));
    assert_eq!(rig.memory(3), pattern(1));
    assert_eq!(rig.r1(17, SMALL * 512), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.r1(24, SMALL * 512), TRANSFER | OUT_OF_RANGE);
    assert_eq!(rig.r1(17, SMALL * 512 - 512), TRANSFER);
}

/// Table 4-24: CMD16 "sets the block length (in bytes) for all following block
/// commands". Table 4-4: "1-512 bytes".
#[test]
fn a_part_of_a_block_is_read() {
    let mut rig = Rig::of(SMALL);
    assert_eq!(rig.r1(16, 16), TRANSFER);
    rig.r1(17, 0x210);
    assert_eq!(rig.block(16), image_block(1)[16..32]);
    rig.r1(18, 0x3E0);
    assert_eq!(rig.block(16), image_block(1)[480..496]);
    assert_eq!(rig.block(16), image_block(1)[496..]);
    assert_eq!(rig.block(16), image_block(2)[..16]);
    rig.r1(12, 0);
    rig.r1(16, 1);
    rig.r1(17, 0x201);
    assert_eq!(rig.block(1), image_block(1)[1..2]);
}

/// Section 4.3.3: a first block that is misaligned has "ADDRESS_ERROR [...] in
/// the actual response to the command", and "no data is transferred". Table 4-4
/// has the card send data up to the boundary, and the error only in the next
/// response.
#[test]
fn a_read_across_a_boundary_is_an_error() {
    let mut rig = Rig::of(SMALL);
    assert_eq!(rig.r1(17, 1), TRANSFER | ADDRESS_ERROR);
    rig.r1(16, 100);
    assert_eq!(rig.r1(17, 412), TRANSFER);
    assert_eq!(rig.block(100), image_block(0)[412..]);
    assert_eq!(rig.r1(18, 413), TRANSFER | ADDRESS_ERROR);
    // "The card shall detect a block misalignment at the beginning of the first
    // misaligned block, set the ADDRESS_ERROR [...], abort transmission and
    // wait in the Data State for a stop command."
    rig.r1(18, 312);
    assert_eq!(rig.block(100), image_block(0)[312..412]);
    assert_eq!(rig.block(100), image_block(0)[412..]);
    rig.wait(ms(1));
    assert_eq!(rig.block_now(100).unwrap(), image_block(1)[..100]);
    for _ in 0..4 {
        rig.block(100);
    }
    rig.wait(ms(1));
    assert_eq!(rig.block_now(100), None);
    assert_eq!(rig.status(), SENDING | ADDRESS_ERROR);
    assert_eq!(rig.r1(12, 0), SENDING);
    assert_eq!(rig.status(), TRANSFER);
}

/// Table 4-5: with another length "the card indicates BLOCK_LEN_ERROR on the
/// Write command response", and with an address that is no multiple of 512
/// ADDRESS_ERROR.
#[test]
fn a_part_of_a_block_is_not_written() {
    let mut rig = Rig::of(SMALL);
    assert_eq!(rig.r1(24, 0x201), TRANSFER | ADDRESS_ERROR);
    rig.r1(16, 256);
    assert_eq!(rig.r1(24, 0), TRANSFER | BLOCK_LEN_ERROR);
    assert_eq!(rig.r1(25, 0), TRANSFER | BLOCK_LEN_ERROR);
    assert_eq!(rig.status(), TRANSFER);
    // Lengths that the card has not are not set.
    assert_eq!(rig.r1(16, 513), TRANSFER | BLOCK_LEN_ERROR);
    assert_eq!(rig.r1(16, 0), TRANSFER | BLOCK_LEN_ERROR);
    rig.r1(17, 0);
    assert_eq!(rig.block(256), image_block(0)[..256]);
}

/// "Block length is fixed to 512 bytes regardless CMD16" on a card of high
/// capacity.
#[test]
fn cmd16_does_not_change_the_transfers_of_an_sdhc_card() {
    let mut rig = Rig::selected();
    rig.r1(16, 16);
    rig.r1(17, 1);
    assert_eq!(rig.block(512), image_block(1));
    assert_eq!(rig.r1(24, 1), TRANSFER);
    assert_eq!(rig.block_send(&pattern(1), false), Some(0b010));
}

/// "Default block length is fixed to 512 Bytes", which it is again after CMD0.
#[test]
fn a_reset_restores_the_block_length() {
    let mut rig = Rig::of(SMALL);
    rig.r1(16, 16);
    rig.restart();
    rig.r1(17, 0);
    assert_eq!(rig.block(512), image_block(0));
}

/// Section 5.3.2: with ERASE_BLK_EN "the host can erase one or multiple units
/// of 512 bytes". Section 4.3.5.1 has the card "ignore all LSB's below the
/// WRITE_BL_LEN", which is 1024 on a card of 2 Gbyte, so that it would erase
/// more than the host asked for. The model goes by the former.
#[test]
fn an_erase_has_units_of_512_bytes() {
    for blocks in [SMALL, SDSC_MAX] {
        let mut rig = Rig::of(blocks);
        assert_eq!(rig.r1(32, 0x200), TRANSFER);
        assert_eq!(rig.r1(33, 0x5FF), TRANSFER);
        assert_eq!(rig.r1(38, 0), TRANSFER);
        rig.wait(ms(250));
        assert_eq!(rig.memory(0), image_block(0));
        assert_eq!((rig.memory(1), rig.memory(2)), (vec![0; 512], vec![0; 512]));
        assert_eq!(rig.memory(3), image_block(3));
        assert_eq!(rig.r1(32, 0), TRANSFER);
        if blocks == SMALL {
            assert_eq!(rig.r1(33, blocks * 512), TRANSFER | OUT_OF_RANGE);
        }
    }
}

/// Section 7.2.3: "the size in the data token is determined by the block length
/// set by SET_BLOCKLEN", and figure 7-9 has the address error of R1. The data
/// error token has no bit for it but "Error".
#[test]
fn parts_of_blocks_are_read_over_spi() {
    let mut rig = Rig::cold_with(SMALL, Timing::TYPICAL);
    rig.warm_up();
    rig.select();
    rig.ask(0, 0);
    rig.ask_app(41, 0);
    rig.wait(ms(10));
    rig.ask_app(41, 0);
    assert_eq!(rig.ask(16, 200), 0x00);
    assert_eq!(rig.ask(17, 0x201), 0x00);
    assert_eq!(rig.data(200), image_block(1)[1..201]);
    assert_eq!(rig.ask(17, 313), 0x20);
    assert_eq!(rig.ask(24, 0), 0x40);
    rig.ask(18, 0);
    rig.data(200);
    rig.data(200);
    rig.wait(ms(1));
    let token = (0..9).map(|_| rig.exchange(0xFF)).find(|&byte| byte != 0xFF);
    assert_eq!(token, Some(0x01));
    rig.ask(12, 0);
    rig.ask(16, 512);
    assert_eq!(rig.ask(24, 0x200), 0x00);
    assert_eq!(rig.data_send(0xFE, &pattern(1)), 0b00101);
    assert_eq!(rig.memory(1), pattern(1));
}
