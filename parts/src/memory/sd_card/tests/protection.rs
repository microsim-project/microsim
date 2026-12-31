//! The write protection and the lock: sections 4.3.6 and 4.3.7, and the CSD
//! that CMD27 writes.

use super::*;

const TAKEN: Option<u8> = Some(0b010);
/// The bits of byte 14 of the CSD: table 5-4.
const COPY: u8 = 1 << 6;
const PERMANENT: u8 = 1 << 5;
const TEMPORARY: u8 = 1 << 4;
/// The modes of CMD42: table 4-6.
const SET: u8 = 1;
const CLEAR: u8 = 2;
const LOCK: u8 = 4;
const UNLOCK: u8 = 0;
const ERASE: u8 = 8;
/// An SDSC card of 32 Mbyte, whose groups have 4096 blocks.
const SMALL: u32 = 65_536;
const GROUP: u32 = 4096 * 512;

/// The card's CSD with `flags` in byte 14.
fn csd_with(rig: &mut Rig, flags: u8) -> Vec<u8> {
    let mut csd = rig.csd();
    csd[14] = flags;
    csd_seal(&mut csd);
    csd
}

fn csd_seal(csd: &mut [u8]) {
    let bits = csd[..15].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
    csd[15] = crc7(bits, 120) << 1 | 1;
}

/// The data of CMD42.
fn lock_data(mode: u8, password: &[u8]) -> Vec<u8> {
    [&[mode, password.len() as u8], password].concat()
}

impl Rig {
    fn standard() -> Rig {
        let mut rig = Rig::cold_with(SMALL, Timing::TYPICAL);
        rig.start();
        rig
    }

    /// Write the CSD, and return the status after it.
    fn csd_write(&mut self, csd: &[u8]) -> u32 {
        assert_eq!(self.r1(27, 0), TRANSFER);
        assert_eq!(self.block_send(csd, false), TAKEN);
        self.wait(ms(4));
        self.status()
    }

    /// Send CMD42, and return the status after it, once the card is not busy.
    fn lock(&mut self, mode: u8, password: &[u8]) -> u32 {
        let data = lock_data(mode, password);
        self.r1(16, data.len() as u32);
        self.r1(42, 0);
        assert_eq!(self.block_send(&data, false), TAKEN);
        self.wait(ms(250));
        self.status()
    }

    /// Whether the card takes a write of the block at `address`, and the status
    /// after it.
    fn writes(&mut self, address: u32) -> (bool, u32) {
        assert_eq!(self.r1(24, address), TRANSFER);
        assert_eq!(self.block_send(&pattern(1), false), TAKEN);
        let is_busy = self.is_busy();
        self.wait(ms(4));
        (is_busy, self.status())
    }
}

/// Table 5-16: COPY, PERM_WRITE_PROTECT and TMP_WRITE_PROTECT are writable. "It
/// does not require a previous block length setting" (section 4.3.4).
#[test]
fn cmd27_writes_the_csd() {
    for width in [1, 4] {
        let mut rig = if width == 1 { Rig::selected() } else { Rig::wide() };
        let csd = csd_with(&mut rig, COPY | TEMPORARY);
        assert_eq!(rig.csd_write(&csd), TRANSFER);
        assert_eq!(rig.csd(), csd);
        rig.power_cycle();
        rig.start();
        assert_eq!(rig.csd(), csd);
        // "This bit can be set and reset."
        let csd = csd_with(&mut rig, COPY);
        assert_eq!(rig.csd_write(&csd), TRANSFER);
        assert_eq!(rig.csd(), csd);
    }
}

/// The card is busy with it: table 4-35 has the state rcv, and prg after it.
#[test]
fn a_write_of_the_csd_takes_time() {
    let mut rig = Rig::selected();
    let csd = csd_with(&mut rig, TEMPORARY);
    rig.r1(27, 0);
    assert_eq!(rig.status(), RECEIVING | READY_FOR_DATA);
    rig.block_send(&csd, false);
    assert!(rig.is_busy());
    assert_eq!(rig.status(), PROGRAMMING);
}

/// Table 4-42: CSD_OVERWRITE is for a read-only section that "does not match
/// the card content" and for "an attempt to reverse the copy (set as original)
/// or permanent WP (unprotected) bits".
#[test]
fn cmd27_does_not_change_what_is_fixed() {
    let mut rig = Rig::selected();
    let csd = csd_with(&mut rig, COPY | PERMANENT);
    rig.csd_write(&csd);
    for flags in [COPY, PERMANENT, 0, COPY | PERMANENT | 1 << 2, COPY | PERMANENT | 1 << 7] {
        let changed = csd_with(&mut rig, flags);
        assert_eq!(rig.csd_write(&changed), TRANSFER | CSD_OVERWRITE, "{flags:#x}");
        assert_eq!(rig.csd(), csd);
    }
    let mut changed = csd.clone();
    changed[9] ^= 1;
    csd_seal(&mut changed);
    assert_eq!(rig.csd_write(&changed), TRANSFER | CSD_OVERWRITE);
    assert_eq!(rig.csd(), csd);
}

/// Table 5-4: FILE_FORMAT_GRP and FILE_FORMAT are "R/W(1)" on a card of
/// standard capacity.
#[test]
fn an_sdsc_card_has_a_file_format() {
    let mut rig = Rig::standard();
    let csd = csd_with(&mut rig, 0x84);
    assert_eq!(rig.csd_write(&csd), TRANSFER);
    assert_eq!(rig.csd(), csd);
    let changed = csd_with(&mut rig, 0x08);
    assert_eq!(rig.csd_write(&changed), TRANSFER | CSD_OVERWRITE);
    let changed = csd_with(&mut rig, 0x86);
    assert_eq!(rig.csd_write(&changed), TRANSFER | CSD_OVERWRITE);
}

/// "The checksum has to be recalculated by the host for any CSD modification"
/// (section 5.3.2), and nothing says what comes of a wrong one.
#[test]
fn a_csd_with_a_wrong_crc_stops_the_run() {
    let mut rig = Rig::selected();
    let mut csd = csd_with(&mut rig, TEMPORARY);
    csd[15] ^= 2;
    rig.r1(27, 0);
    rig.block_send(&csd, false);
    assert_eq!(rig.undefined(), "a CMD27 whose CSD has a wrong CRC7");
}

/// Section 5.3.2: "all write and erase commands for this card are" disabled.
/// Section 4.3.4: "the card shall set the WP_VIOLATION bit", and table 4-42 has
/// WP_ERASE_SKIP for a protected card "was erased".
#[test]
fn a_protected_card_is_neither_written_nor_erased() {
    for flags in [TEMPORARY, PERMANENT] {
        let mut rig = Rig::selected();
        let csd = csd_with(&mut rig, flags);
        rig.csd_write(&csd);
        assert_eq!(rig.writes(1), (false, TRANSFER | WP_VIOLATION));
        assert_eq!(rig.status(), TRANSFER, "cleared by read");
        rig.r1(32, 0);
        rig.r1(33, 3);
        rig.r1(38, 0);
        rig.wait(ms(250));
        assert_eq!(rig.status(), TRANSFER | WP_ERASE_SKIP);
        assert_eq!(rig.memory(1), image_block(1));
        rig.r1(17, 1);
        assert_eq!(rig.block(512), image_block(1));
    }
}

/// Table 4-26: CMD28 "sets the write protection bit of the addressed group",
/// and CMD29 clears it. The least significant bit of CMD30's 32 is that of the
/// first addressed group.
#[test]
fn groups_of_an_sdsc_card_are_protected() {
    let mut rig = Rig::standard();
    assert_eq!(rig.r1(28, GROUP + 0x200), TRANSFER);
    assert!(rig.is_busy());
    assert_eq!(rig.status(), PROGRAMMING);
    rig.wait(ms(4));
    let bits = |rig: &mut Rig, address: u32| {
        assert_eq!(rig.r1(30, address), TRANSFER);
        u32::from_be_bytes(rig.block(4).try_into().unwrap())
    };
    assert_eq!(bits(&mut rig, 0), 0b10);
    assert_eq!(bits(&mut rig, GROUP), 0b1);
    assert_eq!(bits(&mut rig, 2 * GROUP), 0);
    assert_eq!(rig.writes(GROUP - 512), (true, TRANSFER));
    assert_eq!(rig.writes(GROUP), (false, TRANSFER | WP_VIOLATION));
    assert_eq!(rig.writes(2 * GROUP - 512), (false, TRANSFER | WP_VIOLATION));
    assert_eq!(rig.writes(2 * GROUP), (true, TRANSFER));
    rig.power_cycle();
    rig.start();
    assert_eq!(bits(&mut rig, 0), 0b10);
    assert_eq!(rig.r1(29, 2 * GROUP - 1), TRANSFER);
    rig.wait(ms(4));
    assert_eq!(bits(&mut rig, 0), 0);
    assert_eq!(rig.writes(GROUP), (true, TRANSFER));
    for index in 28..=30 {
        assert_eq!(rig.r1(index, SMALL * 512), TRANSFER | OUT_OF_RANGE);
    }
}

/// Section 5.3.2: WP_GRP_SIZE counts erase sectors, SECTOR_SIZE write blocks,
/// and these have 1024 bytes on a card of 2 Gbyte.
#[test]
fn a_group_is_twice_as_large_with_write_blocks_of_1024_bytes() {
    let mut rig = Rig::cold_with(SDSC_MAX, Timing::TYPICAL);
    rig.start();
    rig.r1(28, 0);
    rig.wait(ms(4));
    assert_eq!(rig.writes(2 * GROUP - 512), (false, TRANSFER | WP_VIOLATION));
    assert_eq!(rig.writes(2 * GROUP), (true, TRANSFER));
}

/// Section 4.3.5.1: protected sectors "shall be left intact and only the
/// non-protected sectors shall be erased. The WP_ERASE_SKIP status bit in the
/// status register shall be set."
#[test]
fn an_erase_skips_what_is_protected() {
    let mut rig = Rig::standard();
    rig.writes(GROUP);
    rig.writes(2 * GROUP);
    rig.r1(28, GROUP);
    rig.wait(ms(4));
    let erase = |rig: &mut Rig, first: u32, last: u32| {
        rig.r1(32, first);
        rig.r1(33, last);
        rig.r1(38, 0);
        rig.wait(ms(250));
        rig.status()
    };
    assert_eq!(erase(&mut rig, 0x200, 2 * GROUP), TRANSFER | WP_ERASE_SKIP);
    assert_eq!((rig.memory(0), rig.memory(1)), (image_block(0), vec![0; 512]));
    assert_eq!((rig.memory(4096), rig.memory(8192)), (pattern(1), vec![0; 512]));
    assert_eq!(erase(&mut rig, 0, GROUP - 1), TRANSFER);
    assert_eq!(erase(&mut rig, 2 * GROUP, 2 * GROUP), TRANSFER);
    assert_eq!(erase(&mut rig, 2 * GROUP - 1, 2 * GROUP), TRANSFER | WP_ERASE_SKIP);
}

/// Section 4.3.14: on a card of high capacity "issuing CMD28, CMD29 and CMD30
/// generates the ILLEGAL_COMMAND error."
#[test]
fn an_sdhc_card_has_no_groups() {
    for index in 28..=30 {
        let mut rig = Rig::selected();
        assert_eq!(rig.command(index, 0), None);
        assert_eq!(rig.status(), TRANSFER | ILLEGAL_COMMAND);
        let mut rig = Rig::on_spi_ready();
        assert_eq!(rig.ask(index, 0), 0x04);
    }
}

/// A multiple write stops at a protected block, and "all further transmitted
/// blocks" are ignored until CMD12.
#[test]
fn a_multiple_write_stops_where_the_card_is_protected() {
    let mut rig = Rig::standard();
    rig.r1(28, GROUP);
    rig.wait(ms(4));
    rig.r1(25, GROUP - 512);
    assert_eq!(rig.block_send(&pattern(1), false), TAKEN);
    rig.wait(ms(4));
    rig.clocks(2);
    assert_eq!(rig.block_send(&pattern(2), false), TAKEN);
    rig.clocks(2);
    assert_eq!(rig.block_send(&pattern(3), false), None);
    assert_eq!(rig.r1(12, 0) & !READY_FOR_DATA, RECEIVING | WP_VIOLATION);
    rig.wait(ms(4));
    assert_eq!((rig.memory(4095), rig.memory(4096)), (pattern(1), vec![0; 512]));
}

const LOCKED: u32 = TRANSFER | CARD_IS_LOCKED;
const FAILED: u32 = LOCK_UNLOCK_FAILED;

const OLD: &[u8] = b"old";
const NEW: &[u8] = b"longer";
const BOTH: &[u8] = b"oldlonger";

/// What a CMD42 does to a card without a password, to one with [`OLD`] and to
/// one that it locks: the status, and the password from then on.
type Outcomes = [(u32, Option<&'static [u8]>); 3];

const REFUSED: Outcomes =
    [(TRANSFER | FAILED, None), (TRANSFER | FAILED, Some(OLD)), (LOCKED | FAILED, Some(OLD))];

/// Table 4-7, but for the force erase: the modes, with their data.
const CASES: [(u8, &[u8], Outcomes); 13] = [
    (LOCK, OLD, [(TRANSFER | FAILED, None), (LOCKED, Some(OLD)), (LOCKED | FAILED, Some(OLD))]),
    (CLEAR, OLD, [(TRANSFER | FAILED, None), (TRANSFER, None), (TRANSFER, None)]),
    (CLEAR, b"", REFUSED),
    (
        UNLOCK,
        OLD,
        [(TRANSFER | FAILED, None), (TRANSFER | FAILED, Some(OLD)), (TRANSFER, Some(OLD))],
    ),
    (SET, BOTH, [(TRANSFER, Some(BOTH)), (TRANSFER, Some(NEW)), (TRANSFER, Some(NEW))]),
    (SET | LOCK, BOTH, [(LOCKED, Some(BOTH)), (LOCKED, Some(NEW)), (LOCKED, Some(NEW))]),
    // A wrong password.
    (LOCK, NEW, REFUSED),
    (CLEAR, NEW, REFUSED),
    (UNLOCK, NEW, REFUSED),
    (
        SET,
        NEW,
        [(TRANSFER, Some(NEW)), (TRANSFER | FAILED, Some(OLD)), (LOCKED | FAILED, Some(OLD))],
    ),
    // "Other combinations": type 2 of table 4-10.
    (SET | CLEAR, OLD, REFUSED),
    (CLEAR | LOCK, OLD, REFUSED),
    (ERASE | LOCK, OLD, REFUSED),
];

#[test]
fn cmd42_sets_clears_locks_and_unlocks() {
    for (mode, data, outcomes) in CASES {
        for (from, (status, password)) in outcomes.into_iter().enumerate() {
            let mut rig = Rig::selected();
            match from {
                0 => {}
                1 => assert_eq!(rig.lock(SET, OLD), TRANSFER),
                _ => assert_eq!(rig.lock(SET | LOCK, OLD), LOCKED),
            }
            assert_eq!(rig.lock(mode, data), status, "{mode} from {from}");
            // "The card will be locked automatically on the next power up."
            rig.power_cycle();
            rig.start();
            match password {
                None => assert_eq!(rig.status(), TRANSFER, "{mode} from {from}"),
                Some(password) => {
                    assert_eq!(rig.status(), LOCKED, "{mode} from {from}");
                    assert_eq!(rig.lock(UNLOCK, password), TRANSFER, "{mode} from {from}");
                }
            }
        }
    }
}

/// Section 4.3.7.1.4: a password has "up to 16 bytes", and section 4.3.7.2: of
/// 0 "or greater than 128 bits, the card indicates an error." Bits 7 to 4
/// "shall be don't care", and so is what follows the data.
#[test]
fn a_password_has_one_to_sixteen_bytes() {
    let mut rig = Rig::selected();
    assert_eq!(rig.lock(SET, &[7; 17]), TRANSFER | FAILED);
    assert_eq!(rig.lock(SET, &[]), TRANSFER | FAILED);
    assert_eq!(rig.lock(UNLOCK, &[]), TRANSFER | FAILED);
    assert_eq!(rig.lock(0xF0 | SET, &[7; 16]), TRANSFER);
    assert_eq!(rig.lock(SET, &[[7; 16], [8; 16]].concat()), TRANSFER);
    // Of the old one alone, the new one is empty.
    assert_eq!(rig.lock(SET, &[8; 16]), TRANSFER | FAILED);
    let data = [lock_data(LOCK, &[8; 16]), vec![0x55; 14]].concat();
    rig.r1(16, 32);
    rig.r1(42, 0);
    rig.block_send(&data, false);
    rig.wait(ms(4));
    assert_eq!(rig.status(), LOCKED);
}

/// Section 4.3.7.2: "The block length shall be greater than or equal to the
/// required data structure of CMD42; otherwise, the result of CMD42 is
/// undefined".
#[test]
fn a_block_without_all_of_the_password_stops_the_run() {
    let mut rig = Rig::selected();
    rig.r1(16, 4);
    rig.r1(42, 0);
    rig.block_send(&[SET, 3, 1, 2], false);
    assert_eq!(rig.undefined(), "a CMD42 whose block is shorter than its data");
}

/// Tables 4.3.7-4 and 4.3.7-5: a locked card takes the commands of class 0,
/// CMD16, CMD42, CMD55, ACMD41 and ACMD42, and "other commands" are illegal.
#[test]
fn a_locked_card_keeps_its_data() {
    for index in [6, 17, 18, 24, 25, 27, 28, 29, 30, 32, 33, 38, 56] {
        let mut rig = Rig::selected();
        rig.lock(SET | LOCK, b"x");
        assert_eq!(rig.command(index, 0), None, "{index}");
        assert_eq!(rig.status(), LOCKED | ILLEGAL_COMMAND, "{index}");
    }
    // Section 4.3.1: "A locked card will responds to ACMD6 as illegal command."
    for index in [6, 13, 22, 23, 51] {
        let mut rig = Rig::selected();
        rig.lock(SET | LOCK, b"x");
        assert_eq!(rig.r1(55, rig.address), LOCKED | APP_CMD);
        assert_eq!(rig.command(index, 0), None, "{index}");
        assert_eq!(rig.status(), LOCKED | ILLEGAL_COMMAND, "{index}");
    }
    let mut rig = Rig::selected();
    rig.lock(SET | LOCK, b"x");
    assert_eq!(rig.app(42, 0), LOCKED | APP_CMD);
    assert_eq!(rig.r1(16, 2), LOCKED);
    rig.csd();
    // A CMD0 "is up to implementation" for the lock. Here it stays.
    rig.restart();
    assert_eq!(rig.status(), LOCKED);
    // The memory is as it was.
    assert_eq!(rig.lock(UNLOCK, b"x"), TRANSFER);
    rig.r1(17, 1);
    assert_eq!(rig.block(512), image_block(1));
}

/// A CMD0 locks a card that has a password: "Only if PWD=0, the card shall be
/// unlocked after power on and CMD0" (section 4.3.7.1.5).
#[test]
fn a_reset_locks_a_card_with_a_password() {
    let mut rig = Rig::selected();
    assert_eq!(rig.lock(SET, b"x"), TRANSFER);
    rig.restart();
    assert_eq!(rig.status(), LOCKED);
}

/// Section 4.3.7.3.1: "ALL THE CARD CONTENT WILL BE ERASED including the PWD",
/// and table 4-8: with the temporary and the group protection. The card "shall
/// keep its locked state during the erase execution".
#[test]
fn a_force_erase_unlocks_the_card_and_erases_all() {
    let mut rig = Rig::standard();
    rig.r1(28, 0);
    rig.wait(ms(4));
    let csd = csd_with(&mut rig, COPY | TEMPORARY);
    rig.csd_write(&csd);
    rig.lock(SET | LOCK, b"x");
    rig.r1(16, 1);
    rig.r1(42, 0);
    assert_eq!(rig.block_send(&[ERASE], false), TAKEN);
    rig.wait(ms(249));
    assert_eq!(rig.status(), PROGRAMMING | CARD_IS_LOCKED);
    rig.wait(ms(1));
    assert_eq!(rig.status(), TRANSFER);
    assert_eq!(rig.memory(1), [0; 512]);
    assert_eq!(rig.csd()[14], COPY);
    rig.r1(16, 512);
    assert_eq!(rig.writes(0), (true, TRANSFER));
    rig.power_cycle();
    rig.start();
    assert_eq!(rig.status(), TRANSFER);
}

/// "An attempt to force erase on an unlocked card will fail", and table 4-8:
/// "A priority is given to Permanent Write Protect from force erase."
#[test]
fn a_force_erase_needs_a_locked_card_without_permanent_protection() {
    let mut rig = Rig::selected();
    assert_eq!(rig.lock(ERASE, &[]), TRANSFER | FAILED);
    rig.lock(SET, b"x");
    assert_eq!(rig.lock(ERASE, &[]), TRANSFER | FAILED);
    let csd = csd_with(&mut rig, PERMANENT);
    rig.csd_write(&csd);
    rig.lock(LOCK, b"x");
    assert_eq!(rig.lock(ERASE, &[]), LOCKED | FAILED);
    assert_eq!(rig.memory(1), image_block(1));
}

/// Section 7.2.10: "Usage of card lock and unlock commands in SPI mode is
/// identical to SD mode", with the result in CMD13. Figure 7-10 has the bits of
/// its second byte. Section 7.2.8: a locked card rejects what is "other than
/// Class 0 or 7 commands".
#[test]
fn the_card_is_locked_over_spi() {
    let mut rig = Rig::on_spi_ready();
    let lock = |rig: &mut Rig, mode: u8, password: &[u8]| {
        let data = lock_data(mode, password);
        assert_eq!(rig.ask(16, data.len() as u32), 0x00);
        assert_eq!(rig.ask(42, 0), 0x00);
        assert_eq!(rig.data_send(0xFE, &data), 0b00101);
        rig.wait(ms(4));
        rig.ask(13, 0);
        rig.bytes(1)[0]
    };
    assert_eq!(lock(&mut rig, LOCK, b"x"), 0x02);
    assert_eq!(lock(&mut rig, SET | LOCK, b"x"), 0x01);
    assert_eq!(rig.ask(17, 0), 0x04);
    assert_eq!(rig.ask(58, 0), 0x00);
    rig.bytes(4);
    assert_eq!(rig.ask(9, 0), 0x00);
    assert_eq!(rig.data(16)[0], 0x40);
    assert_eq!(lock(&mut rig, UNLOCK, b"y"), 0x03);
    assert_eq!(lock(&mut rig, UNLOCK, b"x"), 0x00);
    assert_eq!(rig.ask(17, 0), 0x00);
}

/// Section 7.2.4: errors such as a "write protect violation" are "detected
/// during programming", and the data response token has a write error. Figure
/// 7-10: "out of range | csd overwrite", and "wp erase skip".
#[test]
fn the_card_is_protected_over_spi() {
    let mut rig = Rig::on_spi_ready();
    let status = |rig: &mut Rig| {
        assert_eq!(rig.ask(13, 0), 0x00);
        rig.bytes(1)[0]
    };
    let program = |rig: &mut Rig, csd: &[u8]| {
        assert_eq!(rig.ask(27, 0), 0x00);
        assert_eq!(rig.data_send(0xFE, csd), 0b00101);
        rig.wait(ms(4));
    };
    rig.ask(9, 0);
    let mut csd = rig.data(16);
    let original = csd.clone();
    csd[14] = COPY | TEMPORARY;
    csd_seal(&mut csd);
    program(&mut rig, &csd);
    assert_eq!(status(&mut rig), 0x00);
    program(&mut rig, &original);
    assert_eq!(status(&mut rig), 0x80);
    rig.ask(24, 1);
    assert_eq!(rig.data_send(0xFE, &pattern(1)), 0b01101);
    assert_eq!(status(&mut rig), 0x20);
    rig.ask(32, 0);
    rig.ask(33, 1);
    rig.ask(38, 0);
    rig.wait(ms(250));
    rig.exchange(0xFF);
    assert_eq!(status(&mut rig), 0x02);
    assert_eq!(status(&mut rig), 0x00);
}
