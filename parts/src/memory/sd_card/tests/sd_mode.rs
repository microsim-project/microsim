//! Commands in SD mode: identification, the states and the errors.

use super::*;

/// Section 4.2.3 and figure 4-2: CMD8, ACMD41, CMD2 and CMD3 give the card an
/// address, and CMD7 selects it. Table 4-42 numbers the states.
#[test]
fn a_card_is_identified_and_selected() {
    let mut rig = Rig::new();
    assert_eq!(rig.command(0, 0), None);
    rig.identify();
    assert_eq!(rig.status(), STAND_BY);
    assert_eq!(rig.r1(7, rig.address), STAND_BY);
    assert_eq!(rig.status(), TRANSFER);
}

/// Table 4-40: the voltage and the pattern come back, and the bits for the 1.2
/// V and PCIe of an SD Express card are 0. Section 4.2.2: "If the card cannot
/// operate on the supplied voltage, it returns no response and stays in idle
/// state."
#[test]
fn cmd8_is_answered_for_a_voltage_of_the_card() {
    let mut rig = Rig::new();
    assert_eq!(rig.argument(8, 0x15A), 0x15A);
    assert_eq!(rig.argument(8, 0x3000 | 0x15A), 0x15A);
    assert_eq!(rig.command(8, 0x25A), None);
    assert_eq!(rig.command(8, 0x35A), None);
    assert_eq!(rig.argument(8, 0x15A), 0x15A);
}

/// Section 4.2.3: "If HCS is set to 0, SDHC and SDXC Cards never return ready
/// status", and only the first ACMD41 counts. "HCS is ignored by cards, which
/// didn't respond to CMD8." After CMD0, it starts anew.
#[test]
fn a_host_that_does_not_know_high_capacity_never_has_the_card_ready() {
    let mut rig = Rig::new();
    rig.argument(8, CONDITION);
    rig.conditions(0x00FF_8000).unwrap();
    rig.wait(ms(1000));
    assert_eq!(rig.conditions(HIGH_CAPACITY), Some(0x00FF_8000));
    rig.command(0, 0);
    assert_eq!(rig.command(8, 0x25A), None);
    rig.conditions(HIGH_CAPACITY).unwrap();
    rig.wait(ms(1000));
    assert_eq!(rig.conditions(HIGH_CAPACITY), Some(0x00FF_8000));
    rig.command(0, 0);
    rig.initialise();
}

/// Section 4.2.2: with a voltage of zero, "the card does not start
/// initialization and ignores HCS".
#[test]
fn acmd41_without_a_voltage_is_a_query() {
    let mut rig = Rig::new();
    rig.argument(8, CONDITION);
    assert_eq!(rig.conditions(0), Some(0x00FF_8000));
    rig.wait(ms(1000));
    assert_eq!(rig.conditions(HIGH_CAPACITY), Some(0x00FF_8000));
    rig.wait(Timing::TYPICAL.initialisation);
    assert_eq!(rig.conditions(HIGH_CAPACITY), Some(0xC0FF_8000));
}

/// Section 4.2.2: cards that cannot work in the range "go into Inactive State",
/// which only the power ends (section 4.2.1).
#[test]
fn acmd41_with_another_voltage_makes_the_card_inactive() {
    let mut rig = Rig::new();
    rig.argument(8, CONDITION);
    assert_eq!(rig.conditions(0x4000_0080), None);
    rig.command(0, 0);
    assert_eq!(rig.command(8, CONDITION), None);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(ms(1));
    rig.sim.source_set(rig.supply, 3.3);
    rig.wait(ms(1));
    rig.clocks(74);
    rig.initialise();
}

/// Section 4.2.3: "it can ask the card to publish a new number by sending
/// another CMD3 command". Table 4-39: R6 has the state and the errors 23, 22
/// and 19 of the status, as bits 15 to 13.
#[test]
fn cmd3_publishes_a_new_address_each_time() {
    let mut rig = Rig::new();
    rig.initialise();
    rig.command(2, 0).unwrap();
    let first = rig.argument(3, 0);
    assert_eq!(rig.command(2, 0), None);
    let second = rig.argument(3, 0);
    assert_eq!(first & 0xFFFF, 2 << 9 | 1 << 8);
    assert_eq!(second & 0xFFFF, 1 << 14 | 3 << 9 | 1 << 8);
    assert_ne!(first >> 16, second >> 16);
    assert!(first >> 16 != 0 && second >> 16 != 0);
    // The last one counts.
    assert_eq!(rig.command(13, first & 0xFFFF_0000), None);
    rig.address = second & 0xFFFF_0000;
    assert_eq!(rig.status(), STAND_BY);
}

/// Table 4-23: "deselected by any other address; address 0 deselects all".
/// Table 4-35: the commands of the stand-by state are illegal in the transfer
/// state and the other way round.
#[test]
fn another_address_deselects_the_card() {
    for other in [0, 0x5555_0000] {
        let mut rig = Rig::selected();
        assert_eq!(rig.command(9, rig.address), None);
        assert_eq!(rig.status(), TRANSFER | ILLEGAL_COMMAND);
        assert_eq!(rig.command(7, other), None);
        assert_eq!(rig.status(), STAND_BY);
        assert_eq!(rig.command(17, 0), None);
        assert_eq!(rig.status(), STAND_BY | ILLEGAL_COMMAND);
        assert!(rig.command(9, rig.address).is_some());
    }
}

/// A command for another card is none of its business.
#[test]
fn a_command_with_another_address_is_not_answered() {
    let mut rig = Rig::standing_by();
    for index in [9, 10, 13, 15, 55] {
        assert_eq!(rig.command(index, 0x5555_0000), None, "CMD{index}");
    }
    assert_eq!(rig.status(), STAND_BY);
}

/// Section 4.6.1: "the card does not respond and the command is not executed",
/// and COM_CRC_ERROR is set. Table 4-42: "Reception of a valid command will
/// clear it (with a delay of one command)".
#[test]
fn a_command_with_a_wrong_crc_is_told_by_the_next_status() {
    let mut rig = Rig::selected();
    let mut bytes = token(7, 0);
    bytes[5] ^= 1 << 1;
    rig.send(&bytes);
    assert_eq!(rig.response(6), None);
    assert_eq!(rig.status(), TRANSFER | COM_CRC_ERROR);
    assert_eq!(rig.status(), TRANSFER);
}

/// Section 4.6.1: an illegal command has no response, and changes no state.
/// Those are commands that are reserved, that the card has no class for, or
/// that its registers say it has not.
#[test]
fn an_illegal_command_is_told_by_the_next_status() {
    let mut rig = Rig::selected();
    for index in [1, 5, 11, 19, 20, 22, 23, 28, 29, 30, 34, 40, 43, 48, 50, 52, 58, 59, 60] {
        assert_eq!(rig.command(index, 0), None, "CMD{index}");
        assert_eq!(rig.status(), TRANSFER | ILLEGAL_COMMAND, "CMD{index}");
        assert_eq!(rig.status(), TRANSFER, "CMD{index}");
    }
}

/// Table 4-42: the errors 22 and 23 are over with the next valid command, also
/// if its response does not tell them.
#[test]
fn a_valid_command_without_a_status_clears_the_error_of_a_command() {
    let mut rig = Rig::standing_by();
    rig.command(17, 0);
    rig.command(9, rig.address).unwrap();
    assert_eq!(rig.status(), STAND_BY);
}

/// Section 4.3.9.1: "If an undefined ACMD is sent and it is legal, the response
/// has the APP_CMD bit cleared, indicating that the accepted command is
/// interpreted as normal CMD." After several CMD55, one command is an ACMD.
#[test]
fn an_application_command_that_is_not_defined_is_a_regular_one() {
    let mut rig = Rig::selected();
    assert_eq!(rig.app(17, 0), TRANSFER);
    rig.block(512);
    assert_eq!(rig.r1(55, rig.address), TRANSFER | APP_CMD);
    assert_eq!(rig.r1(55, rig.address), TRANSFER | APP_CMD);
    assert_eq!(rig.r1(42, 1), TRANSFER | APP_CMD);
    // ACMD23 but no CMD23.
    assert_eq!(rig.app(23, 8), TRANSFER | APP_CMD);
    assert_eq!(rig.command(23, 8), None);
}

/// Section 4.2.1: CMD0 "sets each card into Idle State regardless of the
/// current card state", with RCA 0 and, by section 4.3.1, a bus of one line.
#[test]
fn cmd0_resets_the_card() {
    let mut rig = Rig::wide();
    rig.half = ns(1250);
    assert_eq!(rig.command(0, 0), None);
    rig.width = 1;
    assert_eq!(rig.command(13, rig.address), None);
    rig.identify();
    rig.r1(7, rig.address);
    rig.r1(17, 2);
    assert_eq!(rig.block(512), image_block(2));
}

/// Table 4-23: CMD15 "sends an addressed card into the Inactive State", where
/// it takes no command.
#[test]
fn cmd15_makes_the_card_inactive() {
    let mut rig = Rig::selected();
    assert_eq!(rig.command(15, rig.address), None);
    assert_eq!(rig.command(13, rig.address), None);
    rig.half = ns(1250);
    assert_eq!(rig.command(0, 0), None);
    assert_eq!(rig.command(8, CONDITION), None);
}

/// Table 4-24: a length above 512 bytes sets BLOCK_LEN_ERROR, and none affects
/// the reads of a card of high capacity.
#[test]
fn cmd16_has_no_effect_on_a_read() {
    let mut rig = Rig::selected();
    assert_eq!(rig.r1(16, 513), TRANSFER | BLOCK_LEN_ERROR);
    assert_eq!(rig.r1(16, 64), TRANSFER);
    rig.r1(17, 1);
    assert_eq!(rig.block(512), image_block(1));
}

/// Table 4-31: ACMD42 connects and disconnects the pull-up on DAT3.
#[test]
fn acmd42_turns_the_pull_up_off() {
    let mut rig = Rig::selected();
    let net = rig.pins.dat[3];
    rig.sim.drive(rig.pull_up, Drive::HighZ);
    assert_eq!(rig.sim.nets().level(net), Level::High);
    rig.app(42, 0);
    assert_eq!(rig.sim.nets().level(net), Level::Floating);
    rig.app(42, 1);
    assert_eq!(rig.sim.nets().level(net), Level::High);
}

/// Memory commands and security commands without a model.
#[test]
fn a_command_without_a_model_stops_the_run() {
    for index in [27, 42, 56] {
        let mut rig = Rig::selected();
        rig.command(index, 0);
        assert!(rig.unmodelled().starts_with(&format!("CMD{index} of an SD card")));
    }
    for index in [18, 25, 26, 38, 43, 49] {
        let mut rig = Rig::selected();
        rig.r1(55, rig.address);
        rig.command(index, 0);
        assert!(rig.unmodelled().starts_with("the security commands"));
    }
}

/// A response of another card has a transmission bit of 0: section 4.9.
#[test]
fn another_card_on_the_command_line_stops_the_run() {
    let mut rig = Rig::selected();
    rig.send(&[0x0D, 0, 0, 9, 0, 0xFF]);
    assert_eq!(rig.unmodelled(), "an SD card on a bus where another drives CMD");
}
