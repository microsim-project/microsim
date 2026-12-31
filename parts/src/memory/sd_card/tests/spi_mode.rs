//! SPI mode: section 7.

use super::*;

/// Section 7.2.1: the card "will enter SPI mode if the CS signal is asserted
/// (negative) during the reception of the reset command (CMD0)", and responds
/// with R1. Section 7.2.2: "A valid reset command is: 0x40, 0x0, 0x0, 0x0, 0x0,
/// 0x95".
#[test]
fn cmd0_with_cs_low_enters_spi_mode() {
    let mut rig = Rig::new();
    rig.select();
    assert_eq!(rig.ask_with(&[0x40, 0, 0, 0, 0, 0x95]), 0x01);
    // It ends only with the power.
    rig.deselect();
    rig.clocks(8);
    rig.select();
    assert_eq!(rig.ask(0, 0), 0x01);
}

/// Section 7.2.2: the first CMD0 "shall have a valid CRC field".
#[test]
fn cmd0_with_a_wrong_crc_does_not_enter_spi_mode() {
    let mut rig = Rig::new();
    rig.select();
    for byte in [0x40, 0, 0, 0, 0, 0xFF] {
        rig.exchange(byte);
    }
    assert_eq!(rig.bytes(9), [0xFF; 9]);
}

/// Figure 7-2. Figures 7-11 and 7-12: R3 has the OCR, whose CCS is valid when
/// the card is ready, and R7 the voltage and the pattern.
#[test]
fn a_card_is_initialised_over_spi() {
    let mut rig = Rig::on_spi();
    assert_eq!(rig.ask(8, CONDITION), 0x01);
    assert_eq!(rig.bytes(4), [0, 0, 1, 0xAA]);
    assert_eq!(rig.ask(58, 0), 0x01);
    assert_eq!(rig.bytes(4), [0x00, 0xFF, 0x80, 0x00]);
    assert_eq!(rig.ask_app(41, 1 << 30), 0x01);
    rig.wait(ms(9));
    assert_eq!(rig.ask_app(41, 1 << 30), 0x01);
    rig.wait(ms(1));
    assert_eq!(rig.ask_app(41, 1 << 30), 0x00);
    assert_eq!(rig.ask(58, 0), 0x00);
    assert_eq!(rig.bytes(4), [0xC0, 0xFF, 0x80, 0x00]);
}

/// Section 7.2.1: "HCS is ignored by the card, which didn't accept CMD8", and
/// "the card checks the HCS bit in the OCR only at the first ACMD41".
#[test]
fn a_host_without_cmd8_or_hcs_never_has_the_card_ready() {
    for (has_condition, argument) in [(false, 1 << 30), (true, 0)] {
        let mut rig = Rig::on_spi();
        if has_condition {
            rig.ask(8, CONDITION);
            rig.bytes(4);
        }
        rig.ask_app(41, argument);
        rig.wait(ms(1000));
        assert_eq!(rig.ask_app(41, 1 << 30), 0x01);
    }
}

/// Table 7-5: with another voltage the pattern comes back without it, and with
/// a wrong CRC there is only R1, 09h. Section 7.2.2: "The CMD8 CRC verification
/// is always enabled."
#[test]
fn cmd8_is_always_answered() {
    let mut rig = Rig::on_spi();
    assert_eq!(rig.ask(8, 0x25A), 0x01);
    assert_eq!(rig.bytes(4), [0, 0, 0, 0x5A]);
    let mut command = token(8, CONDITION);
    command[5] ^= 1 << 1;
    assert_eq!(rig.ask_with(&command), 0x09);
    assert_eq!(rig.bytes(4), [0xFF; 4]);
}

/// Section 7.2.7: in the idle state, "the only valid host commands are CMD8,
/// ACMD41, CMD58 and CMD59".
#[test]
fn other_commands_are_illegal_in_the_idle_state() {
    let mut rig = Rig::on_spi();
    for index in [1, 6, 9, 10, 12, 13, 16, 17, 24, 32, 38, 42, 56] {
        assert_eq!(rig.ask(index, 0), 0x05, "CMD{index}");
    }
    assert_eq!(rig.ask_app(13, 0), 0x05);
    assert_eq!(rig.ask(59, 0), 0x01);
}

/// Table 7-3 and table 7-4: the commands of SD mode alone, those that are
/// reserved, and those that "SDHC and SDXC Cards do not support".
#[test]
fn commands_of_sd_mode_are_illegal() {
    let mut rig = Rig::on_spi_ready();
    for index in [2, 3, 4, 5, 7, 8, 11, 12, 14, 15, 19, 20, 23, 28, 29, 30, 40, 43, 50, 52, 60] {
        assert_eq!(rig.ask(index, CONDITION), 0x04, "CMD{index}");
    }
    assert_eq!(rig.ask_app(6, 2), 0x04);
    assert_eq!(rig.ask_app(41, 1 << 30), 0x04);
}

/// Section 7.2.2: the interface "is initialized in the CRC OFF mode", and CMD59
/// turns it on, for the blocks too (section 7.3.3.1). "If CRC error is
/// detected, card returns CRC error in R1 response regardless of command
/// index."
#[test]
fn cmd59_turns_the_crc_on_and_off() {
    let mut rig = Rig::on_spi_ready();
    let wrong = |index: u8| [0x40 | index, 0, 0, 0, 0, 0x55];
    let block_send = |rig: &mut Rig| {
        rig.ask(24, 0);
        rig.exchange(0xFE);
        for byte in pattern(1).into_iter().chain([0, 0]) {
            rig.exchange(byte);
        }
        rig.exchange(0xFF) & 0x1F
    };
    assert_eq!(rig.ask_with(&wrong(16)), 0x00);
    assert_eq!(rig.ask(59, 1), 0x00);
    assert_eq!(rig.ask_with(&wrong(16)), 0x08);
    assert_eq!(rig.ask_with(&wrong(5)), 0x08);
    assert_eq!(block_send(&mut rig), 0b01011);
    assert_eq!(rig.memory(0), image_block(0));
    assert_eq!(rig.exchange(0xFF), 0xFF);
    // "CRC check for all commands including CMD0 will be done according to
    // CMD59 setting."
    assert_eq!(rig.ask_with(&wrong(0)), 0x08);
    assert_eq!(rig.ask(59, 0), 0x00);
    assert_eq!(rig.ask_with(&wrong(16)), 0x00);
    assert_eq!(block_send(&mut rig), 0b00101);
    assert_eq!(rig.memory(0), pattern(1));
}

/// The specification does not say what CMD0 does to the option of CMD59. The
/// model keeps it.
#[test]
fn cmd0_keeps_the_option_of_cmd59() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(59, 1), 0x00);
    rig.half = ns(1250);
    assert_eq!(rig.ask(0, 0), 0x01);
    assert_eq!(rig.ask_with(&[0x40 | 58, 0, 0, 0, 0, 0x55]), 0x09);
}

/// Section 7.2.3: R1, then a token, FEh, with the data and its CRC. The block
/// length of CMD16 has no effect, but one above 512 is a parameter error.
#[test]
fn a_block_is_read_over_spi() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(16, 64), 0x00);
    assert_eq!(rig.ask(16, 513), 0x40);
    assert_eq!(rig.ask(17, 3), 0x00);
    assert_eq!(rig.data(512), image_block(3));
    assert_eq!(rig.bytes(2), [0xFF; 2]);
    // CS may be high while the card has nothing to send yet.
    assert_eq!(rig.ask(17, 2), 0x00);
    rig.deselect();
    rig.clocks(12);
    rig.wait(ms(1));
    rig.select();
    assert_eq!(rig.data(512), image_block(2));
}

/// Section 7.2.3: CMD18 sends blocks until CMD12, whose response comes after a
/// byte that is not one.
#[test]
fn a_multiple_read_over_spi_goes_on_until_cmd12() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(18, 1), 0x00);
    assert_eq!(rig.data(512), image_block(1));
    assert_eq!(rig.data(512), image_block(2));
    rig.wait(ms(1));
    rig.bytes(20);
    for byte in token(12, 0) {
        rig.exchange(byte);
    }
    assert_eq!(rig.bytes(3), [0xFF, 0x00, 0xFF]);
    assert_eq!(rig.ask(17, 0), 0x00);
    assert_eq!(rig.data(512), image_block(0));
}

/// Section 7.3.3.3: a read that comes to the end sends a data error token, "out
/// of range". One that starts there has a parameter error in R1, and R2 tells
/// which.
#[test]
fn a_read_beyond_the_end_is_out_of_range_over_spi() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(17, SDHC_MIN), 0x40);
    assert_eq!(rig.ask(13, 0), 0x00);
    assert_eq!(rig.bytes(1), [0x80]);
    assert_eq!(rig.ask(13, 0), 0x00);
    assert_eq!(rig.bytes(1), [0x00]);
    assert_eq!(rig.ask(18, SDHC_MIN - 1), 0x00);
    assert_eq!(rig.data(512), [0; 512]);
    rig.wait(ms(1));
    assert_eq!(rig.bytes(4), [0xFF, 0x08, 0xFF, 0xFF]);
    assert_eq!(rig.ask(12, 0), 0x00);
}

/// Section 7.2.4: after the token FEh and the block the card answers, and holds
/// DO low while it writes, also when it is deselected and selected again.
#[test]
fn a_block_is_written_over_spi() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(24, 2), 0x00);
    assert_eq!(rig.data_send(0xFE, &pattern(1)), 0b00101);
    assert_eq!(rig.bytes(3), [0; 3]);
    rig.deselect();
    assert_eq!(rig.sim.nets().level(rig.pins.dat[0]), Level::High);
    rig.select();
    assert_eq!(rig.sim.nets().level(rig.pins.dat[0]), Level::Low);
    assert_eq!(rig.bytes(2), [0; 2]);
    rig.wait(ms(4));
    assert_eq!(rig.bytes(2), [0, 0xFF]);
    assert_eq!(rig.memory(2), pattern(1));
}

/// Section 7.3.3.2: a multiple write has the token FCh for each block, and FDh
/// to stop, after which the card is busy again (figure 7-7).
#[test]
fn a_multiple_write_over_spi_goes_on_until_its_token() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask_app(23, 2), 0x00);
    assert_eq!(rig.ask(25, 1), 0x00);
    for seed in 0..2 {
        assert_eq!(rig.data_send(0xFC, &pattern(seed)), 0b00101);
        rig.wait(ms(4));
        rig.bytes(1);
    }
    rig.exchange(0xFD);
    assert_eq!(rig.bytes(3), [0xFF, 0, 0]);
    rig.wait(ms(4));
    assert_eq!(rig.bytes(2), [0, 0xFF]);
    assert_eq!((rig.memory(1), rig.memory(2)), (pattern(0), pattern(1)));
    assert_eq!(rig.ask_app(22, 0), 0x00);
    assert_eq!(rig.data(4), [0, 0, 0, 2]);
}

/// Section 7.3.3.1: "110", a write error. "The host shall stop the data
/// transmission using CMD12", may send CMD13 for the cause, and ACMD22 for the
/// number of blocks.
#[test]
fn a_write_beyond_the_end_is_an_error_over_spi() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(24, SDHC_MIN), 0x40);
    rig.ask(13, 0);
    rig.bytes(1);
    rig.ask(25, SDHC_MIN - 1);
    assert_eq!(rig.data_send(0xFC, &pattern(1)), 0b00101);
    rig.wait(ms(4));
    rig.bytes(1);
    assert_eq!(rig.data_send(0xFC, &pattern(2)), 0b01101);
    assert_eq!(rig.ask(13, 0), 0x00);
    assert_eq!(rig.bytes(1), [0x80]);
    assert_eq!(rig.ask(17, 0), 0x04);
    assert_eq!(rig.ask(12, 0), 0x00);
    assert_eq!(rig.bytes(1), [0]);
    rig.wait(ms(4));
    rig.bytes(1);
    rig.ask_app(22, 0);
    assert_eq!(rig.data(4), [0, 0, 0, 1]);
}

/// Section 7.2.5: as in SD mode, with R1b. Figures 7-9 and 7-10: the bits for
/// an erase that is reset, out of sequence, or without a range.
#[test]
fn an_erase_over_spi_leaves_zeros() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(38, 0), 0x10);
    rig.ask(32, 1);
    assert_eq!(rig.ask(58, 0), 0x02);
    rig.bytes(4);
    rig.ask(32, 2);
    rig.ask(33, 1);
    assert_eq!(rig.ask(38, 0), 0x00);
    assert_eq!(rig.ask(13, 0), 0x00);
    assert_eq!(rig.bytes(1), [0x40]);
    rig.ask(32, 1);
    rig.ask(33, 1);
    assert_eq!(rig.ask(38, 0), 0x00);
    assert_eq!(rig.bytes(2), [0, 0]);
    rig.wait(ms(250));
    assert_eq!(rig.bytes(2), [0, 0xFF]);
    assert_eq!((rig.memory(1), rig.memory(2)), (vec![0; 512], image_block(2)));
}

/// Section 7.2.6: the CSD and the CID are blocks of 16 bytes, which come as
/// fast as a response. Section 7.4: the registers are those of SD mode. Table
/// 7-4: the response of ACMD13 is R2.
#[test]
fn the_registers_are_blocks_of_data() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(9, 0), 0x00);
    let csd = rig.data_now(16);
    assert_eq!(csd[..6], [0x40, 0x0E, 0x00, 0x32, 0x5B, 0x59]);
    assert_eq!(rig.ask(10, 0), 0x00);
    assert_eq!(rig.data_now(16)[9..13], [0x12, 0x34, 0x56, 0x78]);
    assert_eq!(rig.ask_app(51, 0), 0x00);
    assert_eq!(rig.data(8), [2, 5, 0x80, 0, 0, 0, 0, 0]);
    assert_eq!(rig.ask_app(13, 0), 0x00);
    assert_eq!(rig.bytes(1), [0]);
    assert_eq!(rig.data(64)[..11], [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0x90]);
}

/// Sections 7.2.13 and 7.2.14: CMD6 is as in SD mode.
#[test]
fn high_speed_works_over_spi() {
    let mut rig = Rig::on_spi_ready();
    assert_eq!(rig.ask(6, 0x80FF_FFF1), 0x00);
    assert_eq!(rig.data(64)[16], 0x01);
    rig.bytes(1);
    rig.half = ns(10);
    rig.ask(17, 2);
    assert_eq!(rig.data(512), image_block(2));
    assert_eq!(rig.ask(9, 0), 0x00);
    assert_eq!(rig.data_now(16)[3], 0x5A);
}

/// The host may keep CLK high between the bytes, as in SPI mode 3: the card
/// takes DI on the rising edges all the same.
#[test]
fn the_clock_may_idle_high() {
    let mut rig = Rig::on_spi_ready();
    rig.deselect();
    rig.sim.drive(rig.clk, Drive::High);
    rig.wait(ns(100));
    rig.select();
    assert_eq!(rig.ask(17, 2), 0x00);
    assert_eq!(rig.data(512), image_block(2));
}

/// Section 7.1: "The card starts to count SPI bus clock cycle at the assertion
/// of the CS signal."
#[test]
fn cs_starts_a_new_byte() {
    let mut rig = Rig::on_spi_ready();
    rig.clocks(3);
    rig.deselect();
    rig.select();
    assert_eq!(rig.ask(13, 0), 0x00);
}

/// The specification does not say so, but embedded-sdmmc 0.8.2 reads and writes
/// cards with CS high between the bytes of a response, and between the parts of
/// a block.
#[test]
fn cs_may_be_high_between_bytes() {
    let mut rig = Rig::on_spi_ready();
    let pause = |rig: &mut Rig| {
        rig.deselect();
        rig.clocks(5);
        rig.select();
    };
    for byte in token(9, 0) {
        rig.exchange(byte);
    }
    let mut bytes = vec![];
    for _ in 0..22 {
        pause(&mut rig);
        bytes.extend(rig.bytes(1));
    }
    assert_eq!(bytes[..6], [0xFF, 0x00, 0xFF, 0xFE, 0x40, 0x0E]);
    assert_eq!(bytes[20..], byte_crc(&bytes[4..20]));
    rig.ask(24, 0);
    rig.exchange(0xFE);
    pause(&mut rig);
    for byte in pattern(1) {
        rig.exchange(byte);
    }
    pause(&mut rig);
    rig.bytes(2);
    pause(&mut rig);
    assert_eq!(rig.bytes(1), [0xE5]);
    assert_eq!(rig.memory(0), pattern(1));
}

/// Section 7.2.4: while the card is busy, "all commands will be rejected".
#[test]
fn a_command_for_a_busy_card_is_a_finding() {
    let mut rig = Rig::on_spi_ready().lenient();
    rig.ask(24, 0);
    rig.data_send(0xFE, &pattern(1));
    rig.bytes(1);
    rig.exchange(0x4D);
    assert_eq!(rig.findings(), [(FindingKind::Busy, "a command or data")]);
}

/// Section 7.2.8: "the response with an illegal command indication may disturb
/// the data transfer".
#[test]
fn a_command_within_a_read_stops_the_run() {
    let mut rig = Rig::on_spi_ready();
    rig.ask(17, 0);
    rig.exchange(0x4D);
    assert_eq!(rig.undefined(), "what an SD card sends for a command other than CMD12 in a read");
}

/// Nothing says what becomes of the rest.
#[test]
fn cs_within_a_byte_or_a_command_stops_the_run() {
    let byte = "what an SD card does after CS rises within a byte";
    let mut rig = Rig::on_spi_ready();
    rig.ask(9, 0);
    rig.bytes(10);
    rig.clocks(1);
    rig.deselect();
    assert_eq!(rig.undefined(), byte);
    let mut rig = Rig::on_spi_ready();
    rig.ask(24, 0);
    rig.exchange(0xFE);
    rig.clocks(7);
    rig.deselect();
    assert_eq!(rig.undefined(), byte);
    let mut rig = Rig::on_spi_ready();
    rig.exchange(0x51);
    rig.deselect();
    assert_eq!(rig.undefined(), "what an SD card does after CS rises within a command");
}

/// Section 7.3.3.2 has the tokens of each write, and section 7.3.3.1 has the
/// host stop after an error.
#[test]
fn a_wrong_token_stops_the_run() {
    for (index, token) in [(24, 0xFC), (24, 0xFD), (25, 0xFE), (25, 0x00)] {
        let mut rig = Rig::on_spi_ready();
        rig.ask(index, 0);
        rig.exchange(token);
        let what = "what an SD card does with another token than the write takes";
        assert_eq!(rig.undefined(), what);
    }
    let mut rig = Rig::on_spi_ready();
    rig.ask(25, SDHC_MIN - 1);
    rig.data_send(0xFC, &pattern(1));
    rig.wait(ms(4));
    rig.bytes(1);
    rig.data_send(0xFC, &pattern(1));
    rig.exchange(0xFC);
    assert_eq!(rig.undefined(), "what an SD card does with a block after one it rejected");
}

/// Commands without a model, among them CMD1, which the card takes only "once
/// the card has accepted valid ACMD41" (section 7.2.7).
#[test]
fn a_command_without_a_model_stops_the_run_over_spi() {
    for index in [27, 42, 56] {
        let mut rig = Rig::on_spi_ready();
        for byte in token(index, 0) {
            rig.exchange(byte);
        }
        assert!(rig.unmodelled().starts_with(&format!("CMD{index} of an SD card")));
    }
    let mut rig = Rig::on_spi();
    rig.ask_app(41, 1 << 30);
    for byte in token(1, 0) {
        rig.exchange(byte);
    }
    assert!(rig.unmodelled().starts_with("CMD1 of an SD card"));
}
