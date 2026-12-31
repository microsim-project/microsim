//! The identification and the registers.

use super::*;

/// Table 15, and figures 11 to 13. What follows the three bytes is not in the
/// datasheet.
#[test]
fn the_identification_reads_in_each_mode() {
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[]);
        let expected = [Some(0xC2), Some(0x85), Some(0x3A), None];
        assert_eq!(rig.registers(RDID, 0, 4), expected, "{mode:?}");
    }
}

/// Section 9-3: DOPI and SOPI choose the mode, and "it is not allowed directly
/// from “01h” to “10h”".
#[test]
fn the_mode_changes_by_way_of_the_spi_mode() {
    let mut rig = Rig::with(&counted(0, 4));
    for mode in [Mode::Str, Mode::Dtr] {
        assert_eq!(rig.cr2_read(MODES), Some(0));
        rig.cr2_write(MODES, mode as u8);
        rig.mode = mode;
        assert_eq!(rig.cr2_read(MODES), Some(mode as u8));
        rig.cr2_write(MODES, mode as u8);
        assert_eq!(rig.cr2_read(MODES), Some(mode as u8));
        rig.cr2_write(MODES, 0);
        rig.mode = Mode::Spi;
    }
    for (from, to) in [(Mode::Str, 0b10), (Mode::Dtr, 0b01)] {
        let what = undefined(Rig::of(from, &[]).try_cr2_write(MODES, to));
        assert_eq!(what, "a switch of an MX25LM51245G between STR OPI and DTR OPI");
    }
    let what = undefined(Rig::new().try_cr2_write(MODES, 0b11));
    assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
}

/// Sections 9-1, 10-1 and 10-2.
#[test]
fn wel_follows_write_enable_and_write_disable() {
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[]);
        assert_eq!(rig.register(RDSR), 0);
        rig.command(WREN);
        assert_eq!(rig.register(RDSR), 0b10);
        rig.command(0x04);
        assert_eq!(rig.register(RDSR), 0);
    }
}

/// Section 7, item 2: an incorrect sequence leaves the device in standby.
#[test]
fn an_instruction_of_the_wrong_length_does_nothing() {
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[]);
        let mut sent = rig.code(WREN);
        sent.extend([0, 0]);
        rig.send(&sent);
        assert_eq!(rig.register(RDSR), 0, "{mode:?}");
        rig.command(WREN);
        sent[..rig.code(0x04).len()].copy_from_slice(&rig.code(0x04));
        rig.send(&sent);
        assert_eq!(rig.register(RDSR), 0b10, "{mode:?}");
    }
}

/// Sections 9-1 and 9-2 and table 9: BP3 to BP0, TB and ODS are written, the
/// status first. "Default" ODS is 111.
#[test]
fn the_spi_mode_writes_both_registers_at_once() {
    let mut rig = Rig::new();
    assert_eq!((rig.register(RDSR), rig.register(RDCR)), (0, 0b0111));
    rig.status_write(0xFF, 0b1010);
    assert_eq!((rig.register(RDSR), rig.register(RDCR)), (0b0011_1100, 0b1010));
    rig.write(&[0x01, 0b0100], Cycles::MAX.status);
    assert_eq!((rig.register(RDSR), rig.register(RDCR)), (0b0100, 0b1010));
}

/// Table 13 and figures 23 to 26: the address says which register it is.
#[test]
fn the_octal_modes_write_one_register_at_a_time() {
    for mode in OCTAL {
        let mut rig = Rig::of(mode, &[]);
        rig.write(&rig.at(0x01, 0, &rig.doubled(0b1000)), Cycles::MAX.status);
        assert_eq!((rig.register(RDSR), rig.register(RDCR)), (0b1000, 0b0111));
        rig.write(&rig.at(0x01, 1, &rig.doubled(0b1001)), Cycles::MAX.status);
        assert_eq!((rig.register(RDSR), rig.register(RDCR)), (0b1000, 0b1001));
        rig.command(WREN);
        let what = undefined(rig.try_send(&rig.at(0x01, 2, &rig.doubled(0)), 0, 0));
        assert_eq!(what, "another address than that of a register of an MX25LM51245G");
    }
}

/// Section 9-2: TB "is OTP", "0" by default.
#[test]
fn tb_cannot_be_cleared() {
    let mut rig = Rig::new();
    rig.status_write(0, 0b1111);
    rig.status_write(0, 0b0111);
    assert_eq!(rig.register(RDCR), 0b1111);
}

/// Section 10-6: "tW", and WREN before.
#[test]
fn a_write_of_the_status_register_takes_its_time_and_write_enable() {
    let mut rig = Rig::new();
    rig.send(&[0x01, 0b0100]);
    assert_eq!(rig.register(RDSR), 0);
    rig.command(WREN);
    rig.send(&[0x01, 0b0100]);
    rig.wait(Cycles::MAX.status - Time::from_us(10));
    assert_eq!(rig.register(RDSR), 0b0111);
    rig.wait(Time::from_us(10));
    assert_eq!(rig.register(RDSR), 0b0100);
}

/// Section 10-6: CS# "must go high exactly at the 8 bits or 16 bits data
/// boundary".
#[test]
fn a_write_of_three_registers_is_rejected() {
    let mut rig = Rig::new();
    rig.write(&[0x01, 0b0100, 0, 0], ns(100));
    assert_eq!(rig.register(RDSR), 0b10);
    rig.write(&[0x01], ns(100));
    assert_eq!(rig.register(RDSR), 0b10);
}

/// Section 9-3: what reads back, and what is reserved.
#[test]
fn configuration_register_2_keeps_its_volatile_bits() {
    for (address, value, reserved) in
        [(DUMMIES, 0b101, 0b1000), (0x400, 0b11, 0b100), (0x500, 0b0111_0001, 0b10)]
    {
        let mut rig = Rig::new();
        assert_eq!(rig.cr2_read(address), Some(0));
        rig.cr2_write(address, value);
        assert_eq!(rig.cr2_read(address), Some(value));
        assert_eq!(rig.register(RDSR), 0, "WEL");
        let what = undefined(rig.try_cr2_write(address, reserved));
        assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
    }
}

/// Section 9-3, note 7: "All addresses not shown in the table must keep value
/// unchanged." The addresses of a failure are "R".
#[test]
fn an_address_without_a_register_is_undefined() {
    let mut rig = Rig::new();
    let what = undefined(rig.try_send(&rig.at(0x71, 0x100, &[]), 0, 1));
    assert_eq!(what, "an address without a Configuration Register 2");
    let what = undefined(Rig::new().try_cr2_write(0x100, 0));
    assert_eq!(what, "an address without a Configuration Register 2");
    for address in [0xC00, 0xF00] {
        let what = undefined(Rig::new().try_cr2_write(address, 0));
        assert_eq!(what, "a write to the address of an ECC failure of an MX25LM51245G");
    }
}

/// Section 9-3: DOS and DQSPRC, and CRCEN#. Section 9-2: PBE.
#[test]
fn bits_without_a_model_stop_the_run() {
    let mut rig = Rig::new();
    rig.cr2_write(0x200, 0);
    let what = unmodelled(rig.try_cr2_write(0x200, 0b10));
    assert_eq!(what, "DQS of an MX25LM51245G in STR OPI, or its pre-cycle (CR2 200h)");
    let what = unmodelled(Rig::new().try_cr2_write(DEFAULTS, 0b1111_0111));
    assert_eq!(what, "the parity check of an MX25LM51245G (CRCEN#)");
    let mut rig = Rig::new();
    rig.command(WREN);
    let what = unmodelled(rig.try_send(&[0x01, 0, 0b1_0111], 0, 0));
    assert_eq!(what, "the preamble bits of an MX25LM51245G (PBE)");
}

/// Section 10-8: the instruction "will be rejected and not executed, and the
/// Write Enable Latch (WEL) bit is reset" at another length.
#[test]
fn a_write_of_configuration_register_2_of_another_length_resets_wel() {
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[]);
        rig.command(WREN);
        let data = [rig.doubled(1), rig.doubled(1)].concat();
        rig.send(&rig.at(0x72, DUMMIES, &data));
        assert_eq!(rig.register(RDSR), 0);
        assert_eq!(rig.cr2_read(DUMMIES), Some(0));
        // Without WREN it does nothing.
        rig.send(&rig.at(0x72, DUMMIES, &rig.doubled(1)));
        assert_eq!(rig.cr2_read(DUMMIES), Some(0));
    }
}

/// Section 9-3: CRCERR is "CMD# or Parity check fail", and "Write “00” data
/// into 80000000h can reset" it.
#[test]
fn a_wrong_second_byte_is_ignored_and_sets_crcerr() {
    for mode in OCTAL {
        let mut rig = Rig::of(mode, &[]);
        assert_eq!(rig.cr2_read(CRC_STATUS), Some(0));
        rig.send(&[WREN, WREN]);
        assert_eq!(rig.register(RDSR), 0);
        assert_eq!(rig.cr2_read(CRC_STATUS), Some(0b1_0000));
        rig.cr2_write(CRC_STATUS, 0);
        assert_eq!(rig.cr2_read(CRC_STATUS), Some(0));
        let what = undefined(rig.try_cr2_write(CRC_STATUS, 1));
        assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
    }
}

/// Section 9-3, note 3: DEFDOPI# and DEFSOPI# at 01 give DTR OPI "after next
/// Power on or reset". They are OTP.
#[test]
fn the_mode_after_a_reset_can_be_programmed_once() {
    for (value, mode) in [(0b1111_1101, Mode::Dtr), (0b1111_1110, Mode::Str)] {
        let mut rig = Rig::new();
        assert_eq!(rig.cr2_read(DEFAULTS), Some(0xFF));
        rig.cr2_write(DEFAULTS, value);
        assert_eq!(rig.register(RDSR), 0b11, "tW2N");
        rig.wait(Cycles::MAX.defaults);
        assert_eq!(rig.register(RDSR), 0);
        assert_eq!(rig.cr2_read(DEFAULTS), Some(value));
        assert_eq!(rig.cr2_read(MODES), Some(0));
        rig.reset_pulse(Time::from_us(10));
        rig.wait(Time::from_us(40));
        rig.mode = mode;
        assert_eq!(rig.cr2_read(MODES), Some(mode as u8));
        rig.cr2_write(DEFAULTS, 0xFF);
        rig.wait(Cycles::MAX.defaults);
        assert_eq!(rig.cr2_read(DEFAULTS), Some(value));
        // The other bit as well makes 00, "inhibit".
        let what = undefined(rig.try_cr2_write(DEFAULTS, value ^ 0b11));
        assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
    }
}

/// Section 9-3, note 7: "All reserved bits must keep value factory default."
#[test]
fn the_reserved_bits_of_the_defaults_stay_ones() {
    for value in [0b0111_1111, 0b1111_1011] {
        let what = undefined(Rig::new().try_cr2_write(DEFAULTS, value));
        assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
    }
}

/// Tables 11 to 13 have an address of 0 for these.
#[test]
fn a_register_at_another_address_is_undefined() {
    for (code, address) in [(RDSR, 1), (RDCR, 0), (RDSCUR, 1), (RDID, 1)] {
        let mut rig = Rig::of(Mode::Str, &[]);
        let what = undefined(rig.try_send(&rig.at(code, address, &[]), 4, 1));
        assert_eq!(what, "another address than that of a register of an MX25LM51245G");
    }
}
