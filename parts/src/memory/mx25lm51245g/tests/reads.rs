//! Reads of the memory.

use super::*;

/// Tables 5 and 6, figures 40 and 41: with an address of three bytes or four,
/// and with 8 dummy cycles or none.
#[test]
fn the_spi_mode_reads_with_both_sizes_of_address() {
    let image: Vec<u8> = (0..0x1_0200_u32).map(|n| (n ^ n >> 8) as u8).collect();
    let mut rig = Rig::with(&image);
    for (code, bytes, dummies) in [(0x03, 3, 0), (0x13, 4, 0), (0x0B, 3, 8), (0x0C, 4, 8)] {
        let address = 0x1_0123_u32.to_be_bytes();
        let sent = [&[code], &address[4 - bytes..]].concat();
        rig.try_send(&sent, dummies, 3).unwrap();
        let taken: Vec<_> = (0..3).map(|n| rig.taken(n, false)).collect();
        assert_eq!(taken, known(&image[0x1_0123..0x1_0126]), "{code:02X}h");
    }
    assert!(rig.findings().is_empty());
}

/// Figures 42 and 43: the bytes are D0, D1 at single transfer rate, and D1, D0
/// at double.
#[test]
fn the_octal_modes_read_after_20_dummy_cycles() {
    let image = counted(0x40, 32);
    assert_eq!(Rig::of(Mode::Str, &image).read(4, 4), known(&[0x44, 0x45, 0x46, 0x47]));
    assert_eq!(Rig::of(Mode::Dtr, &image).read(4, 4), known(&[0x45, 0x44, 0x47, 0x46]));
}

/// Section 9-3-1, "Dummy Cycle and Frequency Table".
#[test]
fn the_dummy_cycles_of_an_octal_read_can_be_chosen() {
    for mode in OCTAL {
        let mut rig = Rig::of(mode, &counted(0x40, 32));
        let code = if mode == Mode::Str { 0xEC } else { 0xEE };
        for (bits, dummies) in (0..8).zip([20, 18, 16, 14, 12, 10, 8, 6]) {
            rig.cr2_write(DUMMIES, bits);
            assert_eq!(rig.cr2_read(DUMMIES), Some(bits));
            let taken = rig.read_with(code, dummies, 0, 2);
            let expected = if mode == Mode::Str { [0x40, 0x41] } else { [0x41, 0x40] };
            assert_eq!(taken, known(&expected), "{mode:?} {bits:03b}");
        }
    }
}

/// Sections 10-11 to 10-14: "The address counter rolls over to 0 when the
/// highest address has been reached."
#[test]
fn a_read_rolls_over_at_the_end_of_the_memory() {
    for mode in [Mode::Spi, Mode::Str] {
        let mut rig = Rig::of(mode, &[1, 2]);
        rig.program(SIZE as u32 - 2, &[3, 4]);
        assert_eq!(rig.read(SIZE as u32 - 2, 4), known(&[3, 4, 1, 2]));
    }
}

/// Section 10-16: 01h, 02h and 03h wrap in 16, 32 and 64 bytes, and 1xh ends
/// that.
#[test]
fn a_read_wraps_in_the_section_that_set_burst_length_chose() {
    for mode in [Mode::Str, Mode::Spi] {
        let image = counted(0, 256);
        let mut rig = Rig::of(mode, &image);
        for (value, section) in [(1, 16_u8), (2, 32), (3, 64)] {
            let sent = match mode {
                Mode::Spi => vec![0xC0, value],
                _ => rig.at(0xC0, 0, &[value]),
            };
            rig.write(&sent, ns(10));
            let from = 128 + section - 2;
            assert_eq!(rig.read(from.into(), 4), known(&[from, from + 1, 128, 129]));
        }
        let sent = match mode {
            Mode::Spi => vec![0xC0, 0x10],
            _ => rig.at(0xC0, 0, &[0x10]),
        };
        rig.write(&sent, ns(10));
        assert_eq!(rig.read(190, 4), known(&[190, 191, 192, 193]));
    }
}

/// Table 7 has 01h to 03h and 1xh. Tables 7 and 11: "WREN" comes before.
#[test]
fn set_burst_length_needs_write_enable_and_a_value_of_the_table() {
    let mut rig = Rig::with(&counted(0, 256));
    rig.send(&[0xC0, 1]);
    assert_eq!(rig.read(15, 2), known(&[15, 16]));
    rig.write(&[0xC0, 1], ns(10));
    assert_eq!(rig.register(RDSR), 0, "WEL");
    rig.command(WREN);
    let what = undefined(rig.try_send(&[0xC0, 0], 0, 0));
    assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
}

/// Note 6 of table 13: "The starting address must be even byte (A0 must be 0)
/// in DTR OPI mode."
#[test]
fn an_odd_address_at_double_transfer_rate_is_undefined() {
    let mut rig = Rig::of(Mode::Dtr, &[]);
    let what = undefined(rig.try_send(&rig.at(0xEE, 1, &[]), 20, 2));
    assert_eq!(what, "an odd address of an MX25LM51245G at double transfer rate");
}

/// Section 2: the memory has 64 Mbytes.
#[test]
fn an_address_beyond_the_memory_is_undefined() {
    let mut rig = Rig::new();
    let what = undefined(rig.try_send(&rig.at(0x13, SIZE as u32, &[]), 0, 1));
    assert_eq!(what, "an address that an MX25LM51245G does not have");
}

/// Tables 5, 6 and 10: the instructions for the array of another mode are not
/// among those of this one.
#[test]
fn an_instruction_of_another_mode_is_undefined() {
    let cases = [
        (Mode::Spi, 0xEC),
        (Mode::Spi, 0xEE),
        (Mode::Str, 0xEE),
        (Mode::Str, 0x03),
        (Mode::Dtr, 0xEC),
        (Mode::Dtr, 0x0C),
        (Mode::Dtr, 0x20),
    ];
    for (mode, code) in cases {
        let mut rig = Rig::of(mode, &[]);
        let what = undefined(rig.try_send(&rig.at(code, 0, &[]), 0, 0));
        assert_eq!(what, "an instruction that an MX25LM51245G does not have", "{code:02X}h");
    }
}

/// Tables 7, 8, 9 and 16 and section 11 have these, and the model has not.
#[test]
fn what_has_no_model_stops_the_run() {
    let codes = [
        0x5A, 0xB0, 0x30, 0xB1, 0xC1, 0x2F, 0x16, 0x17, 0x18, 0x27, 0x28, 0x29, 0x2C, 0x2D, 0x68,
        0x7E, 0x98, 0xE0, 0xE1, 0xE2, 0xE3, 0xE4,
    ];
    for code in codes {
        let mut rig = Rig::new();
        let what = unmodelled(rig.try_send(&[code], 0, 0));
        assert!(what.contains("MX25LM51245G"), "{code:02X}h: {what}");
    }
}
