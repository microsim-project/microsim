//! The commands of table 8.1.

use super::*;

/// Tables 9.1 and 9.2.
#[test]
fn read_id_has_the_id_or_the_onfi_signature() {
    let mut rig = Rig::new();
    rig.command(0x90);
    rig.addresses(&[0x00]);
    assert_eq!(rig.read(5), known(&[0xEF, 0xF1, 0x00, 0x95, 0x00]));
    rig.command(0x90);
    rig.addresses(&[0x20]);
    assert_eq!(rig.read(4), known(b"ONFI"));
}

/// Section 9.1.4 and table 9.3. The CRC is the one of the ONFI specification.
#[test]
fn the_parameter_page_has_copies_of_table_9_3() {
    let mut rig = Rig::new();
    rig.command(0xEC);
    rig.addresses(&[0x00]);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(25));
    let page = rig.read(768);
    let field = |range: std::ops::Range<usize>| -> Vec<u8> {
        page[range].iter().map(|byte| byte.unwrap()).collect()
    };
    assert_eq!(field(0..10), *b"ONFI\x02\x00\x10\x00\x10\x00");
    assert_eq!(field(32..64), *b"WINBOND     W29N01HV            ");
    assert_eq!(field(80..93), [0, 8, 0, 0, 0x40, 0, 0, 2, 0, 0, 0x10, 0, 0x40]);
    assert_eq!(field(96..113), [0, 4, 0, 0, 1, 0x22, 1, 0x14, 0, 1, 5, 1, 0, 0, 4, 0, 1]);
    assert_eq!(field(128..141), [0x0A, 0x1F, 0, 0, 0, 0xBC, 2, 0x10, 0x27, 0x19, 0, 0x3C, 0]);
    assert_eq!(field(0..256), field(256..512));
    assert_eq!(field(0..256), field(512..768));
    let crc = field(0..254).iter().fold(0x4F4E_u32, |crc, &byte| {
        (0..8).rev().fold(crc, |crc, bit| {
            let out = crc >> 15 & 1 ^ u32::from(byte) >> bit & 1;
            (crc << 1 & 0xFFFF) ^ (out * 0x8005)
        })
    });
    assert_eq!(field(254..256), [crc as u8, (crc >> 8) as u8]);
    rig.command(0x05);
    rig.addresses(&[32, 0]);
    rig.command(0xE0);
    assert_eq!(rig.read(3), known(b"WIN"));
}

/// Section 9.1.1, with a tR of 25 µs. Reading ends with the page.
#[test]
fn a_page_is_read_from_a_column_to_its_end() {
    let image = pattern(3 * PAGE);
    let mut rig = Rig::with(&image);
    rig.command(0x00);
    rig.place(2, PAGE - 3);
    rig.command(0x30);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(25));
    let mut expected = known(&image[3 * PAGE - 3..]);
    expected.push(None);
    assert_eq!(rig.read(4), expected);
}

/// Section 9.1.1: "When the device powers on, 00h command is latched".
#[test]
fn the_first_read_needs_no_00h() {
    let mut rig = Rig::with(&[0x12, 0x34]);
    rig.place(0, 0);
    rig.command(0x30);
    rig.busy();
    assert_eq!(rig.read(3), known(&[0x12, 0x34, 0xFF]));
}

/// Section 9.1.2.
#[test]
fn random_data_output_goes_on_from_another_column() {
    let image = pattern(PAGE);
    let mut rig = Rig::with(&image);
    rig.load(0, 0);
    assert_eq!(rig.read(1), known(&image[..1]));
    for column in [2048, 100] {
        rig.command(0x05);
        rig.place_column(column);
        rig.command(0xE0);
        assert_eq!(rig.read(2), known(&image[column..column + 2]));
    }
}

/// Section 9.1.5: "issue the PAGE READ (00h) command. After the PAGE READ
/// command is issued, data output starts from the initial column address."
#[test]
fn after_the_status_00h_returns_to_the_data() {
    let image = pattern(PAGE);
    let mut rig = Rig::with(&image);
    rig.command(0x00);
    rig.place(0, 5);
    rig.command(0x30);
    rig.wait(ns(100));
    assert_eq!(rig.status(), 0x80, "busy");
    assert_eq!(rig.read(1), [Some(0x80)], "still the status");
    rig.wait(Time::from_us(25));
    assert_eq!(rig.status(), 0xE0);
    rig.command(0x00);
    assert_eq!(rig.read(2), known(&image[5..7]));
}

/// Section 9.1.5: "#RE does not need to be toggled for Status Register read".
#[test]
fn the_status_changes_while_re_is_low() {
    let mut rig = Rig::new();
    rig.command(0x00);
    rig.place(0, 0);
    rig.command(0x30);
    rig.wait(ns(100));
    rig.command(0x70);
    rig.turn();
    rig.set(rig.re, false);
    rig.wait(Time::from_us(20));
    assert_eq!(rig.shown(), Some(0x80));
    rig.wait(Time::from_us(5));
    assert_eq!(rig.shown(), Some(0xE0));
}

/// Sections 9.2.1 and 9.2.2, with the longest tPROG, 700 µs. What is not loaded
/// stays as it is.
#[test]
fn a_page_is_programmed_in_parts() {
    let mut rig = Rig::new();
    rig.command(0x80);
    rig.place(64, 10);
    rig.data(&[0x12, 0x34]);
    rig.command(0x10);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(700));
    assert_eq!(rig.status(), 0xE0);
    assert_eq!(rig.program(64, 12, &[0x56]), 0xE0);
    assert_eq!(rig.page(64)[9..14], known(&[0xFF, 0x12, 0x34, 0x56, 0xFF]));
    rig.load(64, 10);
    assert_eq!(rig.read(3), known(&[0x12, 0x34, 0x56]));
    assert_eq!(rig.findings(), []);
}

/// Section 9.2.3.
#[test]
fn random_data_input_goes_on_at_another_column() {
    let mut rig = Rig::new();
    rig.command(0x80);
    rig.place(0, 0);
    rig.data(&[1, 2]);
    rig.command(0x85);
    rig.place_column(2048);
    rig.data(&[3]);
    rig.command(0x10);
    rig.busy();
    assert_eq!(rig.status(), 0xE0);
    let page = rig.page(0);
    assert_eq!(page[..3], known(&[1, 2, 0xFF]));
    assert_eq!(page[2048], Some(3));
}

/// Section 9.3, with new data for a column as in figure 9-9.
#[test]
fn copy_back_programs_another_page_with_changes() {
    let image = pattern(PAGE);
    let mut rig = Rig::with(&image);
    rig.command(0x00);
    rig.place(0, 0);
    rig.command(0x35);
    rig.busy();
    assert_eq!(rig.read(2), known(&image[..2]));
    rig.command(0x85);
    rig.place(70, 1);
    rig.data(&[0xAB]);
    rig.command(0x85);
    rig.place_column(3);
    rig.data(&[0xCD]);
    rig.command(0x10);
    rig.busy();
    assert_eq!(rig.status(), 0xE0);
    let mut expected = image.clone();
    (expected[1], expected[3]) = (0xAB, 0xCD);
    assert_eq!(rig.page(70), known(&expected));
}

/// Section 9.4, with the longest tBERS, 10 ms. The bits of the page in the
/// address "are ignored".
#[test]
fn an_erase_sets_every_bit_of_a_block() {
    let mut rig = Rig::with(&vec![0x5A; 3 * PAGES * PAGE]);
    rig.command(0x60);
    rig.addresses(&[PAGES as u8 + 5, 0]);
    rig.command(0xD0);
    assert_eq!(rig.busy(), ns(80) + Time::from_ms(10));
    assert_eq!(rig.status(), 0xE0);
    for page in [PAGES, 2 * PAGES - 1] {
        assert_eq!(rig.page(page), vec![Some(0xFF); PAGE]);
    }
    for page in [PAGES - 1, 2 * PAGES] {
        assert_eq!(rig.page(page), vec![Some(0x5A); PAGE]);
    }
}

/// Section 9.5.1 and table 10.6: tRST is 5 µs for an idle chip, 10 µs for one
/// that programs and 500 µs for one that erases, whose data is not known then.
/// The status is E0h, or 60h with #WP low.
#[test]
fn a_reset_aborts_what_goes_on() {
    let mut rig = Rig::with(&vec![0x5A; 2 * PAGE]);
    rig.command(0xFF);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(5));
    assert_eq!(rig.status(), 0xE0);

    rig.command(0x80);
    rig.place(5, 0);
    rig.data(&[0xFE]);
    rig.command(0x10);
    rig.wait(Time::from_us(300));
    rig.command(0xFF);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(10));
    assert_eq!(rig.page(5)[..2], [None, Some(0xFF)]);

    rig.command(0x60);
    rig.addresses(&[0, 0]);
    rig.command(0xD0);
    rig.wait(Time::from_ms(1));
    rig.command(0xFF);
    assert_eq!(rig.busy(), ns(80) + Time::from_us(500));
    assert_eq!(rig.page(0), vec![None; PAGE]);
    rig.set(rig.wp, false);
    assert_eq!(rig.status(), 0x60);
}

/// Section 9.6, figures 9-13 and 9-15: with #WP low RY/#BY stays high, and the
/// memory as it is. Bit 7 of the status says so (table 9.4).
#[test]
fn wp_keeps_the_memory_as_it_is() {
    let mut rig = Rig::with(&[0x5A]);
    rig.set(rig.wp, false);
    rig.wait(ns(100));
    rig.command(0x60);
    rig.addresses(&[0, 0]);
    rig.command(0xD0);
    rig.wait(Time::from_us(1));
    assert_eq!(rig.level(rig.pins.ready), Level::High);
    rig.command(0x80);
    rig.place(1, 0);
    rig.data(&[0]);
    rig.command(0x10);
    rig.wait(Time::from_us(1));
    assert_eq!(rig.level(rig.pins.ready), Level::High);
    assert_eq!(rig.status(), 0x60);
    assert_eq!(rig.page(0)[0], Some(0x5A));
    assert_eq!(rig.page(1)[0], Some(0xFF));
}

/// Section 9.6: "#WP pin must not toggle until the command operation is
/// complete".
#[test]
fn a_change_of_wp_during_a_program_is_undefined() {
    let mut rig = Rig::new();
    rig.command(0x80);
    let fault = rig.fault(|rig| rig.set(rig.wp, false));
    let what = "a change of #WP during a program or an erase of a W29N01HV";
    assert_eq!(fault, undefined(what));
}

/// Table 8.1: only Read Status and Reset are "Acceptable during busy".
#[test]
fn a_command_while_the_chip_is_busy_is_ignored() {
    let mut rig = Rig::with(&[0x5A]).lenient();
    rig.command(0x00);
    rig.place(0, 0);
    rig.command(0x30);
    rig.wait(ns(100));
    rig.command(0x90);
    assert_eq!(rig.findings(), [(FindingKind::Busy, "a W29N01HV that is busy")]);
    rig.wait(Time::from_us(26));
    assert_eq!(rig.read(1), [Some(0x5A)], "the page, and no ID");
}

/// Table 8.1, note 2: "Any command that are not in the above table are
/// considered as undefined". Figures 9-1 to 9-10 have the sequences.
#[test]
fn what_is_no_command_of_the_table_is_undefined() {
    let fault = Rig::new().fault(|rig| rig.cycle_begin(true, false, 0x15));
    assert_eq!(fault, undefined("a command that the W29N01HV does not have"));

    let out_of_sequence = undefined("a command of a W29N01HV out of its sequence");
    for command in [0x30, 0x35, 0xE0, 0x10, 0xD0, 0x85] {
        let fault = Rig::new().fault(|rig| rig.cycle_begin(true, false, command));
        assert_eq!(fault, out_of_sequence, "{command:#x}");
    }
    let mut rig = Rig::new();
    rig.command(0x00);
    rig.addresses(&[0, 0, 0]);
    assert_eq!(rig.fault(|rig| rig.cycle_begin(true, false, 0x30)), out_of_sequence);
}

/// Table 6.1: the bits with an L are to be low, and a page has 2112 columns.
#[test]
fn a_column_that_a_page_does_not_have_is_undefined() {
    for (high, is_undefined) in [(0x08, true), (0x18, true), (0x07, false)] {
        let mut rig = Rig::new();
        rig.command(0x05);
        rig.addresses(&[0x40, high]);
        if is_undefined {
            let fault = rig.fault(|rig| rig.cycle_begin(true, false, 0xE0));
            assert_eq!(fault, undefined("a column that the W29N01HV does not have"));
        } else {
            rig.command(0xE0);
        }
    }
}

/// Figure 11-3: "Din Final = 2,111(x8)".
#[test]
fn a_page_takes_2112_bytes() {
    let mut rig = Rig::new();
    rig.command(0x80);
    rig.place(0, PAGE - 1);
    rig.data(&[0]);
    let fault = rig.fault(|rig| rig.cycle_begin(false, false, 0));
    assert_eq!(fault, undefined("more data for a W29N01HV than a page takes"));
}

/// Table 6.1, note 3: "The device ignores any additional address inputs".
#[test]
fn more_addresses_than_needed_are_ignored() {
    let mut rig = Rig::with(&[0x5A]);
    rig.command(0x00);
    rig.addresses(&[0, 0, 0, 0, 0x77]);
    rig.command(0x30);
    rig.busy();
    assert_eq!(rig.read(1), [Some(0x5A)]);
}
