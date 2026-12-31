//! Programs, erases, and what keeps the chip from them.

use super::*;

const P_FAIL: u8 = 1 << 5;
const E_FAIL: u8 = 1 << 6;

/// Tables 5, 6 and 10, figures 70 to 72: at double transfer rate D1 comes
/// before D0.
#[test]
fn a_page_program_clears_bits() {
    let mut rig = Rig::with(&[0xF0, 0xFF]);
    rig.write(&[0x02, 0, 0, 0, 0x3C, 0x55], Cycles::MAX.program);
    assert_eq!(rig.memory(0, 3), [0x30, 0x55, 0xFF]);
    for mode in MODES_ALL {
        let mut rig = Rig::of(mode, &[]);
        rig.program(0x12_3456, &[1, 2, 3, 4]);
        let expected = if mode == Mode::Dtr { [2, 1, 4, 3] } else { [1, 2, 3, 4] };
        assert_eq!(rig.memory(0x12_3456, 4), expected, "{mode:?}");
        assert_eq!(rig.read(0x12_3456, 4), known(&[1, 2, 3, 4]), "{mode:?}");
        assert_eq!(rig.register(RDSCUR), 0);
    }
}

/// Section 10-21: "If the eight least significant address bits (A7-A0) are not
/// all 0, all transmitted data going beyond the end of the current page are
/// programmed from the start address of the same page".
#[test]
fn a_program_wraps_in_its_page() {
    let mut rig = Rig::new();
    rig.program(0x1FE, &[1, 2, 3, 4]);
    assert_eq!(rig.memory(0x1FE, 4), [1, 2, 0xFF, 0xFF]);
    assert_eq!(rig.memory(0x100, 3), [3, 4, 0xFF]);
}

/// Section 10-21: "If more than 256 bytes are sent to the device, the last
/// 256-byte is programmed".
#[test]
fn the_last_256_bytes_of_a_program_count() {
    let mut rig = Rig::of(Mode::Str, &[]);
    let bytes: Vec<u8> = (0..258_u32).map(|n| (n % 251) as u8).collect();
    rig.program(0, &bytes);
    assert_eq!(rig.memory(0, 3), [bytes[256], bytes[257], 2]);
    assert_eq!(rig.memory(255, 2), [bytes[255], 0xFF]);
}

/// Tables 5, 6 and 10, and sections 10-18 and 10-19: "Any address of the
/// sector" selects it.
#[test]
fn sectors_and_blocks_are_erased() {
    let image = vec![0; 4 * BLOCK];
    for (code, bytes, size, time) in [
        (0x20, 3, SECTOR, Cycles::MAX.sector),
        (0x21, 4, SECTOR, Cycles::MAX.sector),
        (0xD8, 3, BLOCK, Cycles::MAX.block),
        (0xDC, 4, BLOCK, Cycles::MAX.block),
    ] {
        let mut rig = Rig::with(&image);
        let address = 0x1_2345_u32.to_be_bytes();
        rig.command(WREN);
        rig.send(&[&[code], &address[4 - bytes..]].concat());
        rig.wait(time - Time::from_us(5));
        assert_eq!(rig.register(RDSR), 0b11, "{code:02X}h");
        rig.wait(Time::from_us(5));
        assert_eq!(rig.register(RDSR), 0, "{code:02X}h");
        let start = 0x1_2345 & !(size - 1);
        assert_eq!(rig.memory(start - 1, 2), [0, 0xFF], "{code:02X}h");
        assert_eq!(rig.memory(start + size - 1, 2), [0xFF, 0], "{code:02X}h");
    }
}

/// Table 10.
#[test]
fn the_octal_modes_erase_too() {
    for mode in OCTAL {
        let mut rig = Rig::of(mode, &[0; 2 * SECTOR]);
        rig.sector_erase(SECTOR as u32);
        assert_eq!(rig.memory(SECTOR - 1, 2), [0, 0xFF]);
        rig.write(&rig.at(0xDC, 0, &[]), Cycles::MAX.block);
        assert_eq!(rig.memory(0, 1), [0xFF]);
    }
}

/// Section 10-20, with both instructions.
#[test]
fn a_chip_erase_leaves_all_ones() {
    for code in [0x60, 0xC7] {
        let mut rig = Rig::with(&[1, 2, 3]);
        rig.command(WREN);
        rig.command(code);
        rig.wait(Cycles::MAX.chip - Time::from_us(5));
        assert_eq!(rig.register(RDSR), 0b11);
        rig.wait(Time::from_us(5));
        assert_eq!(rig.register(RDSR), 0);
        assert_eq!(rig.memory(0, 3), [0xFF; 3]);
    }
}

/// Table 24: tPP. Section 10-21: "The Write in Progress (WIP) bit [...] sets 1
/// during the tPP timing, and sets 0 when Page Program Cycle is completed, and
/// the Write Enable Latch (WEL) bit is reset."
#[test]
fn a_program_takes_its_time() {
    let mut rig = Rig::new();
    rig.command(WREN);
    rig.send(&rig.at(0x12, 0, &[1]));
    rig.wait(Cycles::MAX.program - Time::from_us(5));
    assert_eq!(rig.register(RDSR), 0b11);
    rig.wait(Time::from_us(5));
    assert_eq!(rig.register(RDSR), 0);
}

/// Section 10-1: a write needs WREN before it.
#[test]
fn a_write_without_write_enable_does_nothing() {
    let mut rig = Rig::with(&[0xF0]);
    for bytes in [vec![0x12, 0, 0, 0, 0, 0], vec![0x21, 0, 0, 0, 0], vec![0x60]] {
        rig.send(&bytes);
        assert_eq!(rig.register(RDSR), 0);
    }
    assert_eq!(rig.memory(0, 1), [0xF0]);
}

/// Sections 10-18, 10-19 and 10-21: CS# "must go high exactly at the byte
/// boundary", "otherwise, the instruction will be rejected and not executed".
/// Section 6 checks the length of a command.
#[test]
fn a_write_that_ends_elsewhere_is_rejected() {
    let mut rig = Rig::with(&[0xF0]);
    // Half a byte more than an address and a byte.
    let mut edges: Vec<Option<u8>> = [0x12, 0, 0, 0, 0, 0]
        .iter()
        .flat_map(|&byte: &u8| (0..16).map(move |n| Some(byte >> (7 - n / 2) & 1)))
        .collect();
    edges.extend([Some(0); 8]);
    rig.command(WREN);
    rig.try_edges(&edges).unwrap();
    assert_eq!(rig.register(RDSR), 0b10);
    rig.send(&[0x21, 0, 0, 0, 0, 0]);
    assert_eq!(rig.register(RDSR), 0b10);
    rig.send(&[0x60, 0]);
    assert_eq!(rig.register(RDSR), 0b10);
    assert_eq!(rig.memory(0, 1), [0xF0]);
}

/// Section 10-21, for DTR OPI: "CS# must go high when SCLK is low", and the
/// data are an even number of bytes.
#[test]
fn a_program_at_double_rate_ends_with_a_whole_clock() {
    let mut rig = Rig::of(Mode::Dtr, &[]);
    rig.write(&rig.at(0x12, 0, &[1, 2, 3]), ns(10));
    assert_eq!(rig.register(RDSR), 0b10);
    assert_eq!(rig.memory(0, 2), [0xFF; 2]);
}

/// The datasheet says nothing about a program without data.
#[test]
fn a_program_without_data_is_undefined() {
    let mut rig = Rig::new();
    rig.command(WREN);
    let what = undefined(rig.try_send(&rig.at(0x12, 0, &[]), 0, 0));
    assert_eq!(what, "a program of an MX25LM51245G without data");
}

/// Note 6 of table 13.
#[test]
fn a_program_at_an_odd_address_is_undefined_at_double_rate() {
    let mut rig = Rig::of(Mode::Dtr, &[]);
    rig.command(WREN);
    let what = undefined(rig.try_send(&rig.at(0x12, 1, &[1, 2]), 0, 0));
    assert_eq!(what, "an odd address of an MX25LM51245G at double transfer rate");
}

/// Section 7, item 5: "While a Write Status Register, Program or Erase
/// operation is in progress, access to the memory array is neglected".
#[test]
fn a_busy_chip_takes_only_the_reads_of_its_state() {
    let mut rig = Rig::with(&[0x55]);
    rig.command(WREN);
    rig.send(&rig.at(0x21, SECTOR as u32, &[]));
    assert_eq!(rig.read(0, 1), [None]);
    assert_eq!(rig.registers(RDID, 0, 1), [None]);
    // Section 10-7: all but CRCERR "would be rejected".
    assert_eq!(rig.cr2_read(DUMMIES), None);
    assert_eq!(rig.cr2_read(CRC_STATUS), Some(0));
    rig.send(&[0x04]);
    rig.send(&[0x00]);
    assert_eq!(rig.register(RDSR), 0b11);
    assert_eq!(rig.register(RDCR), 0b111);
    assert_eq!(rig.register(RDSCUR), 0);
    rig.cr2_write(DUMMIES, 1);
    rig.wait(Cycles::MAX.sector);
    assert_eq!(rig.cr2_read(DUMMIES), Some(0));
    assert_eq!(rig.read(0, 1), [Some(0x55)]);
}

/// Table 3: BP3 to BP0 protect 1, 2, 4 blocks and so on, at the top, or with
/// TB at the bottom.
#[test]
fn the_protected_area_is_as_large_as_bp_has_it() {
    let last = SIZE as u32 - 1;
    for is_bottom in [false, true] {
        for level in [1, 2, 7, 10] {
            let mut rig = Rig::new();
            rig.status_write(level << 2, if is_bottom { 0b1111 } else { 0b0111 });
            let size = 0x1_0000 << (level - 1);
            let edge = size - 1;
            // The innermost address that is protected, and its neighbour.
            let [inside, outside] =
                if is_bottom { [edge, edge + 1] } else { [last - edge, last - edge - 1] };
            for (address, is_open) in [(inside, false), (outside, true)] {
                rig.program(address, &[0]);
                let expected = if is_open { [0] } else { [0xFF] };
                assert_eq!(rig.memory(address as usize, 1), expected, "{level} {is_bottom}");
            }
        }
        for level in [0, 11, 15] {
            let mut rig = Rig::new();
            rig.status_write(level << 2, if is_bottom { 0b1111 } else { 0b0111 });
            for address in [0, last] {
                rig.program(address, &[0]);
                let expected = if level == 0 { [0] } else { [0xFF] };
                assert_eq!(rig.memory(address as usize, 1), expected, "{level} {is_bottom}");
            }
        }
    }
}

/// Section 9-4: P_FAIL and E_FAIL say that the region is protected, until the
/// next one succeeds. Section 9-1: WEL is reset then too.
#[test]
fn a_write_to_a_protected_area_fails() {
    let mut rig = Rig::new();
    rig.status_write(0b0100, 0b0111);
    let last = SIZE as u32 - 1;
    rig.write(&rig.at(0x12, last, &[0]), ns(10));
    assert_eq!((rig.register(RDSR), rig.register(RDSCUR)), (0b0100, P_FAIL));
    rig.write(&rig.at(0x21, last, &[]), ns(10));
    assert_eq!((rig.register(RDSR), rig.register(RDSCUR)), (0b0100, P_FAIL | E_FAIL));
    rig.program(0, &[0]);
    assert_eq!(rig.register(RDSCUR), E_FAIL);
    rig.sector_erase(0);
    assert_eq!(rig.register(RDSCUR), 0);
}

/// Section 10-20: Chip Erase "will be only executed when BP3-BP0 all set to
/// “0”."
#[test]
fn a_chip_erase_needs_an_unprotected_chip() {
    let mut rig = Rig::with(&[1]);
    rig.status_write(0b0100, 0b0111);
    rig.write(&[0x60], ns(10));
    assert_eq!((rig.register(RDSR), rig.register(RDSCUR)), (0b0100, E_FAIL));
    assert_eq!(rig.memory(0, 1), [1]);
}
