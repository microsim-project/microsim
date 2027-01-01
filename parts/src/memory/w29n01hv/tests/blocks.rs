//! The order of programs, invalid blocks, and what is kept without power.

use super::*;

/// Section 12.2: "All initial invalid blocks are marked with non-FFh at the
/// first byte of spare area on the 1st or 2nd page".
#[test]
fn an_invalid_block_is_marked_and_fails() {
    let mut rig = Rig::new();
    rig.flash.clone().block_invalidate(&mut rig.sim, 3);
    for page in [3 * PAGES, 3 * PAGES + 1] {
        rig.load(page, 2048);
        assert_eq!(rig.read(2), known(&[0, 0xFF]));
    }
    assert_eq!(rig.erase(3 * PAGES), 0xE1);
    assert_eq!(rig.page(3 * PAGES), vec![None; PAGE], "the mark is lost");
    assert_eq!(rig.erase(4 * PAGES), 0xE0);
}

/// Section 12.1: "Block 0 [...] is guaranteed to be a valid block".
#[test]
#[should_panic(expected = "block 0 of a W29N01HV is never invalid")]
fn block_0_is_never_invalid() {
    let mut rig = Rig::new();
    rig.flash.clone().block_invalidate(&mut rig.sim, 0);
}

/// Section 12.3 and table 9.4: bit 0 of the status shows a failure, until the
/// next operation.
#[test]
fn a_program_of_a_worn_block_fails() {
    let mut rig = Rig::new();
    assert_eq!(rig.program(0, 0, &[0x0F]), 0xE0);
    rig.flash.clone().block_wear(&mut rig.sim, 0);
    assert_eq!(rig.program(1, 0, &[0x0F]), 0xE1);
    assert_eq!(rig.page(1)[..2], [None, Some(0xFF)]);
    assert_eq!(rig.page(0)[0], Some(0x0F), "the other pages are as they were");
    assert_eq!(rig.program(PAGES, 0, &[0x0F]), 0xE0);
}

/// Table 10.7: NoP is 4.
#[test]
fn a_fifth_program_of_a_page_is_a_finding() {
    let mut rig = Rig::new().lenient();
    for column in 0..4 {
        rig.program(0, column, &[0]);
    }
    assert_eq!(rig.findings(), []);
    rig.program(0, 4, &[0]);
    let by = "more than 4 programs of a page without an erase (NoP)";
    assert_eq!(rig.findings(), [(FindingKind::Protocol, by)]);
    rig.erase(0);
    rig.program(0, 0, &[0]);
    assert_eq!(rig.findings().len(), 1);
}

/// Section 9.2.1: "programming a single bit more than once without first
/// erasing it is not supported".
#[test]
fn programming_a_bit_twice_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.program(0, 0, &[0xF0]);
    rig.program(0, 0, &[0xCF]);
    assert_eq!(rig.findings(), [], "other bits");
    assert_eq!(rig.page(0)[0], Some(0xC0));
    rig.program(0, 0, &[0xFE]);
    let by = "a program of bits that are programmed already (section 9.2.1)";
    assert_eq!(rig.findings(), [(FindingKind::Protocol, by)]);
}

/// Section 12.4: "Random page programming is prohibited". The first page "does
/// not need to be page 0".
#[test]
fn programming_pages_out_of_order_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.program(5, 0, &[0]);
    rig.program(7, 0, &[0]);
    rig.program(PAGES, 0, &[0]);
    assert_eq!(rig.findings(), []);
    rig.program(6, 0, &[0]);
    let by = "a program of a page before one that is programmed (section 12.4)";
    assert_eq!(rig.findings(), [(FindingKind::Protocol, by)]);
}

/// The memory keeps what it holds. The datasheet does not say what a program
/// does that a loss of power cuts short, and the model has it as with a reset.
#[test]
fn what_a_loss_of_power_cuts_short_is_not_known() {
    let mut rig = Rig::new();
    rig.sim.allow(FindingKind::Unpowered);
    rig.program(0, 0, &[0x12]);
    rig.command(0x80);
    rig.place(1, 0);
    rig.data(&[0x34]);
    rig.command(0x10);
    rig.wait(Time::from_us(100));
    rig.io_set(None);
    rig.sim.source_set(rig.supply, 0.0);
    rig.wait(Time::from_ms(1));
    rig.sim.source_set(rig.supply, 3.3);
    rig.wait(Time::from_ms(6));
    assert_eq!(rig.page(0)[..2], known(&[0x12, 0xFF]));
    assert_eq!(rig.page(1)[..2], [None, Some(0xFF)]);
}

/// Section 12.2: "Before the device is shipped from the factory, it will be
/// erased".
#[test]
fn a_memory_is_erased_after_its_image() {
    let mut image = vec![0xFF; SIZE];
    image[PAGE] = 7;
    let mut rig = Rig::cold(&image);
    assert_eq!(rig.page(1)[..2], known(&[7, 0xFF]));
    for page in [0, 2, SIZE / PAGE - 1] {
        assert_eq!(rig.page(page), vec![Some(0xFF); PAGE], "page {page}");
    }
}
