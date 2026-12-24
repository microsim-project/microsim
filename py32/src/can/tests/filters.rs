//! The filters: RM sections 33.3.6 and 33.4.13 to 33.4.15.

use super::*;

/// A mask that has the ID of a standard message, the format or nothing count.
const STANDARD: u32 = !(0x7FF << 18);

fn passes(code: [u32; 3], mask: [u32; 3], frame: Frame) -> bool {
    let mut bus = Bus::new();
    bus.filter(code, mask);
    bus.start(0);
    bus.sends(frame);
    assert_eq!(bus.get(reg::WECR) >> 16, 0, "the frame had no error");
    bus.flags() & RIF != 0
}

/// "The corresponding bit in the CODE register is ignored if the corresponding
/// MASK bit is 1."
#[test]
fn a_filter_compares_the_bits_that_its_mask_leaves() {
    let code = [0x120 << 18, 0, 0];
    let mask = [STANDARD | 0xF << 18, u32::MAX, u32::MAX];
    for (id, expected) in [(0x120, true), (0x12F, true), (0x130, false), (0x020, false)] {
        assert_eq!(passes(code, mask, standard(id, &[])), expected, "{id:#x}");
    }
}

#[test]
fn a_filter_compares_the_format() {
    let mask = [u32::MAX, !(buffers::IDE | buffers::RMF), u32::MAX];
    let code = [0, buffers::IDE, 0];
    assert!(passes(code, mask, Frame::data(Id::Extended(5), &[1])));
    assert!(!passes(code, mask, Frame::remote(Id::Extended(5), 1)));
    assert!(!passes(code, mask, standard(5, &[])));
}

/// "The received data is received as long as it passes any of the 12 groups of
/// filters", those that are enabled.
#[test]
fn a_message_passes_if_any_filter_lets_it() {
    let mut bus = Bus::new();
    for (n, id) in [(0, 0x100), (5, 0x200), (11, 0x300)] {
        bus.set(reg::ACFCR, 1 << AE | 1 << (AE + 5) | n);
        bus.filter([id << 18, 0, 0], [STANDARD, u32::MAX, u32::MAX]);
    }
    bus.start(0);
    for (id, flag) in [(0x100, RIF), (0x200, RIF), (0x300, 0), (0x400, 0)] {
        bus.sends(standard(id, &[]));
        assert_eq!(bus.flags() & RIF, flag, "{id:#x}");
    }
}

/// Filter 0 is enabled after a reset, with a value that nobody knows.
#[test]
fn a_filter_that_was_not_written_is_a_fault() {
    for masks in [0, 3] {
        let mut bus = Bus::untouched();
        bus.set(reg::ACBTR, TIMING).set(reg::RLSSP, RLSSP_RESET | PRESCALER);
        for (n, mask) in (0..masks).zip([STANDARD, u32::MAX, u32::MAX]) {
            bus.set(reg::ACFM + 4 * n, mask);
        }
        bus.start(0);
        bus.queue(standard(1, &[]));
        assert!(bus.try_wait(BIT * 60).unwrap_err().contains("filter"));
    }
}

/// The lower bits of a standard message's ID mean nothing. They do not matter
/// to a message that its upper ones tell from the filter's.
#[test]
fn a_filter_that_depends_on_reserved_bits_is_a_fault() {
    let mut bus = Bus::new();
    bus.filter([0x100 << 18 | 1, 0, 0], [0xE000_0000, u32::MAX, u32::MAX]);
    bus.start(0);
    bus.sends(standard(0x101, &[]));
    assert_eq!(bus.flags(), 0);
    bus.queue(standard(0x100, &[]));
    assert!(bus.try_wait(BIT * 60).unwrap_err().contains("reserved"));
}
