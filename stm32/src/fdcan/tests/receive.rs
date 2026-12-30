//! Tests of the acceptance filters and the Rx FIFOs: RM0456 rev 7 sections
//! 70.3.6 to 70.3.8, 70.3.11, 70.3.12 and 70.4.19 to 70.4.25.

use super::*;

/// A standard filter (table 728) and an extended one (table 730), of the type
/// `kind`, SFT or EFT, with `action`, SFEC or EFEC.
fn standard(kind: u32, action: u32, first: u32, second: u32) -> u32 {
    kind << 30 | action << 27 | first << 16 | second
}

fn extended(kind: u32, action: u32, first: u32, second: u32) -> [u32; 2] {
    [action << 29 | first, kind << 30 | second]
}

/// Sections 70.3.8 and 70.4.22: a frame goes to the element at the put index
/// with its identifier, its length and its data.
#[test]
fn a_frame_is_stored_in_the_rx_fifo() {
    let mut b = bench();
    b.start(0);
    let data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    b.send(std(0x123, &data)).send(ext(0x1234_5678, &data[..5])).pass(700);
    assert_eq!(b.get(reg::RXF0S), 2 << 16 | 2);
    assert_eq!(b.get(reg::IR), RF0N);
    let words = [0x4433_2211, 0x8877_6655];
    assert_eq!(b.element(FIFO_0, 0), [0x123 << 18, 1 << 31 | 8 << 16, words[0], words[1]]);
    let id = 1 << 30 | 0x1234_5678;
    assert_eq!(b.element(FIFO_0, 1), [id, 1 << 31 | 5 << 16, words[0], 0x55]);
    // Classic frames with a length of 9 to 15 have 8 bytes (table 722).
    b.set(reg::RXF0A, 1).send(Frame::with_code(Id::Standard(1), 15, &data));
    b.send(Frame::remote(Id::Standard(2), 3)).pass(700);
    assert_eq!(b.element(FIFO_0, 2), [1 << 18, 1 << 31 | 15 << 16, words[0], words[1]]);
    assert_eq!(b.element(FIFO_0, 0)[..2], [1 << 29 | 2 << 18, 1 << 31 | 3 << 16]);
    // The controller has acknowledged them all.
    assert!(b.station.lock().unwrap().queue.is_empty());
    let errors = |(_, event): &(_, _)| matches!(event, Event::Error { .. });
    assert!(!b.station.lock().unwrap().events.iter().any(errors));
}

/// Sections 70.3.6 and 70.4.22: a full FIFO in blocking mode loses the next
/// frame, and in overwrite mode its oldest one.
#[test]
fn a_full_fifo_blocks_or_overwrites() {
    for (fifo, at, status, acknowledge, overwrite, shift) in
        [(0, FIFO_0, reg::RXF0S, reg::RXF0A, F0OM, 0), (1, FIFO_1, reg::RXF1S, reg::RXF1A, F1OM, 3)]
    {
        let targets = fifo << 4 | fifo << 2;
        let mut b = bench();
        b.set(reg::RXGFC, targets).start(0);
        (1..=2).for_each(|id| _ = b.send(std(id, &[])));
        b.pass(400);
        assert_eq!(b.get(reg::IR), RF0N << shift);
        b.set(reg::IR, FLAGS).send(std(3, &[])).pass(200);
        assert_eq!(b.get(reg::IR), (RF0N | RF0F) << shift);
        assert_eq!(b.get(status), 1 << 24 | 3);
        b.set(reg::IR, FLAGS).send(std(4, &[])).pass(200);
        assert_eq!(b.get(reg::IR), RF0L << shift);
        assert_eq!(b.get(status), 1 << 25 | 1 << 24 | 3);
        assert_eq!(b.element(at, 0)[0], 1 << 18);
        // "When RF0L is cleared, this bit is also cleared."
        b.set(reg::IR, FLAGS);
        assert_eq!(b.get(status), 1 << 24 | 3);
        // The acknowledge index is that of the last element read.
        b.set(acknowledge, 1);
        assert_eq!((b.get(status), b.get(acknowledge)), (2 << 8 | 1, 1));
        b.send(std(5, &[])).pass(200);
        assert_eq!(b.get(status), 1 << 16 | 2 << 8 | 2);
        assert_eq!(b.element(at, 0)[0], 5 << 18);

        let mut b = bench();
        b.set(reg::RXGFC, targets | overwrite).start(0);
        (1..=4).for_each(|id| _ = b.send(std(id, &[])));
        b.pass(800);
        assert_eq!(b.get(reg::IR), (RF0N | RF0F) << shift);
        assert_eq!(b.get(status), 1 << 24 | 1 << 16 | 1 << 8 | 3);
        assert_eq!([0, 1, 2].map(|index| b.element(at, index)[0] >> 18), [4, 2, 3]);
        // It was full before.
        b.set(reg::IR, FLAGS).send(std(5, &[])).pass(200);
        assert_eq!(b.get(reg::IR), RF0N << shift);
    }
}

/// Section 70.3.7: "The FDCAN does not check for erroneous values."
#[test]
fn an_acknowledge_index_outside_the_fifo_is_a_fault() {
    for (sent, index) in [(0, 0), (2, 2), (3, 3), (3, 7)] {
        let mut b = bench();
        b.start(0);
        (0..sent).for_each(|id| _ = b.send(std(id, &[])));
        b.pass(600);
        assert!(b.refused(reg::RXF0A, index).contains("FIFO acknowledge index"), "{index}");
    }
}

/// Where a frame goes: to FIFO 0 or 1, with the index of the filter that
/// matched, if one did.
type Target = Option<(u32, Option<u32>)>;

/// Send `frame` with `rxgfc` and the filters, and see where it goes.
fn filtered(rxgfc: u32, filters: &[(u32, u32)], frame: Frame) -> Target {
    let mut b = bench();
    b.set(reg::RXGFC, rxgfc);
    filters.iter().for_each(|&(addr, value)| _ = b.poke(addr, value));
    b.start(0).send(frame).pass(400);
    assert!(b.station.lock().unwrap().queue.is_empty());
    let stored = [reg::RXF0S, reg::RXF1S].map(|status| b.get(status) & 0xF);
    let at = match stored {
        [0, 0] => return None,
        [1, 0] => (0, FIFO_0),
        [0, 1] => (1, FIFO_1),
        _ => panic!("{stored:?}"),
    };
    let word = b.element(at.1, 0)[1];
    Some((at.0, (word >> 31 == 0).then_some(word >> 24)))
}

/// Table 728: the types of the standard filters, and what a match does.
#[test]
fn the_standard_filters_match_as_their_type_says() {
    // Two elements, the second of which takes all else to FIFO 1.
    let last = standard(0b10, 0b010, 0, 0);
    let to = |element: u32, id: u16| {
        let filters = [(STANDARD_FILTERS, element), (STANDARD_FILTERS + 4, last)];
        filtered(2 << LSS.trailing_zeros(), &filters, std(id, &[]))
    };
    let (first, second) = (Some((0, Some(0))), Some((1, Some(1))));
    let range = standard(0b00, 0b001, 0x100, 0x1FF);
    for (id, expected) in [(0xFF, second), (0x100, first), (0x1FF, first), (0x200, second)] {
        assert_eq!(to(range, id), expected, "{id:#x}");
    }
    let dual = standard(0b01, 0b001, 0x100, 0x1FF);
    for (id, expected) in [(0x100, first), (0x180, second), (0x1FF, first)] {
        assert_eq!(to(dual, id), expected, "{id:#x}");
    }
    let mask = standard(0b10, 0b001, 0x123, 0x70F);
    for (id, expected) in [(0x123, first), (0x1F3, first), (0x124, second), (0x523, second)] {
        assert_eq!(to(mask, id), expected, "{id:#x}");
    }
    let disabled = standard(0b11, 0b001, 0x123, 0x123);
    assert_eq!(to(disabled, 0x123), second);
    for (action, expected) in [
        (0b000, second),
        (0b001, first),
        (0b010, Some((1, Some(0)))),
        (0b011, None),
        (0b100, None),
        (0b101, first),
        (0b110, Some((1, Some(0)))),
        // "Not used".
        (0b111, second),
    ] {
        assert_eq!(to(standard(0b01, action, 0x123, 0x123), 0x123), expected, "{action:#b}");
    }
}

/// Table 730: the same for the extended filters. XIDAM masks the identifier,
/// but for the type 11.
#[test]
fn the_extended_filters_match_as_their_type_says() {
    let last = extended(0b10, 0b010, 0, 0);
    let to = |element: [u32; 2], id: u32, xidam: u32| {
        let mut b = bench();
        b.set(reg::RXGFC, 2 << LSE.trailing_zeros()).set(reg::XIDAM, xidam);
        for (n, word) in (0..).zip(element.into_iter().chain(last)) {
            b.poke(EXTENDED_FILTERS + 4 * n, word);
        }
        b.start(0).send(ext(id, &[])).pass(400);
        (b.get(reg::RXF0S) & 0xF == 1, b.get(reg::RXF1S) & 0xF == 1)
    };
    let (first, second, all) = ((true, false), (false, true), 0x1FFF_FFFF);
    let (low, high) = (0x0100_0000, 0x1FFF_0000);
    for kind in [0b00, 0b11] {
        let range = extended(kind, 0b001, low, high);
        for (id, expected) in [(low - 1, second), (low, first), (high, first), (high + 1, second)] {
            assert_eq!(to(range, id, all), expected, "{kind:#b} {id:#x}");
        }
        // Masked, the identifier is 0x0100_0000.
        let is_masked = if kind == 0 { first } else { second };
        assert_eq!(to(extended(kind, 0b001, low, low), low + 5, 0x1FFF_0000), is_masked);
    }
    let dual = extended(0b01, 0b001, low, high);
    assert_eq!([low, low + 1, high].map(|id| to(dual, id, all)), [first, second, first]);
    let mask = extended(0b10, 0b001, 0x0123_4567, 0x1F00_00FF);
    assert_eq!([0x01FF_FF67, 0x0123_4566].map(|id| to(mask, id, all)), [first, second]);
    let reject = extended(0b01, 0b011, low, low);
    assert_eq!(to(reject, low, all), (false, false));
    assert_eq!(to(extended(0b01, 0b000, low, low), low, all), second);
}

/// Section 70.4.19: how many filters there are, and what becomes of frames that
/// match none, and of remote frames.
#[test]
fn rxgfc_has_the_frames_that_match_no_filter() {
    let (standard_frame, extended_frame) = (std(0x123, &[]), ext(0x123, &[]));
    for (value, fifo) in [(0b00, Some(0)), (0b01, Some(1)), (0b10, None), (0b11, None)] {
        let expected = fifo.map(|fifo| (fifo, None));
        // The other kind goes elsewhere.
        let other = !value & 1;
        assert_eq!(filtered(value << 4 | other << 2, &[], standard_frame), expected);
        assert_eq!(filtered(value << 2 | other << 4, &[], extended_frame), expected);
    }
    // The filter past the last does not count, and more than 28 or 8 are 28 or
    // 8.
    let at = |index: u32| (STANDARD_FILTERS + 4 * index, standard(0b01, 0b010, 0x123, 0x123));
    let matched = |index| Some((1, Some(index)));
    let count = |count: u32| count << LSS.trailing_zeros();
    assert_eq!(filtered(count(5), &[at(5)], standard_frame), Some((0, None)));
    assert_eq!(filtered(count(6), &[at(5)], standard_frame), matched(5));
    assert_eq!(filtered(count(31), &[at(27)], standard_frame), matched(27));
    let word = extended(0b01, 0b010, 0x123, 0x123);
    let at = |index: u32| {
        let addr = EXTENDED_FILTERS + 8 * index;
        [(addr, word[0]), (addr + 4, word[1])]
    };
    let count = |count: u32| count << LSE.trailing_zeros();
    assert_eq!(filtered(count(2), &at(2), extended_frame), Some((0, None)));
    assert_eq!(filtered(count(15), &at(7), extended_frame), matched(7));

    let remotes = [Id::Standard(0x123), Id::Extended(0x123)].map(|id| Frame::remote(id, 0));
    for (rxgfc, taken) in [(0, [true, true]), (RRFS, [false, true]), (RRFE, [true, false])] {
        assert_eq!(remotes.map(|frame| filtered(rxgfc, &[], frame).is_some()), taken);
    }
    assert!(filtered(RRFS | RRFE, &[], standard_frame).is_some());
}

/// Section 70.4.21: FDCAN_HPMS tells where a frame with priority went.
#[test]
fn a_priority_filter_sets_hpm() {
    let mut b = bench();
    b.set(reg::RXGFC, 3 << LSS.trailing_zeros() | 2 << LSE.trailing_zeros());
    for (n, action) in (0..).zip([0b100, 0b101, 0b110]) {
        b.poke(STANDARD_FILTERS + 4 * n, standard(0b01, action, n, n));
    }
    let [first, second] = extended(0b01, 0b110, 7, 7);
    b.poke(EXTENDED_FILTERS + 8, first).poke(EXTENDED_FILTERS + 12, second);
    b.start(0);
    for (frame, hpms, flags) in [
        (std(0, &[]), 0, 0),
        (std(1, &[]), 1 << 8 | 0b10 << 6, RF0N),
        (std(1, &[]), 1 << 8 | 0b10 << 6 | 1, RF0N),
        (std(2, &[]), 2 << 8 | 0b11 << 6, RF0N << 3),
        (ext(7, &[]), 1 << 15 | 1 << 8 | 0b11 << 6 | 1, RF0N << 3),
        (std(1, &[]), 1 << 8 | 0b10 << 6 | 2, RF0N | RF0F),
        // An overrun.
        (std(1, &[]), 1 << 8 | 0b01 << 6, RF0L),
    ] {
        b.set(reg::IR, FLAGS).send(frame).pass(200);
        assert_eq!((b.get(reg::HPMS), b.get(reg::IR)), (hpms, HPM | flags), "{frame:?}");
    }
    b.stop(0);
    assert_eq!(b.get(reg::HPMS), 0, "CCE");
}

/// Section 70.3.6: with an error, "The put index of the matching Rx FIFO is not
/// updated, but the related Rx FIFO element is partly overwritten".
#[test]
fn a_damaged_frame_overwrites_the_next_element() {
    let mut b = bench();
    b.start(0).send(std(0x555, &[0x55; 8]));
    // Within the sixth byte.
    b.pass(2 * (19 + 44)).hold(20).pass(20);
    assert_eq!((b.get(reg::RXF0S), b.get(reg::IR) & (RF0N | HPM)), (0, 0));
    assert_eq!(b.element(FIFO_0, 0)[..3], [0x555 << 18, 1 << 31 | 8 << 16, 0x5555_5555]);

    // A full FIFO in blocking mode takes nothing.
    let mut b = bench();
    b.start(0);
    (1..=3).for_each(|id| _ = b.send(std(id, &[])));
    b.pass(400).send(std(0x555, &[0x55; 8])).pass(2 * (19 + 44)).hold(20).pass(20);
    assert_eq!(b.element(FIFO_0, 0)[0], 1 << 18);
}
