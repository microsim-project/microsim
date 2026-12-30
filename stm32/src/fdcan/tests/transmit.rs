//! Tests of the Tx FIFO, the Tx queue and the Tx events: RM0456 rev 7 sections
//! 70.3.4, 70.3.6, 70.3.9, 70.3.10 and 70.4.26 to 70.4.36.

use super::*;

/// The first three quarters of a frame without data take less than this in
/// microseconds, and it is through after the other.
const WITHIN: u64 = 50;
const THROUGH: u64 = 200;

/// The first two words of the Tx event `index`.
fn event(b: &mut Bench, index: u32) -> [u32; 2] {
    [0, 4].map(|word| b.peek(EVENTS + 8 * index + word))
}

/// Section 70.3.9: the words of a Tx buffer make the frame.
#[test]
fn a_tx_buffer_goes_out_as_a_frame() {
    let data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    let frames = [
        std(0x123, &data),
        ext(0x1234_5678, &data[..5]),
        Frame::remote(Id::Extended(0x155), 6),
        Frame::remote(Id::Standard(0x155), 0),
        Frame::with_code(Id::Standard(5), 13, &data),
    ];
    let mut b = bench();
    b.start(0);
    for (frame, buffer) in frames.iter().zip([0, 1, 2, 0, 1]) {
        // ESI, FDF and BRS do not matter without FDOE.
        b.fill(buffer, frame, 0b11 << 20).set(reg::TXBAR, 1 << buffer);
        assert_eq!(b.get(reg::TXBRP), 1 << buffer);
        b.pass(400);
        assert_eq!((b.get(reg::TXBRP), b.get(reg::TXBTO)), (0, b.get(reg::TXBTO) | 1 << buffer));
    }
    assert_eq!(b.received(), frames);
    assert_eq!(b.get(reg::PSR) & 0x7, 0);
}

/// Section 70.4.27: the put index, the get index and the free level of the
/// FIFO. Section 70.3.6: it sends "in the order that these messages have been
/// written".
#[test]
fn the_tx_fifo_sends_in_the_order_of_its_buffers() {
    let mut b = bench();
    let status = |b: &mut Bench| {
        let txfqs = b.get(reg::TXFQS);
        (txfqs >> 21 & 1, txfqs >> 16 & 3, txfqs >> 8 & 3, txfqs & 7)
    };
    b.start(0);
    assert_eq!(status(&mut b), (0, 0, 0, 3));
    let frames = [std(3, &[]), std(2, &[]), std(1, &[])];
    (0..).zip(&frames).for_each(|(buffer, frame)| _ = b.fill(buffer, frame, 0));
    b.set(reg::TXBAR, 0b001);
    assert_eq!(status(&mut b), (0, 1, 0, 2));
    // Requests that are there already do not count.
    b.set(reg::TXBAR, 0b111);
    assert_eq!(status(&mut b), (1, 0, 0, 0));
    b.pass(THROUGH / 2);
    assert_eq!((status(&mut b), b.get(reg::IR) & TFE), ((0, 0, 1, 1), 0));
    b.pass(2 * THROUGH);
    assert_eq!((status(&mut b), b.get(reg::IR) & TFE), ((0, 0, 0, 3), TFE));
    assert_eq!(b.received(), frames);
    assert_eq!(b.get(reg::TXBTO), 0b111);
    // "The bits are cleared when a new transmission is requested".
    b.set(reg::TXBAR, 0b001);
    assert_eq!(b.get(reg::TXBTO), 0b110);
}

/// Section 70.3.6: requests start "with the put index", and "The number of
/// requested Tx buffers must not exceed the number of free Tx buffers".
#[test]
fn a_request_off_the_put_index_of_the_fifo_is_a_fault() {
    let what = "a request for a Tx buffer that is not at the put index of an FDCAN's Tx FIFO";
    for request in [0b010, 0b100, 0b101] {
        let mut b = bench();
        b.start(0);
        assert_eq!(b.refused(reg::TXBAR, request), what);
    }
    // A buffer that was cancelled, but not from the head.
    let mut b = bench();
    b.set(reg::CCCR, INIT).set(reg::TXBAR, 0b111).set(reg::TXBCR, 0b010);
    assert_eq!(b.refused(reg::TXBAR, 0b010), what);
    // A write to a buffer that waits.
    let mut b = bench();
    b.set(reg::CCCR, INIT).set(reg::TXBAR, 0b001).poke(BUFFERS_AT + SIZE_OF_ELEMENT, 0);
    let write = b.mcu.write(BUFFERS_AT + SIZE_OF_ELEMENT - 4, Size::Word, 0).unwrap_err();
    assert!(super::what(write).contains("a Tx buffer of an FDCAN with a pending request"));
}

/// Section 70.3.6: the queue sends the message "with the lowest message ID"
/// first. An extended identifier goes by its bits 28 to 18, and of those with
/// the same identifier, "the queue buffer with the lowest buffer number" goes
/// first.
#[test]
fn the_tx_queue_sends_the_lowest_identifier_first() {
    for (frames, order) in [
        ([std(3, &[]), std(2, &[]), std(1, &[])], [2, 1, 0]),
        ([std(5, &[1]), std(4, &[]), std(5, &[2])], [1, 0, 2]),
        ([ext(4 << 18 | 1, &[]), std(5, &[]), ext(4 << 18, &[])], [2, 0, 1]),
        // The standard one has the lowest on the bus.
        ([ext(4 << 18, &[]), std(4, &[]), ext(3 << 18 | 9, &[])], [2, 1, 0]),
    ] {
        let mut b = bench();
        b.set(reg::TXBC, TFQM);
        (0..).zip(&frames).for_each(|(buffer, frame)| _ = b.fill(buffer, frame, 0));
        b.start(0).set(reg::TXBAR, 0b111).pass(4 * THROUGH);
        assert_eq!(b.received(), order.map(|index| frames[index]));
    }
}

/// Section 70.4.27: with the queue, TFGI and TFFL read as 0. "An add request
/// cyclically increments the put index to the next free Tx buffer" (section
/// 70.3.6).
#[test]
fn the_put_index_of_the_queue_is_a_free_buffer() {
    let mut b = bench();
    b.set(reg::TXBC, TFQM).set(reg::CCCR, INIT);
    assert_eq!(b.get(reg::TXFQS), 0);
    b.set(reg::TXBAR, 0b010);
    assert_eq!(b.get(reg::TXFQS), 0);
    b.set(reg::TXBAR, 0b001);
    assert_eq!(b.get(reg::TXFQS), 2 << 16);
    b.set(reg::TXBAR, 0b100);
    assert_eq!(b.get(reg::TXFQS) & 1 << 21, 1 << 21);
    b.set(reg::TXBCR, 0b010);
    assert_eq!(b.get(reg::TXFQS), 1 << 16);
}

/// Sections 70.3.6 and 70.4.30 to 70.4.32: a request that has not started ends
/// at once, and one that has does with its frame.
#[test]
fn a_cancellation_ends_a_request() {
    let mut b = bench();
    b.set(reg::TXBC, TFQM).set(reg::TXBCIE, 0b101).set(reg::TXBTIE, 0b010);
    (0..3).for_each(|n| _ = b.fill(n, &std(n as u16, &[]), EFC));
    b.start(0).set(reg::TXBAR, 0b111).pass(WITHIN);
    b.set(reg::TXBCR, 0b010);
    assert_eq!((b.get(reg::TXBRP), b.get(reg::TXBCF)), (0b101, 0b010));
    assert_eq!(b.get(reg::IR) & TCF, 0, "not enabled");
    b.set(reg::TXBCR, 0b100);
    assert_eq!((b.get(reg::IR) & TCF, b.get(reg::TXBCF)), (TCF, 0b110));
    b.set(reg::IR, FLAGS).set(reg::TXBCR, 0b001);
    assert_eq!((b.get(reg::TXBCR), b.get(reg::TXBRP), b.get(reg::TXBCF)), (1, 1, 0b110));
    b.pass(THROUGH);
    // "If the transmission is successful, the corresponding" TXBTO "and"
    // TXBCF "bits are set."
    let registers = [reg::TXBCR, reg::TXBRP, reg::TXBTO, reg::TXBCF].map(|offset| b.get(offset));
    assert_eq!(registers, [0, 0, 0b001, 0b111]);
    assert_eq!(b.get(reg::IR), TCF | TEFN);
    assert_eq!(event(&mut b, 0)[1] >> 22 & 0b11, 0b10);
    assert_eq!(b.received().len(), 1);
    // One without a request: "CF is set immediately". A new request clears it.
    b.set(reg::TXBAR, 0b001);
    assert_eq!(b.get(reg::TXBCF), 0b110);
    b.pass(THROUGH).set(reg::TXBCR, 0b001);
    assert_eq!(b.get(reg::TXBCF), 0b111);
}

/// Section 70.3.6: "When a transmission request for the Tx buffer referenced by
/// the get index is canceled, the get index is incremented to the next Tx
/// buffer with a transmission request", but not for another.
#[test]
fn a_cancellation_moves_the_get_index_of_the_fifo() {
    let mut b = bench();
    b.set(reg::CCCR, INIT).set(reg::TXBAR, 0b111).set(reg::TXBCR, 0b010);
    assert_eq!(b.get(reg::TXFQS), 1 << 21);
    b.set(reg::TXBCR, 0b001);
    assert_eq!(b.get(reg::TXFQS), 2 << 8 | 2);
    assert_eq!(b.get(reg::IR), 0);
    b.set(reg::TXBCR, 0b100);
    assert_eq!((b.get(reg::TXFQS), b.get(reg::IR)), (3, TFE));
    // It is empty already.
    b.set(reg::IR, TFE).set(reg::TXBCR, 0b100);
    assert_eq!((b.get(reg::TXFQS), b.get(reg::IR)), (3, 0));
}

/// Section 70.3.4: with DAR, a frame that loses arbitration or meets an error
/// is not sent again. Without it, it is.
#[test]
fn dar_sends_a_frame_once() {
    let lost = |cccr: u32| {
        let mut b = bench();
        b.set(reg::CCCR, INIT | CCE | cccr).fill(0, &std(2, &[]), EFC).start(cccr);
        // The other node sends one that goes first, at the same time.
        b.hold(2).send(std(1, &[])).set(reg::TXBAR, 1).pass(400);
        let registers = [reg::TXBRP, reg::TXBTO, reg::TXBCF].map(|offset| b.get(offset));
        (registers, b.received().len(), b.get(reg::RXF0S) & 0xF)
    };
    assert_eq!(lost(0), ([0, 1, 0], 1, 1));
    assert_eq!(lost(DAR), ([0, 0, 1], 0, 1));

    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | DAR).fill(0, &std(0x555, &[]), EFC).start(DAR);
    b.set(reg::TXBAR, 1).pass(WITHIN).hold(14).pass(THROUGH);
    assert_eq!([reg::TXBTO, reg::TXBCF].map(|offset| b.get(offset)), [0, 1]);
    // ET is "always set for transmissions in DAR mode", and CF is not.
    b.fill(1, &std(1, &[]), EFC).set(reg::TXBAR, 0b10).pass(THROUGH);
    assert_eq!([reg::TXBTO, reg::TXBCF].map(|offset| b.get(offset)), [0b10, 1]);
    assert_eq!(event(&mut b, 0)[1] >> 22 & 0b11, 0b10);
}

/// Sections 70.3.6 and 70.3.10: with EFC, a frame that was sent leaves an
/// event, with its message marker.
#[test]
fn a_tx_event_tells_of_a_frame() {
    let mut b = bench();
    let marker = |marker: u32| marker << 24 | EFC;
    b.start(0);
    let frame = Frame::remote(Id::Extended(0x1234_5678), 5);
    b.fill(0, &frame, marker(0xA5)).set(reg::TXBAR, 1).pass(THROUGH);
    assert_eq!(event(&mut b, 0), [0b11 << 29 | 0x1234_5678, 0xA5 << 24 | 0b01 << 22 | 5 << 16]);
    assert_eq!((b.get(reg::TXEFS), b.get(reg::IR)), (1 << 16 | 1, TEFN | TFE));
    // One without EFC leaves none.
    b.fill(1, &std(7, &[]), 0).set(reg::TXBAR, 0b10).pass(THROUGH);
    assert_eq!(b.get(reg::TXEFS), 1 << 16 | 1);

    b.set(reg::IR, FLAGS);
    for buffer in [2, 0] {
        b.fill(buffer, &std(7, &[]), marker(buffer)).set(reg::TXBAR, 1 << buffer).pass(THROUGH);
    }
    assert_eq!((b.get(reg::TXEFS), b.get(reg::IR)), (1 << 24 | 3, TEFN | TEFF | TFE));
    // The fourth is lost.
    b.set(reg::IR, FLAGS).fill(1, &std(8, &[]), EFC).set(reg::TXBAR, 0b10).pass(THROUGH);
    assert_eq!((b.get(reg::TXEFS), b.get(reg::IR)), (1 << 25 | 1 << 24 | 3, TEFL | TFE));
    assert_eq!(event(&mut b, 0)[0], 0b11 << 29 | 0x1234_5678);
    // Section 70.4.36.
    b.set(reg::TXEFA, 1);
    assert_eq!(b.get(reg::TXEFS) & 0xFF_FFFF, 2 << 8 | 1);
    assert_eq!(b.get(reg::TXEFA), 1);
}

/// Section 70.3.4: FDCAN_TXBAR and FDCAN_TXBCR "can be written only when the
/// CCE bit is cleared", which resets the status registers as it is set.
#[test]
fn cce_resets_the_status_registers() {
    let mut b = bench();
    b.set(reg::TXBAR, 0b111).set(reg::TXBCR, 0b111);
    assert_eq!((b.get(reg::TXBRP), b.get(reg::TXBCF)), (0, 0));
    b.fill(0, &std(1, &[]), EFC).start(0).set(reg::TXBAR, 1).pass(THROUGH);
    b.send(std(1, &[])).pass(THROUGH);
    b.set(reg::CCCR, INIT).set(reg::TXBAR, 0b110).set(reg::TXBCR, 0b100);
    let status = [reg::RXF0S, reg::TXFQS, reg::TXBRP, reg::TXBTO, reg::TXBCF, reg::TXEFS];
    let before = status.map(|offset| b.get(offset));
    assert_eq!(before, [1 << 16 | 1, 1 << 8 | 1, 0b010, 1, 0b100, 1 << 16 | 1]);
    b.set(reg::CCCR, INIT | CCE);
    assert_eq!(status.map(|offset| b.get(offset)), [0, 3, 0, 0, 0, 0]);
}

/// Section 70.4.6: with TXP, it "pauses for two CAN bit times before starting
/// the next transmission after successfully transmitting a frame".
#[test]
fn txp_pauses_between_frames() {
    let gap = |cccr: u32| {
        let mut b = bench();
        b.set(reg::CCCR, INIT | CCE | cccr);
        (0..2).for_each(|n| _ = b.fill(n, &std(0x555, &[]), 0));
        b.start(cccr).set(reg::TXBAR, 0b11).pass(2 * THROUGH);
        let station = b.station.lock().unwrap();
        let starts =
            station.events.iter().filter(|(_, event)| matches!(event, Event::Started { .. }));
        let starts: Vec<_> = starts.map(|(at, _)| *at).collect();
        assert_eq!(starts.len(), 2);
        ((starts[1] - starts[0]).as_ps() + 500_000) / 2_000_000
    };
    assert_eq!(gap(TXP) - gap(0), 2);
}
