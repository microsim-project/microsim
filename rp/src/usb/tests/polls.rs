//! The interrupt endpoints that the host polls: section 4.1.2.9.4.

use microsim_proto::usb::Speed;

use super::transfers::*;
use super::*;

/// The endpoint control register (table 416): enabled, single buffered, with an
/// interrupt per buffer.
const POLLED: u32 = 1 << 31 | 1 << 29 | 3 << 26;
/// The interval, in milliseconds less one.
const INTERVAL_SHIFT: u32 = 16;
/// INTEP_DIR of ADDR_ENDP1 (table 420).
const OUT: u32 = 1 << 25;

/// Where the buffer control register and the buffer of a slot are.
fn control(slot: u32) -> u32 {
    0x80 + 8 * slot
}

fn buffer(slot: u32) -> u32 {
    0x180 + 64 * slot
}

impl Bench {
    /// Set a slot up for endpoint 2 of the device at address 5, and arm its
    /// buffer.
    fn poll(&mut self, slot: u32, flags: u32, direction: u32, value: u32) {
        self.put(8 * slot, POLLED | flags | buffer(slot));
        self.set(ADDR_ENDP + 4 * slot, direction | 2 << 16 | 5);
        self.arm(control(slot), value);
        self.set(INT_EP_CTRL + SET, 1 << slot);
    }
}

/// How many polls each frame has had, from the first frame on.
fn polls(log: &Log) -> Vec<usize> {
    let log = log.lock().unwrap();
    let mut polls = vec![];
    for (_, heard) in log.iter() {
        match heard {
            Heard::Frame => polls.push(0),
            Heard::Token(..) => *polls.last_mut().expect("a poll follows a frame") += 1,
            Heard::Handshake(_) => {}
        }
    }
    polls
}

/// Section 4.1.2.9.4: "Interrupt endpoints are polled by the controller once a
/// SOF packet has been sent", and with a NAK "nothing will happen". With data,
/// BUFF_STATUS is set, for an IN "bit 2" (TinyUSB's `hw_handle_buff_status`).
///
/// On an RP2040 B1 neither NAK_REC nor TRANS_COMPLETE was set.
fn an_interrupt_endpoint_is_polled_after_each_frame_until_it_has_data(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [NAK, NAK, data_in(DataPid::Data1, b"key")]);
    bench.set(INTE, INT_BUFF_STATUS);
    bench.poll(1, 0, 0, LAST | DATA1 | AVAILABLE | 8);
    bench.wait(Time::from_ms(2));
    assert_eq!(polls(&log), [1, 1]);
    assert_eq!(bench.get(BUFF_STATUS), 0);
    assert!(!bench.interrupted());
    assert_eq!(bench.word(control(1)), LAST | DATA1 | AVAILABLE | 8);
    bench.wait(Time::from_ms(3));
    // Without an available buffer, "the controller will move onto the next".
    assert_eq!(polls(&log), [1, 1, 1, 0, 0]);
    assert_eq!(heard(&log)[2..], [sent(TokenPid::In, None), acked()]);
    assert!(bench.interrupted());
    assert_eq!(bench.get(BUFF_STATUS), 1 << 2);
    assert_eq!(bench.status() & (NAK_REC | TRANS_COMPLETE), 0);
    assert_eq!(bench.word(control(1)), FULL | LAST | DATA1 | 3);
    assert_eq!(bench.unload(buffer(1), 3), b"key");
}

/// Table 416: the interval is "Specified in ms - 1. For example: a value of 9
/// would poll the endpoint every 10 ms", and "Only applicable for interrupt
/// endpoints".
fn an_interrupt_endpoint_is_polled_at_its_interval(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, vec![NAK; 2]);
    bench.poll(1, 9 << INTERVAL_SHIFT, 0, LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(12));
    assert_eq!(polls(&log), [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0]);

    let (mut bench, log) = hosting(kind, Speed::Full, vec![NAK; 3]);
    bench.poll(1, 0, 0, LAST | AVAILABLE | 8);
    let bulk = POLLED & !(1 << 26) | 9 << INTERVAL_SHIFT | buffer(1);
    bench.put(8, bulk);
    bench.wait(Time::from_ms(3));
    assert_eq!(polls(&log), [1, 1, 1]);
}

/// Table 420: INTEP_DIR is "In=0, Out=1". TinyUSB: "IEP1 OUT is bit 3" of
/// BUFF_STATUS.
fn an_interrupt_endpoint_can_be_an_out(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [NAK, ACK]);
    bench.load(buffer(3), b"led");
    bench.poll(3, 0, OUT, FULL | LAST | AVAILABLE | 3);
    bench.wait(Time::from_ms(3));
    let out = sent(TokenPid::Out, Some((DataPid::Data0, b"led")));
    assert_eq!(heard(&log), [out.clone(), out]);
    assert_eq!(bench.get(BUFF_STATUS), 1 << 7);
    assert_eq!(bench.word(control(3)), LAST | 3);
}

/// Section 4.1.2.9.4: "The controller loops from 1 to 15".
fn the_interrupt_endpoints_have_their_turn_in_order(kind: Kind) {
    let replies = [1, 2, 15].map(|slot| data_in(DataPid::Data0, &[slot]));
    let (mut bench, log) = hosting(kind, Speed::Full, replies);
    for slot in [15, 2, 1] {
        bench.poll(slot, 0, 0, LAST | AVAILABLE | 8);
    }
    bench.wait(Time::from_ms(1));
    assert_eq!(polls(&log), [3]);
    for slot in [1, 2, 15] {
        assert_eq!(bench.unload(buffer(slot), 1), [slot as u8]);
    }
    assert_eq!(bench.get(BUFF_STATUS), 1 << 2 | 1 << 4 | 1 << 30);
}

/// Section 4.1.2.9: "The Host controller prevents a transaction of 64bytes from
/// clashing with the SOF packets." At low speed 15 transactions take longer
/// than a frame, which starts with a keep-alive.
fn the_interrupt_endpoints_that_a_frame_has_no_time_for_are_next_in_the_next(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Low, vec![ACK; 15]);
    for slot in 1..=15 {
        bench.load(buffer(slot), &[slot as u8; 8]);
        bench.poll(slot, 0, OUT, FULL | LAST | AVAILABLE | 8);
    }
    bench.wait(Time::from_ms(3));
    let slots: Vec<u8> = heard(&log)
        .iter()
        .map(|heard| match heard {
            Heard::Token(TokenPid::Out, 5, 2, Some((_, data))) => data[0],
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(slots, (1..=15).collect::<Vec<u8>>());
    let log = log.lock().unwrap();
    assert!(log[14].0 - log[0].0 > Time::from_ms(1));
}

/// The model's choice: the endpoints have their turns also while firmware's own
/// transfer waits for its device.
fn interrupt_endpoints_are_polled_between_the_transactions_of_a_transfer(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, vec![NAK; 40]);
    bench.set(NAK_POLL, 200 << 16);
    bench.put(0x100, BULK);
    bench.put(0x80, FULL | LAST | AVAILABLE | 3);
    bench.start(SEND_DATA);
    bench.poll(1, 0, 0, LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(3));
    let log = log.lock().unwrap();
    let after_frames: Vec<&Heard> =
        log.windows(2).filter(|pair| pair[0].1 == Heard::Frame).map(|pair| &pair[1].1).collect();
    assert_eq!(after_frames, vec![&sent(TokenPid::In, None); 3]);
    let outs = log.iter().filter(|(_, heard)| matches!(heard, Heard::Token(TokenPid::Out, ..)));
    assert!(outs.count() > 8);
}

/// Erratum RP2040-E3: "the controller doesn't reset the buffer selector to
/// zero", so "the interrupt transfer can potentially raise the buffer done flag
/// with BUF1 selected instead of BUF0". The RP2350 fixes it (section 12.7.2.1
/// of its datasheet).
fn an_interrupt_endpoint_can_name_the_wrong_buffer_after_a_transfer(kind: Kind) {
    let (mut bench, _) = hosting(kind, Speed::Full, [ACK, data_in(DataPid::Data0, b"key")]);
    bench.put(0x100, BULK);
    bench.put(0x80, FULL | LAST | AVAILABLE | 3);
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(50));
    bench.set(BUFF_STATUS, 1);
    bench.poll(1, 0, 0, LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(1));
    let wrong = kind.pick(1 << 2, 0);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (1 << 2, wrong));
    assert_eq!(bench.word(control(1)), FULL | LAST | 3);
}

/// Section 4.1.2.9.4: "the transfer is dealt with the same as a normal IN or
/// OUT transfer". USB 2.0 section 5.7.5: after an error the host tries again
/// "at the next period".
///
/// On an RP2040 B1 a poll without an answer did not set RX_TIMEOUT.
fn a_poll_without_an_answer_is_tried_again_and_a_stall_ends_it(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [Reply::Nothing, STALLED]);
    bench.poll(1, 0, 0, LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(1));
    assert_eq!(bench.status(), 0);
    assert_eq!(bench.word(control(1)), LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(3));
    assert_eq!(bench.status(), STALL_REC);
    assert_eq!(polls(&log), [1, 1, 0, 0]);
    assert_eq!(bench.get(BUFF_STATUS), 0);
}

/// Section 4.1.2.9.4: "poll any interrupt endpoint with the EP_ACTIVE bit set".
fn an_interrupt_endpoint_that_is_not_active_is_not_polled(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [NAK]);
    bench.poll(1, 0, 0, LAST | AVAILABLE | 8);
    bench.wait(Time::from_ms(1));
    bench.set(INT_EP_CTRL + CLEAR, 1 << 1);
    bench.wait(Time::from_ms(2));
    assert_eq!(polls(&log), [1, 0, 0]);
}

/// Section 4.1.2.7.1: the controller may see an AVAILABLE before what is
/// written with it, of an endpoint that it polls.
fn an_available_with_the_rest_is_a_finding_for_an_active_endpoint(kind: Kind) {
    let (mut bench, _) = hosting(kind, Speed::Full, vec![NAK; 2]);
    bench.chip.sim().allow(FindingKind::SetupTime);
    for (active, findings) in [(0, 0), (1 << 2, 1)] {
        bench.set(INT_EP_CTRL, active);
        bench.put(control(2), LAST | AVAILABLE | 8);
        assert_eq!(bench.findings(FindingKind::SetupTime), findings);
        bench.put(control(2), 0);
    }
}

on_both!(
    both: [
        an_interrupt_endpoint_is_polled_after_each_frame_until_it_has_data,
        an_interrupt_endpoint_is_polled_at_its_interval,
        an_interrupt_endpoint_can_be_an_out,
        the_interrupt_endpoints_have_their_turn_in_order,
        the_interrupt_endpoints_that_a_frame_has_no_time_for_are_next_in_the_next,
        interrupt_endpoints_are_polled_between_the_transactions_of_a_transfer,
        an_interrupt_endpoint_can_name_the_wrong_buffer_after_a_transfer,
        a_poll_without_an_answer_is_tried_again_and_a_stall_ends_it,
        an_interrupt_endpoint_that_is_not_active_is_not_polled,
        an_available_with_the_rest_is_a_finding_for_an_active_endpoint,
    ],
    rp2040: [],
    rp2350: [],
);
