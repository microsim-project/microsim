//! The transfers of EPx, which firmware starts in host mode: sections 4.1.2.9.1
//! to 4.1.2.9.3.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use microsim_proto::usb::{Connection, Event, Role, Speed, Transceiver};

use super::*;

/// The EPx control and buffer control registers (table 415), and a buffer.
pub(super) const EPX_CTRL: u32 = 0x100;
pub(super) const EPX: u32 = 0x80;
pub(super) const BUFFER: u32 = 0x180;
/// Endpoint control (table 416): enabled, with an interrupt per buffer.
pub(super) const BULK: u32 = 1 << 31 | 1 << 29 | 2 << 26 | BUFFER;
pub(super) const ISOCHRONOUS: u32 = 1 << 31 | 1 << 29 | 1 << 26 | BUFFER;
pub(super) const INTERRUPT: u32 = 1 << 31 | 1 << 29 | 3 << 26 | BUFFER;
pub(super) const DOUBLE: u32 = 1 << 30;
pub(super) const PER_TWO: u32 = 1 << 28;

/// RX_SHORT_PACKET, which only the RP2350 has.
pub(super) fn short(kind: Kind) -> u32 {
    kind.pick(0, RX_SHORT_PACKET)
}

/// SIE_CTRL between transfers.
pub(super) const HOST: u32 = PULLDOWN_EN | SOF_EN | KEEP_ALIVE_EN;

pub(super) const REQUEST: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 0x40, 0];

/// What the device answers to a token.
#[derive(Clone)]
pub(super) enum Reply {
    Handshake(HandshakePid),
    Data(DataPid, Vec<u8>),
    /// These bytes, from the PID on.
    Bytes(Vec<u8>),
    Nothing,
}

pub(super) const ACK: Reply = Reply::Handshake(HandshakePid::Ack);
pub(super) const NAK: Reply = Reply::Handshake(HandshakePid::Nak);
pub(super) const STALLED: Reply = Reply::Handshake(HandshakePid::Stall);

/// What the device has heard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum Heard {
    Frame,
    /// A token to an address and an endpoint, with data unless it is an IN.
    Token(TokenPid, u8, u8, Option<(DataPid, Vec<u8>)>),
    /// The host's answer to data.
    Handshake(Option<HandshakePid>),
}

pub(super) type Log = Arc<Mutex<Vec<(Time, Heard)>>>;

/// A host with a device that gives `replies` in turn, long after its reset.
pub(super) fn hosting(
    kind: Kind,
    speed: Speed,
    replies: impl IntoIterator<Item = Reply>,
) -> (Bench, Log) {
    let mut bench = Bench::unplugged(kind);
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN);
    bench.set(SIE_CTRL, HOST);
    let [dp, dm] = bench.pads();
    let rails = bench.chip.rails();
    let mut part = bench.chip.sim().component_build("J1", None).on(rails);
    let pulls = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };
    let pull_up = part.driver_add(if speed == Speed::Full { dp } else { dm }, pulls);
    part.drive(pull_up, Drive::PullUp);
    let connection = Connection::new(&mut part, Pins { dp, dm }, "a USB device").with_speed(speed);
    let log = Log::default();
    let mut replies: VecDeque<Reply> = replies.into_iter().collect();
    let heard = log.clone();
    part.spawn(async move |cx| {
        cx.delay(Time::from_us(1)).await;
        let mut bus = Transceiver::connect(cx, connection, Role::Device);
        let hear = |what| heard.lock().unwrap().push((cx.now(), what));
        loop {
            let (pid, address, endpoint) = match bus.next_event().await {
                Event::Packet(Ok(Packet::Token { pid, address, endpoint })) => {
                    (pid, address, endpoint)
                }
                Event::Packet(Ok(Packet::Sof { .. })) => {
                    hear(Heard::Frame);
                    continue;
                }
                _ => continue,
            };
            let data = match pid {
                TokenPid::In => None,
                _ => match bus.response_receive().await {
                    Some(Ok(Packet::Data { pid, data })) => Some((pid, data)),
                    other => panic!("data follows a token, not {other:?}"),
                },
            };
            hear(Heard::Token(pid, address, endpoint, data));
            match replies.pop_front().expect("a reply for each token") {
                Reply::Nothing => {}
                Reply::Handshake(pid) => bus.send_next(&Packet::Handshake(pid)).await,
                Reply::Bytes(bytes) => {
                    cx.delay(Time::from_ns(170)).await;
                    bus.bytes_send(&bytes).await;
                }
                Reply::Data(pid, data) => {
                    bus.send_next(&Packet::Data { pid, data }).await;
                    hear(Heard::Handshake(match bus.response_receive().await {
                        Some(Ok(Packet::Handshake(pid))) => Some(pid),
                        None => None,
                        other => panic!("the host answers {other:?}"),
                    }));
                }
            }
        }
    });
    // It has been reset by then, and is in the middle of a frame.
    bench.wait(Time::from_us(152_300));
    assert_eq!(bench.get(SIE_STATUS) & SPEED, if speed == Speed::Full { 2 } else { 1 } << 8);
    log.lock().unwrap().clear();
    (bench, log)
}

/// What the device has heard but for frames.
pub(super) fn heard(log: &Log) -> Vec<Heard> {
    let log = log.lock().unwrap();
    log.iter().map(|(_, heard)| heard.clone()).filter(|heard| *heard != Heard::Frame).collect()
}

pub(super) fn data_in(pid: DataPid, data: &[u8]) -> Reply {
    Reply::Data(pid, data.to_vec())
}

pub(super) fn sent(pid: TokenPid, data: Option<(DataPid, &[u8])>) -> Heard {
    Heard::Token(pid, 5, 2, data.map(|(pid, data)| (pid, data.to_vec())))
}

pub(super) fn acked() -> Heard {
    Heard::Handshake(Some(HandshakePid::Ack))
}

impl Bench {
    /// Start a transfer with endpoint 2 of the device at address 5, as section
    /// 4.1.2.9 has it.
    pub(super) fn start(&mut self, flags: u32) {
        self.set(ADDR_ENDP, 2 << 16 | 5);
        self.set(SIE_CTRL, HOST | flags);
        self.wait(Time::from_ns(42));
        self.set(SIE_CTRL, HOST | flags | START_TRANS);
    }

    /// The bits of SIE_STATUS that a transaction sets, which it clears.
    pub(super) fn status(&mut self) -> u32 {
        let status = self.get(SIE_STATUS) & LOSABLE;
        self.set(SIE_STATUS, status);
        status
    }
}

/// Section 4.1.2.9.1: "The SETUP packet sent from the host always comes from
/// the dedicated 8 bytes of space at offset 0x0 of the DPSRAM". Table 425: the
/// host raises TRANS_COMPLETE if "A setup packet is sent when no data in or
/// data out transaction follows".
fn a_setup_sends_the_first_eight_bytes_of_the_dpsram(kind: Kind) {
    for speed in [Speed::Full, Speed::Low] {
        let (mut bench, log) = hosting(kind, speed, [ACK]);
        bench.load(0, &REQUEST);
        bench.start(SEND_SETUP);
        assert_eq!(bench.get(SIE_CTRL), HOST | SEND_SETUP);
        bench.wait(Time::from_us(250));
        assert_eq!(heard(&log), [sent(TokenPid::Setup, Some((DataPid::Data0, &REQUEST)))]);
        assert_eq!(bench.status(), ACK_REC | TRANS_COMPLETE);
        assert_eq!(bench.get(BUFF_STATUS), 0);
    }
}

/// Section 4.1.2.9.1: with RECEIVE_TRANS the host will "move to the IN phase
/// after sending a setup packet". Section 4.1.2.9.2: it sets "FULL, LAST_BUFF
/// if applicable, DATA_PID, WR_LEN", BUFF_STATUS and TRANS_COMPLETE.
fn a_setup_is_followed_by_an_in(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [ACK, data_in(DataPid::Data1, b"hello")]);
    bench.load(0, &REQUEST);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, LAST | DATA1 | AVAILABLE | 64);
    bench.start(SEND_SETUP | RECEIVE_DATA);
    bench.wait(Time::from_us(100));
    let setup = sent(TokenPid::Setup, Some((DataPid::Data0, &REQUEST)));
    assert_eq!(heard(&log), [setup, sent(TokenPid::In, None), acked()]);
    assert_eq!(bench.word(EPX), FULL | LAST | DATA1 | 5);
    assert_eq!(bench.unload(BUFFER, 5), b"hello");
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (1, 0));
    assert_eq!(bench.status(), ACK_REC | TRANS_COMPLETE | short(kind));
}

/// Section 4.1.2.9.3: "AVAILABLE and FULL must be set for the transfer to
/// start", and in the end "FULL will be set to 0". Bit 0 of BUFF_STATUS is
/// EPx's for an OUT too: TinyUSB stops at any other (`hw_handle_buff_status`).
fn an_out_sends_a_full_buffer(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [ACK]);
    bench.set(INTE, INT_BUFF_STATUS);
    bench.put(EPX_CTRL, BULK);
    bench.load(BUFFER, b"abc");
    bench.start(SEND_DATA);
    // It waits for the buffer.
    bench.wait(Time::from_us(100));
    assert_eq!(heard(&log), []);
    bench.arm(EPX, FULL | LAST | DATA1 | AVAILABLE | 3);
    bench.wait(Time::from_us(50));
    assert_eq!(heard(&log), [sent(TokenPid::Out, Some((DataPid::Data1, b"abc")))]);
    assert_eq!(bench.word(EPX), LAST | DATA1 | 3);
    assert!(bench.interrupted());
    assert_eq!(bench.get(BUFF_STATUS), 1);
    assert_eq!(bench.status(), ACK_REC | TRANS_COMPLETE);
}

/// Section 4.1.2.9.2: "The host state machine will keep performing IN
/// transactions until LAST_BUFF is seen". Erratum RP2040-E4: the buffer
/// selector "is toggled in single buffered mode too", so that "the buffer
/// status can be written back to the BUF1 half", and BUFF_CPU_SHOULD_HANDLE
/// tells. Erratum RP2040-E4 has that "for a transaction lasting multiple
/// packets", so the next transfer starts with buffer 0.
#[cfg(feature = "rp2040")]
fn every_other_status_of_a_transfer_is_in_the_wrong_half(kind: Kind) {
    let replies = [
        data_in(DataPid::Data0, &[1; 64]),
        data_in(DataPid::Data1, &[2; 64]),
        data_in(DataPid::Data0, b"end"),
        data_in(DataPid::Data1, b"new"),
        data_in(DataPid::Data0, b"."),
    ];
    let (mut bench, _) = hosting(kind, Speed::Full, replies);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    bench.wait(Time::from_us(80));
    assert_eq!(bench.word(EPX), FULL | 64);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (1, 0));
    bench.set(BUFF_STATUS, 1);

    bench.arm(EPX, DATA1 | AVAILABLE | 64);
    bench.wait(Time::from_us(80));
    let written = DATA1 | AVAILABLE | 64;
    assert_eq!(bench.word(EPX), (FULL | DATA1 | 64) << 16 | written);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (1, 1));
    assert_eq!(bench.unload(BUFFER, 64), [2; 64]);
    bench.set(BUFF_STATUS, 1);
    assert_eq!(bench.status(), 0);

    bench.put(EPX, 0);
    bench.arm(EPX, LAST | AVAILABLE | 64);
    bench.wait(Time::from_us(80));
    assert_eq!(bench.word(EPX), FULL | LAST | 3);
    assert_eq!(bench.status(), TRANS_COMPLETE);

    // An odd number of packets, after which the next transfer starts anew.
    for (pid, text) in [(DATA1, b"new"), (0, b".  ")] {
        bench.put(EPX, LAST | pid | AVAILABLE | 64);
        bench.start(RECEIVE_DATA);
        bench.wait(Time::from_us(50));
        let length = bench.word(EPX) & 0x3FF;
        assert_eq!(bench.word(EPX), FULL | LAST | pid | length);
        assert_eq!(bench.unload(BUFFER, length), text[..length as usize]);
    }
}

/// Section 4.1.2.9.2: in double buffered mode the host "will toggle between
/// BUF0 and BUF1". Table 416: bit 28 has an interrupt per two buffers.
fn a_double_buffered_transfer_takes_its_buffers_in_turn(kind: Kind) {
    let replies = [data_in(DataPid::Data0, &[1; 64]), data_in(DataPid::Data1, b"end")];
    let (mut bench, _) = hosting(kind, Speed::Full, replies);
    bench.put(EPX_CTRL, BULK & !(1 << 29) | DOUBLE | PER_TWO);
    bench.put(EPX, (LAST | DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    // The first packet takes some 51 µs, the second 11 µs more.
    bench.wait(Time::from_us(56));
    assert_eq!(bench.get(BUFF_STATUS), 0);
    bench.wait(Time::from_us(50));
    assert_eq!(bench.get(BUFF_STATUS), 1);
    assert_eq!(bench.word(EPX), (FULL | LAST | DATA1 | 3) << 16 | FULL | 64);
    assert_eq!(bench.unload(BUFFER, 64), [1; 64]);
    assert_eq!(bench.unload(BUFFER + 64, 3), b"end");
    assert_eq!(bench.status(), TRANS_COMPLETE | short(kind));
}

/// Section 4.1.2.9.2: with a zero length packet "the host state machine will
/// stop listening for more data regardless of if the LAST_BUFF flag was set",
/// and "BUFF_DONE will be set with a data length of 0".
fn a_packet_without_data_ends_an_in(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [data_in(DataPid::Data0, b"")]);
    bench.put(EPX_CTRL, BULK & !(1 << 29) | DOUBLE | PER_TWO);
    bench.put(EPX, (DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    bench.wait(Time::from_us(200));
    assert_eq!(heard(&log), [sent(TokenPid::In, None), acked()]);
    assert_eq!(bench.word(EPX) & 0xFFFF, FULL);
    assert_eq!(bench.get(BUFF_STATUS), 1);
    assert_eq!(bench.status(), TRANS_COMPLETE | short(kind));
}

/// Table 418: NAK_POLL "Sets the wait time in microseconds before trying again
/// if the device replies with a NAK", with a field for each speed (table 432).
/// Section 4.1.2.9.3: "If NAK received raise SIE_STATUS.NAK_REC and send the
/// data packet again".
fn a_nak_has_the_host_try_again_after_a_while(kind: Kind) {
    for (speed, poll) in [(Speed::Full, 40 << 16), (Speed::Low, 40)] {
        let (mut bench, log) = hosting(kind, speed, [NAK, NAK, ACK]);
        bench.set(NAK_POLL, poll);
        bench.put(EPX_CTRL, BULK);
        bench.load(BUFFER, b"abc");
        bench.put(EPX, FULL | LAST | AVAILABLE | 3);
        bench.start(SEND_DATA);
        bench.wait(Time::from_us(500));
        let out = sent(TokenPid::Out, Some((DataPid::Data0, b"abc")));
        assert_eq!(heard(&log), [out.clone(), out.clone(), out]);
        assert_eq!(bench.status(), NAK_REC | ACK_REC | TRANS_COMPLETE);
        let times: Vec<Time> = log.lock().unwrap().iter().map(|(time, _)| *time).collect();
        // The NAK, the token and the data have some 110 bits.
        let least = Time::from_us(40);
        assert!(times[1] - times[0] >= least + speed.bits(80), "{times:?}");
        assert!(times[1] - times[0] <= least + speed.bits(140), "{times:?}");
    }
}

/// Section 4.1.2.9.3: "If STALL received then raise SIE_STATUS.STALL_REC and go
/// to idle". Table 417: bit 11 is "STALL received for host". Table 439: STALL
/// is bit 10. TinyUSB takes the stall for "an alternative response" to
/// BUFF_STATUS and TRANS_COMPLETE.
///
/// An IN left 0xe000 in the buffer control register on an RP2040 B1, of
/// 0x6408, and not STALL.
fn a_stall_ends_a_transfer(kind: Kind) {
    let in_control = LAST | DATA1;
    for (flags, control, left) in
        [(SEND_DATA, FULL, 0), (RECEIVE_DATA, in_control, FULL | in_control)]
    {
        let (mut bench, _) = hosting(kind, Speed::Full, [STALLED]);
        bench.put(EPX_CTRL, BULK);
        bench.put(EPX, control | AVAILABLE | 3);
        bench.start(flags);
        bench.wait(Time::from_us(100));
        assert_eq!(bench.get(INTR) & 1 << 10, 1 << 10);
        assert_eq!(bench.status(), STALL_REC);
        assert_eq!(bench.word(EPX), left);
        assert_eq!(bench.get(BUFF_STATUS), 0);
    }
}

/// Section 4.1.2.9: RX_TIMEOUT is raised without a reply, to a SETUP, an IN and
/// an OUT.
fn a_device_that_does_not_answer_is_a_timeout(kind: Kind) {
    for (flags, control) in [(SEND_SETUP, 0), (SEND_DATA, FULL), (RECEIVE_DATA, 0)] {
        let (mut bench, log) = hosting(kind, Speed::Full, [Reply::Nothing]);
        bench.put(EPX_CTRL, BULK);
        bench.put(EPX, control | AVAILABLE | 3);
        bench.start(flags);
        bench.wait(Time::from_us(300));
        assert_eq!(heard(&log).len(), 1);
        assert_eq!(bench.status(), RX_TIMEOUT);
        assert_eq!(bench.word(EPX), control | AVAILABLE | 3);
        assert_eq!(bench.get(BUFF_STATUS), 0);
    }
}

/// Section 4.1.2.7.4: "For host interrupt and isochronous packets on EPx, the
/// buffer full bit will be set on completion even if the transfer was
/// unsuccessful. The error bits in the SIE_STATUS register can be read".
fn an_interrupt_or_isochronous_in_without_an_answer_completes_its_buffer(kind: Kind) {
    for control in [INTERRUPT, ISOCHRONOUS] {
        let (mut bench, _) = hosting(kind, Speed::Full, [Reply::Nothing]);
        bench.put(EPX_CTRL, control);
        bench.put(EPX, LAST | AVAILABLE | 3);
        bench.start(RECEIVE_DATA);
        bench.wait(Time::from_us(100));
        assert_eq!(bench.word(EPX), FULL | LAST);
        assert_eq!(bench.get(BUFF_STATUS), 1);
        assert_eq!(bench.status(), RX_TIMEOUT);
    }
}

/// Section 4.1.2.9.2: "Raise DATA SEQ ERROR if the data packet has wrong DATA
/// PID". USB 2.0 section 8.6.4: the host acknowledges it, ignores its data and
/// tries again.
fn data_with_the_wrong_pid_is_a_sequence_error(kind: Kind) {
    let replies = [data_in(DataPid::Data1, b"old"), data_in(DataPid::Data0, b"new")];
    let (mut bench, log) = hosting(kind, Speed::Full, replies);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, LAST | AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    bench.wait(Time::from_us(100));
    let token = || sent(TokenPid::In, None);
    assert_eq!(heard(&log), [token(), acked(), token(), acked()]);
    assert_eq!(bench.unload(BUFFER, 3), b"new");
    assert_eq!(bench.status(), DATA_SEQ_ERROR | TRANS_COMPLETE | short(kind));
}

/// Table 425: CRC_ERROR is "Raised by the Serial RX engine". USB 2.0 section
/// 8.4.6.2: data with an error gets no answer.
fn an_in_with_a_crc_error_is_not_acknowledged(kind: Kind) {
    let mut wrong = data(DataPid::Data0, b"abc");
    wrong[1] ^= 1;
    let (mut bench, log) = hosting(kind, Speed::Full, [Reply::Bytes(wrong)]);
    bench.chip.sim().allow(FindingKind::Protocol);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, LAST | AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    bench.wait(Time::from_us(100));
    assert_eq!(heard(&log).len(), 1);
    assert_eq!(bench.status(), CRC_ERROR);
    assert_eq!(bench.word(EPX), LAST | AVAILABLE | 64);
}

/// Section 4.1.2.9.3: "If the endpoint type is Isochronous then there is no ACK
/// phase". Section 4.1.2.7: its buffers have up to 1023 bytes.
fn isochronous_transfers_have_no_handshakes(kind: Kind) {
    let long: Vec<u8> = (0..700).map(|n| (n % 251) as u8).collect();
    let (mut bench, log) = hosting(kind, Speed::Full, [Reply::Nothing]);
    bench.put(EPX_CTRL, ISOCHRONOUS);
    bench.load(BUFFER, &long);
    bench.put(EPX, FULL | LAST | AVAILABLE | 700);
    bench.start(SEND_DATA | SOF_SYNC);
    bench.wait(Time::from_us(1_500));
    assert_eq!(heard(&log), [sent(TokenPid::Out, Some((DataPid::Data0, &long)))]);
    assert_eq!(bench.word(EPX), LAST | 700);
    assert_eq!(bench.status(), TRANS_COMPLETE);

    let (mut bench, log) = hosting(kind, Speed::Full, [Reply::Data(DataPid::Data0, long.clone())]);
    bench.put(EPX_CTRL, ISOCHRONOUS);
    // Whatever the PID (section 4.1.2.8.3).
    bench.put(EPX, LAST | DATA1 | AVAILABLE | 1023);
    bench.start(RECEIVE_DATA | SOF_SYNC);
    bench.wait(Time::from_us(1_500));
    assert_eq!(heard(&log), [sent(TokenPid::In, None), Heard::Handshake(None)]);
    assert_eq!(bench.unload(BUFFER, 700), long);
    assert_eq!(bench.status(), TRANS_COMPLETE | short(kind));
}

/// Section 4.1.2.9: "For longer Isochronous packet the software is responsible
/// for preventing a collision".
fn an_isochronous_transfer_over_the_start_of_a_frame_is_undefined(kind: Kind) {
    let (mut bench, _) = hosting(kind, Speed::Full, [Reply::Nothing]);
    bench.put(EPX_CTRL, ISOCHRONOUS);
    bench.put(EPX, FULL | LAST | AVAILABLE | 1000);
    bench.wait(Time::from_us(300));
    bench.start(SEND_DATA);
    let error = bench.try_wait(Time::from_ms(1)).unwrap_err();
    assert!(error.contains("over the start of a frame"), "{error}");
}

/// Section 4.1.2.9: SOF_SYNC "is used to delay the transaction until after the
/// next SOF", and "only applies to the first packet". "The Host controller
/// prevents a transaction of 64bytes from clashing with the SOF packets."
fn a_transaction_can_wait_for_a_frame_and_never_clashes_with_one(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [NAK, ACK]);
    bench.set(NAK_POLL, 1 << 16);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 64);
    bench.start(SEND_DATA | SOF_SYNC);
    bench.wait(Time::from_ms(1));
    let kinds = |log: &Log| -> Vec<bool> {
        log.lock().unwrap().iter().map(|(_, heard)| *heard == Heard::Frame).collect()
    };
    assert_eq!(kinds(&log), [true, false, false]);

    // A long run of transactions keeps each frame on time.
    let (mut bench, log) = hosting(kind, Speed::Full, vec![NAK; 200]);
    bench.set(NAK_POLL, 0);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 64);
    bench.start(SEND_DATA);
    bench.wait(Time::from_ms(5));
    let log = log.lock().unwrap();
    let frames: Vec<Time> =
        log.iter().filter(|(_, heard)| *heard == Heard::Frame).map(|(time, _)| *time).collect();
    assert_eq!(frames.len(), 5);
    assert!(log.len() > 60, "{}", log.len());
    for pair in frames.windows(2) {
        let off = (pair[1] - pair[0]).as_ps().abs_diff(Time::from_ms(1).as_ps());
        // Within the stuffed bits of the packet.
        assert!(off <= 2 * 83_334, "{off} ps");
    }
}

/// Section 4.1.2.9: STOP_TRANS will "Stop the current transfer".
fn stop_trans_ends_a_transfer(kind: Kind) {
    let (mut bench, log) = hosting(kind, Speed::Full, [NAK, ACK]);
    bench.set(NAK_POLL, 100 << 16);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.start(SEND_DATA);
    // In the middle of a transaction, which goes on to its end.
    bench.wait(Time::from_us(4));
    bench.set(SIE_CTRL + SET, STOP_TRANS);
    bench.wait(Time::from_us(300));
    assert_eq!(heard(&log).len(), 1);
    assert_eq!(bench.status(), NAK_REC);
    // And while it waits for a buffer.
    bench.put(EPX, 0);
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(10));
    bench.set(SIE_CTRL + SET, STOP_TRANS);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.wait(Time::from_us(300));
    assert_eq!(heard(&log).len(), 1);
}

/// The warning in section 4.1.2.9: START_TRANS "should be set separately to the
/// rest of the data in the SIE_CTRL register", after "at least two clk_usb
/// cycles", which are 41.7 ns.
fn a_start_less_than_two_cycles_after_the_rest_is_a_finding(kind: Kind) {
    // Without a wait, the two writes are one. A cycle of clk_sys is 16 ns.
    for (wait, findings) in [(0, 1), (32, 1), (48, 0)] {
        let (mut bench, _) = hosting(kind, Speed::Full, [ACK]);
        bench.chip.sim().allow(FindingKind::SetupTime);
        if wait != 0 {
            bench.set(SIE_CTRL, HOST | SEND_SETUP);
            bench.wait(Time::from_ns(wait));
        }
        bench.set(SIE_CTRL, HOST | SEND_SETUP | START_TRANS);
        assert_eq!(bench.findings(FindingKind::SetupTime), findings, "{wait} ns");
    }
}

/// Section 4.1.2.7.1: the controller may see an AVAILABLE before what is
/// written with it. In host mode it looks for one from START_TRANS on.
fn an_available_with_the_rest_is_a_finding_while_a_transfer_goes_on(kind: Kind) {
    let (mut bench, _) = hosting(kind, Speed::Full, [ACK]);
    bench.chip.sim().allow(FindingKind::SetupTime);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | AVAILABLE | 3);
    bench.put(EPX, 0);
    assert_eq!(bench.findings(FindingKind::SetupTime), 0);
    bench.start(SEND_DATA);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    assert_eq!(bench.findings(FindingKind::SetupTime), 1);
}

/// The datasheet does not say what these do, or the module lists them.
fn a_start_that_makes_no_sense_is_refused(kind: Kind) {
    let mut bench = Bench::unplugged(kind);
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN);
    bench.set(SIE_CTRL, HOST);
    let error = bench.refused(SIE_CTRL, HOST | SEND_SETUP | START_TRANS);
    assert!(error.contains("START_TRANS without a USB device"), "{error}");
    let (mut bench, _) = hosting(kind, Speed::Full, []);
    for (flags, what) in [
        (START_TRANS, "START_TRANS without anything to send or receive"),
        (START_TRANS | SEND_DATA | RECEIVE_DATA, "with both SEND_DATA and RECEIVE_DATA"),
        (START_TRANS | STOP_TRANS | SEND_DATA, "START_TRANS and STOP_TRANS at once"),
        (WAKE, "a resume of the bus (RESUME) that is not suspended"),
    ] {
        let error = bench.refused(SIE_CTRL, HOST | flags);
        assert!(error.contains(what), "{error}");
    }
    assert!(bench.refused(EP_ABORT, 1).contains("EP_ABORT in host mode"));
    bench.put(EPX_CTRL, BULK);
    bench.start(SEND_DATA);
    let error = bench.refused(SIE_CTRL, HOST | SEND_DATA | START_TRANS);
    assert!(error.contains("START_TRANS while a USB transfer goes on"), "{error}");
}

/// Table 416: bit 31 is "Endpoint Enable".
fn a_transfer_without_an_enabled_endpoint_is_not_modelled(kind: Kind) {
    let (mut bench, _) = hosting(kind, Speed::Full, []);
    bench.start(SEND_DATA);
    let error = bench.try_wait(Time::from_us(1)).unwrap_err();
    assert!(error.contains("without ENABLE"), "{error}");
}

on_both!(
    both: [
        a_setup_sends_the_first_eight_bytes_of_the_dpsram,
        a_setup_is_followed_by_an_in,
        an_out_sends_a_full_buffer,
        a_double_buffered_transfer_takes_its_buffers_in_turn,
        a_packet_without_data_ends_an_in,
        a_nak_has_the_host_try_again_after_a_while,
        a_stall_ends_a_transfer,
        a_device_that_does_not_answer_is_a_timeout,
        an_interrupt_or_isochronous_in_without_an_answer_completes_its_buffer,
        data_with_the_wrong_pid_is_a_sequence_error,
        an_in_with_a_crc_error_is_not_acknowledged,
        isochronous_transfers_have_no_handshakes,
        an_isochronous_transfer_over_the_start_of_a_frame_is_undefined,
        a_transaction_can_wait_for_a_frame_and_never_clashes_with_one,
        stop_trans_ends_a_transfer,
        a_start_less_than_two_cycles_after_the_rest_is_a_finding,
        an_available_with_the_rest_is_a_finding_while_a_transfer_goes_on,
        a_start_that_makes_no_sense_is_refused,
        a_transfer_without_an_enabled_endpoint_is_not_modelled,
    ],
    rp2040: [every_other_status_of_a_transfer_is_in_the_wrong_half],
    rp2350: [],
);
