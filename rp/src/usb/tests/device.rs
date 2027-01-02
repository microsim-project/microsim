//! What the device does on the bus.

#[cfg(feature = "rp2040")]
use microsim_proto::usb::transaction;

use super::*;

/// Endpoint control (table 416): enabled, with an interrupt per buffer, and a
/// buffer at 0x180.
const BULK: u32 = 1 << 31 | 1 << 29 | 2 << 26 | 0x180;
/// The same for an isochronous endpoint.
const ISOCHRONOUS: u32 = 1 << 31 | 1 << 29 | 1 << 26 | 0x180;
const DOUBLE: u32 = 1 << 30;
const PER_TWO: u32 = 1 << 28;
const ON_STALL: u32 = 1 << 17;
const ON_NAK: u32 = 1 << 16;
/// The control registers of endpoint 1 (table 415).
const EP1_IN_CTRL: u32 = 0x08;
const EP1_OUT_CTRL: u32 = 0x0C;
const EP1_IN: u32 = 0x88;
const EP1_OUT: u32 = 0x8C;
/// Endpoint 1 in BUFF_STATUS (table 427).
const EP1_IN_BIT: u32 = 1 << 2;
const EP1_OUT_BIT: u32 = 1 << 3;

const REQUEST: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 0x40, 0];

fn ack() -> Option<Packet> {
    Some(Packet::Handshake(HandshakePid::Ack))
}

fn nak() -> Option<Packet> {
    Some(Packet::Handshake(HandshakePid::Nak))
}

fn stalled() -> Option<Packet> {
    Some(Packet::Handshake(HandshakePid::Stall))
}

/// Table 425: BUS_RESET is "Device: bus reset received", and CONNECTED "Device:
/// connected". Table 439: DEV_CONN_DIS is "Set when the device connection state
/// changes" and "Cleared by writing to SIE_STATUS.CONNECTED".
fn a_reset_of_the_bus_sets_bus_reset_and_connects_the_device(kind: Kind) {
    let mut bench = Bench::ready(kind);
    bench.set(INTE, 1 << 12);
    bench.set(SIE_CTRL + SET, PULLUP_EN);
    assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | CONNECTED), 0);
    assert!(!bench.interrupted());
    let mut host = bench.host();
    let mut part = bench.chip.sim().component_build("the test's script", None);
    part.spawn(move |_| async move { host.reset().await });
    // While the bus is in reset, SE0 (USB 2.0 section 7.1.7.5).
    bench.wait(Time::from_ms(20));
    assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | CONNECTED | 0xC), BUS_RESET);
    assert!(bench.interrupted());
    bench.wait(Time::from_ms(35));
    assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | CONNECTED), BUS_RESET | CONNECTED);
    assert_eq!(bench.get(INTR) & (1 << 12 | 1 << 13), 1 << 12 | 1 << 13);
    bench.set(SIE_STATUS, BUS_RESET | CONNECTED);
    assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | CONNECTED), 0);
    assert_eq!(bench.get(INTR) & (1 << 12 | 1 << 13), 0);
}

/// Table 423: SOF_RD has the "last SOF received from the host". Table 439:
/// DEV_SOF, bit 17, is "Set every time the device receives a SOF", and "Cleared
/// by reading SOF_RD".
fn the_frame_number_follows_the_host(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.wait(Time::from_ms(1));
    assert_ne!(bench.get(INTR) & 1 << 17, 0);
    let frame = bench.get(SOF_RD);
    assert_eq!(bench.get(INTR) & 1 << 17, 0);
    bench.wait(Time::from_ms(3));
    assert_eq!(bench.get(SOF_RD), frame + 3);
}

/// Section 4.1.2.8.4: "The device goes into suspend when it does not see any
/// start of frame packets". Table 439: DEV_SUSPEND, bit 14, is "Set when the
/// device suspend state changes", and DEV_RESUME_FROM_HOST, bit 15, is "Set
/// when the device receives a resume from the host".
fn the_device_suspends_and_resumes_with_the_bus(kind: Kind) {
    let mut bench = Bench::attached(kind);
    assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | RESUME), 0);
    bench.run(async |mut host| host.suspend().await);
    bench.wait(Time::from_ms(4));
    assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | RESUME), SUSPENDED);
    assert_eq!(bench.get(INTR) & (1 << 14 | 1 << 15), 1 << 14);
    bench.set(SIE_STATUS, SUSPENDED);
    assert_eq!(bench.get(INTR) & 1 << 14, 0);
    bench.run(async |mut host| host.resume().await);
    assert_eq!(bench.get(SIE_STATUS) & RESUME, RESUME);
    assert_eq!(bench.get(INTR) & 1 << 15, 1 << 15);
    bench.set(SIE_STATUS, RESUME);
    assert_eq!(bench.get(INTR) & 1 << 15, 0);
}

/// Table 424: with RESUME the "Device can initiate its own resume after
/// suspend". USB 2.0 section 7.1.7.7: it drives K for 1 to 15 ms, after which
/// the host does. TinyUSB: the "RESUME interrupt is not triggered if we are the
/// one initiate", and frames tell it that the bus is ready
/// (`dcd_remote_wakeup`).
fn a_remote_wakeup_resumes_the_bus(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.run(async |mut host| host.suspend().await);
    bench.wait(Time::from_ms(6));
    // Firmware may have cleared it by then.
    bench.set(SIE_STATUS, SUSPENDED);
    bench.get(SOF_RD);
    let sie_ctrl = bench.get(SIE_CTRL);
    bench.set(SIE_CTRL + SET, 1 << 12);
    assert_eq!(bench.get(SIE_CTRL), sie_ctrl);
    bench.wait(Time::from_us(1));
    assert_eq!(bench.get(SIE_STATUS) & 0xC, 1 << 3);
    bench.run(async |mut host| host.resumed().await);
    bench.wait(Time::from_ms(2));
    assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | RESUME), 0);
    assert_eq!(bench.get(INTR) & (1 << 15 | 1 << 17), 1 << 17);
    assert!(bench.refused(SIE_CTRL + SET, 1 << 12).contains("not suspended"));
    // It suspends and wakes again.
    bench.run(async |mut host| host.suspend().await);
    bench.wait(Time::from_ms(6));
    assert_eq!(bench.get(SIE_STATUS) & SUSPENDED, SUSPENDED);
    bench.set(SIE_CTRL + SET, 1 << 12);
    bench.wait(Time::from_us(1));
    assert_eq!(bench.get(SIE_STATUS) & SUSPENDED, 0);
    bench.run(async |mut host| host.resumed().await);
}

/// Section 4.1.2.8.1: "the setup packet will be put into the setup packet
/// buffer at DPSRAM offset 0x0", and "SIE_STATUS.SETUP_REC is set". The
/// controller "MUST always accept a setup packet".
fn a_setup_is_put_at_the_start_of_the_dpsram(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.set(INTE, 1 << 16);
    assert!(!bench.interrupted());
    // Whatever the buffers are.
    bench.put(EP0_OUT, STALL);
    bench.setup(REQUEST);
    assert_eq!(bench.unload(0, 8), REQUEST);
    assert_eq!(bench.get(SIE_STATUS) & SETUP_REC, SETUP_REC);
    assert!(bench.interrupted());
    bench.set(SIE_STATUS + CLEAR, SETUP_REC);
    assert_eq!(bench.get(INTS), 0);
    assert_eq!(bench.get(BUFF_STATUS), 0);
}

/// Table 425: DATA_SEQ_ERROR is raised if "A SETUP packet is received followed
/// by a DATA1 packet".
fn a_setup_with_data1_is_a_sequence_error(kind: Kind) {
    let mut bench = Bench::attached(kind);
    let answer = bench.answer(vec![token(TokenPid::Setup, 0), data(DataPid::Data1, &REQUEST)]);
    assert_eq!(answer, None);
    assert_eq!(bench.get(SIE_STATUS) & (SETUP_REC | DATA_SEQ_ERROR), DATA_SEQ_ERROR);
    assert_eq!(bench.unload(0, 8), [0; 8]);
}

/// USB 2.0 section 8.4.1: a function answers only to its own address. Table
/// 419: ADDRESS is "the address that the device should respond to".
fn the_device_answers_to_its_address_alone(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.set(ADDR_ENDP, 5);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Timeout));
    assert_eq!(bench.r#in(&mut Pipe::new(5, 0)), Err(Failure::Nak));
}

/// Section 4.1.2.8.2: with AVAILABLE and FULL the data goes out, then "length,
/// pid, and last_buff are set. Everything else is written to zero." Table 425:
/// ACK_REC. Table 424: EP0_INT_1BUF sets the bit in BUFF_STATUS. Table 415:
/// endpoint 0's buffer is at 0x100.
fn an_in_sends_a_full_buffer_with_its_pid(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.set(INTE, 1 << 4);
    let mut pipe = Pipe::new(0, 0);
    bench.load(0x100, b"hello");
    bench.arm(EP0_IN, FULL | AVAILABLE | 5);
    assert_eq!(bench.r#in(&mut pipe), Ok(b"hello".to_vec()));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP0_IN), 5);
    assert_eq!(bench.get(BUFF_STATUS), 1);
    assert_eq!(bench.get(BUFF_CPU_SHOULD_HANDLE), 0);
    assert_eq!(bench.get(SIE_STATUS) & (ACK_REC | TRANS_COMPLETE), ACK_REC);
    assert!(bench.interrupted());
    bench.set(BUFF_STATUS + CLEAR, 1);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(INTS)), (0, 0));

    // The host takes DATA1 next. The last buffer of a transfer completes it.
    bench.arm(EP0_IN, FULL | LAST | DATA1 | AVAILABLE);
    assert_eq!(bench.r#in(&mut pipe), Ok(vec![]));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP0_IN), LAST | DATA1);
    assert_eq!(bench.get(SIE_STATUS) & TRANS_COMPLETE, TRANS_COMPLETE);
    assert_eq!(bench.get(INTR) & 1 << 3, 1 << 3);
}

/// Section 4.1.2.8.2: "Otherwise send NAK". Table 424: EP0_INT_NAK has it set a
/// bit in EP_STATUS_STALL_NAK, as "Interrupt on NAK" does (table 416).
fn an_in_without_a_full_and_available_buffer_gets_a_nak(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK);
    for (register, number) in [(EP0_IN, 0), (EP1_IN, 1)] {
        for control in [0, FULL | 1, AVAILABLE | 1] {
            bench.arm(register, control);
            assert_eq!(bench.r#in(&mut Pipe::new(0, number)), Err(Failure::Nak));
            assert_eq!(bench.word(register), control);
        }
    }
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 0);
    bench.set(SIE_CTRL + SET, EP0_INT_NAK);
    bench.put(EP1_IN_CTRL, BULK | ON_NAK);
    bench.r#in(&mut Pipe::new(0, 0)).unwrap_err();
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 1);
    bench.r#in(&mut Pipe::new(0, 1)).unwrap_err();
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 1 | EP1_IN_BIT);
    assert_eq!(bench.get(INTR) & 1 << 19, 1 << 19);
    bench.set(EP_STATUS_STALL_NAK + CLEAR, 1 | EP1_IN_BIT);
    assert_eq!(bench.get(INTR) & 1 << 19, 0);
}

/// Table 425: RX_TIMEOUT is raised "if an ACK is not received in the maximum
/// time". The buffer is not done then, as the host has not got it, and goes
/// again.
fn an_in_that_the_host_does_not_acknowledge_goes_again(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.load(0x100, b"again");
    bench.arm(EP0_IN, FULL | AVAILABLE | 5);
    let sent = Some(Packet::Data { pid: DataPid::Data0, data: b"again".to_vec() });
    assert_eq!(bench.answer(vec![token(TokenPid::In, 0)]), sent);
    bench.wait(Time::from_us(10));
    assert_eq!(bench.get(SIE_STATUS) & (RX_TIMEOUT | ACK_REC), RX_TIMEOUT);
    assert_eq!(bench.word(EP0_IN), FULL | AVAILABLE | 5);
    assert_eq!(bench.get(BUFF_STATUS), 0);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Ok(b"again".to_vec()));
}

/// What the host does to answer the data of an IN with `packet`.
fn in_answered(packet: Vec<u8>) -> [Exchange; 4] {
    [
        Exchange::Send(token(TokenPid::In, 0)),
        Exchange::Receive,
        Exchange::Send(packet),
        Exchange::Receive,
    ]
}

/// Erratum RP2040-E15: "The USB Device controller enters an unrecoverable
/// state" if the ACK to an IN is "corrupted and replaced by the propagated SOF
/// packet", and "must be reset". The RP2350 fixes it with SIE_RX_BITSTUFF_FIX
/// (section 12.7.2.2.4 of its datasheet).
fn a_corrupted_ack_hangs_the_controller_until_it_is_reset(kind: Kind) {
    // 0xD3 is not a PID, as its upper half is not the inverse of its lower.
    for packet in [vec![0xD3], Packet::Sof { frame: 5 }.to_bytes()] {
        let mut bench = Bench::attached(kind).unfixed();
        bench.chip.sim().allow(FindingKind::Erratum);
        bench.chip.sim().allow(FindingKind::Protocol);
        bench.arm(EP0_IN, FULL | AVAILABLE);
        let steps = in_answered(packet);
        bench.run(async move |mut host| host.exchange(&steps).await);
        assert_eq!(bench.findings(FindingKind::Erratum), 1);
        assert_eq!(bench.word(EP0_IN), FULL | AVAILABLE);
        // Neither a reset of the bus nor another attachment helps.
        for attempt in 0..2 {
            let host_setup = async |mut host: Host| {
                host.reset().await;
                host.setup(&mut Pipe::new(0, 0), REQUEST).await
            };
            assert_eq!(bench.run(host_setup), Err(Failure::Timeout), "{attempt}");
            assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | SETUP_REC), 0);
            bench.set(SIE_CTRL + CLEAR, PULLUP_EN);
            bench.wait(Time::from_us(5));
            bench.set(SIE_CTRL + SET, PULLUP_EN);
        }
        bench.chip.hold(USBCTRL);
        bench.chip.release(USBCTRL);
        bench.set_up();
        bench.set(SIE_CTRL + SET, PULLUP_EN);
        bench.run(async |mut host| host.reset().await);
        bench.wait(Time::from_ms(10));
        bench.setup(REQUEST);
        assert_eq!(bench.unload(0, 8), REQUEST);
    }
}

/// USB 2.0 section 8.4.5: a host answers the data of an IN with an ACK alone.
fn a_nak_to_the_data_of_an_in_is_undefined(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.arm(EP0_IN, FULL | AVAILABLE);
    let steps = in_answered(Packet::Handshake(HandshakePid::Nak).to_bytes());
    let error = bench.try_run(async move |mut host| host.exchange(&steps).await).unwrap_err();
    assert!(error.contains("an answer other than an ACK"), "{error}");
}

/// Section 4.1.2.8.3: with AVAILABLE set and FULL unset the data goes to the
/// buffer, and "the FULL bit is set in the buffer control register to indicate
/// that data has been received". The length is that of the data.
fn an_out_fills_an_available_buffer(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, BULK);
    bench.arm(EP1_OUT, AVAILABLE | 64);
    let mut pipe = Pipe::new(0, 1);
    assert_eq!(bench.out(&mut pipe, b"abc"), Ok(()));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP1_OUT), FULL | 3);
    assert_eq!(bench.unload(0x180, 3), b"abc");
    assert_eq!(bench.get(BUFF_STATUS), EP1_OUT_BIT);
    bench.arm(EP1_OUT, DATA1 | LAST | AVAILABLE | 64);
    assert_eq!(bench.out(&mut pipe, &[7; 64]), Ok(()));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP1_OUT), FULL | LAST | DATA1 | 64);
    assert_eq!(bench.unload(0x180, 64), [7; 64]);
    assert_eq!(bench.get(SIE_STATUS) & TRANS_COMPLETE, TRANS_COMPLETE);
}

/// Section 4.1.2.8.3 needs "the AVAILABLE bit set and the FULL bit unset".
fn an_out_without_an_empty_and_available_buffer_gets_a_nak(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, BULK | ON_NAK);
    for control in [64, FULL | AVAILABLE | 64] {
        bench.arm(EP1_OUT, control);
        assert_eq!(bench.out(&mut Pipe::new(0, 1), b"abc"), Err(Failure::Nak));
        assert_eq!(bench.word(EP1_OUT), control);
    }
    assert_eq!(bench.unload(0x180, 3), [0; 3]);
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), EP1_OUT_BIT);
}

/// Table 425: DATA_SEQ_ERROR is raised if an OUT "doesn't match the data pid in
/// the buffer control register". USB 2.0 section 8.6.3: the receiver discards
/// the data and answers ACK.
fn an_out_with_the_wrong_pid_is_a_sequence_error(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, BULK);
    bench.arm(EP1_OUT, AVAILABLE | DATA1 | 64);
    let answer = bench.answer(vec![token(TokenPid::Out, 1), data(DataPid::Data0, b"old")]);
    assert_eq!(answer, ack());
    assert_eq!(bench.get(SIE_STATUS) & DATA_SEQ_ERROR, DATA_SEQ_ERROR);
    assert_eq!(bench.word(EP1_OUT), AVAILABLE | DATA1 | 64);
    assert_eq!(bench.unload(0x180, 3), [0; 3]);
    assert_eq!(bench.get(BUFF_STATUS), 0);
}

/// Table 425: CRC_ERROR is "Raised by the Serial RX engine". USB 2.0 section
/// 8.4.6.3: data with an error gets no answer.
fn data_with_a_crc_error_gets_no_answer(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.chip.sim().allow(FindingKind::Protocol);
    bench.put(EP1_OUT_CTRL, BULK);
    bench.arm(EP1_OUT, AVAILABLE | 64);
    let mut wrong = data(DataPid::Data0, b"abc");
    wrong[1] ^= 1;
    assert_eq!(bench.answer(vec![token(TokenPid::Out, 1), wrong]), None);
    assert_eq!(bench.get(SIE_STATUS) & CRC_ERROR, CRC_ERROR);
    assert_eq!(bench.get(INTR) & 1 << 9, 1 << 9);
    assert_eq!(bench.word(EP1_OUT), AVAILABLE | 64);
}

/// Section 4.1.2.8.1: "to send a stall on EP0, you have to set both the stall
/// bit in the buffer control register, and the appropriate bit in
/// EP_STALL_ARM", and "These bits are cleared when a setup packet is received".
fn a_stall_of_endpoint_0_has_to_be_armed_and_ends_with_a_setup(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.set(SIE_CTRL + SET, EP0_INT_STALL);
    bench.put(EP0_IN, STALL);
    bench.put(EP0_OUT, STALL);
    let out = || vec![token(TokenPid::Out, 0), data(DataPid::Data1, &[])];
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
    assert_eq!(bench.answer(out()), nak());
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 0);
    bench.set(EP_STALL_ARM, 0b01);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Stall));
    assert_eq!(bench.answer(out()), nak());
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 0b01);
    bench.set(EP_STALL_ARM, 0b10);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
    assert_eq!(bench.answer(out()), stalled());
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 0b11);
    bench.setup(REQUEST);
    bench.wait(Time::from_us(5));
    assert_eq!(bench.get(EP_STALL_ARM), 0);
    assert_eq!(bench.answer(out()), nak());
}

/// Section 4.1.2.8.2: "If STALL is set in the buffer control register", the
/// device sends one. Table 416: "Interrupt on Stall", bit 17.
fn another_endpoint_stalls_by_its_buffer_control_alone(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK | ON_STALL);
    bench.arm(EP1_IN, STALL | FULL | AVAILABLE | 3);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Err(Failure::Stall));
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), EP1_IN_BIT);
    assert_eq!(bench.word(EP1_IN), STALL | FULL | AVAILABLE | 3);
}

/// Table 416: bit 31 is "Endpoint Enable". Endpoint 0 has none, as "A device
/// must support Endpoint 0" (section 4.1.2.7.3).
fn a_disabled_endpoint_does_not_answer(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK & !(1 << 31));
    bench.arm(EP1_IN, FULL | AVAILABLE | 3);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Err(Failure::Timeout));
    assert_eq!(bench.word(EP1_IN), FULL | AVAILABLE | 3);
}

/// Table 416: bit 29 enables the interrupt "for every transferred buffer".
fn an_endpoint_without_interrupts_leaves_buff_status_alone(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK & !(1 << 29));
    bench.arm(EP1_IN, FULL | AVAILABLE | 3);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Ok(vec![0; 3]));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP1_IN), 3);
    assert_eq!(bench.get(BUFF_STATUS), 0);
}

/// Section 4.1.2.7.4: "the buffer select flips between buffer 0 and 1".
/// Section 4.1.2.8.2: with both buffers done "The cleared BUFF_STATUS bit will
/// be set again, and BUFF_CPU_SHOULD_HANDLE will change". Table 416: buffer 1
/// is 64 bytes after buffer 0. Table 417: buffer 1 has the upper half.
fn a_double_buffered_in_sends_its_buffers_in_turn(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK | DOUBLE);
    let mut pipe = Pipe::new(0, 1);
    bench.load(0x180, b"one");
    bench.load(0x1C0, b"four");
    bench.arm(EP1_IN, (FULL | DATA1 | AVAILABLE | 4) << 16 | FULL | AVAILABLE | 3);
    assert_eq!(bench.r#in(&mut pipe), Ok(b"one".to_vec()));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP1_IN), (FULL | DATA1 | AVAILABLE | 4) << 16 | 3);
    assert_eq!(bench.r#in(&mut pipe), Ok(b"four".to_vec()));
    bench.wait(Time::from_us(5));
    assert_eq!(bench.word(EP1_IN), (DATA1 | 4) << 16 | 3);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (EP1_IN_BIT, 0));
    bench.set(BUFF_STATUS + CLEAR, EP1_IN_BIT);
    assert_eq!(bench.get(BUFF_STATUS), EP1_IN_BIT);
    assert_eq!(bench.get(BUFF_CPU_SHOULD_HANDLE), EP1_IN_BIT);
    bench.set(BUFF_STATUS + CLEAR, EP1_IN_BIT);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (0, 0));
    // It is buffer 0's turn.
    bench.arm(EP1_IN, FULL | AVAILABLE | 3);
    assert_eq!(bench.r#in(&mut pipe), Ok(b"one".to_vec()));
}

/// Table 416: bit 28 enables the interrupt "for every 2 transferred buffers".
fn an_interrupt_per_two_buffers_comes_with_buffer_1(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, BULK & !(1 << 29) | DOUBLE | PER_TWO);
    bench.arm(EP1_OUT, (DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | 3);
    let mut pipe = Pipe::new(0, 1);
    bench.out(&mut pipe, b"one").unwrap();
    bench.wait(Time::from_us(5));
    assert_eq!(bench.get(BUFF_STATUS), 0);
    bench.out(&mut pipe, b"four").unwrap();
    bench.wait(Time::from_us(5));
    assert_eq!(bench.get(BUFF_STATUS), EP1_OUT_BIT);
    assert_eq!(bench.unload(0x180, 3), b"one");
    assert_eq!(bench.unload(0x1C0, 4), b"four");
    assert_eq!(bench.word(EP1_OUT), (FULL | DATA1 | 4) << 16 | FULL | 3);
}

/// Table 417: bit 12 is "Reset buffer select to buffer 0 - cleared at end of
/// transfer".
fn the_buffer_select_can_be_reset(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK | DOUBLE);
    let mut pipe = Pipe::new(0, 1);
    bench.load(0x180, b"zero");
    for select in [0, SELECT_0] {
        let toggle = if pipe.toggle == DataPid::Data1 { DATA1 } else { 0 };
        bench.arm(EP1_IN, select | toggle | FULL | AVAILABLE | 4);
        assert_eq!(bench.r#in(&mut pipe), Ok(b"zero".to_vec()));
        bench.wait(Time::from_us(5));
        assert_eq!(bench.word(EP1_IN), toggle | 4);
    }
    // Without it, it would be buffer 1's turn.
    bench.arm(EP1_IN, FULL | AVAILABLE | 4);
    assert_eq!(bench.r#in(&mut pipe), Err(Failure::Nak));
}

/// Table 418: with EP_ABORT "A NAK will be sent for every access to the
/// endpoint until this bit is cleared", and EP_ABORT_DONE is "Set once an
/// endpoint is idle".
fn an_aborted_endpoint_sends_naks(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK);
    bench.arm(EP1_IN, FULL | AVAILABLE | 3);
    bench.set(EP_ABORT, EP1_IN_BIT);
    assert_eq!(bench.get(EP_ABORT_DONE), EP1_IN_BIT);
    assert_eq!(bench.get(INTR) & 1 << 18, 1 << 18);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Err(Failure::Nak));
    bench.set(EP_ABORT_DONE + CLEAR, EP1_IN_BIT);
    assert_eq!(bench.get(INTR) & 1 << 18, 0);
    bench.set(EP_ABORT, 0);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Ok(vec![0; 3]));
}

/// Erratum RP2040-E2, on a B0 and a B1: "the USB device controller will reply
/// with NAKs forever on all endpoints if a transaction is initiated for any
/// endpoint with the EP_ABORT bit set". A reset of the controller ends that.
#[cfg(feature = "rp2040")]
#[test]
fn a_token_to_an_aborted_endpoint_of_a_b0_or_b1_has_every_endpoint_send_naks() {
    for revision in ["B0", "B1"] {
        let mut bench = Bench::of_revision(revision);
        bench.chip.sim().allow(FindingKind::Erratum);
        bench.set_up();
        let mut bench = bench.attach();
        bench.put(EP1_IN_CTRL, BULK);
        bench.arm(EP1_IN, FULL | AVAILABLE | 3);
        bench.arm(EP0_IN, FULL | AVAILABLE | 3);
        // An abort alone does no harm.
        bench.set(EP_ABORT, EP1_IN_BIT);
        bench.set(EP_ABORT, 0);
        assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Ok(vec![0; 3]));
        bench.arm(EP1_IN, FULL | AVAILABLE | DATA1 | 3);
        bench.set(EP_ABORT, EP1_IN_BIT);
        assert_eq!(bench.findings(FindingKind::Erratum), 0);
        for _ in 0..2 {
            assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Err(Failure::Nak));
            bench.set(EP_ABORT, 0);
            assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
        }
        assert_eq!(bench.findings(FindingKind::Erratum), 1);
        bench.chip.hold(USBCTRL);
        bench.chip.release(USBCTRL);
        bench.set_up();
        let mut bench = bench.attach();
        assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Ok(vec![0; 3]));
    }
}

/// Erratum RP2040-E2 has NAKs "on all endpoints", and section 4.1.2.8.1 that
/// "The device controller MUST always accept a setup packet". Which it is, the
/// datasheet does not say.
#[cfg(feature = "rp2040")]
#[test]
fn a_setup_to_a_controller_that_sends_naks_has_no_model() {
    let mut bench = Bench::of_revision("B1");
    bench.chip.sim().allow(FindingKind::Erratum);
    bench.set_up();
    let mut bench = bench.attach();
    bench.arm(EP0_IN, FULL | AVAILABLE | 3);
    bench.set(EP_ABORT, 1);
    assert_eq!(bench.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
    let setup = async |mut host: Host| host.setup(&mut Pipe::new(0, 0), REQUEST).await;
    let error = bench.try_run(setup).unwrap_err();
    assert!(error.contains("RP2040-E2"), "{error}");
}

/// Have a host reset the device, and then send tokens to another one, a time
/// `apart`, until `span` has passed. Returns the bench at the end of the reset.
#[cfg(feature = "rp2040")]
fn busy(revision: &str, apart: Time, span: Time) -> Bench {
    let mut bench = Bench::of_revision(revision);
    bench.chip.sim().allow(FindingKind::Erratum);
    bench.set_up();
    let [dp, dm] = bench.pads();
    let rails = bench.chip.rails();
    let mut j2 = bench.chip.sim().component_build("J2", None).on(rails);
    let mut host = transaction::Host::new(&mut j2, Pins { dp, dm }, "a busy host");
    j2.spawn(async move |cx| {
        // The device has attached by then.
        cx.delay(Time::from_ms(1)).await;
        host.reset().await;
        let end = cx.now() + span;
        while cx.now() < end {
            cx.delay(apart).await;
            let token = Packet::Token { pid: TokenPid::Out, address: 9, endpoint: 1 };
            host.bytes_send(&token.to_bytes()).await;
        }
    });
    bench.set(SIE_CTRL + SET, PULLUP_EN);
    while bench.get(SIE_STATUS) & BUS_RESET == 0 {
        bench.wait(Time::from_us(10));
    }
    // SE0 is LINE_STATE 0.
    while bench.get(SIE_STATUS) & 0xC == 0 {
        bench.wait(Time::from_us(1));
    }
    bench
}

/// Erratum RP2040-E5, on a B0 and a B1: "The USB device controller requires 800
/// μs of idle (J-state) after a bus reset before moving to the CONNECTED
/// state."
#[cfg(feature = "rp2040")]
#[test]
fn a_b0_or_b1_connects_after_800_us_of_idle_and_a_b2_at_once() {
    for (revision, after) in [("B0", 800), ("B1", 800), ("B2", 0)] {
        let mut bench = busy(revision, Time::from_ms(5), Time::from_ms(1));
        if after > 0 {
            bench.wait(Time::from_us(after - 10));
            assert_eq!(bench.get(SIE_STATUS) & CONNECTED, 0, "{revision}");
            bench.wait(Time::from_us(20));
        }
        assert_eq!(bench.get(SIE_STATUS) & CONNECTED, CONNECTED, "{revision}");
        assert_eq!(bench.findings(FindingKind::Erratum), 0, "{revision}");
    }
}

/// Erratum RP2040-E5: on a "very active" bus the device will "never exit RESET
/// state and not connect". USB 2.0 table 7-14: a host leaves a device alone for
/// TRSTRCY, 10 ms, after a reset, so that the wait does harm after that.
#[cfg(feature = "rp2040")]
#[test]
fn a_b1_does_not_connect_while_the_bus_is_busy() {
    let mut bench = busy("B1", Time::from_us(300), Time::from_ms(20));
    bench.wait(Time::from_ms(9));
    assert_eq!(bench.findings(FindingKind::Erratum), 0);
    bench.wait(Time::from_ms(10));
    assert_eq!(bench.get(SIE_STATUS) & CONNECTED, 0);
    assert_eq!(bench.findings(FindingKind::Erratum), 1);
    bench.wait(Time::from_ms(3));
    assert_eq!(bench.get(SIE_STATUS) & CONNECTED, CONNECTED);
    assert_eq!(bench.findings(FindingKind::Erratum), 1);
    // It hears the host from then on.
    bench.run(async |mut host| host.reset().await);
    bench.wait(Time::from_ms(10));
    bench.setup(REQUEST);

    let mut bench = busy("B2", Time::from_us(300), Time::from_ms(20));
    assert_eq!(bench.get(SIE_STATUS) & CONNECTED, CONNECTED);
}

/// Another reset of the bus counts while a B1 waits for the bus to idle
/// (erratum RP2040-E5).
#[cfg(feature = "rp2040")]
#[test]
fn a_reset_while_a_b1_waits_for_idle_is_a_reset() {
    let mut bench = busy("B1", Time::from_us(300), Time::ZERO);
    bench.wait(Time::from_us(400));
    bench.set(SIE_STATUS, BUS_RESET);
    let mut host = bench.host();
    let mut part = bench.chip.sim().component_build("the test's script", None);
    part.spawn(move |_| async move { host.reset().await });
    bench.wait(Time::from_us(900));
    assert_eq!(bench.get(SIE_STATUS) & (BUS_RESET | CONNECTED), BUS_RESET);
    // The reset lasts for 50 ms.
    bench.wait(Time::from_us(49_500));
    assert_eq!(bench.get(SIE_STATUS) & (CONNECTED | 0xC), 1 << 2);
    bench.wait(Time::from_ms(1));
    assert_eq!(bench.get(SIE_STATUS) & CONNECTED, CONNECTED);
}

/// Table 418: EP_ABORT_DONE is set "when it is safe to modify the buffer
/// control register", so not before a transaction with it has ended.
fn an_abort_is_done_once_the_transaction_has_ended(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, BULK);
    bench.arm(EP1_IN, FULL | AVAILABLE | 64);
    let mut host = bench.host();
    let mut part = bench.chip.sim().component_build("the test's script", None);
    part.spawn(move |_| async move {
        host.r#in(&mut Pipe::new(0, 1)).await.unwrap();
    });
    let dp = bench.chip.pad("USB_DP");
    // The token takes 35 bit times of 83 ns, and the data 547.
    while bench.chip.nets().level(dp) == Level::High {
        bench.wait(Time::from_ns(100));
    }
    bench.wait(Time::from_us(10));
    bench.set(EP_ABORT, EP1_IN_BIT);
    assert_eq!(bench.get(EP_ABORT_DONE), 0);
    bench.wait(Time::from_us(50));
    assert_eq!(bench.get(EP_ABORT_DONE), EP1_IN_BIT);
    assert_eq!(bench.get(BUFF_STATUS), EP1_IN_BIT);
}

/// Section 4.1.2.8.2: an isochronous IN has no ACK phase. Section 4.1.2.7:
/// "For Isochronous endpoints a maximum buffer size of 1023 bytes is
/// supported".
///
/// "Send DATA. If Isochronous go to idle" would leave out the status phase,
/// without which firmware could not tell that its buffer is free. TinyUSB waits
/// for BUFF_STATUS for all types of endpoints.
fn an_isochronous_in_sends_up_to_1023_bytes_without_a_handshake(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, ISOCHRONOUS);
    let sent: Vec<u8> = (0..1023).map(|n| (n % 251) as u8).collect();
    bench.load(0x180, &sent);
    bench.arm(EP1_IN, FULL | LAST | AVAILABLE | 1023);
    assert_eq!(bench.isochronous_in(), Ok(sent));
    bench.wait(Time::from_us(50));
    assert_eq!(bench.word(EP1_IN), LAST | 1023);
    assert_eq!(bench.get(BUFF_STATUS), EP1_IN_BIT);
    let errors = ACK_REC | RX_TIMEOUT | TRANS_COMPLETE;
    assert_eq!(bench.get(SIE_STATUS) & errors, TRANS_COMPLETE);
}

/// Section 4.1.2.8.3: "Store received data in buffer. If Isochronous go to
/// STATUS phase", and "The data pid for an Isochronous endpoint is not
/// checked".
fn an_isochronous_out_is_stored_whatever_its_pid_without_a_handshake(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, ISOCHRONOUS);
    let long = vec![7; 200];
    for (pid, sent) in [(DataPid::Data0, &long), (DataPid::Data1, &b"abc".to_vec())] {
        bench.arm(EP1_OUT, AVAILABLE | 1023);
        let answer = bench.answer(vec![token(TokenPid::Out, 1), data(pid, sent)]);
        assert_eq!(answer, None);
        assert_eq!(bench.word(EP1_OUT), FULL | sent.len() as u32);
        assert_eq!(&bench.unload(0x180, sent.len() as u32), sent);
        assert_eq!(bench.get(BUFF_STATUS), EP1_OUT_BIT);
        bench.set(BUFF_STATUS, EP1_OUT_BIT);
    }
    assert_eq!(bench.get(SIE_STATUS) & DATA_SEQ_ERROR, 0);
}

/// Section 4.1.2.8.2: "Otherwise send NAK unless this is an Isochronous
/// endpoint, in which case go to idle".
fn an_isochronous_endpoint_without_a_buffer_does_not_answer(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.put(EP1_IN_CTRL, ISOCHRONOUS | ON_NAK);
    bench.put(EP1_OUT_CTRL, ISOCHRONOUS | ON_NAK);
    assert_eq!(bench.answer(vec![token(TokenPid::In, 1)]), None);
    let out = vec![token(TokenPid::Out, 1), data(DataPid::Data0, b"abc")];
    assert_eq!(bench.answer(out), None);
    assert_eq!(bench.get(EP_STATUS_STALL_NAK), 0);
    assert_eq!(bench.get(BUFF_STATUS), 0);
    assert_eq!(bench.unload(0x180, 3), [0; 3]);
}

/// Table 417: bits 28:27 are the "Double buffer offset for Isochronous mode (0
/// = 128, 1 = 256, 2 = 512, 3 = 1024)".
fn the_buffers_of_an_isochronous_endpoint_are_as_far_apart_as_it_says(kind: Kind) {
    for (offset, distance) in [(0, 128), (1, 256), (2, 512), (3, 1024)] {
        let mut bench = Bench::attached(kind);
        bench.put(EP1_IN_CTRL, ISOCHRONOUS | DOUBLE);
        bench.load(0x180, b"one");
        bench.load(0x180 + distance, b"four");
        bench.arm(EP1_IN, (FULL | AVAILABLE | 4) << 16 | offset << 27 | FULL | AVAILABLE | 3);
        assert_eq!(bench.isochronous_in(), Ok(b"one".to_vec()));
        assert_eq!(bench.isochronous_in(), Ok(b"four".to_vec()));
    }
}

/// Section 4.1.2.7.2: the space for data buffers ends at 0xFFF.
fn an_isochronous_buffer_may_end_with_the_dpsram_but_not_after_it(kind: Kind) {
    for (length, fits) in [(64, true), (65, false)] {
        let mut bench = Bench::attached(kind);
        bench.put(EP1_IN_CTRL, ISOCHRONOUS & !0xFFC0 | 0xFC0);
        bench.arm(EP1_IN, FULL | AVAILABLE | length);
        match bench.try_answer(vec![token(TokenPid::In, 1)]) {
            Ok(answer) => assert!(fits && answer.is_some(), "{length}"),
            Err(error) => assert!(!fits && error.contains("outside the DPSRAM"), "{error}"),
        }
    }
}

/// Section 4.1.2.7: "For other packet types the maximum size is 64 bytes per
/// buffer", and "addresses 0x100-0xfff (3840 bytes) can be used for data
/// buffers".
fn a_buffer_that_does_not_fit_is_undefined(kind: Kind) {
    for (control, buffer, what) in [
        (BULK, 65, "a USB buffer of more than 64 bytes"),
        (BULK & !0xFFC0 | 0xC0, 64, "a USB buffer outside the DPSRAM's space for buffers"),
        (BULK & !0xFFC0 | 0x1000, 64, "a USB buffer outside the DPSRAM's space for buffers"),
    ] {
        let mut bench = Bench::attached(kind);
        bench.put(EP1_IN_CTRL, control);
        bench.arm(EP1_IN, FULL | AVAILABLE | buffer);
        let error = bench.try_answer(vec![token(TokenPid::In, 1)]).unwrap_err();
        assert!(error.contains(what), "{error}");
    }
    let mut bench = Bench::attached(kind);
    bench.put(EP1_OUT_CTRL, BULK);
    bench.arm(EP1_OUT, AVAILABLE | 2);
    let packets = vec![token(TokenPid::Out, 1), data(DataPid::Data0, b"abc")];
    let error = bench.try_answer(packets).unwrap_err();
    assert!(error.contains("more data than its buffer's length"), "{error}");
}

/// Erratum RP2040-E16: SETUP_REC and others are not "correctly registered when
/// clk_sys is equal to or slower than clk_usb". "Signalling of quasi-static bus
/// states such as reset, suspend, and resume are not affected". The ring
/// oscillator's 6.5 MHz are too slow.
fn an_event_with_a_system_clock_too_slow_for_usb_is_a_finding(kind: Kind) {
    let mut bench = Bench::ready(kind);
    bench.chip.sim().allow(FindingKind::Erratum);
    bench.chip.write(clocks(kind).sys_ctrl, Size::Word, 0).unwrap();
    bench.set(SIE_CTRL + SET, PULLUP_EN);
    bench.run(async |mut host| host.reset().await);
    bench.wait(Time::from_ms(10));
    assert_eq!(bench.findings(FindingKind::Erratum), 0);
    bench.setup(REQUEST);
    assert_eq!(bench.findings(FindingKind::Erratum), 1);
}

/// Section 4.1.2.7.1: the AVAILABLE bit "should be set separately to the rest
/// of the data in the buffer control register, so that the rest of the data in
/// the buffer control register is accurate when the AVAILABLE bit is set", with
/// a wait so that "at least one clk_usb cycle has passed". That is 20.8 ns. The
/// datasheet's own example in section 4.1.3.2.4 writes it in one. The RP2350
/// "avoids the need" with DEV_BUFF_CONTROL_DOUBLE_READ_FIX (section 12.7.2.2.3
/// of its datasheet).
fn an_available_less_than_a_cycle_after_the_rest_is_a_finding(kind: Kind) {
    // Without a wait, the two writes are one. A cycle of clk_sys is 16 ns.
    for shift in [0, 16] {
        for (wait, findings) in [(0, 1), (16, 1), (32, 0)] {
            let mut bench = Bench::attached(kind).unfixed();
            bench.chip.sim().allow(FindingKind::SetupTime);
            if wait != 0 {
                bench.put(EP1_IN, (FULL | 3) << shift);
                bench.wait(Time::from_ns(wait));
            }
            bench.put(EP1_IN, (FULL | AVAILABLE | 3) << shift);
            assert_eq!(bench.findings(FindingKind::SetupTime), findings, "{shift}, {wait} ns");
        }
    }
}

/// The controller reads the half of the register that is the buffer's (section
/// 4.1.2.7.1). Nothing changes next to AVAILABLE in the others here.
fn an_available_is_not_early_after_a_change_elsewhere(kind: Kind) {
    let mut bench = Bench::attached(kind);
    // The length is as it was, 0.
    bench.put(EP1_OUT, AVAILABLE);
    bench.put(EP1_OUT, 0);
    bench.put(EP1_OUT, AVAILABLE);
    // The buffer 1 of the same endpoint, and another endpoint.
    bench.arm(EP1_IN, FULL | 3);
    bench.put(EP1_IN, (FULL | 3) << 16 | FULL | AVAILABLE | 3);
    bench.put(EP0_IN, FULL | 3);
    bench.wait(Time::from_ns(21));
    bench.put(EP0_OUT, 64);
    bench.put(EP0_IN, FULL | AVAILABLE | 3);
}

/// Section 4.1.2.7.4: "the available and stall bits should be set after the
/// other data in the buffer control register". TinyUSB sets STALL with the rest
/// (`_hw_endpoint_buffer_control_set_value32` in its `dcd_edpt_stall`), and
/// nothing of the rest counts with a STALL.
fn a_stall_may_come_with_the_rest(kind: Kind) {
    let mut bench = Bench::attached(kind);
    bench.arm(EP1_IN, FULL | DATA1 | 3);
    bench.put(EP1_IN, STALL);
    bench.wait(Time::from_ns(21));
    bench.put(EP1_IN, STALL | AVAILABLE);
}

/// Section 4.1.2.7.1: "If clk_sys and clk_usb are running at the same frequency
/// then it is not necessary to set the AVAILABLE bit separately". The boot ROM
/// has them so.
fn an_available_may_come_with_the_rest_if_both_clocks_are_the_same(kind: Kind) {
    let mut bench = Bench::attached(kind);
    // AUXSRC 1 is the USB PLL, and SRC 1 is AUXSRC (table 212).
    bench.chip.write(clocks(kind).sys_ctrl, Size::Word, 0).unwrap();
    bench.chip.write(clocks(kind).sys_ctrl, Size::Word, 1 << 5).unwrap();
    bench.chip.write(clocks(kind).sys_ctrl, Size::Word, 1 << 5 | 1).unwrap();
    bench.put(EP0_IN, FULL | AVAILABLE | 5);
}

/// The controller does not look for buffers while the device is not on the bus.
fn an_available_may_come_with_the_rest_before_the_device_is_attached(kind: Kind) {
    let mut bench = Bench::ready(kind);
    bench.put(EP0_IN, FULL | AVAILABLE | 5);
}

on_both!(
    both: [
        a_reset_of_the_bus_sets_bus_reset_and_connects_the_device,
        the_frame_number_follows_the_host,
        the_device_suspends_and_resumes_with_the_bus,
        a_remote_wakeup_resumes_the_bus,
        a_setup_is_put_at_the_start_of_the_dpsram,
        a_setup_with_data1_is_a_sequence_error,
        the_device_answers_to_its_address_alone,
        an_in_sends_a_full_buffer_with_its_pid,
        an_in_without_a_full_and_available_buffer_gets_a_nak,
        an_in_that_the_host_does_not_acknowledge_goes_again,
        a_corrupted_ack_hangs_the_controller_until_it_is_reset,
        a_nak_to_the_data_of_an_in_is_undefined,
        an_out_fills_an_available_buffer,
        an_out_without_an_empty_and_available_buffer_gets_a_nak,
        an_out_with_the_wrong_pid_is_a_sequence_error,
        data_with_a_crc_error_gets_no_answer,
        a_stall_of_endpoint_0_has_to_be_armed_and_ends_with_a_setup,
        another_endpoint_stalls_by_its_buffer_control_alone,
        a_disabled_endpoint_does_not_answer,
        an_endpoint_without_interrupts_leaves_buff_status_alone,
        a_double_buffered_in_sends_its_buffers_in_turn,
        an_interrupt_per_two_buffers_comes_with_buffer_1,
        the_buffer_select_can_be_reset,
        an_aborted_endpoint_sends_naks,
        an_abort_is_done_once_the_transaction_has_ended,
        an_isochronous_in_sends_up_to_1023_bytes_without_a_handshake,
        an_isochronous_out_is_stored_whatever_its_pid_without_a_handshake,
        an_isochronous_endpoint_without_a_buffer_does_not_answer,
        the_buffers_of_an_isochronous_endpoint_are_as_far_apart_as_it_says,
        an_isochronous_buffer_may_end_with_the_dpsram_but_not_after_it,
        a_buffer_that_does_not_fit_is_undefined,
        an_event_with_a_system_clock_too_slow_for_usb_is_a_finding,
        an_available_less_than_a_cycle_after_the_rest_is_a_finding,
        an_available_is_not_early_after_a_change_elsewhere,
        a_stall_may_come_with_the_rest,
        an_available_may_come_with_the_rest_if_both_clocks_are_the_same,
        an_available_may_come_with_the_rest_before_the_device_is_attached,
    ],
    rp2040: [],
    rp2350: [],
);
