//! Control, bulk and interrupt transfers: sections 71.5.2 and 71.6.7.

use microsim_core::FindingKind;
use microsim_devices::usb::Exchange;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};

use super::*;

const REQUEST: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 64, 0];

/// A device with endpoint 0 for control transfers, with its reception at
/// `status`.
fn control(status: u32) -> (Bench, Pipe) {
    let mut b = Bench::ready();
    b.describe(0, 0, 0).describe(0, 1, 0).chep_set(0, CONTROL | rx(status) | tx(NAK));
    (b, Pipe::new(0, 0))
}

/// A device whose endpoint 1, in register 2, is of `kind`.
fn pipe(value: u32) -> (Bench, Pipe) {
    let mut b = Bench::ready();
    b.describe(2, 0, 0).describe(2, 1, 0).chep_set(2, value | 1);
    (b, Pipe::new(0, 1))
}

fn token(pid: TokenPid, endpoint: u8) -> Exchange {
    Exchange::Send(Packet::Token { pid, address: 0, endpoint }.to_bytes())
}

fn data(pid: DataPid, data: &[u8]) -> Vec<u8> {
    Packet::Data { pid, data: data.to_vec() }.to_bytes()
}

fn exchange(b: &mut Bench, steps: Vec<Exchange>) -> Vec<Option<Packet>> {
    let responses = b.run(async move |mut host| host.exchange(&steps).await);
    b.pass(Time::from_us(1));
    responses.into_iter().map(|response| response.map(Result::unwrap)).collect()
}

const ACK: Option<Packet> = Some(Packet::Handshake(HandshakePid::Ack));

/// Section 71.5.2: SETUP and VTRX are set, STATRX and STATTX go to NAK, and the
/// next data each way is DATA1. The device takes a request in the status NAK,
/// VALID and STALL.
#[test]
fn a_setup_leaves_its_request_and_both_ways_at_nak() {
    for status in [VALID, NAK, STALL] {
        let (mut b, mut pipe) = control(status);
        assert_eq!(b.try_setup(&mut pipe, REQUEST), Ok(()));
        let expected = VTRX | SETUP | DTOGRX | DTOGTX | CONTROL | rx(NAK) | tx(NAK);
        assert_eq!(b.chep(0), expected, "{status}");
        assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | DIR);
        assert_eq!(b.unload(0, 1), REQUEST);
    }
}

/// Table 741: a disabled endpoint answers nothing. And by table 742 and
/// section 71.6.7 of UTYPE: only a control endpoint takes a SETUP.
#[test]
fn a_setup_to_another_endpoint_gets_no_answer() {
    let (mut b, mut pipe) = control(DISABLED);
    assert_eq!(b.try_setup(&mut pipe, REQUEST), Err(Failure::Timeout));
    b.chep_set(0, BULK | rx(VALID));
    assert_eq!(b.try_setup(&mut pipe, REQUEST), Err(Failure::Timeout));
    assert_eq!(b.chep(0), BULK | rx(VALID));
}

/// Section 71.5.2: with VTRX still set "the USB discards the SETUP transaction
/// and does not answer with any handshake packet regardless of its state".
#[test]
fn a_setup_before_the_last_is_taken_gets_no_answer() {
    let (mut b, mut pipe) = control(NAK);
    b.try_setup(&mut pipe, REQUEST).unwrap();
    assert_eq!(b.try_setup(&mut pipe, [1; 8]), Err(Failure::Timeout));
    assert_eq!(b.unload(0, 1), REQUEST);
    b.chep_set(0, CONTROL | rx(NAK) | tx(NAK));
    assert_eq!(b.try_setup(&mut pipe, [1; 8]), Ok(()));
    assert_eq!(b.unload(0, 1), [1; 8]);
}

/// USB 2.0 sections 8.5.3 and 9.3: a request is eight bytes of DATA0.
#[test]
fn a_setup_that_is_no_request_is_a_finding() {
    for (pid, bytes) in [(DataPid::Data1, &[0; 8][..]), (DataPid::Data0, &[0; 7])] {
        let (mut b, _) = control(NAK);
        b.mcu.sim.allow(FindingKind::Protocol);
        let steps =
            vec![token(TokenPid::Setup, 0), Exchange::Send(data(pid, bytes)), Exchange::Receive];
        assert_eq!(exchange(&mut b, steps), [None]);
        assert_eq!(b.chep(0), CONTROL | rx(NAK) | tx(NAK));
        assert_eq!(b.mcu.sim.findings().len(), 1);
    }
}

/// Section 71.5.2 of the reception of data: the data is in the
/// memory, COUNTn_RX has its length, and VTRX is set with STATRX at NAK.
#[test]
fn an_out_leaves_its_data_and_the_endpoint_at_nak() {
    let (mut b, mut pipe) = pipe(BULK | rx(VALID));
    for (length, toggle) in [(64, DTOGRX), (5, 0), (0, DTOGRX)] {
        let sent: Vec<u8> = (1..=length).collect();
        assert_eq!(b.out(&mut pipe, &sent), Ok(()));
        assert_eq!(b.chep(2), VTRX | BULK | toggle | rx(NAK) | 1);
        assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | DIR | 2);
        assert_eq!(b.unload(2, 1), sent);
        assert_eq!(b.out(&mut pipe, &[9]), Err(Failure::Nak));
        assert_eq!(b.unload(2, 1), sent);
        b.chep_set(2, BULK | toggle | rx(VALID) | 1);
    }
}

/// Section 71.5.2 of the transmission of data: DTOGTX is the PID, and
/// VTTX is set at the ACK, with STATTX at NAK.
#[test]
fn an_in_sends_its_data_and_leaves_the_endpoint_at_nak() {
    let (mut b, mut pipe) = pipe(BULK);
    for (length, toggle) in [(64, DTOGTX), (5, 0), (0, DTOGTX)] {
        let sent: Vec<u8> = (1..=length).collect();
        b.load(2, 0, &sent).chep_set(2, BULK | toggle ^ DTOGTX | tx(VALID) | 1);
        assert_eq!(b.r#in(&mut pipe), Ok(sent));
        assert_eq!(b.chep(2), VTTX | BULK | toggle | tx(NAK) | 1);
        assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | 2);
        assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    }
}

/// Tables 741 and 744.
#[test]
fn an_endpoint_answers_as_its_status_says() {
    for (status, failure) in
        [(DISABLED, Failure::Timeout), (STALL, Failure::Stall), (NAK, Failure::Nak)]
    {
        let (mut b, mut pipe) = pipe(BULK | rx(status) | tx(status));
        assert_eq!(b.out(&mut pipe, &[1]), Err(failure.clone()), "{status}");
        assert_eq!(b.r#in(&mut pipe), Err(failure), "{status}");
        assert_eq!(b.chep(2), BULK | rx(status) | tx(status) | 1);
    }
}

/// Section 71.6.4: EF enables the device, at the address in ADD.
#[test]
fn a_device_answers_at_its_address_alone_and_once_enabled() {
    let (mut b, _) = pipe(BULK | tx(NAK));
    for (daddr, address, failure) in [
        (EF | 5, 5, Failure::Nak),
        (EF | 5, 0, Failure::Timeout),
        (5, 5, Failure::Timeout),
        (EF, 0, Failure::Nak),
    ] {
        b.set(reg::DADDR, daddr);
        assert_eq!(b.r#in(&mut Pipe::new(address, 1)), Err(failure), "{daddr:#x} {address}");
    }
}

#[test]
fn two_endpoints_with_the_same_number_are_a_fault() {
    let (mut b, mut pipe) = pipe(BULK | tx(NAK));
    // One for the other direction is none.
    b.chep_set(3, BULK | rx(NAK) | 1);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.chep_set(3, BULK | rx(NAK) | tx(STALL) | 1);
    assert!(b.try_in(&mut pipe).unwrap_err().contains("the same EA"));
}

/// Section 71.6.7: an OUT whose toggle is not DTOGRX is one that the host sends
/// again, as it did not get the ACK. It gets another, and nothing is told.
#[test]
fn an_out_that_is_sent_again_gets_its_ack_alone() {
    let (mut b, _) = pipe(BULK | DTOGRX | rx(VALID));
    let steps = vec![
        token(TokenPid::Out, 1),
        Exchange::Send(data(DataPid::Data0, &[1])),
        Exchange::Receive,
    ];
    assert_eq!(exchange(&mut b, steps), [ACK]);
    assert_eq!(b.chep(2), BULK | DTOGRX | rx(VALID) | 1);
}

/// Section 71.5.2: an IN without its ACK sets ERR, and the next has the same
/// data and toggle.
#[test]
fn an_in_that_gets_no_ack_is_sent_again() {
    let (mut b, mut pipe) = pipe(BULK | tx(VALID));
    b.load(2, 0, &[1, 2, 3]).set(reg::ISTR, 0);
    let sent = Some(Packet::Data { pid: DataPid::Data0, data: vec![1, 2, 3] });
    let steps = vec![token(TokenPid::In, 1), Exchange::Receive];
    assert_eq!(exchange(&mut b, steps), [sent]);
    b.pass(Time::from_us(5));
    assert_eq!(b.read(reg::ISTR) & (ERR | CTR), ERR);
    assert_eq!(b.chep(2), BULK | tx(VALID) | 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1, 2, 3]));
}

/// The host may only answer data with ACK (USB 2.0 section 8.4.5).
#[test]
fn an_in_that_gets_another_answer_is_a_finding() {
    let (mut b, _) = pipe(BULK | tx(VALID));
    b.load(2, 0, &[1]).set(reg::ISTR, 0);
    b.mcu.sim.allow(FindingKind::Protocol);
    let nak = Packet::Handshake(HandshakePid::Nak).to_bytes();
    let steps = vec![token(TokenPid::In, 1), Exchange::Receive, Exchange::Send(nak)];
    exchange(&mut b, steps);
    assert_eq!(b.read(reg::ISTR) & (ERR | CTR), ERR);
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// Section 71.5.2: with a wrong CRC "data bytes are still copied in the packet
/// memory buffer, at least until the error detection point, but the ACK packet
/// is not sent and the ERR bit in USB_ISTR register is set".
#[test]
fn an_out_with_an_error_gets_no_answer_and_sets_err() {
    let mut wrong = data(DataPid::Data0, &[1, 2, 3]);
    wrong[4] ^= 1;
    let truncated = data(DataPid::Data0, &[])[..2].to_vec();
    for (bytes, is_copied) in [(wrong, true), (truncated, false)] {
        let (mut b, _) = pipe(BULK | rx(VALID));
        b.load(2, 1, &[7; 4]).set(reg::ISTR, 0).mcu.sim.allow(FindingKind::Protocol);
        let steps = vec![token(TokenPid::Out, 1), Exchange::Send(bytes), Exchange::Receive];
        assert_eq!(exchange(&mut b, steps), [None]);
        assert_eq!(b.read(reg::ISTR) & (ERR | CTR), ERR);
        assert_eq!(b.chep(2), BULK | rx(VALID) | 1);
        let expected = if is_copied { [1, 2, 3, 7] } else { [7; 4] };
        assert_eq!(b.read(reg::SRAM + buffer(2, 1)).to_le_bytes(), expected);
        assert_eq!(b.mcu.sim.findings().len(), 1);
    }
}

/// Section 71.6.2 has ERR for "One of the received CRCs, either in the token or
/// in the data, was wrong."
#[test]
fn a_token_with_an_error_sets_err() {
    let (mut b, _) = pipe(BULK | tx(NAK));
    b.set(reg::ISTR, 0).mcu.sim.allow(FindingKind::Protocol);
    let mut wrong = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 }.to_bytes();
    wrong[2] ^= 0x80;
    assert_eq!(exchange(&mut b, vec![Exchange::Send(wrong), Exchange::Receive]), [None]);
    assert_eq!(b.read(reg::ISTR) & (ERR | CTR), ERR);
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// Section 71.6.2 has ERR for "NANS: No ANSwer. The timeout for a host response
/// has expired."
#[test]
fn a_token_without_data_sets_err() {
    let (mut b, _) = pipe(BULK | rx(VALID));
    b.set(reg::ISTR, 0);
    exchange(&mut b, vec![token(TokenPid::Out, 1), Exchange::Receive]);
    assert_eq!(b.read(reg::ISTR) & (ERR | CTR), ERR);
    assert_eq!(b.chep(2), BULK | rx(VALID) | 1);
}

/// Section 71.5.2 of a buffer that is too short: the data is copied up to its
/// end, and a STALL is sent without an interrupt.
#[test]
fn an_out_that_does_not_fit_gets_a_stall() {
    let (mut b, mut pipe) = pipe(BULK | rx(VALID));
    // One block of two bytes.
    b.load(2, 1, &[7; 4]).set(reg::SRAM + 8 * 2 + 4, 1 << 26 | buffer(2, 1));
    assert_eq!(b.out(&mut pipe, &[1, 2, 3]), Err(Failure::Stall));
    assert_eq!(b.chep(2), BULK | rx(VALID) | 1);
    assert_eq!(b.read(reg::SRAM + buffer(2, 1)).to_le_bytes(), [1, 2, 7, 7]);
    assert_eq!(b.out(&mut pipe, &[1, 2]), Ok(()));
    assert_eq!(b.count(2, 1), 2);
}

/// Table 743 and section 71.6.7: STATUS_OUT has "all OUT transactions
/// containing more than zero data bytes" answered with STALL.
#[test]
fn an_endpoint_for_the_status_stage_takes_only_empty_data() {
    let (mut b, _) = control(NAK);
    b.chep_set(0, CONTROL | EPKIND | rx(VALID));
    let mut pipe = Pipe::new(0, 0);
    assert_eq!(b.out(&mut pipe, &[1]), Err(Failure::Stall));
    assert_eq!(b.chep(0), CONTROL | EPKIND | rx(VALID));
    assert_eq!(b.out(&mut pipe, &[]), Ok(()));
    assert_eq!(b.chep(0), VTRX | DTOGRX | CONTROL | EPKIND | rx(NAK));
}

/// Section 71.6.7: SETUP says whether the last completed transaction was one.
#[test]
fn the_data_of_a_control_transfer_clears_setup() {
    let (mut b, mut pipe) = control(NAK);
    b.try_setup(&mut pipe, REQUEST).unwrap();
    b.load(0, 0, &[1, 2]).chep_set(0, CONTROL | DTOGRX | DTOGTX | rx(VALID) | tx(VALID));
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1, 2]));
    assert_eq!(b.chep(0) & SETUP, SETUP);
    b.chep_set(0, CONTROL | DTOGRX | rx(VALID) | tx(NAK));
    // The status stage is DATA1 (USB 2.0 section 8.5.3).
    pipe.toggle = DataPid::Data1;
    assert_eq!(b.out(&mut pipe, &[]), Ok(()));
    assert_eq!(b.chep(0), VTRX | CONTROL | rx(NAK) | tx(NAK));
}

/// Section 71.6.2: CTR is there while an endpoint's flag is, with DIR and IDN
/// of the one with the highest priority. It is not cleared by a write.
#[test]
fn ctr_is_the_endpoints_and_the_lowest_comes_first() {
    let (mut b, mut pipe) = pipe(BULK | rx(VALID));
    b.load(3, 0, &[1]).chep_set(3, BULK | tx(VALID) | 2);
    assert_eq!(b.r#in(&mut Pipe::new(0, 2)), Ok(vec![1]));
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | 3);
    assert_eq!(b.out(&mut pipe, &[]), Ok(()));
    b.set(reg::ISTR, 0);
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | DIR | 2);
    b.chep_set(2, 1);
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | 3);
    b.chep_set(3, 2);
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), 0);
}

/// Section 71.6.1: a flag requests the interrupt while its enable is set.
#[test]
fn a_transaction_requests_the_interrupt() {
    let (mut b, mut pipe) = pipe(BULK | rx(VALID));
    assert_eq!(b.out(&mut pipe, &[]), Ok(()));
    b.pass(Time::from_us(1));
    assert!(!b.requests());
    b.set(reg::CNTR, CTR).pass(Time::from_us(1));
    assert!(b.requests());
    b.chep_set(2, 1).pass(Time::from_us(1));
    assert!(!b.requests());
}

/// ES0587 rev 6 section 2.20.1: "Software should ensure that a small delay is
/// included before accessing the SRAM contents", of 800 ns at full speed.
#[test]
fn reading_a_packet_within_800_ns_of_ctr_is_an_erratum() {
    for (ns, offset, is_early) in [
        (600, reg::SRAM + 8 * 2 + 4, true),
        (600, reg::SRAM + buffer(2, 1), true),
        (600, reg::SRAM + buffer(2, 1) + 4, false),
        (900, reg::SRAM + buffer(2, 1), false),
    ] {
        let (mut b, pipe) = pipe(BULK | rx(VALID));
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(reg::SRAM + buffer(2, 1) + 4, 0);
        let mut host = b.host.clone().unwrap();
        let mut part = b.mcu.sim.component_build("a script", None);
        let mut own = pipe;
        part.spawn(move |_| async move { host.out(&mut own, &[1, 2, 3]).await });
        while b.read(reg::ISTR) & CTR == 0 {
            b.pass(Time::from_ns(63));
        }
        b.pass(Time::from_ns(ns)).read(offset);
        assert_eq!(b.mcu.sim.findings().len(), usize::from(is_early), "{ns} {offset:#x}");
    }
}

/// Section 71.5.2: buffer descriptors and packets are in the USB SRAM, at a
/// multiple of 4 (section 71.7), and have been written there.
#[test]
fn a_descriptor_that_cannot_work_is_a_fault() {
    let at = buffer(2, 0);
    for (descriptor, why) in [
        (None, "a buffer descriptor in the USB SRAM that was never written"),
        (Some(1 << 16 | (at + 2)), "not at a multiple of 4"),
        (Some(65 << 16 | at), "more than 64 bytes"),
        (Some(1 << 16 | 0x800), "outside the USB SRAM"),
        (Some(8 << 16 | 0x7FC), "outside the USB SRAM"),
        (Some(1 << 16 | at), "never written"),
    ] {
        let mut b = Bench::ready();
        b.chep_set(2, BULK | tx(VALID) | 1);
        if let Some(descriptor) = descriptor {
            b.set(reg::SRAM + 8 * 2, descriptor);
        }
        let fault = b.try_in(&mut Pipe::new(0, 1)).unwrap_err();
        assert!(fault.contains(why), "{descriptor:x?}: {fault}");
    }
    for (descriptor, why) in
        [(at, "NUM_BLOCK and BLSIZE at 0"), (BLOCKS_64 | 0x7D0, "outside the USB SRAM")]
    {
        let mut b = Bench::ready();
        b.set(reg::SRAM + 8 * 2 + 4, descriptor).chep_set(2, BULK | rx(VALID) | 1);
        let fault = b.try_out(&mut Pipe::new(0, 1), &[1]).unwrap_err();
        assert!(fault.contains(why), "{descriptor:x}: {fault}");
    }
}

/// Table 746.
#[test]
fn a_buffers_size_is_in_blocks_of_2_or_32_bytes() {
    for (blocks, size) in [
        (1 << 26, 2),
        (2 << 26, 4),
        (31 << 26, 62),
        (1 << 31, 32),
        (1 << 31 | 1 << 26, 64),
        (1 << 31 | 30 << 26, 992),
        (1 << 31 | 31 << 26, 1023),
    ] {
        let mut memory = Memory::new();
        memory.write(0, blocks | 0x40);
        assert_eq!(memory.room(0), Ok(size), "{blocks:#x}");
    }
}

/// Section 71.4.3: USB_NOE is the output enable of the transceiver, low while
/// the device drives the bus.
#[test]
fn usb_noe_is_low_while_the_device_drives_the_bus() {
    let (mut b, pipe) = pipe(BULK | tx(NAK));
    // PC9 on AF10.
    b.modify(RCC + rcc::AHB2ENR1, 0, 1 << 2);
    b.modify(0x4202_0800 + 0x24, 0, 0xA << 4).modify(0x4202_0800, 0b01 << 18, 0);
    b.pass(Time::from_us(1));
    assert_eq!(b.level("PC9"), Level::High);
    let mut host = b.host.clone().unwrap();
    let mut part = b.mcu.sim.component_build("a script", None);
    let mut own = pipe;
    let task = part.spawn(move |_| async move { host.r#in(&mut own).await });
    let mut low = 0;
    while b.mcu.sim.result_take(&task).is_none() {
        b.pass(Time::from_ns(125));
        low += u32::from(b.level("PC9") == Level::Low);
    }
    // A handshake has 8 bits of SYNC, 8 of its PID and 3 of its end, of 83 ns.
    assert!((12..=14).contains(&low), "{low}");
    b.pass(Time::from_us(1));
    assert_eq!(b.level("PC9"), Level::High);
}

/// Endpoints of the kind for interrupts work as bulk ones do: table 742.
#[test]
fn an_interrupt_endpoint_sends_as_a_bulk_one() {
    const INTERRUPT: u32 = 0b11 << 9;
    let (mut b, mut pipe) = pipe(INTERRUPT | tx(VALID));
    b.load(2, 0, &[4, 5]);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![4, 5]));
    assert_eq!(b.chep(2), VTTX | INTERRUPT | DTOGTX | tx(NAK) | 1);
}

/// Section 71.6.1: USBRST ends a transaction, and what the host then says is of
/// no endpoint. With PDWN the USB is "disconnected from the transceivers".
#[test]
fn firmware_ends_a_transaction_by_a_reset_or_by_pdwn() {
    for reset in [USBRST, USBRST | PDWN] {
        let (mut b, pipe) = pipe(BULK | tx(VALID));
        b.load(2, 0, &[1; 64]);
        let mut host = b.host.clone().unwrap();
        let mut part = b.mcu.sim.component_build("a script", None);
        let mut own = pipe;
        part.spawn(move |_| async move { host.r#in(&mut own).await });
        let noe = b.mcu.nets().find("USB_NOE").unwrap();
        while b.mcu.nets().level(noe) == Level::High {
            b.pass(Time::from_ns(63));
        }
        // In the device's data. Without a pull-up D+ floats, which the host
        // finds.
        b.pass(Time::from_us(20)).mcu.sim.allow(FindingKind::Protocol);
        b.mcu.sim.allow(FindingKind::FloatingInput);
        assert_eq!(b.mcu.nets().level(noe), Level::Low);
        b.set(reg::CNTR, reset);
        if reset & PDWN == 0 {
            b.set(reg::CNTR, 0);
        }
        b.pass(Time::from_us(100));
        assert_eq!(b.chep(2), 0);
        assert_eq!(b.level("PA12") == Level::High, reset & PDWN == 0);
        assert_eq!(b.level("PA11"), Level::Low);
        assert_eq!(b.mcu.nets().level(noe), Level::High);
    }
}
