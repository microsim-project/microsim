//! Isochronous endpoints: RM section 34.4.8, and the bits of sections 34.5.1,
//! 34.5.6 and 34.5.7.

use microsim_core::FindingKind;
use microsim_devices::usb::Exchange;
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};

use super::super::pipe::*;
use super::*;

/// Make endpoint `n` an isochronous one with packets of up to `max` bytes, IN
/// as RM table 34-1 has it, or else OUT as table 34-2, and return what the host
/// has.
fn open(bus: &mut Bus, n: u8, is_in: bool, max: usize) -> Endpoint {
    // Not the interrupt of each start of a frame.
    bus.set(reg::INTRE, 0);
    bus.set(INDEX, n);
    if is_in {
        bus.set(IN_CSR2, MODE | ISO);
        bus.set(MAX_IN, (max / 8) as u8);
    } else {
        bus.set(OUT_CSR2, ISO);
        bus.set(MAX_OUT, (max / 8) as u8);
    }
    Endpoint { max_packet: max, ..Endpoint::new(0, n) }
}

fn send(bus: &mut Bus, endpoint: Endpoint, data: &[u8]) {
    let data = data.to_vec();
    bus.run(async move |mut host| host.isochronous_out(&endpoint, &data).await).unwrap();
    bus.wait(Time::from_us(1));
}

fn take(bus: &mut Bus, endpoint: Endpoint) -> Vec<u8> {
    let data = bus.run(async move |mut host| host.isochronous_in(&endpoint).await).unwrap();
    bus.wait(Time::from_us(1));
    data
}

/// RM section 34.4.8: "no handshake protocols, i.e. no ACK packets, are sent",
/// and "only packets with a PID (packet ID) of DATA0 are transmitted". The
/// packet leaves the FIFO without an ACK, which requests the interrupt: "An
/// interrupt is generated when a packet is sent to the host".
#[test]
fn an_isochronous_in_sends_each_packet_once_as_data0() {
    let mut bus = Bus::attached();
    let endpoint = open(&mut bus, 5, true, 192);
    bus.get(INT_IN);
    for byte in [1, 2] {
        for part in [&[byte; 96], &[byte; 96]] {
            bus.load(5, part);
        }
        bus.set(IN_CSR1, IN_PKT_RDY);
        bus.get(INT_IN);
        let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 5 };
        let steps = [Exchange::Send(token.to_bytes()), Exchange::Receive];
        // A raw IN, whose PID the test sees. The receiver has room for 192.
        let responses = bus.run(async move |mut host| host.exchange(&steps).await);
        let expected = Packet::Data { pid: DataPid::Data0, data: vec![byte; 192] };
        assert_eq!(responses, [Some(Ok(expected))]);
        bus.wait(Time::from_us(1));
        assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (0, 1 << 5));
    }
    bus.load(5, &[3; 7]);
    bus.set(IN_CSR1, IN_PKT_RDY);
    assert_eq!(take(&mut bus, endpoint), [3; 7]);
}

/// RM section 34.4.8.1: "If the endpoint has no data in the FIFO when the IN
/// token is received, it will send an empty packet to the host and set the
/// UnderRun bit". Section 34.5.6 has software clear it.
#[test]
fn an_isochronous_in_without_data_sends_an_empty_packet_and_sets_under_run() {
    let mut bus = Bus::attached();
    let endpoint = open(&mut bus, 1, true, 64);
    bus.get(INT_IN);
    assert_eq!(take(&mut bus, endpoint), []);
    assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (UNDER_RUN, 0));
    bus.set(IN_CSR1, 0);
    assert_eq!(bus.get(IN_CSR1), 0);
}

/// RM section 34.5.1: with ISO Update "the USB controller needs to wait for a
/// SOF after InPktRdy is set to 1 before sending a packet; if the IN Token is
/// received before the SOF is received, the USB controller will send a zero
/// packet".
#[test]
fn iso_update_holds_a_packet_back_until_the_next_frame() {
    for (iso_update, expected) in [(0, &[7, 8][..]), (ISO_UPDATE, &[])] {
        let mut bus = Bus::attached();
        let endpoint = open(&mut bus, 1, true, 64);
        bus.set(POWER, (iso_update >> 8) as u8);
        // The packet is loaded after the start of a frame, and the token comes
        // later in the same frame.
        assert_eq!(take(&mut bus, endpoint), []);
        bus.set(IN_CSR1, 0);
        let frame = bus.get(reg::FRAME);
        bus.load(1, &[7, 8]);
        bus.set(IN_CSR1, IN_PKT_RDY);
        let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 };
        let steps = [Exchange::Send(token.to_bytes()), Exchange::Receive];
        let responses = bus.run(async move |mut host| host.exchange(&steps).await);
        assert_eq!(bus.get(reg::FRAME), frame);
        let data = expected.to_vec();
        assert_eq!(responses, [Some(Ok(Packet::Data { pid: DataPid::Data0, data }))]);
        bus.wait(Time::from_us(1));
        if iso_update != 0 {
            // InPktRdy was set, so this is no UnderRun.
            assert_eq!(bus.get(IN_CSR1), IN_PKT_RDY | FIFO_NOT_EMPTY);
            assert_eq!(take(&mut bus, endpoint), [7, 8]);
        }
        assert_eq!(bus.get(IN_CSR1), 0);
    }
}

/// RM section 34.4.8.2: "When a packet is received from the host, an interrupt
/// is generated". The host takes a handshake as a finding.
#[test]
fn an_isochronous_out_is_taken_without_a_handshake() {
    let mut bus = Bus::attached();
    let endpoint = open(&mut bus, 5, false, 192);
    for byte in [1, 2, 3] {
        bus.get(INT_OUT);
        send(&mut bus, endpoint, &[byte; 192]);
        assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (OUT_PKT_RDY, 1 << 5));
        assert_eq!(bus.b.mcu.read(USB + reg::OUTCOUNT, Size::Half).unwrap(), 192);
        assert_eq!(bus.unload(5, 192), [byte; 192]);
        bus.set(OUT_CSR1, 0);
        assert_eq!(bus.get(OUT_CSR1), 0);
    }
}

/// USB 2.0 section 8.5.5: a device takes DATA1 as it does DATA0.
#[test]
fn an_isochronous_out_of_data1_is_taken() {
    let mut bus = Bus::attached();
    open(&mut bus, 1, false, 64);
    let steps = raw_out(Packet::Data { pid: DataPid::Data1, data: vec![5, 6] }.to_bytes());
    bus.run(async move |mut host| host.exchange(&steps).await);
    bus.wait(Time::from_us(1));
    assert_eq!(bus.get(OUT_CSR1) & OUT_PKT_RDY, OUT_PKT_RDY);
    assert_eq!(bus.unload(1, 2), [5, 6]);
}

/// The steps of an OUT to endpoint 1 whose data packet has these bytes.
fn raw_out(data: Vec<u8>) -> [Exchange; 2] {
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 };
    [Exchange::Send(token.to_bytes()), Exchange::Send(data)]
}

/// RM section 34.4.8.2: "If there is no space in the FIFO to store packets
/// received from the host, the overflow bit in the USB_OUTEPxCSR register will
/// be set". Software clears it (section 34.5.7). The FIFO of endpoint 2 has
/// room for two packets of 64.
#[test]
fn an_isochronous_out_without_room_is_lost_and_sets_over_run() {
    let mut bus = Bus::attached();
    let endpoint = open(&mut bus, 2, false, 64);
    for byte in [1, 2] {
        send(&mut bus, endpoint, &[byte; 3]);
    }
    assert_eq!(bus.get(OUT_CSR1), FIFO_FULL | OUT_PKT_RDY);
    send(&mut bus, endpoint, &[3; 3]);
    assert_eq!(bus.get(OUT_CSR1), OVER_RUN | FIFO_FULL | OUT_PKT_RDY);
    assert_eq!(bus.unload(2, 3), [1; 3]);
    bus.set(OUT_CSR1, OVER_RUN);
    assert_eq!(bus.get(OUT_CSR1), OVER_RUN | OUT_PKT_RDY);
    bus.set(OUT_CSR1, OUT_PKT_RDY);
    assert_eq!(bus.get(OUT_CSR1), OUT_PKT_RDY);
    assert_eq!(bus.unload(2, 3), [2; 3]);
    bus.set(OUT_CSR1, 0);
    assert_eq!(bus.get(OUT_CSR1), 0);
}

/// RM section 34.4.8.2: "If the USB device finds a received packet with a CRC
/// error, it still stores the packet in the FIFO and sets the OutPktRdy bit and
/// the DataError bit". Section 34.5.7: "automatically cleared when OutPktRdy is
/// cleared". The error is a finding all the same.
#[test]
fn an_isochronous_packet_with_a_crc_error_is_taken_with_data_error() {
    let mut bytes = Packet::Data { pid: DataPid::Data0, data: vec![5, 6, 7] }.to_bytes();
    bytes[2] ^= 1;
    let steps = raw_out(bytes);
    let mut bus = Bus::attached();
    open(&mut bus, 1, false, 64);
    let found = {
        let steps = steps.clone();
        bus.try_run(async move |mut host| host.exchange(&steps).await).unwrap_err()
    };
    assert!(found.contains("CRC"), "{found}");
    let mut bus = Bus::attached();
    bus.b.mcu.sim.allow(FindingKind::Protocol);
    open(&mut bus, 1, false, 64);
    bus.get(INT_OUT);
    bus.run(async move |mut host| host.exchange(&steps).await);
    bus.wait(Time::from_us(1));
    let status = bus.get(OUT_CSR1);
    assert_eq!((status, bus.get(INT_OUT)), (DATA_ERROR | FIFO_FULL | OUT_PKT_RDY, 1 << 1));
    assert_eq!(bus.unload(1, 3), [5, 7, 7]);
    bus.set(OUT_CSR1, 0);
    assert_eq!(bus.get(OUT_CSR1), 0);
}

/// RM sections 34.5.6 and 34.5.7: SendStall is "not valid for ISOs".
#[test]
fn an_isochronous_endpoint_ignores_send_stall() {
    let mut bus = Bus::attached();
    let r#in = open(&mut bus, 1, true, 64);
    let out = open(&mut bus, 2, false, 64);
    bus.set(OUT_CSR1, OUT_SEND_STALL);
    send(&mut bus, out, &[4]);
    assert_eq!(bus.get(OUT_CSR1), OUT_SEND_STALL | OUT_PKT_RDY);
    bus.set(INDEX, 1);
    bus.load(1, &[9]);
    bus.set(IN_CSR1, IN_SEND_STALL | IN_PKT_RDY);
    assert_eq!(take(&mut bus, r#in), [9]);
    assert_eq!(bus.get(IN_CSR1), IN_SEND_STALL);
}

/// RM table 34-1 has FrcDataTog at 0.
#[test]
fn frc_data_tog_of_an_isochronous_endpoint_is_a_fault() {
    let mut bus = Bus::attached();
    let endpoint = open(&mut bus, 1, true, 64);
    bus.set(IN_CSR2, MODE | ISO | FRC_DATA_TOG);
    let fault = bus.try_run(async move |mut host| host.isochronous_in(&endpoint).await);
    assert!(fault.unwrap_err().contains("FrcDataTog"));
}
