//! Endpoints 1 to 5: RM sections 34.4.5, 34.4.6, 34.4.9 and 34.4.10.

use super::super::pipe::*;
use super::*;

pub(super) const MODE: u8 = super::super::pipe::MODE;

/// Make `n` an IN endpoint, or else an OUT one, with packets of up to `max`
/// bytes, and return what the host has.
fn open(bus: &mut Bus, n: u8, is_in: bool, max: u8) -> Endpoint {
    bus.set(INDEX, n);
    if is_in {
        bus.set(IN_CSR2, MODE);
        bus.set(IN_CSR1, IN_CLR_DATA_TOG);
        bus.set(MAX_IN, max / 8);
    } else {
        bus.set(OUT_CSR1, OUT_CLR_DATA_TOG);
        bus.set(MAX_OUT, max / 8);
    }
    Endpoint::new(0, n)
}

/// RM section 34.4.5, and the FIFOs of V0.7: endpoint 1 has 64 bytes, for one
/// packet of 64.
#[test]
fn a_packet_in_the_fifo_answers_an_in() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, true, 64);
    // Not that of each start of a frame.
    bus.set(reg::INTRE, 0);
    // The second goes with the other toggle.
    for data in [vec![1; 64], vec![], vec![2, 3]] {
        bus.load(1, &data);
        bus.set(IN_CSR1, IN_PKT_RDY);
        assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (IN_PKT_RDY | FIFO_NOT_EMPTY, 0));
        assert_eq!(bus.r#in(&mut endpoint), Ok(data));
        bus.wait(Time::from_us(2));
        assert!(bus.b.requests(IRQ));
        assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (0, 1 << 1));
        bus.wait(Time::from_us(1));
        assert!(!bus.b.requests(IRQ));
    }
}

/// V0.7 section 34.5.6: UnderRun is set "when the USB device replies with a NAK
/// after it received an IN token" on a bulk or interrupt endpoint, and cleared
/// by software.
#[test]
fn an_in_without_data_gets_a_nak_and_sets_under_run() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, true, 64);
    assert_eq!(bus.r#in(&mut endpoint), Err(Failure::Nak));
    assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (UNDER_RUN, 0));
    bus.set(IN_CSR1, 0);
    assert_eq!(bus.get(IN_CSR1), 0);
}

/// RM section 34.4.5.1: "When the first packet is loaded into the FIFO,
/// InPktRdy is set and then immediately cleared, generating the corresponding
/// IN endpoint interrupt. The second packet can then be loaded into the FIFO
/// and InPktRdy will be set again". Each packet that was sent requests it too:
/// "the clearing of the InPktRdy bit and the generation of the corresponding IN
/// endpoint interrupt indicates that the other packet can now be loaded".
/// Endpoint 2 has 128 bytes.
#[test]
fn an_in_endpoint_with_packets_of_half_its_fifo_holds_two() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 2, true, 64);
    for (byte, status, interrupt) in
        [(1, FIFO_NOT_EMPTY, 1 << 2), (2, FIFO_NOT_EMPTY | IN_PKT_RDY, 0)]
    {
        bus.load(2, &[byte]);
        bus.set(IN_CSR1, IN_PKT_RDY);
        assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (status, interrupt));
    }
    let fault = bus.refused(reg::FIFO + 8, 3);
    assert!(fault.contains("without room"), "{fault}");
    for (byte, status, interrupt) in [(1, FIFO_NOT_EMPTY, 1 << 2), (2, 0, 1 << 2)] {
        assert_eq!(bus.r#in(&mut endpoint), Ok(vec![byte]));
        bus.wait(Time::from_us(2));
        assert_eq!((bus.get(IN_CSR1), bus.get(INT_IN)), (status, interrupt));
    }
}

/// RM section 34.4.9.1: with AutoSet, "the InPktRdy bit will be automatically
/// set when an InMaxP byte packet is loaded into the FIFO".
#[test]
fn auto_set_sends_a_packet_of_the_maximum_size() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, true, 64);
    bus.set(IN_CSR2, MODE | AUTO_SET);
    // A word is four bytes.
    for _ in 0..15 {
        bus.b.mcu.write(USB + reg::FIFO + 4, Size::Word, 0x0403_0201).unwrap();
    }
    assert_eq!(bus.get(IN_CSR1), 0);
    bus.b.mcu.write(USB + reg::FIFO + 4, Size::Word, 0x0403_0201).unwrap();
    assert_eq!(bus.get(IN_CSR1), IN_PKT_RDY | FIFO_NOT_EMPTY);
    assert_eq!(bus.r#in(&mut endpoint), Ok([1, 2, 3, 4].repeat(16)));
}

/// RM section 34.5.6: FlushFIFO clears "only the next packet to be
/// transmitted", and with two of them "two writes are required".
#[test]
fn flush_fifo_drops_one_packet() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 2, true, 64);
    for byte in [1, 2] {
        bus.load(2, &[byte]);
        bus.set(IN_CSR1, IN_PKT_RDY);
    }
    bus.set(IN_CSR1, IN_FLUSH_FIFO);
    assert_eq!(bus.get(IN_CSR1), FIFO_NOT_EMPTY);
    assert_eq!(bus.r#in(&mut endpoint), Ok(vec![2]));
}

/// RM section 34.4.9.1: SendStall answers each IN with a STALL until it is
/// cleared. ClrDataTog then starts the toggles anew.
#[test]
fn a_halted_in_endpoint_answers_with_stalls() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, true, 64);
    bus.load(1, &[1]);
    bus.set(IN_CSR1, IN_PKT_RDY);
    assert_eq!(bus.r#in(&mut endpoint), Ok(vec![1]));
    bus.wait(Time::from_us(2));
    bus.get(INT_IN);
    bus.set(IN_CSR1, IN_SEND_STALL);
    for _ in 0..2 {
        assert_eq!(bus.r#in(&mut endpoint), Err(Failure::Stall));
        bus.wait(Time::from_us(2));
        assert_eq!(bus.get(IN_CSR1), IN_SEND_STALL | IN_SENT_STALL);
        assert_eq!(bus.get(INT_IN), 1 << 1);
    }
    bus.set(IN_CSR1, IN_CLR_DATA_TOG);
    assert_eq!(bus.get(IN_CSR1), 0);
    bus.load(1, &[2]);
    bus.set(IN_CSR1, IN_PKT_RDY);
    assert_eq!(bus.r#in(&mut Endpoint::new(0, 1)), Ok(vec![2]));
}

/// RM section 34.4.6: OutPktRdy and FIFOFull are set, and the interrupt
/// requested. The host's next packet waits until OutPktRdy is cleared.
#[test]
fn an_out_endpoint_takes_a_packet_and_refuses_the_next() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, false, 64);
    for data in [vec![5; 64], vec![6, 7, 8]] {
        assert_eq!(bus.out(&mut endpoint, &data), Ok(()));
        assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (OUT_PKT_RDY | FIFO_FULL, 1 << 1));
        let count = bus.b.mcu.read(USB + reg::OUTCOUNT, Size::Half).unwrap();
        assert_eq!(count as usize, data.len());
        assert_eq!(bus.out(&mut endpoint, &[9]), Err(Failure::Nak));
        assert_eq!(bus.unload(1, data.len()), data);
        bus.set(OUT_CSR1, 0);
        assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (0, 0));
    }
}

/// RM section 34.4.6.1: FIFOFull is "only set when the second packet is
/// received". As OutPktRdy is cleared, "FIFOFull bit will be cleared first.
/// OutPktRdy is then set again".
#[test]
fn an_out_endpoint_with_packets_of_half_its_fifo_holds_two() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 2, false, 64);
    assert_eq!(bus.out(&mut endpoint, &[1]), Ok(()));
    assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (OUT_PKT_RDY, 1 << 2));
    assert_eq!(bus.out(&mut endpoint, &[2, 2]), Ok(()));
    assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (OUT_PKT_RDY | FIFO_FULL, 0));
    assert_eq!(bus.out(&mut endpoint, &[3]), Err(Failure::Nak));
    assert_eq!(bus.unload(2, 1), [1]);
    bus.set(OUT_CSR1, 0);
    assert_eq!((bus.get(OUT_CSR1), bus.get(INT_OUT)), (OUT_PKT_RDY, 1 << 2));
    assert_eq!(bus.unload(2, 2), [2, 2]);
}

/// RM section 34.4.9.2: AutoClear clears OutPktRdy "when packets of OutMaxP
/// bytes are unloaded from the FIFO".
#[test]
fn auto_clear_frees_a_packet_of_the_maximum_size() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, false, 64);
    bus.set(OUT_CSR2, AUTO_CLEAR);
    for (length, after) in [(64, 0), (4, OUT_PKT_RDY | FIFO_FULL)] {
        assert_eq!(bus.out(&mut endpoint, &vec![1; length]), Ok(()));
        for _ in 0..length / 4 {
            let word = bus.b.mcu.read(USB + reg::FIFO + 4, Size::Word);
            assert_eq!(word, Ok(0x0101_0101));
        }
        assert_eq!(bus.get(OUT_CSR1), after, "{length}");
    }
}

/// RM section 34.4.9.2.
#[test]
fn a_halted_out_endpoint_answers_with_stalls() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 1, false, 64);
    bus.set(OUT_CSR1, OUT_SEND_STALL);
    assert_eq!(bus.out(&mut endpoint, &[1]), Err(Failure::Stall));
    assert_eq!(bus.get(OUT_CSR1), OUT_SEND_STALL | OUT_SENT_STALL);
    assert_eq!(bus.get(INT_OUT), 1 << 1);
    bus.set(OUT_CSR1, 0);
    assert_eq!(bus.out(&mut endpoint, &[1]), Ok(()));
}

/// RM section 34.5.7: FlushFIFO clears the packet, and a write of 0 to
/// OutPktRdy does too. Puya's driver does both at once.
#[test]
fn flush_fifo_drops_one_received_packet() {
    let mut bus = Bus::attached();
    let mut endpoint = open(&mut bus, 2, false, 64);
    for byte in [1, 2] {
        assert_eq!(bus.out(&mut endpoint, &[byte]), Ok(()));
    }
    bus.set(OUT_CSR1, OUT_FLUSH_FIFO);
    assert_eq!(bus.get(OUT_CSR1), OUT_PKT_RDY);
    assert_eq!(bus.unload(2, 1), [2]);
}

/// The places of the endpoints in USB_INTR, and the sizes of their FIFOs, as in
/// V0.7 of the manual, Puya's SVD and its driver. V0.2 has endpoints 1 and 5
/// the other way round.
#[test]
fn endpoint_5_has_the_long_fifo_and_the_highest_place() {
    let mut bus = Bus::attached();
    for (n, longest) in [(1, 64), (2, 128), (3, 128), (4, 128), (5, 512)] {
        bus.set(INDEX, n);
        bus.set(MAX_OUT, (longest / 8) as u8);
        if n < 5 {
            let fault = bus.refused(MAX_OUT, (longest / 8) as u8 + 1);
            assert!(fault.contains("longer than the FIFO"), "{fault}");
        }
        assert_eq!(bus.out(&mut Endpoint::new(0, n), &[n]), Ok(()));
        assert_eq!(bus.get(INT_OUT), 1 << n);
    }
}

/// RM section 34.4.10.1: with FrcDataTog the device takes a packet as sent
/// "regardless of whether an ACK is received from the host".
#[test]
fn frc_data_tog_goes_on_without_an_ack() {
    use microsim_devices::usb::Exchange;
    use microsim_proto::usb::packet::{Packet, TokenPid};
    for (settings, left) in [(MODE | FRC_DATA_TOG, 0), (MODE, IN_PKT_RDY | FIFO_NOT_EMPTY)] {
        let mut bus = Bus::attached();
        open(&mut bus, 1, true, 64);
        bus.set(IN_CSR2, settings);
        bus.load(1, &[1]);
        bus.set(IN_CSR1, IN_PKT_RDY);
        bus.run(async |mut host| {
            let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 };
            host.exchange(&[Exchange::Send(token.to_bytes()), Exchange::Receive]).await;
        });
        bus.wait(Time::from_us(5));
        assert_eq!(bus.get(IN_CSR1), left);
    }
}

#[test]
fn an_endpoint_that_is_not_set_up_is_a_fault() {
    for (is_in, why) in [(true, "against the direction"), (false, "maximum packet size at 0")] {
        let mut bus = Bus::attached();
        let fault = bus.try_run(async move |mut host| {
            let mut endpoint = Endpoint::new(0, 1);
            match is_in {
                true => host.r#in(&mut endpoint).await.map(|_| ()),
                false => host.out(&mut endpoint, &[1]).await,
            }
        });
        let fault = fault.unwrap_err();
        assert!(fault.contains(why), "{fault}");
    }
}
