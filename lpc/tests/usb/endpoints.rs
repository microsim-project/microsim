//! The other endpoints: sections 40.8.3 to 40.8.5.

use super::*;

/// The physical endpoints of endpoint 1.
const OUT: u32 = 2;
const IN: u32 = 3;

/// Endpoint 1 of the device, from DATA0 on.
fn pipe() -> Endpoint {
    Endpoint::new(0, 1)
}

/// Section 40.8.3: "The hardware will transmit/receive multiple packets for
/// this endpoint until the NBytes value is equal to 0. When NBytes goes to 0,
/// hardware clears the active bit and sets the corresponding endpoint interrupt
/// status bit". Table 763: "If a packet of 64 bytes is successfully received,
/// the address offset is incremented by 1."
#[test]
fn an_in_sends_the_buffer_in_packets() {
    let mut b = Usb::attached();
    let data: Vec<u8> = (0..130).collect();
    b.ram_put(BUFFER, &data);
    b.write(word_of(IN, 0), entry(ACTIVE, 130, BUFFER));
    let mut pipe = pipe();
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[..64]);
    assert_eq!((b.read(word_of(IN, 0)), b.interrupts()), (entry(ACTIVE, 66, BUFFER + 64), 0));
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[64..128]);
    assert_eq!(b.r#in(&mut pipe).unwrap(), data[128..]);
    assert_eq!((b.read(word_of(IN, 0)), b.interrupts()), (entry(0, 0, BUFFER + 128), 1 << IN));
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.assert_clean();
}

/// Table 763: "If a short packet is received on an OUT endpoint, the active bit
/// will be cleared and the NBytes value indicates the remaining buffer space
/// that is not used", and "If a packet of less than 64 bytes is received, the
/// address offset is not incremented."
#[test]
fn an_out_fills_the_buffer_until_a_short_packet() {
    let mut b = Usb::attached();
    b.ram_put(BUFFER + 71, &[9]);
    b.write(word_of(OUT, 0), entry(ACTIVE, 200, BUFFER));
    let mut pipe = pipe();
    b.out(&mut pipe, &[1; 64]).unwrap();
    assert_eq!((b.read(word_of(OUT, 0)), b.interrupts()), (entry(ACTIVE, 136, BUFFER + 64), 0));
    b.out(&mut pipe, &[2; 7]).unwrap();
    assert_eq!((b.read(word_of(OUT, 0)), b.interrupts()), (entry(0, 129, BUFFER + 64), 1 << OUT));
    assert_eq!(b.ram(BUFFER, 72), [&[1; 64][..], &[2; 7], &[9]].concat());
    assert_eq!(b.out(&mut pipe, &[3]), Err(Failure::Nak));
    // A full packet that takes the last of the space ends it too.
    b.write(word_of(OUT, 0), entry(ACTIVE, 64, BUFFER));
    b.out(&mut pipe, &[4; 64]).unwrap();
    assert_eq!((b.read(word_of(OUT, 0)), b.interrupts()), (entry(0, 0, BUFFER + 64), 1 << OUT));
    b.assert_clean();
}

/// Table 748: four endpoints of two directions besides endpoint 0. Each has its
/// words in the order of figure 148, and its bit in the registers.
#[test]
fn every_endpoint_has_its_words_and_bits() {
    let mut b = Usb::attached();
    for number in 1..5 {
        let mut pipe = Endpoint::new(0, number as u8);
        b.write(word_of(2 * number, 0), entry(ACTIVE, 64, BUFFER));
        b.out(&mut pipe, &[number as u8; 3]).unwrap();
        assert_eq!(b.interrupts(), 1 << (2 * number));
        let mut pipe = Endpoint::new(0, number as u8);
        b.write(word_of(2 * number + 1, 0), entry(ACTIVE, 3, BUFFER));
        assert_eq!(b.r#in(&mut pipe).unwrap(), [number as u8; 3]);
        assert_eq!(b.interrupts(), 2 << (2 * number));
    }
    assert_eq!(b.read(EPTOGGLE), 0x3FC);
    // There is no endpoint 5.
    assert_eq!(b.r#in(&mut Endpoint::new(0, 5)), Err(Failure::Timeout));
}

/// Table 763: "If a USB token is received for an endpoint that has the disabled
/// bit set, hardware will ignore the token and not return any data or
/// handshake."
#[test]
fn a_disabled_endpoint_does_not_respond() {
    let mut b = Usb::attached();
    assert_eq!(b.out(&mut pipe(), &[1]), Err(Failure::Timeout));
    assert_eq!(b.r#in(&mut pipe()), Err(Failure::Timeout));
    assert_eq!(b.interrupts(), 0);
}

/// Table 763: "a Stall handshake is only sent when the active bit is 0 and the
/// stall bit is 1."
#[test]
fn active_has_priority_over_stall() {
    let mut b = Usb::attached();
    b.write(word_of(IN, 0), entry(ACTIVE | STALL, 1, BUFFER));
    b.write(word_of(OUT, 0), entry(ACTIVE | STALL, 1, BUFFER));
    let mut ends = [pipe(), pipe()];
    b.r#in(&mut ends[0]).unwrap();
    b.out(&mut ends[1], &[1]).unwrap();
    assert_eq!(b.r#in(&mut ends[0]), Err(Failure::Stall));
    assert_eq!(b.out(&mut ends[1], &[1]), Err(Failure::Stall));
}

/// Section 40.8.5.3: to clear a halt, "Set toggle reset bit (TR) to 1 and set
/// toggle value bit (TV) to 0."
#[test]
fn toggle_reset_starts_an_endpoint_with_data0() {
    let mut b = Usb::attached();
    let mut end = pipe();
    b.write(word_of(IN, 0), entry(ACTIVE, 1, BUFFER));
    b.r#in(&mut end).unwrap();
    assert_eq!((end.toggle, b.read(EPTOGGLE)), (DataPid::Data1, 1 << IN));
    b.write(word_of(IN, 0), entry(ACTIVE | TR, 1, BUFFER));
    b.r#in(&mut pipe()).unwrap();
    assert_eq!((b.read(EPTOGGLE), b.read(word_of(IN, 0)) & TR), (1 << IN, 0));
    // So does a reset by the host.
    b.run(async |mut host| host.reset().await);
    assert_eq!(b.read(EPTOGGLE), 0);
}

/// USB 2.0 section 8.6.4: a device whose ACK was lost gets the packet again,
/// drops it and answers ACK. Table 752: 0xF is "Wrong data toggle".
#[test]
fn a_repeated_out_is_dropped() {
    let mut b = Usb::attached();
    b.write(word_of(OUT, 0), entry(ACTIVE, 200, BUFFER));
    b.out(&mut pipe(), &[1; 64]).unwrap();
    b.out(&mut pipe(), &[1; 64]).unwrap();
    assert_eq!(b.read(word_of(OUT, 0)), entry(ACTIVE, 136, BUFFER + 64));
    assert_eq!((b.error(), b.interrupts()), (0xF, 0));
}

/// USB 2.0 section 8.6.3: data that the host does not acknowledge goes again,
/// with the same PID. Table 752: 0x6 is "Time out", 0x3 "Packet unexpected" and
/// 0x1 "PID encoding error".
#[test]
fn an_in_without_an_ack_is_repeated() {
    let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 }.to_bytes();
    // A NAK, and an ACK with an error.
    for (reply, code) in [(None, 0x6), (Some(0x5A), 0x3), (Some(0xD3), 0x1)] {
        let mut b = Usb::attached();
        b.b.0.sim.allow(FindingKind::Protocol);
        b.ram_put(BUFFER, &[9]);
        b.write(word_of(IN, 0), entry(ACTIVE, 1, BUFFER));
        let mut steps = vec![Exchange::Send(token.clone()), Exchange::Receive];
        steps.extend(reply.map(|byte| Exchange::Send(vec![byte])));
        let data = b.run(async move |mut host| host.exchange(&steps).await);
        assert_eq!(data, [Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![9] }))]);
        b.wait(Time::from_us(10));
        assert_eq!((b.error(), b.interrupts()), (code, 0));
        assert_eq!(b.r#in(&mut pipe()), Ok(vec![9]));
    }
}

/// Table 763: in "rate feedback mode" "the data toggle is fixed to 0 for all
/// data packets".
#[test]
fn rate_feedback_mode_always_has_data0() {
    let mut b = Usb::attached();
    for _ in 0..2 {
        b.write(word_of(IN, 0), entry(ACTIVE | RF_TV, 1, BUFFER));
        assert_eq!(b.r#in(&mut pipe()), Ok(vec![0]));
        assert_eq!(b.read(EPTOGGLE), 0);
    }
}

/// Section 40.8.4: "When hardware clears the active bit of the current buffer
/// in use, it will switch the buffer in use. Software can also force hardware
/// to use a certain buffer by writing to the corresponding USB EP Buffer in use
/// bit."
#[test]
fn double_buffering_alternates_the_buffers() {
    let mut b = Usb::attached();
    b.write(EPBUFCFG, 1 << IN);
    b.ram_put(BUFFER, &[1; 64]);
    b.ram_put(BUFFER + 64, &[2]);
    b.write(word_of(IN, 0), entry(ACTIVE, 65, BUFFER));
    b.write(word_of(IN, 1), entry(ACTIVE, 1, BUFFER + 64));
    let mut end = pipe();
    assert_eq!(b.r#in(&mut end), Ok(vec![1; 64]));
    assert_eq!(b.read(EPINUSE), 0);
    assert_eq!(b.r#in(&mut end), Ok(vec![2]));
    assert_eq!(b.read(EPINUSE), 1 << IN);
    assert_eq!(b.r#in(&mut end), Ok(vec![2]));
    assert_eq!((b.read(EPINUSE), b.interrupts()), (0, 1 << IN));

    // One with a single buffer uses the one of EPINUSE.
    b.write(EPBUFCFG, 0);
    b.write(EPINUSE, 1 << IN);
    b.write(word_of(IN, 1), entry(ACTIVE, 1, BUFFER));
    assert_eq!(b.r#in(&mut end), Ok(vec![1]));
    assert_eq!(b.read(EPINUSE), 1 << IN);
}

/// Table 756: "Writing 1 to one of these bits will indicate to hardware that it
/// must deactivate the buffer assigned to this endpoint". "When hardware has
/// deactivated the endpoint, it will clear this bit, but it will not modify the
/// EPINUSE bit. An interrupt will be generated when the active bit goes from 1
/// to 0." Table 759 reads as if one always was.
#[test]
fn epskip_takes_the_buffer_back() {
    let mut b = Usb::attached();
    b.write(EPBUFCFG, 1 << IN);
    b.write(EPINUSE, 1 << IN);
    b.write(word_of(IN, 0), entry(ACTIVE, 10, BUFFER));
    b.write(word_of(IN, 1), entry(ACTIVE, 10, BUFFER));
    b.write(word_of(OUT, 0), entry(0, 10, BUFFER));
    b.write(EPSKIP, 1 << IN | 1 << OUT);
    b.wait(Time::from_us(1));
    assert_eq!((b.read(EPSKIP), b.read(EPINUSE), b.interrupts()), (0, 1 << IN, 1 << IN));
    let words = [word_of(IN, 0), word_of(IN, 1), word_of(OUT, 0)].map(|word| b.read(word));
    assert_eq!(words, [ACTIVE, 0, 0].map(|bits| entry(bits, 10, BUFFER)));
    // TinyUSB's driver sets the bits that have no endpoint too, and during a
    // reset by the host.
    b.write(word_of(10, 0), entry(ACTIVE, 10, BUFFER));
    let host = b.host.clone();
    let mut part = b.b.0.sim.component_build("the test's script", None);
    part.spawn(move |_| async move {
        let mut host = host;
        host.reset().await;
    });
    b.wait(Time::from_ms(5));
    b.write(EPSKIP, !0);
    b.wait(Time::from_us(1));
    assert_eq!((b.read(EPSKIP), b.read(word_of(10, 0))), (0, entry(ACTIVE, 10, BUFFER)));
}

/// Table 751: with INTONNAK_AO or INTONNAK_AI, NAKs of bulk and interrupt
/// endpoints interrupt.
#[test]
fn a_nak_interrupts_if_asked_to() {
    let mut b = Usb::attached();
    b.write(word_of(OUT, 0), 0);
    b.write(word_of(IN, 0), 0);
    for (intonnak, interrupts) in [(0, [0, 0]), (1 << 12, [4, 0]), (1 << 13, [0, 8])] {
        b.write(DEVCMDSTAT, ON | intonnak);
        assert_eq!(b.out(&mut pipe(), &[1]), Err(Failure::Nak));
        let out = b.interrupts();
        assert_eq!(b.r#in(&mut pipe()), Err(Failure::Nak));
        assert_eq!([out, b.interrupts()], interrupts);
    }
}

fn iso() -> Endpoint {
    Endpoint { max_packet: 1023, ..pipe() }
}

/// Table 748: isochronous packets have up to 1023 bytes. Table 763: "If an
/// isochronous packet of 200 bytes is successfully received, the address offset
/// is incremented by 3."
#[test]
fn an_isochronous_out_is_one_packet() {
    let mut b = Usb::attached();
    b.write(word_of(OUT, 0), entry(ACTIVE | ISOCHRONOUS, 1000, BUFFER));
    b.run(async |mut host| host.isochronous_out(&iso(), &[5; 200]).await).unwrap();
    b.wait(Time::from_us(10));
    assert_eq!(b.read(word_of(OUT, 0)), entry(ISOCHRONOUS, 800, BUFFER + 3 * 64));
    assert_eq!((b.interrupts(), b.read(EPTOGGLE)), (1 << OUT, 0));
    assert_eq!(b.ram(BUFFER, 201), [&[5; 200][..], &[0]].concat());
    // One that is not active takes nothing, and does not say so.
    b.run(async |mut host| host.isochronous_out(&iso(), &[6; 200]).await).unwrap();
    b.wait(Time::from_us(10));
    assert_eq!((b.interrupts(), b.ram(BUFFER, 1)), (0, vec![5]));
}

/// The same for an IN. Table 752: 0xC is "Sent empty packet".
#[test]
fn an_isochronous_in_is_one_packet_and_then_empty_ones() {
    let mut b = Usb::attached();
    b.ram_put(BUFFER, &[5; 1023]);
    b.write(word_of(IN, 0), entry(ACTIVE | ISOCHRONOUS, 1023, BUFFER));
    let mut read = || {
        let data = b.run(async |mut host| host.isochronous_in(&iso()).await).unwrap();
        b.wait(Time::from_us(10));
        (data, b.interrupts(), b.error())
    };
    let (data, interrupts, _) = read();
    assert_eq!((data, interrupts), (vec![5; 1023], 1 << IN));
    assert_eq!(read(), (vec![], 0, 0xC));
    assert_eq!(b.read(word_of(IN, 0)), entry(ISOCHRONOUS, 0, BUFFER + 15 * 64));
}

/// Table 752 has the codes of errors. A packet with one gets no answer (USB 2.0
/// section 8.4.6.3).
#[test]
fn a_packet_with_an_error_leaves_its_code() {
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 }.to_bytes();
    let data = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] }.to_bytes();
    let bad = |bytes: &[u8], at: usize| {
        let mut bytes = bytes.to_vec();
        bytes[at] ^= 0x80;
        bytes
    };
    for (packets, code) in [
        (vec![bad(&token, 0)], 0x1),
        (vec![token.clone(), token.clone()], 0x3),
        (vec![bad(&token, 2)], 0x4),
        (vec![token.clone(), bad(&data, 4)], 0x5),
        (vec![token.clone()], 0x6),
        (vec![token.clone(), data[..2].to_vec()], 0x5),
    ] {
        let mut b = Usb::attached();
        b.b.0.sim.allow(FindingKind::Protocol);
        b.write(word_of(OUT, 0), entry(ACTIVE, 64, BUFFER));
        let mut steps: Vec<_> = packets.into_iter().map(Exchange::Send).collect();
        steps.push(Exchange::Receive);
        let answer = b.run(async move |mut host| host.exchange(&steps).await);
        assert_eq!((answer, b.error()), (vec![None], code));
        assert_eq!((b.interrupts(), b.read(word_of(OUT, 0))), (0, entry(ACTIVE, 64, BUFFER)));
    }
}

/// Section 40.8.3: "Software must wait until hardware has cleared the active
/// bit to change the command/status bits". "It prevents hardware from
/// overwriting a new value".
#[test]
fn a_change_of_an_active_word_during_a_packet_is_a_finding() {
    let mut b = Usb::attached();
    b.b.0.sim.allow(FindingKind::Busy);
    b.write(word_of(IN, 0), entry(ACTIVE, 64, BUFFER));
    let host = b.host.clone();
    let mut part = b.b.0.sim.component_build("the test's script", None);
    part.spawn(move |_| async move {
        let mut host = host;
        host.r#in(&mut pipe()).await.unwrap();
    });
    // 64 bytes take 43 µs.
    b.wait(Time::from_us(25));
    b.write(word_of(IN, 0), entry(ACTIVE, 5, BUFFER));
    b.wait(Time::from_ms(1));
    assert_eq!(b.read(word_of(IN, 0)), entry(0, 0, BUFFER + 64));
    let findings = b.b.findings();
    let [(FindingKind::Busy, by)] = findings[..] else { panic!("{findings:?}") };
    assert!(by.contains("40.8.3"), "{by}");
}

/// What the manual does not say, such as where the bytes go that a packet has
/// too many.
#[test]
fn a_transfer_that_the_manual_does_not_have_is_a_fault() {
    for (word, what) in [
        (entry(ACTIVE, 3, BUFFER), "longer than NBytes"),
        (entry(ACTIVE | ISOCHRONOUS | RF_TV, 64, BUFFER), "RF bit"),
        (entry(ACTIVE | TR | RF_TV, 64, BUFFER), "both TR and RF"),
    ] {
        let mut b = Usb::attached();
        b.write(word_of(OUT, 0), word);
        let fault = b.try_out(&mut pipe(), &[1; 4]).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
    let mut b = Usb::attached();
    b.write(word_of(OUT, 0), entry(ACTIVE, 200, BUFFER));
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 };
    let data = Packet::Data { pid: DataPid::Data0, data: vec![0; 65] };
    let steps = [token, data].map(|packet| Exchange::Send(packet.to_bytes()));
    let result = b.try_run(async move |mut host| {
        host.exchange(&steps).await;
        host.exchange(&[Exchange::Receive]).await
    });
    let fault = result.unwrap_err().to_string();
    assert!(fault.contains("longer than full speed"), "{fault}");

    let mut b = Usb::attached();
    b.write(EPLISTSTART, 0x7000_0000);
    let fault = b.try_in(&mut pipe()).unwrap_err().to_string();
    assert!(fault.contains("cannot access"), "{fault}");
}
