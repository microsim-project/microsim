//! Bulk and interrupt transfers, and the FIFOs: sections 72.11 and 72.16.5.

use microsim_devices::usb::Exchange;
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};

use super::*;

/// A device with bulk endpoint 1 both ways, and interrupt IN endpoint 2.
fn open() -> Bench {
    let mut b = Bench::ready();
    b.in_open(1, BULK).out_open(1, BULK).in_open(2, INTERRUPT);
    b
}

fn bytes(count: usize) -> Vec<u8> {
    (0..count).map(|n| n as u8).collect()
}

/// The data flow of section 72.16.5: PKTCNT goes down with each packet, the
/// last sets NAK, and the word of the end of the transfer follows, whose pop
/// sets XFRC and clears EPENA. XFRSIZ goes down as the application reads.
#[test]
fn an_out_transfer_ends_after_pktcnt_packets() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.out_start(1, 2);
    b.out(&mut pipe, &bytes(64)).unwrap();
    assert_eq!(b.read(outs(1, reg::TSIZ)), size(1, 128));
    assert_eq!(b.read(outs(1, 0)) & (EPENA | NAKSTS | ODD), EPENA | ODD);
    b.out(&mut pipe, &bytes(64)).unwrap();
    assert_eq!(b.read(outs(1, 0)) & (EPENA | NAKSTS | ODD), EPENA | NAKSTS);
    assert_eq!(b.out(&mut pipe, &[1]), Err(Failure::Nak));
    assert_eq!(b.pop(), (status(Status::Data, 1, 64), bytes(64)));
    assert_eq!(b.read(outs(1, reg::TSIZ)), size(0, 64));
    assert_eq!(b.pop(), (status(Status::Data, 1, 64) | 0b10 << 15, bytes(64)));
    assert_eq!(b.read(outs(1, reg::TSIZ)), 0);
    assert_eq!(b.read(outs(1, reg::INT)), 0x80 | NAK);
    assert_eq!(b.pop(), (status(Status::DataDone, 1, 0), vec![]));
    assert_eq!(b.read(outs(1, reg::INT)), 0x80 | NAK | XFRC);
    assert_eq!(b.read(outs(1, 0)) & EPENA, 0);
}

/// "The last OUT data packet written to the receive FIFO is a short packet".
#[test]
fn a_short_packet_ends_an_out_transfer() {
    for count in [0, 1, 63] {
        let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
        b.out_start(1, 4).out(&mut pipe, &bytes(count)).unwrap();
        assert_eq!(b.pop(), (status(Status::Data, 1, count as u32), bytes(count)));
        assert_eq!(b.pop().0, status(Status::DataDone, 1, 0));
        assert_eq!(b.read(outs(1, reg::TSIZ)), size(3, 256 - count as u32));
    }
}

/// "the core discards non-isochronous OUT data packets that the host, which
/// cannot detect the ACK, re-sends".
#[test]
fn a_packet_with_the_same_toggle_is_acknowledged_and_dropped() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.out_start(1, 2).out(&mut pipe, &[1; 64]).unwrap();
    pipe.toggle = DataPid::Data0;
    b.out(&mut pipe, &[1; 64]).unwrap();
    assert_eq!(b.read(outs(1, reg::TSIZ)), size(1, 128));
    b.pop();
    assert_eq!(b.read(reg::GRXSTSR), 0);
    // SD0PID and SD1PID set the toggle.
    b.add(outs(1, 0), SET_EVEN);
    assert_eq!(b.read(outs(1, 0)) & ODD, 0);
    b.add(outs(1, 0), SET_ODD);
    assert_eq!(b.read(outs(1, 0)) & ODD, ODD);
}

/// So it does while the endpoint has a NAK for the next packet.
#[test]
fn a_repeated_packet_is_acknowledged_during_a_nak() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.out_start(1, 1).out(&mut pipe, &[1]).unwrap();
    assert_eq!(b.read(outs(1, 0)) & NAKSTS, NAKSTS);
    pipe.toggle = DataPid::Data0;
    b.out(&mut pipe, &[1]).unwrap();
    assert_eq!(b.out(&mut pipe, &[2]), Err(Failure::Nak));
}

/// Each word that is read of a packet makes room for the next one.
#[test]
fn reading_a_packet_makes_room_word_by_word() {
    for (words, expected) in [(7, Err(Failure::Nak)), (8, Ok(()))] {
        let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
        b.set(reg::GRXFSIZ, 28 + 8).out_start(1, 4).out(&mut pipe, &[0; 64]).unwrap();
        assert_eq!(b.read(reg::GRXSTSP) & 0x1F_FFFF, status(Status::Data, 1, 64));
        for _ in 0..words {
            b.read(reg::FIFO);
        }
        assert_eq!(b.out(&mut pipe, &[0; 64]), expected, "{words}");
    }
}

/// "If there is no space in the receive FIFO, [...] OUT tokens receive a NAK
/// handshake reply." 10 words are for SETUP packets alone, and one is for the
/// end of the transfer.
#[test]
fn an_out_without_space_gets_a_nak() {
    for (words, packets) in [(27, 0), (28, 1), (44, 1), (45, 2)] {
        let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
        b.set(reg::GRXFSIZ, words).out_start(1, 4);
        for _ in 0..packets {
            b.out(&mut pipe, &[0; 64]).unwrap();
        }
        assert_eq!(b.out(&mut pipe, &[0; 64]), Err(Failure::Nak), "{words}");
        assert_eq!(b.read(outs(1, reg::TSIZ)), size(4 - packets, 256));
        // There is space for a SETUP all the same.
        b.setup(&mut Pipe::new(0, 0), [0; 8]).unwrap();
    }
}

/// A transfer with more data than XFRSIZ has no place to go.
#[test]
fn more_data_than_xfrsiz_is_a_fault() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.set(outs(1, reg::TSIZ), size(2, 64)).add(outs(1, 0), EPENA | CNAK);
    b.out(&mut pipe, &[0; 64]).unwrap();
    let fault = b.try_out(&mut pipe, &[0; 1]).unwrap_err();
    assert!(fault.contains("than its XFRSIZ"), "{fault}");
}

/// Section 72.15.50 of BERR: "when babble is received for the endpoint", which
/// section 72.16.4 describes as more data than the maximum packet size.
#[test]
fn a_packet_longer_than_mpsiz_sets_berr() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.mcu.sim.allow(FindingKind::Protocol);
    b.set(outs(1, 0), BULK | SET_EVEN | USBAEP | 8).out_start(1, 2);
    assert_eq!(b.out(&mut pipe, &[0; 9]), Err(Failure::Timeout));
    assert_eq!(b.read(outs(1, reg::INT)) & BERR, BERR);
    assert_eq!(b.mcu.sim.findings().len(), 1);
    b.out(&mut pipe, &[0; 8]).unwrap();
}

/// Data with an error of its CRC gets no answer, and leaves nothing.
#[test]
fn an_out_with_an_error_is_dropped() {
    let mut b = open();
    b.mcu.sim.allow(FindingKind::Protocol);
    b.out_start(1, 2);
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 };
    let mut data = Packet::Data { pid: DataPid::Data0, data: vec![1, 2, 3] }.to_bytes();
    *data.last_mut().unwrap() ^= 1;
    let steps = [Exchange::Send(token.to_bytes()), Exchange::Send(data), Exchange::Receive];
    assert_eq!(b.run(async move |mut host| host.exchange(&steps).await), [None]);
    assert_eq!((b.read(reg::GRXSTSR), b.read(outs(1, reg::TSIZ))), (0, size(2, 128)));
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// "Every time a packet is written into the transmit FIFO by the application,
/// the transfer size for that endpoint is decremented by the packet size", and
/// PKTCNT with each ACK. Both at 0 set XFRC and clear EPENA.
#[test]
fn an_in_transfer_ends_when_all_has_got_to_the_host() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    let data = bytes(70);
    b.set(ins(1, reg::TSIZ), size(2, 70)).add(ins(1, 0), EPENA | CNAK);
    b.push(1, &data[..60]);
    assert_eq!((b.read(ins(1, reg::TSIZ)), b.read(ins(1, reg::DTXFSTS))), (size(2, 70), 49));
    b.push(1, &data[60..64]);
    assert_eq!((b.read(ins(1, reg::TSIZ)), b.read(ins(1, reg::DTXFSTS))), (size(2, 6), 48));
    assert_eq!(b.r#in(&mut pipe), Ok(data[..64].to_vec()));
    assert_eq!((b.read(ins(1, reg::TSIZ)), b.read(ins(1, reg::DTXFSTS))), (size(1, 6), 64));
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, 0);
    // The second packet is not there yet.
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    assert_eq!(b.read(ins(1, reg::INT)) & (ITTXFE | NAK), ITTXFE | NAK);
    b.push(1, &data[64..]);
    assert_eq!(b.r#in(&mut pipe), Ok(data[64..].to_vec()));
    assert_eq!((b.read(ins(1, reg::TSIZ)), b.read(ins(1, 0)) & (EPENA | ODD)), (0, 0));
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
    assert!(b.refused(2 * reg::FIFO, 0).contains("without EPENA"));
}

/// Without the host's ACK the packet goes again, and TOC says so.
#[test]
fn a_packet_without_an_ack_goes_again() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.in_start(1, &[1, 2, 3]);
    let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 };
    let steps = [Exchange::Send(token.to_bytes()), Exchange::Receive];
    let expected = Packet::Data { pid: DataPid::Data0, data: vec![1, 2, 3] };
    let received = b.run(async move |mut host| host.exchange(&steps).await);
    assert_eq!(received, [Some(Ok(expected.clone()))]);
    b.pass(Time::from_us(20));
    assert_eq!(b.read(ins(1, reg::INT)) & (TOC | XFRC), TOC);
    assert_eq!(b.read(ins(1, reg::TSIZ)), size(1, 0));
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1, 2, 3]));
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
    // Another handshake is not one.
    b.in_start(1, &[4]);
    b.mcu.sim.allow(FindingKind::Protocol);
    let nak = Packet::Handshake(HandshakePid::Nak).to_bytes();
    let steps = [Exchange::Send(token.to_bytes()), Exchange::Receive, Exchange::Send(nak)];
    b.run(async move |mut host| host.exchange(&steps).await);
    b.pass(Time::from_us(20));
    assert_eq!(b.read(ins(1, reg::TSIZ)), size(1, 0));
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// Section 72.15.44: STALL answers every token, and for other endpoints than 0
/// the application clears it. It "takes priority" over a NAK.
#[test]
fn a_stall_lasts_until_it_is_cleared() {
    let mut b = open();
    b.add(ins(1, 0), STALL | SNAK).add(outs(1, 0), STALL | SNAK);
    for _ in 0..2 {
        assert_eq!(b.r#in(&mut Pipe::new(0, 1)), Err(Failure::Stall));
        assert_eq!(b.out(&mut Pipe::new(0, 1), &[1]), Err(Failure::Stall));
    }
    for offset in [ins(1, 0), outs(1, 0)] {
        let value = b.read(offset) & !STALL;
        b.set(offset, value);
    }
    assert_eq!(b.r#in(&mut Pipe::new(0, 1)), Err(Failure::Nak));
    assert_eq!(b.out(&mut Pipe::new(0, 1), &[1]), Err(Failure::Nak));
}

/// SNAK stops the data, and sets INEPNE, which CNAK clears (section 72.16.5).
#[test]
fn snak_answers_an_in_with_a_nak() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.in_start(1, &[1]).add(ins(1, 0), SNAK);
    assert_eq!(b.read(ins(1, reg::INT)) & INEPNE, INEPNE);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    // "provided that the endpoint NAK bit is not set"
    assert_eq!(b.read(ins(1, reg::INT)) & (ITTXFE | NAK), NAK);
    b.add(ins(1, 0), CNAK);
    assert_eq!(b.read(ins(1, reg::INT)) & INEPNE, 0);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1]));
}

/// The sequence of section 72.16.5, with a flush of what was left.
#[test]
fn epdis_ends_an_in_transfer() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.in_start(1, &bytes(100)).add(ins(1, 0), SNAK).add(ins(1, 0), SNAK | EPDIS);
    assert_eq!(b.read(ins(1, 0)) & (EPENA | EPDIS), 0);
    assert_eq!(b.read(ins(1, reg::INT)) & (EPDISD | XFRC), EPDISD);
    b.set(ins(1, reg::TSIZ), size(1, 1));
    assert!(b.refused(ins(1, 0), BULK | 1 << 22 | USBAEP | 64 | EPENA).contains("a flush"));
    b.set(reg::GRSTCTL, 1 << 6 | TXFFLSH).pass(Time::from_us(1));
    assert_eq!(b.read(ins(1, reg::DTXFSTS)), 64);
    b.in_start(1, &[7]);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![7]));
    let control = b.read(ins(1, 0));
    assert!(b.refused(ins(1, 0), control | EPDIS).contains("not enabled"));
}

/// EPDIS during a transaction waits for its end.
#[test]
fn epdis_waits_for_a_transaction() {
    let mut b = open();
    b.noe_select().in_start(1, &bytes(64));
    let host = b.host.clone();
    let mut part = b.mcu.sim.component_build("a script", None);
    let task = part.spawn(async move |_| {
        let mut host = host;
        host.r#in(&mut Pipe::new(0, 1)).await
    });
    // A packet of 64 bytes takes 45 µs, and the host starts within 20 ms.
    for _ in 0..10_000 {
        b.pass(Time::from_us(2));
        if b.mcu.nets().level(b.mcu.pad("PC9").unwrap()) == Level::Low {
            break;
        }
    }
    b.add(ins(1, 0), SNAK | EPDIS);
    assert_eq!(b.read(ins(1, 0)) & (EPENA | EPDIS), EPENA | EPDIS);
    assert!(b.refused(reg::GRSTCTL, 1 << 6 | TXFFLSH).contains("sending from"));
    b.pass(Time::from_us(100));
    assert_eq!(b.mcu.sim.result_take(&task), Some(Ok(bytes(64))));
    assert_eq!(b.read(ins(1, 0)) & (EPENA | EPDIS), 0);
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
}

impl Bench {
    /// Have OTG_FS_NOE on PC9.
    fn noe_select(&mut self) -> &mut Bench {
        self.modify(RCC + rcc::AHB2ENR1, 0, 1 << 2).modify(GPIOA + 0x824, 0xF << 4, 10 << 4);
        self.modify(GPIOA + 0x800, 0b11 << 18, 0b10 << 18).pass(Time::from_us(1))
    }
}

/// Section 72.16.5: the global OUT NAK writes its pattern to the receive FIFO,
/// whose pop sets GONAKEFF. CGONAK clears both. SETUP packets still pass.
#[test]
fn the_global_out_nak_takes_effect_when_its_word_is_read() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.out_start(1, 2).set(reg::DCTL, SGONAK).set(reg::DCTL, SGONAK);
    assert_eq!(b.read(reg::DCTL), GONSTS);
    assert_eq!(b.out(&mut pipe, &[1]), Err(Failure::Nak));
    b.setup(&mut Pipe::new(0, 0), [0; 8]).unwrap();
    assert_eq!(b.read(reg::GINTSTS) & GONAKEFF, 0);
    assert_eq!(b.pop(), (status(Status::GlobalNak, 0, 0), vec![]));
    assert_eq!(b.read(reg::GINTSTS) & GONAKEFF, GONAKEFF);
    b.add(outs(1, 0), SNAK | EPDIS);
    assert_eq!(b.read(outs(1, 0)) & EPENA, 0);
    assert_eq!(b.read(outs(1, reg::INT)) & EPDISD, EPDISD);
    b.set(reg::DCTL, CGONAK);
    assert_eq!((b.read(reg::DCTL), b.read(reg::GINTSTS) & GONAKEFF), (0, 0));
    b.out_start(1, 1).out(&mut pipe, &[1]).unwrap();
    // "The application cannot disable control OUT endpoint 0."
    b.out_start(0, 1).add(outs(0, 0), EPDIS);
    assert_eq!(b.read(outs(0, 0)) & EPENA, EPENA);
}

/// Section 72.15.5: TXFFLSH and RXFFLSH flush the FIFOs of one way, and TXFNUM
/// selects the FIFO to transmit.
#[test]
fn a_flush_leaves_the_other_fifos() {
    for (bits, left) in [
        (RXFFLSH, [true, true, false]),
        (1 << 6 | TXFFLSH, [false, true, true]),
        (2 << 6 | TXFFLSH, [true, false, true]),
        (0x10 << 6 | TXFFLSH, [false, false, true]),
    ] {
        let mut b = open();
        b.in_start(1, &bytes(64)).in_start(2, &bytes(64)).out_start(1, 1);
        b.out(&mut Pipe::new(0, 1), &[1]).unwrap();
        b.set(reg::GRSTCTL, bits).pass(Time::from_us(5));
        let fifos = [1, 2].map(|n| b.read(ins(n, reg::DTXFSTS)) == 64 - 16);
        assert_eq!([fifos[0], fifos[1], b.read(reg::GRXSTSR) != 0], left, "{bits:#x}");
    }
}

/// Each bit of OTG_DCTL that sets or clears a global NAK leaves the other one.
#[test]
fn the_global_naks_are_independent() {
    let mut b = open();
    b.set(reg::DCTL, SGONAK).set(reg::DCTL, SGINAK).pop();
    assert_eq!(b.read(reg::DCTL), GONSTS | GINSTS);
    b.set(reg::DCTL, CGINAK);
    assert_eq!(b.read(reg::DCTL), GONSTS);
    b.set(reg::DCTL, SGINAK).set(reg::DCTL, CGONAK);
    assert_eq!(b.read(reg::DCTL), GINSTS);
}

/// Section 72.15.34: SGINAK has "a NAK handshake on all [...] IN endpoints".
#[test]
fn the_global_in_nak_is_over_all_in_endpoints() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.in_start(1, &[1]).set(reg::DCTL, SGINAK);
    assert_eq!((b.read(reg::DCTL), b.read(reg::GINTSTS) & GINAKEFF), (GINSTS, GINAKEFF));
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.set(reg::DCTL, CGINAK);
    assert_eq!((b.read(reg::DCTL), b.read(reg::GINTSTS) & GINAKEFF), (0, 0));
    assert_eq!(b.r#in(&mut pipe), Ok(vec![1]));
}

/// Section 72.15.3 of TXFELVL: 0 for a FIFO half empty, and 1 for one
/// completely empty. OTG_DIEPEMPMSK masks TXFE, a level.
#[test]
fn txfe_says_that_the_fifo_has_room() {
    let mut b = open();
    b.set(reg::DIEPEMPMSK, 1 << 1).set(reg::DAINTMSK, 1 << 1);
    assert_eq!(b.read(reg::DAINT), 1 << 1);
    assert_eq!(b.read(reg::GINTSTS) & IEPINT, IEPINT);
    b.in_start(1, &bytes(128));
    assert_eq!(b.read(ins(1, reg::INT)) & TXFE, TXFE);
    b.set(reg::GAHBCFG, TXFELVL);
    assert_eq!(b.read(ins(1, reg::INT)) & TXFE, 0);
    b.set(reg::GAHBCFG, 0).set(ins(2, reg::TSIZ), size(3, 132)).add(ins(2, 0), EPENA);
    b.push(2, &bytes(64)).push(2, &bytes(64)).push(2, &bytes(4));
    assert_eq!((b.read(ins(2, reg::INT)) & TXFE, b.read(reg::DAINT)), (0, 1 << 1));
    b.set(reg::DIEPEMPMSK, 0);
    assert_eq!(b.read(reg::DAINT), 0);
}

/// What a case does to the bench.
type Change = fn(&mut Bench);

/// Section 72.15.35 and 72.16.5: the steps that are out of order.
#[test]
fn a_wrong_use_of_the_registers_is_a_fault() {
    let control = BULK | 1 << 22 | USBAEP | 64;
    let enable = EPENA | CNAK;
    let cases: [(Change, u32, u32, &str); 20] = [
        (|_| (), 2 * reg::FIFO, 0, "without EPENA"),
        (|_| (), 7 * reg::FIFO, 0, "without EPENA"),
        (|b| _ = b.in_start(1, &[1]), 2 * reg::FIFO, 0, "than its XFRSIZ"),
        (|b| _ = b.in_start(1, &[1]), ins(1, reg::TSIZ), 0, "transfer size"),
        (|b| _ = b.out_start(1, 1), outs(1, reg::TSIZ), 0, "transfer size"),
        (|_| (), ins(1, 0), control | enable | SNAK, "set and cleared at once"),
        (|_| (), outs(1, 0), SET_ODD | SET_EVEN, "set and cleared at once"),
        (|_| (), ins(1, 0), control | SET_ODD, "SODDFRM"),
        (|_| (), outs(1, 0), BULK | USBAEP | 64 | enable, "a PKTCNT of 0"),
        (|_| (), ins(1, 0), control | enable, "does not fit XFRSIZ"),
        (
            |b| _ = b.set(ins(1, reg::TSIZ), size(2, 64)),
            ins(1, 0),
            control | enable,
            "does not fit",
        ),
        (|_| (), ins(1, 0), control & !USBAEP | enable, "without USBAEP or MPSIZ"),
        (|_| (), ins(1, 0), control & !MPSIZ | enable, "without USBAEP or MPSIZ"),
        (|_| (), ins(1, 0), control & !EPTYP | enable, "a control endpoint"),
        (|_| (), ins(1, 0), (control ^ 0b11 << 22) | enable, "the same TXFNUM"),
        (|_| (), ins(1, 0), control | 7 << 22 | enable, "beyond its six FIFOs"),
        (|b| _ = b.in_start(1, &[1]), reg::DIEPTXF1, 0, "with data in it"),
        (|b| _ = b.set(reg::DCTL, SGONAK), reg::GRXFSIZ, 64, "with packets in"),
        (|_| (), reg::PCGCCTL, STPPCLK, "on a bus in use"),
        (|_| (), reg::DCTL, RWUSIG, "not suspended"),
    ];
    for (prepare, offset, value, why) in cases {
        let mut b = open();
        prepare(&mut b);
        let refused = b.refused(offset, value);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
}

/// Section 72.11: the FIFOs are in a RAM of 320 words, and each has 16 of them
/// at least.
#[test]
fn a_fifo_that_does_not_fit_is_a_fault() {
    for (offset, value, why) in [
        (reg::GRXFSIZ, 15, "OTG_GRXFSIZ below 16"),
        (reg::GRXFSIZ, 321, "OTG_GRXFSIZ below 16"),
        (reg::GRXFSIZ, 193, "overlaps another"),
        (reg::DIEPTXF1, 15 << 16 | 200, "fewer than 16 words"),
        (reg::DIEPTXF1, 64 << 16 | 257, "beyond its RAM"),
        (reg::DIEPTXF1, 64 << 16 | 191, "overlaps another"),
        (reg::DIEPTXF1, 65 << 16 | 192, "overlaps another"),
    ] {
        let mut b = open();
        b.set(offset, value).set(ins(1, reg::TSIZ), size(1, 1));
        let control = b.read(ins(1, 0));
        let refused = b.refused(ins(1, 0), control | EPENA);
        assert!(refused.contains(why), "{offset:#x} {value:#x}: {refused}");
    }
    let mut b = open();
    b.set(reg::DIEPTXF1, 16 << 16 | 192).set(ins(1, reg::TSIZ), size(2, 128));
    b.add(ins(1, 0), EPENA).push(1, &bytes(64));
    assert!(b.refused(2 * reg::FIFO, 0).contains("full transmit FIFO"));
}

/// Section 72.16.5: "The maximum number of packets maintained by the core at
/// any time in an IN endpoint FIFO is eight".
#[test]
fn a_ninth_packet_in_a_fifo_is_a_fault() {
    let mut b = open();
    b.set(ins(1, 0), BULK | 1 << 22 | USBAEP | 4).set(ins(1, reg::TSIZ), size(9, 36));
    b.add(ins(1, 0), EPENA).push(1, &bytes(32));
    assert!(b.refused(2 * reg::FIFO, 0).contains("a ninth packet"));
}

/// Section 72.16.5: "Reading an empty receive FIFO can result in undefined core
/// behavior."
#[test]
fn the_receive_fifo_is_read_in_order() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    let read = |b: &mut Bench, at| b.mcu.read(OTG + at, Size::Word).map_err(|it| it.to_string());
    assert!(read(&mut b, reg::FIFO).unwrap_err().contains("empty receive FIFO"));
    b.out_start(1, 1).out(&mut pipe, &[1; 5]).unwrap();
    b.read(reg::GRXSTSP);
    assert!(read(&mut b, reg::GRXSTSP).unwrap_err().contains("still to read"));
    // The window of each endpoint reads the same FIFO.
    assert_eq!(read(&mut b, 3 * reg::FIFO), Ok(0x0101_0101));
    assert_eq!(read(&mut b, reg::FIFO), Ok(1));
    b.add(outs(1, 0), SNAK).set(reg::GRSTCTL, RXFFLSH);
    assert_eq!(b.read(reg::GRXSTSP), 0);
}

/// An endpoint that is not active, or not there, "ignores tokens".
#[test]
fn a_token_to_an_endpoint_that_is_not_active_gets_no_answer() {
    let mut b = open();
    for n in [2, 6, 15] {
        assert_eq!(b.out(&mut Pipe::new(0, n), &[1]), Err(Failure::Timeout), "{n}");
    }
    assert_eq!(b.r#in(&mut Pipe::new(0, 3)), Err(Failure::Timeout));
}

/// After a reset of the USB firmware starts on top of the transfers from before
/// it, with a flush.
#[test]
fn a_transfer_from_before_a_reset_gives_way_to_the_next() {
    let (mut b, mut pipe) = (open(), Pipe::new(0, 1));
    b.in_start(1, &[1]).out_start(1, 1).host_reset();
    assert_eq!(b.read(ins(1, 0)) & EPENA, EPENA);
    b.set(reg::GRSTCTL, 0x10 << 6 | TXFFLSH).pass(Time::from_us(1));
    b.in_open(1, BULK).out_open(1, BULK);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.in_start(1, &[2, 3]).out_start(1, 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![2, 3]));
    b.out(&mut Pipe::new(0, 1), &[4]).unwrap();
}
