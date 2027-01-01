//! Endpoint 0: section 72.16.5.

use microsim_devices::usb::Exchange;
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};

use super::*;

const GET: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];
const SET: [u8; 8] = [0x21, 9, 0, 2, 0, 0, 3, 0];

fn set_address(address: u8) -> [u8; 8] {
    [0, 5, address, 0, 0, 0, 0, 0]
}

/// Receive a SETUP, up to its data.
fn requested(request: [u8; 8]) -> (Bench, Pipe) {
    let (mut b, mut pipe) = (Bench::ready(), Pipe::new(0, 0));
    b.setup(&mut pipe, request).unwrap();
    assert_eq!(b.pop(), (status(Status::Setup, 0, 8), request.to_vec()));
    (b, pipe)
}

/// The patterns of section 72.16.5: the SETUP with its 8 bytes, and the end of
/// the setup stage once the host goes on, whose pop sets STUP.
#[test]
fn a_setup_gives_its_data_and_then_the_end_of_its_stage() {
    let (mut b, mut pipe) = (Bench::ready(), Pipe::new(0, 0));
    b.set(reg::DOEPMSK, 1 << 3).set(reg::DAINTMSK, 1 << 16);
    assert_eq!(b.read(reg::GINTSTS) & RXFLVL, 0);
    b.setup(&mut pipe, GET).unwrap();
    assert_eq!(b.read(reg::GINTSTS) & RXFLVL, RXFLVL);
    let word = b.read(reg::GRXSTSR);
    assert_eq!(word & 0x1F_FFFF, status(Status::Setup, 0, 8));
    assert_eq!(word >> 21, b.read(reg::DSTS) >> 8 & 0xF);
    // "The STUPCNT field is decremented", and both directions have NAK.
    assert_eq!(b.read(outs(0, reg::TSIZ)) >> 29, 2);
    assert_eq!([ins(0, 0), outs(0, 0)].map(|at| b.read(at) & NAKSTS), [NAKSTS; 2]);
    assert_eq!(b.pop().1, GET);
    assert_eq!((b.read(reg::GRXSTSP), b.read(reg::GRXSTSR)), (0, 0));
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    assert_eq!(b.read(outs(0, reg::INT)) & STUP, 0);
    assert_eq!(b.pop(), (status(Status::SetupDone, 0, 0), vec![]));
    assert_eq!(b.read(outs(0, reg::INT)) & STUP, STUP);
    assert_eq!((b.read(reg::DAINT), b.read(reg::GINTSTS) & OEPINT), (1 << 16, OEPINT));
    b.set(outs(0, reg::INT), STUP);
    assert_eq!((b.read(reg::DAINT), b.read(reg::GINTSTS) & OEPINT), (0, 0));
}

/// A control read: data as DATA1, and an OUT without data for its status.
#[test]
fn a_control_read_ends_with_an_empty_out() {
    let (mut b, mut pipe) = requested(GET);
    let data: Vec<u8> = (0..18).collect();
    b.in_start(0, &data);
    assert_eq!(b.r#in(&mut pipe), Ok(data));
    assert_eq!(b.read(ins(0, reg::INT)) & XFRC, XFRC);
    b.pop();
    b.out_start(0, 1);
    let mut status_stage = Pipe { toggle: DataPid::Data1, ..pipe };
    b.out(&mut status_stage, &[]).unwrap();
    assert_eq!(b.pop(), (status(Status::Data, 0, 0) | 0b10 << 15, vec![]));
    assert_eq!(b.pop(), (status(Status::DataDone, 0, 0), vec![]));
    assert_eq!(b.read(outs(0, reg::INT)) & XFRC, XFRC);
    assert_eq!(b.read(outs(0, 0)) & EPENA, 0);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// A control write: data as DATA1, and an IN without data.
#[test]
fn a_control_write_ends_with_an_empty_in() {
    let (mut b, mut pipe) = requested(SET);
    b.out_start(0, 1);
    b.out(&mut pipe, &[1, 2, 3]).unwrap();
    assert_eq!(b.pop().0, status(Status::SetupDone, 0, 0));
    // The transfer that started on top of the SETUP goes on.
    assert_eq!(b.read(outs(0, 0)) & EPENA, EPENA);
    assert_eq!(b.pop(), (status(Status::Data, 0, 3) | 0b10 << 15, vec![1, 2, 3]));
    assert_eq!(b.pop().0, status(Status::DataDone, 0, 0));
    assert_eq!(b.read(outs(0, reg::TSIZ)) & 0x7F, 61);
    b.in_start(0, &[]).pass(Time::from_us(5));
    let mut status_stage = Pipe { toggle: DataPid::Data1, ..pipe };
    assert_eq!(b.r#in(&mut status_stage), Ok(vec![]));
    assert_eq!(b.read(ins(0, reg::INT)) & XFRC, XFRC);
}

/// "The core clears the endpoint enable bit for control OUT endpoints", with
/// the end of the setup stage.
#[test]
fn the_end_of_the_setup_stage_ends_a_transfer_from_before_it() {
    let (mut b, mut pipe) = (Bench::ready(), Pipe::new(0, 0));
    b.out_start(0, 1).setup(&mut pipe, GET).unwrap();
    b.pop();
    assert_eq!(b.read(outs(0, 0)) & EPENA, EPENA);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.pop();
    assert_eq!(b.read(outs(0, 0)) & EPENA, 0);
}

/// Section 72.16.5: the core takes a SETUP "irrespective of the endpoint's NAK
/// and STALL bit settings", and section 72.15.43 of STALL: "the core clears it,
/// when a SETUP token is received for this endpoint".
#[test]
fn a_setup_passes_a_stall_and_ends_it() {
    let (mut b, mut pipe) = (Bench::ready(), Pipe::new(0, 0));
    b.add(ins(0, 0), STALL).add(outs(0, 0), STALL);
    // "The application can only set this bit".
    b.set(ins(0, 0), 0).set(outs(0, 0), 0);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Stall));
    assert_eq!(b.out(&mut pipe, &[1]), Err(Failure::Stall));
    for left in [2, 1, 0, 0] {
        b.setup(&mut pipe, GET).unwrap();
        assert_eq!(b.read(outs(0, reg::TSIZ)) >> 29, left);
    }
    assert_eq!([ins(0, 0), outs(0, 0)].map(|at| b.read(at) & STALL), [0; 2]);
    // "Back-to-back setup packets are all saved".
    for _ in 0..4 {
        assert_eq!(b.pop(), (status(Status::Setup, 0, 8), GET.to_vec()));
    }
    assert_eq!(b.read(reg::GRXSTSR), 0);
}

/// "if the RXFIFO Is full, controller will drop the packet".
#[test]
fn a_setup_without_space_gets_no_answer() {
    let (mut b, mut pipe) = (Bench::ready(), Pipe::new(0, 0));
    b.set(reg::GRXFSIZ, 16);
    for _ in 0..5 {
        b.setup(&mut pipe, GET).unwrap();
    }
    assert_eq!(b.setup(&mut pipe, GET), Err(Failure::Timeout));
    b.pop();
    b.setup(&mut pipe, GET).unwrap();
}

/// USB 2.0 sections 8.5.3 and 9.3: the data of a SETUP is 8 bytes of DATA0.
#[test]
fn a_setup_that_is_not_8_bytes_of_data0_is_none() {
    for (pid, count) in [(DataPid::Data1, 8), (DataPid::Data0, 7)] {
        let mut b = Bench::ready();
        b.mcu.sim.allow(FindingKind::Protocol);
        let token = Packet::Token { pid: TokenPid::Setup, address: 0, endpoint: 0 };
        let data = Packet::Data { pid, data: vec![0; count] };
        let steps = [token, data].map(|packet| Exchange::Send(packet.to_bytes()));
        let steps = [&steps[..], &[Exchange::Receive]].concat();
        assert_eq!(b.run(async move |mut host| host.exchange(&steps).await), [None]);
        assert_eq!(b.read(reg::GRXSTSR), 0);
        assert_eq!(b.mcu.sim.findings().len(), 1, "{pid:?} {count}");
    }
}

/// Only endpoint 0 is a control endpoint.
#[test]
fn a_setup_to_another_endpoint_gets_no_answer() {
    let mut b = Bench::ready();
    b.in_open(1, BULK).out_open(1, BULK).out_start(1, 1);
    assert_eq!(b.setup(&mut Pipe::new(0, 1), GET), Err(Failure::Timeout));
}

/// Firmware writes DAD before the status stage, which still has the old
/// address (section 72.16.5).
#[test]
fn a_new_address_counts_after_the_status_stage() {
    let (mut b, mut pipe) = requested(set_address(5));
    let dcfg = b.read(reg::DCFG);
    b.set(reg::DCFG, dcfg | 5 << 4).in_start(0, &[]).pass(Time::from_us(5));
    // Nor does the end of a transfer on another endpoint have it count.
    b.in_open(1, BULK).in_start(1, &[1]).out_open(1, BULK).out_start(1, 1);
    assert_eq!(b.r#in(&mut Pipe::new(0, 1)), Ok(vec![1]));
    b.out(&mut Pipe::new(0, 1), &[1]).unwrap();
    assert_eq!(b.r#in(&mut Pipe::new(5, 0)), Err(Failure::Timeout));
    pipe.toggle = DataPid::Data1;
    assert_eq!(b.r#in(&mut pipe), Ok(vec![]));
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Timeout));
    b.set(ins(0, 0), CNAK);
    assert_eq!(b.r#in(&mut Pipe::new(5, 0)), Err(Failure::Nak));
    // Without a control transfer it does at once.
    b.set(reg::DCFG, dcfg | 6 << 4);
    assert_eq!(b.r#in(&mut Pipe::new(6, 0)), Err(Failure::Nak));
    // A reset leaves it, and firmware has to clear it.
    b.host_reset();
    let fault = b.try_in(&mut Pipe::new(0, 0)).unwrap_err();
    assert!(fault.contains("DAD of OTG_DCFG as before the reset"), "{fault}");
    // Writing the same one again is a decision too.
    b.set(reg::DCFG, dcfg | 6 << 4);
    assert_eq!(b.r#in(&mut Pipe::new(6, 0)), Err(Failure::Nak));
    let mut b = Bench::ready();
    b.set(reg::DCFG, dcfg | 6 << 4).host_reset();
    b.set(reg::DCFG, dcfg);
    assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
}

/// Section 72.15.33 of NZLSOHSK: "Send a STALL handshake on a nonzero-length
/// status OUT transaction and do not send the received OUT packet to the
/// application."
#[test]
fn nzlsohsk_stalls_a_status_stage_with_data() {
    for (request, set, expected) in
        [(GET, true, Err(Failure::Stall)), (GET, false, Ok(())), (SET, true, Ok(()))]
    {
        let (mut b, mut pipe) = requested(request);
        let dcfg = b.read(reg::DCFG);
        b.set(reg::DCFG, dcfg | if set { NZLSOHSK } else { 0 }).out_start(0, 1);
        pipe.toggle = DataPid::Data1;
        assert_eq!(b.out(&mut pipe, &[1]), expected);
        b.pop();
        assert_eq!(b.read(reg::GRXSTSR) != 0, expected.is_ok());
    }
}

/// Section 72.15.43: MPSIZ of endpoint 0 is 64, 32, 16 or 8 bytes, which
/// OTG_DOEPCTL0 has too.
#[test]
fn the_packet_size_of_endpoint_0_is_coded() {
    for (code, most) in [(0, 64), (1, 32), (2, 16), (3, 8)] {
        let (mut b, mut pipe) = requested(GET);
        b.add(ins(0, 0), code);
        assert_eq!(b.read(outs(0, 0)) & 0b11, code);
        let data: Vec<u8> = (0..2 * most).collect();
        b.set(ins(0, reg::TSIZ), size(2, u32::from(2 * most)) & 0x0018_007F);
        if most == 64 {
            // XFRSIZ has 7 bits, for 127 bytes at most.
            assert!(b.refused(ins(0, 0), EPENA | CNAK).contains("PKTCNT"));
            continue;
        }
        b.add(ins(0, 0), EPENA | CNAK);
        b.push(0, &data[..most as usize]).push(0, &data[most as usize..]);
        pipe.max_packet = usize::from(most);
        assert_eq!(b.r#in(&mut pipe), Ok(data[..most as usize].to_vec()));
        assert_eq!(b.r#in(&mut pipe), Ok(data[most as usize..].to_vec()));
        assert_eq!(b.read(ins(0, reg::INT)) & XFRC, XFRC);
    }
}

/// Section 72.16.5 has EPENA set for each transfer, and Embassy's driver worked
/// without until embassy-usb-synopsys-otg 0.5.0. CNAK with the EPENA of a
/// transfer that goes on is not that.
#[test]
fn an_out_after_cnak_without_epena_is_a_fault() {
    for n in [0, 1] {
        let mut b = Bench::ready();
        b.out_open(1, BULK);
        b.set(outs(n, reg::TSIZ), 1 << 19 | 64).add(outs(n, 0), CNAK);
        let mut pipe = Pipe::new(0, n as u8);
        let fault = b.try_out(&mut pipe, &[1]).unwrap_err();
        assert!(fault.contains("has CNAK, but not EPENA"), "{fault}");
    }
    let mut b = Bench::ready();
    b.out_open(1, BULK).out_start(1, 1).add(outs(1, 0), CNAK);
    b.out(&mut Pipe::new(0, 1), &[1]).unwrap();
}

/// Section 72.15.50 of OTEPDIS: "an OUT token was received when the endpoint
/// was not yet enabled", of a control endpoint.
#[test]
fn an_out_to_a_disabled_control_endpoint_sets_otepdis() {
    let mut b = Bench::ready();
    b.out_open(1, BULK);
    for (n, flags) in [(0, OTEPDIS | NAK), (1, NAK)] {
        assert_eq!(b.out(&mut Pipe::new(0, n as u8), &[1]), Err(Failure::Nak));
        assert_eq!(b.read(outs(n, reg::INT)) & (OTEPDIS | NAK), flags, "{n}");
    }
}
