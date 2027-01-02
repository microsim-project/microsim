//! The OTG_HS as a device at high speed, on a host that is capable of it:
//! RM0456 rev 7 chapter 73 and the USB 2.0 specification of 27 April 2000.

use microsim_devices::usb::HIGH_SPEED_MAX_PACKET;
use microsim_proto::usb::Speed;

use super::hs::{TURNAROUND, bring_up_at, chip};
use super::*;

const US: fn(u64) -> Time = Time::from_us;
const MS: fn(u64) -> Time = Time::from_ms;

const MOST: usize = HIGH_SPEED_MAX_PACKET;

/// DSPD of OTG_DCFG for high and full speed, section 73.14.38.
const HIGH: u32 = 0b00;
const FULL: u32 = 0b01;
/// ENUMSPD of OTG_DSTS, section 73.14.40.
const ENUMSPD: u32 = 0b11 << 1;

/// The words of the FIFOs that [`ready`] sets up: two packets to receive, and
/// for endpoint 1 what a microframe has at most.
pub const RECEIVES: u32 = 400;
pub const TRANSMITS: u32 = 400;

/// The bit that has a transfer go in the microframe `number`.
pub fn parity(number: u32) -> u32 {
    if number.is_multiple_of(2) { SET_EVEN } else { SET_ODD }
}

/// A device attached with `dspd`, on a host for high speed or not.
fn attached(dspd: u32, is_host_high: bool) -> Bench {
    let mut mcu = chip(SLEEP);
    Bench::pulls_add(&mut mcu);
    let host = if is_host_high { Host::high_speed } else { Host::new };
    let mut b = bring_up_at(mcu, 32_000_000, host);
    b.set(reg::GUSBCFG, FDMOD | TURNAROUND).set(reg::DCFG, RSVD_DCFG | dspd);
    b.set(reg::GINTSTS, u32::MAX).set(reg::DCTL, 0);
    b.set(reg::GOTGCTL, BVALOEN | BVALOVAL).pass(US(5));
    b
}

/// A device at high speed, with its FIFOs.
pub fn ready() -> Bench {
    let mut b = attached(HIGH, true);
    b.host_reset();
    b.set(reg::GRXFSIZ, RECEIVES).set(reg::DIEPTXF0, 64 << 16 | RECEIVES);
    b.set(reg::DIEPTXF1, TRANSMITS << 16 | (RECEIVES + 64));
    b.set(outs(0, reg::TSIZ), 3 << 29);
    b
}

pub fn bulk() -> Pipe {
    Pipe { max_packet: MOST, ..Pipe::new(0, 1) }
}

/// An endpoint for up to three packets of 1024 bytes in a microframe.
pub fn isochronous() -> Pipe {
    Pipe { max_packet: 1024, transactions: 3, ..Pipe::new(0, 1) }
}

impl Bench {
    /// Activate endpoint 1 in both directions with `kind` and packets of `most`
    /// bytes.
    #[track_caller]
    pub fn both_open(&mut self, kind: u32, most: usize) {
        let control = kind | SET_EVEN | USBAEP | most as u32;
        self.set(ins(1, 0), control | 1 << 22).set(outs(1, 0), control);
    }

    /// Have OUT endpoint 1 take `packets` packets of `most` bytes.
    #[track_caller]
    pub fn out_take(&mut self, packets: u32, most: usize) -> &mut Bench {
        self.set(outs(1, reg::TSIZ), size(packets, packets * most as u32));
        self.add(outs(1, 0), EPENA | CNAK)
    }

    fn ping(&mut self, pipe: &mut Pipe) -> Result<(), Failure> {
        pipe.needs_ping = true;
        self.out(pipe, &[])
    }

    /// Wait for the next SOF, and return FNSOF.
    pub fn microframe(&mut self) -> u32 {
        self.set(reg::GINTSTS, SOF);
        while self.read(reg::GINTSTS) & SOF == 0 {
            self.pass(US(5));
        }
        self.read(reg::DSTS) >> 8 & 0x3FFF
    }
}

/// Section 73.14.38: "the actual bus speed is determined only after the chirp
/// sequence is completed, and is based on the speed of the USB host to which
/// the core is connected". ENUMSPD has it, section 73.14.40.
#[test]
fn the_speed_is_the_highest_that_both_ends_are_capable_of() {
    for (dspd, is_host_high, speed) in
        [(HIGH, true, 0b00), (HIGH, false, 0b01), (FULL, true, 0b01), (FULL, false, 0b01)]
    {
        let mut b = attached(dspd, is_host_high);
        b.host_reset();
        assert_eq!(b.read(reg::DSTS) & ENUMSPD, speed << 1, "{dspd} {is_host_high}");
        let expected = if speed == 0 { Speed::High } else { Speed::Full };
        assert_eq!(b.run(async |host| host.speed()), expected);
        // It answers at that speed.
        b.set_up();
        b.set(ins(0, 0), CNAK);
        assert_eq!(b.r#in(&mut Pipe::new(0, 0)), Err(Failure::Nak));
        assert!(b.mcu.sim.findings().is_empty());
    }
}

/// Section 73.14.6: USBRST is for the start of the reset, and ENUMDNE for the
/// end of the "speed enumeration", which USB 2.0 section 7.1.7.5 has in the
/// reset.
#[test]
fn enumdne_comes_after_the_chirps() {
    let mut b = attached(HIGH, true);
    let host = b.host.clone();
    let _ = b.mcu.sim.component_build("a script", None).spawn(async move |_| {
        let mut host = host;
        host.reset().await;
    });
    b.pass(US(100));
    assert_eq!(b.read(reg::GINTSTS) & (USBRST | ENUMDNE), USBRST);
    // The device's chirp takes 1 ms at the least (TUCH).
    b.pass(MS(1));
    assert_eq!(b.read(reg::GINTSTS) & ENUMDNE, 0);
    b.pass(MS(50));
    assert_eq!(b.read(reg::GINTSTS) & ENUMDNE, ENUMDNE);
}

/// "Do not make changes to this register after initial programming".
#[test]
fn another_dspd_while_attached_is_a_fault() {
    let mut b = attached(HIGH, true);
    assert!(b.refused(reg::DCFG, RSVD_DCFG | FULL).contains("DSPD of OTG_DCFG changed"));
    // DAD is for later.
    b.set(reg::DCFG, RSVD_DCFG | 5 << 4);
}

/// USB 2.0 section 9.4.3, a request of 18 bytes of endpoint 0.
#[test]
fn a_control_transfer_works_at_high_speed() {
    let (mut b, mut pipe) = (ready(), Pipe::new(0, 0));
    let request = [0x80, 6, 0, 1, 0, 0, 18, 0];
    b.setup(&mut pipe, request).unwrap();
    assert_eq!(b.pop(), (status(Status::Setup, 0, 8), request.to_vec()));
    let data: Vec<u8> = (0..18).collect();
    b.in_start(0, &data);
    assert_eq!(b.r#in(&mut pipe), Ok(data));
    assert_eq!(b.pop().0, status(Status::SetupDone, 0, 0));
    pipe.toggle = DataPid::Data1;
    b.out_start(0, 1).out(&mut pipe, &[]).unwrap();
    // As DATA1, whose DPID is 10.
    assert_eq!(b.pop().0, status(Status::Data, 0, 0) | 0b10 << 15);
    assert_eq!(b.pop().0, status(Status::DataDone, 0, 0));
    assert_eq!(b.read(outs(0, reg::INT)) & XFRC, XFRC);
}

/// USB 2.0 section 5.8.3: packets of 512 bytes.
#[test]
fn bulk_data_goes_both_ways_in_packets_of_512_bytes() {
    let (mut b, mut pipe) = (ready(), bulk());
    b.both_open(BULK, MOST);
    let data: Vec<u8> = (0..1024).map(|i| (i % 251) as u8).collect();
    b.set(ins(1, reg::TSIZ), size(2, 1024)).add(ins(1, 0), EPENA | CNAK);
    b.push(1, &data[..MOST]).push(1, &data[MOST..]);
    for half in data.chunks(MOST) {
        assert_eq!(b.r#in(&mut pipe).as_deref(), Ok(half));
    }
    assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
    let mut pipe = bulk();
    b.out_take(2, MOST);
    for half in data.chunks(MOST) {
        b.out(&mut pipe, half).unwrap();
        assert_eq!(b.pop().1, half);
    }
    b.pop();
    assert_eq!(b.read(outs(1, reg::INT)) & XFRC, XFRC);
    assert!(b.mcu.sim.findings().is_empty());
}

/// USB 2.0 section 8.5.1: NYET "indicates that the endpoint accepted the data
/// but does not have room for another wMaxPacketSize data payload". Section
/// 73.14.55 of NYET of OTG_DOEPINTx: "when a NYET response is transmitted for a
/// non isochronous OUT endpoint".
#[test]
fn the_last_packet_that_there_is_room_for_gets_a_nyet() {
    // A transfer of two, and a receive FIFO with space for two and one.
    for (words, nyets) in [(RECEIVES, [false, true]), (200, [true, true])] {
        let (mut b, mut pipe) = (ready(), bulk());
        b.set(reg::GRXFSIZ, words).both_open(BULK, MOST);
        b.out_take(2, MOST);
        for is_nyet in nyets {
            b.set(outs(1, reg::INT), NYET).out(&mut pipe, &[7; MOST]).unwrap();
            assert_eq!(pipe.needs_ping, is_nyet, "{words}");
            assert_eq!(b.read(outs(1, reg::INT)) & NYET != 0, is_nyet, "{words}");
            assert_eq!(b.pop().1, [7; MOST]);
        }
    }
    // A short packet ends the transfer.
    let (mut b, mut pipe) = (ready(), bulk());
    b.both_open(BULK, MOST);
    b.out_take(2, MOST).out(&mut pipe, &[7; 3]).unwrap();
    assert!(pipe.needs_ping);
}

/// USB 2.0 section 8.5.4: an interrupt OUT has ACK, NAK and STALL alone.
#[test]
fn an_interrupt_endpoint_sends_no_nyet() {
    let mut b = ready();
    b.both_open(INTERRUPT, MOST);
    b.out_take(1, MOST).out(&mut Pipe { is_interrupt: true, ..bulk() }, &[1]).unwrap();
    assert_eq!(b.read(outs(1, reg::INT)) & NYET, 0);
    assert_eq!(b.pop().1, [1]);
}

/// USB 2.0 section 8.5.1: a PING gets an ACK if there is space for the data,
/// and otherwise a NAK, without data going over the bus.
#[test]
fn a_ping_says_whether_the_endpoint_has_space() {
    let (mut b, mut pipe) = (ready(), bulk());
    b.both_open(BULK, MOST);
    b.add(outs(1, 0), SNAK);
    assert_eq!(b.ping(&mut pipe), Err(Failure::Nak));
    assert_eq!(b.read(outs(1, reg::INT)) & NAK, NAK);
    b.add(outs(1, 0), STALL);
    assert_eq!(b.ping(&mut pipe), Err(Failure::Stall));
    let control = b.read(outs(1, 0));
    b.set(outs(1, 0), control & !STALL).out_take(1, MOST);
    // The data follows the ACK at once.
    assert_eq!(b.ping(&mut pipe), Ok(()));
    assert_eq!(b.pop().0 >> 4 & 0x7FF, 0);
}

/// USB 2.0 section 8.4.3.1: eight SOFs have the same number. FNSOF has 14 bits
/// for the "frame number of the received SOF", three more than that.
// TODO: measure on hardware that the lowest three have the microframe. The
// manual has EONUM compared with FNSOF[0], which would otherwise be the same for
// eight microframes.
#[test]
fn fnsof_counts_microframes() {
    let mut b = ready();
    let first = b.microframe();
    for count in 1..20 {
        assert_eq!(b.microframe(), first + count);
    }
}

/// Section 73.14.38 of PFIVL: 80, 85, 90 or 95% of the interval, which is that
/// of a microframe, 125 µs.
#[test]
fn eopf_comes_at_a_share_of_the_microframe() {
    for (pfivl, percent) in [(0, 80), (1, 85), (2, 90), (3, 95)] {
        let mut b = ready();
        b.set(reg::DCFG, RSVD_DCFG | pfivl << 11).microframe();
        let sof = b.mcu.now();
        b.set(reg::GINTSTS, EOPF);
        while b.read(reg::GINTSTS) & EOPF == 0 {
            b.pass(US(1));
        }
        let span = b.mcu.now() - sof;
        // The test sees the SOF up to 5 µs late.
        let expected = Time::from_ns(1250 * percent);
        assert!(span <= expected + US(1) && span + US(6) >= expected, "{percent} {span}");
    }
}

/// USB 2.0 section 5.9.2: of three packets in a microframe the first is DATA2
/// to the host, and two MDATA and a DATA2 from it. Section 73.14.56 has RXDPID.
#[test]
fn an_isochronous_endpoint_has_up_to_three_packets_in_a_microframe() {
    for count in 1..=3 {
        let data: Vec<u8> = (0..1024 * count - 4).map(|i| (i % 253) as u8).collect();
        let mut b = ready();
        b.set(reg::GRXFSIZ, 16).set(reg::DIEPTXF0, 16 << 16 | 16);
        b.set(reg::DIEPTXF1, 800 << 16 | 32).both_open(ISOCHRONOUS, 1024);
        let next = b.microframe() + 1;
        let packets = count as u32;
        b.set(ins(1, reg::TSIZ), packets << 29 | size(packets, data.len() as u32));
        b.add(ins(1, 0), EPENA | CNAK | parity(next));
        for packet in data.chunks(1024) {
            b.push(1, packet);
        }
        let got = b.run(async move |mut host| host.isochronous_in(&isochronous()).await);
        assert_eq!(got.as_ref(), Ok(&data), "{count}");
        assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);

        let mut b = ready();
        b.set(reg::GRXFSIZ, 900).both_open(ISOCHRONOUS, 1024);
        let next = b.microframe() + 1;
        b.out_take(packets, 1024).add(outs(1, 0), parity(next));
        let sent = data.clone();
        b.run(async move |mut host| host.isochronous_out(&isochronous(), &sent).await).unwrap();
        // DPID of DATA0, MDATA and DATA1, and MDATA twice and DATA2.
        let pids: [&[u32]; 3] = [&[0b00], &[0b11, 0b10], &[0b11, 0b11, 0b01]];
        for (&pid, packet) in pids[count - 1].iter().zip(data.chunks(1024)) {
            let (word, bytes) = b.pop();
            assert_eq!((word >> 15 & 0b11, bytes.as_slice()), (pid, packet), "{count}");
        }
        assert_eq!(b.pop().0, status(Status::DataDone, 1, 0));
        let last = pids[count - 1].last().copied().unwrap();
        assert_eq!(b.read(outs(1, reg::TSIZ)) >> 29 & 0b11, last, "{count}");
    }
}

/// Section 73.15.6: "The complete data to be transmitted in the frame must be
/// written into the transmit FIFO by the application, before the IN token is
/// received". Without it "a zero data length packet" is sent.
#[test]
fn an_isochronous_in_without_all_packets_of_its_microframe_is_empty() {
    let mut b = ready();
    b.both_open(ISOCHRONOUS, 512);
    let next = b.microframe() + 1;
    b.set(ins(1, reg::TSIZ), 2 << 29 | size(2, 1024)).add(ins(1, 0), EPENA | CNAK | parity(next));
    b.push(1, &[1; 512]);
    let got = b.run(async move |mut host| host.isochronous_in(&isochronous()).await);
    assert_eq!(got, Ok(vec![]));
}

/// "PKTCNT = MCNT", section 73.15.6, and USB 2.0 section 5.6.3 has three
/// packets in a microframe at the most.
#[test]
fn isochronous_packets_that_no_microframe_has_are_a_fault() {
    for (offset, value, why) in [
        (ins(1, reg::TSIZ), 1 << 29 | size(2, 1024), "PKTCNT is not its MCNT"),
        (ins(1, reg::TSIZ), 3 << 29 | size(4, 2048), "than in a microframe"),
        (outs(1, reg::TSIZ), size(4, 2048), "than in a microframe"),
    ] {
        let mut b = ready();
        b.both_open(ISOCHRONOUS, 512);
        b.set(offset, value);
        let register = if offset < reg::DOEPCTL0 { ins(1, 0) } else { outs(1, 0) };
        let control = b.read(register);
        assert!(b.refused(register, control | EPENA | CNAK).contains(why), "{why}");
    }
}

/// Section 73.6.2 has ESUSP after 3 ms of idleness and USBSUSP 3 ms later, and
/// USB 2.0 section 7.1.7.6 the bus at full speed in between. A resume takes it
/// back to high speed, without a reset (section 7.1.7.7).
#[test]
fn a_suspended_device_resumes_at_high_speed() {
    const BOTH: u32 = ESUSP | USBSUSP;
    for is_remote in [false, true] {
        let (mut b, mut pipe) = (ready(), bulk());
        b.both_open(BULK, MOST);
        b.pass(MS(4));
        assert_eq!(b.read(reg::GINTSTS) & BOTH, 0);
        b.run(async |mut host| host.suspend().await);
        for (us, flags) in [(2_500, 0), (1_500, ESUSP), (2_500, BOTH)] {
            b.pass(US(us));
            assert_eq!(b.read(reg::GINTSTS) & BOTH, flags, "{us}");
        }
        assert_eq!(b.read(reg::DSTS) & (SUSPSTS | ENUMSPD), SUSPSTS);
        assert!(b.is_pulled_up());
        b.set(reg::PCGCCTL, STPPCLK).set(reg::GINTSTS, u32::MAX);
        if is_remote {
            b.set(reg::PCGCCTL, 0).set(reg::DCTL, RWUSIG).pass(MS(5)).set(reg::DCTL, 0);
            b.run(async |mut host| host.resumed().await);
        } else {
            let host = b.host.clone();
            let _ = b.mcu.sim.component_build("a script", None).spawn(async move |_| {
                let mut host = host;
                host.resume().await;
            });
            b.pass(MS(1));
            assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
            b.set(reg::PCGCCTL, 0).pass(MS(25));
        }
        b.out_take(1, MOST).out(&mut pipe, &[7; MOST]).unwrap();
        assert_eq!(b.pop().1, [7; MOST]);
        assert_eq!(b.read(reg::DSTS) & (SUSPSTS | ENUMSPD), 0);
        assert!(b.mcu.sim.findings().is_empty());
    }
}

/// USB 2.0 section 7.1.7.6: after 3 ms of SE0 the device is at full speed, and
/// takes what goes on for a reset.
#[test]
fn a_reset_at_high_speed_takes_the_bus_there_again() {
    let mut b = ready();
    b.pass(MS(1)).set(reg::GINTSTS, u32::MAX);
    b.host_reset();
    assert_eq!(b.read(reg::DSTS) & ENUMSPD, 0);
    b.both_open(BULK, MOST);
    b.out_take(1, MOST).out(&mut bulk(), &[7; MOST]).unwrap();
    assert_eq!(b.pop().1, [7; MOST]);
}

/// USB 2.0 section 7.1.7.3: a host finds out by the voltage of a SOF.
#[test]
fn a_host_sees_a_soft_disconnect_at_high_speed() {
    let mut b = ready();
    let result = b.write(reg::DCTL, SDIS).map_err(|fault| fault.to_string());
    let refused = result.and_then(|()| b.try_pass(MS(1))).unwrap_err();
    assert!(refused.contains("a USB disconnect"), "{refused}");
    assert!(!b.is_pulled_up());
}

/// Section 73.14.39 of TCTL, and USB 2.0 section 7.1.20: Test_J and Test_K have
/// the "high-output drive level" on one line, and Test_SE0_NAK answers "any IN
/// token packet with a NAK handshake".
#[test]
fn tctl_has_the_test_modes() {
    for (tctl, high) in [(1, Some("PA12")), (2, Some("PA11")), (3, None)] {
        let (mut b, mut pipe) = (ready(), bulk());
        b.both_open(BULK, MOST);
        b.set(ins(1, reg::TSIZ), size(1, 1)).add(ins(1, 0), EPENA | CNAK).push(1, &[1]);
        b.pass(US(20)).set(reg::DCTL, tctl << 4);
        assert_eq!(b.read(reg::DCTL), tctl << 4);
        if let Some(high) = high {
            b.pass(US(1));
            for pad in ["PA12", "PA11"] {
                let net = b.mcu.pad(pad).unwrap();
                let volts = b.mcu.sim.voltage(net, b.mcu.rails.gnd).unwrap();
                let expected = if pad == high { 0.4 } else { 0.0 };
                assert!((volts - expected).abs() < 0.04, "{pad} {volts}");
            }
        } else {
            assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
            b.set(reg::GINTSTS, u32::MAX).pass(MS(4));
            assert_eq!(b.read(reg::GINTSTS) & ESUSP, 0);
        }
        // It ends with the power of the device.
        assert!(b.refused(reg::DCTL, 0).contains("left while attached"));
        assert!(b.refused(reg::GRSTCTL, CSRST).contains("left while attached"));
    }
}

#[test]
fn a_test_mode_that_cannot_be_is_a_fault() {
    let mut b = attached(HIGH, true);
    assert!(b.refused(reg::DCTL, 4 << 4).contains("not at high speed"));
    for tctl in 5..=7 {
        assert!(ready().refused(reg::DCTL, tctl << 4).contains("Test_Force_Enable"));
    }
}
