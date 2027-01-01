//! The channels, their request queues and their FIFOs.

use DataPid::{Data0, Data1};
use microsim_core::Finding;

use super::*;

const GET_DEVICE: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];

fn bytes(count: u8) -> Vec<u8> {
    (1..=count).collect()
}

/// A bit more than a transaction of 64 bytes takes.
const SOON: Time = Time::from_us(100);

/// The word of OTG_GRXSTSP for a packet of `count` bytes, section 72.15.7.
fn packet(n: u32, pid: u32, count: u32) -> u32 {
    status(Status::Data, n, count) | pid << 15
}

/// Section 72.16.4: a SETUP with the PID field at SETUP. It and its data go to
/// the address and endpoint of OTG_HCCHARx, and an ACK gives ACK and XFRC.
/// PKTCNT and XFRSIZ count down, and DPID goes to DATA1.
#[test]
fn a_setup_sends_eight_bytes_as_data0() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack]).start(1, to(0, CONTROL, 64), SETUP, 1, 8);
    assert_eq!(b.read(channel(1, 0)) & CHENA, CHENA);
    b.push(1, &GET_DEVICE).pass(SOON);
    let seen = b.seen();
    assert_eq!((seen.len(), seen[0].pid, seen[0].to), (1, TokenPid::Setup, (5, 0)));
    assert_eq!(seen[0].data, Some((Data0, GET_DEVICE.to_vec())));
    assert_eq!(b.interrupts(1), ACK | XFRC);
    assert_eq!(b.read(channel(1, HCTSIZ)), DATA1 << 29);
    assert_eq!(b.read(channel(1, 0)) & CHENA, 0);
    assert!(b.mcu.sim.findings().is_empty());
}

/// Section 72.16.4, "Normal bulk and control OUT/SETUP operations": the
/// toggle goes on from packet to packet, and "the OTG_FS host determines the
/// actual packet size based on the programmed maximum packet size and transfer
/// size".
#[test]
fn an_out_of_several_packets_toggles_and_ends_with_xfrc() {
    let mut b = HostBench::ready(Speed::Full);
    let data = bytes(130);
    b.replies([Reply::Ack, Reply::Ack, Reply::Ack]);
    b.start(2, to(3, BULK, 64), DATA1, 3, 130);
    data.chunks(64).for_each(|packet| _ = b.push(2, packet));
    assert_eq!(b.read(channel(2, HCTSIZ)), DATA1 << 29 | size(3, 0));
    b.pass(Time::from_us(300));
    let sent: Vec<_> = b.seen().into_iter().map(|seen| seen.data.unwrap()).collect();
    let expected = [
        (Data1, data[..64].to_vec()),
        (Data0, data[64..128].to_vec()),
        (Data1, data[128..].to_vec()),
    ];
    assert_eq!(sent, expected);
    assert_eq!(b.interrupts(2), ACK | XFRC);
    assert_eq!(b.read(channel(2, HCTSIZ)), DATA0 << 29);
}

/// An OUT without data, as a status stage has it, needs no write to the FIFO.
#[test]
fn an_empty_out_goes_with_chena() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack]).start(0, to(0, CONTROL, 64), DATA1, 1, 0).pass(SOON);
    assert_eq!(b.seen()[0].data, Some((Data1, Vec::new())));
    assert_eq!(b.interrupts(0), ACK | XFRC);
}

/// Section 72.16.4, "Bulk and control IN transactions": each write of CHENA
/// asks for a packet, which the receive FIFO gets with its PID. After the last,
/// "the core generates the XFRC interrupt as soon as the receive packet status
/// is read".
#[test]
fn an_in_asks_once_for_each_write_of_chena() {
    let mut b = HostBench::ready(Speed::Full);
    let config = to(2, BULK, 64) | EPDIR;
    b.replies([Reply::Data(Data0, bytes(64)), Reply::Data(Data1, bytes(5))]);
    b.start(3, config, DATA0, 2, 128).pass(SOON);
    assert_eq!(b.seen().len(), 1);
    assert!(b.seen()[0].is_acknowledged);
    assert_eq!(b.pop(), (packet(3, DATA0, 64), bytes(64)));
    assert_eq!(b.read(channel(3, HCTSIZ)), DATA1 << 29 | size(1, 64));
    assert_eq!(b.interrupts(3), ACK);
    b.set(channel(3, 0), config | CHENA).pass(SOON);
    assert_eq!(b.pop(), (packet(3, DATA1, 5), bytes(5)));
    assert_eq!(b.interrupts(3) & XFRC, 0);
    assert_eq!(b.pop().0, status(Status::DataDone, 3, 0));
    assert_eq!(b.interrupts(3), ACK | XFRC);
    // It is for firmware to disable it.
    assert_eq!(b.read(channel(3, 0)) & CHENA, CHENA);
}

/// Section 72.16.4, "Halting a channel": the halt of an IN goes by the receive
/// FIFO, and CHH comes "as soon as the halt status is popped", that of an OUT
/// at once. It takes back the requests that are posted.
#[test]
fn a_halt_ends_with_chh() {
    let mut b = HostBench::ready(Speed::Full);
    let config = to(2, BULK, 64) | EPDIR;
    b.start(3, config, DATA0, 4, 256);
    for _ in 0..3 {
        b.set(channel(3, 0), config | CHENA);
    }
    b.set(channel(3, 0), config | CHENA | CHDIS).pass(Time::from_us(300));
    assert!(b.seen().len() <= 1);
    assert_eq!(b.read(channel(3, 0)) & (CHENA | CHDIS), CHENA | CHDIS);
    assert_eq!(b.interrupts(3) & CHH, 0);
    assert_eq!(b.pop().0, status(Status::Halted, 3, 0));
    assert_eq!(b.interrupts(3) & CHH, CHH);
    assert_eq!(b.read(channel(3, 0)) & (CHENA | CHDIS), 0);

    b.start(4, to(2, BULK, 64), DATA0, 1, 64);
    b.set(channel(4, 0), to(2, BULK, 64) | CHENA | CHDIS).pass(Time::from_us(5));
    assert_eq!(b.interrupts(4), CHH);
    assert_eq!(b.read(reg::GRXSTSR), 0);
}

/// "By programming the OTG_HCCHARx register with the CHDIS bit set to 1 which
/// automatically clears the CHENA bit to 0", the posted requests are flushed
/// too, without a halt.
#[test]
fn chdis_alone_flushes_the_requests() {
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.port_reset();
    b.set(reg::HCFG, MHZ_48);
    let config = to(2, INTERRUPT, 64) | EPDIR | ONCE | ODDFRM;
    b.start(3, config, DATA0, 2, 128).set(channel(3, 0), config | CHENA);
    assert_eq!(b.read(reg::HPTXSTS) >> 16 & 0xFF, 6);
    b.set(channel(3, 0), config | CHDIS);
    assert_eq!(b.read(reg::HPTXSTS) >> 16 & 0xFF, 8);
    assert_eq!(b.read(channel(3, 0)) & CHENA, 0);
}

/// Section 72.15.29: NAK, STALL and TXERR of an OUT end it, and what is left of
/// its data is not sent.
#[test]
fn an_out_that_fails_says_why() {
    for (reply, flag) in [
        (Reply::Nak, NAK),
        (Reply::Stall, STALL),
        (Reply::Nothing, TXERR),
        (Reply::Bytes(vec![0x11]), TXERR),
    ] {
        let mut b = HostBench::ready(Speed::Full);
        b.mcu.sim.allow(FindingKind::Protocol);
        b.replies([reply]).start(1, to(2, BULK, 64), DATA0, 2, 128);
        b.push(1, &[1; 64]).push(1, &[2; 64]).pass(Time::from_us(300));
        assert_eq!(b.seen().len(), 1);
        assert_eq!(b.interrupts(1), flag);
        assert_eq!(b.read(channel(1, HCTSIZ)) >> 19 & 0x3FF, 2);
        // ST's HAL then halts it.
        b.set(channel(1, 0), to(2, BULK, 64) | CHENA | CHDIS).pass(Time::from_us(5));
        assert_eq!(b.interrupts(1), flag | CHH);
        assert_eq!(b.read(reg::HNPTXSTS) & 0xFF_FFFF, 8 << 16 | 128);
    }
}

/// The same for an IN. A NAK leaves it enabled, and its next CHENA asks again.
#[test]
fn an_in_that_fails_says_why() {
    let config = to(2, BULK, 64) | EPDIR;
    for (reply, flag) in [
        (Reply::Nak, NAK),
        (Reply::Stall, STALL),
        (Reply::Nothing, TXERR),
        (Reply::Bytes(vec![0xC3, 1, 2, 3]), TXERR),
    ] {
        let mut b = HostBench::ready(Speed::Full);
        b.mcu.sim.allow(FindingKind::Protocol);
        b.replies([reply]).start(1, config, DATA0, 1, 64).pass(SOON);
        assert_eq!(b.interrupts(1), flag);
        assert_eq!(b.read(reg::GRXSTSR), 0);
        if flag == NAK {
            b.replies([Reply::Data(Data0, vec![7])]);
            b.set(channel(1, 0), config | CHENA).pass(SOON);
            assert_eq!(b.pop(), (packet(1, DATA0, 1), vec![7]));
        }
    }
}

/// Section 72.15.7: PKTSTS 0101 is a "data toggle error (triggers an
/// interrupt)", DTERR. The data is acknowledged all the same, as the device
/// sends it again only as it has not seen the last ACK (USB 2.0 section 8.6.4).
#[test]
fn an_in_with_the_wrong_toggle_sets_dterr() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Data(Data1, vec![7])]);
    b.start(1, to(2, BULK, 64) | EPDIR, DATA0, 1, 64).pass(SOON);
    assert!(b.seen()[0].is_acknowledged);
    assert_eq!(b.interrupts(1), 0);
    assert_eq!(b.pop().0, status(Status::ToggleError, 1, 0));
    assert_eq!(b.interrupts(1), DTERR);
    assert_eq!(b.read(channel(1, HCTSIZ)), DATA0 << 29 | size(1, 64));
}

/// "Packet babble occurs if the device sends more data than the maximum packet
/// size for the channel."
#[test]
fn a_packet_longer_than_mpsiz_sets_bberr() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    b.replies([Reply::Data(Data0, bytes(9))]);
    b.start(1, to(2, BULK, 8) | EPDIR, DATA0, 1, 8).pass(SOON);
    assert_eq!(b.interrupts(1), BBERR);
    assert_eq!(b.read(reg::GRXSTSR), 0);
    assert!(!b.seen()[0].is_acknowledged);
}

/// "When OTG_FS controller detects a port babble, it flushes the Rx FIFO and
/// disables the port", and sets PENCHNG.
#[test]
fn a_device_that_sends_past_the_frame_disables_the_port() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    let from = b.mcu.now();
    while b.frames(from).is_empty() {
        b.pass(Time::from_us(10));
    }
    b.pass(Time::from_us(900)).replies([Reply::Data(Data0, vec![0; 1000])]);
    b.start(1, to(2, BULK, 8) | EPDIR, DATA0, 1, 8).pass(Time::from_ms(1));
    assert_eq!(b.read(reg::HPRT) & (PENA | PENCHNG), PENCHNG);
    let now = b.mcu.now();
    b.pass(Time::from_ms(2));
    assert!(b.frames(now).is_empty());
}

/// Section 72.15.28 of ODDFRM: it "is set (reset) by the application to
/// indicate that the OTG host must perform a transfer in an odd (even) frame".
/// A periodic IN with no packets left disables itself: the manual has firmware
/// halt it only with a PKTCNT other than 0.
#[test]
fn a_periodic_transfer_waits_for_its_frame() {
    for odd in [false, true] {
        let mut b = HostBench::ready(Speed::Full);
        b.pass(Time::from_ms(1)).replies([Reply::Data(Data0, vec![1, 2])]);
        let config = to(1, INTERRUPT, 8) | EPDIR | ONCE | if odd { ODDFRM } else { 0 };
        b.start(5, config, DATA0, 1, 8).pass(Time::from_us(3000));
        let seen = b.seen();
        assert_eq!((seen.len(), seen[0].frame % 2 == 1), (1, odd));
        assert_eq!(b.pop(), (packet(5, DATA0, 2), vec![1, 2]));
        assert_eq!(b.read(channel(5, 0)) & CHENA, CHENA);
        assert_eq!(b.pop().0, status(Status::DataDone, 5, 0));
        assert_eq!(b.interrupts(5), ACK | XFRC);
        assert_eq!(b.read(channel(5, 0)) & CHENA, 0);
    }
}

/// Section 72.7.4: "At the beginning of each frame the host processes the
/// periodic request queue first, followed by the nonperiodic request queue."
#[test]
fn periodic_requests_go_first() {
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.port_reset();
    b.set(reg::HCFG, MHZ_48);
    // In frame 3FFFh, which has less than a ms to go, the packets of the bulk
    // endpoint do not fit, and the interrupt endpoint is for an even frame.
    b.pass(Time::from_us(940));
    b.start(1, to(2, BULK, 64), DATA0, 1, 64).push(1, &[1; 64]);
    b.start(2, to(1, INTERRUPT, 8) | ONCE, DATA0, 1, 4).push(2, &[2; 4]);
    b.pass(Time::from_ms(1));
    let seen: Vec<_> = b.seen().iter().map(|seen| (seen.frame, seen.to.1)).collect();
    assert_eq!(seen, [(0, 1), (0, 2)]);
}

/// Section 72.16.4, "Isochronous OUT transactions", which have no handshake,
/// and always the PID DATA0 (USB 2.0 section 5.6.4).
#[test]
fn isochronous_transfers_have_no_handshake() {
    let mut b = HostBench::ready(Speed::Full);
    b.set(channel(1, HCTSIZ), DATA0 << 29 | size(1, 200));
    b.set(channel(1, 0), to(1, ISOCHRONOUS, 200) | ONCE | CHENA);
    b.replies([Reply::Nothing]).push(1, &bytes(200)).pass(Time::from_ms(3));
    assert_eq!(b.seen()[0].data, Some((Data0, bytes(200))));
    assert_eq!(b.interrupts(1), XFRC);

    b.replies([Reply::Data(Data0, bytes(100))]);
    let config = to(2, ISOCHRONOUS, 200) | ONCE | EPDIR;
    b.start(2, config, DATA0, 1, 200).pass(Time::from_ms(3));
    assert!(!b.seen()[1].is_acknowledged);
    assert_eq!(b.pop(), (packet(2, DATA0, 100), bytes(100)));
    b.pop();
    assert_eq!(b.interrupts(2), XFRC);
}

/// Section 72.15.29 of FRMOR, "frame overrun error", and 72.15.6 of IPXFR,
/// "incomplete periodic transfers still pending, which are scheduled for the
/// current frame": here as the receive FIFO is full.
#[test]
fn a_periodic_transfer_that_misses_its_frame_overruns() {
    let mut b = HostBench::ready(Speed::Full);
    // 16 words, of which five packets of 8 bytes take three each.
    b.set(reg::GRXFSIZ, 16);
    let config = to(2, BULK, 8) | EPDIR;
    b.replies([Data0, Data1, Data0, Data1, Data0].map(|pid| Reply::Data(pid, bytes(8))));
    b.start(1, config, DATA0, 8, 64);
    (0..4).for_each(|_| _ = b.set(channel(1, 0), config | CHENA));
    b.pass(Time::from_us(300));
    b.set(reg::GINTSTS, u32::MAX);
    b.start(2, to(1, INTERRUPT, 8) | EPDIR | ONCE, DATA0, 1, 8).pass(Time::from_ms(3));
    assert_eq!(b.interrupts(2), FRMOR);
    assert_eq!(b.read(reg::GINTSTS) & IPXFR, IPXFR);
}

/// Section 72.16.4 has an IN wait for space for "one maximum-packet-size packet
/// and two status words per packet". Reading the FIFO lets it go on.
#[test]
fn an_in_waits_for_space_in_the_receive_fifo() {
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::GRXFSIZ, 20);
    let config = to(2, BULK, 64) | EPDIR;
    b.replies([Reply::Data(Data0, bytes(64)), Reply::Data(Data1, bytes(64))]);
    b.start(1, config, DATA0, 2, 128).set(channel(1, 0), config | CHENA);
    b.pass(Time::from_us(500));
    assert_eq!(b.seen().len(), 1);
    b.pop();
    b.pass(SOON);
    assert_eq!(b.seen().len(), 2);
}

/// Section 72.15.11, OTG_HNPTXSTS, and 72.15.24: the free words and requests,
/// and the entry at the top with its channel and token. "Each request queue can
/// hold up to 8 entries" (72.7.4).
#[test]
fn the_status_of_the_queues_counts_what_is_in_them() {
    let mut b = HostBench::new(Speed::Full);
    b.plug();
    b.port_reset();
    b.set(reg::HCFG, MHZ_48);
    assert_eq!(b.read(reg::HPTXSTS), 8 << 16 | 64);
    // For an odd frame, while the number of the frame is odd too: of the next
    // two frames none has passed.
    let config = to(1, INTERRUPT, 8) | ONCE;
    b.start(7, config, DATA0, 1, 6).push(7, &[1, 2, 3, 4]);
    assert_eq!(b.read(reg::HPTXSTS), 8 << 16 | 63);
    b.push(7, &[5, 6]);
    assert_eq!(b.read(reg::HPTXSTS), 7 << 27 | 7 << 16 | 62);
    let config = config | EPDIR;
    b.start(6, config, DATA0, 1, 8);
    (0..6).for_each(|_| _ = b.set(channel(6, 0), config | CHENA));
    assert_eq!(b.read(reg::HPTXSTS) >> 16 & 0xFF, 0);
    assert_eq!(b.read(reg::GINTSTS) & PTXFE, 0);
    assert!(b.refused(channel(6, 0), config | CHENA).contains("queue full"));
}

/// Section 72.15.3 of TXFELVL and PTXFELVL: the FIFO is "half empty" or
/// "completely empty".
#[test]
fn nptxfe_and_ptxfe_go_by_their_levels() {
    let mut b = HostBench::new(Speed::Full);
    // The device takes its disconnection for a short reset.
    b.mcu.sim.allow(FindingKind::Protocol);
    for (n, kind, flag, level, half) in
        [(1, BULK, NPTXFE, TXFELVL, 64), (2, INTERRUPT | ONCE, PTXFE, PTXFELVL, 32)]
    {
        b.plug();
        b.port_reset();
        b.set(reg::HCFG, MHZ_48);
        b.start(n, to(1, kind, 1000), DATA0, 1, 1000);
        for (words, by_half, by_all) in
            [(0, flag, flag), (1, flag, 0), (half, flag, 0), (half + 1, 0, 0)]
        {
            while b.b.read(if flag == PTXFE { reg::HPTXSTS } else { reg::HNPTXSTS }) & 0xFFFF
                > 2 * half - words
            {
                b.push(n, &[0; 4]);
            }
            b.set(reg::GAHBCFG, 0);
            assert_eq!(b.read(reg::GINTSTS) & flag, by_half, "{words}");
            b.set(reg::GAHBCFG, level);
            assert_eq!(b.read(reg::GINTSTS) & flag, by_all, "{words}");
        }
        b.set(reg::GAHBCFG, 0).unplug();
    }
}

/// Section 72.15.5: TXFNUM is "nonperiodic Tx FIFO flush in host mode" at 0 and
/// the periodic one at 1, and 10000 is all.
#[test]
fn a_flush_empties_the_fifo_that_it_names() {
    for (which, left) in [(0, [0, 1]), (1, [1, 0]), (0x10, [0, 0])] {
        let mut b = HostBench::ready(Speed::Full);
        b.start(1, to(1, BULK, 64), DATA0, 1, 64).push(1, &[0; 4]);
        b.start(2, to(2, INTERRUPT, 64) | ONCE, DATA0, 1, 64).push(2, &[0; 4]);
        b.set(reg::GRSTCTL, which << 6 | TXFFLSH).pass(Time::from_us(1));
        let free = [reg::HNPTXSTS, reg::HPTXSTS].map(|offset| b.read(offset) & 0xFFFF);
        assert_eq!(free, [128 - left[0], 64 - left[1]], "{which}");
    }
}

/// Sections 72.15.25, 72.15.26 and 72.15.30: OTG_HCINTMSKx is over the flags,
/// and OTG_HAINTMSK over the channels.
#[test]
fn a_channel_requests_the_interrupt_through_its_masks() {
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::GINTMSK, HCINT).set(reg::GAHBCFG, GINTMSK).set(channel(4, HCINTMSK), 0);
    b.start(4, to(2, BULK, 64) | EPDIR, DATA0, 1, 64).pass(SOON);
    assert_eq!(b.interrupts(4), NAK);
    assert_eq!(b.read(reg::HAINT), 0);
    b.set(channel(4, HCINTMSK), NAK);
    assert_eq!(b.read(reg::HAINT), 1 << 4);
    assert!(!b.requests());
    b.set(reg::HAINTMSK, 1 << 4).pass(Time::from_us(1));
    assert_eq!(b.read(reg::GINTSTS) & HCINT, HCINT);
    assert!(b.requests());
    b.set(channel(4, HCINTX), NAK).pass(Time::from_us(1));
    assert!(!b.requests());
}

/// A device that goes takes the requests with it. Its channels can still be
/// halted, as section 72.16.4 asks for on DISCINT.
#[test]
fn the_channels_of_a_device_that_has_gone_can_be_halted() {
    let mut b = HostBench::ready(Speed::Full);
    let config = to(2, INTERRUPT, 64) | EPDIR | ONCE;
    b.start(1, config, DATA0, 1, 64).unplug();
    b.set(channel(1, 0), config | CHENA | CHDIS).pass(Time::from_us(5));
    assert_eq!(b.pop().0, status(Status::Halted, 1, 0));
    assert_eq!(b.interrupts(1), CHH);
}

/// Low speed, which has keep-alives in the place of SOFs.
#[test]
fn a_low_speed_device_gets_its_transactions_at_low_speed() {
    let mut b = HostBench::ready(Speed::Low);
    b.replies([Reply::Ack, Reply::Data(Data1, bytes(8))]);
    b.start(0, to(0, CONTROL, 8) | LSDEV, SETUP, 1, 8).push(0, &GET_DEVICE);
    b.pass(Time::from_us(300));
    assert_eq!(b.interrupts(0), ACK | XFRC);
    b.start(1, to(0, CONTROL, 8) | LSDEV | EPDIR, DATA1, 1, 8).pass(Time::from_us(300));
    assert_eq!(b.pop(), (packet(1, DATA1, 8), bytes(8)));
    // The keep-alives keep the device awake.
    b.pass(Time::from_ms(10));
    assert_eq!(b.log().resumes, 0);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// Section 72.15.28 of MCNT: "00: Reserved. This field yields undefined
/// results." TinyUSB leaves it there.
#[test]
fn a_periodic_channel_without_mcnt_is_a_finding() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.start(1, to(1, INTERRUPT, 8) | EPDIR, DATA0, 1, 8);
    let found = |finding: &Finding| finding.by.contains("MCNT of OTG_HCCHARx at 0");
    assert!(b.mcu.sim.findings().iter().any(found));
}

#[test]
fn what_a_channel_cannot_do_is_a_fault_by_name() {
    let bulk = to(1, BULK, 64);
    for (config, pid, packets, count, why) in [
        (to(1, BULK, 0), DATA0, 1, 0, "without MPSIZ or PKTCNT"),
        (bulk, DATA0, 0, 0, "without MPSIZ or PKTCNT"),
        (bulk, 0b01, 1, 0, "DPID"),
        (bulk, SETUP, 1, 8, "DPID"),
        (bulk, DATA0, 1, 65, "PKTCNT does not fit"),
        (bulk | LSDEV, DATA0, 1, 64, "LSDEV"),
        (to(1, INTERRUPT, 8) | EPDIR | 0b10 << 20, DATA0, 2, 16, "MCNT"),
        (to(1, INTERRUPT, 8) | ONCE, DATA0, 2, 16, "periodic OUT"),
        (bulk | 1 << 16, DATA0, 1, 64, "a reserved bit"),
    ] {
        let mut b = HostBench::ready(Speed::Full);
        b.set(channel(1, HCTSIZ), pid << 29 | size(packets, count));
        let refused = b.refused(channel(1, 0), config | CHENA);
        assert!(refused.contains(why), "{why}: {refused}");
    }
    let mut b = HostBench::ready(Speed::Full);
    assert!(b.refused(reg::FIFO, 0).contains("no OUT"));
    b.start(1, bulk, DATA0, 1, 4).push(1, &[0; 4]);
    assert!(b.refused(2 * reg::FIFO, 0).contains("XFRSIZ"));
    let mut b = HostBench::ready(Speed::Full);
    b.start(1, bulk, DATA0, 1, 64).push(1, &[0; 4]).start(2, bulk, DATA0, 1, 64);
    assert!(b.refused(3 * reg::FIFO, 0).contains("another channel"));
    assert!(b.refused(channel(2, HCTSIZ), 0).contains("is enabled"));
    // OTG_HNPTXFSIZ over the receive FIFO.
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::DIEPTXF0, 64 << 16).set(channel(1, HCTSIZ), size(1, 64));
    assert!(b.refused(channel(1, 0), bulk | CHENA).contains("overlaps"));
}
