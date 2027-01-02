//! The DMA of the OTG_HS as a host, at full speed: RM0456 rev 7 sections
//! 73.15.4 and 73.15.5.

use DataPid::{Data0, Data1};

use super::super::dma::{BUFFER, ON, pattern};
use super::hs::{FULL, ready};
use super::*;

const US: fn(u64) -> Time = Time::from_us;

const IN: u32 = to(2, BULK, 64) | EPDIR;
const OUT: u32 = to(3, BULK, 64);

/// A host with its DMA on and a device at full speed.
fn with_dma() -> HostBench {
    let mut b = ready(Speed::Full, 0, FULL);
    b.set(reg::GAHBCFG, ON);
    b
}

impl HostBench {
    /// Enable channel `n` with its buffer.
    fn go(&mut self, n: u32, config: u32, pid: u32, packets: u32, bytes: u32) -> &mut Self {
        self.set(channel(n, HCDMA), BUFFER).start(n, config, pid, packets, bytes)
    }

    fn is_enabled(&mut self, n: u32) -> bool {
        self.read(channel(n, 0)) & CHENA != 0
    }
}

/// Section 73.15.5, "Bulk and control OUT/SETUP transactions in DMA mode": "The
/// OTG_HS host starts fetching the first packet as soon as the channel is
/// enabled", and "generates a CHH interrupt as soon as the last packet is
/// sent", after which the channel is free.
#[test]
fn an_out_comes_from_memory_and_halts_its_channel() {
    let mut b = with_dma();
    let data = pattern(130);
    b.fill(BUFFER, &data);
    b.replies([Reply::Ack, Reply::Ack, Reply::Ack]).go(2, OUT, DATA1, 3, 130).pass(US(80));
    assert!(b.is_enabled(2));
    assert_eq!(b.interrupts(2) & (CHH | XFRC), 0);
    b.pass(US(200));
    let sent: Vec<_> = b.seen().into_iter().map(|seen| seen.data.unwrap()).collect();
    let expected = [
        (Data1, data[..64].to_vec()),
        (Data0, data[64..128].to_vec()),
        (Data1, data[128..].to_vec()),
    ];
    assert_eq!(sent, expected);
    assert_eq!(b.interrupts(2), ACK | XFRC | CHH);
    assert!(!b.is_enabled(2));
    assert_eq!(b.read(channel(2, HCDMA)), BUFFER + 132);
    assert_eq!(b.read(channel(2, HCTSIZ)), DATA0 << 29);
    assert!(b.mcu.sim.findings().is_empty());
}

/// A SETUP, and the OUT without data of a status stage.
#[test]
fn a_setup_and_an_empty_out_work_with_the_dma() {
    let mut b = with_dma();
    let request = [0x80, 6, 0, 1, 0, 0, 18, 0];
    b.fill(BUFFER, &request);
    b.replies([Reply::Ack]).go(0, to(0, CONTROL, 64), SETUP, 1, 8).pass(US(100));
    assert_eq!(b.seen()[0].pid, TokenPid::Setup);
    assert_eq!(b.seen()[0].data, Some((Data0, request.to_vec())));
    assert_eq!(b.interrupts(0), ACK | XFRC | CHH);
    b.set(channel(0, HCINTX), u32::MAX).replies([Reply::Ack]);
    b.go(0, to(0, CONTROL, 64), DATA1, 1, 0).pass(US(100));
    assert_eq!(b.seen()[1].data, Some((Data1, vec![])));
    assert_eq!(b.interrupts(0), ACK | XFRC | CHH);
    assert_eq!(b.read(channel(0, HCDMA)), BUFFER);
}

/// "Bulk and control IN transactions in DMA mode": the host asks for one packet
/// after the other and "starts writing the received data to the system memory
/// as soon as the last byte is received". A short packet ends the transfer.
#[test]
fn an_in_goes_to_memory_and_halts_its_channel() {
    let mut b = with_dma();
    let data = pattern(69);
    b.replies([Reply::Data(Data0, data[..64].into()), Reply::Data(Data1, data[64..].into())]);
    b.go(3, IN, DATA0, 4, 256).pass(US(300));
    assert_eq!(b.seen().len(), 2);
    assert_eq!(b.bytes(BUFFER, 69), data);
    assert_eq!(b.interrupts(3), ACK | XFRC | CHH);
    assert!(!b.is_enabled(3));
    // What is left, and whole words.
    assert_eq!(b.read(channel(3, HCTSIZ)), DATA0 << 29 | size(2, 256 - 69));
    assert_eq!(b.read(channel(3, HCDMA)), BUFFER + 72);
    assert_eq!(b.read(reg::GRXSTSR), 0);
}

/// "NAK and NYET handling with internal DMA": "The application is not required
/// to service these interrupts, since the core takes care of rewinding the
/// buffer pointers and re-initializing the Channel without application
/// intervention."
#[test]
fn a_nak_has_the_core_try_again_by_itself() {
    let mut b = with_dma();
    let data = pattern(128);
    b.fill(BUFFER, &data).pass(US(1));
    b.replies([Reply::Ack, Reply::Nak, Reply::Nak, Reply::Ack]);
    b.go(2, OUT, DATA0, 2, 128).pass(US(400));
    let sent: Vec<_> = b.seen().into_iter().map(|seen| seen.data.unwrap().0).collect();
    assert_eq!(sent, [Data0, Data1, Data1, Data1]);
    assert_eq!(b.seen()[3].data, Some((Data1, data[64..].to_vec())));
    assert_eq!(b.interrupts(2), ACK | NAK | XFRC | CHH);

    let mut b = with_dma();
    b.replies([Reply::Nak, Reply::Nak, Reply::Data(Data0, vec![7; 3])]);
    b.go(3, IN, DATA0, 1, 64).pass(US(100));
    assert_eq!(b.seen().len(), 3);
    assert_eq!(b.bytes(BUFFER, 3), [7; 3]);
    assert_eq!(b.interrupts(3), ACK | NAK | XFRC | CHH);
}

/// A device that only has NAKs for one channel holds up no other.
#[test]
fn a_channel_with_naks_leaves_the_bus_to_others() {
    let mut b = with_dma();
    b.fill(BUFFER, &[9; 64]);
    b.go(2, OUT, DATA0, 1, 64).pass(US(100));
    b.go(3, to(4, BULK, 64), DATA0, 1, 64).pass(US(200));
    let to: Vec<_> = b.seen().into_iter().map(|seen| seen.to.1).collect();
    let others = to.iter().filter(|&&endpoint| endpoint == 4).count();
    assert!(others >= 1 && to.len() > others + 1, "{to:?}");
}

/// Section 73.14.33 of CHH: "because of any USB transaction error".
#[test]
fn an_error_halts_the_channel_and_says_why() {
    let cases = [
        (Reply::Stall, STALL),
        (Reply::Nothing, TXERR),
        (Reply::Data(Data1, vec![1; 4]), DTERR),
        (Reply::Data(Data0, vec![1; 65]), BBERR),
    ];
    for (reply, flag) in cases {
        let mut b = with_dma();
        b.mcu.sim.allow(FindingKind::Protocol);
        b.replies([reply]).go(3, IN, DATA0, 1, 64).pass(US(200));
        assert_eq!((b.interrupts(3), b.is_enabled(3)), (flag | CHH, false));
        assert_eq!(b.seen().len(), 1);
    }
    for (reply, flag) in [(Reply::Stall, STALL), (Reply::Nothing, TXERR)] {
        let mut b = with_dma();
        b.replies([reply]).go(2, OUT, DATA0, 3, 192).pass(US(200));
        assert_eq!((b.interrupts(2), b.is_enabled(2)), (flag | CHH, false));
        assert_eq!(b.seen().len(), 1);
        // PKTCNT says how many packets have not got there.
        assert_eq!(b.read(channel(2, HCTSIZ)) >> 19 & 0x3FF, 3);
        // Nothing is left for the next transfer.
        b.set(channel(2, HCINTX), u32::MAX).replies([Reply::Ack]);
        b.fill(BUFFER, &[5; 8]);
        b.go(2, OUT, DATA0, 1, 8).pass(US(100));
        assert_eq!(b.seen()[1].data, Some((Data0, vec![5; 8])));
    }
}

/// "Interrupt IN transactions in DMA mode": "generates a CHH interrupt" after
/// the transaction, with a NAK too, so that firmware starts the next.
#[test]
fn a_periodic_channel_halts_after_its_transaction() {
    let (kind, is_odd) = (to(1, INTERRUPT, 8) | ONCE, |frame: u32| frame % 2 == 1);
    for (reply, flags) in [(Reply::Data(Data0, vec![3; 8]), ACK | XFRC), (Reply::Nak, NAK)] {
        let mut b = with_dma();
        let next = (b.read(reg::HFNUM) + 1) & 0x3FFF;
        let odd = if is_odd(next) { ODDFRM } else { 0 };
        b.replies([reply]).go(1, kind | EPDIR | odd, DATA0, 1, 8).pass(Time::from_ms(3));
        assert_eq!((b.interrupts(1), b.is_enabled(1)), (flags | CHH, false));
        assert_eq!((b.seen().len(), u32::from(b.seen()[0].frame)), (1, next));
    }
    // "Interrupt OUT transactions in DMA mode".
    let mut b = with_dma();
    let odd = if is_odd(b.read(reg::HFNUM) + 1) { ODDFRM } else { 0 };
    b.fill(BUFFER, &[4; 8]);
    b.replies([Reply::Ack]).go(1, kind | odd, DATA0, 1, 8).pass(Time::from_ms(2));
    assert_eq!(b.seen()[0].data, Some((Data0, vec![4; 8])));
    assert_eq!(b.interrupts(1), ACK | XFRC | CHH);
}

/// "Halting a channel", section 73.15.5: with the DMA "the application does not
/// need to check for space in the request queue".
#[test]
fn firmware_can_halt_a_channel_of_the_dma() {
    let mut b = with_dma();
    b.go(3, IN, DATA0, 1, 64).pass(US(100));
    assert!(b.is_enabled(3));
    b.set(channel(3, 0), IN | CHENA | CHDIS).pass(US(100));
    assert_eq!((b.interrupts(3), b.is_enabled(3)), (NAK | CHH, false));
    let count = b.seen().len();
    b.pass(US(100));
    assert_eq!(b.seen().len(), count);
    // A device that has gone asks for it too.
    b.set(channel(3, HCINTX), u32::MAX).go(3, IN, DATA0, 1, 64).pass(US(100));
    b.unplug();
    b.set(channel(3, 0), IN | CHENA | CHDIS).pass(US(100));
    assert!(!b.is_enabled(3));
}

/// Section 73.14.33 of AHBERR: "The application can read the corresponding DMA
/// channel address register to get the error address."
#[test]
fn an_address_outside_the_memories_ends_the_transfer() {
    for config in [OUT, IN] {
        let mut b = with_dma();
        b.replies([Reply::Data(Data0, vec![1; 64])]);
        b.set(channel(3, HCDMA), 0x4202_0000).start(3, config, DATA0, 1, 64).pass(US(100));
        assert_eq!(b.interrupts(3) & (AHBERR | CHH), AHBERR | CHH, "{config:#x}");
        assert_eq!(b.read(channel(3, HCDMA)), 0x4202_0000);
        assert!(!b.is_enabled(3));
    }
}

#[test]
fn what_the_dma_of_a_host_cannot_do_is_a_fault() {
    let mut b = with_dma();
    b.set(channel(1, HCTSIZ), size(2, 16));
    let refused = b.refused(channel(1, 0), to(1, INTERRUPT, 8) | EPDIR | ONCE | CHENA);
    assert!(refused.contains("a periodic IN with more packets than MCNT"), "{refused}");
    let mut b = with_dma();
    b.set(reg::DIEPTXF0, 16 << 16 | 128).set(channel(1, HCTSIZ), size(1, 128));
    let refused = b.refused(channel(1, 0), to(1, BULK, 128) | CHENA);
    assert!(refused.contains("too small for a packet"), "{refused}");
}
