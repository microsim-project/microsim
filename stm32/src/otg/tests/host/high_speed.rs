//! The OTG_HS as a host at high speed: RM0456 rev 7 chapter 73.

use DataPid::{Data0, Data1, Data2, MData};
use TokenPid::{In, Out, Ping};

use super::super::dma::{BUFFER, ON, pattern};
use super::super::high_speed::parity;
use super::hs::new;
use super::*;

const US: fn(u64) -> Time = Time::from_us;
const MS: fn(u64) -> Time = Time::from_ms;

/// PSPD of OTG_HPRT.
const PSPD: u32 = 0b11 << 17;
const PTCTL_J: u32 = 0b0001 << 13;

const TO: u32 = to(3, BULK, 512);
const FROM: u32 = to(2, BULK, 512) | EPDIR;

/// A host with a device that is reset and at high speed, where nothing is at
/// work.
fn fast() -> HostBench {
    let mut b = new(Speed::High, 0);
    b.set(reg::GRXFSIZ, 300).set(reg::DIEPTXF0, 256 << 16 | 300);
    b.set(reg::HPTXFSIZ, 468 << 16 | 556);
    b.plug();
    b.port_reset();
    b.pass(US(400)).set(reg::HPRT, PPWR | PCDET | PENCHNG);
    b
}

fn fast_dma() -> HostBench {
    let mut b = fast();
    b.set(reg::GAHBCFG, ON);
    b
}

/// MCNT for `count` transactions in a microframe.
const fn mcnt(count: u32) -> u32 {
    count << 20
}

impl HostBench {
    /// The parity of the next microframe, as ODDFRM has it.
    fn next_parity(&mut self) -> u32 {
        // Not right before it.
        while self.read(reg::HFNUM) >> 16 < 2000 {
            self.pass(US(5));
        }
        if parity(self.read(reg::HFNUM) + 1) == parity(1) { ODDFRM } else { 0 }
    }

    /// The tokens and what data went with them.
    fn sent(&self) -> Vec<(TokenPid, Option<(DataPid, usize)>)> {
        let data = |seen: &Seen| seen.data.as_ref().map(|(pid, data)| (*pid, data.len()));
        self.seen().iter().map(|seen| (seen.pid, data(seen))).collect()
    }
}

/// Section 73.14.30: PSPD is 00 for high speed. Section 73.14.26: "This field
/// increments when a new SOF is transmitted", which is every 125 µs, and by USB
/// 2.0 section 8.4.3.1 eight of them have the same number.
#[test]
fn a_reset_takes_a_capable_device_to_high_speed() {
    let mut b = fast();
    let port = b.read(reg::HPRT);
    assert_eq!(port & (PSPD | PENA | PCSTS), PENA | PCSTS);
    b.set(reg::GINTSTS, SOF).pass(MS(4));
    assert_eq!(b.read(reg::GINTSTS) & SOF, SOF);
    let frames = b.frames(Time::ZERO);
    for pair in frames.windows(2) {
        let span = pair[1].0 - pair[0].0;
        assert!((Time::from_ns(124_997)..=Time::from_ns(125_003)).contains(&span), "{pair:?}");
    }
    let first = frames.iter().position(|&(_, number)| number == 1).unwrap();
    let numbers: Vec<_> = frames[first..first + 16].iter().map(|&(_, number)| number).collect();
    assert_eq!(numbers, [[1; 8], [2; 8]].concat());
    let last = u32::from(frames.last().unwrap().1);
    assert_eq!((b.read(reg::HFNUM) & 0xFFFF) >> 3, last);
    assert!(b.mcu.sim.findings().is_empty());
}

/// Section 73.14.25: FRIVL "specifies the interval between two consecutive
/// micro-SOFs (HS)", in clocks of the PHY, of which 125 µs have 7500 at 60 MHz.
/// TinyUSB clears PHYLPC at high speed only after the reset.
#[test]
fn hfir_has_the_length_of_a_microframe() {
    for bits in [0, PHYLPC] {
        let mut b = new(Speed::High, bits);
        b.plug();
        b.port_reset();
        b.pass(US(400)).set(reg::HFIR, RLDCTRL | 7_497).pass(MS(1));
        let now = b.mcu.now();
        b.pass(MS(1));
        let frames = b.frames(now);
        assert_eq!(frames[4].0 - frames[2].0, Time::from_ns(249_900));
        let left = b.read(reg::HFNUM) >> 16;
        assert!(left <= 7_497);
        b.pass(US(10));
        let passed = (left + 7_497 - (b.read(reg::HFNUM) >> 16)) % 7_497;
        assert!(passed.abs_diff(600) <= 1, "{passed}");
    }
}

/// Section 73.14.24: with FSLSS "the application can make the core enumerate as
/// an FS host, even if the connected device supports HS traffic. Do not make
/// changes to this field after initial programming."
#[test]
fn fslss_keeps_the_bus_at_full_speed() {
    const FSLSS: u32 = 1 << 2;
    let mut b = new(Speed::High, 0);
    b.set(reg::HCFG, FSLSS).plug();
    b.port_reset();
    b.pass(US(400));
    assert_eq!(b.read(reg::HPRT) & (PSPD | PENA), 0b01 << 17 | PENA);
    b.replies([Reply::Ack]).start(1, to(3, BULK, 64), DATA0, 1, 8);
    b.push(1, &[1; 8]).pass(US(50));
    assert_eq!(b.interrupts(1), ACK | XFRC);
    let refused = b.refused(reg::HCFG, 0);
    assert!(refused.contains("FSLSS"), "{refused}");
}

/// A reset at high speed asks the device again.
#[test]
fn a_reset_at_high_speed_comes_back_to_it() {
    let mut b = fast();
    b.pass(MS(1));
    b.port_reset();
    b.pass(US(400));
    assert_eq!(b.read(reg::HPRT) & (PSPD | PENA | PENCHNG | PCDET), PENA | PENCHNG);
    b.set(reg::HPRT, PPWR | PENCHNG).pass(MS(1));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, 0);
    assert_eq!(b.log().resets, 2);
    b.replies([Reply::Ack]).start(1, TO, DATA0, 1, 8).push(1, &[1; 8]).pass(US(10));
    assert_eq!(b.interrupts(1), ACK | XFRC);
}

/// Bulk packets of 512 bytes, one after the other.
#[test]
fn a_bulk_transfer_has_packets_of_512_bytes() {
    let mut b = fast();
    let data = pattern(1024);
    b.next_parity();
    b.replies([Reply::Ack, Reply::Ack]).start(1, TO, DATA0, 2, 1024);
    b.push(1, &data[..512]).push(1, &data[512..]).pass(US(30));
    let sent: Vec<_> = b.seen().into_iter().map(|seen| seen.data.unwrap()).collect();
    assert_eq!(sent, [(Data0, data[..512].to_vec()), (Data1, data[512..].to_vec())]);
    assert_eq!(b.interrupts(1), ACK | XFRC);
    b.replies([Reply::Data(Data1, data[..512].into())]).start(2, FROM, DATA1, 1, 512).pass(US(15));
    assert_eq!(b.pop().1, data[..512]);
    assert!(b.seen()[2].is_acknowledged);
    b.pop();
    assert_eq!(b.interrupts(2), ACK | XFRC);
    assert!(b.mcu.sim.findings().is_empty());
}

/// Nothing that does not fit in the microframe starts in it: a transaction of
/// 512 bytes takes more than 9 µs.
#[test]
fn a_transaction_that_does_not_fit_waits_for_the_next_microframe() {
    let mut b = fast();
    while b.read(reg::HFNUM) >> 16 > 400 {
        b.pass(US(1));
    }
    let count = b.frames(Time::ZERO).len();
    b.replies([Reply::Ack]).start(1, TO, DATA0, 1, 512).push(1, &[0; 512]);
    while b.seen().is_empty() {
        b.pass(US(1));
    }
    assert_eq!(b.frames(Time::ZERO).len(), count + 1);
    assert_ne!(b.read(reg::HPRT) & PENA, 0);
}

/// Section 73.14.33 of NYET, and section 73.15.5: with a NYET, as with a NAK,
/// the host "drops all posted or fetched OUT requests (from the request queue),
/// and flushes the corresponding data". PKTCNT says what has got there.
#[test]
fn a_nyet_stops_a_transfer_without_the_dma() {
    let mut b = fast();
    b.next_parity();
    b.replies([Reply::Nyet]).start(1, TO, DATA0, 2, 1024);
    b.push(1, &[1; 512]).push(1, &[2; 512]).pass(US(40));
    assert_eq!(b.sent(), [(Out, Some((Data0, 512)))]);
    assert_eq!(b.interrupts(1), NYET);
    assert_eq!(b.read(channel(1, HCTSIZ)), DATA1 << 29 | size(1, 0));
    assert_eq!(b.read(reg::HNPTXSTS) & 0xFF_FFFF, 0x0008_0100);
    b.set(channel(1, 0), TO | CHENA | CHDIS).pass(US(5));
    assert_eq!(b.interrupts(1), NYET | CHH);
    // With the last packet the transfer is complete.
    b.set(channel(1, HCINTX), u32::MAX).replies([Reply::Nyet]);
    b.start(1, TO, DATA1, 1, 512).push(1, &[2; 512]).pass(US(15));
    assert_eq!(b.interrupts(1), NYET | XFRC);
}

/// "The application can send a ping token either by setting the DOPING bit in
/// OTG_HCTSIZx before enabling the channel or by just writing the OTG_HCTSIZx
/// register with the DOPING bit set when the channel is already enabled. [...]
/// The application can continue the data transaction only after receiving an
/// ACK from the OUT endpoint for the requested ping."
#[test]
fn firmware_sends_a_ping_with_dopng() {
    let mut b = fast();
    b.next_parity();
    let transfer = DATA0 << 29 | size(1, 512);
    b.replies([Reply::Nak]).set(channel(1, HCTSIZ), DOPNG | transfer);
    b.set(channel(1, 0), TO | CHENA).pass(US(5));
    assert_eq!((b.sent(), b.interrupts(1)), (vec![(Ping, None)], NAK));
    assert_eq!(b.read(channel(1, HCTSIZ)), DOPNG | transfer);
    b.set(channel(1, HCINTX), u32::MAX).replies([Reply::Ack]);
    b.set(channel(1, HCTSIZ), DOPNG | transfer).pass(US(5));
    assert_eq!((b.sent().len(), b.interrupts(1)), (2, ACK));
    // The host has cleared it, and TinyUSB does too.
    assert_eq!(b.read(channel(1, HCTSIZ)), transfer);
    b.set(channel(1, HCTSIZ), transfer).set(channel(1, 0), TO | CHENA);
    b.set(channel(1, HCINTX), u32::MAX).replies([Reply::Ack]);
    b.push(1, &[3; 512]).pass(US(15));
    assert_eq!(b.sent()[2..], [(Out, Some((Data0, 512)))]);
    assert_eq!(b.interrupts(1), ACK | XFRC);
}

/// A PING before a packet without data, which the next write of CHENA asks for.
#[test]
fn an_empty_out_follows_its_ping() {
    let mut b = fast();
    b.next_parity();
    let control = to(0, CONTROL, 64);
    b.replies([Reply::Ack, Reply::Ack]).set(channel(1, HCTSIZ), DOPNG | DATA1 << 29 | size(1, 0));
    b.set(channel(1, 0), control | CHENA).pass(US(5));
    assert_eq!(b.sent(), [(Ping, None)]);
    b.set(channel(1, 0), control | CHENA).pass(US(5));
    assert_eq!(b.sent()[1..], [(Out, Some((Data1, 0)))]);
    assert_eq!(b.interrupts(1), ACK | XFRC);
}

/// A PING that fails or gets a STALL says so like an OUT.
#[test]
fn a_ping_without_an_answer_is_an_error() {
    for (reply, flag) in [(Reply::Nothing, TXERR), (Reply::Stall, STALL)] {
        let mut b = fast();
        b.replies([reply]).set(channel(1, HCTSIZ), DOPNG | size(1, 512));
        b.set(channel(1, 0), TO | CHENA).pass(US(10));
        assert_eq!(b.interrupts(1), flag);
    }
}

/// "NAK and NYET handling with internal DMA", section 73.15.5: "The core
/// automatically issues a ping token. When the device returns an ACK, the core
/// continues with the transfer."
#[test]
fn the_dma_sends_the_pings_itself() {
    let mut b = fast_dma();
    b.next_parity();
    let data = pattern(1536);
    b.fill(BUFFER, &data);
    b.replies([Reply::Nyet, Reply::Nak, Reply::Ack, Reply::Nak, Reply::Ack, Reply::Ack]);
    b.replies([Reply::Nyet]).set(channel(1, HCDMA), BUFFER);
    b.start(1, TO, DATA0, 3, 1536).pass(US(70));
    let expected = [
        (Out, Some((Data0, 512))),
        (Ping, None),
        (Ping, None),
        (Out, Some((Data1, 512))),
        (Ping, None),
        (Out, Some((Data1, 512))),
        (Out, Some((Data0, 512))),
    ];
    assert_eq!(b.sent(), expected);
    let taken = [0, 5, 6].map(|n: usize| b.seen()[n].data.clone().unwrap().1).concat();
    assert_eq!(taken, data);
    assert_eq!(b.interrupts(1), ACK | NAK | NYET | XFRC | CHH);
    // "The OTG_HS host automatically sets the DOPING bit in OTG_HCTSIZx."
    assert_eq!(b.read(channel(1, HCTSIZ)) & DOPNG, DOPNG);
}

/// TinyUSB starts its next transfer with DOPNG then, with the DMA too.
#[test]
fn a_transfer_of_the_dma_can_start_with_a_ping() {
    for bytes in [0, 512] {
        let mut b = fast_dma();
        b.next_parity();
        b.fill(BUFFER, &pattern(512)).pass(US(1));
        b.replies([Reply::Nak, Reply::Ack, Reply::Ack]).set(channel(1, HCDMA), BUFFER);
        b.set(channel(1, HCTSIZ), DOPNG | DATA1 << 29 | size(1, bytes));
        b.set(channel(1, 0), TO | CHENA).pass(US(30));
        let data = (Out, Some((Data1, bytes as usize)));
        assert_eq!(b.sent(), [(Ping, None), (Ping, None), data]);
        assert_eq!(b.interrupts(1), ACK | NAK | XFRC | CHH);
    }
}

/// A SETUP that gets a NAK, which a device may not send, has no PING.
#[test]
fn a_setup_has_no_ping() {
    let mut b = fast_dma();
    b.next_parity();
    b.replies([Reply::Ack]).set(channel(0, HCDMA), BUFFER);
    b.start(0, to(0, CONTROL, 64), SETUP, 1, 8).pass(US(10));
    assert_eq!(b.sent(), [(TokenPid::Setup, Some((Data0, 8)))]);
    assert_eq!(b.interrupts(0), ACK | XFRC | CHH);
    let value = DOPNG | SETUP << 29 | size(1, 8);
    let refused = b.set(channel(0, HCTSIZ), value).b.refused(channel(0, 0), 64 | CHENA);
    assert!(refused.contains("DOPNG"), "{refused}");
}

/// Section 73.14.31 of MCNT: "the number of transactions that must be executed
/// per frame for this periodic endpoint". The PIDs are those of USB 2.0 figure
/// 5-12, of which the application programs the first.
#[test]
fn isochronous_data_goes_in_up_to_three_packets_of_a_microframe() {
    for (count, pid, pids) in
        [(1, DATA0, &[Data0][..]), (2, MDATA, &[MData, Data1]), (3, MDATA, &[MData, MData, Data2])]
    {
        for has_dma in [false, true] {
            let mut b = if has_dma { fast_dma() } else { fast() };
            let bytes = 512 * count - 100;
            let data = pattern(bytes as usize);
            let odd = b.next_parity();
            b.fill(BUFFER, &data);
            b.replies([Reply::Nothing, Reply::Nothing, Reply::Nothing]);
            b.set(channel(1, HCDMA), BUFFER);
            let config = to(1, ISOCHRONOUS, 512) | mcnt(count) | odd;
            b.start(1, config, pid, count, bytes);
            if !has_dma {
                for packet in data.chunks(512) {
                    b.push(1, packet);
                }
            }
            let before = b.frames(Time::ZERO).len();
            while b.frames(Time::ZERO).len() < before + 2 {
                b.pass(US(5));
            }
            let seen = b.seen();
            let (got, parts): (Vec<_>, Vec<_>) =
                seen.into_iter().map(|seen| seen.data.unwrap()).unzip();
            assert_eq!(got, pids);
            assert!(parts.concat() == data);
            assert_eq!(b.interrupts(1), XFRC | if has_dma { CHH } else { 0 });
            assert!(b.mcu.sim.findings().is_empty());
        }
    }
}

/// USB 2.0 figure 5-11: the PID of an IN says how many more packets the device
/// has in the microframe. DATA0 is the last.
#[test]
fn isochronous_data_comes_in_up_to_three_packets_of_a_microframe() {
    let data = pattern(3 * 512);
    let part = |pid, n: usize| Reply::Data(pid, data[512 * n..][..512].to_vec());
    for (replies, count) in [
        (vec![part(Data0, 0)], 1),
        (vec![part(Data1, 0), part(Data0, 1)], 2),
        (vec![part(Data2, 0), part(Data1, 1), part(Data0, 2)], 3),
    ] {
        let mut b = fast_dma();
        b.set(channel(1, HCDMA), BUFFER).replies(replies);
        let odd = b.next_parity();
        let config = to(1, ISOCHRONOUS, 512) | EPDIR | mcnt(3) | odd;
        b.start(1, config, DATA0, 3, 3 * 512).pass(US(400));
        assert_eq!(b.sent(), vec![(In, None); count]);
        assert_eq!(b.bytes(BUFFER, 512 * count), data[..512 * count]);
        assert_eq!(b.interrupts(1), XFRC | CHH);
        assert!(b.mcu.sim.findings().is_empty());
    }
}

/// Without the DMA each write of CHENA is a request.
#[test]
fn each_write_of_chena_asks_for_a_packet_of_the_microframe() {
    let mut b = fast();
    let odd = b.next_parity();
    let config = to(1, INTERRUPT, 64) | EPDIR | mcnt(2) | odd;
    b.replies([Reply::Data(Data0, vec![1; 64]), Reply::Data(Data1, vec![2; 64])]);
    b.start(1, config, DATA0, 2, 128).set(channel(1, 0), config | CHENA).pass(US(130));
    assert_eq!(b.sent().len(), 2);
    assert_eq!((b.pop().1, b.pop().1), (vec![1; 64], vec![2; 64]));
    b.pop();
    assert_eq!(b.interrupts(1), ACK | XFRC);
}

/// "In high-bandwidth transfers, the OTG_HS host writes consecutive writes up
/// to MC times". The toggles of an interrupt endpoint go on.
#[test]
fn an_interrupt_endpoint_can_have_more_than_one_packet_in_a_microframe() {
    let mut b = fast_dma();
    let odd = b.next_parity();
    let data = pattern(1100);
    b.replies([Reply::Data(Data0, data[..1024].into()), Reply::Data(Data1, data[1024..].into())]);
    b.set(channel(1, HCDMA), BUFFER);
    b.start(1, to(1, INTERRUPT, 1024) | EPDIR | mcnt(3) | odd, DATA0, 3, 3072).pass(US(250));
    assert_eq!(b.sent().len(), 2);
    assert_eq!(b.bytes(BUFFER, 1100), data);
    assert_eq!(b.interrupts(1), ACK | XFRC | CHH);
}

/// USB 2.0 section 8.5.1: NYET and PING are of bulk and control endpoints.
#[test]
fn a_nyet_to_interrupt_data_is_a_finding() {
    let mut b = fast();
    b.mcu.sim.allow(FindingKind::Protocol);
    let odd = b.next_parity();
    b.replies([Reply::Nyet]).start(1, to(1, INTERRUPT, 8) | mcnt(1) | odd, DATA0, 1, 8);
    b.push(1, &[1; 8]).pass(US(130));
    assert_eq!(b.interrupts(1), TXERR);
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// A device with more in a microframe than PKTCNT asks for.
#[test]
fn more_isochronous_data_than_asked_for_is_a_finding() {
    let mut b = fast();
    b.mcu.sim.allow(FindingKind::Protocol);
    let odd = b.next_parity();
    b.replies([Reply::Data(Data1, vec![1; 64])]);
    b.start(1, to(1, ISOCHRONOUS, 64) | EPDIR | mcnt(1) | odd, DATA0, 1, 64).pass(US(130));
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// Section 73.15.5, with USB 2.0 section 7.1.7.3: the host finds a device gone
/// by the voltage of the end of its SOF.
#[test]
fn a_device_that_leaves_sets_discint() {
    let mut b = fast();
    b.set(reg::GINTSTS, DISCINT).pass(MS(1));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, 0);
    b.device.leave(&mut b.b.mcu.sim);
    b.pass(US(130));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, DISCINT);
    assert_eq!(b.read(reg::HPRT) & (PCSTS | PENA | PENCHNG), PENCHNG);
}

/// Section 73.14.30 of PSUSP and PRES: the bus goes back to full speed as it is
/// suspended, and to high speed with the end of the resume (USB 2.0 sections
/// 7.1.7.6 and 7.1.7.7).
#[test]
fn the_host_suspends_and_resumes_a_bus_at_high_speed() {
    // How long the bus is suspended for. The host ends a short suspend once
    // both ends have seen it.
    for span in [1, 10] {
        let mut b = fast();
        b.set(reg::HPRT, PPWR | PSUSP).pass(MS(span));
        let count = b.frames(Time::ZERO).len();
        assert_eq!(b.read(reg::HPRT) & (PSUSP | PENA | PCSTS), PSUSP | PENA | PCSTS);
        if span == 10 {
            // J of the device's pull-up.
            assert_eq!(b.read(reg::HPRT) >> 10 & 0b11, 0b01);
        }
        b.set(reg::HPRT, PPWR | PRES).pass(MS(25));
        assert_eq!(b.read(reg::HPRT) & (PSUSP | PRES), PRES);
        b.set(reg::HPRT, PPWR).pass(US(150));
        assert_eq!(b.log().resumes, 1);
        assert!(b.frames(Time::ZERO).len() > count);
        assert_eq!(b.read(reg::HPRT) & (PSPD | PENA | PRES), PENA);
        b.replies([Reply::Ack]).start(1, TO, DATA0, 1, 8).push(1, &[1; 8]).pass(US(130));
        assert_eq!(b.interrupts(1), ACK | XFRC);
        assert_eq!(b.read(reg::GINTSTS) & DISCINT, 0);
        assert!(b.mcu.sim.findings().is_empty());
    }
}

/// Section 73.14.6 of WKUPINT. The device wakes the suspended bus with K.
#[test]
fn a_device_wakes_the_host_from_a_suspend_at_high_speed() {
    let mut b = fast();
    b.set(reg::HPRT, PPWR | PSUSP).pass(MS(10));
    b.set(reg::PCGCCTL, 1).pass(MS(1)).set(reg::PCGCCTL, 0);
    let drivers = b.wake_drive();
    b.pass(MS(2));
    assert_eq!(b.read(reg::GINTSTS) & WKUPINT, WKUPINT);
    assert_eq!(b.read(reg::HPRT) & (PRES | PSUSP), PRES);
    b.wake_release(drivers);
    b.pass(MS(20)).set(reg::HPRT, PPWR).pass(MS(1));
    let count = b.frames(Time::ZERO).len();
    b.pass(MS(1));
    assert_eq!(b.frames(Time::ZERO).len(), count + 8);
}

#[test]
fn a_device_that_leaves_a_suspended_bus_sets_discint() {
    let mut b = fast();
    b.set(reg::GINTSTS, DISCINT).set(reg::HPRT, PPWR | PSUSP).pass(MS(10));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, 0);
    let pull_up = b.device.pull_up;
    b.b.mcu.sim.drive(pull_up, Drive::HighZ);
    // TDDIS, and before the device takes the silence for a reset.
    b.pass(Time::from_ns(2_300));
    assert_eq!(b.read(reg::GINTSTS) & DISCINT, DISCINT);
    assert_eq!(b.read(reg::HPRT) & PCSTS, 0);
}

/// With its clock the PHY loses track of what the bus does.
#[test]
fn stopping_the_phys_clock_before_the_bus_is_suspended_is_a_fault() {
    let mut b = fast();
    b.set(reg::HPRT, PPWR | PSUSP).pass(MS(1));
    let refused = b.refused(reg::PCGCCTL, 1);
    assert!(refused.contains("less than 4 ms"), "{refused}");
}

/// Section 73.14.30 of PTCTL: "the corresponding pattern is signaled on the
/// port". USB 2.0 section 7.1.20 has the modes.
#[test]
fn ptctl_puts_the_port_in_a_test_mode() {
    let volts = |b: &HostBench| {
        let gnd = b.mcu.rails.gnd;
        ["PA12", "PA11"].map(|pad| {
            let volts = b.mcu.sim.voltage(b.mcu.pad(pad).unwrap(), gnd).unwrap();
            (volts * 10.0).round() as i32
        })
    };
    for (test, expected) in [(1, [4, 0]), (2, [0, 4]), (3, [0, 0])] {
        let mut b = fast();
        // The device takes the pattern for a packet.
        b.mcu.sim.allow(FindingKind::Protocol);
        b.set(reg::HPRT, PPWR | (test * PTCTL_J)).pass(MS(1));
        let count = b.frames(Time::ZERO).len();
        assert_eq!(volts(&b), expected, "{test}");
        b.pass(MS(5));
        assert_eq!(b.read(reg::HPRT) >> 13 & 0xF, test);
        assert_eq!(b.frames(Time::ZERO).len(), count);
        // Power ends it.
        b.set(reg::HPRT, 0).pass(US(10));
        assert_eq!(b.read(reg::HPRT) >> 13 & 0xF, 0);
    }
    // Test_Packet, whose packets hold the lines.
    let mut b = fast();
    b.set(reg::HPRT, PPWR | (4 * PTCTL_J)).pass(US(200));
    let levels: Vec<_> = (0..50).map(|_| volts(b.pass(Time::from_ns(37)))).collect();
    assert!(levels.contains(&[4, 0]) && levels.contains(&[0, 4]));
}

#[test]
fn a_wrong_test_mode_is_a_fault() {
    let refused = fast().refused(reg::HPRT, PPWR | (5 * PTCTL_J));
    assert!(refused.contains("Test_Force_Enable"), "{refused}");
    let refused = new(Speed::High, 0).refused(reg::HPRT, PPWR | PTCTL_J);
    assert!(refused.contains("not at high speed"), "{refused}");
    let mut b = fast();
    let refused = b.set(reg::HPRT, PPWR | PTCTL_J).b.refused(reg::HPRT, PPWR);
    assert!(refused.contains("left with PPWR set"), "{refused}");
}

/// What a channel cannot do at high speed.
#[test]
fn a_channel_that_does_not_fit_high_speed_is_a_fault() {
    let isochronous = to(1, ISOCHRONOUS, 64);
    for (config, value, why) in [
        (TO | LSDEV, size(1, 8), "LSDEV"),
        // MDATA for one packet, and DATA0 for two.
        (isochronous | mcnt(1), MDATA << 29 | size(1, 8), "a DPID"),
        (isochronous | mcnt(2), DATA0 << 29 | size(2, 128), "a DPID"),
        (isochronous | mcnt(1), MDATA << 29 | size(2, 128), "than MCNT"),
        (isochronous | EPDIR | mcnt(1), size(2, 128), "than MCNT"),
        (TO, DATA2 << 29 | size(1, 8), "a DPID"),
        (FROM, DOPNG | size(1, 512), "DOPNG"),
    ] {
        let mut b = fast();
        b.set(channel(1, HCTSIZ), value);
        let refused = b.refused(channel(1, 0), config | CHENA);
        assert!(refused.contains(why), "{refused}");
    }
    let refused = fast().refused(channel(1, HCSPLT), 1 << 31);
    assert!(refused.contains("split"), "{refused}");
    // Another PING before the answer to the first.
    let mut b = fast();
    let ping = DOPNG | size(1, 8);
    b.set(channel(1, HCTSIZ), ping).set(channel(1, 0), TO | CHENA);
    let refused = b.refused(channel(1, HCTSIZ), ping);
    assert!(refused.contains("still at work"), "{refused}");
}
