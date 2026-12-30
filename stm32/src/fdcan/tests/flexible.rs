//! Tests of CAN FD: RM0456 rev 7 sections 70.3.4, 70.3.8 to 70.3.10, 70.4.3,
//! 70.4.6, 70.4.13 and 70.4.14.
//!
//! The data phase runs at 1 Mbit/s, sampled 750 ns into its bits.

use super::*;

/// 4 time quanta of 250 ns to a bit, which is sampled after 3.
const DBTP: u32 = 1 << 8;

const FD: u32 = FDOE | BRSE;

const FLEXIBLE: Flexible = Flexible {
    data: BitTiming { prescaler: 1, before_sample: 6, after_sample: 3, jump_width: 3 },
    crc: CrcField::Iso,
    has_exceptions: true,
    compensation: None,
};

/// [`bench`] with CAN FD at both ends, and `cccr` in FDCAN_CCCR.
fn bench_fd(cccr: u32) -> Bench {
    bench_with(cccr, Time::from_ns(200), FLEXIBLE)
}

fn bench_with(cccr: u32, delay: Time, flexible: Flexible) -> Bench {
    let mut b = ready(connected(delay, Some(flexible)));
    b.set(reg::CCCR, INIT | CCE | cccr).set(reg::DBTP, DBTP);
    b
}

fn fd(id: u16, data: &[u8]) -> Frame {
    Frame::flexible(Id::Standard(id), data)
}

/// The words of `bytes` in the message RAM.
fn words(bytes: &[u8]) -> Vec<u32> {
    let word = |chunk: &[u8]| {
        let mut data = [0; 4];
        data[..chunk.len()].copy_from_slice(chunk);
        u32::from_le_bytes(data)
    };
    bytes.chunks(4).map(word).collect()
}

const DATA: [u8; 64] = {
    let mut data = [0; 64];
    let mut n = 0;
    while n < 64 {
        data[n] = (n * 7 % 256) as u8;
        n += 1;
    }
    data
};

/// Tables 719, 720 and 724: a Tx buffer with FDF is a frame of CAN FD with
/// FDOE, and switches its bit rate with BRS and BRSE.
#[test]
fn a_tx_buffer_goes_out_as_a_flexible_frame() {
    for (cccr, format) in [(0, CrcField::Iso), (NISO, CrcField::Bosch)] {
        let flexible = Flexible { crc: format, ..FLEXIBLE };
        for length in [0, 1, 8, 12, 16, 20, 24, 32, 48, 64] {
            let mut b = bench_with(FD | cccr, Time::from_ns(200), flexible);
            let frame = fd(0x123, &DATA[..length]).with_rate_switch();
            b.fill(0, &frame, EFC | 0x5A << 24).start(FD | cccr).set(reg::TXBAR, 1).pass(1600);
            assert_eq!(b.received(), [frame], "{length}");
            // Table 726: EDL and BRS in the Tx event.
            let code = u32::from(frame.code()) << 16;
            assert_eq!(b.peek(EVENTS + 4), 0x5A << 24 | 0b01_11 << 20 | code);
        }
    }
    let data = fd(0x123, &DATA[..8]);
    let fast = data.with_rate_switch();
    let classic = std(0x123, &DATA[..8]);
    for (cccr, frame, expected) in [
        (0, fast, classic),
        (BRSE, fast, classic),
        (FDOE, classic, classic),
        (FDOE, data, data),
        (FDOE, fast, data),
        (FD, classic, classic),
        (FD, data, data),
        (FD, fast, fast),
        // ESI of the buffer.
        (FD, data.with_passive_sender(), data.with_passive_sender()),
    ] {
        let mut b = bench_fd(cccr);
        b.fill(0, &frame, EFC).start(cccr).set(reg::TXBAR, 1).pass(400);
        assert_eq!(b.received(), [expected], "{cccr:#x} {frame:?}");
        let bits = u32::from(expected.is_flexible()) << 1 | u32::from(expected.switches_rate());
        assert_eq!(b.peek(EVENTS + 4) >> 20 & 0b11, bits);
    }
    // Note 2 of table 724: "When RTR = 1, the FDCAN transmits a remote frame".
    let remote = Frame::remote(Id::Standard(1), 3);
    let mut b = bench_fd(FD);
    b.fill(0, &remote, 0b11 << 20).start(FD).set(reg::TXBAR, 1).pass(400);
    assert_eq!(b.received(), [remote]);
}

/// Table 722: ESI, FDF and BRS in the element of an Rx FIFO, and its data of up
/// to 64 bytes.
#[test]
fn a_flexible_frame_is_stored_in_the_rx_fifo() {
    let mut b = bench_fd(FDOE);
    let frames = [
        fd(0x123, &DATA).with_rate_switch(),
        fd(0x124, &DATA[..12]).with_passive_sender(),
        std(0x125, &DATA[..8]),
    ];
    b.start(FDOE);
    frames.iter().for_each(|&frame| _ = b.send(frame));
    b.pass(2500);
    for (index, frame) in (0..).zip(frames) {
        let at = FIFO_0 + SIZE_OF_ELEMENT * index;
        let esi = u32::from(frame.is_sender_passive()) << 31;
        assert_eq!(b.peek(at), esi | (0x123 + index) << 18);
        let format = u32::from(frame.is_flexible()) << 21 | u32::from(frame.switches_rate()) << 20;
        assert_eq!(b.peek(at + 4), 1 << 31 | format | u32::from(frame.code()) << 16);
        let expected = words(frame.bytes());
        let stored: Vec<u32> =
            (0..expected.len() as u32).map(|word| b.peek(at + 8 + 4 * word)).collect();
        assert_eq!(stored, expected);
    }
    assert_eq!(b.get(reg::ECR), 0);
}

/// Section 70.4.13: REDL, RBRS and RESI of the last frame of CAN FD, "set
/// independent of acceptance filtering" and "cleared on read", and DLEC, which
/// is "cleared when a FDCAN format frame with its BRS flag set has been
/// transferred".
#[test]
fn psr_tells_of_the_last_flexible_frame() {
    let mut b = bench_fd(FD);
    // All are rejected.
    b.set(reg::RXGFC, 0b1010 << 2).start(FD);
    let idle = IDLE << 3;
    let none = 7 << 8 | 7;
    let slow = fd(1, &[1]);
    for (frame, psr) in [
        (std(1, &[1]), 7 << 8),
        (slow, REDL | 7 << 8),
        (slow.with_passive_sender(), REDL | RESI | 7 << 8),
        (slow.with_rate_switch(), REDL | RBRS | 7),
        (slow.with_rate_switch().with_passive_sender(), REDL | RBRS | RESI | 7),
    ] {
        b.send(frame).pass(300);
        assert_eq!(b.get(reg::PSR), idle | psr, "{frame:?}");
        assert_eq!(b.get(reg::PSR), idle | none);
    }
    // One that it sends does not count as received.
    b.fill(0, &slow.with_rate_switch(), 0).set(reg::TXBAR, 1).pass(300);
    assert_eq!(b.get(reg::PSR), idle | 7);
    assert_eq!(b.get(reg::IR) & (PEA | PED), 0);
}

/// Section 70.3.4: "In loop-back mode, the FDCAN treats its own transmitted
/// messages as received messages".
#[test]
fn loop_back_receives_a_flexible_frame() {
    let mut b = bench_fd(FD);
    let modes = FD | TEST | MON;
    let frame = fd(0x123, &DATA);
    b.set(reg::CCCR, INIT | CCE | modes).set(reg::TEST, LBCK);
    b.fill(0, &frame.with_rate_switch(), 0).start(modes).set(reg::TXBAR, 1).pass(1600);
    assert_eq!(b.get(reg::PSR), REDL | RBRS | IDLE << 3 | 7);
    let stored: Vec<u32> = (0..18).map(|word| b.peek(FIFO_0 + 4 * word)).collect();
    assert_eq!(stored[..2], [0x123 << 18, 1 << 31 | 0b11 << 20 | 15 << 16]);
    assert_eq!(stored[2..], words(&DATA));
    // One without data from an error passive node.
    let mut b = bench_fd(FD);
    b.station.lock().unwrap().mode.silent = true;
    b.fill(0, &fd(0x123, &[]), 0).start(FD).set(reg::TXBAR, 1).pass(4000);
    assert_eq!(b.get(reg::ECR) & 0xFF, 128);
    b.set(reg::TXBCR, 1).pass(200).set(reg::CCCR, INIT).set(reg::CCCR, INIT | CCE);
    b.set(reg::CCCR, INIT | CCE | modes).set(reg::TEST, LBCK).start(modes).get(reg::PSR);
    b.set(reg::TXBAR, 1).pass(200);
    assert_eq!(b.get(reg::PSR) & (REDL | RBRS | RESI), REDL | RESI);
    assert_eq!(b.element(FIFO_0, 0)[..2], [1 << 31 | 0x123 << 18, 1 << 31 | 1 << 21]);
}

/// Section 70.4.13: with BRS, "the next CAN event (error or valid frame) is
/// shown in DLEC[2:0] instead of LEC[2:0]". Section 70.4.15: PED is for the
/// data phase, and PEA for the arbitration phase.
#[test]
fn an_error_in_the_data_phase_is_in_dlec() {
    for (frame, flag, psr) in [
        (fd(0x155, &[0x55; 32]), PEA, 7 << 8 | 4),
        (fd(0x155, &[0x55; 32]).with_rate_switch(), PED, 4 << 8 | 7),
    ] {
        let mut b = bench_fd(FD);
        b.fill(0, &frame, 0).start(FD).set(reg::TXBAR, 1).pass(60).hold(4).pass(10);
        assert_eq!(b.get(reg::IR) & (PEA | PED), flag);
        assert_eq!(b.get(reg::PSR) & 0x707, psr);
        // It goes out again.
        b.pass(1000);
        assert_eq!(b.received(), [frame]);
    }
    // INIT ends the data phase too.
    let mut b = bench_fd(FD);
    b.fill(0, &fd(0x155, &[0x55; 32]).with_rate_switch(), 0).start(FD).set(reg::TXBAR, 1);
    b.pass(60).set(reg::CCCR, FD | INIT).set(reg::TXBCR, 1).pass(20).start(FD);
    b.send(fd(0, &[])).pass(16).hold(14).pass(20);
    assert_eq!(b.get(reg::IR) & (PEA | PED), PEA);
    // Before BRS it is LEC.
    let mut b = bench_fd(FD);
    b.start(FD).send(fd(0, &[]).with_rate_switch()).pass(16).hold(14).pass(20);
    assert_eq!((b.get(reg::PSR) & 0x707, b.get(reg::IR) & (PEA | PED)), (7 << 8 | 1, PEA));
}

/// Section 70.3.4: "With FDOE = 0, received frames are interpreted as classic
/// CAN frames, which leads to the transmission of an error frame when receiving
/// a CAN FD frame."
#[test]
fn without_fdoe_a_flexible_frame_is_an_error() {
    let mut b = bench_fd(0);
    b.start(0).send(fd(0x123, &DATA[..8]).with_rate_switch()).pass(300);
    assert_ne!(b.get(reg::IR) & PEA, 0);
    assert_eq!((b.get(reg::RXF0S), b.received().len()), (0, 0));
}

/// Section 70.3.4: a recessive res sets PXE and has the node wait for the bus
/// to be idle, or with PXHD is a form error.
#[test]
fn a_recessive_res_is_a_protocol_exception() {
    // SOF, 0x123, r1, IDE, FDF and res, and then a bit of each in turn.
    let bits = "0 00100100011 0 0 1 1 0101010101".replace(' ', "");
    let heard = |pxhd: u32| {
        let mut b = bench_fd(FD | pxhd);
        b.station.lock().unwrap().mode.silent = true;
        b.start(FD | pxhd);
        let from = b.mcu.now() + Time::from_us(2);
        for (n, bit) in (0..).zip(bits.chars()) {
            let drive = if bit == '0' { Drive::Low } else { Drive::HighZ };
            b.mcu.sim.driver_schedule(b.driver, drive, from + Time::from_us(2 * n));
        }
        b.pass(2 * 18);
        b
    };
    let mut b = heard(0);
    assert_eq!(b.get(reg::PSR), PXE | SYNCHRONIZING << 3 | 7 << 8 | 7);
    assert_eq!(b.get(reg::PSR), SYNCHRONIZING << 3 | 7 << 8 | 7);
    assert_eq!((b.get(reg::IR), b.get(reg::ECR)), (0, 0));
    b.pass(50);
    assert_eq!(b.get(reg::PSR), IDLE << 3 | 7 << 8 | 7);
    // PXE stays until it is read, and not until the next frame.
    let mut b = heard(0);
    b.station.lock().unwrap().mode.silent = false;
    b.pass(50).send(fd(1, &[])).pass(200);
    assert_eq!(b.get(reg::PSR), PXE | REDL | IDLE << 3 | 7 << 8);
    let mut b = heard(PXHD);
    assert_eq!((b.get(reg::PSR) & (PXE | 0b111), b.get(reg::IR)), (2, PEA));
    assert_ne!(b.get(reg::ECR), 0);
}

/// Section 70.3.4: with TDC, bits are compared at the measured delay plus TDCO,
/// in whole periods of the time quanta clock, which TDCV shows until INIT is
/// set. TDCF is its least value.
#[test]
fn tdc_compensates_the_delay_of_the_transceiver() {
    let frame = fd(0x123, &DATA).with_rate_switch();
    let sent = |tdc: u32, tdcr: u32| {
        let mut b = bench_with(FD, Time::from_ns(900), FLEXIBLE);
        b.set(reg::DBTP, tdc | DBTP).set(reg::TDCR, tdcr);
        b.fill(0, &frame, 0).start(FD).set(reg::TXBAR, 1).pass(900);
        b
    };
    let mut b = sent(0, 0);
    assert_eq!((b.received(), b.get(reg::PSR) >> 16), (vec![], 0));
    assert_ne!(b.get(reg::IR) & PED, 0);
    // 900 ns are 3 whole periods of 250 ns.
    for (tdcr, position) in [(2 << 8, 5), (2 << 8 | 6, 6), (1 << 8, 4)] {
        let mut b = sent(TDC, tdcr);
        assert_eq!((b.received(), b.get(reg::ECR)), (vec![frame], 0), "{tdcr:#x}");
        assert_eq!(b.get(reg::PSR) >> 16, position);
        b.set(reg::CCCR, INIT);
        assert_eq!(b.get(reg::PSR) >> 16, 0);
    }
}

/// The same: the sum "has to be lower than 6-bit times in the data phase", and
/// "If the sum exceeds this value, the maximum value (127 × mtq) is used".
#[test]
fn the_compensation_has_limits() {
    let frame = fd(0x123, &DATA).with_rate_switch();
    let mut b = bench_fd(FD);
    b.set(reg::DBTP, TDC | DBTP).set(reg::TDCR, 24 << 8).fill(0, &frame, 0).start(FD);
    b.set(reg::TXBAR, 1);
    assert_eq!(what(b.stops(100)), "an FDCAN's delay compensation of 6 data bit times or more");
    // It is in periods of the clock after CKDIV.
    let halved = |delay: u64, tdco: u32| {
        let mut b = bench_with(FD, Time::from_ns(delay), FLEXIBLE);
        // A bit of 4 time quanta of 500 ns in both phases.
        b.set(reg::NBTP, 1 << 8).set(reg::DBTP, TDC | DBTP).set(reg::CKDIV, 1);
        b.set(reg::TDCR, tdco << 8).fill(0, &frame, 0).start(FD).pass(30);
        b.set(reg::TXBAR, 1);
        b
    };
    let mut b = halved(900, 1);
    // To the CRC field, which the other node takes to be faster.
    b.pass(40);
    assert_eq!(b.get(reg::PSR) >> 16, 2);
    let fault = halved(200, 24).stops(100);
    assert_eq!(what(fault), "an FDCAN's delay compensation of 6 data bit times or more");
    // Without a switch it does not matter.
    let mut b = bench_with(FD, Time::from_ns(900), FLEXIBLE);
    let slow = fd(0x123, &DATA[..8]);
    b.set(reg::DBTP, TDC | DBTP).set(reg::TDCR, 127 << 8).fill(0, &slow, 0).start(FD);
    b.set(reg::TXBAR, 1).pass(400);
    assert_eq!((b.received(), b.get(reg::PSR) >> 16), (vec![slow], 127));
    // Nor to a receiver.
    b.send(frame).pass(900);
    assert_eq!(b.get(reg::RXF0S) & 0xF, 1);
}

/// Section 70.4.3: DBRP, DTSEG1 and DTSEG2 time the bits of the data phase, on
/// the clock that CKDIV divides too. "The data phase bit rate must be higher
/// than or equal to the nominal bit rate."
#[test]
fn dbtp_times_the_data_phase() {
    let dbtp = |dbrp: u32, seg1: u32, seg2: u32| dbrp << 16 | seg1 << 8 | seg2 << 4;
    // 32 time quanta to a bit of the arbitration phase.
    let nbtp = 1 << 25 | 23 << 8 | 6;
    for (dbtp, pdiv, ns) in [
        (dbtp(0, 1, 0), 0, 1_000),
        (dbtp(0, 4, 1), 0, 2_000),
        (dbtp(1, 1, 0), 0, 2_000),
        (dbtp(0, 2, 3), 1, 4_000),
        (dbtp(3, 4, 1), 0, 8_000),
    ] {
        let mut b = bench_fd(FD);
        b.set(reg::NBTP, nbtp).set(reg::DBTP, dbtp).set(reg::CKDIV, pdiv);
        b.set(reg::CCCR, INIT | CCE | FD | TEST).set(reg::TEST, LBCK);
        b.fill(0, &fd(0x555, &[0x55; 8]).with_rate_switch(), 0).set(reg::CCCR, FD | TEST);
        b.pass(300).set(reg::TXBAR, 1);
        let from = b.mcu.now();
        b.pass(3000);
        let edges = b.edges(from);
        let shortest = edges.windows(2).map(|edges| (edges[1] - edges[0]).as_ps()).min();
        assert_eq!(shortest, Some(ns * 1000), "{dbtp:#x} {pdiv}");
    }
    for (dbtp, what) in [
        (dbtp(0, 0, 0), "an FDCAN with a data bit time of less than 4 time quanta"),
        (dbtp(0, 5, 1), "an FDCAN with a data phase slower than the nominal bit rate"),
    ] {
        let mut b = bench_fd(FD);
        b.set(reg::DBTP, dbtp);
        assert_eq!(b.refused(reg::CCCR, FD), what);
        // Without FDOE it does not matter.
        let mut b = bench_fd(BRSE);
        b.set(reg::DBTP, dbtp).start(BRSE);
        assert_eq!(b.get(reg::CCCR), BRSE);
        // Without BRSE it matters once such a frame arrives.
        let mut b = bench_fd(FDOE);
        b.set(reg::DBTP, dbtp).start(FDOE).send(fd(1, &[]).with_rate_switch());
        assert_eq!(super::what(b.stops(200)), what);
    }
}

/// Section 70.4.8: "In CAN FD mode, the internal timestamp counter TCP does not
/// provide a constant time base due to the different CAN bit times".
#[test]
fn the_counters_do_not_go_with_a_bit_rate_switch() {
    let what = "the timestamp or timeout counter of an FDCAN over a frame with a bit rate switch";
    for (offset, value) in [(reg::TSCC, 0b01), (reg::TOCC, 0xFFFF << 16 | ETOC)] {
        let mut b = bench_fd(FD);
        b.set(offset, value).start(FD).send(fd(1, &[]));
        b.pass(300);
        assert_eq!(b.get(reg::RXF0S) & 0xF, 1);
        b.send(fd(1, &[]).with_rate_switch());
        assert_eq!(super::what(b.stops(200)), what);
    }
}
