//! Isochronous endpoints: section 71.5.5.

use microsim_core::FindingKind;
use microsim_devices::usb::Exchange;
use microsim_proto::usb::packet::{DataPid, Packet, TokenPid};

use super::*;

fn pipe(max_packet: usize) -> Pipe {
    Pipe { max_packet, ..Pipe::new(0, 1) }
}

fn try_take(b: &mut Bench, pipe: Pipe) -> Result<Vec<u8>, String> {
    b.try_run(async move |mut host| host.isochronous_in(&pipe).await).map(Result::unwrap)
}

fn try_send(b: &mut Bench, pipe: Pipe, data: &[u8]) -> Result<(), String> {
    let data = data.to_vec();
    b.try_run(async move |mut host| host.isochronous_out(&pipe, &data).await).map(Result::unwrap)
}

/// Table 737: the buffers alternate by DTOGTX. STATTX "is not affected by
/// transaction completion", and isochronous transfers "always use DATA0 PID to
/// start any data packet".
#[test]
fn an_in_sends_its_buffers_in_turn_as_data0() {
    let mut b = Bench::ready();
    b.load(1, 0, &[1]).load(1, 1, &[2; 2]).chep_set(1, ISOCHRONOUS | tx(VALID) | 1);
    for (sent, toggle) in [(vec![1], DTOGTX), (vec![2; 2], 0), (vec![1], DTOGTX)] {
        let token = Packet::Token { pid: TokenPid::In, address: 0, endpoint: 1 };
        let steps = [Exchange::Send(token.to_bytes()), Exchange::Receive];
        let responses = b.run(async move |mut host| host.exchange(&steps).await);
        assert_eq!(responses, [Some(Ok(Packet::Data { pid: DataPid::Data0, data: sent }))]);
        assert_eq!(b.chep(1), VTTX | ISOCHRONOUS | toggle | tx(VALID) | 1);
    }
}

/// A reception starts with USB_CHEP_TXRXBD_n too. Table 737 has it start with
/// USB_CHEP_RXTXBD_n, but RM0316 rev 10 table 181 and TinyUSB do not.
#[test]
fn an_out_fills_its_buffers_in_turn() {
    let mut b = Bench::ready();
    b.describe(1, 0, 0).describe(1, 1, 0).chep_set(1, ISOCHRONOUS | rx(VALID) | 1);
    try_send(&mut b, pipe(64), &[1]).unwrap();
    assert_eq!(b.chep(1), VTRX | ISOCHRONOUS | DTOGRX | rx(VALID) | 1);
    try_send(&mut b, pipe(64), &[2; 2]).unwrap();
    assert_eq!(b.chep(1), VTRX | ISOCHRONOUS | rx(VALID) | 1);
    assert_eq!((b.unload(1, 0), b.unload(1, 1)), (vec![1], vec![2; 2]));
}

/// Section 71.6.7: SBUF_ISO has the endpoint use one buffer.
#[test]
fn a_single_buffered_endpoint_uses_the_buffer_of_its_direction() {
    let mut b = Bench::ready();
    b.load(1, 0, &[1]).describe(1, 1, 0);
    b.chep_set(1, ISOCHRONOUS | EPKIND | rx(VALID) | tx(VALID) | 1);
    for n in [2, 3] {
        assert_eq!(try_take(&mut b, pipe(64)), Ok(vec![1]));
        try_send(&mut b, pipe(64), &[n]).unwrap();
        assert_eq!(b.unload(1, 1), [n]);
    }
}

/// Section 71.5.5: "CRC errors or buffer-overrun conditions occurring during
/// isochronous OUT transfers are anyway considered as correct transactions",
/// and "CRC errors set the ERR bit in the USB_ISTR register anyway".
#[test]
fn an_out_with_a_crc_error_counts() {
    let mut b = Bench::ready();
    b.describe(1, 0, 0).describe(1, 1, 0).chep_set(1, ISOCHRONOUS | rx(VALID) | 1);
    b.set(reg::ISTR, 0).mcu.sim.allow(FindingKind::Protocol);
    let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: 1 };
    let mut data = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] }.to_bytes();
    data[1] ^= 0x10;
    let steps = [Exchange::Send(token.to_bytes()), Exchange::Send(data)];
    b.run(async move |mut host| host.exchange(&steps).await);
    b.pass(Time::from_us(1));
    assert_eq!(b.read(reg::ISTR) & (CTR | ERR), CTR | ERR);
    assert_eq!(b.unload(1, 0), [0x11, 2]);
}

/// The same of a buffer that is too short.
#[test]
fn an_out_that_does_not_fit_counts() {
    let mut b = Bench::ready();
    // One block of two bytes.
    b.set(reg::SRAM + 8, 1 << 26 | buffer(1, 0)).describe(1, 1, 0);
    b.chep_set(1, ISOCHRONOUS | rx(VALID) | 1);
    try_send(&mut b, pipe(64), &[1, 2, 3]).unwrap();
    assert_eq!(b.chep(1) & VTRX, VTRX);
    assert_eq!(b.unload(1, 0), [1, 2]);
}

/// Section 71.5.5: such endpoints "are forced to be used as unidirectional
/// ones".
#[test]
fn an_isochronous_endpoint_enabled_both_ways_is_a_fault() {
    let mut b = Bench::ready();
    b.chep_set(1, ISOCHRONOUS | tx(VALID) | rx(VALID) | 1);
    let fault = try_take(&mut b, pipe(64)).unwrap_err();
    assert!(fault.contains("enabled in both directions"), "{fault}");
}

/// Section 71.5.5: "the only legal values for the STATRX/STATTX bit pairs are
/// 00 (DISABLED) and 11 (VALID)".
#[test]
fn an_isochronous_endpoint_at_nak_is_a_fault() {
    let mut b = Bench::ready();
    b.chep_set(1, ISOCHRONOUS | tx(NAK) | 1);
    let fault = try_take(&mut b, pipe(64)).unwrap_err();
    assert!(fault.contains("in the status STALL or NAK"), "{fault}");
}

/// Section 71.6.2: THR512 is set "when 512 bytes have been transmitted or
/// received during isochronous transfers".
#[test]
fn a_packet_that_would_set_thr512_is_a_fault() {
    for (count, works) in [(511, true), (512, false)] {
        let mut b = Bench::ready();
        for at in (0..512).step_by(4) {
            b.set(reg::SRAM + 0x100 + at, 0x0101_0101);
        }
        b.set(reg::SRAM + 8, count << 16 | 0x100).set(reg::SRAM + 12, 1 << 31 | 15 << 26 | 0x400);
        b.chep_set(1, ISOCHRONOUS | EPKIND | tx(VALID) | rx(VALID) | 1);
        let taken = try_take(&mut b, pipe(1023));
        assert_eq!(taken.is_ok(), works, "{taken:?}");
        if works {
            try_send(&mut b, pipe(1023), &[5; 511]).unwrap();
            assert_eq!(b.count(1, 1), 511);
            let fault = try_send(&mut b, pipe(1023), &[5; 512]).unwrap_err();
            assert!(fault.contains("THR512"), "{fault}");
        }
    }
}
