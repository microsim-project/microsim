//! Isochronous endpoints and the frames: sections 72.10 and 72.16.5.

use microsim_core::units::Frequency;

use super::*;

fn pipe() -> Pipe {
    Pipe::new(0, 1)
}

fn take(b: &mut Bench) -> Vec<u8> {
    b.run(async move |mut host| host.isochronous_in(&pipe()).await).unwrap()
}

fn send(b: &mut Bench, data: &[u8]) {
    let data = data.to_vec();
    b.run(async move |mut host| host.isochronous_out(&pipe(), &data).await).unwrap();
}

/// Wait for the start of the next frame, and return whether it is odd. The host
/// makes an isochronous transaction in the one after it.
fn frame(b: &mut Bench) -> bool {
    b.set(reg::GINTSTS, SOF);
    while b.read(reg::GINTSTS) & SOF == 0 {
        b.pass(Time::from_us(5));
    }
    b.read(reg::DSTS) >> 8 & 1 != 0
}

/// The bit that has an endpoint take part in frames that are odd, or even.
fn parity(is_odd: bool) -> u32 {
    if is_odd { SET_ODD } else { SET_EVEN }
}

/// Section 72.15.35: FNSOF is the number of the last SOF, which sets SOF.
#[test]
fn a_sof_has_the_number_of_the_frame() {
    let mut b = Bench::ready();
    frame(&mut b);
    let first = b.read(reg::DSTS) >> 8 & 0x3FFF;
    b.pass(Time::from_ms(5));
    assert_eq!(b.read(reg::DSTS) >> 8 & 0x3FFF, first + 5);
    assert_eq!(b.read(reg::GINTSTS) & SOF, SOF);
}

/// "The core receives data on an isochronous OUT endpoint in a particular frame
/// only if" EONUM is the lowest bit of FNSOF. There is no handshake.
#[test]
fn an_isochronous_out_is_for_its_frame() {
    for is_due in [true, false] {
        let mut b = Bench::ready();
        b.out_open(1, ISOCHRONOUS);
        let is_odd = !frame(&mut b);
        b.out_start(1, 1).add(outs(1, 0), parity(is_odd == is_due));
        assert_eq!(b.read(outs(1, 0)) & ODD != 0, is_odd == is_due);
        send(&mut b, &[1, 2]);
        if is_due {
            assert_eq!(b.pop(), (status(Status::Data, 1, 2), vec![1, 2]));
            assert_eq!(b.pop().0, status(Status::DataDone, 1, 0));
            assert_eq!(b.read(outs(1, reg::INT)) & XFRC, XFRC);
            // RXDPID has DATA0.
            assert_eq!(b.read(outs(1, reg::TSIZ)) >> 29, 0);
        } else {
            assert_eq!(b.read(reg::GRXSTSR), 0);
            assert_eq!(b.read(outs(1, 0)) & EPENA, EPENA);
        }
    }
}

/// A NAK has the device drop the packet, as there is no handshake.
#[test]
fn an_isochronous_out_during_a_nak_is_dropped() {
    for (offset, bits) in [(outs(1, 0), SNAK), (reg::DCTL, SGONAK)] {
        let mut b = Bench::ready();
        b.out_open(1, ISOCHRONOUS);
        let is_odd = !frame(&mut b);
        b.out_start(1, 1).add(outs(1, 0), parity(is_odd)).add(offset, bits);
        send(&mut b, &[1, 2]);
        assert_eq!(b.read(outs(1, reg::TSIZ)), size(1, 64));
        assert_eq!(b.read(outs(1, 0)) & EPENA, EPENA);
    }
}

#[test]
fn an_isochronous_packet_longer_than_mpsiz_is_a_fault() {
    for (count, is_fault) in [(64, false), (65, true)] {
        let mut b = Bench::ready();
        b.out_open(1, ISOCHRONOUS);
        let is_odd = !frame(&mut b);
        b.out_start(1, 1).add(outs(1, 0), parity(is_odd));
        let data = vec![0; count];
        let long = Pipe { max_packet: 128, ..pipe() };
        let result = b.try_run(async move |mut host| host.isochronous_out(&long, &data).await);
        assert_eq!(result.is_err(), is_fault);
        assert!(result.err().is_none_or(|fault| fault.contains("longer than its MPSIZ")));
    }
}

/// An IN in the frame of its endpoint takes the packet, and in another one an
/// empty one.
#[test]
fn an_isochronous_in_is_for_its_frame() {
    for is_due in [true, false] {
        let mut b = Bench::ready();
        b.in_open(1, ISOCHRONOUS);
        let is_odd = !frame(&mut b);
        // As ST's HAL does, with the parity after EPENA.
        b.set(ins(1, reg::TSIZ), 1 << 29 | size(1, 3)).add(ins(1, 0), EPENA | CNAK);
        b.add(ins(1, 0), parity(is_odd == is_due)).push(1, &[1, 2, 3]);
        assert_eq!(take(&mut b), if is_due { vec![1, 2, 3] } else { vec![] });
        let flags = b.read(ins(1, reg::INT)) & XFRC;
        assert_eq!(flags, if is_due { XFRC } else { 0 });
        assert_eq!(b.read(ins(1, 0)) & EPENA, if is_due { 0 } else { EPENA });
    }
}

/// "Isochronous IN tokens receive a zero-data-length packet reply" without data
/// and with a NAK.
#[test]
fn an_isochronous_in_without_data_gets_an_empty_packet() {
    let mut b = Bench::ready();
    b.in_open(1, ISOCHRONOUS).add(ins(1, 0), SNAK);
    assert_eq!(take(&mut b), []);
    b.add(ins(1, 0), CNAK);
    let is_odd = !frame(&mut b);
    b.set(ins(1, reg::TSIZ), size(1, 8)).add(ins(1, 0), EPENA | parity(is_odd));
    b.push(1, &[1; 4]);
    assert_eq!(take(&mut b), []);
    assert_eq!(b.read(ins(1, reg::INT)) & ITTXFE, ITTXFE);
}

/// Embassy moves a packet that the host did not collect to the next frame, with
/// the packet in the FIFO.
#[test]
fn an_isochronous_transfer_can_be_programmed_again_with_its_packet_in_the_fifo() {
    let mut b = Bench::ready();
    b.in_open(1, ISOCHRONOUS);
    let is_odd = !frame(&mut b);
    b.set(ins(1, reg::TSIZ), 1 << 29 | size(1, 3));
    b.add(ins(1, 0), EPENA | CNAK | parity(!is_odd)).push(1, &[1, 2, 3]);
    b.set(ins(1, reg::TSIZ), 1 << 29 | size(1, 3)).add(ins(1, 0), EPENA | CNAK | parity(is_odd));
    assert_eq!(take(&mut b), [1, 2, 3]);
    assert_eq!((b.read(ins(1, reg::INT)) & XFRC, b.read(ins(1, 0)) & EPENA), (XFRC, 0));
}

/// Section 72.15.33: PFIVL has EOPF at 80, 85, 90 or 95% of the frame, and with
/// it come the flags of the transfers for that frame that are not complete.
#[test]
fn eopf_comes_at_a_share_of_the_frame_with_the_incomplete_transfers() {
    for (pfivl, percent) in [(0, 80), (1, 85), (2, 90), (3, 95)] {
        let mut b = Bench::ready();
        let dcfg = b.read(reg::DCFG);
        b.set(reg::DCFG, dcfg | pfivl << 11).in_open(1, ISOCHRONOUS).out_open(2, ISOCHRONOUS);
        b.set(ins(1, reg::TSIZ), size(1, 1)).out_start(2, 1);
        let is_odd = frame(&mut b);
        b.add(ins(1, 0), EPENA | parity(is_odd)).add(outs(2, 0), parity(!is_odd));
        b.set(reg::GINTSTS, u32::MAX).pass(Time::from_us(10 * percent - 10));
        const FLAGS: u32 = EOPF | IISOIXFR | INCOMPISOOUT;
        assert_eq!(b.read(reg::GINTSTS) & FLAGS, 0, "{percent}");
        b.pass(Time::from_us(10));
        assert_eq!(b.read(reg::GINTSTS) & FLAGS, EOPF | IISOIXFR, "{percent}");
        frame(&mut b);
        b.set(reg::GINTSTS, u32::MAX).pass(Time::from_us(970));
        assert_eq!(b.read(reg::GINTSTS) & FLAGS, EOPF | INCOMPISOOUT, "{percent}");
    }
}

/// Section 72.15.6 of ISOODRP: it is set "when it fails to write an isochronous
/// OUT packet into the Rx FIFO because the Rx FIFO does not have enough space".
#[test]
fn an_isochronous_out_without_space_sets_isoodrp() {
    let mut b = Bench::ready();
    b.set(reg::GRXFSIZ, 16).out_open(1, ISOCHRONOUS);
    let is_odd = !frame(&mut b);
    b.out_start(1, 1).add(outs(1, 0), parity(is_odd));
    send(&mut b, &[0; 20]);
    assert_eq!(b.read(reg::GINTSTS) & (ISOODRP | RXFLVL), ISOODRP);
}

#[test]
fn more_than_one_isochronous_packet_in_a_transfer_is_a_fault() {
    let mut b = Bench::ready();
    b.in_open(1, ISOCHRONOUS).out_open(1, ISOCHRONOUS);
    b.set(ins(1, reg::TSIZ), 2 << 29 | size(1, 8)).set(outs(1, reg::TSIZ), size(2, 128));
    for offset in [ins(1, 0), outs(1, 0)] {
        let control = b.read(offset);
        assert!(b.refused(offset, control | EPENA).contains("more than one isochronous packet"));
    }
}

/// The CRS trims the HSI48 by the SOF of the OTG_FS (section 12.4.2).
#[test]
fn the_crs_follows_the_sof() {
    const CRS: u32 = 0x4000_6000;
    let mut b = Bench::of(config().param("fHSI48", Frequency::from_khz(47_900)).unwrap());
    b.modify(RCC + rcc::APB1ENR1, 0, 1 << 24);
    // SYNCSRC selects the USB's SOF after a reset. CEN and AUTOTRIMEN.
    b.modify(CRS, 0, 0b11 << 5);
    b.attach().host_reset();
    b.pass(Time::from_ms(40));
    let trim = b.mcu.read(CRS, Size::Word).unwrap() >> 8 & 0x7F;
    assert!(trim > 32, "{trim}");
}
