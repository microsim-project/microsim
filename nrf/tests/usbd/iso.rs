//! Isochronous transfers. 4413_417 v1.11 section 6.35.11.

use super::*;

const STARTISOIN: u32 = USBD + 0x024;
const STARTISOOUT: u32 = USBD + 0x048;
const ENDISOIN: u32 = USBD + 0x12C;
const ENDISOOUT: u32 = USBD + 0x150;
const SIZE_ISOOUT: u32 = USBD + 0x4C0;
const ISOIN: u32 = USBD + 0x6A0;
const ISOOUT: u32 = USBD + 0x7A0;

/// The bit of the isochronous endpoint in EPINEN and EPOUTEN.
const ISO: u32 = 1 << 8;
/// ZeroData in SIZE.ISOOUT.
const ZERO: u32 = 1 << 16;

/// The endpoint, for the host.
fn pipe() -> Endpoint {
    Endpoint { max_packet: 1023, ..Endpoint::new(0, 8) }
}

/// A device with the workaround for erratum 166 and its isochronous endpoints
/// enabled for the directions of `epinen` and `epouten`.
fn configured(epinen: u32, epouten: u32) -> Bench {
    let mut b = Bench::attached();
    b.mcu.set(USBD + 0x800, 0x7E3);
    b.mcu.set(USBD + 0x804, 0x40);
    b.mcu.set(EPINEN, 1 | epinen);
    b.mcu.set(EPOUTEN, 1 | epouten);
    b
}

fn iso_in(b: &mut Bench) -> Result<Vec<u8>, Failure> {
    b.run(async |mut host| host.isochronous_in(&pipe()).await)
}

fn iso_out(b: &mut Bench, data: &[u8]) {
    let data = data.to_vec();
    b.run(async move |mut host| host.isochronous_out(&pipe(), &data).await).unwrap();
}

fn frame_wait(b: &mut Bench) {
    b.took(SOF);
    while !b.took(SOF) {
        b.wait(Time::from_us(10));
    }
}

/// Have EasyDMA fetch `data` for an IN.
fn send(b: &mut Bench, data: &[u8]) {
    b.ram_put(RAM, data);
    b.mcu.set(ISOIN, RAM);
    b.mcu.set(ISOIN + MAXCNT, data.len() as u32);
    b.mcu.set(STARTISOIN, 1);
    b.wait(Time::from_us(1));
}

/// Section 6.35.11.1, figure 210: the data that STARTISOIN fetches in a frame
/// goes with the IN of the next.
#[test]
fn an_isochronous_in_gets_what_was_fetched_in_the_frame_before() {
    let data: Vec<u8> = (0..1023u32).map(|n| (n * 7) as u8).collect();
    let mut b = configured(ISO, 0);
    frame_wait(&mut b);
    send(&mut b, &data);
    assert_eq!([STARTED, ENDISOIN].map(|event| b.took(event)), [true; 2]);
    assert_eq!((b.mcu.get(EPSTATUS), b.mcu.get(ISOIN + AMOUNT)), (1 << 8, 1023));
    // The host waits for the next frame.
    assert_eq!(iso_in(&mut b), Ok(data));
    assert_eq!(iso_in(&mut b), Err(Failure::Timeout));
    assert_eq!((b.took(EPDATA), b.mcu.get(EPDATASTATUS)), (false, 0));
    b.assert_clean();
}

/// Section 6.35.13.100: ISOINCONFIG has the endpoint "respond with a
/// zero-length data packet" to an IN "when no data is ready to be sent", or
/// not at all.
#[test]
fn an_isochronous_in_without_data_is_answered_as_isoinconfig_says() {
    let mut b = configured(ISO, 0);
    assert_eq!(iso_in(&mut b), Err(Failure::Timeout));
    b.mcu.set(ISOINCONFIG, 1);
    assert_eq!(iso_in(&mut b), Ok(vec![]));
    // "A disabled ISO IN data endpoint will not respond to any traffic from the
    // host" (section 6.35.11).
    b.mcu.set(EPINEN, 1);
    assert_eq!(iso_in(&mut b), Err(Failure::Timeout));
    b.assert_clean();
}

/// Data that the host did not ask for in its frame is not sent later.
#[test]
fn isochronous_data_is_for_one_frame() {
    let mut b = configured(ISO, 0);
    frame_wait(&mut b);
    send(&mut b, &[1, 2, 3]);
    for _ in 0..2 {
        frame_wait(&mut b);
    }
    assert_eq!(iso_in(&mut b), Err(Failure::Timeout));
}

/// Section 6.35.11.2, figure 211: after the SOF that follows an OUT,
/// STARTISOOUT moves its data to the RAM. Table 60 has what SIZE.ISOOUT reads
/// as.
#[test]
fn an_isochronous_out_is_there_from_the_next_frame_on() {
    let data: Vec<u8> = (0..1023u32).map(|n| (n * 5) as u8).collect();
    let mut b = configured(0, ISO);
    iso_out(&mut b, &data);
    assert_eq!(b.mcu.get(SIZE_ISOOUT), 0);
    frame_wait(&mut b);
    assert_eq!(b.mcu.get(SIZE_ISOOUT), 1023);
    b.took(STARTED);
    b.mcu.set(ISOOUT, RAM + 0x800);
    b.mcu.set(ISOOUT + MAXCNT, 1023);
    b.mcu.set(STARTISOOUT, 1);
    b.wait(Time::from_us(1));
    assert_eq!([STARTED, ENDISOOUT].map(|event| b.took(event)), [true; 2]);
    assert_eq!((b.mcu.get(EPSTATUS), b.mcu.get(ISOOUT + AMOUNT)), (1 << 24, 1023));
    assert_eq!(b.ram(RAM + 0x800, 1023), data);

    iso_out(&mut b, &[]);
    frame_wait(&mut b);
    assert_eq!(b.mcu.get(SIZE_ISOOUT) & ZERO, ZERO);
    frame_wait(&mut b);
    assert_eq!(b.mcu.get(SIZE_ISOOUT), 0);
    b.mcu.set(ISOOUT + MAXCNT, 0);
    b.mcu.set(STARTISOOUT, 1);
    b.wait(Time::from_us(1));
    assert_eq!((b.took(ENDISOOUT), b.mcu.get(ISOOUT + AMOUNT)), (true, 0));
    b.mcu.set(ISOOUT + MAXCNT, 1);
    assert!(b.refused(STARTISOOUT, 1).contains("received nothing"));

    // "A disabled ISO OUT data endpoint will ignore any incoming traffic from
    // the host" (section 6.35.11).
    b.mcu.set(EPOUTEN, 1);
    iso_out(&mut b, &[1]);
    frame_wait(&mut b);
    assert_eq!(b.mcu.get(SIZE_ISOOUT), 0);
    assert_eq!((b.took(EPDATA), b.mcu.get(EPDATASTATUS)), (false, 0));
    b.assert_clean();
}

/// Section 6.35.13.89: the reset value is 0x0001_0000.
#[test]
fn size_isoout_resets_to_a_packet_without_data() {
    let mut b = Bench::ready();
    assert_eq!(b.mcu.get(SIZE_ISOOUT), ZERO);
    assert!(b.mcu.try_set(SIZE_ISOOUT, 0).is_err());
}

/// Section 6.35.11: a packet has up to 1023 bytes "when the full buffer is
/// dedicated to either ISO OUT or ISO IN, and half when the buffer is split
/// between the two".
#[test]
fn both_isochronous_endpoints_need_a_split_buffer() {
    let mut b = configured(ISO, ISO);
    b.mcu.set(ISOIN, RAM);
    b.mcu.set(ISOIN + MAXCNT, 1);
    assert!(b.refused(STARTISOIN, 1).contains("ISOSPLIT"));
    assert!(b.refused(ISOIN + MAXCNT, 1024).contains("above"));

    let mut b = configured(ISO, ISO);
    b.mcu.set(ISOSPLIT, 0x80);
    b.mcu.set(ISOIN, RAM);
    b.mcu.set(ISOIN + MAXCNT, 513);
    assert!(b.refused(STARTISOIN, 1).contains("does not fit"));

    let mut b = configured(ISO, ISO);
    b.mcu.set(ISOSPLIT, 0x80);
    frame_wait(&mut b);
    send(&mut b, &[9; 512]);
    let result = b.run(async |mut host| {
        let received = host.isochronous_in(&pipe()).await;
        (received, host.isochronous_out(&pipe(), &[8; 512]).await)
    });
    assert_eq!(result, (Ok(vec![9; 512]), Ok(())));
    frame_wait(&mut b);
    assert_eq!(b.mcu.get(SIZE_ISOOUT), 512);
    b.assert_clean();
}

/// 4413_679 v1.4 section 3.12, erratum 166: "With default settings, the
/// buffers overlap" and the data "is likely to be corrupted".
#[test]
fn an_isochronous_transfer_needs_the_workaround_for_erratum_166() {
    let mut b = Bench::attached();
    b.mcu.set(EPINEN, 1 | ISO);
    b.mcu.set(ISOIN, RAM);
    b.mcu.set(ISOIN + MAXCNT, 1);
    assert!(b.refused(STARTISOIN, 1).contains("erratum 166"));

    let mut b = Bench::attached();
    b.mcu.set(USBD + 0x800, 0x7E3);
    b.mcu.set(EPOUTEN, 1 | ISO);
    let script = async |mut host: Host| host.isochronous_out(&pipe(), &[1]).await;
    let fault = b.try_run_with(script, |_| {}).unwrap_err().to_string();
    assert!(fault.contains("erratum 166"), "{fault}");
}

/// Section 6.35.11: "Every start of frame increments a free-running counter,
/// which can be read by software through the FRAMECNTR register."
#[test]
fn framecntr_counts_the_starts_of_frames() {
    let mut b = Bench::attached();
    frame_wait(&mut b);
    let first = b.mcu.get(FRAMECNTR);
    for n in 1..5 {
        frame_wait(&mut b);
        assert_eq!(b.mcu.get(FRAMECNTR), first + n);
    }
    assert!(b.mcu.try_set(FRAMECNTR, 0).is_err());
}
