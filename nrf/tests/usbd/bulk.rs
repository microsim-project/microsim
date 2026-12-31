//! Bulk and interrupt transfers. Section 6.35.10.

use super::*;

/// An endpoint for the tests, with a number that says which registers it has.
const N: u8 = 3;
const IN: u32 = 1 << N;
const OUT: u32 = 1 << (16 + N);
/// Its tasks, events and registers.
const STARTEPIN: u32 = STARTEPIN0 + 4 * N as u32;
const STARTEPOUT: u32 = STARTEPOUT0 + 4 * N as u32;
const ENDEPIN: u32 = ENDEPIN0 + 4 * N as u32;
const ENDEPOUT: u32 = ENDEPOUT0 + 4 * N as u32;
const SIZE: u32 = SIZE_EPOUT0 + 4 * N as u32;
const EPIN: u32 = EPIN0 + CHANNEL * N as u32;
const EPOUT: u32 = EPOUT0 + CHANNEL * N as u32;
/// IO and STALL of EPSTALL, and the values of VALUE in DTOGGLE.
const IO: u32 = 1 << 7;
const STALL: u32 = 1 << 8;
const DATA0: u32 = 1 << 8;
const DATA1: u32 = 2 << 8;

/// A device with the endpoint enabled both ways.
fn configured() -> Bench {
    let mut b = Bench::attached();
    b.mcu.set(EPINEN, 1 | 1 << N);
    b.mcu.set(EPOUTEN, 1 | 1 << N);
    b
}

fn send(b: &mut Bench, data: &[u8]) {
    b.ram_put(RAM, data);
    b.mcu.set(EPIN, RAM);
    b.mcu.set(EPIN + MAXCNT, data.len() as u32);
    b.mcu.set(STARTEPIN, 1);
    b.wait(Time::from_us(1));
}

fn pipe() -> Endpoint {
    Endpoint::new(0, N)
}

/// Section 6.35.10.1, figure 208: the endpoint answers NAK until EasyDMA has
/// fetched the data, and again once the host has acknowledged it. EPDATA and
/// the endpoint's bit of EPDATASTATUS tell of that. "It is possible [...] to
/// respond to an IN token with a zero-length data packet."
#[test]
fn an_in_gets_what_easydma_fetched_once() {
    let mut b = configured();
    let mut pipe = pipe();
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    for data in [&[0xA5; 64][..], &[1, 2, 3, 4, 5], &[]] {
        send(&mut b, data);
        assert_eq!([STARTED, ENDEPIN, EPDATA].map(|event| b.took(event)), [true, true, false]);
        assert_eq!((b.mcu.get(EPSTATUS), b.mcu.get(EPIN + AMOUNT)), (IN, data.len() as u32));
        assert_eq!(b.r#in(&mut pipe).as_deref(), Ok(data));
        b.wait(Time::from_us(5));
        assert_eq!((b.took(EPDATA), b.mcu.get(EPDATASTATUS)), (true, IN));
        b.mcu.set(EPDATASTATUS, IN);
        assert_eq!(b.mcu.get(EPDATASTATUS), 0);
        assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    }
    b.assert_clean();
}

/// Section 6.35.10.2, figure 209: "A NAK is returned until the software writes
/// any value to register SIZE.EPOUT[n]". EPDATA tells of the data, and "Until
/// that transfer is finished, the hardware will automatically NAK any other
/// incoming OUT+DATA packets. Only when the EasyDMA transfer is done [...] the
/// endpoint n will accept incoming OUT+DATA again."
#[test]
fn an_out_waits_for_the_buffer_to_be_free() {
    let mut b = configured();
    let mut pipe = pipe();
    assert_eq!(b.out(&mut pipe, &[1; 8]), Err(Failure::Nak));
    b.mcu.set(SIZE, 0);
    b.mcu.set(EPOUT, RAM);
    for data in [&[0x5A; 64][..], &[1, 2, 3, 4, 5], &[]] {
        assert_eq!(b.out(&mut pipe, data), Ok(()));
        b.wait(Time::from_us(5));
        assert_eq!((b.took(EPDATA), b.mcu.get(EPDATASTATUS)), (true, OUT));
        b.mcu.set(EPDATASTATUS, OUT);
        let size = b.mcu.get(SIZE);
        assert_eq!(size, data.len() as u32);
        assert_eq!(b.out(&mut pipe, &[9; 8]), Err(Failure::Nak));
        b.mcu.set(EPOUT + MAXCNT, size);
        b.mcu.set(STARTEPOUT, 1);
        b.wait(Time::from_us(1));
        assert_eq!([STARTED, ENDEPOUT].map(|event| b.took(event)), [true; 2]);
        assert_eq!((b.mcu.get(EPSTATUS), b.mcu.get(EPOUT + AMOUNT)), (OUT, size));
        assert_eq!(b.ram(RAM, size), data);
    }
    b.assert_clean();
}

/// Section 6.35.10.2: "or as soon as any values are written by the software in
/// register SIZE.EPOUT[n], the endpoint n will accept incoming OUT+DATA again."
#[test]
fn a_write_to_size_drops_the_data_in_the_buffer() {
    let mut b = configured();
    let mut pipe = pipe();
    b.mcu.set(SIZE, 0);
    assert_eq!(b.out(&mut pipe, &[1; 8]), Ok(()));
    b.mcu.set(SIZE, 0);
    assert_eq!(b.out(&mut pipe, &[2; 4]), Ok(()));
    b.wait(Time::from_us(5));
    b.mcu.set(EPOUT, RAM);
    b.mcu.set(EPOUT + MAXCNT, 64);
    b.mcu.set(STARTEPOUT, 1);
    b.wait(Time::from_us(1));
    assert_eq!((b.mcu.get(EPOUT + AMOUNT), b.ram(RAM, 4)), (4, vec![2; 4]));
}

/// Disarm the IN endpoint 0 or `N` as nrfx's driver does, `usbd_ep_abort` of
/// `nrfx_usbd.c` in v4.7.1.
fn disarm(b: &mut Bench, address: u32, bit: u32) {
    b.mcu.set(USBD + 0x800, address);
    let value = b.mcu.get(USBD + 0x804) | 1 << bit;
    let held = b.mcu.get(USBD + 0x804);
    b.mcu.set(USBD + 0x804, held | value);
    b.mcu.get(USBD + 0x804);
}

/// No document has it, only a comment of nrfx's driver: "Disarm the endpoint if
/// there is any data buffered."
#[test]
fn an_in_that_is_disarmed_does_not_send_its_data() {
    let mut b = configured();
    let mut pipe = pipe();
    // Without data it does nothing.
    disarm(&mut b, 0x7B6 + 2 * (u32::from(N) - 1), 1);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    send(&mut b, &[1; 8]);
    disarm(&mut b, 0x7B6 + 2 * (u32::from(N) - 1), 1);
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.wait(Time::from_us(5));
    assert_eq!((b.took(EPDATA), b.mcu.get(EPDATASTATUS)), (false, 0));
    // The endpoint can send again, with the toggle that the host waits for.
    send(&mut b, &[2; 4]);
    assert_eq!(b.r#in(&mut pipe).as_deref(), Ok(&[2; 4][..]));
    // Another endpoint keeps its data.
    send(&mut b, &[3; 4]);
    disarm(&mut b, 0x7B6, 1);
    disarm(&mut b, 0x7B4, 2);
    assert_eq!(b.r#in(&mut pipe).as_deref(), Ok(&[3; 4][..]));
    // The bit of endpoint 0 is not that of the others.
    b.mcu.set(USBD + 0x800, 0x7B4);
    assert!(b.mcu.try_set(USBD + 0x804, 1 << 1).is_err());
}

/// Section 6.35.10: "A disabled data endpoint will not respond to any traffic
/// from the host." Section 6.35.6: after a USB reset "all data endpoints are
/// disabled".
#[test]
fn a_disabled_endpoint_does_not_respond() {
    let mut b = Bench::attached();
    assert_eq!([EPINEN, EPOUTEN].map(|register| b.mcu.get(register)), [1, 1]);
    assert_eq!(b.r#in(&mut pipe()), Err(Failure::Timeout));
    assert_eq!(b.out(&mut pipe(), &[1]), Err(Failure::Timeout));
    let mut b = configured();
    assert_eq!([EPINEN, EPOUTEN].map(|register| b.mcu.get(register)), [1 | IN; 2]);
    assert_eq!(b.r#in(&mut pipe()), Err(Failure::Nak));
    b.run(async |mut host| host.reset().await);
    assert_eq!([EPINEN, EPOUTEN].map(|register| b.mcu.get(register)), [1, 1]);
}

/// Section 6.35.10: a halted endpoint answers STALL, and "The format of the
/// returned 16-bit value can be copied as is, as a response to a
/// GetStatusEndpoint request". "Enabling or disabling an endpoint will not
/// change its halted state. However, a USB reset will disable and clear the
/// halted state of all data endpoints."
#[test]
fn a_halted_endpoint_answers_stall() {
    for is_in in [true, false] {
        let mut b = configured();
        let io = if is_in { IO } else { 0 };
        let halted = if is_in { HALTED_IN } else { HALTED_OUT };
        let ask = |b: &mut Bench| {
            if is_in { b.r#in(&mut pipe()).map(|_| ()) } else { b.out(&mut pipe(), &[1]) }
        };
        b.mcu.set(EPSTALL, STALL | io | u32::from(N));
        let statuses = |b: &mut Bench| -> Vec<u32> {
            [HALTED_IN, HALTED_OUT].map(|first| b.mcu.get(first + 4 * u32::from(N))).into()
        };
        assert_eq!(statuses(&mut b), [u32::from(is_in), u32::from(!is_in)]);
        assert_eq!(ask(&mut b), Err(Failure::Stall));
        for enabled in [1, 1 | IN] {
            b.mcu.set(EPINEN, enabled);
            b.mcu.set(EPOUTEN, enabled);
        }
        assert_eq!(ask(&mut b), Err(Failure::Stall));
        b.mcu.set(EPSTALL, io | u32::from(N));
        assert_eq!(ask(&mut b), Err(Failure::Nak));
        b.mcu.set(EPSTALL, STALL | io | u32::from(N));
        b.run(async |mut host| host.reset().await);
        assert_eq!(b.mcu.get(halted + 4 * u32::from(N)), 0);
        assert!(b.mcu.try_get(EPSTALL).is_err());
    }
}

/// Section 6.35.10: endpoint 0 "can also be enabled and/or halted using the
/// same mechanisms, but due to USB specification, receiving a SETUP will
/// override its state".
#[test]
fn a_setup_ends_the_halt_of_endpoint_0() {
    let mut b = Bench::attached();
    b.mcu.set(EPSTALL, STALL | IO);
    b.mcu.set(EPSTALL, STALL);
    let mut control = Endpoint::new(0, 0);
    assert_eq!(b.r#in(&mut control), Err(Failure::Stall));
    assert_eq!(b.out(&mut control, &[]), Err(Failure::Stall));
    b.setup([0x80, 0, 0, 0, 0, 0, 2, 0]).unwrap();
    assert_eq!((b.mcu.get(HALTED_IN), b.mcu.get(HALTED_OUT)), (0, 0));
    control.toggle = DataPid::Data1;
    assert_eq!(b.r#in(&mut control), Err(Failure::Nak));
}

/// Section 6.35.13.93: DTOGGLE reads as the toggle of the endpoint that a write
/// with VALUE 0 has selected, and a write with VALUE 1 or 2 has it be DATA0 or
/// DATA1. "The USBD controller automatically toggles DATA0/DATA1 PIDs for every
/// bulk/interrupt transaction" (section 6.35.10).
#[test]
fn dtoggle_reads_and_sets_the_data_toggle() {
    let mut b = configured();
    assert_eq!(b.mcu.get(DTOGGLE), DATA0);
    let n = IO | u32::from(N);
    b.mcu.set(DTOGGLE, n);
    assert_eq!(b.mcu.get(DTOGGLE), n | DATA0);
    let mut own = pipe();
    send(&mut b, &[1]);
    assert_eq!(b.r#in(&mut own), Ok(vec![1]));
    b.wait(Time::from_us(5));
    assert_eq!(b.mcu.get(DTOGGLE), n | DATA1);
    b.mcu.set(DTOGGLE, n | DATA0);
    assert_eq!(b.mcu.get(DTOGGLE), n | DATA0);
    send(&mut b, &[2]);
    assert_eq!(b.r#in(&mut pipe()), Ok(vec![2]));
    // The toggle of the OUT endpoint is DATA0 already.
    b.mcu.set(DTOGGLE, u32::from(N) | DATA0);
    let fault = b.refused(DTOGGLE, u32::from(N) | DATA1);
    assert!(fault.contains("without selecting"), "{fault}");
    assert!(b.mcu.try_set(DTOGGLE, n | 3 << 8).is_err());
}

/// Section 6.35.10: "A repeated transaction is detected by re-using the same
/// PID as previous transaction". The device acknowledges it and drops the data,
/// as USB 2.0 section 8.6.3 has it.
#[test]
fn a_repeated_out_is_dropped() {
    let mut b = configured();
    b.mcu.set(SIZE, 0);
    assert_eq!(b.out(&mut pipe(), &[1; 8]), Ok(()));
    b.wait(Time::from_us(5));
    assert!(b.took(EPDATA));
    b.mcu.set(SIZE, 0);
    assert_eq!(b.out(&mut pipe(), &[1; 8]), Ok(()));
    b.wait(Time::from_us(5));
    assert!(!b.took(EPDATA));
}

/// Section 6.35.10: the buffer must be "32-bit aligned in memory". The document
/// says nothing of new data for an IN whose last data is still to be taken.
#[test]
fn a_transfer_that_the_document_does_not_have_is_a_fault() {
    let mut b = configured();
    send(&mut b, &[1; 4]);
    let fault = b.refused(STARTEPIN, 1);
    assert!(fault.contains("before the host has taken"), "{fault}");
    let mut b = configured();
    b.mcu.set(EPIN, RAM + 2);
    b.mcu.set(EPIN + MAXCNT, 4);
    let fault = b.refused(STARTEPIN, 1);
    assert!(fault.contains("not aligned"), "{fault}");
}

/// Sections 6.35.13.97 and 6.35.13.100: nrfx writes both registers as it
/// enables the USBD.
#[test]
fn the_registers_of_the_isochronous_endpoints_hold_their_values() {
    let mut b = Bench::ready();
    for (register, value, reserved) in [(ISOSPLIT, 0x80, 1), (ISOINCONFIG, 1, 2)] {
        b.mcu.set(register, value);
        assert_eq!(b.mcu.get(register), value);
        assert!(b.mcu.try_set(register, reserved).is_err());
    }
    assert!(b.refused(EPINEN, 1 << 9).contains("reserved bit"));
}

/// nrfx's `nrf_usbd_task_trigger` reads the task back after it wrote it.
#[test]
fn a_task_of_the_usbd_reads_as_0() {
    let mut b = configured();
    b.mcu.set(EPIN, RAM);
    b.mcu.set(STARTEPIN, 1);
    assert_eq!(b.mcu.get(STARTEPIN), 0);
}

/// Every endpoint has registers, bits and events of its own.
#[test]
fn every_endpoint_moves_data_both_ways() {
    let mut b = Bench::attached();
    b.mcu.set(EPINEN, 0xFF);
    b.mcu.set(EPOUTEN, 0xFF);
    for n in 1..8 {
        b.mcu.set(SIZE_EPOUT0 + 4 * n, 0);
    }
    for n in 1..8_u32 {
        let mut pipe = Endpoint::new(0, n as u8);
        assert_eq!(b.out(&mut pipe, &[n as u8; 12]), Ok(()));
        b.wait(Time::from_us(5));
        assert_eq!(b.mcu.get(EPDATASTATUS), 1 << (16 + n));
        for (channel, task, end) in
            [(EPOUT0, STARTEPOUT0, ENDEPOUT0), (EPIN0, STARTEPIN0, ENDEPIN0)]
        {
            b.mcu.set(channel + CHANNEL * n, RAM + 64 * n);
            b.mcu.set(channel + CHANNEL * n + MAXCNT, 12);
            b.mcu.set(task + 4 * n, 1);
            b.wait(Time::from_us(1));
            assert!(b.took(end + 4 * n));
        }
        let mut pipe = Endpoint::new(0, n as u8);
        assert_eq!(b.r#in(&mut pipe), Ok(vec![n as u8; 12]));
        b.wait(Time::from_us(5));
        b.mcu.set(EPDATASTATUS, u32::MAX);
    }
    b.assert_clean();
}
