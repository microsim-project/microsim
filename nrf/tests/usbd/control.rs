//! Control transfers. Section 6.35.9.

use microsim_devices::usb::descriptor::DEVICE;

use super::*;

const GET_DEVICE: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];
/// A request of a vendor's, with data to the device and from it, and without.
const WRITE_80: [u8; 8] = [0x40, 0x11, 0x34, 0x12, 0x78, 0x56, 80, 0];
const WRITE_NONE: [u8; 8] = [0x40, 0x12, 0, 0, 0, 0, 0, 0];
const READ_NONE: [u8; 8] = [0xC0, 0x13, 0, 0, 0, 0, 0, 0];

/// Send `data` as the next IN of endpoint 0.
fn data_start(b: &mut Bench, data: &[u8]) {
    b.ram_put(RAM, data);
    b.mcu.set(EPIN0, RAM);
    b.mcu.set(EPIN0 + MAXCNT, data.len() as u32);
    b.mcu.set(STARTEPIN0, 1);
}

/// Section 6.35.9: "After receiving the SETUP token, the USB controller will
/// not accept (NAK) any incoming IN or OUT tokens until the software has [...]
/// prepared for the next stage". The request is in the registers from
/// BMREQUESTTYPE on.
#[test]
fn a_setup_is_acknowledged_and_waits_for_firmware() {
    let mut b = Bench::attached();
    assert_eq!(b.setup(WRITE_80), Ok(()));
    assert!(b.took(EP0SETUP));
    let request: Vec<u32> = (0..8).map(|n| b.mcu.get(BMREQUESTTYPE + 4 * n)).collect();
    assert_eq!(request, [0x40, 0x11, 0x34, 0x12, 0x78, 0x56, 80, 0]);
    let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    assert_eq!(b.out(&mut pipe, &[1; 64]), Err(Failure::Nak));
    b.assert_clean();
}

/// Section 6.35.9.1, figure 204: STARTEPIN0 gives STARTED with bit 0 of
/// EPSTATUS, then ENDEPIN0, and EP0DATADONE once the host has acknowledged the
/// data. EP0STATUS then lets the status stage complete.
#[test]
fn a_control_read_sends_the_data_that_easydma_fetched() {
    let mut b = Bench::attached();
    b.setup(GET_DEVICE).unwrap();
    let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
    for (n, data) in [&[7; 64][..], &[1, 2, 3]].into_iter().enumerate() {
        data_start(&mut b, data);
        b.wait(Time::from_us(1));
        assert_eq!(
            [STARTED, ENDEPIN0, EP0DATADONE].map(|event| b.took(event)),
            [true, true, false]
        );
        assert_eq!(b.mcu.get(EPSTATUS), 1);
        b.mcu.set(EPSTATUS, 1);
        assert_eq!((b.mcu.get(EPSTATUS), b.mcu.get(EPIN0 + AMOUNT)), (0, data.len() as u32));
        assert_eq!(b.r#in(&mut pipe).as_deref(), Ok(data), "{n}");
        b.wait(Time::from_us(5));
        assert!(b.took(EP0DATADONE));
    }
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    pipe.toggle = DataPid::Data1;
    assert_eq!(b.out(&mut pipe, &[]), Err(Failure::Nak));
    b.mcu.set(EP0STATUS, 1);
    assert_eq!(b.out(&mut pipe, &[]), Ok(()));
    b.assert_clean();
}

/// Section 6.35.9.2, figure 206: EP0RCVOUT has the USBD acknowledge the next
/// OUT, EP0DATADONE tells of its data, and STARTEPOUT0 moves it to the RAM.
/// SIZE.EPOUT[0] has the number of bytes (section 6.35.13.81).
#[test]
fn a_control_write_stores_the_data_by_easydma() {
    let mut b = Bench::attached();
    b.setup(WRITE_80).unwrap();
    b.mcu.set(EPOUT0, RAM + 0x100);
    b.mcu.set(EPOUT0 + MAXCNT, 64);
    let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
    let mut stored = Vec::new();
    for data in [&[5; 64][..], &[9; 16]] {
        b.mcu.set(EP0RCVOUT, 1);
        assert_eq!(b.out(&mut pipe, data), Ok(()));
        b.wait(Time::from_us(5));
        assert!(b.took(EP0DATADONE));
        assert_eq!(b.mcu.get(SIZE_EPOUT0), data.len() as u32);
        assert_eq!(b.out(&mut pipe, data), Err(Failure::Nak));
        b.mcu.set(STARTEPOUT0, 1);
        b.wait(Time::from_us(1));
        assert_eq!([STARTED, ENDEPOUT0].map(|event| b.took(event)), [true; 2]);
        assert_eq!(b.mcu.get(EPSTATUS), 1 << 16);
        assert_eq!(b.mcu.get(EPOUT0 + AMOUNT), data.len() as u32);
        stored.extend(b.ram(RAM + 0x100, data.len() as u32));
    }
    assert_eq!(stored, [&[5; 64][..], &[9; 16]].concat());
    pipe.toggle = DataPid::Data1;
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.mcu.set(EP0STATUS, 1);
    assert_eq!(b.r#in(&mut pipe), Ok(vec![]));
    b.assert_clean();
}

/// Figure 206: with the shortcuts from EP0DATADONE to STARTEPOUT0 and from
/// ENDEPOUT0 to EP0RCVOUT, bits 1 and 4 of SHORTS (section 6.35.13.49), a
/// control write needs no firmware between its packets.
#[test]
fn shortcuts_take_the_packets_of_a_control_write() {
    let mut b = Bench::attached();
    b.setup(WRITE_80).unwrap();
    b.mcu.set(EPOUT0, RAM);
    b.mcu.set(EPOUT0 + MAXCNT, 64);
    b.mcu.set(SHORTS, 1 << 1 | 1 << 4);
    b.mcu.set(EP0RCVOUT, 1);
    let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
    for data in [[1; 64], [2; 64], [3; 64]] {
        assert_eq!(b.out(&mut pipe, &data), Ok(()));
        b.wait(Time::from_us(5));
        assert_eq!(b.ram(RAM, 64), data);
    }
    b.assert_clean();
}

/// Section 6.35.9.1: "It is possible to enable a shortcut from the EP0DATADONE
/// event to the EP0STATUS task, typically if the data stage is expected to take
/// a single transfer." It is bit 2 of SHORTS.
#[test]
fn a_shortcut_completes_a_control_read_of_one_packet() {
    let mut b = Bench::attached();
    b.mcu.set(SHORTS, 1 << 2);
    let read = b.try_run_with(
        async |mut host| host.control_read(&mut Endpoint::new(0, 0), GET_DEVICE).await,
        |b| {
            if b.took(EP0SETUP) {
                data_start(b, &[3; 18]);
            }
        },
    );
    assert_eq!(read.unwrap().unwrap(), [3; 18]);
    b.assert_clean();
}

/// Figures 205 and 207: without a data stage EP0STATUS comes right after the
/// SETUP.
#[test]
fn a_request_without_data_only_needs_ep0status() {
    for request in [WRITE_NONE, READ_NONE] {
        let mut b = Bench::attached();
        b.setup(request).unwrap();
        let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
        assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
        b.mcu.set(EP0STATUS, 1);
        assert_eq!(b.r#in(&mut pipe), Ok(vec![]));
        b.wait(Time::from_us(5));
        assert!(!b.took(EP0DATADONE));
        b.assert_clean();
    }
}

/// Section 6.35.9, figure 203: EP0STALL stalls "further traffic (data or status
/// stage) on the control endpoint", up to the next SETUP (USB 2.0 section
/// 8.5.3.4).
#[test]
fn a_stalled_request_ends_with_the_next_setup() {
    let mut b = Bench::attached();
    b.setup(GET_DEVICE).unwrap();
    b.mcu.set(EP0STALL, 1);
    let mut pipe = Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) };
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Stall));
    assert_eq!(b.out(&mut pipe, &[]), Err(Failure::Stall));
    b.setup(GET_DEVICE).unwrap();
    assert_eq!(b.r#in(&mut pipe), Err(Failure::Nak));
    b.assert_clean();
}

/// Section 6.35.9: "The USBD peripheral handles the SetAddress transfer by
/// itself. As a consequence, the software shall not process this command other
/// than updating its state machine [...], nor initiate a status stage. If
/// necessary, the address assigned by the host can be read out from the USBADDR
/// register after the command has been processed." A USB reset clears it
/// (section 6.35.6).
#[test]
fn the_usbd_takes_its_address_by_itself() {
    let mut b = Bench::attached();
    b.run(async |mut host| host.address_set(&mut Endpoint::new(0, 0), 42).await).unwrap();
    assert!(b.took(EP0SETUP));
    assert_eq!(b.mcu.get(USBADDR), 42);
    assert_eq!(b.setup(GET_DEVICE), Err(Failure::Timeout));
    let mut pipe = Endpoint::new(42, 0);
    let setup = async move |mut host: Host| host.setup(&mut pipe, GET_DEVICE).await;
    assert_eq!(b.run(setup), Ok(()));
    b.run(async |mut host| host.reset().await);
    assert_eq!(b.mcu.get(USBADDR), 0);
}

/// See above.
#[test]
fn a_status_stage_by_firmware_for_a_set_address_is_a_fault() {
    let mut b = Bench::attached();
    b.setup([0, 5, 42, 0, 0, 0, 0, 0]).unwrap();
    let fault = b.refused(EP0STATUS, 1);
    assert!(fault.contains("SET_ADDRESS"), "{fault}");
}

/// Section 6.35.7.1: "The USBD will not be able to respond to USB traffic
/// unless HFXO is enabled and stable."
#[test]
fn a_transaction_without_the_hfxo_is_a_fault() {
    let mut b = Bench::attached();
    b.mcu.set(HFCLKSTOP, 1);
    let setup = async |mut host: Host| host.setup(&mut Endpoint::new(0, 0), GET_DEVICE).await;
    let fault = b.try_run_with(setup, |_| {}).unwrap_err().to_string();
    assert!(fault.contains("HFXO"), "{fault}");
}

/// Section 6.35.13.102: MAXCNT is at most 64. Section 4.6: the buffer is in the
/// RAM. A transfer from the OUT endpoint needs data in its buffer.
#[test]
fn a_transfer_that_easydma_cannot_do_is_a_fault() {
    let mut b = Bench::attached();
    assert!(b.refused(EPIN0 + MAXCNT, 65).contains("above 64"));
    b.mcu.set(EPIN0 + MAXCNT, 64);
    assert!(b.refused(STARTEPIN0, 1).contains("outside the RAM"));
    b.mcu.set(EPOUT0, RAM);
    assert!(b.refused(STARTEPOUT0, 1).contains("received nothing"));
}

/// A device descriptor, a configuration without endpoints and a string.
fn descriptor(kind: u8, index: u8) -> Option<Vec<u8>> {
    let device = [18, DEVICE, 0, 2, 0xFF, 0, 0, 64, 0x15, 0x19, 0x0F, 0x52, 0, 1, 0, 1, 0, 1];
    let configuration = [9, 2, 18, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 0, 0xFF, 0, 0, 0];
    match (kind, index) {
        (1, 0) => Some(device.to_vec()),
        (2, 0) => Some(configuration.to_vec()),
        (3, 0) => Some(vec![4, 3, 9, 4]),
        (3, 1) => Some(vec![8, 3, b'n', 0, b'R', 0, b'F', 0]),
        _ => None,
    }
}

/// Firmware that answers GET_DESCRIPTOR from endpoint 0's events, and nothing
/// else.
fn firmware(b: &mut Bench) {
    b.took(USBRESET);
    if b.took(EP0SETUP) {
        let request: Vec<u8> = (0..8).map(|n| b.mcu.get(BMREQUESTTYPE + 4 * n) as u8).collect();
        match request[..2] {
            [0x00, 0x05] => {}
            [0x80, 0x06] => match descriptor(request[3], request[2]) {
                Some(mut data) => {
                    data.truncate(u16::from_le_bytes([request[6], request[7]]).into());
                    data_start(b, &data);
                }
                None => b.mcu.set(EP0STALL, 1),
            },
            _ => b.mcu.set(EP0STALL, 1),
        }
    }
    if b.took(EP0DATADONE) {
        b.mcu.set(EP0STATUS, 1);
    }
}

/// Section 6.35.9 as a whole: a host resets the device, gives it an address and
/// reads its descriptors.
#[test]
fn a_host_enumerates_the_device() {
    let mut b = Bench::ready();
    b.mcu.set(USBPULLUP, 1);
    let found = b.try_run_with(async |mut host| host.enumerate(5).await, firmware);
    let found = found.unwrap().unwrap();
    assert_eq!((found.device.vendor, found.device.product), (0x1915, 0x520F));
    assert_eq!(found.strings[&1], "nRF");
    assert_eq!(b.mcu.get(USBADDR), 5);
    b.assert_clean();
}
