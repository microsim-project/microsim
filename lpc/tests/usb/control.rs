//! Endpoint 0, and the address: section 40.8.2.

use super::*;

const GET_DESCRIPTOR: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];

/// Table 751: "If a SETUP token is received and acknowledged by the device,
/// this bit is set. As long as this bit is set, all received IN and OUT tokens
/// will be NAKed by hardware." Table 759: EP0OUT is set if "a SETUP packet is
/// successfully received". Table 763: "the hardware will only read the SETUP
/// bytes buffer address offset".
#[test]
fn a_setup_is_stored_and_holds_the_data_stage_back() {
    let mut b = Usb::attached();
    b.write(word_of(0, 1), entry(DISABLED | STALL, 3, REQUEST));
    b.write(word_of(0, 0), entry(ACTIVE, 64, BUFFER));
    b.write(word_of(1, 0), entry(ACTIVE, 5, BUFFER));
    b.ram_put(BUFFER, b"hello");
    b.try_setup(GET_DESCRIPTOR).unwrap().unwrap();
    assert_eq!(b.ram(REQUEST, 8), GET_DESCRIPTOR);
    assert_eq!((b.status(), b.interrupts()), (SETUP, 1));
    assert_eq!(b.r#in(&mut control()), Err(Failure::Nak));
    assert_eq!(b.out(&mut control(), &[]), Err(Failure::Nak));
    assert_eq!(b.interrupts(), 0);

    b.write(DEVCMDSTAT, ON | SETUP);
    assert_eq!(b.status(), 0);
    assert_eq!(b.r#in(&mut control()), Ok(b"hello".to_vec()));
    b.assert_clean();
}

/// Table 751 says that "all received IN and OUT tokens will be NAKed" while
/// SETUP is set, and then how the tokens "to the CTRL EP0" are handled without
/// it. Here it is only about those.
#[test]
fn a_setup_does_not_hold_the_other_endpoints_back() {
    let mut b = Usb::attached();
    b.write(word_of(3, 0), entry(ACTIVE, 1, BUFFER));
    b.try_setup([0; 8]).unwrap().unwrap();
    assert_eq!(b.status(), SETUP);
    assert_eq!(b.r#in(&mut Endpoint::new(0, 1)), Ok(vec![0]));
}

/// USB 2.0 section 8.4.6.4: a device takes every SETUP, so that a second one
/// replaces the first.
#[test]
fn a_setup_is_taken_while_the_last_one_waits() {
    let mut b = Usb::attached();
    b.write(word_of(0, 0), entry(STALL, 0, BUFFER));
    b.try_setup([1; 8]).unwrap().unwrap();
    b.try_setup([2; 8]).unwrap().unwrap();
    assert_eq!(b.ram(REQUEST, 8), [2; 8]);
}

/// Table 763: "the hardware resets the endpoint toggle to one for both
/// directions when a setup token is received". Table 762 has the toggles.
#[test]
fn a_setup_sets_both_toggles_of_endpoint_0() {
    let mut b = Usb::attached();
    assert_eq!(b.read(EPTOGGLE), 0);
    b.setup();
    assert_eq!(b.read(EPTOGGLE), 0b11);
    b.write(word_of(1, 0), entry(ACTIVE, 1, BUFFER));
    b.r#in(&mut control()).unwrap();
    assert_eq!(b.read(EPTOGGLE), 0b01);
    b.setup();
    assert_eq!(b.read(EPTOGGLE), 0b11);
}

/// Table 763: for endpoint 0 "the hardware will not clear the ACTIVE bit after
/// transfer is done", but NBytes and the offset are updated. Figure 149 has the
/// last packet's word with Stall set, by which the next token gets a STALL.
#[test]
fn endpoint_0_keeps_active_and_stalls_after_the_last_packet() {
    let mut b = Usb::attached();
    b.setup();
    let mut data = control();
    b.write(word_of(1, 0), entry(ACTIVE | STALL, 70, BUFFER));
    b.ram_put(BUFFER, &[7; 70]);
    assert_eq!(b.r#in(&mut data), Ok(vec![7; 64]));
    assert_eq!((b.interrupts(), b.read(word_of(1, 0))), (0, entry(ACTIVE | STALL, 6, BUFFER + 64)));
    assert_eq!(b.r#in(&mut data), Ok(vec![7; 6]));
    assert_eq!((b.interrupts(), b.read(word_of(1, 0))), (2, entry(ACTIVE | STALL, 0, BUFFER + 64)));
    assert_eq!(b.r#in(&mut data), Err(Failure::Stall));
    assert_eq!(b.error(), 0xA);

    // The status stage, for which a buffer of no bytes will do.
    let mut status = control();
    b.write(word_of(0, 0), entry(ACTIVE, 0, BUFFER));
    assert_eq!(b.out(&mut status, &[]), Ok(()));
    assert_eq!((b.interrupts(), b.read(word_of(0, 0))), (1, entry(ACTIVE, 0, BUFFER)));
    assert_eq!(b.out(&mut status, &[]), Err(Failure::Nak));
    b.assert_clean();
}

/// Table 763: "If a short packet is received on an OUT endpoint, the active bit
/// will be cleared and the NBytes value indicates the remaining buffer space".
/// For endpoint 0 the bit stays.
#[test]
fn an_out_to_endpoint_0_is_stored() {
    let mut b = Usb::attached();
    b.setup();
    let mut data = control();
    b.write(word_of(0, 0), entry(ACTIVE, 64, BUFFER));
    assert_eq!(b.out(&mut data, &[1, 2, 3, 4, 5]), Ok(()));
    assert_eq!(b.ram(BUFFER, 6), [1, 2, 3, 4, 5, 0]);
    assert_eq!((b.interrupts(), b.read(word_of(0, 0))), (1, entry(ACTIVE, 59, BUFFER)));
    assert_eq!(b.out(&mut data, &[6]), Err(Failure::Nak));
    // The program gives it the next buffer.
    b.write(word_of(0, 0), entry(ACTIVE, 64, BUFFER + 64));
    assert_eq!(b.out(&mut data, &[6]), Ok(()));
    assert_eq!(b.ram(BUFFER + 64, 1), [6]);
}

/// Table 763, of endpoint 0: "When the toggle reset bit is set, the data toggle
/// is updated with the value programmed in this bit", TV.
#[test]
fn the_toggle_of_endpoint_0_can_be_set_to_either_value() {
    let mut b = Usb::attached();
    b.setup();
    for (value, pid, after) in [(0, DataPid::Data0, 0b11), (RF_TV, DataPid::Data1, 0b01)] {
        b.write(word_of(1, 0), entry(ACTIVE | TR | value, 1, BUFFER));
        let mut data = Endpoint { toggle: pid, ..control() };
        assert_eq!(b.r#in(&mut data), Ok(vec![0]));
        assert_eq!(b.read(EPTOGGLE), after);
        assert_eq!(b.read(word_of(1, 0)) & TR, 0);
    }
}

/// Table 751: with INTONNAK_CO or INTONNAK_CI, "Both acknowledged and NAKed
/// packets generate interrupts". Table 752: 0x9 is "Sent/Received NAK".
#[test]
fn a_nak_of_endpoint_0_interrupts_if_asked_to() {
    let mut b = Usb::attached();
    b.setup();
    for (intonnak, interrupts) in [(0, [0, 0]), (1 << 14, [1, 0]), (1 << 15, [0, 2])] {
        b.write(DEVCMDSTAT, ON | intonnak);
        assert_eq!(b.out(&mut control(), &[1]), Err(Failure::Nak));
        let out = b.interrupts();
        assert_eq!(b.r#in(&mut control()), Err(Failure::Nak));
        assert_eq!([out, b.interrupts()], interrupts);
        assert_eq!(b.error(), 0x9);
    }
}

/// Table 751: "the software must program the new address before completing the
/// status phase of the SetAddress control request", so that the phase still has
/// the old one.
#[test]
fn a_new_address_counts_after_the_status_stage() {
    let mut b = Usb::attached();
    b.setup();
    b.write(DEVCMDSTAT, ON | 0x25);
    assert_eq!(b.read(DEVCMDSTAT) & 0x7F, 0x25);
    b.write(word_of(1, 0), entry(ACTIVE, 0, BUFFER));
    let mut other = Endpoint { address: 0x25, ..control() };
    assert_eq!(b.r#in(&mut other), Err(Failure::Timeout));
    // Another endpoint has no part in it.
    b.write(word_of(3, 0), entry(ACTIVE, 1, BUFFER));
    assert_eq!(b.r#in(&mut Endpoint::new(0, 1)), Ok(vec![0]));
    assert_eq!(b.r#in(&mut control()), Ok(vec![]));
    b.write(word_of(1, 0), entry(ACTIVE, 0, BUFFER));
    assert_eq!(b.r#in(&mut control()), Err(Failure::Timeout));
    b.setup_of(0x25);
    assert_eq!(b.r#in(&mut other), Ok(vec![]));

    b.interrupts();
    // "On a bus reset the device will automatically go to the default state
    // (unconfigured and responding to address 0)."
    b.run(async |mut host| host.reset().await);
    assert_eq!((b.status(), b.interrupts()), (DRES_C, DEV_INT));
    b.setup();
}

impl Usb {
    /// Have the host send a request to the device `address`.
    fn setup_of(&mut self, address: u8) {
        self.run(async move |mut host| host.setup(&mut Endpoint::new(address, 0), [0; 8]).await)
            .unwrap();
        self.write(DEVCMDSTAT, ON | SETUP | u32::from(address));
        self.interrupts();
    }
}

/// Table 751: "If this bit is set, the hardware will start responding on
/// packets for function address DEV_ADDR."
#[test]
fn a_device_that_is_not_enabled_does_not_respond() {
    let mut b = Usb::attached();
    b.write(DEVCMDSTAT, ON & !DEV_EN);
    assert_eq!(b.try_setup([0; 8]).unwrap(), Err(Failure::Timeout));
    assert_eq!(b.interrupts(), 0);
}
