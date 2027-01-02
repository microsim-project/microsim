//! What only the RP2350's controller does. Section and table numbers are those
//! of the RP2350 datasheet, build f6dffdf503a8.

use microsim_proto::usb::Speed;

use super::transfers::*;
use super::*;
use crate::usb::rp2350::*;

const KIND: Kind = Kind::Rp2350;

const EP1_IN_CTRL: u32 = 0x08;
const EP1_OUT_CTRL: u32 = 0x0C;
const EP1_IN: u32 = 0x88;
const EP1_OUT: u32 = 0x8C;
/// Of INTR (table 1328).
const INT_ENDPOINT_ERROR: u32 = 1 << 21;
const INT_RX_SHORT_PACKET: u32 = 1 << 20;

fn levels(bench: &Bench) -> [Level; 2] {
    bench.pads().map(|net| bench.chip.nets().level(net))
}

fn hosting_2350(replies: impl IntoIterator<Item = Reply>) -> (Bench, Log) {
    hosting(KIND, Speed::Full, replies)
}

/// What the host does to answer the data of an IN to endpoint 1 with `packet`.
fn in_answered(bench: &mut Bench, packet: Vec<u8>) {
    let steps = [
        Exchange::Send(token(TokenPid::In, 1)),
        Exchange::Receive,
        Exchange::Send(packet),
        Exchange::Receive,
    ];
    bench.run(async move |mut host| host.exchange(&steps).await);
}

/// Section 12.7.2: "you must clear the MAIN_CTRL.PHY_ISO bit at startup", which
/// "needs to be cleared before the PHY can be used" (section 12.7.2.2.1).
#[test]
fn a_device_whose_phy_is_isolated_does_not_attach() {
    let mut bench = Bench::new(KIND);
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(USB_PWR, VBUS_DETECT | VBUS_DETECT_OVERRIDE_EN);
    bench.set(MAIN_CTRL + SET, CONTROLLER_EN);
    assert_eq!(bench.get(MAIN_CTRL), PHY_ISO | CONTROLLER_EN);
    bench.set(SIE_CTRL, EP0_INT_1BUF | PULLUP_EN);
    bench.wait(Time::from_ms(1));
    assert_eq!(levels(&bench), [Level::Low; 2]);
    bench.set(MAIN_CTRL + CLEAR, PHY_ISO);
    bench.wait(Time::from_us(1));
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 1, "DP is high");
    let error = bench.refused(MAIN_CTRL + SET, PHY_ISO);
    assert!(error.contains("the isolation of the USB PHY (PHY_ISO) on the bus"), "{error}");
}

/// The same of a host, which pulls the lines down either way.
#[test]
fn a_host_whose_phy_is_isolated_finds_no_device() {
    let mut bench = Bench::unplugged(KIND);
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(MAIN_CTRL, PHY_ISO | HOST_NDEVICE | CONTROLLER_EN);
    bench.set(SIE_CTRL, HOST);
    let dp = bench.pads()[0];
    let rails = bench.chip.rails();
    let mut part = bench.chip.sim().component_build("J1", None).on(rails);
    let pulls = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };
    let pull_up = part.driver_add(dp, pulls);
    part.drive(pull_up, Drive::PullUp);
    bench.wait(Time::from_ms(160));
    assert_eq!(bench.get(SIE_STATUS) & SPEED, 0);
}

/// Section 12.7.2.2.1: PULLDOWN_EN "defaults to a 1 to match the reset state of
/// isolation latches in the USB PHY. Pulling the DP and DM pins down by default
/// saves power". No clock runs for that, and the controller is in reset.
#[test]
fn both_lines_are_pulled_down_from_reset_on() {
    let mut bench = Bench { chip: KIND.chip(), host: None };
    assert_eq!(levels(&bench), [Level::Low; 2]);
    bench.chip.release(USBCTRL);
    // The latches of the isolated PHY do not follow.
    bench.set(SIE_CTRL, 0);
    bench.wait(Time::from_us(1));
    assert_eq!(levels(&bench), [Level::Low; 2]);
    bench.set(MAIN_CTRL, 0);
    bench.wait(Time::from_us(1));
    assert_eq!(levels(&bench), [Level::Floating; 2]);
    bench.set(SIE_CTRL, PULLDOWN_EN);
    bench.wait(Time::from_us(1));
    assert_eq!(levels(&bench), [Level::Low; 2]);
    bench.set(SIE_CTRL, 0);
    bench.chip.hold(USBCTRL);
    bench.wait(Time::from_us(1));
    assert_eq!(levels(&bench), [Level::Low; 2]);
}

/// PULLUP_EN and PULLDOWN_EN, which is 1 after reset, would act against each
/// other (table 1312).
#[test]
fn a_device_has_to_switch_its_pull_downs_off() {
    let mut bench = Bench::ready(KIND);
    let error = bench.refused(SIE_CTRL, PULLUP_EN | PULLDOWN_EN);
    let what = "a USB device attached with its pull-downs on (PULLDOWN_EN)";
    assert!(error.contains(what), "{error}");
}

/// The pull-downs are on after reset, so that the controller is on the bus as
/// soon as it is enabled as a host and connected, in either order.
#[test]
fn a_host_can_be_enabled_before_it_is_connected_to_the_phy() {
    let mut bench = Bench::unplugged(KIND);
    bench.set(MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN);
    assert!(bench.refused(SIE_CTRL, HOST).contains("USB_MUXING other than TO_PHY and SOFTCON"));
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(SIE_CTRL, HOST);
    assert!(bench.refused(USB_MUXING, SWAP_DPDM | TO_PHY | SOFTCON).contains("USB_MUXING"));
}

/// Section 12.7.2.2.4: RP2040-E15 is fixed by SIE_RX_BITSTUFF_FIX. Table 1335:
/// EP_TX_ERROR has a "TX error count for each endpoint", of two bits, and
/// "Write to each field to reset the counter to 0". Table 1313: ENDPOINT_ERROR.
#[test]
fn a_corrupted_ack_is_an_error_of_the_endpoint() {
    for (packet, status) in
        [(vec![0xD3], 0), (Packet::Sof { frame: 5 }.to_bytes(), RX_TIMEOUT), (vec![], RX_TIMEOUT)]
    {
        let mut bench = Bench::attached(KIND);
        bench.chip.sim().allow(FindingKind::Protocol);
        bench.put(EP1_IN_CTRL, BULK);
        bench.load(BUFFER, b"abc");
        bench.arm(EP1_IN, FULL | AVAILABLE | 3);
        for errors in [1, 2, 3, 3] {
            if packet.is_empty() {
                let steps = [Exchange::Send(token(TokenPid::In, 1)), Exchange::Receive];
                bench.run(async move |mut host| host.exchange(&steps).await);
                bench.wait(Time::from_us(5));
            } else {
                in_answered(&mut bench, packet.clone());
            }
            assert_eq!(bench.get(EP_TX_ERROR), errors << 2);
            let bits = ENDPOINT_ERROR | ACK_REC | RX_TIMEOUT;
            assert_eq!(bench.get(SIE_STATUS) & bits, ENDPOINT_ERROR | status);
            assert_eq!(bench.get(INTR) & INT_ENDPOINT_ERROR, INT_ENDPOINT_ERROR);
            bench.set(SIE_STATUS, bits);
        }
        assert_eq!(bench.findings(FindingKind::Erratum), 0);
        // The other fields' bits do not count, and either of its own does.
        bench.set(EP_TX_ERROR, !(3 << 2));
        assert_eq!(bench.get(EP_TX_ERROR), 3 << 2);
        bench.set(EP_TX_ERROR, 2 << 2);
        assert_eq!(bench.get(EP_TX_ERROR), 0);
        // The buffer goes with the next IN.
        assert_eq!(bench.r#in(&mut Pipe::new(0, 1)), Ok(b"abc".to_vec()));
        bench.wait(Time::from_us(5));
        assert_eq!((bench.get(EP_TX_ERROR), bench.word(EP1_IN)), (0, 3));
    }
}

/// Table 1336: EP_RX_ERROR has a bit SEQ and a bit TRANSACTION for each
/// endpoint. The SEQ is that of DATA_SEQ_ERROR (table 1313).
#[test]
fn data_with_an_error_is_an_error_of_the_endpoint() {
    let mut bench = Bench::attached(KIND);
    bench.chip.sim().allow(FindingKind::Protocol);
    bench.put(EP1_OUT_CTRL, BULK);
    bench.arm(EP1_OUT, AVAILABLE | 64);
    let mut wrong = data(DataPid::Data0, b"abc");
    wrong[1] ^= 1;
    bench.answer(vec![token(TokenPid::Out, 1), wrong]);
    assert_eq!(bench.get(EP_RX_ERROR), 1 << 2);
    assert_eq!(bench.get(SIE_STATUS) & ENDPOINT_ERROR, ENDPOINT_ERROR);
    bench.answer(vec![token(TokenPid::Out, 1), data(DataPid::Data1, b"abc")]);
    assert_eq!(bench.get(EP_RX_ERROR), 3 << 2);
    bench.answer(vec![token(TokenPid::Setup, 0), data(DataPid::Data1, &REQUEST)]);
    assert_eq!(bench.get(EP_RX_ERROR), 3 << 2 | 2);
    bench.set(EP_RX_ERROR + CLEAR, 1 << 3);
    assert_eq!(bench.get(EP_RX_ERROR), 1 << 2 | 2);
    bench.set(EP_RX_ERROR, 1 << 2 | 2);
    assert_eq!(bench.get(EP_RX_ERROR), 0);
}

/// Section 12.7.2.2.3: the double read "avoids the need to set the AVAILABLE
/// bit in the buffer control register separate to the rest of the buffer
/// information".
#[test]
fn a_device_can_set_available_with_the_rest() {
    let mut bench = Bench::attached(KIND);
    bench.put(EP1_IN_CTRL, BULK);
    bench.put(EP1_IN, FULL | AVAILABLE | 3);
    assert_eq!(bench.findings(FindingKind::SetupTime), 0);
}

/// Section 12.7.2.2.3: "Any bus activity (defined as K or SE0) should cause a
/// wake from suspend, not just a qualified period of resume signalling. This
/// fix is enabled by default and can be disabled".
#[test]
fn any_signalling_wakes_the_device() {
    for (tuning, status) in [(TUNING_RESET, RESUME), (TUNING_RESET & !WAKE_FIX, SUSPENDED)] {
        let mut bench = Bench::attached(KIND);
        bench.chip.sim().allow(FindingKind::Protocol);
        bench.set(LINESTATE_TUNING, tuning);
        bench.run(async |mut host| host.suspend().await);
        bench.wait(Time::from_ms(4));
        assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | RESUME), SUSPENDED);
        // K for a bit time or so.
        let [dp, dm] = bench.pads();
        let rails = bench.chip.rails();
        let mut part = bench.chip.sim().component_build("noise", None).on(rails);
        let lines = [dp, dm].map(|net| part.driver_add(net, Electrical::PLACEHOLDER));
        for (ns, drives) in [(0, [Drive::Low, Drive::High]), (100, [Drive::HighZ; 2])] {
            let at = bench.chip.now() + Time::from_ns(1_000 + ns);
            for (line, drive) in lines.into_iter().zip(drives) {
                bench.chip.driver_schedule(line, drive, at);
            }
        }
        bench.wait(Time::from_us(10));
        assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | RESUME), status);
    }
}

/// Table 1313: RX_SHORT_PACKET is "when the data received is less than
/// configured in the buffer control register. Device: If using double buffered
/// mode on device the buffer select will not be toggled", "to prevent any
/// further transactions on that endpoint until the user has reset the buffer
/// control registers".
#[test]
fn a_short_packet_stops_a_double_buffered_endpoint() {
    for (length, is_short) in [(4, false), (64, true)] {
        let mut bench = Bench::attached(KIND);
        bench.put(EP1_OUT_CTRL, BULK | DOUBLE);
        bench.arm(EP1_OUT, (DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | length);
        let mut pipe = Pipe::new(0, 1);
        bench.out(&mut pipe, b"four").unwrap();
        bench.wait(Time::from_us(5));
        let raised = |bits: u32, bit: u32| bits & bit != 0;
        assert_eq!(raised(bench.get(SIE_STATUS), RX_SHORT_PACKET), is_short);
        assert_eq!(raised(bench.get(INTR), INT_RX_SHORT_PACKET), is_short);
        let next = bench.out(&mut pipe, b"more");
        assert_eq!(next, if is_short { Err(Failure::Nak) } else { Ok(()) });
        assert_eq!(bench.word(EP1_OUT) >> 16 & FULL != 0, !is_short);
    }
}

/// Section 12.7.2.2.3: "For EP0 this is controlled by
/// SIE_CTRL.EP0_STOP_ON_SHORT_PACKET".
#[test]
fn a_short_packet_stops_endpoint_0_if_firmware_says_so() {
    for (stop, next) in [(0, Ok(())), (EP0_STOP_ON_SHORT_PACKET, Err(Failure::Nak))] {
        let mut bench = Bench::attached(KIND);
        bench.set(SIE_CTRL + SET, EP0_DOUBLE_BUF | stop);
        bench.arm(EP0_OUT, (DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | 64);
        let mut pipe = Pipe::new(0, 0);
        bench.out(&mut pipe, b"four").unwrap();
        bench.wait(Time::from_us(5));
        assert_eq!(bench.get(SIE_STATUS) & RX_SHORT_PACKET, RX_SHORT_PACKET);
        assert_eq!(bench.out(&mut pipe, b"more"), next);
    }
}

/// Table 1313: with a short packet, "Host: the current transfer will be stopped
/// early". It has a host raise TRANS_COMPLETE for LAST_BUFF and for an empty
/// packet.
#[test]
fn a_short_packet_ends_a_transfer_of_the_host() {
    for control in [BULK, BULK & !(1 << 29) | DOUBLE | PER_TWO] {
        let (mut bench, log) = hosting_2350([data_in(DataPid::Data0, b"end")]);
        bench.put(EPX_CTRL, control);
        bench.put(EPX, (DATA1 | AVAILABLE | 64) << 16 | AVAILABLE | 64);
        bench.start(RECEIVE_DATA);
        bench.wait(Time::from_us(200));
        assert_eq!(heard(&log), [sent(TokenPid::In, None), acked()]);
        assert_eq!(bench.word(EPX) & 0xFFFF, FULL | 3);
        assert_eq!(bench.get(BUFF_STATUS), 1);
        assert_eq!(bench.status(), RX_SHORT_PACKET);
    }
}

/// Section 12.7.2.1: the RP2350 fixes RP2040-E4, by which the "USB host writes
/// to upper half of buffer status in single buffered mode".
#[test]
fn every_status_of_a_single_buffered_transfer_is_in_the_lower_half() {
    let replies = [data_in(DataPid::Data0, &[1; 64]), data_in(DataPid::Data1, &[2; 64])];
    let (mut bench, _) = hosting_2350(replies);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, AVAILABLE | 64);
    bench.start(RECEIVE_DATA);
    bench.wait(Time::from_us(80));
    assert_eq!(bench.word(EPX), FULL | 64);
    bench.set(BUFF_STATUS, 1);
    bench.arm(EPX, LAST | DATA1 | AVAILABLE | 64);
    bench.wait(Time::from_us(80));
    assert_eq!(bench.word(EPX), FULL | LAST | DATA1 | 64);
    assert_eq!((bench.get(BUFF_STATUS), bench.get(BUFF_CPU_SHOULD_HANDLE)), (1, 0));
    assert_eq!(bench.status(), TRANS_COMPLETE);
}

/// Table 1320 and section 12.7.2.2.2: STOP_EPX_ON_NAK will "Stop polling epx
/// when a nak is received", with EPX_STOPPED_ON_NAK and its interrupt. That
/// RETRY_COUNT has the NAKs of the transfer is the model's choice.
#[test]
fn a_nak_can_stop_a_transfer() {
    let (mut bench, log) = hosting_2350([NAK, NAK, ACK, NAK, ACK]);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.set(NAK_POLL, 1 << 16);
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(200));
    assert_eq!(bench.get(NAK_POLL), 2 << 10 | 1 << 16);
    assert_eq!(bench.status(), NAK_REC | ACK_REC | TRANS_COMPLETE);

    log.lock().unwrap().clear();
    bench.set(NAK_POLL + SET, STOP_EPX_ON_NAK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(200));
    assert_eq!(heard(&log).len(), 1);
    let stopped = EPX_STOPPED_ON_NAK | STOP_EPX_ON_NAK | 1 << 10 | 1 << 16;
    assert_eq!((bench.get(NAK_POLL), bench.get(INTR) >> 23), (stopped, 1));
    assert_eq!(bench.status(), NAK_REC);
    assert_eq!(bench.word(EPX), FULL | LAST | AVAILABLE | 3);
    bench.set(NAK_POLL + CLEAR, EPX_STOPPED_ON_NAK);
    assert_eq!((bench.get(NAK_POLL), bench.get(INTR) >> 23), (stopped & !EPX_STOPPED_ON_NAK, 0));
    // It can go on from there.
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(200));
    assert_eq!(bench.status(), ACK_REC | TRANS_COMPLETE);
}

/// Table 1320: RETRY_COUNT has ten bits, in two fields.
#[test]
fn the_count_of_naks_is_in_two_fields() {
    let (mut bench, _) = hosting_2350(vec![NAK; 200]);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.set(NAK_POLL, 0);
    bench.start(SEND_DATA);
    bench.wait(Time::from_us(1_000));
    bench.set(SIE_CTRL + SET, STOP_TRANS);
    bench.wait(Time::from_us(50));
    let status = bench.get(NAK_POLL);
    let naks = status >> 28 << 6 | status >> 10 & 0x3F;
    assert!((65..200).contains(&naks), "{naks}");
}

/// The same field. That the count stays at the most it has is the model's
/// choice.
#[test]
fn the_count_of_naks_stops_at_its_end() {
    let (mut bench, log) = hosting_2350(vec![NAK; 4_000]);
    bench.put(EPX_CTRL, BULK);
    bench.put(EPX, FULL | LAST | AVAILABLE | 3);
    bench.set(NAK_POLL, 0);
    bench.start(SEND_DATA);
    bench.wait(Time::from_ms(15));
    assert!(heard(&log).len() > 1_024);
    assert_eq!(bench.get(NAK_POLL), 0xF << 28 | 0x3F << 10);
}

/// Tables 1332 and 1333: the "free-running PHY clock counter @48MHz", of 21
/// bits, and its value "when last SOF event occurred". Frames are 1 ms apart,
/// 48000 of its cycles.
#[test]
fn the_time_of_a_frame_is_in_cycles_of_48_megahertz() {
    let mut bench = Bench::attached(KIND);
    let mut frames = vec![];
    for frame in 1..=2 {
        bench.run(async move |mut host| {
            host.exchange(&[Exchange::Send(Packet::Sof { frame }.to_bytes())]).await
        });
        let (at, now) = (bench.get(SOF_TIMESTAMP_LAST), bench.get(SOF_TIMESTAMP_RAW));
        let since = now.wrapping_sub(at) & 0x1F_FFFF;
        assert!(since < 48 * 10, "{since}");
        frames.push((now, bench.chip.now()));
        bench.wait(Time::from_ms(1));
    }
    let cycles = frames[1].0.wrapping_sub(frames[0].0) & 0x1F_FFFF;
    let span = (frames[1].1 - frames[0].1).as_ps() * 48 / 1_000_000;
    assert!(u64::from(cycles).abs_diff(span) <= 1, "{cycles} {span}");
    bench.set(SIE_CTRL + CLEAR, PULLUP_EN);
    bench.chip.write(clocks(KIND).usb_ctrl, Size::Word, 0).unwrap();
    let error = bench.chip.read(REGS + SOF_TIMESTAMP_RAW, Size::Word).unwrap_err().to_string();
    assert!(error.contains("SOF_TIMESTAMP_RAW without a clk_usb of 48 MHz"), "{error}");
}

/// Table 1332: COUNT is bits 20 to 0, so that it starts again after 43.69 ms.
#[test]
fn the_counter_of_the_phy_clock_has_21_bits() {
    assert_eq!(timestamp(Time::from_ms(30)), 1_440_000);
    assert_eq!(timestamp(Time::from_us(43_691)), 43_691 * 48 - (1 << 21));
}

/// Erratum RP2350-E12 is the RP2040's E16.
#[test]
fn a_slow_system_clock_is_a_finding_by_its_own_erratum() {
    let mut bench = Bench::attached(KIND);
    bench.chip.sim().allow(FindingKind::Erratum);
    bench.chip.write(clocks(KIND).sys_ctrl, Size::Word, 0).unwrap();
    bench.setup(REQUEST);
    let findings = bench.chip.findings();
    assert!(findings.iter().any(|finding| finding.by.starts_with("RP2350-E12")), "{findings:?}");
}

/// Tables 1322, 1325, 1327 and 1337. The module lists what is not modelled.
#[test]
fn what_else_the_rp2350_adds_is_not_modelled() {
    let mut bench = Bench::new(KIND);
    for (offset, value, what) in [
        (USB_MUXING, USBPHY_AS_GPIO, "the USB pins as GPIOs (USBPHY_AS_GPIO)"),
        (USBPHY_DIRECT_OVERRIDE, 1 << 16, "the direct control of the USB PHY"),
        (LINESTATE_TUNING, 1 << 2, "the delays of the USB controller for hubs"),
        (DEV_SM_WATCHDOG, 1 << 18, "the watchdog of the USB device's state machine"),
    ] {
        let error = bench.refused(offset, value);
        assert!(error.contains(what), "{error}");
    }
    let error = bench.chip.read(REGS + SM_STATE, Size::Word).unwrap_err().to_string();
    assert!(error.contains("the state of the USB controller's modules (SM_STATE)"), "{error}");
    for (offset, value, held) in [
        (LINESTATE_TUNING, 0xFFFF_FFF8, 0xFF8),
        // RESET and LIMIT, and FIRED, which a write of 1 clears.
        (DEV_SM_WATCHDOG, 1 << 20 | 1 << 19 | 0x3_FFFF, 1 << 19 | 0x3_FFFF),
        (SOF_TIMESTAMP_LAST, 5, 0),
    ] {
        bench.set(offset, value);
        assert_eq!(bench.get(offset), held, "{offset:#x}");
    }
}
