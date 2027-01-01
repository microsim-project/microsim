//! Tests cite the Device Class Definition for Human Interface Devices, version
//! 1.11 (HID 1.11), and the USB 2.0 specification of 27 April 2000.

use microsim_core::sim::net::SourceId;
use microsim_core::sim::{Sim, Stop};
use microsim_proto::usb::transaction::{Endpoint, Failure, Host};

use super::*;

const fn ms(ms: u64) -> Time {
    Time::from_ms(ms)
}

type Running<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// A keyboard on the port of a host, which has its pull-downs.
struct Bench {
    sim: Sim,
    keyboard: Keyboard,
    pins: Pins,
    vbus: SourceId,
    connection: Connection,
    /// The host, once the keyboard is connected.
    host: Option<Host>,
    /// Endpoints 0 and 1 as the host sees them.
    control: Endpoint,
    reports: Endpoint,
}

impl Bench {
    fn new(speed: Speed) -> Bench {
        let mut sim = Sim::new();
        let rails = sim.supply_add("3V3", "GND", 3.3);
        let vcc = sim.net_add("VBUS");
        let vbus = sim.source_add(vcc, rails.gnd, 5.0);
        let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
        let mut bench = sim.component_build("bench", None).on(rails);
        for net in [pins.dp, pins.dm] {
            let pull = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
            let driver = bench.driver_add(net, pull);
            bench.drive(driver, Drive::PullDown);
        }
        let connection = Connection::new(&mut bench, pins, "a USB host").with_speed(speed);
        let mut part = sim.component_build("J1", None).on(Rails { vcc, gnd: rails.gnd });
        part.power_from(vcc, rails.gnd);
        let keyboard = add(&mut part, pins, speed);
        let max_packet = if speed == Speed::Low { 8 } else { 64 };
        let [control, reports] =
            [0, 1].map(|number| Endpoint { max_packet, ..Endpoint::new(0, number) });
        Bench { sim, keyboard, pins, vbus, connection, host: None, control, reports }
    }

    /// One that the host has reset, and given address 5 and configuration 1.
    fn configured(speed: Speed) -> Bench {
        let mut bench = Bench::new(speed);
        bench.reset();
        bench.write([0x00, 5, 5, 0, 0, 0, 0, 0], &[]).unwrap();
        (bench.control.address, bench.reports.address) = (5, 5);
        bench.write([0x00, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
        bench
    }

    /// Have the host do something, and wait until it has.
    fn host<T: Send + 'static>(
        &mut self,
        act: impl for<'a> FnOnce(&'a mut Host, TaskCx) -> Running<'a, T> + Send + 'static,
    ) -> T {
        let (host, connection) = (self.host.take(), self.connection);
        let mut builder = self.sim.component_build("script", None);
        let done = builder.spawn(move |cx| async move {
            let mut host = host.unwrap_or_else(|| Host::connect(cx, connection));
            let result = act(&mut host, cx).await;
            cx.stop();
            (host, result)
        });
        let limit = self.sim.now() + ms(5000);
        assert_eq!(self.sim.run_until(limit), Ok(Stop::Requested));
        let (host, result) = self.sim.result_take(&done).expect("the host is done");
        self.host = Some(host);
        result
    }

    fn reset(&mut self) {
        self.sim.advance_to(self.sim.now() + Time::from_us(10)).unwrap();
        self.host(|host, _| Box::pin(host.reset()));
        (self.control.address, self.reports.address) = (0, 0);
        self.frames(1);
    }

    /// Let `count` frames pass.
    fn frames(&mut self, count: u64) {
        self.host(move |host, cx| {
            Box::pin(async move {
                for frame in 0..count {
                    host.sof((frame % 0x800) as u16).await;
                    cx.delay(ms(1) - Time::from_us(10)).await;
                }
            })
        });
    }

    fn setup(&mut self, request: [u8; 8]) {
        let mut endpoint = self.control;
        self.control = self.host(move |host, _| {
            Box::pin(async move {
                host.setup(&mut endpoint, request).await.unwrap();
                endpoint
            })
        });
    }

    /// An IN to endpoint 0 or 1.
    fn r#in(&mut self, number: u8) -> Result<Vec<u8>, Failure> {
        let mut endpoint = if number == 0 { self.control } else { self.reports };
        let (endpoint, result) = self.host(move |host, _| {
            Box::pin(async move {
                let result = host.r#in(&mut endpoint).await;
                (endpoint, result)
            })
        });
        *(if number == 0 { &mut self.control } else { &mut self.reports }) = endpoint;
        result
    }

    /// An OUT to endpoint 0.
    fn out(&mut self, data: &[u8]) -> Result<(), Failure> {
        let (mut endpoint, data) = (self.control, data.to_vec());
        let (endpoint, result) = self.host(move |host, _| {
            Box::pin(async move {
                let result = host.out(&mut endpoint, &data).await;
                (endpoint, result)
            })
        });
        self.control = endpoint;
        result
    }

    /// A control read.
    fn read(&mut self, request: [u8; 8]) -> Result<Vec<u8>, Failure> {
        self.setup(request);
        let mut data = vec![];
        while data.len() < length(request) {
            let packet = self.r#in(0)?;
            data.extend(&packet);
            if packet.len() < self.control.max_packet {
                break;
            }
        }
        self.control.toggle = DataPid::Data1;
        self.out(&[])?;
        Ok(data)
    }

    /// A control write.
    fn write(&mut self, request: [u8; 8], data: &[u8]) -> Result<(), Failure> {
        self.setup(request);
        for packet in data.chunks(self.control.max_packet) {
            self.out(packet)?;
        }
        self.control.toggle = DataPid::Data1;
        self.r#in(0).map(|status| assert_eq!(status, []))
    }

    fn levels(&mut self) -> [bool; 2] {
        self.sim.advance_to(self.sim.now() + Time::from_us(10)).unwrap();
        let now = self.sim.now();
        self.connection.levels(self.sim.nets(), now).map(|level| level == Level::High)
    }

    fn drives(&self, net: NetId) -> usize {
        self.sim.nets().history(net).len()
    }
}

/// USB 2.0 section 7.1.5.1: a full-speed device pulls up D+, and a low-speed
/// one D-.
#[test]
fn the_pull_up_is_on_d_plus_at_full_speed_and_on_d_minus_at_low_speed() {
    assert_eq!(Bench::new(Speed::Full).levels(), [true, false]);
    assert_eq!(Bench::new(Speed::Low).levels(), [false, true]);
}

#[test]
fn a_keyboard_that_is_unplugged_or_has_no_vbus_lets_go_of_the_bus() {
    let mut bench = Bench::configured(Speed::Full);
    bench.keyboard.plug(&mut bench.sim, false);
    assert_eq!(bench.levels(), [false; 2]);
    assert!(!bench.keyboard.is_configured(&mut bench.sim));
    bench.keyboard.plug(&mut bench.sim, true);
    assert_eq!(bench.levels(), [true, false]);
    // It is at the default address again, and answers after a reset.
    bench.reset();
    assert_eq!(bench.read([0x80, 8, 0, 0, 0, 0, 1, 0]), Ok(vec![0]));

    bench.sim.source_set(bench.vbus, 0.0);
    assert_eq!(bench.levels(), [false; 2]);
    bench.sim.source_set(bench.vbus, 5.0);
    assert_eq!(bench.levels(), [true, false]);
}

/// USB 2.0 section 9.4.3: "If the descriptor is longer than the wLength field,
/// only the initial bytes of the descriptor are returned." Section 5.5.3: at
/// low speed a packet of a control transfer has 8 bytes.
#[test]
fn the_descriptors_are_read_in_packets_up_to_the_length_asked_for() {
    for (speed, packet) in [(Speed::Low, 8), (Speed::Full, 64)] {
        let mut bench = Bench::new(speed);
        bench.reset();
        let device = bench.read([0x80, 6, 0, 1, 0, 0, 64, 0]).unwrap();
        assert_eq!((device.len(), device[0], device[1]), (18, 18, 1));
        assert_eq!(device[7], packet);
        assert_eq!(bench.read([0x80, 6, 0, 1, 0, 0, 8, 0]).unwrap(), device[..8]);
        let all = bench.read([0x80, 6, 0, 2, 0, 0, 0xFF, 0]).unwrap();
        assert_eq!(all.len(), usize::from(u16::from_le_bytes([all[2], all[3]])));
        // The descriptors follow each other by their lengths.
        let mut kinds = vec![];
        let mut rest = &all[..];
        while let [length, kind, ..] = *rest {
            kinds.push(kind);
            rest = &rest[usize::from(length)..];
        }
        // HID 1.11 section 7.1: configuration, interface, HID, endpoint.
        assert_eq!(kinds, [2, 4, 0x21, 5]);
    }
}

/// HID 1.11 section 4.2 and 4.3: the boot subclass is 1, and the protocol of a
/// keyboard 1. Section 6.2.1: the HID descriptor has the length of the report
/// descriptor, which Get Descriptor to the interface reads (section 7.1.1).
#[test]
fn the_interface_is_a_boot_keyboard_with_the_report_descriptor_of_appendix_b() {
    let mut bench = Bench::configured(Speed::Low);
    let all = bench.read([0x80, 6, 0, 2, 0, 0, 0xFF, 0]).unwrap();
    assert_eq!(all[9..][5..8], [3, 1, 1]);
    let hid = bench.read([0x81, 6, 0, 0x21, 0, 0, 9, 0]).unwrap();
    assert_eq!(hid, all[18..27]);
    let size = u16::from_le_bytes([hid[7], hid[8]]);
    let report = bench.read([0x81, 6, 0, 0x22, 0, 0, 0xFF, 0]).unwrap();
    assert_eq!(report.len(), usize::from(size));
    assert_eq!(report[..6], [0x05, 0x01, 0x09, 0x06, 0xA1, 0x01]);
    assert_eq!(report.last(), Some(&0xC0));
}

/// USB 2.0 section 9.4.6: the device "does not change its device address until
/// after the Status stage".
#[test]
fn the_address_changes_after_the_status_stage() {
    let mut bench = Bench::new(Speed::Full);
    bench.reset();
    // The status stage is an IN to address 0.
    bench.write([0x00, 5, 9, 0, 0, 0, 0, 0], &[]).unwrap();
    bench.control.toggle = DataPid::Data0;
    assert_eq!(bench.r#in(0), Err(Failure::Timeout));
    bench.control.address = 9;
    assert_eq!(bench.read([0x80, 0, 0, 0, 0, 0, 2, 0]), Ok(vec![0, 0]));
}

/// USB 2.0 section 9.2.7: a request that a device does not support gets a STALL
/// in the next data or status stage. Section 8.5.3.4: the next SETUP clears it.
#[test]
fn a_request_that_the_keyboard_does_not_have_gets_a_stall() {
    let mut bench = Bench::configured(Speed::Full);
    // A string, a second configuration, a feature report, a vendor's request.
    let reads = [[0x80, 6, 1, 3], [0x80, 6, 1, 2], [0xA1, 1, 0, 3], [0xC0, 1, 0, 0]];
    for [kind, code, value, high] in reads {
        let request = [kind, code, value, high, 0, 0, 4, 0];
        assert_eq!(bench.read(request), Err(Failure::Stall), "{request:X?}");
    }
    // Set Descriptor and SET_CONFIGURATION of 2, with and without data.
    assert_eq!(bench.write([0x00, 7, 0, 1, 0, 0, 2, 0], &[0, 0]), Err(Failure::Stall));
    assert_eq!(bench.write([0x00, 9, 2, 0, 0, 0, 0, 0], &[]), Err(Failure::Stall));
    assert_eq!(bench.read([0x80, 8, 0, 0, 0, 0, 1, 0]), Ok(vec![1]));
}

/// USB 2.0 section 9.1.1.5: a device is usable once it is configured.
#[test]
fn the_interrupt_endpoint_answers_only_in_a_configuration() {
    let mut bench = Bench::new(Speed::Full);
    bench.reset();
    assert_eq!(bench.r#in(1), Err(Failure::Timeout));
    assert_eq!(bench.read([0xA1, 3, 0, 0, 0, 0, 1, 0]), Err(Failure::Stall));
    bench.write([0x00, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
    assert!(bench.keyboard.is_configured(&mut bench.sim));
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
}

/// HID 1.11 appendix B.1: the input report has the modifiers, a reserved byte
/// and six keys.
#[test]
fn each_change_of_the_keys_is_a_report() {
    for speed in [Speed::Low, Speed::Full] {
        let mut bench = Bench::configured(speed);
        bench.keyboard.press(&mut bench.sim, 0x02, 0x0B);
        bench.keyboard.hold(&mut bench.sim, 0, &[0x04, 0x05]);
        let reports = [[2, 0, 0x0B, 0, 0, 0, 0, 0], [0; 8], [0, 0, 4, 5, 0, 0, 0, 0]];
        for report in reports {
            assert_eq!(bench.r#in(1).as_deref(), Ok(&report[..]));
        }
        assert_eq!(bench.r#in(1), Err(Failure::Nak));
        let taken = bench.keyboard.taken(&mut bench.sim);
        assert_eq!(taken.iter().map(|&(_, report)| report).collect::<Vec<_>>(), reports);
        assert!(taken.is_sorted_by(|(a, _), (b, _)| a < b));
        assert_eq!(bench.keyboard.taken(&mut bench.sim), []);
        // Get Report has the keys as they are.
        assert_eq!(bench.read([0xA1, 1, 0, 1, 0, 0, 8, 0]).as_deref(), Ok(&reports[2][..]));
    }
}

/// HID 1.11 appendix C: "The keyboard must report a phantom state indexing
/// Usage(ErrorRollOver) in all array fields whenever the number of keys pressed
/// exceeds the Report Count." "Modifiers still reported."
#[test]
fn more_than_six_keys_are_a_roll_over() {
    let mut bench = Bench::configured(Speed::Full);
    bench.keyboard.hold(&mut bench.sim, 0x40, &[4, 5, 6, 7, 8, 9]);
    bench.keyboard.hold(&mut bench.sim, 0x40, &[4, 5, 6, 7, 8, 9, 10]);
    assert_eq!(bench.r#in(1), Ok(vec![0x40, 0, 4, 5, 6, 7, 8, 9]));
    assert_eq!(bench.r#in(1), Ok(vec![0x40, 0, 1, 1, 1, 1, 1, 1]));
}

/// HID 1.11 section 7.2.4: "If the given time duration elapses with no change
/// in report data, then a single report will be generated by the endpoint". The
/// recommended rate "is 500 milliseconds for keyboards".
#[test]
fn a_report_repeats_at_the_idle_rate() {
    let mut bench = Bench::configured(Speed::Full);
    bench.keyboard.hold(&mut bench.sim, 0, &[4]);
    let report = Ok(vec![0, 0, 4, 0, 0, 0, 0, 0]);
    assert_eq!(bench.r#in(1), report);
    bench.frames(499);
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
    bench.frames(10);
    assert_eq!(bench.r#in(1), report);
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
    assert_eq!(bench.read([0xA1, 2, 0, 0, 0, 0, 1, 0]), Ok(vec![125]));
}

/// HID 1.11 section 7.2.4: the duration has steps of 4 ms, and 0 is
/// "indefinite". "If the current period has gone past the newly proscribed time
/// duration, then a report will be generated immediately."
#[test]
fn set_idle_changes_the_rate_from_the_last_report_on() {
    let mut bench = Bench::configured(Speed::Full);
    bench.keyboard.hold(&mut bench.sim, 0, &[4]);
    let report = Ok(vec![0, 0, 4, 0, 0, 0, 0, 0]);
    assert_eq!(bench.r#in(1), report);
    bench.frames(30);
    // 5 times 4 ms, which are past.
    bench.write([0x21, 10, 0, 5, 0, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.r#in(1), report);
    bench.frames(19);
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
    // Within 4 ms of the end of the period, "the new request will have no
    // effect until after the report".
    bench.write([0x21, 10, 0, 0, 0, 0, 0, 0], &[]).unwrap();
    bench.frames(3);
    assert_eq!(bench.r#in(1), report);
    bench.frames(600);
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
}

/// HID 1.11 section 7.2.2 and appendix B.1: the output report sets the LEDs, of
/// which the last three bits are constant.
#[test]
fn set_report_sets_the_leds() {
    let mut bench = Bench::configured(Speed::Low);
    bench.write([0x21, 9, 0, 2, 0, 0, 1, 0], &[0xE2]).unwrap();
    assert_eq!(bench.keyboard.leds(&mut bench.sim), 2);
    assert_eq!(bench.read([0xA1, 1, 0, 2, 0, 0, 1, 0]), Ok(vec![2]));
    bench.keyboard.plug(&mut bench.sim, false);
    assert_eq!(bench.keyboard.leds(&mut bench.sim), 0);
}

/// HID 1.11 section 7.2.6: "When initialized, all devices default to report
/// protocol."
#[test]
fn the_protocol_is_the_report_protocol_until_the_host_sets_the_other() {
    let mut bench = Bench::configured(Speed::Full);
    let get = [0xA1, 3, 0, 0, 0, 0, 1, 0];
    assert_eq!(bench.read(get), Ok(vec![1]));
    bench.write([0x21, 11, 0, 0, 0, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.read(get), Ok(vec![0]));
    bench.reset();
    bench.write([0x00, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.read(get), Ok(vec![1]));
}

/// USB 2.0 section 9.4.5: a halted endpoint answers with a STALL, and Clear
/// Feature "always results in the data toggle being reinitialized to DATA0".
#[test]
fn a_halted_endpoint_stalls_until_the_host_clears_the_halt() {
    let mut bench = Bench::configured(Speed::Full);
    bench.keyboard.hold(&mut bench.sim, 0, &[4]);
    bench.r#in(1).unwrap();
    assert_eq!(bench.reports.toggle, DataPid::Data1);
    bench.write([0x02, 3, 0, 0, 0x81, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.read([0x82, 0, 0, 0, 0x81, 0, 2, 0]), Ok(vec![1, 0]));
    bench.keyboard.hold(&mut bench.sim, 0, &[5]);
    assert_eq!(bench.r#in(1), Err(Failure::Stall));
    bench.write([0x02, 1, 0, 0, 0x81, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.read([0x82, 0, 0, 0, 0x81, 0, 2, 0]), Ok(vec![0, 0]));
    bench.reports.toggle = DataPid::Data0;
    assert_eq!(bench.r#in(1), Ok(vec![0, 0, 5, 0, 0, 0, 0, 0]));
}

/// USB 2.0 section 8.5.3: a SETUP starts a new control transfer, wherever the
/// last one was.
#[test]
fn a_setup_ends_the_control_transfer_before_it() {
    let mut bench = Bench::configured(Speed::Low);
    bench.setup([0x80, 6, 0, 1, 0, 0, 18, 0]);
    assert_eq!(bench.r#in(0).unwrap().len(), 8);
    assert_eq!(bench.read([0x80, 8, 0, 0, 0, 0, 1, 0]), Ok(vec![1]));
}

/// The keys that were held while it had no power are its first report.
#[test]
fn a_key_that_is_held_while_it_is_plugged_in_is_reported() {
    let mut bench = Bench::new(Speed::Full);
    bench.keyboard.plug(&mut bench.sim, false);
    bench.keyboard.press(&mut bench.sim, 0, 4);
    bench.keyboard.hold(&mut bench.sim, 0, &[5]);
    bench.levels();
    assert_eq!(bench.drives(bench.pins.dp), 1);
    bench.keyboard.plug(&mut bench.sim, true);
    bench.reset();
    bench.write([0x00, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
    assert_eq!(bench.r#in(1), Ok(vec![0, 0, 5, 0, 0, 0, 0, 0]));
    assert_eq!(bench.r#in(1), Err(Failure::Nak));
}
