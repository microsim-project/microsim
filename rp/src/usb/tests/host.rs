//! What the controller does on the bus in host mode, with a device on the pins.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use microsim_core::sim::net::DriverId;
use microsim_proto::usb::{Connection, Event, Role, Speed, Transceiver};

use super::*;

/// INTR (table 439): HOST_RESUME.
const HOST_RESUME: u32 = 1 << 1;
/// SIE_CTRL (table 424) as TinyUSB has it, for either speed.
const HOST: u32 = PULLDOWN_EN | SOF_EN | KEEP_ALIVE_EN | EP0_INT_1BUF;

/// Well after the host has found and reset a device, which takes it 150 ms.
const READY: Time = Time::from_us(150_500);

/// A device on the pins of the host.
struct Device {
    pull_up: DriverId,
    is_plugged: Arc<AtomicBool>,
    /// What its transceiver has heard, and when.
    heard: Arc<Mutex<Vec<(Time, Event)>>>,
}

impl Device {
    fn heard(&self) -> Vec<Event> {
        self.heard.lock().unwrap().iter().map(|(_, event)| event.clone()).collect()
    }

    /// When it heard each frame, and its number.
    fn frames(&self) -> Vec<(Time, u16)> {
        let heard = self.heard.lock().unwrap();
        let frames = heard.iter().filter_map(|(time, event)| match event {
            Event::Packet(Ok(Packet::Sof { frame })) => Some((*time, *frame)),
            _ => None,
        });
        frames.collect()
    }
}

impl Bench {
    /// An RP2040 set up as TinyUSB's `hcd_init` does, without a device.
    fn hosting(kind: Kind) -> Bench {
        let mut bench = Bench::unplugged(kind);
        bench.set(USB_MUXING, TO_PHY | SOFTCON);
        bench.set(MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN);
        bench.set(SIE_CTRL, HOST);
        bench.wait(Time::from_us(10));
        bench
    }

    /// Attach a device that only listens.
    fn plug(&mut self, speed: Speed) -> Device {
        let [dp, dm] = self.pads();
        let rails = self.chip.rails();
        let mut part = self.chip.sim().component_build("J1", None).on(rails);
        let pulls = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };
        let pull_up = part.driver_add(if speed == Speed::Full { dp } else { dm }, pulls);
        part.drive(pull_up, Drive::PullUp);
        let pins = Pins { dp, dm };
        let connection = Connection::new(&mut part, pins, "a USB device").with_speed(speed);
        let heard = Arc::new(Mutex::new(Vec::new()));
        let is_plugged = Arc::new(AtomicBool::new(true));
        let device = Device { pull_up, is_plugged: is_plugged.clone(), heard: heard.clone() };
        part.spawn(async move |cx| {
            cx.delay(Time::from_us(1)).await;
            let mut bus = Transceiver::connect(cx, connection, Role::Device);
            loop {
                let event = bus.next_event().await;
                // Both lines are low then, which is no reset.
                if !is_plugged.load(Ordering::Relaxed) {
                    return;
                }
                heard.lock().unwrap().push((cx.now(), event));
            }
        });
        device
    }

    fn unplug(&mut self, device: &Device) {
        device.is_plugged.store(false, Ordering::Relaxed);
        self.chip.sim().drive(device.pull_up, Drive::HighZ);
    }

    fn speed(&mut self) -> u32 {
        self.get(SIE_STATUS) >> 8 & 3
    }
}

/// Table 425: SPEED is "Disconnected = 00, LS = 01, FS = 10". Table 439:
/// HOST_CONN_DIS is "raised when a device is connected or disconnected", and
/// "Cleared by writing to SIE_STATUS.SPEED". TinyUSB reads the speed after such
/// a write (`hcd_port_speed_get`).
///
/// An RP2040 B1 had the speed about 3 µs after the reset that follows.
fn a_device_that_attaches_or_detaches_changes_the_speed(kind: Kind) {
    for (speed, code) in [(Speed::Low, 0b01), (Speed::Full, 0b10)] {
        let mut bench = Bench::hosting(kind);
        bench.set(INTE, INT_HOST_CONN_DIS);
        assert_eq!(bench.speed(), 0);
        assert!(!bench.interrupted());
        let device = bench.plug(speed);
        bench.wait(Time::from_ms(150));
        assert_eq!(bench.speed(), 0);
        assert!(!bench.interrupted());
        bench.wait(Time::from_us(10));
        assert_eq!(bench.speed(), code);
        assert!(bench.interrupted());
        bench.set(SIE_STATUS + CLEAR, SPEED);
        assert_eq!((bench.speed(), bench.get(INTS)), (code, 0));
        bench.wait(Time::from_ms(12));
        assert_eq!((bench.speed(), bench.get(INTS)), (code, 0));
        bench.unplug(&device);
        bench.wait(Time::from_us(5));
        assert_eq!(bench.speed(), 0);
        assert_eq!(bench.get(INTS), INT_HOST_CONN_DIS);
        bench.set(SIE_STATUS, SPEED);
        bench.plug(speed);
        bench.wait(READY);
        assert_eq!(bench.speed(), code);
    }
}

/// USB 2.0 section 7.1.7.3: a line has to be high "for more than TDCNN", 2.5 µs
/// (table 7-13), and both low for more than TDDIS, 2 to 2.5 µs.
fn a_bouncing_contact_is_no_device(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Full);
    bench.wait(Time::from_us(2));
    bench.unplug(&device);
    bench.wait(Time::from_us(5));
    assert_eq!((bench.speed(), bench.get(INTR)), (0, 0));
    let device = bench.plug(Speed::Full);
    bench.wait(READY);
    bench.set(SIE_STATUS, SPEED);
    bench.get(SOF_RD);
    bench.unplug(&device);
    bench.wait(Time::from_us(1));
    bench.chip.sim().drive(device.pull_up, Drive::PullUp);
    bench.wait(Time::from_us(5));
    assert_eq!((bench.speed(), bench.get(INTR)), (0b10, 0));
}

/// A device that goes while the host resets the bus is found gone after that.
fn a_device_may_detach_during_a_reset(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Full);
    bench.wait(Time::from_ms(120));
    bench.unplug(&device);
    bench.wait(Time::from_ms(40));
    assert_eq!((bench.speed(), bench.get(INTR)), (0, 0));
    // The next one is found.
    bench.plug(Speed::Full);
    bench.wait(READY);
    assert_eq!(bench.speed(), 0b10);
}

/// Section 4.1.2.9: "In Full Speed mode this is done by sending a SOF (start of
/// frame) packet", every 1 ms, with SOF_EN. Table 418: SOF_WR sets the frame
/// number, and "the host will increment the frame number by 1 each time".
/// Table 423: SOF_RD has "the last SOF sent by the host". Table 439: HOST_SOF
/// is "Cleared by reading SOF_RD".
///
/// On an RP2040 B1 SOF_RD had the number of SOF_WR at once, and the next frame
/// the one after it.
fn the_host_starts_a_frame_each_millisecond(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    // The numbers have 11 bits.
    bench.set(SOF_WR, 0x7FD);
    assert_eq!(bench.get(SOF_RD), 0x7FD);
    let device = bench.plug(Speed::Full);
    bench.wait(Time::from_us(154_500));
    let frames = device.frames();
    let numbers: Vec<u16> = frames.iter().map(|(_, number)| *number).collect();
    assert_eq!(numbers, [0x7FE, 0x7FF, 0, 1]);
    for pair in frames.windows(2) {
        // It hears the end of the packet, which has a bit more after six ones.
        let off = (pair[1].0 - pair[0].0).as_ps().abs_diff(Time::from_ms(1).as_ps());
        assert!(off <= 2 * 83_334, "{off} ps");
    }
    assert_eq!(bench.get(INTR) & INT_HOST_SOF, INT_HOST_SOF);
    assert_eq!(bench.get(SOF_RD), 1);
    assert_eq!(bench.get(INTR) & INT_HOST_SOF, 0);
    assert!(bench.chip.read(REGS + SOF_WR, Size::Word).is_err());
}

/// Section 4.1.2.9: "In Low Speed mode, an EOP (end of packet) is sent", with
/// KEEP_ALIVE_EN, "to keep the device from suspending".
fn a_keep_alive_holds_a_low_speed_device_awake(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Low);
    bench.wait(Time::from_ms(160));
    // It hears nothing before the host resets it.
    assert_eq!(device.heard(), [Event::Suspend, Event::Reset]);
    assert_eq!(bench.get(INTR) & INT_HOST_SOF, 0);
    // SOF_EN is not for this speed.
    bench.set(SIE_CTRL, HOST & !KEEP_ALIVE_EN);
    bench.wait(Time::from_ms(5));
    assert_eq!(device.heard(), [Event::Suspend, Event::Reset, Event::Suspend]);
}

/// Table 424: RESET_BUS is "Host: Reset bus", and clears itself.
///
/// The datasheet does not say that the host resets a device that attaches, nor
/// for how long. An RP2040 B1 did so 100 ms after it found a keyboard, for 50
/// ms, and for the same time with RESET_BUS. SPEED was 0 meanwhile.
fn the_host_resets_a_device_as_it_attaches_and_on_request(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Full);
    let lines = |bench: &mut Bench| bench.get(SIE_STATUS) >> 2 & 3;
    bench.wait(Time::from_us(99_990));
    assert_eq!(lines(&mut bench), 0b01);
    bench.wait(Time::from_us(20));
    assert_eq!(lines(&mut bench), 0);
    bench.wait(Time::from_us(49_980));
    assert_eq!(lines(&mut bench), 0);
    bench.wait(Time::from_us(20));
    assert_eq!((lines(&mut bench), bench.speed()), (0b01, 0b10));
    bench.set(SIE_CTRL + SET, RESET_BUS);
    assert_eq!((bench.get(SIE_CTRL), bench.speed()), (HOST, 0));
    bench.wait(Time::from_us(1));
    assert_eq!(lines(&mut bench), 0);
    bench.wait(Time::from_us(49_990));
    assert_eq!((lines(&mut bench), bench.speed()), (0, 0));
    bench.wait(Time::from_us(20));
    assert_eq!((lines(&mut bench), bench.speed()), (0b01, 0b10));
    // The first frame comes a millisecond later.
    bench.wait(Time::from_us(900));
    assert_eq!(device.heard(), [Event::Suspend, Event::Reset, Event::Reset]);
    bench.wait(Time::from_us(200));
    assert_eq!(device.frames().len(), 1);
}

/// Table 425: SUSPENDED is "Valid for device and host. Host and device will go
/// into suspend if neither Keep Alive / SOF frames are enabled". On an RP2040
/// B1 SPEED was 0 from then on.
fn a_bus_without_frames_suspends(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Full);
    bench.wait(Time::from_ms(152));
    bench.set(SIE_CTRL + CLEAR, SOF_EN);
    assert_eq!(bench.get(SIE_STATUS) & SUSPENDED, 0);
    bench.wait(Time::from_ms(4));
    assert_eq!(bench.get(SIE_STATUS) & (SUSPENDED | SPEED), SUSPENDED);
    assert_eq!(device.heard().last(), Some(&Event::Suspend));
    bench.set(SIE_STATUS, SUSPENDED);
    assert_eq!(bench.get(SIE_STATUS) & SUSPENDED, 0);
    // A frame does not wake the device as USB 2.0 section 7.1.7.7 has it.
    bench.chip.sim().allow(FindingKind::Protocol);
    bench.set(SIE_CTRL + SET, SOF_EN);
    bench.wait(Time::from_ms(2));
    assert_eq!(bench.findings(FindingKind::Protocol), 1);
    bench.set(SIE_CTRL + CLEAR, SOF_EN);
    bench.wait(Time::from_ms(4));
    assert_eq!(bench.get(SIE_STATUS) & SUSPENDED, SUSPENDED);
}

/// Table 424: RESUME is "Device: Remote wakeup. Device can initiate its own
/// resume after suspend.", but an RP2040 B1 resumed the bus with it as a host.
/// The lines were in the K state for 20 ms. SUSPENDED was clear from the start
/// of that, and SPEED came back after it.
fn the_host_resumes_a_suspended_bus_on_request(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let device = bench.plug(Speed::Full);
    bench.wait(Time::from_ms(152));
    let error = bench.refused(SIE_CTRL, HOST | WAKE);
    assert!(error.contains("a resume of the bus (RESUME) that is not suspended"), "{error}");
    bench.set(SIE_CTRL + CLEAR, SOF_EN);
    bench.wait(Time::from_ms(5));
    bench.set(SIE_CTRL + SET, SOF_EN | WAKE);
    bench.wait(Time::from_us(10));
    // K is DM high.
    let of_bus = SUSPENDED | SPEED | 3 << 2;
    assert_eq!(bench.get(SIE_STATUS) & of_bus, 0b10 << 2);
    bench.wait(Time::from_us(19_980));
    assert_eq!(bench.get(SIE_STATUS) & of_bus, 0b10 << 2);
    bench.wait(Time::from_us(30));
    assert_eq!(bench.get(SIE_STATUS) & of_bus, 0b10 << 8 | 0b01 << 2);
    let frames = device.frames().len();
    bench.wait(Time::from_ms(3));
    assert_eq!(device.frames().len(), frames + 3);
    assert!(device.heard().contains(&Event::Resume));
}

/// Table 425: RESUME is "Host: Device has initiated a remote resume". Table
/// 439: HOST_RESUME is "raised when a device wakes up the host", and "Cleared
/// by writing to SIE_STATUS.RESUME".
fn a_remote_wakeup_sets_resume(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    bench.plug(Speed::Full);
    bench.wait(Time::from_ms(152));
    bench.set(SIE_CTRL + CLEAR, SOF_EN);
    bench.wait(Time::from_ms(7));
    let [dp, dm] = bench.pads();
    let rails = bench.chip.rails();
    let mut part = bench.chip.sim().component_build("J2", None).on(rails);
    let mut bus = Transceiver::new(&mut part, Pins { dp, dm }, Role::Device, "the same device");
    part.spawn(async move |_| bus.resume_send(Time::from_ms(2)).await);
    // The host does not drive the resume on, which the device finds.
    bench.chip.sim().allow(FindingKind::Protocol);
    bench.wait(Time::from_us(5));
    assert_eq!(bench.get(SIE_STATUS) & RESUME, RESUME);
    assert_eq!(bench.get(INTR) & (HOST_RESUME | 1 << 15), HOST_RESUME);
    bench.set(SIE_STATUS, RESUME);
    assert_eq!(bench.get(INTR) & HOST_RESUME, 0);
}

/// Table 425: LINE_STATE is the "USB bus line state", here of a bus that the
/// host pulls down (table 424, PULLDOWN_EN), and of one with a device.
fn the_host_pulls_both_lines_down(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    let pads = bench.pads();
    let levels = |bench: &Bench| pads.map(|net| bench.chip.nets().level(net));
    assert_eq!(levels(&bench), [Level::Low; 2]);
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 0);
    bench.plug(Speed::Full);
    bench.wait(Time::from_us(1));
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 0b01);
    let mut bench = Bench::hosting(kind);
    bench.set(SIE_CTRL, 0);
    bench.wait(Time::from_us(1));
    assert_eq!(levels(&bench), [Level::Floating; 2]);
}

/// The module lists these. A host needs what a device does, but for VBUS.
fn a_host_has_to_be_set_up_before_it_is_on_the_bus(kind: Kind) {
    let mut bench = Bench::unplugged(kind);
    bench.set(MAIN_CTRL, HOST_NDEVICE);
    // The RP2350's pull-downs are on after reset, which makes it no host.
    let disabled = kind.pick("a USB host with the controller disabled", "");
    for (offset, value, what) in [
        (SIE_CTRL, PULLUP_EN, "the pull-up of a USB device (PULLUP_EN) in host mode"),
        (SIE_CTRL, SOF_EN, "a USB host without its pull-downs (PULLDOWN_EN)"),
        (SIE_CTRL, PULLDOWN_EN, disabled),
        (MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN, ""),
        (
            SIE_CTRL,
            PULLDOWN_EN | SOF_EN,
            "a USB host with USB_MUXING other than TO_PHY and SOFTCON",
        ),
        (USB_MUXING, TO_PHY | SOFTCON, ""),
        (SIE_CTRL, PULLDOWN_EN | TRANSCEIVER_PD, "a USB host with its transceiver powered down"),
        (SIE_CTRL, PULLDOWN_EN, ""),
        (SIE_CTRL, PULLDOWN_EN | RESET_BUS, "a reset of the bus (RESET_BUS) without a USB device"),
        (SIE_CTRL, PULLDOWN_EN | SOF_EN, ""),
        (MAIN_CTRL, CONTROLLER_EN, "a bit of SIE_CTRL for host mode while"),
    ] {
        if what.is_empty() {
            bench.set(offset, value);
        } else {
            let error = bench.refused(offset, value);
            assert!(error.contains(what), "{error}");
        }
    }
    let error = bench.chip.write(clocks(kind).usb_ctrl, Size::Word, 0).unwrap_err().to_string();
    assert!(error.contains("a change of clk_usb"), "{error}");
}

/// Erratum RP2040-E16 lists HOST_SOF among the signals that are not "correctly
/// registered when clk_sys is equal to or slower than clk_usb".
fn a_frame_with_a_system_clock_too_slow_for_usb_is_a_finding(kind: Kind) {
    let mut bench = Bench::hosting(kind);
    bench.chip.sim().allow(FindingKind::Erratum);
    bench.chip.write(clocks(kind).sys_ctrl, Size::Word, 0).unwrap();
    bench.plug(Speed::Full);
    bench.wait(Time::from_ms(150));
    assert_eq!(bench.findings(FindingKind::Erratum), 0);
    bench.wait(Time::from_ms(2));
    assert_eq!(bench.findings(FindingKind::Erratum), 1);
}

on_both!(
    both: [
        a_device_that_attaches_or_detaches_changes_the_speed,
        a_bouncing_contact_is_no_device,
        a_device_may_detach_during_a_reset,
        the_host_starts_a_frame_each_millisecond,
        a_keep_alive_holds_a_low_speed_device_awake,
        the_host_resets_a_device_as_it_attaches_and_on_request,
        a_bus_without_frames_suspends,
        the_host_resumes_a_suspended_bus_on_request,
        a_remote_wakeup_sets_resume,
        the_host_pulls_both_lines_down,
        a_host_has_to_be_set_up_before_it_is_on_the_bus,
        a_frame_with_a_system_clock_too_slow_for_usb_is_a_finding,
    ],
    rp2040: [],
    rp2350: [],
);
