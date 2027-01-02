//! Tests of the way to high speed, and of a bus at it.

use super::*;
use crate::usb::packet::high_speed;
use crate::usb::{CHIRP_DRIVE, DEVICE_CHIRP, RESET_DETECT, RESUME, RESUME_BY, Speed, TestMode};

/// A bus on 3.3 V, with the pull-downs of a host and the pull-up of a device.
struct Bus {
    sim: Sim,
    bench: ComponentId,
    pins: Pins,
    gnd: NetId,
    rails: Rails,
}

const PULLS: Electrical =
    Electrical { pull_up: 1_500.0, pull_down: 15_000.0, ..Electrical::PLACEHOLDER };

/// The time of `count` high-speed bit times.
fn high(count: u64) -> Time {
    Clock::new(480_000_000).time_of_edge(count)
}

impl Bus {
    fn new() -> Bus {
        let mut sim = Sim::new();
        let (pins, bench, rails) = bus_pulled_down(&mut sim, false);
        Bus { sim, bench, pins, gnd: rails.gnd, rails }
    }

    fn end(&mut self, role: Role, is_capable: bool) -> Transceiver {
        self.end_with(role, is_capable, role == Role::Device)
    }

    /// The same where `has_pull_up` is whether it has one, which only a device
    /// connects.
    fn end_with(&mut self, role: Role, is_capable: bool, has_pull_up: bool) -> Transceiver {
        let (reference, by) = match role {
            Role::Host => ("U1", "a USB host"),
            Role::Device => ("U2", "a USB device"),
        };
        let component = self.sim.component_add(reference, None);
        self.sim.rails_set(component, self.rails);
        let mut builder = self.sim.build(component);
        let pull_up = has_pull_up.then(|| {
            let driver = builder.driver_add(self.pins.dp, PULLS);
            builder.drive(driver, if role == Role::Device { Drive::PullUp } else { Drive::HighZ });
            driver
        });
        let mut connection = Connection::new(&mut builder, self.pins, by);
        if is_capable {
            connection = connection.with_high_speed(&mut builder, pull_up);
        }
        Transceiver::connect(builder.cx(), connection, role)
    }

    fn host(&mut self) -> Transceiver {
        self.end(Role::Host, true)
    }

    fn device(&mut self) -> Transceiver {
        self.end(Role::Device, true)
    }

    fn spawn<T, F>(&mut self, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        self.sim.build(self.bench).spawn(task)
    }

    fn finish<T: 'static>(&mut self, task: &Task<T>) -> T {
        finish_at(&mut self.sim, task, Time::from_ms(200))
    }

    fn volts(&self) -> [f64; 2] {
        [self.pins.dp, self.pins.dm].map(|net| self.sim.nets().voltage(net, self.gnd).unwrap())
    }

    /// The finding that the run stops with.
    fn finding(&mut self) -> &'static str {
        match self.sim.run_until(Time::from_ms(200)) {
            Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => by,
            other => panic!("no finding but {other:?}"),
        }
    }
}

/// Reset the bus for 10 ms from [`START`], and take the reset as a device does.
/// Both ends return their transceivers, and when they were ready.
fn reset(
    bus: &mut Bus,
    mut host: Transceiver,
    mut device: Transceiver,
) -> [(Transceiver, Time); 2] {
    let host = bus.spawn(async move |cx| {
        cx.until(START).await;
        host.reset_send(RESET).await;
        (host, cx.now())
    });
    let device = bus.spawn(async move |cx| {
        assert_eq!(device.next_event().await, Event::Reset);
        device.chirp().await;
        (device, cx.now())
    });
    assert_eq!(bus.sim.run_until(START + RESET), Ok(Stop::Deadline));
    [&host, &device].map(|task| bus.sim.result_take(task).expect("the reset is over"))
}

/// A bus at high speed, just after its reset.
fn fast() -> (Bus, Transceiver, Transceiver) {
    let mut bus = Bus::new();
    let (host, device) = (bus.host(), bus.device());
    let [(host, _), (device, _)] = reset(&mut bus, host, device);
    assert_eq!([host.speed(), device.speed()], [Speed::High; 2]);
    (bus, host, device)
}

fn close(volts: [f64; 2], expected: [f64; 2]) {
    for (volts, expected) in volts.into_iter().zip(expected) {
        assert!((volts - expected).abs() < 0.01, "{volts} V, not {expected} V");
    }
}

/// Section 7.1.7.5, and table 7-3 for the levels: a chirp K has D− 500 mV to
/// 900 mV above D+, and a chirp J D+ 700 mV to 1100 mV above D−.
#[test]
fn a_device_and_a_host_agree_on_high_speed_by_chirps() {
    let mut bus = Bus::new();
    let (host, device) = (bus.host(), bus.device());
    let gnd = bus.gnd;
    let pins = bus.pins;
    // What the bus is at during the device's chirp, and the first two of the
    // host's.
    let seen = bus.spawn(async move |cx| {
        let volts = |cx: TaskCx| {
            let [dp, dm] =
                [pins.dp, pins.dm].map(|net| cx.nets(|nets| nets.voltage(net, gnd)).unwrap());
            dp - dm
        };
        cx.until(START + Time::from_ms(1)).await;
        let device = volts(cx);
        // The device starts 2.5 µs after SE0 and lasts for 2 ms.
        cx.until(START + Time::from_us(2025)).await;
        let first = volts(cx);
        cx.delay(Time::from_us(50)).await;
        (device, first, volts(cx))
    });
    let [(host, over), (device, ready)] = reset(&mut bus, host, device);
    assert_eq!([host.speed(), device.speed()], [Speed::High; 2]);
    assert_eq!(over, START + RESET);
    // The last chirp is over 100 µs to 500 µs before the reset (TDCHSE0), and
    // the device waits for 60 µs to see that.
    let quiet = over - (ready - Time::from_us(60));
    assert!((Time::from_us(100)..=Time::from_us(500)).contains(&quiet), "{quiet}");
    let (device, first, second) = bus.sim.result_take(&seen).unwrap();
    assert!((-0.9..=-0.5).contains(&device), "{device}");
    assert!((-0.9..=-0.5).contains(&first), "{first}");
    assert!((0.7..=1.1).contains(&second), "{second}");
    assert_eq!(bus.sim.findings(), []);
}

/// Section 7.1.7.5: a host that is not capable "must continue the assertion of
/// SE0", and the device is at full speed then. Its chirp is no contention.
#[test]
fn a_device_that_gets_no_answer_to_its_chirp_stays_at_full_speed() {
    let mut bus = Bus::new();
    let (host, device) = (bus.end(Role::Host, false), bus.device());
    let [(mut host, _), (mut device, ready)] = reset(&mut bus, host, device);
    assert_eq!([host.speed(), device.speed()], [Speed::Full; 2]);
    // 2.5 µs, a chirp of 2 ms, and a wait of 1.0 ms to 2.5 ms (TWTFS).
    assert_eq!(ready, START + Time::from_ns(4_002_500));
    bus.spawn(async move |cx| {
        cx.delay(Time::from_us(10)).await;
        host.send(&setup()).await;
    });
    let heard = bus.spawn(async move |_| device.next_event().await);
    assert_eq!(bus.finish(&heard), Event::Packet(Ok(setup())));
    assert_eq!(bus.sim.findings(), []);
}

#[test]
fn a_host_that_hears_no_chirp_stays_at_full_speed() {
    let mut bus = Bus::new();
    let (host, device) = (bus.host(), bus.end(Role::Device, false));
    let [(mut host, over), (mut device, _)] = reset(&mut bus, host, device);
    assert_eq!((host.speed(), over), (Speed::Full, START + RESET));
    bus.spawn(async move |cx| {
        cx.delay(Time::from_us(10)).await;
        host.send(&setup()).await;
    });
    let heard = bus.spawn(async move |_| device.next_event().await);
    assert_eq!(bus.finish(&heard), Event::Packet(Ok(setup())));
    assert_eq!(bus.sim.findings(), []);
}

/// A reset whose end its firmware decides ends its chirps first, TDCHSE0
/// before.
#[test]
fn a_reset_until_a_future_is_done_goes_on_for_the_end_of_the_chirps() {
    let mut bus = Bus::new();
    let (mut host, mut device) = (bus.host(), bus.device());
    let host = bus.spawn(async move |cx| {
        cx.until(START).await;
        host.reset_send_until(cx.delay(RESET)).await;
        (host.speed(), cx.now() - START - RESET)
    });
    let device = bus.spawn(async move |_| {
        device.next_event().await;
        device.chirp().await
    });
    let (speed, more) = bus.finish(&host);
    assert_eq!([speed, bus.sim.result_take(&device).unwrap()], [Speed::High; 2]);
    assert!((Time::from_us(200)..=Time::from_us(250)).contains(&more), "{more}");
}

/// So does one with a device that does not chirp, where the future, which may
/// not be asked again once it is done, has been waited for already.
#[test]
fn a_reset_until_a_future_is_done_ends_with_it_at_full_speed() {
    let mut bus = Bus::new();
    let mut host = bus.host();
    let _device = bus.end(Role::Device, false);
    let host = bus.spawn(async move |cx| {
        cx.until(START).await;
        host.reset_send_until(async { cx.delay(RESET).await }).await;
        (host.speed(), cx.now())
    });
    assert_eq!(bus.finish(&host), (Speed::Full, START + RESET));
}

/// A port that can be a device too has a pull-up, which it has no use for as a
/// host. With it D+ would be at 95 mV here.
#[test]
fn a_host_leaves_its_own_pull_up_alone() {
    let mut bus = Bus::new();
    let (host, device) = (bus.end_with(Role::Host, true, true), bus.device());
    let [(mut host, _), (_device, _)] = reset(&mut bus, host, device);
    assert_eq!(host.speed(), Speed::High);
    let left = bus.spawn(async move |_| host.high_speed_leave());
    bus.finish(&left);
    close(bus.volts(), [0.0, 0.0]);
}

/// Section 7.1.1.3: 17.78 mA into 45 Ω at each end make 400 mV, and the other
/// line stays at 0 V. The first symbol of a packet is K.
#[test]
fn a_line_is_at_400_mv_while_it_is_driven_and_at_0_v_while_idle() {
    let (mut bus, mut host, _device) = fast();
    close(bus.volts(), [0.0, 0.0]);
    let start = bus.sim.now();
    bus.spawn(async move |_| host.send(&setup()).await);
    bus.sim.run_until(start + Time::from_ns(1)).unwrap();
    close(bus.volts(), [0.0, 0.4]);
    bus.sim.run_until(start + Time::from_ns(3)).unwrap();
    close(bus.volts(), [0.4, 0.0]);
    bus.sim.run_until(start + Time::from_us(1)).unwrap();
    close(bus.volts(), [0.0, 0.0]);
}

/// Section 7.1.18.2: 88 bit times between two packets of the host (THSIPDSD),
/// and 8 from one to the answer (THSIPDOD).
#[test]
fn packets_go_both_ways_at_high_speed() {
    let (mut bus, mut host, mut device) = fast();
    let data = Packet::Data { pid: DataPid::Data1, data: (0..=255).cycle().take(1024).collect() };
    let nyet = Packet::Handshake(HandshakePid::Nyet);
    let (sent, answer) = (data.clone(), nyet.clone());
    let heard = bus.spawn(async move |cx| {
        host.send(&setup()).await;
        let token = host.last_end().unwrap();
        host.send_next(&sent).await;
        let end = cx.now();
        (host.response_receive().await, token, end, host.last_end().unwrap())
    });
    let taken = bus.spawn(async move |_| {
        let taken = [device.next_event().await, device.next_event().await];
        device.send_next(&answer).await;
        taken
    });
    let (response, token, end, over) = bus.finish(&heard);
    assert_eq!(response, Some(Ok(nyet.clone())));
    let taken = bus.sim.result_take(&taken).unwrap();
    assert_eq!(taken, [setup(), data.clone()].map(|packet| Event::Packet(Ok(packet))));
    let length = |packet: &Packet| encode_high(&packet.to_bytes()).len() as u64;
    let off = |span: Time, bits: u64| span.as_ps().abs_diff(high(bits).as_ps());
    assert!(off(end - token, 88 + length(&data)) <= 2);
    assert!(off(over - end, 8 + length(&nyet)) <= 2);
    assert_eq!(bus.sim.findings(), []);
}

/// Section 7.1.19.2: no timeout before 736 bit times, and one by 816.
#[test]
fn a_response_at_high_speed_has_736_bit_times_to_start() {
    let (mut bus, mut host, _device) = fast();
    let waited = bus.spawn(async move |cx| {
        host.send(&setup()).await;
        let end = cx.now();
        assert_eq!(host.response_receive().await, None);
        cx.now() - end
    });
    let waited = bus.finish(&waited);
    assert!((high(736)..=high(816)).contains(&waited), "{waited}");
}

/// Section 7.1.18.2: a response is there within 192 bit times.
#[test]
fn a_response_at_high_speed_after_192_bit_times_is_a_finding() {
    let run = |bits| {
        let (mut bus, mut host, mut device) = fast();
        let response = bus.spawn(async move |_| {
            host.send(&setup()).await;
            host.response_receive().await
        });
        bus.spawn(async move |cx| {
            device.next_event().await;
            cx.delay(high(bits)).await;
            device.send(&Packet::Handshake(HandshakePid::Ack)).await;
        });
        match bus.sim.run_until(Time::from_ms(11)) {
            Ok(_) => assert!(matches!(bus.sim.result_take(&response), Some(Some(Ok(_))))),
            Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => {
                return Some(by);
            }
            Err(other) => panic!("{other:?}"),
        }
        None
    };
    assert_eq!(run(191), None);
    let by = "USB THSRSPIPD1, the inter-packet delay of a high-speed response";
    assert_eq!(run(194), Some(by));
}

/// Section 7.1.7.6: after 3.0 ms to 3.125 ms of idle bus both go back to full
/// speed, where the pull-up makes J, and section 7.1.7.7: a resume ends with
/// the idle state of high speed, and the bus is at high speed again "without
/// arbitration".
#[test]
fn a_bus_that_was_at_high_speed_resumes_at_high_speed() {
    let (mut bus, mut host, mut device) = fast();
    let start = bus.sim.now();
    let heard = bus.spawn(async move |cx| {
        let mut heard = Vec::new();
        for _ in 0..3 {
            let event = device.next_event().await;
            heard.push((cx.now(), event, device.speed()));
        }
        heard
    });
    let resumed = bus.spawn(async move |cx| {
        assert_eq!(host.next_event().await, Event::Suspend);
        assert_eq!(host.speed(), Speed::Full);
        cx.until(start + Time::from_ms(50)).await;
        host.resume_send(RESUME).await;
        let end = cx.now();
        cx.delay(Time::from_us(10)).await;
        host.send(&Packet::Sof { frame: 7 }).await;
        (end, host.speed())
    });
    bus.sim.run_until(start + Time::from_us(3200)).unwrap();
    let [dp, dm] = bus.volts();
    assert!(dp > 2.8 && dm < 0.3, "{dp} {dm}");
    let heard = bus.finish(&heard);
    assert!(heard[0].0 - start < Time::from_ms(4));
    let events: Vec<_> = heard.into_iter().map(|(_, event, speed)| (event, speed)).collect();
    let sof = Event::Packet(Ok(Packet::Sof { frame: 7 }));
    let expected =
        [(Event::Suspend, Speed::Full), (Event::Resume, Speed::Full), (sof, Speed::High)];
    assert_eq!(events, expected);
    let (end, speed) = bus.sim.result_take(&resumed).unwrap();
    assert_eq!((end, speed), (start + Time::from_ms(50) + RESUME, Speed::High));
    assert_eq!(bus.sim.findings(), []);
}

#[test]
fn a_resume_at_high_speed_shorter_than_20_ms_is_a_finding() {
    let (mut bus, mut host, mut device) = fast();
    bus.spawn(async move |_| {
        loop {
            device.next_event().await;
        }
    });
    bus.spawn(async move |_| {
        host.next_event().await;
        host.resume_send(Time::from_ms(19)).await;
    });
    assert_eq!(bus.finding(), RESUME_BY);
}

/// Section 7.1.7.7: a device drives K, and the host takes over. The 5 ms in the
/// idle state before that count from the end of the traffic at high speed.
#[test]
fn a_device_wakes_a_bus_that_was_at_high_speed() {
    let (mut bus, mut host, mut device) = fast();
    let woken = bus.spawn(async move |cx| {
        assert_eq!(host.next_event().await, Event::Suspend);
        assert_eq!(host.next_event().await, Event::Resume);
        host.resume_send(RESUME).await;
        cx.delay(Time::from_us(10)).await;
        host.send(&setup()).await;
        host.speed()
    });
    let heard = bus.spawn(async move |cx| {
        assert_eq!(device.next_event().await, Event::Suspend);
        cx.delay(Time::from_ms(2)).await;
        device.resume_send(Time::from_ms(2)).await;
        (device.next_event().await, device.speed())
    });
    assert_eq!(bus.finish(&heard), (Event::Packet(Ok(setup())), Speed::High));
    assert_eq!(bus.sim.result_take(&woken), Some(Speed::High));
    assert_eq!(bus.sim.findings(), []);
}

#[test]
fn a_wakeup_less_than_5_ms_after_high_speed_is_a_finding() {
    let (mut bus, mut host, mut device) = fast();
    bus.spawn(async move |_| {
        host.next_event().await;
        host.next_event().await;
    });
    bus.spawn(async move |cx| {
        device.next_event().await;
        cx.delay(Time::from_ms(1)).await;
        device.resume_send(Time::from_ms(2)).await;
    });
    assert_eq!(bus.finding(), "USB TWTRSM, the idle time before remote wakeup");
}

/// Section 7.1.7.5: a device at high speed sees a reset 3 ms after its start,
/// as it looks the same as a suspend until then, and chirps again.
#[test]
fn a_bus_at_high_speed_can_be_reset() {
    let (mut bus, mut host, mut device) = fast();
    let start = bus.sim.now();
    let host = bus.spawn(async move |_| {
        host.reset_send(RESET).await;
        host.speed()
    });
    let device = bus.spawn(async move |cx| {
        assert_eq!(device.next_event().await, Event::Reset);
        let heard = cx.now();
        (device.chirp().await, heard)
    });
    let (speed, heard) = bus.finish(&device);
    assert_eq!([bus.sim.result_take(&host).unwrap(), speed], [Speed::High; 2]);
    // 3.0 ms to 3.125 ms (TWTREV) and 100 µs to 875 µs (TWTRSTHS).
    let after = heard - start;
    assert!((Time::from_us(3100)..=Time::from_us(4000)).contains(&after), "{after}");
    assert_eq!(bus.sim.findings(), []);
}

/// Section 7.1.7.3: without the termination of the device, the voltage in the
/// end of a start-of-frame packet doubles, which is over 625 mV. Only that
/// packet is long enough to tell.
#[test]
fn a_host_sees_in_a_start_of_frame_packet_that_the_device_has_gone() {
    let (mut bus, mut host, device) = fast();
    let connection = device.connection;
    let seen = bus.spawn(async move |cx| {
        let sof = Packet::Sof { frame: 1 };
        host.send_next(&sof).await;
        let before = host.is_disconnected();
        for driver in device.high_speed().data {
            cx.drive(driver, Drive::HighZ);
        }
        host.send_next(&setup()).await;
        let token = host.is_disconnected();
        host.send_next(&sof).await;
        let after = host.is_disconnected();
        host.high_speed_leave();
        (before, token, after, host.speed())
    });
    assert_eq!(bus.finish(&seen), (false, false, true, Speed::Full));
    assert!(connection.high_speed.is_some());
}

/// The finding of a host whose device chirps for `chirp`, `after` the start of
/// the reset.
fn device_chirp_finding(after: Time, chirp: Time) -> &'static str {
    let mut bus = Bus::new();
    let (mut host, device) = (bus.host(), bus.device());
    bus.spawn(async move |_| host.reset_send(RESET).await);
    bus.spawn(async move |cx| {
        let driver = device.high_speed().chirp;
        cx.delay(after).await;
        cx.drive(driver, CHIRP_DRIVE);
        cx.delay(chirp).await;
        cx.drive(driver, Drive::HighZ);
        cx.delay(Time::from_ms(100)).await;
    });
    bus.finding()
}

/// Table 7-14: TUCH of at least 1.0 ms, and TUCHEND of at most 7.0 ms.
#[test]
fn a_chirp_of_a_device_that_is_too_short_or_too_late_is_a_finding() {
    let ms = Time::from_ms;
    let by = device_chirp_finding(ms(1), Time::from_us(900));
    assert_eq!(by, "USB TUCH, the duration of a device's chirp");
    let by = device_chirp_finding(ms(6), ms(2));
    assert_eq!(by, "USB TUCHEND, the time by which a device's chirp has to end");
}

/// What a device makes of a host that waits for `wait` after its chirp and then
/// sends `chirps` of `span`.
fn host_chirps(wait: Time, span: Time, chirps: usize) -> Result<Speed, &'static str> {
    let mut bus = Bus::new();
    let (host, mut device) = (bus.host(), bus.device());
    let speed = bus.spawn(async move |_| {
        device.next_event().await;
        device.chirp().await
    });
    bus.spawn(async move |cx| {
        host.high_speed_drive(LineState::Se0);
        cx.delay(RESET_DETECT + DEVICE_CHIRP + wait).await;
        for state in [LineState::K, LineState::J].into_iter().cycle().take(chirps) {
            host.high_speed_drive(state);
            cx.delay(span).await;
        }
        host.high_speed_drive(LineState::Se0);
    });
    match bus.sim.run_until(Time::from_ms(8)) {
        Ok(_) => Ok(bus.sim.result_take(&speed).unwrap()),
        Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => Err(by),
        Err(other) => panic!("{other:?}"),
    }
}

/// Section 7.1.7.5: "At a minimum, the device is required to see the sequence
/// Chirp K-J-K-J-K-J", and table 7-13: TWTDCH of at most 100 µs and TDCHBIT of
/// 40 µs to 60 µs.
#[test]
fn a_device_goes_by_six_chirps_of_the_host_and_checks_them() {
    let us = Time::from_us;
    assert_eq!(host_chirps(us(10), us(50), 6), Ok(Speed::High));
    assert_eq!(host_chirps(us(10), us(50), 5), Ok(Speed::Full));
    assert_eq!(host_chirps(us(99), us(40), 8), Ok(Speed::High));
    assert_eq!(host_chirps(us(0), us(60), 8), Ok(Speed::High));
    let late = "USB TWTDCH, the time from a device's chirp to the host's";
    assert_eq!(host_chirps(us(101), us(50), 8), Err(late));
    let bit = "USB TDCHBIT, the duration of a host's chirp";
    assert_eq!(host_chirps(us(10), us(39), 8), Err(bit));
    assert_eq!(host_chirps(us(10), us(61), 8), Err(bit));
}

fn encode_high(bytes: &[u8]) -> Vec<Symbol> {
    high_speed::encode(bytes)
}

/// What a device finds first in a start-of-frame packet of the host at `hz`,
/// with each change moved by `shift`, in picoseconds.
fn found_in(hz: u64, shift: impl Fn(u64) -> i64 + Send + 'static) -> Option<&'static str> {
    let (mut bus, host, mut device) = fast();
    let packet = Packet::Sof { frame: 0x155 };
    let symbols = encode_high(&packet.to_bytes());
    let start = bus.sim.now() + Time::from_us(1);
    bus.spawn(async move |cx| {
        let clock = Clock::starting(hz, start);
        for (bit, &symbol) in (0..).zip(&symbols) {
            let ps = clock.time_of_edge(bit).as_ps().checked_add_signed(shift(bit)).unwrap();
            cx.until(Time::from_ps(ps)).await;
            host.high_speed_drive(symbol.into());
        }
        cx.until(clock.time_of_edge(symbols.len() as u64)).await;
        host.high_speed_drive(LineState::Se0);
    });
    let heard = bus.spawn(async move |_| device.receive().await);
    match bus.sim.run_until(start + Time::from_us(10)) {
        Ok(_) => assert_eq!(bus.sim.result_take(&heard), Some(Ok(packet))),
        Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => return Some(by),
        Err(other) => panic!("{other:?}"),
    }
    None
}

/// Section 7.1.2.2, template 1: a transition is within 7.5% of a bit time, 156
/// ps, and section 7.1.11: 480 Mb/s within 500 ppm.
#[test]
fn the_source_of_a_high_speed_packet_is_checked() {
    let one = |late| move |bit| if bit == 9 { late } else { 0 };
    assert_eq!(found_in(480_000_000, one(150)), None);
    assert_eq!(found_in(480_000_000, one(-150)), None);
    let eye = "USB template 1, the eye pattern of a high-speed source";
    assert_eq!(found_in(480_000_000, one(160)), Some(eye));
    assert_eq!(found_in(480_230_000, |_| 0), None);
    let rate = "USB THSDRAT, the high-speed data rate";
    assert_eq!(found_in(480_260_000, |_| 0), Some(rate));
    assert_eq!(found_in(479_740_000, |_| 0), Some(rate));
}

#[test]
fn packets_of_the_host_closer_than_88_bit_times_are_a_finding() {
    let run = |bits| {
        let (mut bus, mut host, mut device) = fast();
        bus.spawn(async move |cx| {
            host.send(&setup()).await;
            cx.delay(high(bits)).await;
            host.send(&setup()).await;
        });
        let heard = bus.spawn(async move |_| [device.receive().await, device.receive().await]);
        match bus.sim.run_until(Time::from_ms(11)) {
            Ok(_) => assert!(bus.sim.result_take(&heard).is_some()),
            Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => {
                return Some(by);
            }
            Err(other) => panic!("{other:?}"),
        }
        None
    };
    assert_eq!(run(89), None);
    let by = "USB THSIPDSD, the inter-packet delay between packets of the host";
    assert_eq!(run(86), Some(by));
}

/// Run a device in a test mode for 10 ms, with a host that does as `host` says.
/// Returns what that gave, and the voltages in the end.
fn test_mode<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    mode: TestMode,
    host_does: impl FnOnce(Transceiver, TaskCx) -> F + Send + 'static,
) -> (Option<T>, [f64; 2]) {
    let (mut bus, host, mut device) = fast();
    bus.spawn(async move |_| device.test_run(mode).await);
    let task = bus.spawn(async move |cx| host_does(host, cx).await);
    assert_eq!(bus.sim.run_until(Time::from_ms(20)), Ok(Stop::Deadline));
    (bus.sim.result_take(&task), bus.volts())
}

/// Section 7.1.20, Test_J and Test_K, and table 7-3 for the levels.
#[test]
fn in_test_j_and_test_k_a_port_holds_the_bus_at_that_state() {
    close(test_mode(TestMode::J, async |_, _| ()).1, [0.4, 0.0]);
    close(test_mode(TestMode::K, async |_, _| ()).1, [0.0, 0.4]);
}

/// Section 7.1.20, Test_SE0_NAK: the port "must enter the high-speed receive
/// mode and remain in that mode", and "respond to any IN token packet with a
/// NAK handshake".
#[test]
fn in_test_se0_nak_a_device_stays_at_high_speed_and_answers_every_in_with_nak() {
    let (answers, _) = test_mode(TestMode::Se0Nak, async |mut host, cx| {
        let mut answers = Vec::new();
        // The second after far longer than the 3 ms of a suspend.
        for (address, pid) in [(5, TokenPid::In), (9, TokenPid::In), (9, TokenPid::Out)] {
            host.send_next(&Packet::Token { pid, address, endpoint: 1 }).await;
            answers.push(host.response_receive().await);
            if address == 5 {
                cx.delay(Time::from_ms(5)).await;
            }
        }
        answers
    });
    let nak = Some(Ok(Packet::Handshake(HandshakePid::Nak)));
    assert_eq!(answers, Some(vec![nak.clone(), nak, None]));
}

/// Section 7.1.20, Test_Packet: "a port must repetitively transmit the
/// following test packet", with at most 125 µs between them.
#[test]
fn in_test_packet_a_port_sends_the_test_packet_again_and_again() {
    let (packets, _) = test_mode(TestMode::Packet, async |mut host, _| {
        host.next_event().await;
        let first = host.last_end().unwrap();
        let mut packets = Vec::new();
        for _ in 0..10 {
            packets.push(host.next_event().await);
        }
        (packets, host.last_end().unwrap() - first)
    });
    let (packets, time) = packets.unwrap();
    assert_eq!(packets, vec![Event::Packet(Ok(Packet::test())); 10]);
    assert!(time < Time::from_us(125) * 10, "{time:?}");
}
