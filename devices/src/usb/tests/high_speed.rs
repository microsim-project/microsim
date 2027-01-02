//! Tests of the host on a bus at high speed. They cite the USB 2.0
//! specification of 27 April 2000.

use microsim_core::sim::{Builder, State};
use microsim_proto::usb::Connection;

use super::*;
use crate::usb::HIGH_SPEED_MAX_PACKET;
use crate::usb::descriptor::Configuration;
use crate::usb::descriptor::tests::{CONFIGURATION, DEVICE};
use crate::usb::request::tests::{Descriptors, Seen, device_on};

const MICROFRAME: Time = Time::from_us(125);

/// A host for high speed, and a device with a pull-up and a connection that is
/// capable of it, or not.
struct Bench {
    sim: Sim,
    device: ComponentId,
    connection: Connection,
}

/// A bench whose bench task runs `test` from [`START`].
fn bench<T, F>(
    is_capable: bool,
    test: impl FnOnce(Host, TaskCx) -> F + Send + 'static,
) -> (Bench, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let [bench, u1, device] = ["bench", "U1", "U2"].map(|name| {
        let id = sim.component_add(name, None);
        sim.rails_set(id, rails);
        id
    });
    let pulls = Electrical { pull_up: 1_500.0, pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
    let mut builder = sim.build(u1);
    for net in [pins.dp, pins.dm] {
        let pull_down = builder.driver_add(net, pulls);
        builder.drive(pull_down, Drive::PullDown);
    }
    let host = Host::high_speed(&mut builder, pins, "a USB host");
    let mut builder = sim.build(device);
    let pull_up = builder.driver_add(pins.dp, pulls);
    builder.drive(pull_up, Drive::PullUp);
    let mut connection = Connection::new(&mut builder, pins, "a USB device");
    if is_capable {
        connection = connection.with_high_speed(&mut builder, Some(pull_up));
    }
    let task = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        test(host, cx).await
    });
    (Bench { sim, device, connection }, task)
}

impl Bench {
    /// Run `function` as the device, reset and at [`ADDRESS`].
    fn function<T, F>(
        &mut self,
        function: impl FnOnce(Function, TaskCx) -> F + Send + 'static,
    ) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let mut builder: Builder = self.sim.build(self.device);
        let mut device = Function::connect(builder.cx(), self.connection);
        builder.spawn(move |cx| async move {
            assert_eq!(device.token().await, Err(Reset));
            device.address_set(ADDRESS);
            function(device, cx).await
        })
    }

    /// A device that answers requests from `descriptors`.
    fn device(&mut self, descriptors: Descriptors) -> State<Seen> {
        device_on(self.connection, &mut self.sim.build(self.device), descriptors)
    }

    fn found_by(&mut self, end: Time) -> &'static str {
        match self.sim.run_until(end) {
            Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => by,
            other => panic!("no finding but {other:?}"),
        }
    }
}

/// Descriptors of a device at high speed.
fn descriptors() -> Descriptors {
    let mut descriptors = Descriptors::new();
    descriptors.device[7] = 64;
    descriptors
}

// USB 2.0 section 8.4.3.1: "High-speed devices see an SOF packet with the same
// frame number eight times (every 125 µs) during each 1 ms period."
#[test]
fn a_high_speed_host_sends_each_frame_number_in_eight_microframes() {
    let (mut bench, _) = bench(true, |mut host, _| async move {
        host.reset().await;
        assert_eq!(host.speed(), Speed::High);
    });
    let heard = bench.function(|mut device, _| async move {
        let mut heard = Vec::new();
        while heard.len() < 20 {
            let event = device.transceiver().next_event().await;
            let Event::Packet(Ok(Packet::Sof { frame })) = event else { panic!("{event:?}") };
            heard.push((device.transceiver().last_end().unwrap(), frame));
        }
        heard
    });
    let heard = finish(&mut bench.sim, &heard, Time::from_ms(54));
    let numbers: Vec<u16> = heard.iter().map(|&(_, frame)| frame).collect();
    assert_eq!(numbers, [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2]);
    assert!(heard.windows(2).all(|pair| pair[1].0 - pair[0].0 == MICROFRAME));
}

// USB 2.0 sections 9.1.2 and 9.6.2: the device_qualifier descriptor has what
// the device is at the other speed.
#[test]
fn a_high_speed_device_enumerates_with_its_qualifier() {
    let (mut bench, task) = bench(true, |mut host, _| async move {
        let found = host.enumerate(ADDRESS).await.unwrap();
        let mut control = found.control;
        let other = host.other_speed_configuration_descriptor(&mut control, 0).await;
        (host.speed(), found, other)
    });
    let mut descriptors = descriptors();
    let mut other = CONFIGURATION.to_vec();
    other[1] = 7;
    descriptors.other_speed = Some([vec![10, 6, 0, 2, 0, 0, 0, 8, 1, 0], other]);
    bench.device(descriptors);
    let (speed, found, other) = finish(&mut bench.sim, &task, Time::from_ms(150));
    assert_eq!(speed, Speed::High);
    assert_eq!((found.device.max_packet0, found.device.product), (64, 0x5678));
    assert_eq!(found.strings.len(), 3);
    assert_eq!(found.qualifier.map(|qualifier| qualifier.max_packet0), Some(8));
    assert_eq!(other, Ok(Configuration::parse(&CONFIGURATION).unwrap()));
}

// USB 2.0 section 9.6.1: only a device "that has different device information
// for full-speed and high-speed must also have a device_qualifier descriptor".
#[test]
fn a_high_speed_device_without_a_qualifier_enumerates() {
    let (mut bench, task) =
        bench(true, |mut host, _| async move { host.enumerate(ADDRESS).await.unwrap() });
    bench.device(descriptors());
    let found = finish(&mut bench.sim, &task, Time::from_ms(150));
    assert_eq!(found.qualifier, None);
}

// USB 2.0 section 7.1.7.5: with a device that is only capable of full speed the
// bus stays at it.
#[test]
fn a_host_for_high_speed_enumerates_a_full_speed_device_at_full_speed() {
    let (mut bench, task) = bench(false, |mut host, _| async move {
        let found = host.enumerate(ADDRESS).await.unwrap();
        (host.speed(), found.device.max_packet0)
    });
    bench.device(Descriptors::new());
    assert_eq!(finish(&mut bench.sim, &task, Time::from_ms(200)), (Speed::Full, DEVICE[7]));
}

// USB 2.0 section 5.5.3: "High-speed devices are required to have a maximum
// data payload size of 64 bytes" for endpoint 0.
#[test]
fn endpoint_0_of_fewer_than_64_bytes_at_high_speed_is_a_finding() {
    let (mut bench, _) = bench(true, |mut host, _| async move { host.enumerate(ADDRESS).await });
    bench.device(Descriptors::new());
    let by = "USB, a bMaxPacketSize0 other than 64 at high speed";
    assert_eq!(bench.found_by(Time::from_ms(150)), by);
}

/// Take `count` OUTs of endpoint 1 as a whole, where each packet leaves no room
/// for the next for 20 µs, and then answer INs with the same, in packets of 512
/// bytes. Returns the PINGs that it refused.
async fn echo(mut device: Function, cx: TaskCx, count: usize) -> usize {
    let (mut data, mut sent, mut refused) = (Vec::new(), 0, 0);
    let mut taken = Time::ZERO;
    loop {
        let Ok((pid, endpoint)) = device.token().await else { panic!("a second reset") };
        let has_room = cx.now() >= taken + Time::from_us(20);
        match pid {
            TokenPid::Ping if has_room => device.ping(OutReply::Accept).await,
            TokenPid::Ping => {
                refused += 1;
                device.ping(OutReply::Nak).await;
            }
            TokenPid::Out => {
                data.extend(device.out(endpoint, OutReply::Last).await.expect("room"));
                taken = cx.now();
            }
            TokenPid::In => {
                let end = (sent + HIGH_SPEED_MAX_PACKET).min(data.len());
                assert!(device.r#in(endpoint, InReply::Data(data[sent..end].to_vec())).await);
                sent = end;
                if sent == count {
                    return refused;
                }
            }
            TokenPid::Setup => unreachable!("there are no requests"),
        }
    }
}

// USB 2.0 sections 5.8.3 and 8.5.1: bulk endpoints have packets of 512 bytes at
// high speed, and the host asks with PING whether there is room.
#[test]
fn bulk_transfers_at_high_speed_have_packets_of_512_bytes_and_pings() {
    const SIZE: usize = 2000;
    let data: Vec<u8> = (0..SIZE).map(|n| (n % 251) as u8).collect();
    let sent = data.clone();
    let (mut bench, task) = bench(true, move |mut host, _| async move {
        host.reset().await;
        let mut out = Endpoint { max_packet: HIGH_SPEED_MAX_PACKET, ..Endpoint::new(ADDRESS, 1) };
        let mut back = out;
        host.bulk_out(&mut out, &sent).await.unwrap();
        host.bulk_in(&mut back, SIZE).await
    });
    let refused = bench.function(|device, cx| echo(device, cx, SIZE));
    assert_eq!(finish(&mut bench.sim, &task, Time::from_ms(65)), Ok(data));
    assert!(finish(&mut bench.sim, &refused, Time::from_ms(65)) > 10);
}

// USB 2.0 section 5.9.2: up to three transactions in a microframe.
#[test]
fn an_isochronous_endpoint_of_high_bandwidth_moves_3072_bytes_in_a_microframe() {
    let endpoint = Endpoint { max_packet: 1024, transactions: 3, ..Endpoint::new(ADDRESS, 1) };
    let (mut bench, task) = bench(true, move |mut host, _| async move {
        host.reset().await;
        for n in 0..2 {
            host.isochronous_out(&endpoint, &[n; 3072]).await.unwrap();
        }
        let data = host.isochronous_in(&endpoint).await.unwrap();
        (data.len(), data[2048])
    });
    let taken = bench.function(|mut device, cx| async move {
        let mut taken = Vec::new();
        for _ in 0..6 {
            device.token().await.expect("no second reset");
            let (pid, data) = device.isochronous_out_part().await.expect("no error");
            taken.push((cx.now(), pid, data[0]));
        }
        for more in [2, 1, 0] {
            device.token().await.expect("no second reset");
            device.isochronous_in_part(vec![more; 1024], more).await;
        }
        taken
    });
    assert_eq!(finish(&mut bench.sim, &task, Time::from_ms(65)), (3072, 0));
    let taken = finish(&mut bench.sim, &taken, Time::from_ms(65));
    use DataPid::{Data2, MData};
    let pids: Vec<_> = taken.iter().map(|&(_, pid, data)| (pid, data)).collect();
    assert_eq!(pids, [(MData, 0), (MData, 0), (Data2, 0), (MData, 1), (MData, 1), (Data2, 1)]);
    assert_eq!(taken[3].0 - taken[0].0, MICROFRAME);
}

// USB 2.0 section 5.7.4, and table 9-13 for the period: a NAK has the host try
// again in the next period.
#[test]
fn an_interrupt_endpoint_is_polled_in_microframes_at_high_speed() {
    let (mut bench, task) = bench(true, |mut host, _| async move {
        host.reset().await;
        let mut endpoint = Endpoint { max_packet: 1024, ..Endpoint::new(ADDRESS, 1) };
        host.interrupt_out(&mut endpoint, 4, &[5; 1024]).await
    });
    let tokens = bench.function(|mut device, cx| async move {
        let mut tokens = Vec::new();
        for reply in [OutReply::Nak, OutReply::Nak, OutReply::Accept] {
            let (pid, endpoint) = device.token().await.expect("no second reset");
            tokens.push((cx.now(), pid));
            device.out(endpoint, reply).await;
        }
        tokens
    });
    assert_eq!(finish(&mut bench.sim, &task, Time::from_ms(65)), Ok(()));
    let tokens = finish(&mut bench.sim, &tokens, Time::from_ms(65));
    assert!(tokens.iter().all(|&(_, pid)| pid == TokenPid::Out), "{tokens:?}");
    assert!(tokens.windows(2).all(|pair| pair[1].0 - pair[0].0 == MICROFRAME * 4), "{tokens:?}");
}

// USB 2.0 section 11.2.5, table 11-3: EOF1 is 560 bit times before the end of a
// microframe. An IN of 512 bytes takes at most 6,500 bit times, 13.5 µs.
#[test]
fn a_high_speed_transaction_that_might_not_fit_in_the_microframe_waits() {
    let late = RESET_END + Time::from_ms(12);
    for (before, waits) in [(16, false), (14, true)] {
        let (mut bench, task) = bench(true, move |mut host, cx| async move {
            host.reset().await;
            cx.until(late - Time::from_us(before)).await;
            let mut endpoint = Endpoint { max_packet: 512, ..Endpoint::new(ADDRESS, 1) };
            assert_eq!(host.r#in(&mut endpoint).await, Err(Failure::Timeout));
            cx.now()
        });
        bench.function(|_, _| async {});
        let done = finish(&mut bench.sim, &task, Time::from_ms(65));
        assert_eq!(done > late, waits, "{before} us before the end");
    }
}

// USB 2.0 section 7.1.7.6 and 7.1.7.7: a suspend and resume take the bus back
// to high speed, also right after one another.
#[test]
fn a_high_speed_bus_is_at_high_speed_again_after_a_suspend() {
    for wait in [0, 10] {
        let (mut bench, task) = bench(true, move |mut host, cx| async move {
            let found = host.enumerate(ADDRESS).await.unwrap();
            host.suspend().await;
            cx.delay(Time::from_ms(wait)).await;
            host.resume().await;
            let mut control = found.control;
            let device = host.device_descriptor(&mut control).await;
            (host.speed(), device.as_ref() == Ok(&found.device))
        });
        bench.device(descriptors());
        assert_eq!(finish(&mut bench.sim, &task, Time::from_ms(200)), (Speed::High, true));
    }
}

// USB 2.0 section 7.1.7.3: the host sees in a start-of-frame packet that the
// device has gone.
#[test]
fn a_device_that_goes_away_at_high_speed_faults() {
    let (mut bench, _) = bench(true, |mut host, _| async move { host.reset().await });
    let connection = bench.connection;
    bench.function(move |_, cx| async move {
        cx.delay(Time::from_ms(60)).await;
        connection.release(&cx);
    });
    let fault = bench.sim.run_until(Time::from_ms(120)).unwrap_err().to_string();
    assert!(fault.contains("a USB disconnect"), "{fault}");
}
