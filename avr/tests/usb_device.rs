//! A USB device in C, `tests/firmware/usb-device.c`, on the ATmega32U4 and the
//! ATmega16U2, and a host that talks to it over D+ and D-.
//!
//! The device answers the standard requests. The sections cited are those of
//! the USB 2.0 specification of 27 April 2000.

use std::collections::BTreeMap;

use microsim_avr::mega::{Config, Standalone};
use microsim_avr::{Device, atmega16u2, atmega32u4};
use microsim_core::Fault;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Builder, Stop, Time};
use microsim_devices::usb::descriptor::{Configuration, Interface, TransferType};
use microsim_devices::usb::{ControlError, Host, Recipient, RequestError, Stage, TransferError};
use microsim_loader::{EM_AVR, elf_parse};
use microsim_proto::usb::Pins;
use microsim_proto::usb::transaction::{Direction, Endpoint};

use crate::crystal::on_16_mhz;

const ADDRESS: u8 = 5;

/// A chip that runs the device.
struct Target {
    device: fn() -> &'static Device,
    /// The low, high and extended fuses: a crystal, and neither the boot loader
    /// nor HWB, which an Arduino's fuses have.
    fuses: [u8; 3],
    xtal: [&'static str; 2],
    elf: &'static str,
    /// The maximum packet size of endpoint 0.
    control: usize,
    /// The maximum packet size of the bulk endpoints.
    bulk: usize,
}

const TARGETS: [Target; 2] = [
    Target {
        device: atmega32u4::device,
        fuses: [0xFF, 0xD9, 0xFB],
        xtal: ["XTAL1", "XTAL2"],
        elf: concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/usb-device-32u4.elf"),
        control: 64,
        bulk: 64,
    },
    Target {
        device: atmega16u2::device,
        fuses: [0xEF, 0xD9, 0xFC],
        xtal: ["XTAL1", "PC0"],
        elf: concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/usb-device-16u2.elf"),
        control: 8,
        bulk: 32,
    },
];

/// A host at the socket `J1`, whose bus is `pins`.
///
/// Nets take no side between two pulls, so the host leaves out its pull-down on
/// D+.
pub fn host_on(socket: &mut Builder<'_>, pins: Pins) -> Host {
    let pull_down = socket.driver_add(pins.dm, Electrical::PLACEHOLDER);
    socket.drive(pull_down, Drive::PullDown);
    Host::new(socket, pins, "a USB host")
}

/// Run the device on `target` for as long as `script` does, which the host
/// starts once the device has attached, and return what that does.
fn run<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    target: &Target,
    script: impl FnOnce(Host) -> F + Send + 'static,
) -> Result<T, Fault> {
    let config = Config::new((target.device)()).fuses(&target.fuses).skip_start_up();
    run_on(on_16_mhz(config, target.xtal), target.elf, host_on, script)
}

/// As [`run`], for the device in `elf` on `mcu` and the host that `host` makes.
fn run_on<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    mut mcu: Standalone,
    elf: &str,
    host: impl FnOnce(&mut Builder<'_>, Pins) -> Host,
    script: impl FnOnce(Host) -> F + Send + 'static,
) -> Result<T, Fault> {
    mcu.load(&elf_parse(&std::fs::read(elf).unwrap(), EM_AVR).unwrap()).unwrap();
    let pins = Pins { dp: mcu.pad("DP").unwrap(), dm: mcu.pad("DM").unwrap() };
    let vbus = mcu.pad("VBUS").ok();
    let mut socket = mcu.sim.component_build("J1", None).on(mcu.rails);
    if let Some(vbus) = vbus {
        let driver = socket.driver_add(vbus, Electrical::PLACEHOLDER);
        socket.drive(driver, Drive::High);
    }
    let host = host(&mut socket, pins);
    let task = socket.spawn(|cx| async move {
        cx.until(Time::from_ms(5)).await;
        let result = script(host).await;
        cx.stop();
        result
    });
    assert_eq!(mcu.run_until(Time::from_secs(2))?, Stop::Requested);
    Ok(mcu.sim.result_take(&task).expect("the script has ended"))
}

/// Sections 9.1.2 and 9.4: the host resets the device, reads its descriptors
/// and gives it an address. Its first request, of 64 bytes, ends early on the
/// ATmega16U2, whose endpoint 0 has packets of 8 bytes.
#[test]
fn a_host_enumerates_the_device() {
    for target in &TARGETS {
        let found = run(target, |mut host| async move { host.enumerate(ADDRESS).await });
        let found = found.unwrap().unwrap();
        assert_eq!((found.control.address, found.control.max_packet), (ADDRESS, target.control));
        assert_eq!((found.device.vendor, found.device.product), (0x1209, 1));
        let strings = [(1, "Microsim"), (2, "Adds 1!")];
        let strings: BTreeMap<_, _> = strings.map(|(n, text)| (n, text.to_owned())).into();
        assert_eq!((found.language, found.strings), (Some(0x0409), strings));

        let [configuration] = &found.configurations[..] else { panic!("one configuration") };
        let settings = [TransferType::Bulk, TransferType::Isochronous].map(endpoints_of);
        assert_eq!(endpoints(configuration), settings);
    }
}

/// The endpoints of each alternate setting of a configuration's interface.
fn endpoints(configuration: &Configuration) -> Vec<Vec<(u8, TransferType)>> {
    let endpoints = |interface: &Interface| {
        let endpoints = interface.endpoints.iter();
        endpoints.map(|endpoint| (endpoint.address, endpoint.transfer_type())).collect()
    };
    configuration.interfaces.iter().map(endpoints).collect()
}

/// The endpoints of the device's interface, with 3 and 4 of type `data`.
fn endpoints_of(data: TransferType) -> Vec<(u8, TransferType)> {
    vec![(0x81, TransferType::Interrupt), (0x03, data), (0x84, data)]
}

/// Section 9.4.7: the host selects the configuration, which GET_CONFIGURATION
/// then returns. Section 9.2.7: a request that the device does not support gets
/// a STALL, and the next is answered again.
#[test]
fn the_host_configures_the_device_and_a_stall_does_not_stay() {
    for target in &TARGETS {
        let script = |mut host: Host| async move {
            let mut control = host.enumerate(ADDRESS).await?.control;
            let before = host.configuration_get(&mut control).await?;
            host.configuration_set(&mut control, 1).await?;
            let after = host.configuration_get(&mut control).await?;
            // The device has no interface to ask for its status.
            let stalled = host.status_get(&mut control, Recipient::Interface(0)).await;
            let status = host.status_get(&mut control, Recipient::Device).await?;
            Ok::<_, RequestError>((before, after, stalled, status))
        };
        let (before, after, stalled, status) = run(target, script).unwrap().unwrap();
        assert_eq!((before, after, status), (0, 1, 0));
        assert_eq!(stalled, Err(RequestError::Control(ControlError::Stall(Stage::Data))));
    }
}

/// The device's bulk endpoints, configured, and endpoint 0.
struct Pipes {
    control: Endpoint,
    output: Endpoint,
    input: Endpoint,
}

/// Enumerate and configure the device, whose bulk packets are of `size`.
async fn configure(host: &mut Host, size: usize) -> Pipes {
    let mut control = host.enumerate(ADDRESS).await.unwrap().control;
    host.configuration_set(&mut control, 1).await.unwrap();
    let bulk = |number| Endpoint { max_packet: size, ..Endpoint::new(ADDRESS, number) };
    Pipes { control, output: bulk(3), input: bulk(4) }
}

/// Send `data` to the device and return what it sends back.
async fn echo(host: &mut Host, pipes: &mut Pipes, data: &[u8]) -> Result<Vec<u8>, TransferError> {
    host.bulk_out(&mut pipes.output, data).await?;
    host.bulk_in(&mut pipes.input, data.len()).await
}

fn plus_one(data: &[u8]) -> Vec<u8> {
    data.iter().map(|byte| byte.wrapping_add(1)).collect()
}

/// Section 5.8: bulk transfers of several packets, the last one short, in both
/// directions and through both banks. Section 5.7: the interrupt endpoint has
/// the count of packets as it was when its bank was last free.
#[test]
fn the_device_sends_back_what_it_receives() {
    for target in &TARGETS {
        let size = target.bulk;
        let data: Vec<u8> = (0..2 * size + 10).map(|n| n as u8 ^ 0xA5).collect();
        let sent = data.clone();
        let script = move |mut host: Host| async move {
            let mut pipes = configure(&mut host, size).await;
            let mut count = Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, 1) };
            let mut results = Vec::new();
            for _ in 0..3 {
                let back = echo(&mut host, &mut pipes, &sent).await.unwrap();
                results.push((back, host.interrupt_in(&mut count, 1).await.unwrap()));
            }
            results
        };
        // The first packet of each transfer finds the bank of the count free.
        let expected = [1, 4, 7].map(|count| (plus_one(&data), vec![count, 0]));
        assert_eq!(run(target, script).unwrap(), expected);
    }
}

/// Section 9.4.5: SET_FEATURE halts an endpoint, which then STALLs, and
/// CLEAR_FEATURE ends that, with the toggle at DATA0 again.
#[test]
fn the_host_halts_an_endpoint_and_clears_the_halt() {
    for target in &TARGETS {
        let size = target.bulk;
        let script = move |mut host: Host| async move {
            let mut pipes = configure(&mut host, size).await;
            // Leaves both toggles at DATA1.
            let before = echo(&mut host, &mut pipes, &[1]).await;
            host.control_write(&mut pipes.control, halt(0x03), &[]).await.unwrap();
            let output = host.bulk_out(&mut pipes.output, &[2]).await;
            host.halt_clear(&mut pipes.control, &mut pipes.output, Direction::Out).await.unwrap();
            host.control_write(&mut pipes.control, halt(0x84), &[]).await.unwrap();
            let input = host.bulk_in(&mut pipes.input, 1).await;
            host.halt_clear(&mut pipes.control, &mut pipes.input, Direction::In).await.unwrap();
            let after = echo(&mut host, &mut pipes, &[3]).await;
            (before, output, input, after)
        };
        let stall = TransferError::Stall;
        let expected = (Ok(vec![2]), Err(stall.clone()), Err(stall), Ok(vec![4]));
        assert_eq!(run(target, script).unwrap(), expected);
    }
}

/// SET_FEATURE of ENDPOINT_HALT for the endpoint at `address` (section 9.4.9).
fn halt(address: u8) -> [u8; 8] {
    [0x02, 3, 0, 0, address, 0, 0, 0]
}

/// Section 9.4.10: the host selects the interface's alternate setting, whose
/// data endpoints are isochronous. Section 5.6: a packet in each frame, without
/// a handshake. The device sends an empty one while it has nothing to send
/// back.
#[test]
fn isochronous_data_comes_back_a_frame_later() {
    for target in &TARGETS {
        let size = target.bulk;
        let packet = move |n: u8| vec![n; size - usize::from(n)];
        let script = move |mut host: Host| async move {
            let Pipes { mut control, output, input } = configure(&mut host, size).await;
            host.interface_set(&mut control, 0, 1).await.unwrap();
            let mut back = vec![host.isochronous_in(&input).await.unwrap()];
            for n in 0..5 {
                host.isochronous_out(&output, &packet(n)).await.unwrap();
                back.push(host.isochronous_in(&input).await.unwrap());
            }
            back
        };
        let expected = (0..5).map(|n| plus_one(&packet(n)));
        let expected: Vec<_> = std::iter::once(vec![]).chain(expected).collect();
        assert_eq!(run(target, script).unwrap(), expected);
    }
}

/// Section 9.4.9: SET_FEATURE of DEVICE_REMOTE_WAKEUP lets the device wake the
/// host. Section 7.1.7.7: it signals once the bus has been idle for 5 ms, and
/// the host then resumes the bus. The device is configured as before.
#[test]
fn the_device_wakes_the_host_from_a_suspend() {
    for target in &TARGETS {
        let size = target.bulk;
        let script = move |mut host: Host| async move {
            let mut pipes = configure(&mut host, size).await;
            wake_up(&mut host, &mut pipes.control).await;
            echo(&mut host, &mut pipes, &[1, 2, 3]).await
        };
        assert_eq!(run(target, script).unwrap(), Ok(vec![2, 3, 4]));
    }
}

/// Let the device wake the host, and suspend the bus until it does.
async fn wake_up(host: &mut Host, control: &mut Endpoint) {
    host.control_write(control, [0, 3, 1, 0, 0, 0, 0, 0], &[]).await.unwrap();
    assert_eq!(host.status_get(control, Recipient::Device).await, Ok(1 << 1));
    host.suspend().await;
    host.resumed().await;
}

/// The device at low speed on an ATmega32U4 without a crystal: the CPU and the
/// PLL run from the RC oscillator (Atmel-7766J section 21.4). It has only
/// control and interrupt endpoints (sections 5.6.4 and 5.8.4), of 8 bytes. The
/// host enumerates it, sends data that comes back, and is woken by it.
#[test]
fn a_low_speed_device_works_without_a_crystal() {
    const ELF: &str =
        concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/usb-device-low-speed.elf");
    // The RC oscillator without CKDIV8, and neither the boot loader nor HWB.
    let config = Config::new(atmega32u4::device()).fuses(&[0xE2, 0xD9, 0xFB]).skip_start_up();
    let host = |socket: &mut Builder<'_>, pins: Pins| {
        let pull_down = socket.driver_add(pins.dp, Electrical::PLACEHOLDER);
        socket.drive(pull_down, Drive::PullDown);
        Host::low_speed(socket, pins, "a USB host")
    };
    let script = |mut host: Host| async move {
        let found = host.enumerate(ADDRESS).await.unwrap();
        let mut control = found.control;
        host.configuration_set(&mut control, 1).await.unwrap();
        let endpoint = |number| Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, number) };
        let (mut output, mut input) = (endpoint(3), endpoint(4));
        let mut back = Vec::new();
        for data in [&[1, 2, 3, 4, 5, 6, 7, 8][..], &[9]] {
            host.interrupt_out(&mut output, 10, data).await.unwrap();
            back.push(host.interrupt_in(&mut input, 10).await.unwrap());
            wake_up(&mut host, &mut control).await;
        }
        (endpoints(&found.configurations[0]), back)
    };
    let (endpoints, back) = run_on(Standalone::new(config).unwrap(), ELF, host, script).unwrap();
    assert_eq!(endpoints, [endpoints_of(TransferType::Interrupt)]);
    assert_eq!(back, [vec![2, 3, 4, 5, 6, 7, 8, 9], vec![10]]);
}
