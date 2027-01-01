//! USB devices at full speed, with a host at the socket.
//!
//! The host enumerates and configures the device before the measurement starts.
//! In the bulk cases it sends [`LENGTH`] bytes and takes the answer. The rate
//! counts a byte once, not both ways. In the idle cases it asks for data that
//! the device does not have, so the bus is full of tokens and NAKs.

use microsim_core::chip::{Core, Standalone};
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Builder, Stop, Time};
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_proto::usb::Pins;
use microsim_proto::usb::transaction::Endpoint;
use microsim_stm32::stm32u545;

use crate::benchmark::{Benchmark, Run, Work, firmware, prepared};
use crate::boards;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32u545/usb-bulk", prepare: || stm32u545(Case::Bulk) },
    Benchmark { name: "stm32u545/usb-idle", prepare: || stm32u545(Case::Idle) },
    Benchmark { name: "lpc55s69/usb-bulk", prepare: || lpc55s69(Case::Bulk) },
    Benchmark { name: "lpc55s69/usb-idle", prepare: || lpc55s69(Case::Idle) },
    Benchmark { name: "atmega32u4/usb-bulk", prepare: || atmega32u4(Case::Bulk) },
    Benchmark { name: "atmega32u4/usb-idle", prepare: || atmega32u4(Case::Idle) },
];

#[derive(Clone, Copy)]
enum Case {
    Bulk,
    Idle,
}

/// The bytes that the host sends.
const LENGTH: usize = 1024;

/// How long the device is idle.
const IDLE: Time = Time::from_ms(10);

/// The address that the host gives the device.
const ADDRESS: u8 = 5;

/// TinyUSB as a serial port.
fn stm32u545(case: Case) -> Run {
    let config = stm32u545::Config::new(stm32u545::device()).skip_start_up();
    let mut mcu = stm32u545::Standalone::new(config).unwrap();
    let elf = firmware("stm32/tests/firmware/u545/serial.elf");
    mcu.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    serial_port(mcu, ["PA12", "PA11"], None, case)
}

/// The same on USB0.
fn lpc55s69(case: Case) -> Run {
    let mcu = boards::lpc55s69(&firmware("lpc/tests/firmware/serial.elf"));
    serial_port(mcu, ["USB0_DP", "USB0_DM"], Some("PIO0_22"), case)
}

/// `mcu`, whose firmware is a serial port that answers in upper case.
fn serial_port<C: Core + 'static>(
    mcu: Standalone<C>,
    pins: [&str; 2],
    vbus: Option<&str>,
    case: Case,
) -> Run {
    run(mcu, pins, vbus, case, |socket, mut host| {
        let mut port = AcmPort::new(socket, &host);
        socket.spawn(move |cx| async move {
            cx.until(Time::from_ms(5)).await;
            let device = host.enumerate(ADDRESS).await.unwrap();
            // The port asks for data from here on.
            port.open(&device, LineCoding::new(115_200)).await.unwrap();
            prepared(&cx).await;
            if let Case::Bulk = case {
                let text = b"The quick brown fox ".repeat(LENGTH.div_ceil(20));
                let text = &text[..LENGTH];
                port.send(text).await;
                let answer = port.bytes_receive(LENGTH).await;
                assert!(answer == text.to_ascii_uppercase(), "not the text in upper case");
                cx.stop();
            }
        });
    })
}

/// A device in C, which answers with each byte plus one.
fn atmega32u4(case: Case) -> Run {
    let mcu = boards::atmega32u4(&firmware("avr/tests/firmware/usb-device-32u4.elf"));
    run(mcu, ["DP", "DM"], Some("VBUS"), case, |socket, mut host| {
        socket.spawn(move |cx| async move {
            cx.until(Time::from_ms(5)).await;
            let mut control = host.enumerate(ADDRESS).await.unwrap().control;
            host.configuration_set(&mut control, 1).await.unwrap();
            let [mut output, mut input] =
                [3, 4].map(|number| Endpoint { max_packet: 64, ..Endpoint::new(ADDRESS, number) });
            prepared(&cx).await;
            match case {
                Case::Bulk => {
                    for n in 0..LENGTH / 128 {
                        // Two packets, for which the device has banks.
                        let data: Vec<u8> = (0..128).map(|i| (n * 3 + i) as u8).collect();
                        host.bulk_out(&mut output, &data).await.unwrap();
                        let answer = host.bulk_in(&mut input, data.len()).await.unwrap();
                        let expected = data.iter().map(|byte| byte.wrapping_add(1));
                        assert!(answer.into_iter().eq(expected), "not the bytes plus one");
                    }
                    cx.stop();
                }
                Case::Idle => {
                    let answer = host.bulk_in(&mut input, 1).await;
                    panic!("the device sent {answer:?}");
                }
            }
        });
    })
}

/// `mcu` with a host on its pins `[dp, dm]`, and its supply on `vbus`, whose
/// task is `script`. That calls [`prepared`], and stops the run after the
/// transfers of [`Case::Bulk`].
fn run<C: Core + 'static>(
    mut mcu: Standalone<C>,
    pins: [&str; 2],
    vbus: Option<&str>,
    case: Case,
    script: impl FnOnce(&mut Builder<'_>, Host),
) -> Run {
    let [dp, dm] = pins.map(|pin| mcu.pad(pin).unwrap());
    let vbus = vbus.map(|pin| mcu.pad(pin).unwrap());
    let mut socket = mcu.sim.component_build("J1", None).on(mcu.rails);
    if let Some(vbus) = vbus {
        let driver = socket.driver_add(vbus, Electrical::PLACEHOLDER);
        socket.drive(driver, Drive::High);
    }
    // Nets take no side between two pulls, so the host has only the pull-down
    // of D-.
    let pull_down = socket.driver_add(dm, Electrical::PLACEHOLDER);
    socket.drive(pull_down, Drive::PullDown);
    let host = Host::new(&mut socket, Pins { dp, dm }, "a USB host");
    script(&mut socket, host);
    assert_eq!(mcu.run_until(Time::from_ms(500)), Ok(Stop::Requested), "not configured");

    let (begin, cycles) = (mcu.now(), mcu.cycles());
    let edges = mcu.nets().history(dp).len();
    Box::new(move || match case {
        Case::Bulk => {
            assert_eq!(mcu.run_until(begin + Time::from_ms(100)), Ok(Stop::Requested));
            Work::bytes(LENGTH as u64)
        }
        Case::Idle => {
            assert_eq!(mcu.run_until(begin + IDLE), Ok(Stop::Deadline));
            let edges = mcu.nets().history(dp).len() - edges;
            assert!(edges > 1000, "D+ changed only {edges} times");
            Work::cycles(mcu.cycles() - cycles)
        }
    })
}
