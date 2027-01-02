//! Programs of the Pico SDK that use the RP2350's USB, on a board like a
//! Raspberry Pi Pico 2 that starts from its own boot ROM.
//!
//! They are the RP2040's programs of `firmware/sdk`, built for the RP2350.

use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, Level, Rails};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_ARM, EM_RISCV};
use microsim_parts::usb::keyboard;
use microsim_proto::usb;
use microsim_rp::rp2350::{self, Architecture, Standalone, Stop};

use crate::rp2350_boot::{A4, board_with, image};

const SHOUT: &[u8] = include_bytes!("firmware/pico2-shout.elf");
const SHOUT_ARM: &[u8] = include_bytes!("firmware/pico2-shout-arm.elf");
const KEYS: &[u8] = include_bytes!("firmware/pico2-keys.elf");
const KEYS_ARM: &[u8] = include_bytes!("firmware/pico2-keys-arm.elf");

/// The program of `firmware/sdk/shout.c` is a serial port on the USB connector,
/// with the SDK's `stdio_usb` and so with TinyUSB. It sends back what it
/// receives in upper case.
///
/// The names are those of the SDK's `stdio_usb_descriptors.c`. The serial
/// number is the chip's unique ID, of 64 bits, in hexadecimal.
fn assert_is_a_serial_port(mut mcu: Standalone) {
    let [dp, dm] = rp2350::USB.map(|name| mcu.pad(name).unwrap());
    let mut j1 = mcu.sim.component_build("J1", None).on(mcu.rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of DM.
    let pull_down = j1.driver_add(dm, Electrical::PLACEHOLDER);
    j1.drive(pull_down, Drive::PullDown);
    let mut host = Host::new(&mut j1, usb::Pins { dp, dm }, "a USB host");
    let mut port = AcmPort::new(&mut j1, &host);
    let text = b"Hello, USB! It takes more than one packet of 64 bytes to send all of this.";
    let session = j1.spawn(|cx| async move {
        while cx.level(dp) != Level::High {
            cx.changed(dp).await;
        }
        let device = host.enumerate(5).await.unwrap();
        port.open(&device, LineCoding::new(115_200)).await.unwrap();
        port.control_lines_set(true, true).await.unwrap();
        port.send(text).await;
        let answer = port.bytes_receive(text.len()).await;
        cx.stop();
        (device.strings.into_values().collect::<Vec<_>>(), answer)
    });
    assert_eq!(mcu.run_until(Time::from_ms(800)), Ok(Stop::Requested));
    let (strings, answer) = mcu.sim.result_take(&session).expect("the port has answered");
    assert_eq!(String::from_utf8(answer).unwrap(), String::from_utf8_lossy(text).to_uppercase());
    let [manufacturer, product, serial, ..] = &strings[..] else { panic!("{strings:?}") };
    assert_eq!((&manufacturer[..], &product[..]), ("Raspberry Pi", "Pico"));
    assert!(serial.len() == 16 && serial.chars().all(|digit| digit.is_ascii_hexdigit()));
    assert_eq!(mcu.sim.findings(), []);
}

#[test]
fn a_program_with_the_pico_sdk_is_a_serial_port_on_usb_with_the_hazard3() {
    assert_is_a_serial_port(board_with(A4, Architecture::RiscV, &image(SHOUT, EM_RISCV)));
}

#[test]
fn a_program_with_the_pico_sdk_is_a_serial_port_on_usb_with_the_cortex_m33() {
    assert_is_a_serial_port(board_with(A4, Architecture::Arm, &image(SHOUT_ARM, EM_ARM)));
}

/// The program of `firmware/sdk/keys.c` is the host of a USB keyboard, with
/// TinyUSB. It prints what is typed, and switches the LED of Caps Lock.
///
/// The keyboard is a low-speed one, so that its descriptors take several
/// packets of 8 bytes each. TinyUSB has its endpoint 1 polled by the
/// controller, at the 10 ms of its descriptor.
fn assert_is_the_host_of_a_keyboard(mut mcu: Standalone) {
    // TinyUSB sets AVAILABLE for a polled endpoint right after the bits next to
    // it: "Don't need delay in host mode as host is in charge"
    // (`_hw_endpoint_buffer_control_update32`). The datasheet asks for a cycle
    // of clk_usb (section 12.7.3.7.1).
    mcu.sim.allow(FindingKind::SetupTime);
    let [dp, dm] = rp2350::USB.map(|name| mcu.pad(name).unwrap());
    let gnd = mcu.rails.gnd;
    let vbus = mcu.sim.net_add("VBUS");
    mcu.sim.source_add(vbus, gnd, 5.0);
    let mut j1 = mcu.sim.component_build("J1", None).on(Rails { vcc: vbus, gnd });
    let keyboard = keyboard::add(&mut j1, usb::Pins { dp, dm }, usb::Speed::Low);
    let expected = ["ffff:0001, 64 bytes\r\nHi!", "gone\r\n"];
    let (tx, rx) = (mcu.pad("GPIO0").unwrap(), mcu.pad("GPIO1").unwrap());
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let mut adapter = SerialPort::new(&mut bench, rx, tx, 115_200);
    let printed = bench.spawn(move |cx| async move {
        let printed = adapter.bytes_receive(expected[0].len()).await;
        cx.stop();
        let gone = adapter.bytes_receive(expected[1].len()).await;
        cx.stop();
        [printed, gone]
    });
    // Plugged in once the firmware runs.
    keyboard.plug(&mut mcu.sim, false);
    mcu.run_until(Time::from_ms(40)).unwrap();
    keyboard.plug(&mut mcu.sim, true);
    // By the HID Usage Tables, H is 0Bh, I is 0Ch, 1 is 1Eh and Caps Lock is
    // 39h. The modifier 2 is the left Shift.
    for (shift, key) in [(2, 0x0B), (0, 0x0C), (0, 0x39), (2, 0x1E)] {
        keyboard.press(&mut mcu.sim, shift, key);
    }
    assert_eq!(mcu.run_until(Time::from_ms(2000)), Ok(Stop::Requested));
    assert_eq!(keyboard.leds(&mut mcu.sim), 2);
    let taken = keyboard.taken(&mut mcu.sim);
    assert!(taken.len() >= 7, "{taken:?}");
    for pair in taken.windows(2) {
        let apart = pair[1].0 - pair[0].0;
        assert!(apart > Time::from_us(9_900) && apart < Time::from_us(10_100), "{apart:?}");
    }
    keyboard.plug(&mut mcu.sim, false);
    assert_eq!(mcu.run_until(Time::from_ms(2000)), Ok(Stop::Requested));
    mcu.run_until(mcu.now() + Time::from_ms(1)).unwrap();
    let printed = mcu.sim.result_take(&printed).expect("the firmware has printed");
    assert_eq!(printed.map(|part| String::from_utf8(part).unwrap()), expected);
    let findings = mcu.sim.findings();
    assert!(findings.iter().all(|finding| finding.kind == FindingKind::SetupTime), "{findings:?}");
}

#[test]
fn a_program_with_tinyusb_is_the_host_of_a_keyboard_with_the_hazard3() {
    assert_is_the_host_of_a_keyboard(board_with(A4, Architecture::RiscV, &image(KEYS, EM_RISCV)));
}

#[test]
fn a_program_with_tinyusb_is_the_host_of_a_keyboard_with_the_cortex_m33() {
    assert_is_the_host_of_a_keyboard(board_with(A4, Architecture::Arm, &image(KEYS_ARM, EM_ARM)));
}
