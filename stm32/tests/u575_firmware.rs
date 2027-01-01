//! STM32U575 firmware: a serial port over USB on the OTG_FS, with TinyUSB and
//! with Embassy, the host of a keyboard with TinyUSB, and a flash through the
//! OCTOSPIM with Embassy. Rebuild it with `tests/firmware/u545/build.sh` and
//! `tests/firmware/u575/build.sh`.

use std::collections::BTreeMap;

use microsim_core::sim::net::{Drive, Electrical, Rails};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Finding, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins};
use microsim_parts::usb::keyboard;
use microsim_proto::usb::{self, Speed};
use microsim_stm32::Param;
use microsim_stm32::stm32u575::{Config, Standalone, device};

use crate::u545_firmware::serial_echo;

/// A chip with typical parameters, and its firmware.
fn chip(firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/u575/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let config = Config::new(device()).skip_start_up().params(Param::Typical);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    mcu
}

/// TinyUSB's driver of the OTG, as if a session were always valid.
#[test]
fn tinyusb_shouts_over_the_otg_fs() {
    let mut mcu = chip("serial.elf");
    let (found, back) = serial_echo(&mut mcu, Time::from_ms(5));
    assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x0575));
    let strings = [(1, "microsim"), (2, "STM32U575 serial port"), (3, "575")];
    let strings: BTreeMap<_, _> = strings.map(|(n, text)| (n, text.to_owned())).into();
    assert_eq!(found.strings, strings);
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(mcu.sim.findings(), []);
}

/// Embassy's driver of the OTG, which senses VBUS.
#[test]
fn embassy_shouts_over_the_otg_fs() {
    let mut mcu = chip("embassy-usb_serial.elf");
    let (vbus, gnd) = (mcu.pad("PA9").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(vbus, gnd, 5.0);
    let (found, back) = serial_echo(&mut mcu, Time::from_ms(100));
    assert_eq!((found.device.vendor, found.device.product), (0xC0DE, 0xCAFE));
    assert_eq!(found.strings[&2], "USB-serial example");
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(mcu.sim.findings(), []);
}

/// Embassy's driver of OCTOSPI2, which the OCTOSPIM has on port 1, with a
/// W25Q16JV: its data sheet revision M section 8.1.1 has the JEDEC ID.
#[test]
fn embassy_reads_a_flash_through_the_octospim() {
    let mut mcu = chip("embassy-flash.elf");
    let [cs, clk, di, r#do, wp, hold, tx, rx] =
        ["PE11", "PF10", "PE12", "PE13", "PE14", "PE15", "PA9", "PA10"]
            .map(|name| mcu.pad(name).unwrap());
    let rails = mcu.rails;
    let mut flash = mcu.sim.component_build("U2", Some("W25Q16JV")).on(rails);
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    w25q16jv::add(&mut flash, pins, Part::Iq, w25q16jv::Timing::MAX_3V0, b"Microsim");
    drop(flash);
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    for net in [cs, wp, hold] {
        let pull_up = bench.driver_add(net, Electrical::PLACEHOLDER);
        bench.drive(pull_up, Drive::PullUp);
    }
    let mut adapter = SerialPort::new(&mut bench, rx, tx, 115_200);
    let task = bench.spawn(move |cx| async move {
        let bytes = adapter.bytes_receive(19).await;
        cx.stop();
        bytes
    });
    assert_eq!(mcu.run_until(Time::from_ms(50)), Ok(Stop::Requested));
    assert_eq!(mcu.sim.result_take(&task).unwrap(), b"\xEF\x40\x15MicrosimMicrosim");
    assert_eq!(mcu.sim.findings(), []);
}

/// TinyUSB's driver of the OTG as a host, with a keyboard of `speed`, whose
/// name it prints. It sets PSUSP with the port off and leaves MCNT at 0, which
/// are findings, and so is what `known` has.
fn tinyusb_reads_a_keyboard(speed: Speed, name: &str, known: &[(FindingKind, &str)]) {
    let mut mcu = chip("keys.elf");
    let of_both = ["PSUSP of OTG_HPRT", "MCNT of OTG_HCCHARx"];
    let of_both = of_both.map(|what| (FindingKind::UndefinedRegister, what));
    let known = [&of_both, known].concat();
    for (kind, _) in &known {
        mcu.sim.allow(*kind);
    }
    let pins = usb::Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
    let gnd = mcu.rails.gnd;
    let vbus = mcu.sim.net_add("VBUS");
    mcu.sim.source_add(vbus, gnd, 5.0);
    let (tx, rx) = (mcu.pad("PA9").unwrap(), mcu.pad("PA10").unwrap());
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let mut adapter = SerialPort::new(&mut bench, rx, tx, 115_200);
    let expected = format!("ffff:0001 {name}\nHi!");
    let length = expected.len();
    let task = bench.spawn(move |cx| async move {
        let bytes = adapter.bytes_receive(length).await;
        cx.stop();
        bytes
    });
    drop(bench);
    // Plugged in once the firmware is a host, which takes the OTG_FS 25 ms.
    mcu.sim.advance_to(Time::from_ms(30)).unwrap();
    let mut j1 = mcu.sim.component_build("J1", None).on(Rails { vcc: vbus, gnd });
    let keyboard = keyboard::add(&mut j1, pins, speed);
    drop(j1);
    // By the HID Usage Tables 1.7 section 10, H is 0Bh, I is 0Ch, 1 is 1Eh and
    // Caps Lock is 39h. The modifier 2 is the left Shift.
    for (shift, key) in [(2, 0x0B), (0, 0x0C), (0, 0x39), (2, 0x1E)] {
        keyboard.press(&mut mcu.sim, shift, key);
    }
    assert_eq!(mcu.run_until(Time::from_ms(2000)), Ok(Stop::Requested));
    assert_eq!(String::from_utf8(mcu.sim.result_take(&task).unwrap()).unwrap(), expected);
    assert_eq!(keyboard.leds(&mut mcu.sim), 2);
    for (kind, what) in &known {
        let is_it = |finding: &Finding| finding.kind == *kind && finding.by.contains(what);
        assert!(mcu.sim.findings().iter().any(is_it), "{what}");
    }
    let is_known = |finding: &Finding| known.iter().any(|(_, what)| finding.by.contains(what));
    assert!(mcu.sim.findings().iter().all(is_known), "{:?}", mcu.sim.findings());
}

/// TinyUSB 0.18 has the OTG_FS's clock at 6 MHz for a low-speed device, and
/// then a frame of 48,000 clocks, as at 48 MHz. So 8 ms pass between the
/// keep-alives, and the keyboard takes the bus for suspended after 3 ms (USB
/// 2.0 section 7.1.7.6). ST's HAL has 6000 clocks.
#[test]
fn tinyusb_reads_a_low_speed_keyboard_on_the_otg_fs() {
    let known = (FindingKind::Protocol, "signalling on a suspended bus");
    tinyusb_reads_a_keyboard(Speed::Low, "low", &[known]);
}

#[test]
fn tinyusb_reads_a_full_speed_keyboard_on_the_otg_fs() {
    tinyusb_reads_a_keyboard(Speed::Full, "full", &[]);
}
