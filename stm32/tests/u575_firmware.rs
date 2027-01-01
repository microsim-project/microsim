//! STM32U575 firmware: a serial port over USB on the OTG_FS, with TinyUSB and
//! with Embassy, and a flash through the OCTOSPIM with Embassy. Rebuild it with
//! `tests/firmware/u545/build.sh` and `tests/firmware/u575/build.sh`.

use std::collections::BTreeMap;

use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins};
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
