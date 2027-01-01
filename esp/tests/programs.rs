//! Programs of an ESP32-C3 Super Mini, built with esp-hal and with ESP-IDF, as
//! they are flashed: behind the boot ROM and the second stage boot loader.
//! `firmware/build.sh` builds them.
//!
//! The P25Q16H on the pins for the flash stands in for the flash in the package
//! of the ESP32-C3FH4, whose part no document names.
// TODO: compare them with a recording of the board.

use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_esp::esp32c3::Standalone;

use crate::boot::{BOOTLOADER, board, console, flash_image, run_to};
use crate::chip::{bench, wait};
use crate::uart::{frame, line_send};
use crate::usb_device::plug;

/// ESP-IDF's own boot loader, of the version of the programs. Those of esp-hal
/// are behind the one that espflash has.
const IDF_BOOTLOADER: &[u8] = include_bytes!("firmware/idf-bootloader.bin");
const PARTITIONS: &[u8] = include_bytes!("firmware/partitions.bin");

/// The chip with `app` in its flash.
fn chip_of(bootloader: &[u8], app: &[u8]) -> Standalone {
    board(&flash_image(&[(0, bootloader), (0x8000, PARTITIONS), (0x1_0000, app)]))
}

/// Run until GPIO8 has gone low twice, and assert that it was low for 100 ms
/// and high for 400 ms, each to `within`.
#[track_caller]
fn assert_blinks(mut mcu: Standalone, within: Time) {
    let pad = mcu.pad("GPIO8").unwrap();
    let edges = |mcu: &Standalone| {
        let history = mcu.nets().history(pad);
        // The pin floats before the program drives it.
        let first = history.iter().position(|&(_, level)| level == Level::Low);
        history[first.unwrap_or(history.len())..].to_vec()
    };
    while edges(&mcu).len() < 3 {
        assert!(mcu.sim.now() < Time::from_ms(1000), "{:?}", mcu.nets().history(pad));
        wait(&mut mcu, Time::from_ms(10));
    }
    let edges = edges(&mcu);
    assert_eq!([edges[1].1, edges[2].1], [Level::High, Level::Low]);
    for (lasts, ms) in [(edges[1].0 - edges[0].0, 100), (edges[2].0 - edges[1].0, 400)] {
        let expected = Time::from_ms(ms);
        assert!(lasts.max(expected) - lasts.min(expected) < within, "{lasts:?} for {ms} ms");
    }
}

/// Run until the console says "ready", send it a line, and read it back in
/// upper case.
#[track_caller]
fn assert_echoes(mut mcu: Standalone) {
    let driver = bench(&mut mcu, "GPIO20");
    line_send(&mut mcu, driver, "1", Time::from_us(1));
    run_to(&mut mcu, "ready\r\n");
    let bit = Time::from_ps(1_000_000_000_000 / 115_200);
    for &byte in b"Microsim!" {
        line_send(&mut mcu, driver, &frame(byte), bit);
    }
    wait(&mut mcu, Time::from_ms(2));
    let said = console(&mcu);
    assert!(said.ends_with("ready\r\nMICROSIM!"), "{said}");
}

/// Plug the chip into a host after `boots`, which takes about 0.1 s to reset
/// and enumerate it. Then read from its serial port until it has sent a line
/// that starts with `greeting`.
#[track_caller]
fn assert_greets(mut mcu: Standalone, boots: Time, greeting: &'static str) {
    wait(&mut mcu, boots);
    let mut bench = plug(mcu);
    let host = bench.host.clone();
    let mut part = bench.mcu.sim.component_build("the port", None);
    let mut port = AcmPort::new(&mut part, &host);
    let said = bench.run(async move |mut host| {
        let found = host.enumerate(5).await.unwrap();
        port.open(&found, LineCoding::new(115_200)).await.unwrap();
        let mut said = Vec::new();
        loop {
            let byte = port.receive().await;
            said.push(byte);
            if byte == b'\n' && said.starts_with(greeting.as_bytes()) {
                return said;
            }
            if byte == b'\n' {
                said.clear();
            }
        }
    });
    assert!(said.ends_with(b"\r\n"));
}

#[test]
fn a_program_of_esp_hal_blinks_the_led() {
    let app = include_bytes!("firmware/hal-blink.bin");
    assert_blinks(chip_of(BOOTLOADER, app), Time::from_us(50));
}

/// A delay of FreeRTOS ends with a tick, of which there is one each 10 ms here.
/// So the first is shorter.
#[test]
fn a_program_of_esp_idf_blinks_the_led() {
    let app = include_bytes!("firmware/idf-blink.bin");
    assert_blinks(chip_of(IDF_BOOTLOADER, app), Time::from_ms(10));
}

#[test]
fn a_program_of_esp_hal_echoes_over_uart0() {
    assert_echoes(chip_of(BOOTLOADER, include_bytes!("firmware/hal-echo.bin")));
}

#[test]
fn a_program_of_esp_idf_echoes_over_uart0() {
    assert_echoes(chip_of(IDF_BOOTLOADER, include_bytes!("firmware/idf-echo.bin")));
}

/// It turns the pads off for a while first, so that the host sees it go.
#[test]
fn a_program_of_esp_hal_greets_over_usb() {
    let app = include_bytes!("firmware/hal-hello.bin");
    assert_greets(chip_of(BOOTLOADER, app), Time::from_ms(200), "Hello, world ");
}

/// It reads the revision of the chip, which is the last that the boot ROM is
/// for. ESP-IDF turns the PLL off and on as it starts, which would cut off a
/// host, and then drops what it prints while no host takes it.
#[test]
fn a_program_of_esp_idf_greets_over_usb() {
    let app = include_bytes!("firmware/idf-hello.bin");
    let greeting = "Hello from revision 0.4, ";
    assert_greets(chip_of(IDF_BOOTLOADER, app), Time::from_ms(165), greeting);
}
