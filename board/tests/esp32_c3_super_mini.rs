//! The ESP32-C3 Super Mini that Microsim has, against the schematic that
//! circulates of it.
//!
//! The boot ROM and the programs are those of the tests of `microsim-esp`.

use std::collections::BTreeMap;
use std::fmt::Write;

use microsim_board::file::{Board, File};
use microsim_board::{boards, load};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Time};
use microsim_devices::serial::SerialPort;

/// The nets of the schematic, as far as something of the board file is on them.
/// U1 has the numbers of its pins.
const NETS: [(&str, &str); 23] = [
    ("GND", "U1.33 GND"),
    ("3.3V", "U1.2 U1.3 U1.11 U1.17 U1.31 U1.32 UR5.1 UR6.1 UR10.2 UR15.1 3V3"),
    ("VBUS", "VBUS"),
    ("GPIO0/U1TXD", "U1.4 GPIO0"),
    ("GPIO1/U1RXD", "U1.5 GPIO1"),
    ("GPIO2", "U1.6 UR15.2 GPIO2"),
    ("CHIP_EN", "U1.7 UR5.2 RST"),
    ("GPIO3", "U1.8 GPIO3"),
    ("GPIO4/ADC1/SDA", "U1.9 GPIO4"),
    ("GPIO5/ADC2/SCL", "U1.10 GPIO5"),
    ("GPIO6", "U1.12 GPIO6"),
    ("GPIO7", "U1.13 GPIO7"),
    ("GPIO8/PWM", "U1.14 UR10.1 GPIO8 LED"),
    ("GPIO9/BOOT", "U1.15 UR6.2 GPIO9 BOOT"),
    ("GPIO10", "U1.16 GPIO10"),
    ("USBD_N", "U1.25 UR2.2"),
    ("USBD_P", "U1.26 UR3.2"),
    ("U0RXD", "U1.27 GPIO20"),
    ("U0TXD", "U1.28 GPIO21"),
    ("D-", "UR2.1 USB_D-"),
    ("D+", "UR3.1 USB_D+"),
    // In the package of the ESP32-C3.
    ("SPICS0", "U1.21 U2.1"),
    ("SPICLK", "U1.22 U2.6"),
];

fn firmware(name: &str) -> Vec<u8> {
    let path = format!("{}/../esp/tests/{name}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

/// Intel HEX of `parts` at their addresses, as esptool makes of them.
fn hex(parts: &[(usize, Vec<u8>)]) -> String {
    let mut text = String::new();
    let mut record = |kind: u8, address: u16, data: &[u8]| {
        let mut bytes = vec![data.len() as u8];
        bytes.extend(address.to_be_bytes());
        bytes.push(kind);
        bytes.extend(data);
        bytes.push(bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte)).wrapping_neg());
        text.push(':');
        for byte in bytes {
            write!(text, "{byte:02X}").unwrap();
        }
        text.push('\n');
    };
    for (start, data) in parts {
        for (n, line) in data.chunks(16).enumerate() {
            let address = start + 16 * n;
            record(4, 0, &((address >> 16) as u16).to_be_bytes());
            record(0, address as u16, line);
        }
    }
    record(1, 0, &[]);
    text
}

/// The board with the boot ROM of an ESP32-C3, and a program that blinks the
/// LED behind a boot loader.
fn super_mini() -> (Sim, Board) {
    let flash = hex(&[
        (0, firmware("firmware/bootloader/esp32c3-bootloader.bin")),
        (0x8000, firmware("firmware/partitions.bin")),
        (0x1_0000, firmware("firmware/hal-blink.bin")),
    ]);
    let mut sim = Sim::new();
    let board = load(boards::ESP32_C3_SUPER_MINI)
        .unwrap()
        .memory("U1", "rom", firmware("bootrom/esp32c3_rev3_rom.elf"))
        .firmware(flash)
        .build(&mut sim)
        .unwrap_or_else(|error| panic!("{error}"));
    (sim, board)
}

/// Run for `ms` from now.
fn run(sim: &mut Sim, ms: u64) {
    let end = sim.now() + Time::from_ms(ms);
    sim.advance_to(end).unwrap_or_else(|fault| panic!("{fault}"));
}

fn rails(board: &Board) -> Rails {
    Rails { vcc: board.net("3V3").unwrap(), gnd: board.net("GND").unwrap() }
}

/// A finger on a button, which does not press it yet.
fn finger(sim: &mut Sim, board: &Board, pin: &str) -> DriverId {
    let net = board.net(pin).unwrap();
    let mut finger = sim.component_build("finger", None).on(rails(board));
    let driver = finger.driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, Drive::HighZ);
    driver
}

/// Run until the board has sent `text` on U0TXD.
#[track_caller]
fn run_to(sim: &mut Sim, board: &Board, text: &str) {
    let [rx, tx] = ["GPIO20", "GPIO21"].map(|pin| board.net(pin).unwrap());
    let received = sim.state(Vec::new());
    let mut adapter = sim.component_build("adapter", None).on(rails(board));
    let mut port = SerialPort::new(&mut adapter, rx, tx, 115_200);
    let mut bytes = received.clone();
    adapter.spawn(|_| async move {
        loop {
            let frame = port.receive().await;
            bytes.with(|bytes| bytes.push(frame.byte));
        }
    });
    let mut said = String::new();
    for _ in 0..30 {
        run(sim, 1);
        said = sim.with_state(&received, |bytes| String::from_utf8_lossy(bytes).into_owned());
        if said.contains(text) {
            return;
        }
    }
    panic!("the board said:\n{said}");
}

#[test]
fn the_super_mini_is_connected_as_in_its_schematic() {
    let (_, board) = super_mini();
    let mut nets: BTreeMap<NetId, &str> = BTreeMap::new();
    let mut compared = Vec::new();
    for (name, pins) in NETS {
        let pins: Vec<&str> = pins.split(' ').collect();
        for pin in &pins {
            let net = board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
            // Pins are on one net exactly if they are on one of the
            // schematic's.
            assert_eq!(*nets.entry(net).or_insert(name), name, "{pin}");
            assert_eq!(board.net(pins[0]), Some(net), "{pin} and {}", pins[0]);
        }
        compared.extend(pins);
    }

    let file = File::parse(boards::ESP32_C3_SUPER_MINI).unwrap();
    for pin in file.pins.keys() {
        assert!(compared.contains(&&pin[..]), "the schematic has no {pin}");
    }
    let count = |reference: &str| compared.iter().filter(|pin| pin.starts_with(reference)).count();
    for reference in
        file.components.keys().filter(|reference| !["U1", "U2"].contains(&&***reference))
    {
        assert_eq!(count(&format!("{reference}.")), 2, "{reference}");
    }
}

/// ESP32-C3 TRM 1.4 table 7.2-1: GPIO9 is high for the boot from the flash, and
/// low with GPIO8 high for the download. The number that the boot ROM prints
/// has GPIO2 in bit 2, GPIO8 in bit 0 and GPIO9 in bit 3, all of which are
/// high.
#[test]
fn the_button_boot_keeps_the_super_mini_from_its_flash() {
    let (mut sim, board) = super_mini();
    run_to(&mut sim, &board, "boot:0xd (SPI_FAST_FLASH_BOOT)");

    let (mut sim, board) = super_mini();
    let boot = finger(&mut sim, &board, "BOOT");
    sim.drive(boot, Drive::Low);
    run_to(&mut sim, &board, "boot:0x5 (DOWNLOAD");
}

/// The program turns the LED on as it starts. The button K2 connects CHIP_EN to
/// ground, and UR5 pulls it up again. UR10 pulls the pin of the LED up
/// meanwhile.
#[test]
fn the_super_mini_lights_its_led_until_the_button_rst_resets_it() {
    let (mut sim, board) = super_mini();
    let [reset, led] = ["RST", "LED"].map(|pin| board.net(pin).unwrap());
    let button = finger(&mut sim, &board, "RST");
    while sim.nets().level(led) != Level::Low {
        assert!(sim.now() < Time::from_ms(200));
        run(&mut sim, 1);
    }
    assert_eq!(sim.findings(), []);

    sim.drive(button, Drive::Low);
    run(&mut sim, 1);
    assert_eq!([reset, led].map(|net| sim.nets().level(net)), [Level::Low, Level::High]);

    sim.drive(button, Drive::HighZ);
    run_to(&mut sim, &board, "rst:0x1 (POWERON)");
}
