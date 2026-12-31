//! The XIAO nRF52840 that Microsim has, against Seeed Studio's schematic.

use std::collections::BTreeMap;

use microsim_board::file::{Board, File, Loader};
use microsim_board::{boards, load};
use microsim_core::chip::Die;
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, State, Time};
use microsim_core::units::Voltage;
use microsim_devices::serial::{Frame, SerialPort};
use microsim_devices::usb::Host;
use microsim_proto::usb::Pins as UsbPins;

/// A host's pull-down, of USB 2.0 section 7.1.5.1.
const PULL_DOWN: Electrical = Electrical { pull_down: 15_000.0, ..Electrical::PLACEHOLDER };

/// The nets of "Seeed Studio XIAO nRF52840 (Sense) schematic" v1.1, as far as
/// something of the board file is on them. U1 has the numbers of its pins.
const NETS: [(&str, &str); 37] = [
    ("GND", "U1.B7 U1.F23 U7.4 C2.2 C7.2 C32.2 C33.2 GND"),
    ("3V3", "U1.B1 U1.A22 U1.W1 U1.Y2 U1.AD14 U1.AD23 U7.8 R13.1 3V3"),
    ("VBUS", "U1.AD2 VBUS"),
    ("P0.02_AIN0_LOW_A0_D0", "U1.A12 D0 A0"),
    ("P0.03_AIN1_LOW_A1_D1", "U1.B13 D1 A1"),
    ("P0.28_AIN4_LOW_A2_D2", "U1.B11 D2 A2"),
    ("P0.29_AIN5_LOW_A3_D3", "U1.A10 D3 A3"),
    ("P0.04_AIN2_A4_D4", "U1.J1 D4 A4"),
    ("P0.05_AIN3_A5_D5", "U1.K2 D5 A5"),
    ("P1.11_TX_D6", "U1.B19 D6 TX"),
    ("P1.12_RX_D7", "U1.B17 D7 RX"),
    ("P1.13_SCK_D8", "U1.A16 D8 SCK"),
    ("P1.14_MISO_D9", "U1.B15 D9 MISO"),
    ("P1.15_MOSI_D10", "U1.A14 D10 MOSI"),
    ("P0.26_USER_RED", "U1.G1 LED_RED"),
    ("P0.30_USER_GREEN", "U1.B9 LED_GREEN"),
    ("P0.06_USER_BLUE", "U1.L1 LED_BLUE"),
    ("P0.25_QSPI_CSN", "U1.AC21 U7.1"),
    ("P0.24_QSPI_SIO_1", "U1.AD20 U7.2"),
    ("P0.22_QSPI_SIO_2", "U1.AD18 U7.3"),
    ("P0.20_QSPI_SIO_0", "U1.AD16 U7.5"),
    ("P0.21_QSPI_SCK", "U1.AC17 U7.6"),
    ("P0.23_QSPI_SIO_3", "U1.AC19 U7.7"),
    ("RESET", "U1.AC13 R13.2 RESET"),
    ("P0.09/NFC1", "U1.L24 NFC1"),
    ("P0.10/NFC2", "U1.J24 NFC2"),
    ("VBAT", "R16.1 BAT"),
    ("P0.31_AIN7_BAT", "U1.A8 R16.2 R17.1"),
    ("P0.14_READ_BAT", "U1.AC9 R17.2"),
    ("USB_D+", "R11.1 USB_D+"),
    ("USB_D-", "R10.1 USB_D-"),
    // The schematic gives the others no name.
    ("D+", "U1.AD6 R11.2"),
    ("D-", "U1.AD4 R10.2"),
    ("XL1", "U1.D2 X1.1 C2.1"),
    ("XL2", "U1.F2 X1.2 C7.1"),
    ("XC1", "U1.B24 X2.1 C33.1"),
    ("XC2", "U1.A23 X2.2 C32.1"),
];

/// The board with `firmware`, one of the programs of `microsim-nrf`, which are
/// for this board, with typical parameters and at 25 °C.
fn xiao(firmware: &str) -> (Sim, Board) {
    xiao_with(firmware, |loader| loader)
}

fn xiao_with(firmware: &str, with: impl FnOnce(Loader) -> Loader) -> (Sim, Board) {
    let path = format!("{}/../nrf/tests/firmware/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let mut sim = Sim::new();
    sim.params_set(Param::Typical);
    let loader = load(boards::XIAO_NRF52840).unwrap().firmware(std::fs::read(path).unwrap());
    let board = with(loader).build(&mut sim).unwrap_or_else(|error| panic!("{error}"));
    let die = board.part("U1").unwrap().handle::<Die>().unwrap();
    die.temperature_set(&mut sim, 25.0);
    (sim, board)
}

fn run(sim: &mut Sim, ms: u64) {
    sim.advance_to(Time::from_ms(ms)).unwrap_or_else(|fault| panic!("{fault}"));
}

fn rails(board: &Board) -> Rails {
    Rails { vcc: board.net("3V3").unwrap(), gnd: board.net("GND").unwrap() }
}

/// What a serial adapter on TX receives.
fn adapter(sim: &mut Sim, board: &Board, baud: u64) -> State<Vec<Frame>> {
    let [tx, rx] = ["TX", "RX"].map(|pin| board.net(pin).unwrap());
    let received = sim.state(Vec::new());
    let mut adapter = sim.component_build("adapter", None).on(rails(board));
    let mut port = SerialPort::new(&mut adapter, rx, tx, baud);
    let mut frames = received.clone();
    adapter.spawn(|_| async move {
        loop {
            let frame = port.receive().await;
            frames.with(|frames| frames.push(frame));
        }
    });
    received
}

/// The text that the adapter received.
fn text(sim: &mut Sim, received: &State<Vec<Frame>>) -> String {
    let bytes = sim.with_state(received, |frames| frames.iter().map(|frame| frame.byte).collect());
    String::from_utf8(bytes).unwrap()
}

#[test]
fn the_xiao_is_connected_as_in_seeeds_schematic() {
    let (_, board) = xiao("blink.elf");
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

    let file = File::parse(boards::XIAO_NRF52840).unwrap();
    for pin in file.pins.keys() {
        assert!(compared.contains(&&pin[..]), "the schematic has no {pin}");
    }
    let count = |reference: &str| compared.iter().filter(|pin| pin.starts_with(reference)).count();
    assert_eq!(count("U7."), 8);
    for reference in file.components.keys().filter(|reference| !reference.starts_with('U')) {
        assert_eq!(count(&format!("{reference}.")), 2, "{reference}");
    }
}

/// `blink.c` toggles the red LED at 8 Hz from the crystal X1, and prints the
/// temperature of the chip on TX.
#[test]
fn the_xiao_blinks_its_red_led() {
    let (mut sim, board) = xiao("blink.elf");
    let led = board.net("LED_RED").unwrap();
    let received = adapter(&mut sim, &board, 115_200);
    run(&mut sim, 900);
    let toggles: Vec<Time> = sim.nets().history(led).iter().map(|&(time, _)| time).collect();
    let toggles = &toggles[toggles.len() - 4..];
    for pair in toggles.windows(2) {
        let period = pair[1].as_ps() - pair[0].as_ps();
        assert!(period.abs_diff(Time::from_ms(125).as_ps()) < Time::from_us(10).as_ps());
    }
    assert!(text(&mut sim, &received).starts_with("25.00\r\n"));
    assert_eq!(sim.findings(), []);
}

/// A bench's driver on `pin`, which leaves it alone at first.
fn bench(sim: &mut Sim, board: &Board, pin: &str) -> DriverId {
    let net = board.net(pin).unwrap();
    let driver = sim
        .component_build("bench", None)
        .on(rails(board))
        .driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, Drive::HighZ);
    driver
}

/// The schematic has the button K1 between RESET and ground, and R13 to 3V3.
/// 4413_417 v1.11 section 4.5.1: PSELRESET[0] and PSELRESET[1], from 0x200
/// in the UICR, make P0.18 the reset pin if both have it.
#[test]
fn the_xiaos_button_resets_it() {
    let mut uicr = vec![0xFF; 0x208];
    uicr[0x200..].copy_from_slice(&[18, 0, 0, 0, 18, 0, 0, 0]);
    let (mut sim, board) = xiao_with("blink.elf", |loader| loader.memory("U1", "uicr", uicr));
    let [reset, led] = ["RESET", "LED_RED"].map(|pin| board.net(pin).unwrap());
    let finger = bench(&mut sim, &board, "RESET");
    run(&mut sim, 200);
    assert_eq!([reset, led].map(|net| sim.nets().level(net)), [Level::High; 2]);

    sim.drive(finger, Drive::Low);
    run(&mut sim, 201);
    assert_eq!(sim.nets().level(led), Level::Floating);

    sim.drive(finger, Drive::HighZ);
    run(&mut sim, 202);
    assert_eq!(sim.nets().level(led), Level::High);
    assert_eq!(sim.findings(), []);
}

/// The schematic: "Set P0.14 to output Sink only to enable BAT voltage read".
/// The divider then has 510 kohm of 1510 kohm.
#[test]
fn the_xiao_divides_the_voltage_of_its_battery() {
    let (mut sim, board) = xiao("blink.elf");
    let [bat, gnd, input] = ["BAT", "GND", "U1.P0.31"].map(|pin| board.net(pin).unwrap());
    sim.source_add(bat, gnd, Voltage::from_mv(4200));
    let enable = bench(&mut sim, &board, "U1.P0.14");
    sim.drive(enable, Drive::Low);
    run(&mut sim, 1);
    let volts = sim.voltage(input, gnd).unwrap();
    assert!((volts - 4.2 * 510.0 / 1510.0).abs() < 0.001, "{volts} V");
}

/// `usb.c` is a device of a vendor's. The host is on the lines of the board's
/// USB connector, behind R10 and R11.
#[test]
fn the_xiao_enumerates_over_its_usb_connector() {
    let (mut sim, board) = xiao("usb.elf");
    let [dp, dm] = ["USB_D+", "USB_D-"].map(|pin| board.net(pin).unwrap());
    let mut j1 = sim.component_build("J1", None).on(rails(&board));
    for net in [dp, dm] {
        let pull_down = j1.driver_add(net, PULL_DOWN);
        j1.drive(pull_down, Drive::PullDown);
    }
    let mut host = Host::new(&mut j1, UsbPins { dp, dm }, "a USB host");
    let mut script = sim.component_build("the host's script", None);
    let done = script.spawn(|cx| async move {
        cx.delay(Time::from_ms(5)).await;
        host.enumerate(9).await.unwrap().device
    });
    run(&mut sim, 200);
    let device = sim.result_take(&done).expect("the host has enumerated the device");
    assert_eq!((device.vendor, device.product), (0x1915, 0xBEEF));
    assert_eq!(sim.findings(), []);
}

/// `qspi.c` reads the flash's ID, erases, writes and reads it, runs a function
/// from it, and erases again.
#[test]
fn the_xiao_uses_its_flash() {
    let (mut sim, board) = xiao("qspi.elf");
    let received = adapter(&mut sim, &board, 1_000_000);
    run(&mut sim, 100);
    // P25Q16H datasheet V2.1 section 10.35: 85h, 60h and 15h.
    assert_eq!(text(&mut sim, &received), "856015\r\nsame\r\n5050\r\nffffffff\r\n");
    assert_eq!(sim.findings(), []);
}
