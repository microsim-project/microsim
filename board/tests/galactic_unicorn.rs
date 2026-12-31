//! The Galactic Unicorn that Microsim has, against Pimoroni's schematic of
//! 2022-11-08, and with firmware.
//!
//! The RP2040's boot ROM is not part of Microsim, so the test that runs it is
//! ignored by default. It needs `RP2040_BOOTROM` to name the 16 kB image of a
//! B2 chip.

use std::collections::{BTreeMap, BTreeSet};

use microsim_board::file::{Board, File};
use microsim_board::{boards, load};
use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_devices::serial::SerialPort;

/// The nets of the schematic with the parts of the board file, but for the
/// outputs of the drivers. The pins of the Pico W have the names of the board
/// file, and those of the FM6047 and of the SN74HCS138 their numbers.
const NETS: &[(&str, &str)] = &[
    ("SWA", "PICO1.GP0 SWA"),
    ("SWB", "PICO1.GP1 SWB"),
    ("SWC", "PICO1.GP3 SWC"),
    ("I2C_SDA", "PICO1.GP4 R3.1 I2C_SDA"),
    ("I2C_SCL", "PICO1.GP5 R2.1 I2C_SCL"),
    ("SWD", "PICO1.GP6 SWD"),
    ("SW_INCREASE_BRIGHT", "PICO1.GP7 SW_GP7"),
    ("SW_REDUCE_BRIGHT", "PICO1.GP8 SW_GP8"),
    ("I2S_DATA", "PICO1.GP9 I2S_DATA"),
    ("I2S_BCLK", "PICO1.GP10 I2S_BCLK"),
    ("I2S_LRCLK", "PICO1.GP11 I2S_LRCLK"),
    ("LED_SCLK", "PICO1.GP13 U1.3 U2.3 U3.3 U4.3 U5.3 U6.3 U7.3 U8.3 U9.3 U10.3"),
    ("LED_DATA", "PICO1.GP14 U1.2"),
    ("LED_LATCH", "PICO1.GP15 U1.4 U2.4 U3.4 U4.4 U5.4 U6.4 U7.4 U8.4 U9.4 U10.4"),
    ("LED_BLANK", "PICO1.GP16 U1.21 U2.21 U3.21 U4.21 U5.21 U6.21 U7.21 U8.21 U9.21 U10.21"),
    ("SW_INCREASE_VOLUME", "PICO1.GP21 SW_GP21"),
    ("MUTE", "PICO1.GP22 MUTE"),
    ("SW_REDUCE_VOLUME", "PICO1.GP26 SW_GP26"),
    ("SW_STANDBY", "PICO1.GP27 SW_STANDBY"),
    ("LIGHT_SENSE", "PICO1.GP28 R9.1 LIGHT_SENSE"),
    ("RUN", "PICO1.RUN RUN"),
    ("VBUS", "PICO1.VBUS R7.1 VBUS"),
    ("3V3", "PICO1.3V3 U1.24 U2.24 U3.24 U4.24 U5.24 U6.24 U7.24 U8.24 U9.24 U10.24 3V3"),
    ("3V3", "PICO1.3V3 R3.2 R2.2 R18.2 R19.2"),
    ("VLED", "U11.16 U12.16 U11.6"),
    ("GND", "PICO1.GND U1.1 U2.1 U3.1 U4.1 U5.1 U6.1 U7.1 U8.1 U9.1 U10.1 GND"),
    ("GND", "PICO1.GND U11.8 U12.8 U11.4 U12.4 U12.5 R9.2 R7.2"),
    ("GND", "PICO1.GND R1.2 R24.2 R25.2 R13.2 R15.2 R6.2 R11.2 R12.2 R16.2 R17.2"),
    // U15 and U16 are between the two halves of each of these.
    ("LA_CTRL_0", "PICO1.GP17 U11.1 U12.1"),
    ("LA_CTRL_1", "PICO1.GP18 U11.2 U12.2"),
    ("LA_CTRL_2", "PICO1.GP19 R18.1 U11.3 U12.3"),
    ("LA_CTRL_3", "PICO1.GP20 R19.1 U11.5 U12.6"),
    ("LED_CHAIN", "U5.22 U6.2"),
    // The schematic gives the others no name.
    ("U1 SOUT", "U1.22 U2.2"),
    ("U2 SOUT", "U2.22 U3.2"),
    ("U3 SOUT", "U3.22 U4.2"),
    ("U4 SOUT", "U4.22 U5.2"),
    ("U6 SOUT", "U6.22 U7.2"),
    ("U7 SOUT", "U7.22 U8.2"),
    ("U8 SOUT", "U8.22 U9.2"),
    ("U9 SOUT", "U9.22 U10.2"),
    ("U1 IREF", "U1.23 R1.1"),
    ("U2 IREF", "U2.23 R24.1"),
    ("U3 IREF", "U3.23 R25.1"),
    ("U4 IREF", "U4.23 R13.1"),
    ("U5 IREF", "U5.23 R15.1"),
    ("U6 IREF", "U6.23 R6.1"),
    ("U7 IREF", "U7.23 R11.1"),
    ("U8 IREF", "U8.23 R12.1"),
    ("U9 IREF", "U9.23 R16.1"),
    ("U10 IREF", "U10.23 R17.1"),
];

/// The pins of the board that are on an output of a driver, each with that
/// output by its number.
///
/// U11 has C_LA00 to C_LA07 on Y0 to Y7, and U12 the others from Y0 on. The
/// columns are on OUT0 to OUT15 of U1 to U10 in order, each red, green and
/// blue, and OUT15 of U10 is open.
fn outputs() -> Vec<(String, String)> {
    let y = [15, 14, 13, 12, 11, 10, 9, 7];
    let row = |row: usize| (format!("C_LA{row:02}"), format!("U{}.{}", 11 + row / 8, y[row % 8]));
    let column = |cathode: usize| {
        let colour = ["R", "G", "B"][cathode % 3];
        let output = format!("U{}.{}", 1 + cathode / 16, 5 + cathode % 16);
        (format!("LC{colour}{:02}", cathode / 3), output)
    };
    (0..11).map(row).chain((0..3 * 53).map(column)).collect()
}

fn unicorn(rom: Vec<u8>) -> (Sim, Board) {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../rp/tests/firmware/unicorn.elf");
    let mut sim = Sim::new();
    let board = load(boards::GALACTIC_UNICORN)
        .unwrap()
        .memory("PICO1.U1", "rom", rom)
        .firmware(std::fs::read(path).unwrap())
        .build(&mut sim)
        .unwrap_or_else(|error| panic!("{error}"));
    (sim, board)
}

#[test]
fn the_galactic_unicorn_is_connected_as_in_pimoronis_schematic() {
    let (sim, board) = unicorn(vec![0; 0x4000]);
    let net = |pin: &str| board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
    let mut names = BTreeMap::new();
    let mut compared = BTreeSet::new();
    let outputs = outputs();
    let nets = NETS.iter().map(|(name, pins)| (*name, pins.split(' ').collect::<Vec<_>>()));
    let nets =
        nets.chain(outputs.iter().map(|(name, output)| (&name[..], vec![name, &output[..]])));
    for (name, pins) in nets {
        for pin in &pins {
            // Pins are on one net exactly if they are on one of the
            // schematic's.
            assert_eq!(*names.entry(net(pin)).or_insert(name), name, "{pin}");
            assert_eq!(net(pin), net(pins[0]), "{pin} and {}", pins[0]);
            compared.insert((*pin).to_owned());
        }
    }
    let file = File::parse(boards::GALACTIC_UNICORN).unwrap();
    for pin in file.pins.keys() {
        assert!(compared.contains(pin), "the schematic has no {pin}");
    }
    // Open: SOUT and OUT15 of U10, and the outputs of U12 from Y3 on.
    let open = ["U10.22", "U10.20", "U12.12", "U12.11", "U12.10", "U12.9", "U12.7"];
    for pin in open {
        assert_eq!(sim.nets().component_count(net(pin)), 1, "{pin}");
        assert!(compared.insert(pin.to_owned()));
    }
    for reference in file.components.keys() {
        let pins = match reference.as_str() {
            "PICO1" => 28,
            "U11" | "U12" => 16,
            driver if driver.starts_with('U') => 24,
            _ => 2,
        };
        let of = format!("{reference}.");
        let count = compared.iter().filter(|pin| pin.starts_with(&of)).count();
        assert_eq!(count, pins, "{reference}");
    }
}

/// The stretches from `from` to `to` in which `net` was low.
fn low(sim: &Sim, net: NetId, from: Time, to: Time) -> Vec<(Time, Time)> {
    let history = sim.nets().history(net);
    let ends = history.iter().skip(1).map(|&(end, _)| end).chain([to]);
    history
        .iter()
        .zip(ends)
        .filter(|((_, level), _)| *level == Level::Low)
        .map(|(&(start, _), end)| (start.max(from), end.min(to)))
        .filter(|(start, end)| start < end)
        .collect()
}

/// How long both nets were low together.
fn overlap(row: &[(Time, Time)], column: &[(Time, Time)]) -> Time {
    let mut columns = column.iter().copied().peekable();
    let mut total = Time::ZERO;
    for &(row_start, row_end) in row {
        while let Some(&(start, end)) = columns.peek() {
            if start >= row_end {
                break;
            }
            let (start, last) = (start.max(row_start), end.min(row_end));
            if start < last {
                total += last - start;
            }
            if end > row_end {
                break;
            }
            columns.next();
        }
    }
    total
}

/// A colour that comes over a UART lights the LED at the top left, and no
/// other.
///
/// The firmware is `unicorn.elf` of `microsim-rp`, written with
/// pimoroni-unicorn-rs. An LED is lit while its row and its column are low. A
/// picture has 14 frames for each row, and frame n lights the LEDs whose value
/// has bit n for 2^n + 3 cycles of 8 ns. By the library's gamma table, 0x88 is
/// 4043 and 0xFF is 16242.
///
/// The firmware does two things that the FM6047's datasheet, S&CIC1879 version
/// 1.0, does not allow. Frame 0 has OE low for 32 ns, where page 7 asks for 40
/// ns. And as the pins go over to the PIO, LED_SCLK rises before LED_DATA is
/// driven again, which shifts in a bit that nobody knows.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_galactic_unicorn_shows_a_colour_from_the_uart() {
    let path = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    let (mut sim, board) = unicorn(std::fs::read(path).unwrap());
    sim.allow(FindingKind::PulseDuration);
    sim.allow(FindingKind::FloatingInput);
    let net = |pin: &str| board.net(pin).unwrap();
    let rails = Rails { vcc: net("3V3"), gnd: net("GND") };
    let mut bench = sim.component_build("bench", None).on(rails);
    // The firmware logs over USB, and no computer is there: D- is held as by
    // the pull-down of one.
    let dm = bench.driver_add(net("PICO1.U1.USB_DM"), Electrical::PLACEHOLDER);
    bench.drive(dm, Drive::PullDown);
    let mut adapter = SerialPort::new(&mut bench, net("I2C_SCL"), net("I2C_SDA"), 115_200);
    let session = bench.spawn(|cx| async move {
        assert_eq!(adapter.bytes_receive(6).await, b"ready\n");
        adapter.send(b"88FF00").await;
        let answer = adapter.bytes_receive(2).await;
        let answered = cx.now();
        // The matrix takes 3 ms for a picture. One may have begun before.
        cx.delay(Time::from_ms(7)).await;
        cx.stop();
        (answer, answered)
    });
    assert_eq!(sim.run_until(Time::from_ms(400)), Ok(Stop::Requested));
    let (answer, answered) = sim.result_take(&session).expect("the firmware answered");
    // Nothing drives the light sensor's output, which its resistor pulls to
    // GND.
    assert_eq!(answer, b"0\n");

    // From the start of the bottom row to its next, once the colour is set.
    let bottom = low(&sim, net("C_LA00"), answered, sim.now());
    let starts: Vec<_> =
        bottom.iter().map(|&(start, _)| start).filter(|&at| at > answered).collect();
    let (from, to) = (starts[starts.len() - 2], starts[starts.len() - 1]);
    let rows: Vec<_> =
        (0..11).map(|row| low(&sim, net(&format!("C_LA{row:02}")), from, to)).collect();
    let lit_for = |value: u32| Time::from_ns(8) * u64::from(value + 3 * value.count_ones());
    for column in 0..53 {
        for (colour, value) in [("R", 4_043), ("G", 16_242), ("B", 0)] {
            let cathode = low(&sim, net(&format!("LC{colour}{column:02}")), from, to);
            for (row, anode) in rows.iter().enumerate() {
                let expected = if (row, column) == (10, 0) { lit_for(value) } else { Time::ZERO };
                assert_eq!(overlap(anode, &cathode), expected, "{colour} of {row}, {column}");
            }
        }
    }
    // Those that the test allows, without those of the flash that the Pico W
    // allows.
    let flash = ["QSPI_SD0", "QSPI_SD1", "QSPI_SD2", "QSPI_SD3"];
    let flash = flash.map(|pin| net(&format!("PICO1.U1.{pin}")));
    let findings = sim.findings().iter();
    let findings = findings.filter(|finding| !finding.net.is_some_and(|at| flash.contains(&at)));
    let findings: BTreeSet<_> = findings
        .map(|finding| {
            let at = finding.net.map(|net| sim.nets().name(net));
            (format!("{:?}", finding.kind), finding.by, at)
        })
        .collect();
    let floats = ("FloatingInput".to_owned(), "SDI", Some("LED_DATA"));
    let short = ("PulseDuration".to_owned(), "OE low", Some("LED_BLANK"));
    assert_eq!(findings, BTreeSet::from([floats, short]));
}
