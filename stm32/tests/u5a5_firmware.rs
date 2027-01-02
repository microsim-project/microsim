//! STM32U5A5 firmware: with TinyUSB a serial port on the OTG_HS at high and
//! full speed, its host on another chip, and the host of a keyboard, and with
//! Embassy a serial port at high speed, the USART6, the I2C5 and both ADCs.
//! Rebuild it with `tests/firmware/u5a5/build.sh`.

use std::collections::BTreeMap;

use microsim_core::chip::oscillator;
use microsim_core::sim::net::{Crystal, Drive, Electrical, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Finding, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_parts::memory::eeprom_24xx;
use microsim_parts::usb::keyboard;
use microsim_proto::usb::{self, Speed};
use microsim_stm32::stm32u5a5::{Config, Mcu, Standalone, device};
use microsim_stm32::{Description, Param};

use crate::u545_firmware::{HostAdd, serial_echo, serial_echo_from};

/// An STM32U5A5 with typical parameters and a crystal of 16 MHz, as on the
/// NUCLEO-U5A5ZJ-Q. Its load capacitors make no difference here.
pub fn board() -> Standalone {
    board_with(device())
}

/// The same with another chip.
pub fn board_with(device: &'static Description) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device).params(Param::Typical)).unwrap();
    let [input, output] = ["PH0", "PH1"].map(|name| mcu.pad(name).unwrap());
    let pins = oscillator::Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal::new(Frequency::from_hz(16_000_000));
    let mut y1 = mcu.sim.component_build("Y1", None);
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(10));
    drop(y1);
    mcu
}

fn firmware(path: &str) -> Vec<Segment> {
    let path = format!("{}/tests/{path}", env!("CARGO_MANIFEST_DIR"));
    elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()
}

fn chip(name: &str) -> Standalone {
    let mut mcu = board();
    mcu.load(&firmware(&format!("firmware/u5a5/{name}"))).unwrap();
    mcu
}

#[test]
fn tinyusb_shouts_over_the_otg_hs() {
    let mut mcu = chip("serial.elf");
    let (found, back) = serial_echo(&mut mcu, Time::from_ms(15));
    assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x05A5));
    let strings = [(1, "microsim"), (2, "STM32U5A5 serial port"), (3, "5A5")];
    let strings: BTreeMap<_, _> = strings.map(|(n, text)| (n, text.to_owned())).into();
    assert_eq!(found.strings, strings);
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(mcu.sim.findings(), []);
}

/// TinyUSB's own choice for this chip is high speed. On a host that is not
/// capable of it the same program is at full speed, with packets of 64 bytes.
#[test]
fn tinyusb_shouts_over_the_otg_hs_at_the_speed_of_the_host() {
    for (host, speed, most) in
        [(Host::high_speed as HostAdd, Speed::High, 512), (Host::new, Speed::Full, 64)]
    {
        let mut mcu = chip("serial-high.elf");
        let (found, back, found_speed) = serial_echo_from(&mut mcu, Time::from_ms(15), host, 40);
        assert_eq!(found_speed, speed);
        let data = &found.configurations[0].interfaces[1].endpoints;
        assert!(data.iter().all(|endpoint| endpoint.max_packet == most), "{data:?}");
        assert!(back == b"HELLO OVER USB! ".repeat(40));
        assert_eq!(mcu.sim.findings(), []);
    }
}

/// Embassy's driver on the same two hosts. Embassy goes to 160 MHz at once, as
/// below, and has the TRDT of an OTG_FS at full speed, as ST's HAL does.
#[test]
fn embassy_shouts_over_the_otg_hs_at_the_speed_of_the_host() {
    for (host, speed, known) in [
        (Host::high_speed as HostAdd, Speed::High, &["80 MHz"][..]),
        (Host::new, Speed::Full, &["80 MHz", "TRDT"]),
    ] {
        let mut mcu = chip("embassy-usb_serial.elf");
        mcu.sim.allow(FindingKind::SpeedGrade);
        mcu.sim.allow(FindingKind::UndefinedRegister);
        let (found, back, found_speed) = serial_echo_from(&mut mcu, Time::from_ms(100), host, 40);
        assert_eq!((found.device.vendor, found.device.product), (0xC0DE, 0xCAFE));
        assert_eq!(found_speed, speed);
        assert!(back == b"HELLO OVER USB! ".repeat(40));
        let findings = mcu.sim.findings();
        let is_known = |found: &Finding| known.iter().any(|what| found.by.contains(what));
        assert!(findings.iter().all(is_known), "{findings:?}");
    }
}

/// Add an STM32U5A5 called `name` with the program at `path`, with its OTG_HS
/// on `pins` and the pad `console` on the net that this returns.
fn chip_add(
    sim: &mut Sim,
    rails: Rails,
    (name, path, console): (&str, &str, &str),
    pins: usb::Pins,
) -> NetId {
    let wire = |signal: &str| format!("{name}.{signal}");
    let [input, output, tx] = ["PH0", "PH1", console].map(|pad| sim.net_add(wire(pad)));
    let pads =
        [("PA12", pins.dp), ("PA11", pins.dm), ("PH0", input), ("PH1", output), (console, tx)];
    let chip = Mcu::builder(name, Config::new(device()).params(Param::Typical));
    let chip = pads.into_iter().fold(chip, |chip, (pad, net)| chip.pad(pad, net));
    chip.rails(rails).load(&firmware(path)).build(sim).unwrap();
    let mut crystal = sim.component_build(wire("Y1"), None);
    let pins = oscillator::Pins { input, output, ground: rails.gnd };
    let hz = Crystal::new(Frequency::from_hz(16_000_000));
    oscillator::crystal_add(&mut crystal, pins, hz, Capacitance::from_pf(10));
    tx
}

/// Two chips on one cable, each with a crystal of its own. The program `host`
/// prints `expected` on its pad `console` at `baud`, and sends to that of
/// `device`. This returns the findings.
pub fn host_and_device(
    (host, console, baud): (&str, &str, u64),
    device: &str,
    expected: &str,
) -> Vec<Finding> {
    let mut sim = Sim::new();
    sim.allow(FindingKind::UndefinedRegister);
    let rails = sim.supply_add("VDD", "GND", 3.3);
    let pins = usb::Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let tx = chip_add(&mut sim, rails, ("U1", host, console), pins);
    let idle = sim.net_add("IDLE");
    let mut bench = sim.component_build("bench", None).on(rails);
    let mut port = SerialPort::new(&mut bench, idle, tx, baud);
    let length = expected.len();
    let task = bench.spawn(move |cx| async move {
        let bytes = port.bytes_receive(length).await;
        cx.stop();
        String::from_utf8(bytes).unwrap()
    });
    drop(bench);
    // The device gets its power from the cable once the host is ready.
    assert_eq!(sim.run_until(Time::from_ms(30)), Ok(Stop::Deadline));
    chip_add(&mut sim, rails, ("U2", device, "PA9"), pins);
    assert_eq!(sim.run_until(Time::from_ms(600)), Ok(Stop::Requested));
    assert_eq!(sim.result_take(&task).unwrap(), expected);
    sim.findings().to_vec()
}

/// TinyUSB on both. Its host writes PSUSP along with the flags of OTG_HPRT
/// before it powers the port.
fn tinyusb_is_the_host_of_another_chip(program: &str) {
    let device = "firmware/u5a5/serial-high.elf";
    let findings = host_and_device((program, "PA9", 1_000_000), device, "high\nechoed\n");
    assert!(findings.iter().all(|found| found.by.contains("PSUSP of OTG_HPRT")), "{findings:?}");
}

#[test]
fn tinyusb_is_the_host_of_another_chip_at_high_speed() {
    tinyusb_is_the_host_of_another_chip("firmware/u5a5/terminal.elf");
}

#[test]
fn tinyusb_is_the_host_of_another_chip_at_high_speed_by_dma() {
    tinyusb_is_the_host_of_another_chip("firmware/u5a5/terminal-dma.elf");
}

/// USART6, I2C5 with a 24LC256, and ADC1 and ADC2 at 14 bits of the 3.3 V of
/// VREF+: 1.1 V is 5461, and 2.2 V is 10923.
///
/// Embassy goes from 16 to 160 MHz at once. RM0456 rev 7 section 10.5.4 has a
/// step by way of half of it, for these chips alone. Its driver of the I2C
/// takes the interrupt of bus errors, which may be spurious: ES0553 rev 6
/// section 2.15.2.
#[test]
fn embassy_drives_the_usart6_the_i2c5_and_both_adcs() {
    let mut mcu = chip("embassy-ports.elf");
    let known = [(FindingKind::SpeedGrade, "80 MHz"), (FindingKind::Erratum, "BERR")];
    for (kind, _) in known {
        mcu.sim.allow(kind);
    }
    let gnd = mcu.rails.gnd;
    for (name, volts) in [("PC0", 1.1), ("PC1", 2.2), ("VREF+", 3.3)] {
        let pin = mcu.nets().find(name).unwrap();
        mcu.sim.source_add(pin, gnd, volts);
    }
    let [scl, sda, tx, rx] = ["PD1", "PD0", "PC3", "PC2"].map(|name| mcu.pad(name).unwrap());
    let rails = mcu.rails;
    let low = mcu.sim.net_add("LOW");
    let pins = eeprom_24xx::Pins { a0: low, a1: low, a2: low, scl, sda, wp: low };
    let size = eeprom_24xx::Size::Kbit256;
    let memory = vec![0xFF; size.bytes()];
    let timing = eeprom_24xx::Timing::VCC_2V5;
    let mut u3 = mcu.sim.component_build("U3", Some("24LC256")).on(rails);
    let eeprom = eeprom_24xx::add(&mut u3, pins, size, timing, memory);
    drop(u3);
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    for (net, drive) in [(scl, Drive::PullUp), (sda, Drive::PullUp), (low, Drive::Low)] {
        let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
        bench.drive(driver, drive);
    }
    let mut port = SerialPort::new(&mut bench, rx, tx, 115_200);
    let task = bench.spawn(move |cx| async move {
        assert_eq!(port.bytes_receive(1).await, b"?");
        port.send(b"microsim").await;
        let bytes = port.bytes_receive(12).await;
        cx.stop();
        bytes
    });
    drop(bench);
    assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Requested));
    let bytes = mcu.sim.result_take(&task).unwrap();
    assert_eq!(&bytes[..8], b"microsim");
    for (result, expected) in bytes[8..].chunks(2).zip([5461, 10923]) {
        let result = u16::from_be_bytes([result[0], result[1]]);
        assert!(result.abs_diff(expected) < 40, "{result} is not {expected}");
    }
    assert_eq!(eeprom.memory(&mut mcu.sim)[..8], *b"microsim");
    let findings = mcu.sim.findings();
    for (kind, what) in known {
        let is_it = |finding: &Finding| finding.kind == kind && finding.by.contains(what);
        assert!(findings.iter().any(is_it), "{what}");
    }
    let is_known = |finding: &Finding| known.iter().any(|(_, what)| finding.by.contains(what));
    assert!(findings.iter().all(is_known), "{findings:?}");
}

/// TinyUSB's driver of hosts sets PHYLPC once the port is enabled, and has the
/// frames of a PHY at 60 MHz still. By RM0456 rev 7 section 73.14.4 the PHY is
/// at 48 MHz then, and by section 73.14.5 a change of the PHY comes with a
/// reset of the core. ST's HAL leaves the bit alone.
///
/// TODO: Measure what the chip does.
#[test]
fn tinyusb_as_a_host_changes_the_clock_of_the_phy_on_the_bus() {
    for speed in [Speed::Low, Speed::Full] {
        let mut mcu = chip("keys.elf");
        mcu.sim.allow(FindingKind::UndefinedRegister);
        let pins = usb::Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
        let gnd = mcu.rails.gnd;
        let vbus = mcu.sim.net_add("VBUS");
        mcu.sim.source_add(vbus, gnd, 5.0);
        mcu.sim.advance_to(Time::from_ms(30)).unwrap();
        let mut j1 = mcu.sim.component_build("J1", None).on(Rails { vcc: vbus, gnd });
        keyboard::add(&mut j1, pins, speed);
        drop(j1);
        let fault = mcu.run_until(Time::from_ms(500)).unwrap_err().to_string();
        let what = "PHYLPC of OTG_GUSBCFG changed while the OTG_HS is on a bus";
        assert!(fault.contains(what), "{fault}");
    }
}
