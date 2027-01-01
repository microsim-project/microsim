//! STM32U5A5 firmware: with TinyUSB a serial port on the OTG_HS at full speed
//! and the host of a keyboard, and with Embassy the USART6, the I2C5 and both
//! ADCs. Embassy has the OTG_HS at high speed only, which is not modelled.
//! Rebuild it with `tests/firmware/u5a5/build.sh`.

use std::collections::BTreeMap;

use microsim_core::chip::oscillator;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Rails};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Finding, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::eeprom_24xx;
use microsim_parts::usb::keyboard;
use microsim_proto::usb::{self, Speed};
use microsim_stm32::Param;
use microsim_stm32::stm32u5a5::{Config, Standalone, device};

use crate::u545_firmware::serial_echo;

/// An STM32U5A5 with typical parameters and a crystal of 16 MHz, as on the
/// NUCLEO-U5A5ZJ-Q. Its load capacitors make no difference here.
pub fn board() -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    let [input, output] = ["PH0", "PH1"].map(|name| mcu.pad(name).unwrap());
    let pins = oscillator::Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal::new(Frequency::from_hz(16_000_000));
    let mut y1 = mcu.sim.component_build("Y1", None);
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(10));
    drop(y1);
    mcu
}

fn chip(firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/u5a5/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = board();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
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
