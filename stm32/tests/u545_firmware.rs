//! STM32U545 firmware blinking PA5 from SysTick, and echoing USART1 in upper
//! case from interrupts, at the MSIS's 4 MHz and at 160 MHz from PLL1. And a
//! serial port over USB, with TinyUSB and with Embassy, whose drivers also use
//! the SPI, the I2C, a USART and the SAI by DMA. Rebuild the firmware with
//! `tests/firmware/u545/build.sh`.

use std::collections::BTreeMap;
use std::iter::repeat_n;

use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Builder, Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_devices::usb::{Enumerated, Host};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::{eeprom_24xx, w25q16jv};
use microsim_proto::usb::{Pins, Speed};
use microsim_stm32::Param;
use microsim_stm32::stm32u545::{Config, Standalone, device};

/// The clocks are up by then: DS14216 rev 5 table 87 has PLL1 lock in 50 µs at
/// most, after the regulator and its booster.
const SET_UP: Time = Time::from_us(400);

/// A chip with typical parameters, whose MSIS runs at 4 MHz.
fn chip(firmware: &str) -> Standalone {
    let path = format!("{}/tests/firmware/u545/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu =
        Standalone::new(Config::new(device()).skip_start_up().params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    mcu
}

/// RM0456 rev 7 section 11.4: SysTick works "directly with the Cortex clock
/// (HCLK), configurable in the SysTick control and status register".
fn blinks(firmware: &str, hz: u64) {
    let mut mcu = chip(firmware);
    assert_eq!(mcu.run_until(Time::from_ms(450)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.clock().hz(), hz);
    let pa5 = mcu.pad("PA5").unwrap();
    let changes: Vec<_> =
        mcu.nets().history(pa5).iter().copied().filter(|&(time, _)| time > Time::ZERO).collect();
    assert_eq!(changes.len(), 5, "{changes:?}");
    let (start, level) = changes[0];
    assert!(start < SET_UP && level == Level::Low, "an output, low");
    for pair in changes[1..].windows(2) {
        assert_eq!(pair[1].0.as_ps() - pair[0].0.as_ps(), Time::from_ms(100).as_ps());
        assert_ne!(pair[0].1, pair[1].1);
    }
}

#[test]
fn the_firmware_blinks_every_100_ms() {
    blinks("blink.elf", 4_000_000);
}

#[test]
fn the_firmware_blinks_every_100_ms_at_160_mhz() {
    blinks("blink-160mhz.elf", 160_000_000);
}

/// Send a line to the firmware and check what comes back, and that every bit on
/// PA9 is `bit_cycles` core cycles long.
fn echoes(firmware: &str, hz: u64, bit_cycles: u64) {
    let mut mcu = chip(firmware);
    let (pa9, pa10) = (mcu.pad("PA9").unwrap(), mcu.pad("PA10").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa10, pa9, 115_200);
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        cx.delay(SET_UP).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.bytes_receive(17).await
    });
    // Once the last byte is back, the core sleeps and nothing is pending.
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.result_take(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));
    assert_eq!(mcu.chip.clock().hz(), hz);

    // Every edge lies a whole number of bits after the start of its frame.
    let clock = mcu.chip.clock();
    let edges = mcu.nets().history(pa9).iter().filter(|&&(time, _)| time > SET_UP);
    let edges = edges.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    let mut frames: Vec<u64> = Vec::new();
    for (cycle, level) in edges {
        match frames.last() {
            Some(start) if cycle < start + 10 * bit_cycles => {
                assert_eq!((cycle - start) % bit_cycles, 0, "{cycle} in the frame from {start}");
            }
            _ => {
                assert_eq!(level, Level::Low, "a frame starts at {cycle}");
                frames.push(cycle);
            }
        }
    }
    assert_eq!(frames.len(), 17);
}

/// RM0456 rev 7 section 66.5.8: a bit lasts USART_BRR periods of PCLK2, 35 at
/// 4 MHz for 114 286 Bd.
#[test]
fn the_firmware_echoes_in_upper_case() {
    echoes("echo.elf", 4_000_000, 35);
}

/// 1389 periods of PCLK2's 160 MHz for 115 191 Bd.
#[test]
fn the_firmware_echoes_in_upper_case_at_160_mhz() {
    echoes("echo-160mhz.elf", 160_000_000, 1389);
}

/// Enumerate the chip as a serial port over USB, on PA11 and PA12, at `start`,
/// and send it "Hello over USB! " ten times: what it is, and what comes back.
pub fn serial_echo(mcu: &mut Standalone, start: Time) -> (Enumerated, Vec<u8>) {
    let (found, back, _) = serial_echo_from(mcu, start, Host::new, 10);
    (found, back)
}

/// How a host of USB comes on its pins.
pub type HostAdd = fn(&mut Builder, Pins, &'static str) -> Host;

/// The same from a `host`, `count` times, and the speed of the bus.
pub fn serial_echo_from(
    mcu: &mut Standalone,
    start: Time,
    host: HostAdd,
    count: usize,
) -> (Enumerated, Vec<u8>, Speed) {
    let pins = Pins { dp: mcu.pad("PA12").unwrap(), dm: mcu.pad("PA11").unwrap() };
    let mut socket = mcu.sim.component_build("J1", None).on(mcu.rails);
    // The model's levels take no side between two pulls, so the host has only
    // the pull-down of D-.
    let pull_down = socket.driver_add(pins.dm, Electrical::PLACEHOLDER);
    socket.drive(pull_down, Drive::PullDown);
    let mut host = host(&mut socket, pins, "a USB host");
    let mut port = AcmPort::new(&mut socket, &host);
    let task = socket.spawn(move |cx| async move {
        cx.until(start).await;
        let device = host.enumerate(5).await.unwrap();
        port.open(&device, LineCoding::new(115_200)).await.unwrap();
        // Longer than a packet and TinyUSB's buffers.
        let text = b"Hello over USB! ".repeat(count);
        port.send(&text).await;
        let back = port.bytes_receive(text.len()).await;
        cx.stop();
        (device, back, host.speed())
    });
    assert_eq!(mcu.run_until(Time::from_ms(500)), Ok(Stop::Requested));
    mcu.sim.result_take(&task).expect("the script has ended")
}

/// Shout at the serial port of `firmware/u545/serial.c`. The chip's HSI48 is at
/// `hsi48`.
///
/// The firmware uses TinyUSB's driver for this USB, which others have written
/// for the chip.
fn shouts_over_usb(hsi48: Param) {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/u545/serial.elf");
    let config = Config::new(device()).skip_start_up().params(Param::Typical);
    let mut mcu = Standalone::new(config.param("fHSI48", hsi48).unwrap()).unwrap();
    mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
    let (found, back) = serial_echo(&mut mcu, Time::from_ms(5));
    assert_eq!((found.device.vendor, found.device.product), (0xCAFE, 0x0545));
    let strings = [(1, "microsim"), (2, "STM32U545 serial port"), (3, "545")];
    let strings: BTreeMap<_, _> = strings.map(|(n, text)| (n, text.to_owned())).into();
    assert_eq!(found.strings, strings);
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(mcu.sim.findings(), []);
}

/// The serial port of `firmware/u545/embassy`, whose driver others have written
/// too.
#[test]
fn embassy_shouts_over_usb() {
    let mut mcu = chip("embassy-usb_serial.elf");
    let (found, back) = serial_echo(&mut mcu, Time::from_ms(100));
    assert_eq!((found.device.vendor, found.device.product), (0xC0DE, 0xCAFE));
    assert_eq!(found.strings[&2], "USB-serial example");
    assert_eq!(back, b"HELLO OVER USB! ".repeat(10));
    assert_eq!(mcu.sim.findings(), []);
}

/// Embassy's drivers of the SPI, the I2C and the USART by DMA, and of EXTI.
///
/// That of the I2C begins a transfer with ERRIE set, of which ES0587 rev 6
/// section 2.15.2 warns.
#[test]
fn embassy_copies_a_flash_to_an_eeprom_and_echoes() {
    let mut mcu = chip("embassy-buses.elf");
    mcu.sim.allow(FindingKind::Erratum);
    let pin = |mcu: &Standalone, name: &str| mcu.pad(name).unwrap();

    let u2 = mcu.sim.component_add("U2", Some("W25Q16JV"));
    mcu.sim.rails_set(u2, mcu.rails);
    let [cs, clk, di, r#do] = ["PA4", "PA5", "PA7", "PA6"].map(|name| pin(&mcu, name));
    let mut build = mcu.sim.build(u2);
    let [wp, hold] = ["WP", "HOLD"].map(|name| {
        let net = build.net_add(name);
        let driver = build.driver_add(net, Electrical::PLACEHOLDER);
        build.drive(driver, Drive::High);
        net
    });
    let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
    let (part, timing) = (w25q16jv::Part::Iq, w25q16jv::Timing::MAX_3V0);
    w25q16jv::add(&mut build, pins, part, timing, b"Microsim");

    let u3 = mcu.sim.component_add("U3", Some("24LC256"));
    mcu.sim.rails_set(u3, mcu.rails);
    let [scl, sda] = ["PB6", "PB7"].map(|name| pin(&mcu, name));
    let mut build = mcu.sim.build(u3);
    let [a0, a1, a2, wp] = ["A0", "A1", "A2", "EEPROM_WP"].map(|name| {
        let net = build.net_add(name);
        let driver = build.driver_add(net, Electrical::PLACEHOLDER);
        build.drive(driver, Drive::Low);
        net
    });
    for net in [scl, sda] {
        let driver = build.driver_add(net, Electrical::PLACEHOLDER);
        build.drive(driver, Drive::PullUp);
    }
    let size = eeprom_24xx::Size::Kbit256;
    let pins = eeprom_24xx::Pins { a0, a1, a2, scl, sda, wp };
    let memory = vec![0xFF; size.bytes()];
    eeprom_24xx::add(&mut build, pins, size, eeprom_24xx::Timing::VCC_2V5, memory);

    let [tx, rx, pb3, pa8] = ["PA9", "PA10", "PB3", "PA8"].map(|name| pin(&mcu, name));
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let mut port = SerialPort::new(&mut bench, rx, tx, 1_000_000);
    let button = bench.driver_add(pb3, Electrical::PLACEHOLDER);
    bench.drive(button, Drive::High);
    let task = bench.spawn(async move |cx| {
        assert_eq!(port.bytes_receive(9).await, b"Microsim\n");
        for line in ["hello\n", "over dma\n"] {
            cx.delay(Time::from_us(100)).await;
            port.send(line.as_bytes()).await;
            assert_eq!(port.bytes_receive(line.len()).await, line.to_uppercase().as_bytes());
        }
        for (drive, level) in [(Drive::Low, Level::High), (Drive::High, Level::Low)] {
            cx.drive(button, drive);
            cx.delay(Time::from_us(50)).await;
            assert_eq!(cx.level(pa8), level);
        }
        cx.stop();
    });
    assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Requested));
    assert!(mcu.sim.result_take(&task).is_some());
    for finding in mcu.sim.findings() {
        assert!(finding.by.contains("ES0587 rev 6 section 2.15.2"), "{finding:?}");
    }
}

/// Embassy's driver of the SAI, whose blocks play and record by DMA with ring
/// buffers, by half-words.
#[test]
fn embassy_records_what_it_plays_over_the_sai() {
    let mut mcu = chip("embassy-sound.elf");
    let [sd, input, tx, rx] = ["PA10", "PB5", "PA2", "PA3"].map(|name| mcu.pad(name).unwrap());
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let wire = bench.driver_add(input, Electrical::PLACEHOLDER);
    bench.spawn(async move |cx| {
        loop {
            cx.drive(wire, if cx.level(sd) == Level::High { Drive::High } else { Drive::Low });
            cx.changed(sd).await;
        }
    });
    let mut port = SerialPort::new(&mut bench, rx, tx, 1_000_000);
    let task = bench.spawn(async move |cx| {
        let bytes = port.bytes_receive(512).await;
        cx.stop();
        bytes
    });
    assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Requested));
    let bytes = mcu.sim.result_take(&task).unwrap();
    let words = bytes.chunks(2).map(|word| u16::from_le_bytes([word[0], word[1]]));
    // The driver puts the first 32 words at the end of its ring of 128.
    let expected = repeat_n(0, 96).chain(1..=160);
    assert!(words.eq(expected), "{bytes:?}");
    assert_eq!(mcu.sim.findings(), []);
}

#[test]
fn the_firmware_is_a_serial_port_over_usb() {
    shouts_over_usb(Param::Typical);
}

/// RM0456 rev 7 section 12.4: the CRS trims the HSI48 by the starts of the
/// frames, so that the USB answers with an HSI48 as far off as DS14216 rev 5
/// table 84 allows.
#[test]
fn the_crs_trims_the_hsi48_for_the_usb() {
    shouts_over_usb(Param::Minimum);
    shouts_over_usb(Param::Maximum);
}

/// Two programs with TrustZone on: a Secure one in bank 1 of the flash, which
/// keeps USART1, and a Non-secure one in bank 2, which the first one starts.
/// GCC's `-mcmse` has made the calls between them.
fn trustzone() -> Standalone {
    let config = Config::new(device()).skip_start_up().params(Param::Typical);
    // Without a page from its first to its last, bank 2 is Non-secure: RM0456
    // rev 7 section 7.5.1.
    let config = config.option("TZEN", 1).option("SECWM2_PSTRT", 1).option("SECWM2_PEND", 0);
    let mut mcu = Standalone::new(config).unwrap();
    let mut segments = Vec::new();
    for state in ["secure", "nonsecure"] {
        let path =
            format!("{}/tests/firmware/u545/trustzone-{state}.elf", env!("CARGO_MANIFEST_DIR"));
        segments.extend(elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap());
    }
    mcu.load(&segments).unwrap();
    mcu
}

/// The Non-secure program calls the Secure one, with a text to send and with
/// floating-point numbers, and the Secure one calls it back from the interrupt
/// of a byte that has come in. All the while the interrupts of both arrive.
///
/// The Non-secure program does not reach USART1, by RM0456 rev 7 section 5.4.2,
/// nor Secure memory, which is a SecureFault, nor has the Secure one read that
/// for it.
#[test]
fn a_secure_and_a_non_secure_program_work_together() {
    const HELLO: &[u8] = b"hello [denied]0 [fault] refused mean 50\n";
    let mut mcu = trustzone();
    let [pa5, pa9, pa10] = ["PA5", "PA9", "PA10"].map(|pad| mcu.pad(pad).unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa10, pa9, 115_200);
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let session = bench.spawn(|_| async move {
        let mut received = adapter.bytes_receive(HELLO.len()).await;
        adapter.send(b"are you there?").await;
        received.extend(adapter.bytes_receive(14).await);
        received
    });
    assert_eq!(mcu.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    let received = mcu.sim.result_take(&session).expect("all bytes have come back");
    let expected = [HELLO, b"ARE YOU THERE?"].concat();
    assert_eq!(String::from_utf8_lossy(&received), String::from_utf8_lossy(&expected));

    // PA5 changes every 5 ms, from TIM2.
    let changes: Vec<_> =
        mcu.nets().history(pa5).iter().map(|&(time, _)| time).filter(|&t| t > SET_UP).collect();
    assert!(changes.len() >= 8, "{changes:?}");
    assert_eq!(mcu.sim.findings(), []);
}
