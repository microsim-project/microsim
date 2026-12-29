//! The USB to serial firmware of the Arduino Uno R3's ATmega16U2,
//! `tests/firmware/usb-serial`, between a USB host and a serial port on TXD1
//! and RXD1.

use std::collections::BTreeMap;

use microsim_avr::atmega16u2;
use microsim_avr::mega::{Config, Standalone};
use microsim_core::Fault;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Stop, TaskCx, Time};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding, Parity};
use microsim_loader::{EM_AVR, elf_parse};
use microsim_proto::usb::Pins;

use crate::crystal::on_16_mhz;
use crate::usb_device::host_on;

const ELF: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/usb-serial.elf");

const BAUD: u32 = 115_200;

/// What is around the chip.
struct Bench {
    cx: TaskCx,
    host: Host,
    /// The host's driver of the device's serial port.
    usb: AcmPort,
    /// The serial port on the chip's TXD1 and RXD1.
    uart: SerialPort,
    /// PD7, which resets the Uno's ATmega328P.
    reset: NetId,
}

impl Bench {
    /// Enumerate the device and open its serial port.
    ///
    /// The firmware turns the USART off to give it the line coding, and PD3 is
    /// an output that PORTD has low then. The other end of TXD1 takes that for
    /// a character.
    async fn open(&mut self) {
        self.open_with(LineCoding::new(BAUD)).await;
    }

    /// See [`Bench::open`].
    async fn open_with(&mut self, coding: LineCoding) {
        let device = self.host.enumerate(5).await.unwrap();
        self.usb.open(&device, coding).await.unwrap();
        self.uart.receive().await;
    }
}

/// Run the firmware for as long as `script` does, which starts once the device
/// has attached, and return what that does.
///
/// The fuses are the Uno's but for HWBE, which has the boot loader's button on
/// PD7.
fn run<T: Send + 'static, F: Future<Output = T> + Send + 'static>(
    serial_number: &[u8; 10],
    script: impl FnOnce(Bench) -> F + Send + 'static,
) -> Result<T, Fault> {
    let config = Config::new(atmega16u2::device()).fuses(&[0xFF, 0xD9, 0xFC]).skip_start_up();
    let config = config.unique_id(serial_number).unwrap();
    let mut mcu: Standalone = on_16_mhz(config, ["XTAL1", "PC0"]);
    mcu.load(&elf_parse(&std::fs::read(ELF).unwrap(), EM_AVR).unwrap()).unwrap();
    let pins = Pins { dp: mcu.pad("DP").unwrap(), dm: mcu.pad("DM").unwrap() };
    let [rxd, txd, reset] = ["PD2", "PD3", "PD7"].map(|pad| mcu.pad(pad).unwrap());
    let mut socket = mcu.sim.component_build("J1", None).on(mcu.rails);
    let host = host_on(&mut socket, pins);
    let usb = AcmPort::new(&mut socket, &host);
    let uart = SerialPort::new(&mut socket, rxd, txd, BAUD.into());
    let task = socket.spawn(move |cx| async move {
        cx.until(Time::from_ms(5)).await;
        let result = script(Bench { cx, host, usb, uart, reset }).await;
        cx.stop();
        result
    });
    assert_eq!(mcu.run_until(Time::from_secs(1))?, Stop::Requested);
    Ok(mcu.sim.result_take(&task).expect("the script has ended"))
}

/// The firmware's serial number is the chip's, from the signature row
/// (Atmel-7799E section 23.8.10), each byte's low digit first.
#[test]
fn a_host_enumerates_the_arduino_uno_with_the_chips_serial_number() {
    let id = [0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE, 0x10, 0x32];
    let found = run(&id, |mut bench| async move { bench.host.enumerate(5).await });
    let found = found.unwrap().unwrap();
    assert_eq!((found.device.vendor, found.device.product), (0x03EB, 0x204B));
    let strings =
        [(1, "Arduino (www.arduino.cc)"), (2, "Arduino Uno"), (0xDC, "0123456789ABCDEF0123")];
    let strings: BTreeMap<_, _> = strings.map(|(n, text)| (n, text.to_owned())).into();
    assert_eq!((found.language, found.strings), (Some(0x0409), strings));
}

/// Each way takes several packets of USB, and the firmware's buffers of 128
/// bytes hold them all.
#[test]
fn bytes_go_both_ways_between_usb_and_the_uart() {
    let there: Vec<u8> = (0..100).map(|n| n ^ 0xA5).collect();
    let back: Vec<u8> = (0..100).map(|n| n ^ 0x5A).collect();
    let sent = (there.clone(), back.clone());
    let received = run(&[0; 10], |mut bench| async move {
        bench.open().await;
        bench.usb.send(&sent.0).await;
        let there = bench.uart.bytes_receive(100).await;
        bench.uart.send(&sent.1).await;
        (there, bench.usb.bytes_receive(100).await)
    });
    assert_eq!(received.unwrap(), (there, back));
}

/// The host selects 7 data bits and even parity, which the firmware sets up
/// the USART for. To the serial port, which has 8 data bits, the parity bit is
/// the highest of them: Atmel-7799E section 18.4 has it follow the data.
#[test]
fn the_uart_takes_the_parity_and_the_data_bits_that_the_host_selects() {
    let with_parity = |byte: u8| byte | (byte.count_ones() as u8 & 1) << 7;
    let received = run(&[0; 10], move |mut bench| async move {
        let coding = LineCoding { parity: Parity::Even, data_bits: 7, ..LineCoding::new(BAUD) };
        bench.open_with(coding).await;
        bench.usb.send(b"microsim").await;
        let there = bench.uart.bytes_receive(8).await;
        bench.uart.send(&b"ATmega".map(with_parity)).await;
        (there, bench.usb.bytes_receive(6).await)
    });
    let there = b"microsim".map(with_parity).to_vec();
    assert_eq!(received.unwrap(), (there, b"ATmega".to_vec()));
}

/// PSTN 1.2 section 6.3.12: SET_CONTROL_LINE_STATE has DTR. The firmware has
/// PD7 low while DTR is set, which resets the Uno's ATmega328P as a program
/// opens the port.
#[test]
fn dtr_pulls_the_reset_line_low() {
    let levels = run(&[0; 10], |mut bench| async move {
        bench.open().await;
        let mut levels = Vec::new();
        for dtr in [false, true, false] {
            bench.usb.control_lines_set(dtr, false).await.unwrap();
            bench.cx.delay(Time::from_ms(1)).await;
            levels.push(bench.cx.level(bench.reset));
        }
        levels
    });
    assert_eq!(levels.unwrap(), [Level::High, Level::Low, Level::High]);
}
