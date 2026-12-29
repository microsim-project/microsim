//! When the CPU of the ATmega2560 reads the end of the ADC's first conversion
//! in ADCSRA, as `tests/firmware/adif.c` measures it.
//!
//! The firmware reads ADCSRA in each of 32 cycles around the end of a single
//! ended and of a differential conversion. It writes them on USART0's TXD,
//! PE1, at 4800 Bd.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/adif.elf");

/// The pins of the crystal.
const XTAL: [&str; 2] = ["XTAL1", "XTAL2"];

/// The ATmega2560 on a 16 MHz crystal, as on an Arduino Mega 2560: the
/// fuses of its boot loader, but for BOOTRST, as there is no boot loader
/// here, and the low power crystal oscillator.
fn board() -> Standalone {
    let config = Config::new(device()).fuses(&[0xFF, 0xD9, 0xFD]).skip_start_up();
    crystal::on_16_mhz(config, XTAL)
}

/// What the firmware writes on the board, until it is done.
fn run() -> (String, Result<Stop, Fault>) {
    let mut mcu = board();
    // The differential channel is of a pin that nothing is on.
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu.load(&elf_parse(&std::fs::read(FIRMWARE).unwrap(), EM_AVR).unwrap()).unwrap();
    let (rxd, txd) = (mcu.pad("PE0").unwrap(), mcu.pad("PE1").unwrap());
    let adapter = mcu.sim.component_add("adapter", None);
    mcu.sim.rails_set(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, 4800);
    let received = Arc::new(Mutex::new(Vec::new()));
    let log = received.clone();
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    bench.spawn(move |cx| async move {
        loop {
            let byte = port.bytes_receive(1).await;
            let mut text = log.lock().unwrap();
            text.extend(byte);
            if text.ends_with(b"done\r\n") {
                cx.stop();
            }
        }
    });
    let stop = mcu.run_until(Time::from_secs(4));
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an ATmega2560 on an Elegoo Mega 2560 board wrote on 2026-12-23.
const BOARD: &str = "\
ATmega2560 ADCSRA in 32 cycles at the end of the first conversion, ADPS 7
single ended ADIF ----------------1111111111111111
single ended ADSC 1111111111111111----------------
differential ADIF --------------------------------
differential ADSC 11111111111111111111111111111111
done
";

/// The model reads ADCSRA as the board does.
#[test]
fn adcsra_shows_the_end_of_the_first_conversion_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    assert_eq!(text, BOARD);
}
