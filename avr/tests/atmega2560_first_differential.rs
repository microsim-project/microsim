//! When the CPU of the ATmega2560 reads the end of the ADC's first conversion
//! in ADCSRA, as `tests/firmware/first-differential.c` measures it.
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

const FIRMWARE: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/first-differential.elf");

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
    let stop = mcu.run_until(Time::from_secs(8));
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an ATmega2560 on an Elegoo Mega 2560 board wrote on 2026-12-23.
const BOARD: &str = "\
ATmega2560 first conversion since ADEN, ADPS 7 (cycles)
single ended, ADSC 0 cycles after ADEN: 3292
single ended, ADSC 12 cycles after ADEN: 3280
single ended, ADSC 28 cycles after ADEN: 3264
single ended, ADSC 44 cycles after ADEN: 3248
single ended, ADSC 60 cycles after ADEN: 3232
single ended, ADSC 76 cycles after ADEN: 3344
single ended, ADSC 92 cycles after ADEN: 3328
single ended, ADSC 108 cycles after ADEN: 3312
single ended, ADSC 124 cycles after ADEN: 3296
single ended, ADSC 140 cycles after ADEN: 3280
single ended, ADSC 156 cycles after ADEN: 3264
single ended, ADSC 172 cycles after ADEN: 3248
single ended, ADSC 188 cycles after ADEN: 3232
single ended, ADSC 204 cycles after ADEN: 3344
single ended, ADSC 220 cycles after ADEN: 3328
single ended, ADSC 236 cycles after ADEN: 3312
single ended, ADSC 252 cycles after ADEN: 3296
single ended, ADSC 268 cycles after ADEN: 3280
single ended, ADSC 284 cycles after ADEN: 3264
single ended, ADSC 300 cycles after ADEN: 3248
single ended, ADSC 316 cycles after ADEN: 3232
differential, ADSC 0 cycles after ADEN: 3548
differential, ADSC 12 cycles after ADEN: 3536
differential, ADSC 28 cycles after ADEN: 3520
differential, ADSC 44 cycles after ADEN: 3504
differential, ADSC 60 cycles after ADEN: 3488
differential, ADSC 76 cycles after ADEN: 3472
differential, ADSC 92 cycles after ADEN: 3456
differential, ADSC 108 cycles after ADEN: 3440
differential, ADSC 124 cycles after ADEN: 3424
differential, ADSC 140 cycles after ADEN: 3408
differential, ADSC 156 cycles after ADEN: 3392
differential, ADSC 172 cycles after ADEN: 3376
differential, ADSC 188 cycles after ADEN: 3360
differential, ADSC 204 cycles after ADEN: 3344
differential, ADSC 220 cycles after ADEN: 3328
differential, ADSC 236 cycles after ADEN: 3312
differential, ADSC 252 cycles after ADEN: 3296
differential, ADSC 268 cycles after ADEN: 3536
differential, ADSC 284 cycles after ADEN: 3520
differential, ADSC 300 cycles after ADEN: 3504
differential, ADSC 316 cycles after ADEN: 3488
done
";

/// The model's first conversions take as long as the board's.
#[test]
fn first_conversions_take_as_long_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    assert_eq!(text, BOARD);
}
