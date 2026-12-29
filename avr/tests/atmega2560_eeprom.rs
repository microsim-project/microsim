//! What the ATmega2560's datasheet leaves open about EEPROM writes and IVCE,
//! as `tests/firmware/eeprom.c` measures it.
//!
//! The firmware reads EECR in each cycle after a write of EEMPE, times each
//! programming mode, and counts the instructions that run after a write of
//! IVCE before a pending interrupt. It writes them on USART0's TXD, PE1, at
//! 4800 Bd. Each is something the datasheet leaves open or gives only loosely,
//! and the model takes a side on.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::Fault;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/eeprom.elf");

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
ATmega2560 EEPROM writes and IVCE (cycles)
EECR after EEMPE and 0 NOPs: 04
EECR after EEMPE and 1 NOPs: 04
EECR after EEMPE and 2 NOPs: 04
EECR after EEMPE and 3 NOPs: 04
EECR after EEMPE and 4 NOPs: 00
EECR after EEPE 0 NOPs after EEMPE: 12
EECR after EEPE 1 NOPs after EEMPE: 12
EECR after EEPE 2 NOPs after EEMPE: 12
EECR after EEPE 3 NOPs after EEMPE: 10
EECR after EEPE 4 NOPs after EEMPE: 10
erase and write: 54054, then 5A
erase only: 28127, then FF
write only: 28131, then A5
EECR after a write of EEPM during a write: 02, then 11
after IVCE: 5
after IVCE and IVSEL: 1
a read during a write: EEDR 33, then 33
a write of EEDR during a write: then 33
a write started again 1000 cycles in: 54067, then 33
0xF0 written only over 0x0F: 00
after IVCE written again: 3
done
";

/// The lines where the model is not yet as the board, by how they start:
///
/// - the board's writes are 0.8 % and 2.6 % shorter. The chip times them with
///   its calibrated RC oscillator (DS40002211A section 8.3.1), which runs a
///   little fast or slow on each chip. The model takes table 9-1's typical
///   times.
const UNLIKE: [&str; 4] =
    ["erase and write:", "erase only:", "write only:", "a write started again"];

/// The model writes what the board does, but for the lines of [`UNLIKE`].
#[test]
fn eeprom_writes_and_ivce_are_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    let board: Vec<&str> = BOARD.lines().collect();
    let model: Vec<&str> = text.lines().collect();
    assert_eq!(model.len(), board.len(), "the model writes:\n{text}");
    for (model, board) in model.iter().zip(&board) {
        let unlike = UNLIKE.iter().any(|start| board.starts_with(start));
        assert_eq!(model != board, unlike, "the model writes {model:?}, the board {board:?}");
    }
}
