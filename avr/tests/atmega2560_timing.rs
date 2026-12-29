//! The ATmega2560's open timings, as `tests/firmware/timing.c` measures them.
//!
//! The firmware times SPM from the application section, an EEPROM read, the
//! reads of the fuses and signature by LPM, the latency of three interrupts,
//! the timed sequence of CLKPR and Timer/Counter2's first count, and writes
//! them on USART0's TXD, PE1, at 4800 Bd. Each is something the datasheet
//! leaves open or gives only loosely, and the model takes a side on.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::Fault;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/timing.elf");

/// The pins of the crystal.
const XTAL: [&str; 2] = ["XTAL1", "XTAL2"];

/// The ATmega2560 on a 16 MHz crystal, as on an Arduino Mega 2560: the
/// fuses of its boot loader, but for BOOTRST, as there is no boot loader
/// here, and the low power crystal oscillator. Its calibration byte is the
/// board's.
fn board() -> Standalone {
    let config = Config::new(device()).fuses(&[0xFF, 0xD9, 0xFD]).skip_start_up();
    let config = config.calibration(0x83);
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
    let stop = mcu.run_until(Time::from_secs(3));
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an ATmega2560 on an Elegoo Mega 2560 board wrote on 2026-12-22.
const BOARD: &str = "\
ATmega2560 timings (cycles)
SPM from the application section: 4
EEPROM read (SBI EECR, EERE): 6
LPM at Z = 3 after BLBSET and 0 NOPs: D8
LPM at Z = 3 after BLBSET and 1 NOPs: D8
LPM at Z = 3 after BLBSET and 2 NOPs: D8
LPM at Z = 3 after BLBSET and 3 NOPs: D8
LPM at Z = 3 after BLBSET and 4 NOPs: D8
flash at 3: 00
fuses and lock bits at Z = 0 to 3: FF FF FD D8
SPMCSR after the read: 00
signature: 1E 98 01
CLKPR after the timed sequence with 0 NOPs: 01
CLKPR after the timed sequence with 1 NOPs: 01
CLKPR after the timed sequence with 2 NOPs: 01
CLKPR after the timed sequence with 3 NOPs: 00
CLKPR after the timed sequence with 4 NOPs: 00
INT4 rising edge to handler: 14
PCINT0 change to handler: 15
compare match to handler: 12
Timer/Counter2's first count after 0 cycles stopped: 1035
Timer/Counter2's first count after 256 cycles stopped: 1025
Timer/Counter2's first count after 512 cycles stopped: 1025
Timer/Counter2's first count after 768 cycles stopped: 1020
calibration byte: 83
OSCCAL: 83
done
";

/// The lines where the model is not as the board, by how they start: the
/// board's boot loader has BOOTRST programmed, so its high fuse byte reads D8
/// where the model's reads D9.
const UNLIKE: [&str; 6] = [
    "LPM at Z = 3 after BLBSET and 0 NOPs:",
    "LPM at Z = 3 after BLBSET and 1 NOPs:",
    "LPM at Z = 3 after BLBSET and 2 NOPs:",
    "LPM at Z = 3 after BLBSET and 3 NOPs:",
    "LPM at Z = 3 after BLBSET and 4 NOPs:",
    "fuses and lock bits at Z = 0 to 3:",
];

/// The start of the lines of Timer/Counter2's first count, which the board
/// has 1020 to 1035 cycles after the clock is selected, however long the
/// timer was stopped. [`timer2_counts_first_as_on_the_board`] checks them.
// TODO: measure on hardware what spreads the board's counts by 15 cycles.
const TIMER2: &str = "Timer/Counter2's first count after";

/// The model writes what the board does, but for the lines of [`UNLIKE`] and
/// [`TIMER2`].
#[test]
fn the_open_timings_are_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    let board: Vec<&str> = BOARD.lines().collect();
    let model: Vec<&str> = text.lines().collect();
    assert_eq!(model.len(), board.len(), "the model writes:\n{text}");
    for (model, board) in model.iter().zip(&board) {
        if board.starts_with(TIMER2) {
            continue;
        }
        let unlike = UNLIKE.iter().any(|start| board.starts_with(start));
        assert_eq!(model != board, unlike, "the model writes {model:?}, the board {board:?}");
    }
}

/// The cycles to Timer/Counter2's first count in `text`.
fn timer2_counts(text: &str) -> Vec<u64> {
    let lines = text.lines().filter(|line| line.starts_with(TIMER2));
    lines.map(|line| line.rsplit(' ').next().unwrap().parse().unwrap()).collect()
}

/// Timer/Counter2 counts first within the cycles that the board takes, after
/// each time stopped: its prescaler starts as the clock is selected.
#[test]
fn timer2_counts_first_as_on_the_board() {
    let (text, _) = run();
    let board = timer2_counts(BOARD);
    let (least, most) = (board.iter().min().unwrap(), board.iter().max().unwrap());
    let model = timer2_counts(&text);
    assert_eq!(model.len(), board.len());
    for cycles in model {
        assert!((least..=most).contains(&&cycles), "{cycles}, the board {board:?}");
    }
}
