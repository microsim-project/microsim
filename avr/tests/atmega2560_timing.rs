//! The ATmega2560's open timings, as `tests/firmware/timing.c` measures them.
//!
//! The firmware times SPM from the application section, an EEPROM read, the
//! reads of the fuses and signature by LPM, the latency of three interrupts,
//! the timed sequence of CLKPR and Timer/Counter2's first count, and writes
//! them on USART0's TXD, PE1, at 4800 Bd. Each is something the datasheet
//! leaves open or gives only loosely, and the model takes a side on.

#[path = "support/crystal.rs"]
mod crystal;

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::Fault;
use microsim_core::sim::Time;
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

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

/// What the firmware writes on the board, until the run stops.
fn run() -> (String, Result<(), Fault>) {
    let mut mcu = board();
    mcu.load(&parse_elf(&std::fs::read(FIRMWARE).unwrap(), EM_AVR).unwrap()).unwrap();
    let (rxd, txd) = (mcu.pin("PE0").unwrap(), mcu.pin("PE1").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, 4800);
    let received = Arc::new(Mutex::new(Vec::new()));
    let log = received.clone();
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    bench.spawn(move |_| async move {
        loop {
            let byte = port.receive_bytes(1).await;
            log.lock().unwrap().extend(byte);
        }
    });
    let stop = mcu.run_until(Time::from_secs(3)).map(|_| ());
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

/// The lines where the model is not yet as the board, by how they start:
///
/// - the board's boot loader has BOOTRST programmed, so its high fuse byte
///   reads D8 where the model's reads D9. With 3 and 4 NOPs the board still
///   reads the lock bits, where the model reads the flash.
/// - Timer/Counter2's prescaler starts on the board as its clock is selected.
///   The model runs it from reset.
const UNLIKE: [&str; 10] = [
    "LPM at Z = 3 after BLBSET and 0 NOPs:",
    "LPM at Z = 3 after BLBSET and 1 NOPs:",
    "LPM at Z = 3 after BLBSET and 2 NOPs:",
    "LPM at Z = 3 after BLBSET and 3 NOPs:",
    "LPM at Z = 3 after BLBSET and 4 NOPs:",
    "fuses and lock bits at Z = 0 to 3:",
    "Timer/Counter2's first count after 0 cycles stopped:",
    "Timer/Counter2's first count after 256 cycles stopped:",
    "Timer/Counter2's first count after 512 cycles stopped:",
    "Timer/Counter2's first count after 768 cycles stopped:",
];

/// The model writes what the board does, but for the lines of [`UNLIKE`].
#[test]
fn the_open_timings_are_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(()));
    let board: Vec<&str> = BOARD.lines().collect();
    let model: Vec<&str> = text.lines().collect();
    assert_eq!(model.len(), board.len(), "the model writes:\n{text}");
    for (model, board) in model.iter().zip(&board) {
        let unlike = UNLIKE.iter().any(|start| board.starts_with(start));
        assert_eq!(model != board, unlike, "the model writes {model:?}, the board {board:?}");
    }
}
