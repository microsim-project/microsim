//! What the ATmega2560's datasheet leaves open about its sleep modes, as
//! `tests/firmware/sleep.c` measures it.
//!
//! The firmware times the wake-up from each mode, reads the flags that the
//! clamping of the pins' inputs sets, and sleeps with an interrupt pending
//! that cannot wake the chip. It writes on USART0's TXD, PE1, at 4800 Bd, and
//! times the wake-up by a frame that the bench sends on RXD0, PE0, when it
//! writes `?`.

#[path = "support/crystal.rs"]
mod crystal;

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::Fault;
use microsim_core::sim::Time;
use microsim_core::units::Frequency;
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/sleep.elf");

/// The pins of the crystal.
const XTAL: [&str; 2] = ["XTAL1", "XTAL2"];

/// The frequency of the board's watchdog oscillator, from the cycles before
/// its interrupt in [`BOARD`].
const WATCHDOG_HZ: u64 = 114_400;

/// The ATmega2560 on a 16 MHz crystal, as on an Arduino Mega 2560: the
/// fuses of its boot loader, but for BOOTRST, as there is no boot loader
/// here, and the low power crystal oscillator.
fn board() -> Standalone {
    let config = Config::new(device()).fuses(&[0xFF, 0xD9, 0xFD]).skip_start_up();
    let config = config.param("fWDT", Frequency::from_hz(WATCHDOG_HZ)).unwrap();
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
    bench.spawn(move |cx| async move {
        loop {
            let byte = port.receive_bytes(1).await;
            // Answer `@` a while later, as `arduino.py` does, which does not
            // show the `?`.
            if byte == *b"?" {
                cx.until(cx.now() + Time::from_ms(1)).await;
                port.send_byte(b'@').await;
            } else {
                log.lock().unwrap().extend(byte);
            }
        }
    });
    let stop = mcu.run_until(Time::from_secs(8)).map(|_| ());
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an Arduino Mega 2560, made by Elegoo, wrote on 2026-12-22.
const BOARD: &str = "\
ATmega2560 sleep modes (cycles at 16 MHz)
handler after a compare match: 124 awake, 130 from idle
flags after a sleep with a high pin: PCIF0 with PCIE0 clear, set; INTF2, INTF6 with EIMSK clear
  idle     0 0  0 0
  ADC      0 0  0 0
  standby  0 0  1 0
  extended 0 0  1 0
  save     0 0  1 0
  down     0 0  1 0

7 bits awake:  23334 (23333 to 23336)
from SLEEP to the handler with clkI/O running, and from the start bit to the handler
  idle          -     19 (19 to 19)
  ADC          31 (31 to 31)     19 (19 to 19)
  standby      31 (31 to 31)     25 (25 to 25)
  extended     31 (31 to 31)     25 (25 to 25)
  save         31 (31 to 31)  16775 (16765 to 16780)
  down         31 (31 to 31)  16774 (16768 to 16777)
SLEEP with a timer's interrupt pending: which interrupts came, and the cycles of clkI/O before each
  idle     T 115 W 286425
  ADC      T 113 W 286423
  standby  W 111 T 299
  extended W 111 T 299
  save     W 111 T 299
  down     W 111 T 299
done
";

/// The lines where the model is not yet as the board, by how they start:
///
/// - standby, extended standby, power-save and power-down set PCIF0 from a pin
///   held high through the sleep on the board, as the clamping of the pins'
///   inputs ends. The model sets it.
/// - the start bit's column and the bits awake time the bench's frame, which
///   the board's adapter and the model's serial port send differently. In
///   power-save and power-down the board's resonator starts up as well, which
///   the model's crystal does not.
const UNLIKE: [&str; 11] = [
    "  standby  0 0",
    "  extended 0 0",
    "  save     0 0",
    "  down     0 0",
    "7 bits awake:",
    "  idle          -",
    "  ADC          31",
    "  standby      31",
    "  extended     31",
    "  save         31",
    "  down         31",
];

/// The lines of the modes that wait for the watchdog's interrupt, which comes
/// at a phase of its oscillator that differs from run to run.
/// [`the_watchdog_wakes_the_chip_as_on_the_board`] checks them.
const WATCHDOG: [&str; 2] = ["  idle     T", "  ADC      T"];

/// The lines that the model writes, the first time round: the firmware
/// starts over after `done`.
fn model() -> Vec<String> {
    let (text, stop) = run();
    assert_eq!(stop, Ok(()));
    let lines: Vec<String> = text.lines().map(str::to_owned).collect();
    let done = lines.iter().position(|line| line == "done").expect("the firmware is done");
    lines[..=done].to_vec()
}

/// The model writes what the board does, but for the lines of [`UNLIKE`] and
/// [`WATCHDOG`].
#[test]
fn the_sleep_modes_are_as_on_the_board() {
    let model = model();
    let board: Vec<&str> = BOARD.lines().collect();
    assert_eq!(model.len(), board.len(), "the model writes:\n{}", model.join("\n"));
    for (model, board) in model.iter().zip(&board) {
        if WATCHDOG.iter().any(|start| board.starts_with(start)) {
            continue;
        }
        let unlike = UNLIKE.iter().any(|start| board.starts_with(start));
        assert_eq!(model != board, unlike, "the model writes {model:?}, the board {board:?}");
    }
}

/// The cycles before the watchdog's interrupt, in the lines of [`WATCHDOG`].
fn watchdog(lines: &[impl AsRef<str>]) -> Vec<u64> {
    let lines = lines.iter().map(AsRef::as_ref);
    let lines = lines.filter(|line| WATCHDOG.iter().any(|start| line.starts_with(start)));
    lines.map(|line| line.rsplit(' ').next().unwrap().parse().unwrap()).collect()
}

/// Idle and ADC Noise Reduction mode let the timer's interrupt in at once,
/// as the board does, and the watchdog's comes within a cycle of its
/// oscillator of when it came on the board.
#[test]
fn the_watchdog_wakes_the_chip_as_on_the_board() {
    let model = model();
    let model: Vec<&str> = model.iter().map(String::as_str).collect();
    let board: Vec<&str> = BOARD.lines().collect();
    for start in WATCHDOG {
        let model = model.iter().find(|line| line.starts_with(start)).unwrap();
        let board = board.iter().find(|line| line.starts_with(start)).unwrap();
        assert_eq!(model.split(" W").next(), board.split(" W").next(), "{model:?}");
    }
    let period = 16_000_000 / WATCHDOG_HZ;
    for (model, board) in watchdog(&model).into_iter().zip(watchdog(&board)) {
        assert!(model.abs_diff(board) <= period, "{model} cycles, the board {board}");
    }
}
