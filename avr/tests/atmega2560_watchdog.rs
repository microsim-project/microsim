//! What the ATmega2560's datasheet leaves open about its watchdog, as
//! `tests/firmware/watchdog.c` measures it.
//!
//! The firmware times the watchdog's time-outs with Timer/Counter1, reads
//! WDTCSR after writes that the timed sequence does not cover, and has the
//! watchdog reset the chip after its interrupt when the bench sends `r`. It
//! writes on USART0's TXD, PE1, at 4800 Bd.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::Fault;
use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::sim::net::Crystal;
use microsim_core::sim::{Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/watchdog.elf");

/// The frequency of the board's watchdog oscillator, as [`BOARD`] has it.
const WATCHDOG_HZ: u64 = 114_388;

/// The cycles of the chip in one of the oscillator.
const PERIOD: i64 = (16_000_000 / WATCHDOG_HZ) as i64;

/// The ATmega2560 on a 16 MHz crystal with load capacitors of 22 pF, as on
/// an Arduino Mega 2560: the fuses of its boot loader, but for BOOTRST, as
/// there is no boot loader here.
fn board() -> Standalone {
    let config = Config::new(device()).fuses(&[0xFF, 0xD9, 0xFD]).skip_start_up();
    let config = config.param("fWDT", Frequency::from_hz(WATCHDOG_HZ)).unwrap();
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["XTAL1", "XTAL2"].map(|pin| mcu.pad(pin).unwrap());
    let ground = mcu.rails.gnd;
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let mut y1 = mcu.sim.component_build("Y1", None);
    crystal_add(&mut y1, Pins { input, output, ground }, crystal, Capacitance::from_pf(22));
    mcu
}

/// What the firmware writes, until it is done. The bench answers `done`
/// with `r`, as `arduino.py --reset` does.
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
        let mut text = Vec::new();
        loop {
            let byte = port.bytes_receive(1).await;
            text.extend(&byte);
            log.lock().unwrap().extend(byte);
            if text.ends_with(b"done\r\n") {
                port.byte_send(b'r').await;
                text.clear();
            } else if text.ends_with(b"\r\nend\r\n") {
                cx.stop();
            }
        }
    });
    let stop = mcu.run_until(Time::from_secs(14));
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an Arduino Mega 2560, made by Elegoo, wrote on 2026-12-24.
const BOARD: &str = "\
ATmega2560 watchdog (cycles at 16 MHz)
time-out of 2048: mean 286462, from 286396 to 286531
oscillator: 114388 Hz
first time-out, less a whole one
  enabled mean 156, from 89 to 198
  WDR     mean 28, from -75 to 169
enabled again after 10 ms: 286626
shortened after 40 ms: 218964, then 286422
40 in the handler: 40, after it: 40
48 in the handler: 08, after it: 08
WDTCSR after 18, then 41 so many cycles later
  2: 41
  3: 41
  4: 41
  5: 48
  6: 48
  7: 48
WDTCSR after three writes, 2 cycles apart
  18 00 00: 00, then 00
  19 19 19: 19, then 09
  18 18 41: 41, then 41
  18 11 11: 01, then 01
  18 19 08: 08, then 08
  18 10 10: 00, then 00
  18 11 42: 41, then 41
done
reset after the interrupt, less a time-out
  367 410 529 367 260 267 347 427
end
";

/// The lines whose numbers differ from run to run, as the oscillator's phase
/// and jitter have them, by how they start: which of their numbers to compare,
/// and within how many cycles of the oscillator. A mean of many is compared
/// within one, and one time-out within two. Their other numbers are spreads,
/// which the model's oscillator, without jitter, does not have.
const TIMED: [(&str, usize, i64); 6] = [
    ("time-out of 2048:", 1, 1),
    ("  enabled", 0, 1),
    ("  WDR", 0, 1),
    ("enabled again after 10 ms:", 1, 2),
    ("shortened after 40 ms:", 1, 2),
    ("shortened after 40 ms:", 2, 2),
];

/// The line before that of the resets, whose mean is compared within a cycle
/// of the oscillator.
const RESETS: &str = "reset after the interrupt";

/// The numbers in `line`, with their signs.
fn numbers(line: &str) -> Vec<i64> {
    let parts = line.split(|c: char| !c.is_ascii_digit() && c != '-');
    parts.filter_map(|part| part.parse().ok()).collect()
}

/// The lines that the model writes, the first time round to the end of the
/// resets: the firmware starts over after them.
fn model() -> Vec<String> {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    let lines: Vec<String> = text.lines().map(str::to_owned).collect();
    let end = lines.iter().position(|line| line == "end").expect("the resets are done");
    lines[..=end].to_vec()
}

/// The model writes what the board does, with the numbers of the lines of
/// [`TIMED`] within the oscillator's cycles there.
#[test]
fn the_watchdog_is_as_on_the_board() {
    let model = model();
    let board: Vec<&str> = BOARD.lines().collect();
    assert_eq!(model.len(), board.len(), "the model writes:\n{}", model.join("\n"));
    let near = |model: i64, board: i64, periods: i64| (model - board).abs() <= periods * PERIOD;
    for (n, (model, board)) in model.iter().zip(&board).enumerate() {
        let (model_numbers, board_numbers) = (numbers(model), numbers(board));
        let timed: Vec<_> = TIMED.iter().filter(|(start, ..)| board.starts_with(start)).collect();
        if n > 0 && BOARD.lines().nth(n - 1).unwrap().starts_with(RESETS) {
            let mean = |numbers: &[i64]| numbers.iter().sum::<i64>() / numbers.len() as i64;
            let (model_mean, board_mean) = (mean(&model_numbers), mean(&board_numbers));
            assert!(
                near(model_mean, board_mean, 1),
                "the model writes {model:?}, the board {board:?}"
            );
        } else if timed.is_empty() {
            assert_eq!(model, board);
        }
        for &&(_, index, periods) in &timed {
            let (model_value, board_value) = (model_numbers[index], board_numbers[index]);
            assert!(
                near(model_value, board_value, periods),
                "the model writes {model:?}, the board {board:?}"
            );
        }
    }
}
