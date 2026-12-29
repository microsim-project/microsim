//! The ATmega2560's auto triggered conversions, and a clear of the analog
//! comparator's ACD, as `tests/firmware/triggered.c` measures them.
//!
//! The firmware reads ADCSRA in each cycle around the start and the end of a
//! conversion that Timer/Counter1's compare match B triggers, times its
//! handler, finds when a rise of ADC0 reaches it, reads ACSR around a clear of
//! ACD and times the first differential conversion since ADEN that the
//! trigger starts. It writes them on USART0's TXD, PE1, at 4800 Bd.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/triggered.elf");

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

/// What an ATmega2560 on an Elegoo Mega 2560 board wrote on 2026-12-24.
const BOARD: &str = "\
ATmega2560 ADC triggered by Timer/Counter1 compare match B, ADPS 7
start, OCR1B 8, ADSC --------------------------------
start, OCR1B 8, ADSC ----------1111111111111111111111
end, OCR1B 8, ADIF --------------111111111111111111
end, OCR1B 8, ADSC 11111111111111------------------
end, OCR1B 72, ADIF --------------111111111111111111
end, OCR1B 72, ADSC 11111111111111------------------
handler, OCR1B 8: TCNT1 1766
A0 rises, OCR1B from 8: -------------------1111111111111
AIN1 low, ACIS 0: ACSR with ACD C0, as it clears 40, 1 ms later 70
AIN1 low, ACIS 2: ACSR with ACD C2, as it clears 42, 1 ms later 62
AIN1 low, ACIS 3: ACSR with ACD C3, as it clears 43, 1 ms later 73
AIN1 high, ACIS 0: ACSR with ACD C0, as it clears 40, 1 ms later 40
differential, trigger 9 cycles after ADEN: TCNT1 3557
differential, trigger 25 cycles after ADEN: TCNT1 3557
differential, trigger 41 cycles after ADEN: TCNT1 3557
differential, trigger 57 cycles after ADEN: TCNT1 3429
differential, trigger 73 cycles after ADEN: TCNT1 3429
differential, trigger 89 cycles after ADEN: TCNT1 3429
differential, trigger 105 cycles after ADEN: TCNT1 3429
differential, trigger 121 cycles after ADEN: TCNT1 3429
differential, trigger 137 cycles after ADEN: TCNT1 3429
differential, trigger 153 cycles after ADEN: TCNT1 3429
differential, trigger 169 cycles after ADEN: TCNT1 3429
differential, trigger 185 cycles after ADEN: TCNT1 3301
differential, trigger 201 cycles after ADEN: TCNT1 3301
differential, trigger 217 cycles after ADEN: TCNT1 3301
differential, trigger 233 cycles after ADEN: TCNT1 3301
differential, trigger 249 cycles after ADEN: TCNT1 3557
differential, trigger 265 cycles after ADEN: TCNT1 3557
differential, trigger 281 cycles after ADEN: TCNT1 3557
differential, trigger 297 cycles after ADEN: TCNT1 3557
differential, trigger 313 cycles after ADEN: TCNT1 3429
differential, trigger 329 cycles after ADEN: TCNT1 3429
done
";

/// The line where the model and the board differ, and what the model writes.
/// On the board a rise of ADC0 reaches the conversion 9 cycles later than the
/// model samples. The rise charges the sample and hold capacitor through the
/// multiplexer, which the model of the nets does not have, so the board does
/// not settle when the conversion samples.
const UNLIKE: (&str, &str) = ("A0 rises, OCR1B from 8: ", "----------1111111111111111111111");

/// The model writes what the board does, but for when the rise of ADC0
/// reaches the conversion.
#[test]
fn auto_triggered_conversions_and_acd_go_as_on_the_board() {
    let (text, stop) = run();
    assert_eq!(stop, Ok(Stop::Requested));
    let (prefix, model) = UNLIKE;
    let expected: String = BOARD
        .lines()
        .map(|line| match line.strip_prefix(prefix) {
            Some(_) => format!("{prefix}{model}\n"),
            None => format!("{line}\n"),
        })
        .collect();
    assert_eq!(text, expected);
}
