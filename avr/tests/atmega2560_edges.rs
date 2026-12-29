//! More of what the ATmega2560's datasheet leaves open about the analog
//! comparator and the ADC, as `tests/firmware/analog-edges.c` measures it.
//!
//! The firmware times Timer/Counter1's captures of ICP1 and, with ACIC, of
//! ACO, the differential conversions at each phase of CKADC2, and reads PINK
//! and PCIF2 with DIDR2, PCMSK2 and PCICR. It writes them on USART0's TXD,
//! PE1, at 4800 Bd.

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/analog-edges.elf");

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
ATmega2560 input capture, CKADC2 and DIDR (cycles)
ICP1 rises: ICR1 6 after, ICF1 yes
AIN1 rises with ACIC: ACO 111-----, ICR1 8 after, ICF1 yes
ICP1 falls with ACIC: ICF1 no
ACIC set, ICP1 high, ACO low, ICES1 0: ICF1 yes
ACIC set, ICP1 high, ACO low, ICES1 1: ICF1 no
differential, ADPS 7, ADSC 3627 cycles after ADEN: 1975
differential, ADPS 7, ADSC 3647 cycles after ADEN: 1955
differential, ADPS 7, ADSC 3667 cycles after ADEN: 1935
differential, ADPS 7, ADSC 3677 cycles after ADEN: 1925
differential, ADPS 7, ADSC 3697 cycles after ADEN: 1905
differential, ADPS 7, ADSC 3707 cycles after ADEN: 1895
differential, ADPS 7, ADSC 3727 cycles after ADEN: 1875
differential, ADPS 7, ADSC 3747 cycles after ADEN: 1855
differential, ADPS 7, ADSC 3757 cycles after ADEN: 1845
differential, ADPS 7, ADSC 3777 cycles after ADEN: 1825
differential, ADPS 7, ADSC 3787 cycles after ADEN: 1815
differential, ADPS 7, ADSC 3807 cycles after ADEN: 1795
differential, ADPS 7, ADSC 3827 cycles after ADEN: 1775
differential, ADPS 7, ADSC 3837 cycles after ADEN: 1765
differential, ADPS 7, ADSC 3857 cycles after ADEN: 2001
differential, ADPS 7, ADSC 3867 cycles after ADEN: 1991
free running differential, ADPS 7: 1792 1792 1792
PK0 high, ADC8D: PINK0 0, PCIF2 0
and PCINT16: PINK0 0
and PCIE2: PINK0 1
PK0 falls: PCIF2 1
ADC8D cleared, PK0 high, PCIE2: PCIF2 0
ADC8D set, PK0 high, PCIE2: PCIF2 0
ADC8D cleared, PK0 high, PCIE2 clear: PCIF2 1
ADC8D set, PK0 high, PCIE2 clear: PCIF2 1
done
";

/// The lines where the model is not as the board, by how they start:
///
/// - the comparator follows its input sooner on the board, as in
///   `atmega2560_analog.rs`, and Timer/Counter1 captures ACO with it, in the
///   cycle in which ACSR first reads it changed on both
const UNLIKE: [&str; 1] = ["AIN1 rises with ACIC:"];

/// The model writes what the board does, but for the lines of [`UNLIKE`].
#[test]
fn the_captures_conversions_and_digital_inputs_are_as_on_the_board() {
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
