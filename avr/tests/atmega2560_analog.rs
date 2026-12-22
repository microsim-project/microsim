//! What the ATmega2560's datasheet leaves open about the ADC and the analog
//! comparator, as `tests/firmware/analog.c` measures it.
//!
//! The firmware times the ADC's conversions, in single conversion and free
//! running mode and in the ADC Noise Reduction and Idle modes, reads ACSR in
//! each cycle after a change of the comparator's input, and reads it with ACD
//! set. It writes them on USART0's TXD, PE1, at 4800 Bd. Each is something the
//! datasheet leaves open or gives only loosely, and the model takes a side on.

#[path = "support/crystal.rs"]
mod crystal;

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::sim::Time;
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/analog.elf");

/// The pins of the crystal.
const XTAL: [&str; 2] = ["XTAL1", "XTAL2"];

/// The ATmega2560 on a 16 MHz crystal, as on an Arduino Mega 2560: the
/// fuses of its boot loader, but for BOOTRST, as there is no boot loader
/// here, and the low power crystal oscillator.
fn board() -> Standalone {
    let config = Config::new(device()).fuses(&[0xFF, 0xD9, 0xFD]).skip_start_up();
    crystal::on_16_mhz(config, XTAL)
}

/// What the firmware writes on the board, until the run stops.
fn run() -> (String, Result<(), Fault>) {
    let mut mcu = board();
    // ADPS 0 to 3 run the ADC's clock above 1 MHz, on purpose.
    mcu.sim.allow(FindingKind::ClockFrequency);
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
    let stop = mcu.run_until(Time::from_secs(4)).map(|_| ());
    let text = String::from_utf8_lossy(&received.lock().unwrap()).replace("\r\n", "\n");
    (text, stop)
}

/// What an Arduino Mega 2560, made by Elegoo, wrote on 2026-12-22.
const BOARD: &str = "\
ATmega2560 ADC and analog comparator (cycles)
ADPS 0: first conversion 85, one started 3747 cycles after it 60
ADPS 1: first conversion 85, one started 3747 cycles after it 60
ADPS 2: first conversion 136, one started 3747 cycles after it 89
ADPS 3: first conversion 238, one started 3747 cycles after it 139
ADPS 4: first conversion 442, one started 3747 cycles after it 247
ADPS 5: first conversion 850, one started 3747 cycles after it 463
ADPS 6: first conversion 1666, one started 3747 cycles after it 927
ADPS 7: first conversion 3298, one started 3747 cycles after it 1727
ADSC 8 cycles after ADEN, ADPS 4: 434
ADSC 9 cycles after ADEN, ADPS 4: 449
ADSC 10 cycles after ADEN, ADPS 4: 448
ADSC 11 cycles after ADEN, ADPS 4: 447
ADSC 12 cycles after ADEN, ADPS 4: 446
ADSC 13 cycles after ADEN, ADPS 4: 445
ADSC 14 cycles after ADEN, ADPS 4: 444
ADSC 15 cycles after ADEN, ADPS 4: 443
ADSC 16 cycles after ADEN, ADPS 4: 442
ADSC 17 cycles after ADEN, ADPS 4: 441
ADSC 18 cycles after ADEN, ADPS 4: 440
ADSC 19 cycles after ADEN, ADPS 4: 439
ADSC 20 cycles after ADEN, ADPS 4: 438
ADSC 21 cycles after ADEN, ADPS 4: 437
ADSC 22 cycles after ADEN, ADPS 4: 436
ADSC 23 cycles after ADEN, ADPS 4: 435
free running, ADPS 4: 208 208 208
free running, ADPS 7: 1664 1664 1664
ADC Noise Reduction mode, ADPS 4: 34
Idle mode starts a conversion: yes 249
AIN1 rises: ACO 111----- ACI ----1111
AIN1 falls: ACO -----111 ACI ------11
ADC0 rises: ACO 111----- ACI ----1111
ADC0 falls: ACO -------1 ACI --------
ACSR before ACD: 60
ACSR as ACD is set: E0
ACSR 1 ms later: D0
ACSR 1 ms after ACD is cleared: 70
ADC Noise Reduction mode with ADIE clear: ADCSRA 94
ADC Noise Reduction mode with ADATE set: yes 34
ADCSRA after ADSC with ADEN clear: 04
and then ADEN starts a conversion: no
done
";

/// The lines where the model is not yet as the board, by how they start:
///
/// - waking from ADC Noise Reduction mode takes a cycle less on the board
/// - Idle mode starts a conversion on the board, as section 26.6 says. The core
///   does not tell the peripherals of Idle mode.
/// - the comparator takes 3 to 7 cycles to follow its input on the board, and
///   ACI comes a cycle after ACO
/// - on the board ACO follows ACD only after a while, and its fall sets ACI
const UNLIKE: [&str; 9] = [
    "ADC Noise Reduction mode, ADPS 4:",
    "Idle mode starts a conversion:",
    "AIN1 rises:",
    "AIN1 falls:",
    "ADC0 rises:",
    "ADC0 falls:",
    "ACSR as ACD is set:",
    "ACSR 1 ms later:",
    "ACSR 1 ms after ACD is cleared:",
];

/// The model writes what the board does, but for the lines of [`UNLIKE`],
/// up to the ADC Noise Reduction mode with ADATE set, which faults until what
/// the ADC does then is decided.
#[test]
fn the_adc_and_the_comparator_are_as_on_the_board() {
    let (text, stop) = run();
    let board: Vec<&str> = BOARD.lines().collect();
    let model: Vec<&str> = text.lines().collect();
    let ends =
        board.iter().position(|line| line.starts_with("ADC Noise Reduction mode with ADATE"));
    assert_eq!(model.len(), ends.unwrap(), "the model writes up to ADATE:\n{text}");
    for (model, board) in model.iter().zip(&board) {
        let unlike = UNLIKE.iter().any(|start| board.starts_with(start));
        assert_eq!(model != board, unlike, "the model writes {model:?}, the board {board:?}");
    }
    let what = "ADC noise reduction mode with the ADC busy or auto triggered";
    let component = Component { reference: "U1".into(), value: Some("ATmega2560".into()) };
    let fault = ComponentFault::Peripheral {
        peripheral: "ADC".into(),
        fault: PeripheralFault::Undefined { what },
    };
    assert_eq!(stop, Err(Fault::Component { component, fault }));
}
