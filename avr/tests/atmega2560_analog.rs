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

/// What the model gives, up to the ADC Noise Reduction mode with ADIE clear,
/// which faults until what the ADC does then is decided.
///
/// Not yet run on an Arduino Mega 2560. Where the model takes a side:
///
/// - ADC Noise Reduction mode counts the cycles to wake, as Timer/Counter1
///   stops while the chip sleeps.
/// - Idle mode starts no conversion, although section 26.6 says it does: the
///   core does not tell the peripherals of Idle mode.
/// - ACO and ACI follow the input at the second read after the SBI or CBI,
///   which is the second clock edge at or after the pin's change.
/// - ACO reads 0 with ACD set, and neither setting nor clearing ACD sets ACI.
///
/// The rest is what the hardware decides: each line that differs is a
/// finding, and the test then takes the hardware's.
const MODEL: &str = "\
ATmega2560 ADC and analog comparator (cycles)
ADPS 0: first conversion 83, one started 3747 cycles after it 58
ADPS 1: first conversion 83, one started 3747 cycles after it 58
ADPS 2: first conversion 135, one started 3747 cycles after it 84
ADPS 3: first conversion 239, one started 3747 cycles after it 140
ADPS 4: first conversion 447, one started 3747 cycles after it 252
ADPS 5: first conversion 863, one started 3747 cycles after it 476
ADPS 6: first conversion 1695, one started 3747 cycles after it 892
ADPS 7: first conversion 3360, one started 3747 cycles after it 1788
ADSC 8 cycles after ADEN, ADPS 4: 439
ADSC 9 cycles after ADEN, ADPS 4: 438
ADSC 10 cycles after ADEN, ADPS 4: 437
ADSC 11 cycles after ADEN, ADPS 4: 436
ADSC 12 cycles after ADEN, ADPS 4: 435
ADSC 13 cycles after ADEN, ADPS 4: 434
ADSC 14 cycles after ADEN, ADPS 4: 433
ADSC 15 cycles after ADEN, ADPS 4: 432
ADSC 16 cycles after ADEN, ADPS 4: 447
ADSC 17 cycles after ADEN, ADPS 4: 446
ADSC 18 cycles after ADEN, ADPS 4: 445
ADSC 19 cycles after ADEN, ADPS 4: 444
ADSC 20 cycles after ADEN, ADPS 4: 443
ADSC 21 cycles after ADEN, ADPS 4: 442
ADSC 22 cycles after ADEN, ADPS 4: 441
ADSC 23 cycles after ADEN, ADPS 4: 440
free running, ADPS 4: 208 208 208
free running, ADPS 7: 1663 1664 1664
ADC Noise Reduction mode, ADPS 4: 35
Idle mode starts a conversion: no 0
AIN1 rises: ACO 1------- ACI -1111111
AIN1 falls: ACO -1111111 ACI -1111111
ADC0 rises: ACO 1------- ACI -1111111
ADC0 falls: ACO -1111111 ACI -1111111
ACSR before ACD: 60
ACSR as ACD is set: C0
ACSR 1 ms later: C0
ACSR 1 ms after ACD is cleared: 60
";

#[test]
fn the_adc_and_the_comparator_are_as_the_model_has_them() {
    let (text, stop) = run();
    assert_eq!(text, MODEL);
    let what = "ADC noise reduction mode with the ADC enabled, but busy, auto triggered or without \
                ADIE";
    let component = Component { reference: "U1".into(), value: Some("ATmega2560".into()) };
    let fault = ComponentFault::Peripheral {
        peripheral: "ADC".into(),
        fault: PeripheralFault::Undefined { what },
    };
    assert_eq!(stop, Err(Fault::Component { component, fault }));
}
