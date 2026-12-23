//! What the ATmega2560's datasheet leaves open about EEPROM writes and IVCE,
//! as `tests/firmware/eeprom.c` measures it.
//!
//! The firmware reads EECR in each cycle after a write of EEMPE, times each
//! programming mode, and counts the instructions that run after a write of
//! IVCE before a pending interrupt. It writes them on USART0's TXD, PE1, at
//! 4800 Bd. Each is something the datasheet leaves open or gives only loosely,
//! and the model takes a side on.

#[path = "support/crystal.rs"]
mod crystal;

use std::sync::{Arc, Mutex};

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::sim::Time;
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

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

/// What the model writes. The board's output is not in yet: once it is, this
/// becomes `BOARD`, and the lines where they differ are findings.
// TODO: run `eeprom.c` on the board.
const MODEL: &str = "\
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
erase and write: 54477, then 5A
erase only: 28878, then FF
write only: 28877, then A5
EECR after a write of EEPM during a write: 02, then 11
after IVCE: 5
after IVCE and IVSEL: 1
";

/// The model writes [`MODEL`], up to the read during a write, which faults
/// until what the EEPROM does then is decided.
#[test]
fn eeprom_writes_and_ivce_are_as_the_model_has_them() {
    let (text, stop) = run();
    assert_eq!(text, MODEL);
    let what = "an EEPROM read during an EEPROM write";
    let component = Component { reference: "U1".into(), value: Some("ATmega2560".into()) };
    let fault = ComponentFault::Peripheral {
        peripheral: "EEPROM".into(),
        fault: PeripheralFault::Undefined { what },
    };
    assert_eq!(stop, Err(Fault::Component { component, fault }));
}
