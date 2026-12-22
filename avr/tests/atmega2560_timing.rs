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
use microsim_core::sim::Time;
use microsim_core::{Component, ComponentFault, Fault};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/timing.elf");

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

/// What the model gives, up to the read of the calibration byte, which
/// faults until what OSCCAL resets to is decided.
///
/// Not yet run on an Arduino Mega 2560. There, with its boot loader, the high
/// fuse byte reads D8, with BOOTRST programmed, and the lock bits as the boot
/// loader was programmed with. The rest is what the hardware decides: each
/// line that differs is a finding, and the test then takes the hardware's.
const MODEL: &str = "\
ATmega2560 timings (cycles)
SPM from the application section: 4
EEPROM read (SBI EECR, EERE): 6
LPM at Z = 3 after BLBSET and 0 NOPs: D9
LPM at Z = 3 after BLBSET and 1 NOPs: D9
LPM at Z = 3 after BLBSET and 2 NOPs: D9
LPM at Z = 3 after BLBSET and 3 NOPs: 00
LPM at Z = 3 after BLBSET and 4 NOPs: 00
flash at 3: 00
fuses and lock bits at Z = 0 to 3: FF FF FD D9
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
Timer/Counter2's first count after 0 cycles stopped: 590
Timer/Counter2's first count after 256 cycles stopped: 730
Timer/Counter2's first count after 512 cycles stopped: 475
Timer/Counter2's first count after 768 cycles stopped: 220
";

#[test]
fn the_open_timings_are_as_the_model_has_them() {
    let (text, stop) = run();
    assert_eq!(text, MODEL);
    let what = "a read of the RC oscillator's calibration byte";
    let component = Component { reference: "U1".into(), value: Some("ATmega2560".into()) };
    let fault = ComponentFault::Unmodelled { what };
    assert_eq!(stop, Err(Fault::Component { component, fault }));
}
