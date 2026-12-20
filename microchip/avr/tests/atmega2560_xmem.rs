//! The ATmega2560's external memory interface against the chip itself.
//!
//! `tests/firmware/xmem-timing.c` times LDS, STS, PUSH, POP, RCALL and an
//! interrupt with an internal and an external address or stack, at each
//! number of wait states, and writes the table on USART0's TXD, PE1, at
//! 9600 Bd. Nothing is on the bus. On an Arduino Mega 2560 it wrote the
//! table below, which the source records.

use microsim_avr::atmega2560::{Config, Standalone, StartUp, Stop, device};
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_AVR, parse_elf};

const FIRMWARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/xmem-timing.elf");

/// What the firmware wrote on an Arduino Mega 2560, up to the table's end.
const ON_HARDWARE: &str = "\
ATmega2560 XMEM timing (cycles: internal, external, extra)
wait states 0:
  LDS        2  3 +1
  STS        2  3 +1
  PUSH       2  3 +1
  POP        2  3 +1
  RCALL      4  9 +5
  interrupt 11 16 +5
wait states 1:
  LDS        2  4 +2
  STS        2  4 +2
  PUSH       2  4 +2
  POP        2  4 +2
  RCALL      4 12 +8
  interrupt 11 19 +8
wait states 2:
  LDS        2  5 +3
  STS        2  5 +3
  PUSH       2  5 +3
  POP        2  5 +3
  RCALL      4 15 +11
  interrupt 11 22 +11
wait states 3:
  LDS        2  6 +4
  STS        2  6 +4
  PUSH       2  6 +4
  POP        2  6 +4
  RCALL      4 18 +14
  interrupt 11 25 +14
";

/// The ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off, as on the Arduino.
fn board() -> Config {
    Config::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .start_up(StartUp::Skip)
}

#[test]
fn external_accesses_take_as_long_as_on_an_arduino_mega_2560() {
    let mut mcu = Standalone::new(board()).unwrap();
    mcu.load(&parse_elf(&std::fs::read(FIRMWARE).unwrap(), EM_AVR).unwrap()).unwrap();
    // Nothing is on the bus, so what LDS and POP read floats, as on the
    // Arduino. The firmware does not use it.
    let ad: Vec<_> = (0..8).map(|bit| mcu.pin(&format!("PA{bit}")).unwrap()).collect();
    for &net in &ad {
        mcu.sim.allow_on(FindingKind::FloatingInput, net);
    }
    let (rxd, txd) = (mcu.pin("PE0").unwrap(), mcu.pin("PE1").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, 9600);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    // The firmware ends each line with CR LF.
    let expected = ON_HARDWARE.replace('\n', "\r\n");
    let length = expected.len();
    let script = bench.spawn(move |_| async move {
        let reply = port.receive_bytes(length).await;
        cx.stop();
        reply
    });

    assert_eq!(mcu.run_until(Time::from_secs(2)), Ok(Stop::Requested));
    let reply = mcu.sim.take_result(&script).unwrap();
    assert_eq!(String::from_utf8_lossy(&reply), expected);
    let floated = mcu.sim.findings().iter().filter(|f| f.kind == FindingKind::FloatingInput);
    assert!(floated.count() > 0, "an external read of a floating bus is a finding");
}
