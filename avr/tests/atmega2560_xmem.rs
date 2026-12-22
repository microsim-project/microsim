//! The ATmega2560's external memory interface against the chip itself.
//!
//! `tests/firmware/xmem-timing.c` times LDS, STS, PUSH, POP, RCALL and an
//! interrupt with an internal and an external address or stack, at each
//! number of wait states, and writes the table on USART0's TXD, PE1, at
//! 9600 Bd. Nothing is on the bus. On an Arduino Mega 2560 it wrote the
//! table below, which the source records.

#[path = "support/crystal.rs"]
mod crystal;

use microsim_avr::atmega2560::{Config, Standalone, Stop, device};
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

/// The pins of the crystal.
const XTAL: [&str; 2] = ["XTAL1", "XTAL2"];

/// The ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off, as on the Arduino.
fn board() -> Standalone {
    crystal::on_16_mhz(config(), XTAL)
}

fn config() -> Config {
    Config::new(device())
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up()
}

#[test]
fn external_accesses_take_as_long_as_on_an_arduino_mega_2560() {
    let mut mcu = board();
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

/// What `tests/firmware/xmem-internal.c` wrote on an Arduino Mega 2560 with
/// ALE (PG2) wired to T5 (PL2): ALE pulses of eight of each operation,
/// counted by Timer/Counter5 on T5, and AD7:0 after some accesses.
fn internal_on_hardware() -> String {
    let pulses = [
        ("LDS SRAM", 8),
        ("STS SRAM", 8),
        ("LD SRAM", 8),
        ("LDS r16", 8),
        ("LDS GPIOR0", 8),
        ("IN GPIOR0", 0),
        ("OUT GPIOR0", 0),
        ("LDS UBRR0L", 8),
        ("PUSH", 8),
        ("POP", 8),
        ("RCALL", 8),
        ("RCALL+RET", 16),
        ("LDS ext", 8),
        ("(nothing)", 2),
    ];
    let bus = [
        ("STS 0x1055 <- A5, then IN PINA", 0x55),
        ("STS 0x1055 <- A5, 3 NOPs, IN PINA", 0xA5),
        ("LDS 0x1034 (= 96), then IN PINA", 0x34),
        ("LDS 0x1034 (= 96), 3 NOPs, IN PINA", 0x34),
        ("STS 0x9055 <- A5, then IN PINA", 0xA5),
        ("LDS 0x9034, then IN PINA", 0x34),
    ];
    let mut text = String::from("ATmega2560 XMEM internal accesses (ALE pulses of 8)\r\n");
    for (name, count) in pulses {
        text += &format!("  {name:<11} {count:>3}\r\n");
    }
    text += "AD7:0 with XMBK\r\n";
    for (read, pins) in bus {
        text += &format!("  {read:<36} {pins:02X}\r\n");
    }
    text
}

#[test]
fn timer5_counts_the_ale_pulses_on_t5_as_on_an_arduino_mega_2560() {
    use microsim_avr::atmega2560::Mcu;
    use microsim_core::sim::Sim;

    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let ale = sim.nets_mut().add("ALE");
    let id = Mcu::builder("U1", config())
        .connect("PG2", ale)
        .connect("PL2", ale)
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let ends = XTAL.map(|name| sim.get(id).pin(name).unwrap());
    crystal::place_16_mhz(&mut sim, ends, rails.gnd);
    let firmware =
        std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/xmem-internal.elf"))
            .unwrap();
    sim.get_mut(id).load(&parse_elf(&firmware, EM_AVR).unwrap()).unwrap();
    let pin = |name: &str| sim.get(id).pin(name).unwrap();
    let (rxd, txd) = (pin("PE0"), pin("PE1"));
    // The bus keeper holds AD7:0 once SRE has driven them, but they float
    // before.
    let ad: Vec<_> = (0..8).map(|bit| pin(&format!("PA{bit}"))).collect();
    for net in ad {
        sim.allow_on(FindingKind::FloatingInput, net);
    }
    // The firmware clocks Timer/Counter5 from T5 before SRE drives ALE, so
    // it counts a floating pin for a moment. That is a finding about the
    // firmware, which subtracts what it counts with no operation.
    sim.allow_on(FindingKind::FloatingInput, ale);
    sim.allow_on(FindingKind::PulseDuration, ale);
    let adapter = sim.add_component("adapter", None);
    sim.set_rails(adapter, rails);
    let mut port = SerialPort::new(&mut sim.build(adapter), rxd, txd, 9600);
    let mut bench = sim.build_component("bench", None).on(rails);
    let cx = bench.cx();
    let expected = internal_on_hardware();
    let length = expected.len();
    let script = bench.spawn(move |_| async move {
        let reply = port.receive_bytes(length).await;
        cx.stop();
        reply
    });

    assert_eq!(sim.run_until(Time::from_secs(2)), Ok(Stop::Requested));
    let reply = sim.take_result(&script).unwrap();
    assert_eq!(String::from_utf8_lossy(&reply), expected);
}
