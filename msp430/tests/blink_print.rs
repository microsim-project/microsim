//! MSP430G2553 firmware built with msp430-elf-gcc, at the pins: it stops the
//! watchdog, sets the DCO from its calibration constants, prints over
//! USCI_A0 and blinks P1.0. Rebuild the firmware with
//! `tests/firmware/build.sh`.

use microsim_core::chip::MachineBuilder;
use microsim_core::param::Param;
use microsim_core::sim::net::{Level, Rails};
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_MSP430, parse_elf};
use microsim_msp430::bcs::Calibrated;
use microsim_msp430::chip::{Config, Standalone};
use microsim_msp430::msp430g2553::device;

/// How long the tests run the firmware for.
const RUN: Time = Time::from_ms(400);

/// The chip, with its DCO calibrated to `hz` at `at` with the constants
/// `bcsctl1` and `dcoctl`, running the firmware `name`, with RST/NMI on
/// VCC as the LaunchPad's pull-up holds it.
fn chip(name: &str, (at, bcsctl1, dcoctl, hz): (Calibrated, u8, u8, u64)) -> Standalone {
    let config = Config::new(device()).part("MSP430G2553IN20").params(Param::Typical);
    let config = config.calibrated(at, bcsctl1, dcoctl, hz);
    let wire = |_: &mut _, rails: Rails, chip: MachineBuilder<_>| chip.connect("RST", rails.vcc);
    let mut mcu = Standalone::wired(config, wire).unwrap();
    let path = format!("{}/tests/firmware/{name}", env!("CARGO_MANIFEST_DIR"));
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_MSP430).unwrap()).unwrap();
    mcu
}

/// What the firmware `name` prints at 9600 Bd on P1.2, with a USB serial
/// adapter on P1.1 and P1.2, and the times at which P1.0 changed, during
/// the first [`RUN`].
fn run(name: &str, calibrated: (Calibrated, u8, u8, u64)) -> (Vec<u8>, Vec<(Time, Level)>) {
    let mut mcu = chip(name, calibrated);
    let (rxd, txd) = (mcu.pin("P1.1").unwrap(), mcu.pin("P1.2").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, 9600);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let script = bench.spawn(|_| async move { port.receive_bytes(7).await });
    assert_eq!(mcu.run_until(RUN), Ok(Stop::Deadline));
    let printed = mcu.sim.take_result(&script).expect("seven bytes printed");
    let p1_0 = mcu.pin("P1.0").unwrap();
    let history = mcu.nets().history(p1_0).iter();
    (printed, history.copied().filter(|&(time, _)| time > Time::ZERO).collect())
}

/// The times between the changes of `changes`, which alternate.
fn intervals(changes: &[(Time, Level)]) -> Vec<Time> {
    for pair in changes.windows(2) {
        assert_ne!(pair[0].1, pair[1].1, "{changes:?}");
    }
    changes.windows(2).map(|pair| Time::from_ps(pair[1].0.as_ps() - pair[0].0.as_ps())).collect()
}

/// The period of P1.0's toggles with MCLK at `hz`: the firmware's loop
/// takes `hz / 20` cycles to wait, 4 for its XOR to P1OUT and 2 for its
/// jump, SLAU144K tables 3-15 and 3-16.
fn period(hz: u64) -> Time {
    Time::from_ps((hz / 20 + 6) * 1_000_000_000_000 / hz)
}

/// At the calibrated 1 MHz, the firmware prints "Hello\r\n" and toggles
/// P1.0, which it first drives low, every 50 006 µs.
#[test]
fn the_firmware_prints_and_blinks_at_1_mhz() {
    let (printed, changes) = run("blink_print.elf", (Calibrated::Mhz1, 0x86, 0xC1, 1_000_000));
    assert_eq!(printed, b"Hello\r\n");
    assert_eq!(changes[0].1, Level::Low);
    let toggles = &changes[1..];
    assert_eq!(toggles.len(), 7, "{changes:?}");
    assert_eq!(toggles[0].1, Level::High);
    for interval in intervals(toggles) {
        assert_eq!(interval, period(1_000_000));
    }
}

/// At the calibrated 16 MHz, the same, 16 times as fast but for the
/// printing, which is at 9600 Bd either way.
#[test]
fn the_firmware_prints_and_blinks_at_16_mhz() {
    let calibrated = (Calibrated::Mhz16, 0x8F, 0x95, 16_000_000);
    let (printed, changes) = run("blink_print-16mhz.elf", calibrated);
    assert_eq!(printed, b"Hello\r\n");
    let toggles = &changes[1..];
    assert_eq!(toggles.len(), 7, "{changes:?}");
    for interval in intervals(toggles) {
        assert_eq!(interval, period(16_000_000));
    }
}
