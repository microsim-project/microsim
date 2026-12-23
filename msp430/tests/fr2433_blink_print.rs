//! MSP430FR2433 firmware built with msp430-elf-gcc, at the pins: it stops the
//! watchdog, locks the FLL, clears LOCKLPM5, prints over eUSCI_A0 and blinks
//! P1.0 from Timer0_A3's interrupt. Rebuild the firmware with
//! `tests/firmware/msp430fr2433/build.sh`.

use microsim_core::chip::MachineBuilder;
use microsim_core::param::Param;
use microsim_core::sim::net::{Level, Rails};
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_MSP430, parse_elf};
use microsim_msp430::fr2xx::chip::{Config, Standalone};
use microsim_msp430::msp430fr2433::device;

/// How long the tests run the firmware for: the FLL's lock time, typically
/// 280 ms, SLASE59F table 5-5, and seven toggles of P1.0 after it.
const RUN: Time = Time::from_ms(640);

/// The chip, in the LaunchPad's package, running the firmware `name`, with
/// RST/NMI on VCC as the LaunchPad's pull-up holds it.
fn chip(name: &str) -> Standalone {
    let config = Config::new(device()).part("MSP430FR2433IRGE").params(Param::Typical);
    let wire = |_: &mut _, rails: Rails, chip: MachineBuilder<_>| chip.connect("RST", rails.vcc);
    let mut mcu = Standalone::wired(config, wire).unwrap();
    let path = format!("{}/tests/firmware/msp430fr2433/{name}", env!("CARGO_MANIFEST_DIR"));
    mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_MSP430).unwrap()).unwrap();
    mcu
}

/// What the firmware `name` prints at `baud` on P1.4, with a USB serial
/// adapter on P1.4 and P1.5, and the times at which P1.0 changed, during
/// the first [`RUN`].
fn run(name: &str, baud: u64) -> (Vec<u8>, Vec<(Time, Level)>) {
    let mut mcu = chip(name);
    let (rxd, txd) = (mcu.pin("P1.5").unwrap(), mcu.pin("P1.4").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, baud);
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

/// The period of P1.0's toggles with the FLL at `flln` + 1 times REFO's
/// 32768 Hz, SLAU445I section 3.2.6: Timer0_A3 counts SMCLK / 8 / 8 up to
/// TA0CCR0 = `ccr0` and back to 0, `ccr0` + 1 counts, section 13.2.3.1.
/// As the handler takes the same time on each interrupt, so do the
/// toggles.
fn period(flln: u64, ccr0: u64) -> Time {
    Time::from_ps((ccr0 + 1) * 64 * 1_000_000_000_000 / ((flln + 1) * 32768))
}

/// After a reset, with the FLL at 32 × 32768 Hz, the firmware prints
/// "Hello\r\n" at 9600 Bd and toggles P1.0, which it first drives low, every
/// 820 counts of SMCLK / 64.
#[test]
fn the_firmware_prints_and_blinks_at_1_mhz() {
    let (printed, changes) = run("blink_print.elf", 9600);
    assert_eq!(printed, b"Hello\r\n");
    assert_eq!(changes[0].1, Level::Low);
    let toggles = &changes[1..];
    assert_eq!(toggles.len(), 7, "{changes:?}");
    assert_eq!(toggles[0].1, Level::High);
    for interval in intervals(toggles) {
        assert_eq!(interval, period(31, 819));
    }
}

/// With the FLL at 488 × 32768 Hz and one FRAM wait state, the firmware
/// prints at 115200 Bd and toggles P1.0 every 12493 counts of SMCLK / 64.
#[test]
fn the_firmware_prints_and_blinks_at_16_mhz() {
    let (printed, changes) = run("blink_print-16mhz.elf", 115_200);
    assert_eq!(printed, b"Hello\r\n");
    assert_eq!(changes[0].1, Level::Low);
    let toggles = &changes[1..];
    assert_eq!(toggles.len(), 7, "{changes:?}");
    for interval in intervals(toggles) {
        assert_eq!(interval, period(487, 12492));
    }
}
