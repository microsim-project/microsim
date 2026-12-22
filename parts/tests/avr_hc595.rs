//! A board: an ATmega328P runs firmware that bit-bangs bytes into a
//! 74HC595, and the test looks at the 74HC595's outputs.
//!
//! `tests/firmware/shift.c` shifts each byte in on PB0 (SER) and PB1
//! (SRCLK), most significant bit first, and latches it with PB2 (RCLK). The
//! board holds SRCLR high and OE low.

use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
use microsim_core::chip::oscillator::{self, add_crystal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Level, NetId};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, parse_elf};
use microsim_parts::logic::hc595::{self, Pins, Timing};

/// What the firmware sends, in order.
const BYTES: [u8; 4] = [0xa5, 0x3c, 0x01, 0x80];

fn board(timing: Timing) -> (Standalone, Pins) {
    let elf = include_bytes!("firmware/shift.elf");
    let mut mcu = crystal_16mhz();
    mcu.load(&parse_elf(elf, EM_AVR).unwrap()).unwrap();
    let [ser, srclk, rclk] = ["PB0", "PB1", "PB2"].map(|name| mcu.pin(name).unwrap());

    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut tied = |name: &str, drive: Drive| {
        let net = sim.add_net(name);
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        net
    };
    let (srclr, oe) = (tied("SRCLR", Drive::High), tied("OE", Drive::Low));
    let pins = Pins {
        ser,
        srclk,
        srclr,
        rclk,
        oe,
        q: ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(|name| sim.add_net(name)),
        qh_serial: sim.add_net("QH_SERIAL"),
    };
    let u2 = sim.add_component("U2", Some("74HC595"));
    sim.set_rails(u2, rails);
    hc595::add(&mut sim.build(u2), pins, timing);
    (mcu, pins)
}

/// What QA to QH show at `time`, bit 0 from QA, or `None` while any is not
/// a plain 0 or 1.
fn shown(mcu: &Standalone, q: &[NetId; 8], time: Time) -> Option<u8> {
    q.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
        Some(byte | u8::from(mcu.nets().level_at(net, time).bit()?) << bit)
    })
}

/// QA to QH show each byte the firmware latches, from tpd after its RCLK edge.
#[test]
fn the_outputs_show_each_byte_the_firmware_latches() {
    let (mut mcu, pins) = board(Timing::TYPICAL_4V5);
    assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());

    let latched: Vec<Time> = mcu
        .nets()
        .history(pins.rclk)
        .iter()
        .filter(|&&(_, level)| level == Level::High)
        .map(|&(time, _)| time)
        .collect();
    assert_eq!(latched.len(), BYTES.len(), "one RCLK pulse per byte");

    // QA – QH change 17 ns after each RCLK edge: tpd, typical at 4.5 V
    // (SCLS041J, section 6.7). Before the first, nobody knows what they
    // show.
    let mut before = None;
    for (&at, &byte) in latched.iter().zip(&BYTES) {
        assert_eq!(shown(&mcu, &pins.q, at + Time::from_ns(16)), before, "just before {byte:#04x}");
        assert_eq!(shown(&mcu, &pins.q, at + Time::from_ns(17)), Some(byte));
        before = Some(byte);
    }
    assert_eq!(shown(&mcu, &pins.q, mcu.now()), Some(0x80));
}

/// The firmware meets the SN74HC595's timing requirements over its whole
/// temperature range.
///
/// Each port write takes two cycles at 16 MHz, 125 ns: comfortably more than
/// every pulse duration and set-up time the SN74HC595 asks for over its whole
/// temperature range (SCLS041J, section 6.6).
#[test]
fn the_firmware_meets_the_worst_case_timing_requirements() {
    let (mut mcu, _) = board(Timing::MAX_SN74_4V5);
    assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. It starts
/// 14 CK and 4 ms after power-on (table 9-6).
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["PB6", "PB7"].map(|name| mcu.pin(name).unwrap());
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let pins = oscillator::Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
    mcu
}
